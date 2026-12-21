#include <libgnss++/algorithms/carrier_track.hpp>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/signals.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <set>
#include <vector>

namespace libgnss {

namespace {

constexpr double kInlierM = 0.03;
constexpr double kMinSinElevation = 0.17;
constexpr int kSamples = 150;
constexpr std::size_t kMinSatellites = 5;
constexpr double kMaxAxisDop2 = 4.0;

struct SatelliteRange {
    bool ok = false;
    double range_m = 0.0;  ///< geometric range less the satellite clock
    Vector3d los = Vector3d::Zero();
    double sin_elevation = 0.0;
};

SatelliteRange satelliteRange(const NavigationData& nav, const SatelliteId& satellite,
                              const GNSSTime& time, const Vector3d& receiver) {
    SatelliteRange out;
    Vector3d rotated = Vector3d::Zero();
    double clock_s = 0.0;
    double travel_s = 0.075;
    for (int i = 0; i < 3; ++i) {
        Vector3d position;
        Vector3d velocity;
        double drift = 0.0;
        if (!nav.calculateSatelliteState(satellite, time - travel_s, position, velocity, clock_s,
                                         drift)) {
            return out;
        }
        // Earth rotation over the signal flight.
        const double theta = constants::OMEGA_E * travel_s;
        rotated = Vector3d(std::cos(theta) * position.x() + std::sin(theta) * position.y(),
                           -std::sin(theta) * position.x() + std::cos(theta) * position.y(),
                           position.z());
        travel_s = (rotated - receiver).norm() / constants::SPEED_OF_LIGHT;
    }
    out.range_m = (rotated - receiver).norm() - constants::SPEED_OF_LIGHT * clock_s;
    out.los = (rotated - receiver).normalized();
    out.sin_elevation = out.los.dot(receiver.normalized());
    out.ok = std::isfinite(out.range_m) && out.los.allFinite();
    return out;
}

struct Row {
    SatelliteId satellite;
    Eigen::RowVector4d design;
    double delta_m = 0.0;
};

CarrierTrack::Displacement solve(const std::vector<Row>& rows) {
    CarrierTrack::Displacement out;
    std::set<SatelliteId> satellites;
    for (const auto& row : rows) {
        satellites.insert(row.satellite);
    }
    if (satellites.size() < kMinSatellites) {
        return out;
    }
    const auto residual = [](const Row& row, const Eigen::Vector4d& x) {
        return row.delta_m - row.design.dot(x);
    };
    std::mt19937 generator(1);
    double best_score = -1.0;
    Eigen::Vector4d best = Eigen::Vector4d::Zero();
    for (int sample = 0; sample < kSamples; ++sample) {
        const Row* picked[4];
        Eigen::Matrix4d a;
        Eigen::Vector4d b;
        bool distinct = true;
        for (int i = 0; i < 4; ++i) {
            picked[i] = &rows[generator() % rows.size()];
            for (int j = 0; j < i; ++j) {
                distinct = distinct && !(picked[i]->satellite == picked[j]->satellite);
            }
            a.row(i) = picked[i]->design;
            b(i) = picked[i]->delta_m;
        }
        if (!distinct) {
            continue;
        }
        const Eigen::PartialPivLU<Eigen::Matrix4d> lu(a);
        if (std::abs(lu.determinant()) < 0.01) {
            continue;
        }
        const Eigen::Vector4d x = lu.solve(b);
        double score = 0.0;
        for (const auto& row : rows) {
            const double q = residual(row, x) / kInlierM;
            score += std::max(0.0, 1.0 - q * q);
        }
        if (score > best_score) {
            best_score = score;
            best = x;
        }
    }
    if (best_score < 0.0) {
        return out;
    }
    for (int iteration = 0; iteration < 4; ++iteration) {
        Eigen::Matrix4d normal = Eigen::Matrix4d::Zero();
        Eigen::Vector4d rhs = Eigen::Vector4d::Zero();
        satellites.clear();
        for (const auto& row : rows) {
            if (std::abs(residual(row, best)) < kInlierM) {
                normal += row.design.transpose() * row.design;
                rhs += row.design.transpose() * row.delta_m;
                satellites.insert(row.satellite);
            }
        }
        if (satellites.size() < kMinSatellites) {
            return out;
        }
        const double dop2 = normal.inverse().diagonal().head<3>().maxCoeff();
        if (!(dop2 <= kMaxAxisDop2)) {
            return out;
        }
        best = normal.ldlt().solve(rhs);
    }
    if (!best.allFinite()) {
        return out;
    }
    out.ok = true;
    out.ecef = best.head<3>();
    out.satellites = static_cast<int>(satellites.size());
    return out;
}

}  // namespace

CarrierTrack::Displacement CarrierTrack::advance(const ObservationData& obs,
                                                 const NavigationData& nav) {
    std::map<std::pair<SatelliteId, SignalType>, Phase> phases;
    std::vector<Row> rows;
    const double dt = has_phases_ ? obs.time - phase_time_ : 0.0;
    const bool solvable = has_track_ && has_phases_ && std::abs(dt) > 0.0 &&
                          std::abs(dt) <= max_gap_s_ && validAt(phase_time_);
    std::map<SatelliteId, std::pair<SatelliteRange, SatelliteRange>> ranges;
    for (const auto& o : obs.observations) {
        if (!o.has_carrier_phase || o.carrier_phase == 0.0) {
            continue;
        }
        const double frequency_hz =
            signalFrequencyHz(o.signal, nav.getEphemeris(o.satellite, obs.time));
        if (!(frequency_hz > 0.0)) {
            continue;
        }
        const auto key = std::make_pair(o.satellite, o.signal);
        const double phase_m = o.carrier_phase * constants::SPEED_OF_LIGHT / frequency_hz;
        phases[key] = {phase_m, o.loss_of_lock};
        const auto previous = phases_.find(key);
        if (!solvable || previous == phases_.end()) {
            continue;
        }
        // The loss-of-lock flag covers the interval that ends at its epoch.
        if (dt > 0.0 ? o.loss_of_lock : previous->second.loss_of_lock) {
            continue;
        }
        auto it = ranges.find(o.satellite);
        if (it == ranges.end()) {
            it = ranges
                     .emplace(o.satellite,
                              std::make_pair(satelliteRange(nav, o.satellite, obs.time, position_),
                                             satelliteRange(nav, o.satellite, phase_time_,
                                                            position_)))
                     .first;
        }
        const auto& [now, before] = it->second;
        if (!now.ok || !before.ok || now.sin_elevation < kMinSinElevation) {
            continue;
        }
        Row row;
        row.satellite = o.satellite;
        row.design << -now.los.transpose(), 1.0;
        row.delta_m = (phase_m - previous->second.m) - (now.range_m - before.range_m);
        rows.push_back(row);
    }
    phases_.swap(phases);
    phase_time_ = obs.time;
    has_phases_ = true;

    const Displacement displacement = solvable ? solve(rows) : Displacement{};
    if (displacement.ok) {
        position_ += displacement.ecef;
        time_ = obs.time;
    } else {
        has_track_ = false;
    }
    return displacement;
}

void CarrierTrack::anchor(const Vector3d& position_ecef, const GNSSTime& time) {
    position_ = position_ecef;
    time_ = time;
    anchor_time_ = time;
    has_track_ = position_ecef.allFinite();
}

void CarrierTrack::reset() {
    has_track_ = false;
    has_phases_ = false;
    phases_.clear();
}

bool CarrierTrack::validAt(const GNSSTime& time) const {
    return has_track_ && std::abs(time - time_) < 1e-6;
}

double CarrierTrack::age() const {
    return std::abs(time_ - anchor_time_);
}

}  // namespace libgnss
