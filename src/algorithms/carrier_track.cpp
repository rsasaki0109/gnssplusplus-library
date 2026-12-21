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
constexpr double kSameEpochS = 1e-3;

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

CarrierDisplacement::Step solve(const std::vector<Row>& rows) {
    CarrierDisplacement::Step out;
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

CarrierDisplacement::Step CarrierDisplacement::update(const ObservationData& obs,
                                                      const NavigationData& nav,
                                                      const Vector3d& approximate_ecef) {
    std::map<std::pair<SatelliteId, SignalType>, double> phases;
    std::vector<Row> rows;
    const double dt = has_phases_ ? obs.time - phase_time_ : 0.0;
    const bool solvable =
        has_phases_ && dt > 0.0 && dt <= max_gap_s_ && approximate_ecef.norm() > 1e6;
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
        phases[key] = phase_m;
        const auto previous = phases_m_.find(key);
        if (!solvable || o.loss_of_lock || previous == phases_m_.end()) {
            continue;
        }
        auto it = ranges.find(o.satellite);
        if (it == ranges.end()) {
            it = ranges
                     .emplace(o.satellite,
                              std::make_pair(
                                  satelliteRange(nav, o.satellite, obs.time, approximate_ecef),
                                  satelliteRange(nav, o.satellite, phase_time_, approximate_ecef)))
                     .first;
        }
        const auto& [now, before] = it->second;
        if (!now.ok || !before.ok || now.sin_elevation < kMinSinElevation) {
            continue;
        }
        Row row;
        row.satellite = o.satellite;
        row.design << -now.los.transpose(), 1.0;
        row.delta_m = (phase_m - previous->second) - (now.range_m - before.range_m);
        rows.push_back(row);
    }
    phases_m_.swap(phases);
    phase_time_ = obs.time;
    has_phases_ = true;

    Step step = solve(rows);
    step.time = obs.time;
    return step;
}

void CarrierTrackCheck::advance(const CarrierDisplacement::Step& step) {
    has_track_ = has_track_ && step.ok;
    track_ += step.ecef;
    has_step_ = true;
    step_time_ = step.time;
}

bool CarrierTrackCheck::demote(PositionSolution& solution) {
    if (solution.status != SolutionStatus::FIXED || !solution.position_ecef.allFinite()) {
        return false;
    }
    const bool at_epoch = has_step_ && std::abs(step_time_ - solution.time) < kSameEpochS;
    if (has_track_ && at_epoch) {
        const double distance = (solution.position_ecef - track_).norm();
        if (distance > limit_m_ + drift_mps_ * (solution.time - anchor_time_)) {
            solution.status = SolutionStatus::FLOAT;
            solution.position_covariance += Matrix3d::Identity() * distance * distance;
            return true;
        }
    }
    // Without a step to this epoch the next one would not start here.
    has_track_ = at_epoch;
    track_ = solution.position_ecef;
    anchor_time_ = solution.time;
    return false;
}

int demoteFixesOffCarrierTrack(std::vector<PositionSolution>& solutions,
                               const std::vector<CarrierDisplacement::Step>& steps,
                               double limit_m, double drift_mps) {
    CarrierTrackCheck check(limit_m, drift_mps);
    int demoted = 0;
    std::size_t next = 0;
    for (auto& solution : solutions) {
        for (; next < steps.size() && steps[next].time - solution.time < kSameEpochS; ++next) {
            check.advance(steps[next]);
        }
        demoted += check.demote(solution);
    }
    return demoted;
}

}  // namespace libgnss
