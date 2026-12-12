#include <libgnss++/algorithms/code_differential.hpp>

#include <libgnss++/algorithms/galileo_group_delay.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/signals.hpp>
#include <libgnss++/models/ionosphere.hpp>
#include <libgnss++/models/troposphere.hpp>

#include <algorithm>
#include <cmath>

namespace libgnss {
namespace {

bool supported(GNSSSystem system) {
    return system == GNSSSystem::GPS || system == GNSSSystem::QZSS ||
           system == GNSSSystem::Galileo || system == GNSSSystem::BeiDou;
}

double groupDelayMeters(const Observation& o, const Ephemeris& eph) {
    switch (o.satellite.system) {
        case GNSSSystem::Galileo:
            return galileo_group_delay::correctionMeters(o, eph, false);
        case GNSSSystem::GPS:
        case GNSSSystem::QZSS:
            return eph.tgd * constants::SPEED_OF_LIGHT;
        case GNSSSystem::BeiDou:
            return (o.signal == SignalType::BDS_B1I || o.signal == SignalType::BDS_B1C)
                       ? eph.tgd * constants::SPEED_OF_LIGHT
                       : 0.0;
        default:
            return 0.0;
    }
}

}  // namespace

void CodeDifferential::addBaseEpoch(const ObservationData& base, const NavigationData& nav) {
    const double c = constants::SPEED_OF_LIGHT;
    double lat = 0.0;
    double lon = 0.0;
    double h = 0.0;
    ecef2geodetic(base_ecef_, lat, lon, h);
    Epoch epoch;
    epoch.time = base.time;
    for (const auto& o : base.observations) {
        if (!o.has_pseudorange || o.pseudorange <= 0.0 || !supported(o.satellite.system)) {
            continue;
        }
        const Ephemeris* eph = nav.getEphemeris(o.satellite, base.time);
        if (eph == nullptr) {
            continue;
        }
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        GNSSTime tx = base.time - o.pseudorange / c;
        if (!eph->calculateSatelliteState(tx, pos, vel, clk, drift)) {
            continue;
        }
        tx = tx - clk;
        if (!eph->calculateSatelliteState(tx, pos, vel, clk, drift)) {
            continue;
        }
        const double theta = constants::OMEGA_E * (pos - base_ecef_).norm() / c;
        pos = Vector3d(std::cos(theta) * pos.x() + std::sin(theta) * pos.y(),
                       -std::sin(theta) * pos.x() + std::cos(theta) * pos.y(), pos.z());
        const auto geom = nav.calculateGeometry(base_ecef_, pos);
        if (geom.elevation <= 0.0) {
            continue;
        }
        double iono = 0.0;
        if (nav.ionosphere_model.valid) {
            iono = models::ionoDelayKlobuchar(lat, lon, geom.azimuth, geom.elevation, base.time.tow,
                                              nav.ionosphere_model.alpha, nav.ionosphere_model.beta);
            const double f = signalFrequencyHz(o.signal, eph);
            if (f > 0.0) {
                iono *= (constants::GPS_L1_FREQ / f) * (constants::GPS_L1_FREQ / f);
            }
        }
        const double tropo = models::tropDelaySaastamoinen(base_ecef_, geom.elevation);
        const double modelled =
            (pos - base_ecef_).norm() - c * clk + groupDelayMeters(o, *eph) + iono + tropo;
        const Key key(static_cast<int>(o.satellite.system) * 256 + o.satellite.prn,
                      static_cast<int>(o.signal));
        epoch.correction.emplace(key, o.pseudorange - modelled);
    }
    if (!epoch.correction.empty()) {
        epochs_.push_back(std::move(epoch));
    }
}

int CodeDifferential::apply(ObservationData& rover, double max_gap_s) const {
    if (epochs_.empty()) {
        return 0;
    }
    // The base epochs around the rover's time.
    const auto after = std::lower_bound(
        epochs_.begin(), epochs_.end(), rover.time,
        [](const Epoch& e, const GNSSTime& t) { return e.time - t < 0.0; });
    const Epoch* a = after != epochs_.begin() ? &*(after - 1) : nullptr;
    const Epoch* b = after != epochs_.end() ? &*after : nullptr;
    if (a && std::abs(rover.time - a->time) > max_gap_s) {
        a = nullptr;
    }
    if (b && std::abs(b->time - rover.time) > max_gap_s) {
        b = nullptr;
    }
    if (!a && !b) {
        return 0;
    }
    int corrected = 0;
    for (auto& o : rover.observations) {
        if (!o.has_pseudorange) {
            continue;
        }
        const Key key(static_cast<int>(o.satellite.system) * 256 + o.satellite.prn,
                      static_cast<int>(o.signal));
        const double* ca = nullptr;
        const double* cb = nullptr;
        if (a) {
            const auto it = a->correction.find(key);
            ca = it != a->correction.end() ? &it->second : nullptr;
        }
        if (b) {
            const auto it = b->correction.find(key);
            cb = it != b->correction.end() ? &it->second : nullptr;
        }
        double correction = 0.0;
        if (ca && cb) {
            const double span = b->time - a->time;
            const double t = span > 0.0 ? (rover.time - a->time) / span : 0.0;
            correction = *ca + t * (*cb - *ca);
        } else if (ca || cb) {
            correction = ca ? *ca : *cb;
        } else {
            o.has_pseudorange = false;  // would carry a different clock
            continue;
        }
        o.pseudorange -= correction;
        ++corrected;
    }
    return corrected;
}

}  // namespace libgnss
