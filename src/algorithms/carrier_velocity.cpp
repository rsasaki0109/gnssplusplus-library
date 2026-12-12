#include <libgnss++/algorithms/carrier_velocity.hpp>

#include <libgnss++/algorithms/rtk_carrier_prior.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/signal_policy.hpp>
#include <libgnss++/core/signals.hpp>

#include <algorithm>
#include <cmath>

namespace libgnss {

namespace {

bool supported(GNSSSystem system) {
    return system == GNSSSystem::GPS || system == GNSSSystem::QZSS ||
           system == GNSSSystem::Galileo || system == GNSSSystem::BeiDou;
}

}  // namespace

CarrierVelocity::Result CarrierVelocity::update(const ObservationData& obs,
                                                const NavigationData& nav,
                                                const Vector3d& previous_ecef) {
    const double c = constants::SPEED_OF_LIGHT;
    // The primary signal with carrier phase of each satellite.
    std::map<SatelliteId, const Observation*> picked;
    for (const auto& o : obs.observations) {
        if (!supported(o.satellite.system) || !o.has_pseudorange || o.pseudorange <= 0.0 ||
            !o.has_carrier_phase || o.carrier_phase == 0.0 ||
            !signal_policy::isPrimarySignal(o.satellite.system, o.signal)) {
            continue;
        }
        auto it = picked.find(o.satellite);
        if (it == picked.end() ||
            signal_policy::signalPriority(o.satellite.system, o.signal, true) <
                signal_policy::signalPriority(it->second->satellite.system, it->second->signal,
                                              true)) {
            picked[o.satellite] = &o;
        }
    }

    const double dt = has_last_ ? obs.time - last_time_ : 0.0;
    const bool continuous = has_last_ && dt > 0.0 && dt <= max_gap_s_;
    std::map<SatelliteId, Arc> arcs;
    std::vector<rtk_carrier_prior::TdcpRow> rows;
    double lat = 0.0;
    double lon = 0.0;
    double h = 0.0;
    ecef2geodetic(previous_ecef, lat, lon, h);
    const Vector3d up(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
    for (const auto& [sat, o] : picked) {
        const Ephemeris* eph = nav.getEphemeris(sat, obs.time);
        if (eph == nullptr) {
            continue;
        }
        const double f = signalFrequencyHz(o->signal, eph);
        if (!(f > 0.0)) {
            continue;
        }
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        GNSSTime tx = obs.time - o->pseudorange / c;
        if (!eph->calculateSatelliteState(tx, pos, vel, clk, drift)) {
            continue;
        }
        tx = tx - clk;
        if (!eph->calculateSatelliteState(tx, pos, vel, clk, drift)) {
            continue;
        }
        Arc arc;
        arc.phase_cycles = o->carrier_phase;
        arc.doppler_hz = o->doppler;
        arc.has_doppler = o->has_doppler;
        arc.wavelength_m = c / f;
        arc.position = pos;
        arc.clock_s = clk;
        arc.signal = o->signal;
        arcs[sat] = arc;

        if (!continuous || (o->lli & 1) != 0 || o->loss_of_lock) {
            continue;
        }
        const auto prev = arcs_.find(sat);
        if (prev == arcs_.end() || prev->second.signal != o->signal) {
            continue;
        }
        const Arc& a = prev->second;
        const double d_phase = arc.phase_cycles - a.phase_cycles;
        // Doppler-phase slip check: the phase follows the mean Doppler.
        if (arc.has_doppler && a.has_doppler &&
            std::abs(d_phase + 0.5 * (arc.doppler_hz + a.doppler_hz) * dt) > 1.0) {
            continue;
        }
        // Earth rotation over the signal flight, at each epoch.
        const auto rotated = [&](const Vector3d& p) {
            const double theta = constants::OMEGA_E * (p - previous_ecef).norm() / c;
            return Vector3d(std::cos(theta) * p.x() + std::sin(theta) * p.y(),
                            -std::sin(theta) * p.x() + std::cos(theta) * p.y(), p.z());
        };
        const Vector3d s_now = rotated(arc.position);
        const Vector3d s_prev = rotated(a.position);
        const Vector3d los = (s_now - previous_ecef).normalized();
        const double sin_el = los.dot(up);
        if (sin_el < std::sin(10.0 * M_PI / 180.0)) {
            continue;
        }
        rtk_carrier_prior::TdcpRow row;
        row.los = los;
        row.delta_m = arc.wavelength_m * d_phase -
                      ((s_now - previous_ecef).norm() - (s_prev - previous_ecef).norm()) +
                      c * (arc.clock_s - a.clock_s);
        // Undifferenced, one receiver: 5 mm at zenith as the base-station
        // TDCP rows have it, growing as 1 / sin(elevation).
        row.sigma_m = 0.005 / std::max(sin_el, 0.17);
        rows.push_back(row);
    }
    arcs_.swap(arcs);
    last_time_ = obs.time;
    has_last_ = true;

    Result result;
    if (rows.empty()) {
        return result;
    }
    rtk_carrier_prior::TdcpConfig config;
    const auto solution = rtk_carrier_prior::solveTdcpDisplacement(rows, config);
    result.rows = solution.rows_used;
    result.rejected = solution.rows_rejected;
    if (!solution.ok) {
        return result;
    }
    result.ok = true;
    result.velocity_ecef = solution.displacement_ecef / dt;
    const Vector3d e(-std::sin(lon), std::cos(lon), 0.0);
    const Vector3d n(-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat));
    const double var = e.dot(solution.covariance * e) + n.dot(solution.covariance * n);
    result.sigma_mps = std::sqrt(std::max(var, 0.0)) / dt;
    return result;
}

}  // namespace libgnss
