#include <libgnss++/algorithms/canyon_positioning.hpp>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/models/ionosphere.hpp>
#include <libgnss++/models/troposphere.hpp>
#include <libgnss++/models/urban_canyon.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace libgnss {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

struct Row {
    SatelliteId sat;
    Vector3d position;      // ECEF at transmit time, rotated to receive time
    double corrected = 0.0; // pseudorange minus satellite clock, troposphere, ionosphere
    double azimuth = 0.0;
    double elevation = 0.0;
};

double median(std::vector<double> v) {
    const std::size_t mid = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
    double m = v[mid];
    if (v.size() % 2 == 0) {
        m = 0.5 * (m + *std::max_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid)));
    }
    return m;
}

}  // namespace

CanyonPositioningResult solveCanyonPosition(const ObservationData& obs, const NavigationData& nav,
                                            const CanyonMap& map, const Vector3d& seed_ecef,
                                            const CanyonPositioningConfig& config) {
    CanyonPositioningResult result;
    const double c = constants::SPEED_OF_LIGHT;
    double lat0 = 0.0;
    double lon0 = 0.0;
    double h0 = 0.0;
    ecef2geodetic(map.centre_point_ecef, lat0, lon0, h0);

    // Satellite rows, evaluated once at the map point (the search spans
    // metres, the satellites are 20 000 km away).
    std::vector<Row> rows;
    for (const auto& o : obs.observations) {
        if (o.satellite.system != GNSSSystem::GPS || o.signal != SignalType::GPS_L1CA ||
            !o.has_pseudorange || o.pseudorange <= 0.0) {
            continue;
        }
        const Ephemeris* eph = nav.getEphemeris(o.satellite, obs.time);
        if (eph == nullptr) {
            continue;
        }
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        GNSSTime tx = obs.time - o.pseudorange / c;
        if (!eph->calculateSatelliteState(tx, pos, vel, clk, drift)) {
            continue;
        }
        tx = tx - clk;
        if (!eph->calculateSatelliteState(tx, pos, vel, clk, drift)) {
            continue;
        }
        const double theta = constants::OMEGA_E * (pos - map.centre_point_ecef).norm() / c;
        pos = Vector3d(std::cos(theta) * pos.x() + std::sin(theta) * pos.y(),
                       -std::sin(theta) * pos.x() + std::cos(theta) * pos.y(), pos.z());
        const auto geom = nav.calculateGeometry(map.centre_point_ecef, pos);
        if (geom.elevation < config.elevation_mask_deg * kDeg) {
            continue;
        }
        double iono = 0.0;
        if (nav.ionosphere_model.valid) {
            iono = models::ionoDelayKlobuchar(lat0, lon0, geom.azimuth, geom.elevation, obs.time.tow,
                                              nav.ionosphere_model.alpha, nav.ionosphere_model.beta);
        }
        const double tropo = models::tropDelaySaastamoinen(map.centre_point_ecef, geom.elevation);
        Row row;
        row.sat = o.satellite;
        row.position = pos;
        row.corrected = o.pseudorange + c * (clk - eph->tgd) - tropo - iono;
        row.azimuth = geom.azimuth;
        row.elevation = geom.elevation;
        rows.push_back(row);
    }
    if (rows.size() < 3) {
        return result;
    }

    const double az = map.street_azimuth_deg * kDeg;
    const Vector3d along_enu(std::sin(az), std::cos(az), 0.0);
    const Vector3d right_enu(std::cos(az), -std::sin(az), 0.0);
    const auto candidate = [&](double along, double cross) {
        return Vector3d(map.centre_point_ecef +
                        enu2ecef(along * along_enu + cross * right_enu, lat0, lon0));
    };

    models::UrbanCanyonGeometry geometry;
    geometry.street_azimuth_rad = az;
    geometry.half_width_m = map.half_width_m;
    geometry.building_height_m = map.building_height_m;
    const double cap2 = config.residual_cap_m * config.residual_cap_m;
    std::vector<double> residuals;
    std::vector<char> blocked;
    // Cost of one candidate; fills `clock` and, when asked, the per-satellite detail.
    const auto evaluate = [&](double along, double cross, double* clock,
                              std::vector<CanyonSatellite>* detail) {
        geometry.cross_offset_m = cross;
        const Vector3d x = candidate(along, cross);
        residuals.clear();
        blocked.clear();
        if (detail) {
            detail->clear();
        }
        std::vector<double> usable;
        for (const auto& row : rows) {
            const auto paths = models::urbanCanyonPaths(geometry, row.azimuth, row.elevation);
            const double range = (row.position - x).norm();
            const bool reachable = paths.los || paths.reflected;
            const double predicted = range + (paths.los ? 0.0 : paths.excess_m);
            residuals.push_back(row.corrected - predicted);
            blocked.push_back(reachable ? 0 : 1);
            if (reachable) {
                usable.push_back(residuals.back());
            }
            if (detail) {
                CanyonSatellite s;
                s.satellite = row.sat;
                s.predicted_los = paths.los;
                s.predicted_reflected = paths.reflected;
                s.predicted_excess_m = paths.los ? 0.0 : paths.excess_m;
                detail->push_back(s);
            }
        }
        if (usable.size() < 2) {
            return std::numeric_limits<double>::infinity();
        }
        const double clk = median(usable);
        double cost = 0.0;
        for (std::size_t i = 0; i < residuals.size(); ++i) {
            const double r = residuals[i] - clk;
            cost += blocked[i] ? cap2 : std::min(r * r, cap2);
            if (detail) {
                (*detail)[i].residual_m = r;
            }
        }
        *clock = clk;
        return cost;
    };

    const double along0 =
        ecef2enu(seed_ecef - map.centre_point_ecef, lat0, lon0).dot(along_enu);
    const double cross_max = map.half_width_m - config.wall_clearance_m;
    double best = std::numeric_limits<double>::infinity();
    double best_along = along0;
    double best_cross = 0.0;
    double clock = 0.0;
    const auto search = [&](double a_lo, double a_hi, double c_lo, double c_hi, double step) {
        for (double a = a_lo; a <= a_hi + 1e-9; a += step) {
            for (double x = std::max(c_lo, -cross_max); x <= std::min(c_hi, cross_max) + 1e-9;
                 x += step) {
                double clk = 0.0;
                const double cost = evaluate(a, x, &clk, nullptr);
                if (cost < best) {
                    best = cost;
                    best_along = a;
                    best_cross = x;
                }
            }
        }
    };
    search(along0 - config.along_search_m, along0 + config.along_search_m, -cross_max, cross_max,
           config.grid_step_m);
    if (!std::isfinite(best)) {
        return result;
    }
    const double a_c = best_along;
    const double x_c = best_cross;
    search(a_c - config.grid_step_m, a_c + config.grid_step_m, x_c - config.grid_step_m,
           x_c + config.grid_step_m, config.fine_step_m);

    result.cost = evaluate(best_along, best_cross, &clock, &result.satellites);
    result.valid = std::isfinite(result.cost);
    result.along_m = best_along;
    result.cross_m = best_cross;
    result.clock_bias_m = clock;
    result.position_ecef = candidate(best_along, best_cross);
    return result;
}

}  // namespace libgnss
