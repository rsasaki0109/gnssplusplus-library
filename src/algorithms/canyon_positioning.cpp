#include <libgnss++/algorithms/canyon_positioning.hpp>

#include <libgnss++/algorithms/galileo_group_delay.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/signal_policy.hpp>
#include <libgnss++/core/signals.hpp>
#include <libgnss++/models/ionosphere.hpp>
#include <libgnss++/models/troposphere.hpp>
#include <libgnss++/models/urban_canyon.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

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
    int clock = 0;          // receiver clock group: one per constellation
    double snr = 0.0;       // C/N0 [dB-Hz], <= 0 unknown
    double weight = 1.0;    // residual weight (CityPositioningConfig::weight_residuals)
};

constexpr int kClockGroups = 4;

int clockGroup(GNSSSystem system) {
    switch (system) {
        case GNSSSystem::GPS: return 0;
        case GNSSSystem::QZSS: return 1;
        case GNSSSystem::Galileo: return 2;
        case GNSSSystem::BeiDou: return 3;
        default: return -1;
    }
}

/// The primary-frequency code observation of each satellite (GPS L1 C/A
/// only, or the SPP primary signal of GPS, QZSS, Galileo and BeiDou).
std::vector<const Observation*> pickObservations(const ObservationData& obs, bool multi_gnss) {
    std::vector<const Observation*> picked;
    for (const auto& o : obs.observations) {
        if (!o.has_pseudorange || o.pseudorange <= 0.0) {
            continue;
        }
        if (multi_gnss) {
            if (clockGroup(o.satellite.system) < 0 ||
                !signal_policy::isPrimarySignal(o.satellite.system, o.signal)) {
                continue;
            }
        } else if (o.satellite.system != GNSSSystem::GPS || o.signal != SignalType::GPS_L1CA) {
            continue;
        }
        auto same = std::find_if(picked.begin(), picked.end(), [&](const Observation* p) {
            return p->satellite == o.satellite;
        });
        if (same == picked.end()) {
            picked.push_back(&o);
            continue;
        }
        const int a = signal_policy::signalPriority(o.satellite.system, o.signal, true);
        const int b = signal_policy::signalPriority((*same)->satellite.system, (*same)->signal, true);
        if (a < b) {
            *same = &o;
        }
    }
    return picked;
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

double median(std::vector<double> v) {
    const std::size_t mid = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
    double m = v[mid];
    if (v.size() % 2 == 0) {
        m = 0.5 * (m + *std::max_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid)));
    }
    return m;
}

std::vector<Row> buildRows(const ObservationData& obs, const NavigationData& nav,
                           const Vector3d& reference_ecef, double mask_deg, bool multi_gnss = false) {
    const double c = constants::SPEED_OF_LIGHT;
    double lat0 = 0.0;
    double lon0 = 0.0;
    double h0 = 0.0;
    ecef2geodetic(reference_ecef, lat0, lon0, h0);
    std::vector<Row> rows;
    for (const Observation* picked : pickObservations(obs, multi_gnss)) {
        const Observation& o = *picked;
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
        const double theta = constants::OMEGA_E * (pos - reference_ecef).norm() / c;
        pos = Vector3d(std::cos(theta) * pos.x() + std::sin(theta) * pos.y(),
                       -std::sin(theta) * pos.x() + std::cos(theta) * pos.y(), pos.z());
        const auto geom = nav.calculateGeometry(reference_ecef, pos);
        if (geom.elevation < mask_deg * kDeg) {
            continue;
        }
        double iono = 0.0;
        if (nav.ionosphere_model.valid) {
            iono = models::ionoDelayKlobuchar(lat0, lon0, geom.azimuth, geom.elevation, obs.time.tow,
                                              nav.ionosphere_model.alpha, nav.ionosphere_model.beta);
            const double f = signalFrequencyHz(o.signal, eph);
            if (f > 0.0) {
                iono *= (constants::GPS_L1_FREQ / f) * (constants::GPS_L1_FREQ / f);
            }
        }
        const double tropo = models::tropDelaySaastamoinen(reference_ecef, geom.elevation);
        Row row;
        row.sat = o.satellite;
        row.position = pos;
        row.corrected = o.pseudorange + c * clk - groupDelayMeters(o, *eph) - tropo - iono;
        row.clock = clockGroup(o.satellite.system);
        row.snr = std::isfinite(o.snr) ? o.snr : 0.0;
        row.azimuth = geom.azimuth;
        row.elevation = geom.elevation;
        rows.push_back(row);
    }
    return rows;
}

/// Relative residual weights as SPP's code variance has them: sigma grows
/// as 1 / sin(elevation) and, below 45 dB-Hz, with C/N0 (at most 4x).
/// Normalised to a mean of one so the cost keeps its scale.
void weightRows(std::vector<Row>& rows) {
    if (rows.empty()) {
        return;
    }
    double sum = 0.0;
    for (auto& row : rows) {
        const double sin_el = std::max(std::sin(row.elevation), 0.1);
        double scale = 1.0;
        if (row.snr > 0.0 && row.snr < 45.0) {
            scale = std::clamp(std::pow(10.0, (45.0 - row.snr) / 20.0), 1.0, 4.0);
        }
        const double sigma = scale / sin_el;
        row.weight = 1.0 / (sigma * sigma);
        sum += row.weight;
    }
    for (auto& row : rows) {
        row.weight *= static_cast<double>(rows.size()) / sum;
    }
}

/// Capped squared-residual cost of a candidate given each row's predicted
/// path: excess 0 line of sight, > 0 a reflection (NLOS) of that extra
/// length, < 0 no single-bounce path. With `one_sided`, a row without line
/// of sight is not corrected by a predicted excess; it only has to be late
/// (cost `nlos_penalty`^2 plus the square of any early residual), and the
/// clocks come from the LOS rows.
double scoreCandidate(const std::vector<Row>& rows, const Vector3d& x,
                      const std::vector<double>& excess, double cap, bool one_sided,
                      double nlos_penalty, double* clock, std::vector<double>* residuals_out) {
    std::vector<double> residuals(rows.size());
    std::vector<double> usable[kClockGroups];
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const double r_los = rows[i].corrected - (rows[i].position - x).norm();
        const bool nlos = excess[i] > 0.0;
        residuals[i] = one_sided ? r_los : r_los - std::max(excess[i], 0.0);
        if (excess[i] >= 0.0 && !(one_sided && nlos)) {
            usable[rows[i].clock].push_back(residuals[i]);
        }
    }
    // One clock per constellation in use: at least two residuals must be
    // left over to judge a candidate.
    double clk[kClockGroups] = {0.0, 0.0, 0.0, 0.0};
    int redundancy = 0;
    int largest = -1;
    for (int g = 0; g < kClockGroups; ++g) {
        if (!usable[g].empty()) {
            clk[g] = median(usable[g]);
            redundancy += static_cast<int>(usable[g].size()) - 1;
            if (largest < 0 || usable[g].size() > usable[largest].size()) {
                largest = g;
            }
        }
    }
    if (redundancy < 2) {
        return std::numeric_limits<double>::infinity();
    }
    const double cap2 = cap * cap;
    double cost = 0.0;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const double r = residuals[i] - clk[rows[i].clock];
        if (excess[i] < 0.0 && !one_sided) {
            cost += cap2;
        } else if (one_sided && excess[i] != 0.0) {
            cost += std::min(nlos_penalty * nlos_penalty + (r < 0.0 ? rows[i].weight * r * r : 0.0),
                             cap2);
        } else {
            cost += std::min(rows[i].weight * r * r, cap2);
        }
        residuals[i] = r;
    }
    *clock = clk[largest];
    if (residuals_out) {
        *residuals_out = residuals;
    }
    return cost;
}

}  // namespace

CanyonPositioningResult solveCanyonPosition(const ObservationData& obs, const NavigationData& nav,
                                            const CanyonMap& map, const Vector3d& seed_ecef,
                                            const CanyonPositioningConfig& config) {
    CanyonPositioningResult result;
    double lat0 = 0.0;
    double lon0 = 0.0;
    double h0 = 0.0;
    ecef2geodetic(map.centre_point_ecef, lat0, lon0, h0);

    // Satellite rows, evaluated once at the map point (the search spans
    // metres, the satellites are 20 000 km away).
    const std::vector<Row> rows =
        buildRows(obs, nav, map.centre_point_ecef, config.elevation_mask_deg);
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

double cityAntennaUp(const models::CityModel& city, const CityPositioningConfig& config,
                     double x, double y) {
    if (!config.follow_terrain) {
        return 0.0;
    }
    const double ground = city.groundUp(x, y);
    return std::isfinite(ground) ? ground + config.antenna_height_m : 0.0;
}

CityPositioningResult solveCityPosition(const ObservationData& obs, const NavigationData& nav,
                                        const models::CityModel& city, const Vector3d& seed_ecef,
                                        const CityPositioningConfig& config) {
    CityPositioningResult result;
    std::vector<Row> rows =
        buildRows(obs, nav, city.originEcef(), config.elevation_mask_deg, config.multi_gnss);
    if (config.weight_residuals) {
        weightRows(rows);
    }
    if (rows.size() < 3) {
        return result;
    }
    // Predicted extra path of every row at an ENU point (-1: not received).
    std::vector<double> excess(rows.size());
    const auto predict = [&](const Vector3d& p, std::vector<CanyonSatellite>* detail) {
        if (detail) {
            detail->clear();
        }
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const auto paths = city.paths(p, rows[i].azimuth, rows[i].elevation, 1,
                                          config.reflector_distance_m, false);
            excess[i] = paths.los ? 0.0
                                  : (paths.reflections.empty()
                                         ? -1.0
                                         : std::max(paths.reflections[0].excess_m, 1e-6));
            if (detail) {
                CanyonSatellite s;
                s.satellite = rows[i].sat;
                s.predicted_los = paths.los;
                s.predicted_reflected = !paths.reflections.empty();
                s.predicted_excess_m = std::max(excess[i], 0.0);
                detail->push_back(s);
            }
        }
    };

    const Vector3d seed = city.toEnu(seed_ecef);
    double best = std::numeric_limits<double>::infinity();
    Vector3d best_p(seed.x(), seed.y(), cityAntennaUp(city, config, seed.x(), seed.y()));
    const auto search = [&](double cx, double cy, double half, double step) {
        for (double y = cy - half; y <= cy + half + 1e-9; y += step) {
            for (double x = cx - half; x <= cx + half + 1e-9; x += step) {
                const Vector3d p(x, y, cityAntennaUp(city, config, x, y));
                if (city.indoor(p)) {
                    continue;
                }
                ++result.candidates;
                predict(p, nullptr);
                double clk = 0.0;
                double cost = scoreCandidate(rows, city.toEcef(p), excess,
                                             config.residual_cap_m, config.one_sided_nlos,
                                             config.nlos_penalty_m, &clk, nullptr);
                if (config.seed_sigma_m > 0.0) {
                    const double d = (p - seed).head<2>().norm() / config.seed_sigma_m;
                    cost += d * d;
                }
                if (cost < best) {
                    best = cost;
                    best_p = p;
                }
            }
        }
    };
    search(seed.x(), seed.y(), config.search_m, config.grid_step_m);
    if (!std::isfinite(best)) {
        return result;
    }
    const double fine = config.grid_step_m / 4.0;
    search(best_p.x(), best_p.y(), config.grid_step_m, fine);
    search(best_p.x(), best_p.y(), fine, fine / 4.0);

    predict(best_p, &result.satellites);
    std::vector<double> residuals;
    result.cost = scoreCandidate(rows, city.toEcef(best_p), excess, config.residual_cap_m,
                                 config.one_sided_nlos, config.nlos_penalty_m,
                                 &result.clock_bias_m, &residuals);
    for (std::size_t i = 0; i < residuals.size(); ++i) {
        result.satellites[i].residual_m = residuals[i];
    }
    result.valid = std::isfinite(result.cost);
    result.enu = best_p;
    result.position_ecef = city.toEcef(best_p);
    return result;
}

struct CityRangingEpoch::Impl {
    const models::CityModel* city = nullptr;
    CityPositioningConfig config;
    std::vector<Row> rows;
    double cache_cell_m = 0.0;
    mutable std::unordered_map<std::int64_t, std::vector<double>> cache;

    void predict(const Vector3d& p, std::vector<double>& excess) const {
        excess.resize(rows.size());
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const auto paths = city->paths(p, rows[i].azimuth, rows[i].elevation, 1,
                                           config.reflector_distance_m, false);
            excess[i] = paths.los ? 0.0
                                  : (paths.reflections.empty()
                                         ? -1.0
                                         : std::max(paths.reflections[0].excess_m, 1e-6));
        }
    }

    /// predict() at `p`, shared within a cache cell when the cache is on.
    const std::vector<double>& excessAt(const Vector3d& p, std::vector<double>& local) const {
        if (cache_cell_m <= 0.0) {
            predict(p, local);
            return local;
        }
        // Line of sight and reflections change little within a cell: share
        // them between the particles that fall in it.
        const auto ix = static_cast<std::int64_t>(std::floor(p.x() / cache_cell_m));
        const auto iy = static_cast<std::int64_t>(std::floor(p.y() / cache_cell_m));
        // Height in 1 m steps: a deck and the street under it share a cell.
        const auto iz = static_cast<std::int64_t>(std::floor(p.z()));
        const std::int64_t key = (((ix + (1 << 20)) << 22) + (iy + (1 << 20))) * 4096 +
                                 ((iz + 2048) & 4095);
        auto it = cache.find(key);
        if (it == cache.end()) {
            const Vector3d centre((ix + 0.5) * cache_cell_m, (iy + 0.5) * cache_cell_m, p.z());
            std::vector<double> e;
            predict(centre, e);
            it = cache.emplace(key, std::move(e)).first;
        }
        return it->second;
    }
};

CityRangingEpoch::CityRangingEpoch(const ObservationData& obs, const NavigationData& nav,
                                   const models::CityModel& city,
                                   const CityPositioningConfig& config, double cache_cell_m)
    : impl_(std::make_unique<Impl>()) {
    impl_->city = &city;
    impl_->config = config;
    impl_->cache_cell_m = cache_cell_m;
    impl_->rows = buildRows(obs, nav, city.originEcef(), config.elevation_mask_deg,
                            config.multi_gnss);
    if (config.weight_residuals) {
        weightRows(impl_->rows);
    }
}

CityRangingEpoch::~CityRangingEpoch() = default;

std::size_t CityRangingEpoch::satelliteCount() const { return impl_->rows.size(); }

double CityRangingEpoch::cost(const Vector3d& p_enu, double* clock_bias_m) const {
    const Impl& m = *impl_;
    if (m.rows.size() < 3 || m.city->indoor(p_enu)) {
        return std::numeric_limits<double>::infinity();
    }
    std::vector<double> local;
    const std::vector<double>* excess = &m.excessAt(p_enu, local);
    double clk = 0.0;
    const double c = scoreCandidate(m.rows, m.city->toEcef(p_enu), *excess,
                                    m.config.residual_cap_m, m.config.one_sided_nlos,
                                    m.config.nlos_penalty_m, &clk, nullptr);
    if (clock_bias_m) {
        *clock_bias_m = clk;
    }
    return c;
}

double cityLineOfSightProbability(double snr_dbhz, double elevation_rad) {
    // Fitted to PPC Tokyo with PLATEAU LOD1 (docs/signal_simulation.md):
    // line-of-sight signals have medians of 33-44 dB-Hz from low to high
    // elevation, blocked ones 24-31 dB-Hz. The midpoint rises with
    // elevation as the antenna gain does.
    const double threshold = 28.0 + 9.0 * std::sin(elevation_rad);
    const double p = 1.0 / (1.0 + std::exp(-(snr_dbhz - threshold) / 3.0));
    return std::clamp(p, 0.1, 0.9);
}

double CityRangingEpoch::shadowLogLikelihood(const Vector3d& p_enu) const {
    const Impl& m = *impl_;
    if (m.city->indoor(p_enu)) {
        return -std::numeric_limits<double>::infinity();
    }
    std::vector<double> local;
    const std::vector<double>& excess = m.excessAt(p_enu, local);
    double sum = 0.0;
    for (std::size_t i = 0; i < m.rows.size(); ++i) {
        if (!(m.rows[i].snr > 0.0)) {
            continue;
        }
        const double p_los = cityLineOfSightProbability(m.rows[i].snr, m.rows[i].elevation);
        sum += std::log(excess[i] == 0.0 ? p_los : 1.0 - p_los);
    }
    return sum;
}

int CityRangingEpoch::lineOfSightCount(const Vector3d& p_enu) const {
    const Impl& m = *impl_;
    if (m.city->indoor(p_enu)) {
        return 0;
    }
    std::vector<double> local;
    const std::vector<double>& excess = m.excessAt(p_enu, local);
    return static_cast<int>(std::count(excess.begin(), excess.end(), 0.0));
}

int CityRangingEpoch::strongSignalCount() const {
    int n = 0;
    for (const auto& row : impl_->rows) {
        n += row.snr > 0.0 && cityLineOfSightProbability(row.snr, row.elevation) > 0.5;
    }
    return n;
}

double CityRangingEpoch::strongSignalFraction() const {
    int with_cno = 0;
    for (const auto& row : impl_->rows) {
        with_cno += row.snr > 0.0;
    }
    return with_cno > 0 ? static_cast<double>(strongSignalCount()) / with_cno : 0.0;
}

}  // namespace libgnss
