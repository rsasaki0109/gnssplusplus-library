// Urban RTK data simulator: a rover drives a route through a 3D city model
// (PLATEAU / CityGML LOD1) and a base station sits in the open nearby. Every
// satellite is ray-traced at every epoch through the building walls
// (models::CityModel::paths): a line-of-sight satellite is tracked with
// thermal noise and a small composite multipath error, a satellite behind a
// wall is tracked on its shortest wall reflection (its code AND carrier carry
// the whole excess path, as a receiver locked on the echo sees it), and a
// satellite with neither is not tracked. Writes base/rover RINEX 3, the
// ground truth in the PPC `reference.csv` layout and the true LOS/NLOS state
// of every tracked rover satellite as a `tow,sat,los_prob` CSV (the oracle of
// `gnss solve --nlos-weights`). See docs/city_rtk_integrity.md.
#include "cli_numbers.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/signals.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/models/city_model.hpp>
#include <libgnss++/models/ionosphere.hpp>
#include <libgnss++/models/troposphere.hpp>

namespace {

using libgnss::GNSSSystem;
using libgnss::GNSSTime;
using libgnss::SatelliteId;
using libgnss::SignalType;
using libgnss::Vector3d;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kC = 299792458.0;

struct Options {
    std::string nav_path;
    std::string city_path;
    std::string out_dir;
    double lat = 0.0;
    double lon = 0.0;
    bool has_center = false;
    std::vector<Vector3d> route;  // ENU waypoints (z ignored)
    std::string trajectory_path;  // instead of the route: where the rover is and when
    double speed_mps = 8.0;
    double rate_hz = 5.0;
    double duration_s = 0.0;  // 0: one pass of the route
    int week = 0;
    double tow = -1.0;
    Vector3d base_enu = Vector3d(0.0, 0.0, 0.0);
    bool has_base = false;
    double antenna_height_m = 1.8;
    double geoid_height_m = 36.7;
    double mask_deg = 10.0;
    std::string systems = "GEJ";
    unsigned seed = 1;
    bool no_multipath = false;
    bool no_nlos = false;       // what-if: echoes are not tracked
    bool no_lock_breaks = false;  // what-if: the carrier count survives a gap
    double lost_per_s = 0.0;    // a rover satellite is lost, and comes back at return_per_s
    double slip_per_s = 0.0;    // its carrier count breaks without a gap
    double return_per_s = 0.0;
    bool open_sky = false;      // what-if: no buildings
    bool quiet = false;
    std::string rays_path;
};

void printUsage(const char* program) {
    std::cout
        << "Usage: " << program
        << " --nav <nav.rnx> --city-model <gml> --center <lat> <lon> --route <x,y;x,y;...>\n"
        << "       --start <week> <tow> --out-dir <dir> [options]\n"
        << "   or: ... --trajectory <csv> --start <week> <tow> ... instead of --route\n"
        << "Simulate base and rover RINEX for RTK in a 3D city: the rover drives the route\n"
        << "(ENU metres from --center) as a loop with rounded corners, every satellite is ray-traced through the buildings.\n"
        << "Writes <dir>/rover.obs, base.obs, reference.csv (truth, PPC layout),\n"
        << "nlos_truth.csv (tow,sat,los_prob of every tracked rover satellite).\n"
        << "Options:\n"
        << "  --speed <m/s>              Rover speed along the route (default: 8)\n"
        << "  --trajectory <csv>         Drive a recorded or planned track, stops included, instead of\n"
        << "                             --route / --speed: \"seconds,lat,lon\" per line, seconds from\n"
        << "                             --start. The antenna is --antenna-height above the street;\n"
        << "                             on a bridge give its ellipsoidal height (m) as a 4th column.\n"
        << "                             Points inside a building have no signal\n"
        << "  --rate <Hz>                Epoch rate (default: 5)\n"
        << "  --duration <s>             Simulated time (default: one lap)\n"
        << "  --base <x> <y> <up>        Base antenna, ENU metres (default: route start, 60 m up);\n"
        << "                             the base sees every satellite above the mask\n"
        << "  --antenna-height <m>       Rover antenna above the ground (default: 1.8)\n"
        << "  --geoid-height <m>         Geoid height added to the model (default: 36.7)\n"
        << "  --elevation-mask-deg <deg> (default: 10)\n"
        << "  --systems <letters>        Among G E J (default: GEJ)\n"
        << "  --seed <n>                 Noise and ambiguity seed (default: 1)\n"
        << "  --no-multipath             No composite multipath on line-of-sight signals\n"
        << "  --without <cause>          What if one cause of trouble were gone (repeatable):\n"
        << "                             nlos (a satellite behind a wall is lost, not tracked on its\n"
        << "                             echo), lock-breaks (the carrier count goes on after a gap),\n"
        << "                             buildings (open sky on the same track)\n"
        << "  --lock-loss <a> <b> <c>    How well the rover's receiver holds a satellite: lost a times a\n"
        << "                             second, back c times a second, and b breaks a second of the\n"
        << "                             carrier count without a gap, independent for every satellite\n"
        << "                             (default: only what the buildings do)\n"
        << "  --rays-csv <path>          Also write every tracked rover satellite's ray per epoch\n"
        << "                             (tow,sat,azimuth_deg,elevation_deg,los,reflection E/N/U),\n"
        << "                             for drawing\n"
        << "  --quiet                    No summary\n";
}

[[noreturn]] void argumentError(const std::string& message, const char* program) {
    std::cerr << "Argument error: " << message << "\n\n";
    printUsage(program);
    std::exit(1);
}

std::vector<Vector3d> parseRoute(const std::string& text) {
    std::vector<Vector3d> out;
    std::stringstream ss(text);
    std::string item;
    while (std::getline(ss, item, ';')) {
        if (item.empty()) continue;
        const auto comma = item.find(',');
        if (comma == std::string::npos) throw std::invalid_argument("route point needs x,y: " + item);
        out.emplace_back(std::stod(item.substr(0, comma)), std::stod(item.substr(comma + 1)), 0.0);
    }
    return out;
}

Options parseArguments(int argc, char* argv[]) {
    Options o;
    const auto parseDouble = [](const char* v, const std::string& opt) { return libgnss_apps::optionDouble(opt, v); };
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto need = [&](int n) {
            if (i + n >= argc) argumentError(arg + " needs " + std::to_string(n) + " value(s)", argv[0]);
        };
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--nav") {
            need(1);
            o.nav_path = argv[++i];
        } else if (arg == "--city-model") {
            need(1);
            o.city_path = argv[++i];
        } else if (arg == "--out-dir") {
            need(1);
            o.out_dir = argv[++i];
        } else if (arg == "--center") {
            need(2);
            o.lat = parseDouble(argv[++i], "--center");
            o.lon = parseDouble(argv[++i], "--center");
            o.has_center = true;
        } else if (arg == "--route") {
            need(1);
            o.route = parseRoute(argv[++i]);
        } else if (arg == "--trajectory") {
            need(1);
            o.trajectory_path = argv[++i];
        } else if (arg == "--start") {
            need(2);
            o.week = static_cast<int>(parseDouble(argv[++i], "--start"));
            o.tow = parseDouble(argv[++i], "--start");
        } else if (arg == "--speed") {
            need(1);
            o.speed_mps = parseDouble(argv[++i], "--speed");
        } else if (arg == "--rate") {
            need(1);
            o.rate_hz = parseDouble(argv[++i], "--rate");
        } else if (arg == "--duration") {
            need(1);
            o.duration_s = parseDouble(argv[++i], "--duration");
        } else if (arg == "--base") {
            need(3);
            o.base_enu.x() = parseDouble(argv[++i], "--base");
            o.base_enu.y() = parseDouble(argv[++i], "--base");
            o.base_enu.z() = parseDouble(argv[++i], "--base");
            o.has_base = true;
        } else if (arg == "--antenna-height") {
            need(1);
            o.antenna_height_m = parseDouble(argv[++i], "--antenna-height");
        } else if (arg == "--geoid-height") {
            need(1);
            o.geoid_height_m = parseDouble(argv[++i], "--geoid-height");
        } else if (arg == "--elevation-mask-deg") {
            need(1);
            o.mask_deg = parseDouble(argv[++i], "--elevation-mask-deg");
        } else if (arg == "--systems") {
            need(1);
            o.systems = argv[++i];
        } else if (arg == "--seed") {
            need(1);
            o.seed = static_cast<unsigned>(parseDouble(argv[++i], "--seed"));
        } else if (arg == "--no-multipath") {
            o.no_multipath = true;
        } else if (arg == "--without") {
            need(1);
            const std::string cause = argv[++i];
            if (cause == "nlos") {
                o.no_nlos = true;
            } else if (cause == "lock-breaks") {
                o.no_lock_breaks = true;
            } else if (cause == "buildings") {
                o.open_sky = true;
            } else {
                argumentError("--without takes nlos, lock-breaks or buildings", argv[0]);
            }
        } else if (arg == "--lock-loss") {
            need(3);
            o.lost_per_s = parseDouble(argv[++i], "--lock-loss");
            o.slip_per_s = parseDouble(argv[++i], "--lock-loss");
            o.return_per_s = parseDouble(argv[++i], "--lock-loss");
            if (o.lost_per_s < 0.0 || o.slip_per_s < 0.0 || !(o.return_per_s > 0.0)) {
                argumentError("--lock-loss needs rates of at least 0 and a positive return rate", argv[0]);
            }
        } else if (arg == "--rays-csv") {
            need(1);
            o.rays_path = argv[++i];
        } else if (arg == "--quiet") {
            o.quiet = true;
        } else {
            argumentError("unknown argument " + arg, argv[0]);
        }
    }
    if (o.nav_path.empty() || o.city_path.empty() || o.out_dir.empty()) {
        argumentError("--nav, --city-model and --out-dir are required", argv[0]);
    }
    if (!o.has_center) argumentError("--center is required", argv[0]);
    if (!o.trajectory_path.empty() && !o.route.empty()) {
        argumentError("--route and --trajectory exclude each other", argv[0]);
    }
    if (o.trajectory_path.empty() && o.route.size() < 2) {
        argumentError("--route needs at least two points", argv[0]);
    }
    if (o.tow < 0.0 || o.week <= 0) argumentError("--start <week> <tow> is required", argv[0]);
    if (!(o.speed_mps > 0.0) || !(o.rate_hz > 0.0) || o.rate_hz > 20.0) {
        argumentError("--speed must be positive and --rate in (0, 20]", argv[0]);
    }
    for (char c : o.systems) {
        if (std::string("GEJ").find(c) == std::string::npos) {
            argumentError("--systems takes letters among G E J", argv[0]);
        }
    }
    return o;
}

char systemLetter(GNSSSystem s) {
    switch (s) {
        case GNSSSystem::GPS: return 'G';
        case GNSSSystem::Galileo: return 'E';
        case GNSSSystem::QZSS: return 'J';
        default: return '?';
    }
}

std::vector<SignalType> signalsOf(GNSSSystem s) {
    switch (s) {
        case GNSSSystem::GPS: return {SignalType::GPS_L1CA, SignalType::GPS_L2C};
        case GNSSSystem::Galileo: return {SignalType::GAL_E1, SignalType::GAL_E5A};
        case GNSSSystem::QZSS: return {SignalType::QZS_L1CA, SignalType::QZS_L2C};
        default: return {};
    }
}

// Position along a closed loop driven at constant speed: the waypoints, back
// to the first, with every corner rounded (quadratic Bezier between points
// `kCornerM` before and after it) so the velocity, and with it the Doppler,
// stays continuous.
struct Route {
    static constexpr double kCornerM = 8.0;
    std::vector<Vector3d> points;
    std::vector<double> cumulative;
    double length = 0.0;

    explicit Route(std::vector<Vector3d> waypoints) {
        if ((waypoints.front() - waypoints.back()).head<2>().norm() < 1e-6) waypoints.pop_back();
        const std::size_t n = waypoints.size();
        for (std::size_t i = 0; i < n; ++i) {
            const Vector3d& prev = waypoints[(i + n - 1) % n];
            const Vector3d& p = waypoints[i];
            const Vector3d& next = waypoints[(i + 1) % n];
            const double r_in = std::min(kCornerM, 0.45 * (p - prev).head<2>().norm());
            const double r_out = std::min(kCornerM, 0.45 * (next - p).head<2>().norm());
            const Vector3d a = p + r_in * (prev - p).normalized();
            const Vector3d c = p + r_out * (next - p).normalized();
            for (int k = 0; k <= 16; ++k) {
                const double u = k / 16.0;
                points.push_back((1 - u) * (1 - u) * a + 2 * u * (1 - u) * p + u * u * c);
            }
        }
        points.push_back(points.front());
        cumulative.push_back(0.0);
        for (std::size_t i = 1; i < points.size(); ++i) {
            length += (points[i] - points[i - 1]).head<2>().norm();
            cumulative.push_back(length);
        }
    }

    Vector3d at(double distance) const {
        const double d = std::fmod(distance, length);
        const auto it = std::lower_bound(cumulative.begin() + 1, cumulative.end() - 1, d);
        const std::size_t i = static_cast<std::size_t>(it - cumulative.begin());
        const double seg = cumulative[i] - cumulative[i - 1];
        const double f = seg > 0.0 ? (d - cumulative[i - 1]) / seg : 0.0;
        return points[i - 1] + f * (points[i] - points[i - 1]);
    }
};

// Position along a recorded or planned track: "seconds,lat,lon" lines, linear
// in between. Heights come from the city model (standOn), or from a fourth
// column: the model's ground is the street, also where the track is on a bridge.
struct Trajectory {
    std::vector<double> seconds;
    std::vector<Vector3d> points;
    bool has_height = false;

    Trajectory(const std::string& path, double lat0, double lon0) {
        std::ifstream in(path);
        if (!in) throw std::runtime_error("cannot read " + path);
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty() || line == "\r") continue;
            double t = 0.0;
            double lat = 0.0;
            double lon = 0.0;
            double height = 0.0;
            const int cells = std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf", &t, &lat, &lon, &height);
            if (cells < 3) {
                if (points.empty() && std::isalpha(static_cast<unsigned char>(line[0]))) continue;  // header
                throw std::runtime_error(path + ": expected seconds,lat,lon: " + line);
            }
            if (points.empty()) has_height = cells == 4;
            if (has_height != (cells == 4)) {
                throw std::runtime_error(path + ": a height on every line or on none: " + line);
            }
            if (!seconds.empty() && !(t > seconds.back())) {
                throw std::runtime_error(path + ": the times must increase: " + line);
            }
            seconds.push_back(t);
            const Vector3d enu = libgnss::ecef2enu(libgnss::geodetic2ecef(lat * kDeg, lon * kDeg, height) -
                                                       libgnss::geodetic2ecef(lat0 * kDeg, lon0 * kDeg, 0.0),
                                                   lat0 * kDeg, lon0 * kDeg);
            points.emplace_back(enu.x(), enu.y(), has_height ? enu.z() : 0.0);
        }
        if (points.size() < 2) throw std::runtime_error(path + ": needs at least two points");
    }

    // Antenna height at every point: the model's ground, which it knows only
    // near buildings, carried along the track where it has none, and averaged
    // over 10 m to each side so that its raster steps do not shake the rover.
    void standOn(const libgnss::models::CityModel& city, double antenna_height_m) {
        const std::size_t n = points.size();
        std::vector<double> ground(n);
        std::vector<double> along(n, 0.0);
        std::size_t known = n;
        for (std::size_t i = 0; i < n; ++i) {
            if (i) along[i] = along[i - 1] + (points[i] - points[i - 1]).head<2>().norm();
            ground[i] = city.groundUp(points[i].x(), points[i].y());
            if (!std::isfinite(ground[i])) {
                if (known < n) ground[i] = ground[known];
                continue;
            }
            if (known == n) std::fill(ground.begin(), ground.begin() + static_cast<std::ptrdiff_t>(i), ground[i]);
            known = i;
        }
        if (known == n) throw std::runtime_error("no building of the city model is near the trajectory");
        std::vector<double> sum(n + 1, 0.0);
        for (std::size_t i = 0; i < n; ++i) sum[i + 1] = sum[i] + ground[i];
        for (std::size_t i = 0; i < n; ++i) {
            const auto a = std::lower_bound(along.begin(), along.end(), along[i] - 10.0) - along.begin();
            const auto b = std::upper_bound(along.begin(), along.end(), along[i] + 10.0) - along.begin();
            points[i].z() = (sum[static_cast<std::size_t>(b)] - sum[static_cast<std::size_t>(a)]) /
                                static_cast<double>(b - a) + antenna_height_m;
        }
    }

    Vector3d at(double t) const {
        if (t <= seconds.front()) return points.front();
        if (t >= seconds.back()) return points.back();
        const std::size_t i = static_cast<std::size_t>(
            std::upper_bound(seconds.begin(), seconds.end(), t) - seconds.begin());
        const double f = (t - seconds[i - 1]) / (seconds[i] - seconds[i - 1]);
        return points[i - 1] + f * (points[i] - points[i - 1]);
    }
};

struct SatState {
    Vector3d pos = Vector3d::Zero();
    double clock_s = 0.0;
    bool ok = false;
};

// Satellite position (rotated into the ECEF frame at reception) and clock
// for a receiver at `rx` receiving at `t`; light-time iterated.
SatState satelliteFor(const libgnss::NavigationData& nav, const SatelliteId& sat,
                      const GNSSTime& t, const Vector3d& rx) {
    SatState s;
    double tau = 0.075;
    for (int iter = 0; iter < 4; ++iter) {
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        if (!nav.calculateSatelliteState(sat, t - tau, pos, vel, clk, drift) || pos.norm() < 1e6) {
            return s;
        }
        const double theta = libgnss::constants::OMEGA_E * tau;
        s.pos = Vector3d(std::cos(theta) * pos.x() + std::sin(theta) * pos.y(),
                         -std::sin(theta) * pos.x() + std::cos(theta) * pos.y(), pos.z());
        s.clock_s = clk;
        tau = (s.pos - rx).norm() / kC;
    }
    s.ok = true;
    return s;
}

struct Arc {
    bool tracked = false;
    bool lost = false;  // by the receiver (--lock-loss)
    std::map<SignalType, double> ambiguity_cycles;
};

struct Ray {
    std::string sat;
    double azimuth = 0.0;
    double elevation = 0.0;
    bool los = true;
    Vector3d reflection = Vector3d::Zero();
};

struct EpochCounts {
    int los = 0;
    int nlos = 0;
    int blocked = 0;
};

class Simulator {
public:
    Simulator(const Options& o, const libgnss::NavigationData& nav, const libgnss::models::CityModel& city)
        : o_(o), nav_(nav), city_(city), rng_(o.seed), lock_rng_(o.seed + 7919u) {}

    // Observations of one receiver at `t`; with `city_paths` false every
    // satellite above the mask is line of sight (the base).
    libgnss::ObservationData observe(const GNSSTime& t, const Vector3d& rx_ecef, double clock_m,
                                     const Vector3d& rx_velocity, double clock_rate_mps,
                                     bool city_paths, const Vector3d& rx_enu, const Vector3d& rx_enu_next,
                                     std::map<std::string, Arc>& arcs,
                                     std::vector<std::pair<std::string, bool>>* states,
                                     EpochCounts* counts, std::vector<Ray>* rays = nullptr) {
        libgnss::ObservationData obs(t);
        obs.receiver_position = rx_ecef;
        double lat = 0.0;
        double lon = 0.0;
        double h = 0.0;
        libgnss::ecef2geodetic(rx_ecef, lat, lon, h);
        std::vector<SatelliteId> sats;
        for (const auto& [sat, ephs] : nav_.ephemeris_data) {
            if (o_.systems.find(systemLetter(sat.system)) == std::string::npos || ephs.empty()) continue;
            sats.push_back(sat);
        }
        std::sort(sats.begin(), sats.end());
        for (const auto& sat : sats) {
            const std::string id = sat.toString();
            const SatState s = satelliteFor(nav_, sat, t, rx_ecef);
            Arc& arc = arcs[id];
            if (!s.ok) {
                arc.tracked = false;
                continue;
            }
            const auto geom = nav_.calculateGeometry(rx_ecef, s.pos);
            if (geom.elevation < o_.mask_deg * kDeg) {
                arc.tracked = false;
                continue;
            }
            bool los = true;
            Vector3d reflection_point = Vector3d::Zero();
            double excess = 0.0;
            double excess_rate = 0.0;  // of the tracked reflection, m/s
            double mp_excess = -1.0;   // a reflection next to a direct path
            if (city_paths) {
                const auto paths = city_.paths(rx_enu, geom.azimuth, geom.elevation, 1, 150.0, true);
                los = paths.los;
                if (!los) {
                    if (paths.reflections.empty() || o_.no_nlos) {
                        arc.tracked = false;
                        if (counts) ++counts->blocked;
                        continue;
                    }
                    excess = paths.reflections.front().excess_m;
                    reflection_point = paths.reflections.front().point_enu;
                    // The receiver tracks the echo, so its Doppler follows the
                    // reflected path length (0.5 s ahead, same wall).
                    const auto next = city_.paths(rx_enu_next, geom.azimuth, geom.elevation, 1, 150.0, true);
                    if (!next.los && !next.reflections.empty() &&
                        std::abs(next.reflections.front().excess_m - excess) < 10.0) {
                        excess_rate = (next.reflections.front().excess_m - excess) / 0.5;
                    }
                } else if (!paths.reflections.empty()) {
                    mp_excess = paths.reflections.front().excess_m;
                }
            }
            // The rover's receiver (the base has no states) loses lock by itself, on top
            // of what the buildings do.
            if (states && (o_.lost_per_s > 0.0 || o_.slip_per_s > 0.0)) {
                const auto happens = [&](double per_s) {
                    return uniform_(lock_rng_) < 1.0 - std::exp(-per_s / o_.rate_hz);
                };
                arc.lost = arc.lost ? !happens(o_.return_per_s) : happens(o_.lost_per_s);
                if (arc.lost || happens(o_.slip_per_s)) {
                    arc.tracked = false;
                }
                if (arc.lost) {
                    continue;
                }
            }
            if (counts) ++(los ? counts->los : counts->nlos);
            if (states) states->emplace_back(id, los);
            if (rays) rays->push_back({id, geom.azimuth, geom.elevation, los, reflection_point});
            const bool new_arc = !arc.tracked && !(o_.no_lock_breaks && !arc.ambiguity_cycles.empty());
            arc.tracked = true;

            const double range = (s.pos - rx_ecef).norm();
            const double tropo = libgnss::models::tropDelaySaastamoinen(rx_ecef, geom.elevation);
            const double iono_l1 =
                nav_.ionosphere_model.valid
                    ? libgnss::models::ionoDelayKlobuchar(lat, lon, geom.azimuth, geom.elevation, t.tow,
                                                          nav_.ionosphere_model.alpha,
                                                          nav_.ionosphere_model.beta)
                    : 0.0;
            // Range rate for the Doppler, from the geometry 0.5 s apart
            // (satellite and receiver motion), plus the receiver clock rate.
            const Vector3d rx_next = rx_ecef + 0.5 * rx_velocity;
            const SatState s2 = satelliteFor(nav_, sat, t + 0.5, rx_next);
            const double range_rate =
                (s2.ok ? ((s2.pos - rx_next).norm() - range) / 0.5 : 0.0) + clock_rate_mps + excess_rate;
            const double sin_el = std::max(std::sin(geom.elevation), 0.1);
            const double snr = los ? 38.0 + 12.0 * sin_el : 30.0 + 4.0 * sin_el;
            for (SignalType sig : signalsOf(sat.system)) {
                const double f = libgnss::signalFrequencyHz(sig);
                const double lambda = kC / f;
                const double f1 = libgnss::signalFrequencyHz(SignalType::GPS_L1CA);
                const double iono = iono_l1 * (f1 / f) * (f1 / f);
                if (new_arc || arc.ambiguity_cycles.count(sig) == 0) {
                    arc.ambiguity_cycles[sig] = std::floor(uniform_(rng_) * 2.0e6) - 1.0e6;
                }
                const double code_sigma = (los ? 0.25 : 1.0) / std::sqrt(sin_el);
                const double phase_sigma = los ? 0.003 / std::sqrt(sin_el) : 0.01;
                double code_mp = 0.0;
                double phase_mp = 0.0;
                if (los && mp_excess >= 0.0 && !o_.no_multipath) {
                    // A reflection 0.3x the direct amplitude: the composite
                    // carrier is pulled by atan(a sin / (1 + a cos)) of the
                    // relative phase, the code by up to a fraction of the
                    // excess (bounded by the chip spacing).
                    const double a = 0.3;
                    const double psi = 2.0 * kPi * mp_excess / lambda;
                    phase_mp = lambda / (2.0 * kPi) * std::atan2(a * std::sin(psi), 1.0 + a * std::cos(psi));
                    code_mp = a * std::min(mp_excess, 15.0) * std::cos(psi) / (1.0 + a);
                }
                const double sat_clock_m = kC * s.clock_s;
                libgnss::Observation ob(sat, sig);
                ob.pseudorange = range + clock_m - sat_clock_m + tropo + iono + excess + code_mp +
                                 code_sigma * gauss_(rng_);
                ob.carrier_phase = (range + clock_m - sat_clock_m + tropo - iono + excess + phase_mp +
                                    phase_sigma * gauss_(rng_)) /
                                       lambda +
                                   arc.ambiguity_cycles[sig];
                ob.doppler = -range_rate / lambda + 0.05 * gauss_(rng_);
                ob.snr = snr + gauss_(rng_);
                ob.has_pseudorange = ob.has_carrier_phase = ob.has_doppler = true;
                ob.valid = true;
                ob.lli = new_arc ? 1 : 0;
                ob.loss_of_lock = new_arc;
                obs.addObservation(ob);
            }
        }
        return obs;
    }

private:
    const Options& o_;
    const libgnss::NavigationData& nav_;
    const libgnss::models::CityModel& city_;
    std::mt19937 rng_;
    std::mt19937 lock_rng_;
    std::normal_distribution<double> gauss_{0.0, 1.0};
    std::uniform_real_distribution<double> uniform_{0.0, 1.0};
};

libgnss::io::RINEXReader::RINEXHeader obsHeader(const std::string& marker, const Vector3d& approx,
                                                double interval) {
    libgnss::io::RINEXReader::RINEXHeader h;
    h.version = 3.04;
    h.file_type = libgnss::io::RINEXReader::FileType::OBSERVATION;
    h.satellite_system = "M";
    h.program = "gnss_city_rtk_sim";
    h.date = "19800106 000000 UTC";  // fixed, so a run is byte-reproducible
    h.marker_name = marker;
    h.receiver_type = "SIMULATED";
    h.antenna_type = "SIMULATED";
    h.approximate_position = approx;
    h.has_approximate_position = true;
    h.interval = interval;
    return h;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        Options o = parseArguments(argc, argv);
        libgnss::NavigationData nav;
        libgnss::io::RINEXReader reader;
        if (!reader.open(o.nav_path) || !reader.readNavigationData(nav)) {
            std::cerr << "Error: cannot read navigation file " << o.nav_path << "\n";
            return 1;
        }
        // Model frame at the centre, height 0: ENU up is the ellipsoidal height.
        const auto city =
            libgnss::models::CityModel::loadCityGml(o.city_path, o.lat, o.lon, 0.0, o.geoid_height_m, 0.0);
        if (city.buildingCount() == 0) {
            std::cerr << "Error: no LOD1 building in " << o.city_path << "\n";
            return 1;
        }
        const auto ground = [&](double x, double y) {
            const double g = city.groundUp(x, y);
            return std::isfinite(g) ? g : 0.0;
        };
        std::function<Vector3d(double)> position;  // ENU of the rover, seconds from the start
        double length = 0.0;
        double full_duration = 0.0;
        if (!o.trajectory_path.empty()) {
            const auto track = std::make_shared<Trajectory>(o.trajectory_path, o.lat, o.lon);
            for (std::size_t i = 1; i < track->points.size(); ++i) {
                length += (track->points[i] - track->points[i - 1]).head<2>().norm();
            }
            if (!track->has_height) track->standOn(city, o.antenna_height_m);
            full_duration = track->seconds.back();
            position = [track](double t) { return track->at(t); };
        } else {
            for (auto& p : o.route) {
                p.z() = ground(p.x(), p.y()) + o.antenna_height_m;
                if (city.indoor(p)) {
                    std::cerr << "Error: route point " << p.x() << "," << p.y() << " is inside a building\n";
                    return 1;
                }
            }
            const auto route = std::make_shared<Route>(o.route);
            for (double d = 0.0; d < route->length; d += 1.0) {
                const Vector3d p = route->at(d);
                if (city.indoor(p)) {
                    std::cerr << "Error: the route goes through a building at " << p.x() << "," << p.y() << "\n";
                    return 1;
                }
            }
            length = route->length;
            full_duration = route->length / o.speed_mps;
            const double speed = o.speed_mps;
            position = [route, speed](double t) { return route->at(speed * t); };
        }
        const Vector3d start = o.route.empty() ? position(0.0) : o.route.front();
        if (!o.has_base) {
            o.base_enu = Vector3d(start.x(), start.y(), start.z() + 60.0);
        }
        const Vector3d base_ecef = city.toEcef(o.base_enu);
        const double duration = o.duration_s > 0.0 ? o.duration_s : full_duration;
        const int epochs = static_cast<int>(std::floor(duration * o.rate_hz + 1e-9)) + 1;

        std::filesystem::create_directories(o.out_dir);
        const std::string dir = o.out_dir + "/";
        libgnss::io::RINEXWriter rover_writer;
        libgnss::io::RINEXWriter base_writer;
        rover_writer.setCheckpointInterval(-1.0);
        base_writer.setCheckpointInterval(-1.0);
        if (!rover_writer.createObservationFile(dir + "rover.obs",
                                                obsHeader("ROVER", city.toEcef(start), 1.0 / o.rate_hz)) ||
            !base_writer.createObservationFile(dir + "base.obs", obsHeader("BASE", base_ecef, 1.0 / o.rate_hz))) {
            std::cerr << "Error: cannot create the observation files in " << o.out_dir << "\n";
            return 1;
        }
        std::ofstream reference(dir + "reference.csv");
        std::ofstream truth(dir + "nlos_truth.csv");
        reference << "GPS TOW (s),GPS Week,Latitude (deg),Longitude (deg),Ellipsoid Height (m),"
                     "ECEF X (m),ECEF Y (m),ECEF Z (m),East (m),North (m),Up (m)\n";
        truth << "tow,sat,los_prob\n";
        std::ofstream rays_out;
        if (!o.rays_path.empty()) {
            rays_out.open(o.rays_path);
            rays_out << "tow,sat,azimuth_deg,elevation_deg,los,refl_e,refl_n,refl_u\n" << std::fixed;
        }
        reference << std::fixed;
        truth << std::fixed;

        Simulator sim(o, nav, city);
        std::map<std::string, Arc> rover_arcs;
        std::map<std::string, Arc> base_arcs;
        // Receiver clocks: offset, drift and a slow wander (metres).
        const auto clock_m = [](double t, double c0, double drift, double period) {
            return c0 + drift * t + 3.0 * std::sin(2.0 * kPi * t / period);
        };
        const auto clock_rate = [](double t, double drift, double period) {
            return drift + 3.0 * 2.0 * kPi / period * std::cos(2.0 * kPi * t / period);
        };
        EpochCounts total;
        for (int k = 0; k < epochs; ++k) {
            const double dt = k / o.rate_hz;
            const GNSSTime t = GNSSTime(o.week, o.tow) + dt;
            const Vector3d enu = position(dt);
            const Vector3d rover_ecef = city.toEcef(enu);
            const Vector3d rover_velocity =
                (city.toEcef(position(dt + 0.05)) - city.toEcef(position(dt - 0.05))) /
                0.1;
            std::vector<std::pair<std::string, bool>> states;
            std::vector<Ray> rays;
            EpochCounts counts;
            const auto rover = sim.observe(t, rover_ecef, clock_m(dt, 1500.0, 0.12, 97.0), rover_velocity,
                                           clock_rate(dt, 0.12, 97.0), !o.open_sky, enu, position(dt + 0.5),
                                           rover_arcs, &states, &counts, &rays);
            const auto base = sim.observe(t, base_ecef, clock_m(dt, -800.0, -0.05, 131.0), Vector3d::Zero(),
                                          clock_rate(dt, -0.05, 131.0), false, o.base_enu, o.base_enu, base_arcs, nullptr,
                                          nullptr);
            rover_writer.writeObservationEpoch(rover);
            base_writer.writeObservationEpoch(base);
            total.los += counts.los;
            total.nlos += counts.nlos;
            total.blocked += counts.blocked;

            double lat = 0.0;
            double lon = 0.0;
            double h = 0.0;
            libgnss::ecef2geodetic(rover_ecef, lat, lon, h);
            reference << std::setprecision(3) << t.tow << "," << t.week << "," << std::setprecision(9)
                      << lat / kDeg << "," << lon / kDeg << "," << std::setprecision(4) << h << ","
                      << rover_ecef.x() << "," << rover_ecef.y() << "," << rover_ecef.z() << ","
                      << enu.x() << "," << enu.y() << "," << enu.z() << "\n";
            for (const auto& r : rays) {
                if (!rays_out.is_open()) break;
                rays_out << std::setprecision(3) << t.tow << "," << r.sat << "," << std::setprecision(2)
                         << r.azimuth / kDeg << "," << r.elevation / kDeg << "," << (r.los ? 1 : 0) << ","
                         << r.reflection.x() << "," << r.reflection.y() << "," << r.reflection.z() << "\n";
            }
            for (const auto& [id, los] : states) {
                truth << std::setprecision(3) << t.tow << "," << id << "," << (los ? "1.0" : "0.0") << "\n";
            }
        }
        if (!rover_writer.close() || !base_writer.close()) {
            std::cerr << "Error: cannot write the observation files\n";
            return 1;
        }
        if (!o.quiet) {
            const double n = std::max(1, total.los + total.nlos + total.blocked);
            std::cout << "Simulated " << epochs << " epochs, route " << std::setprecision(1) << std::fixed
                      << length << " m, " << city.buildingCount() << " buildings\n"
                      << "Rover satellite-epochs: LOS " << total.los << " (" << 100.0 * total.los / n
                      << "%), NLOS " << total.nlos << " (" << 100.0 * total.nlos / n << "%), blocked "
                      << total.blocked << " (" << 100.0 * total.blocked / n << "%)\n"
                      << "Wrote " << dir << "{rover.obs,base.obs,reference.csv,nlos_truth.csv}\n";
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
