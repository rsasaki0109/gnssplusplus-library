// Street-level GNSS visibility map over a 3D city model: for every point of a
// grid around a place and every time step, how many satellites have line of
// sight past the buildings, and the PDOP they give (docs/city_visibility.md).
// At one point, or along a route, it can also ray-trace every satellite.
#include "cli_numbers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/navigation.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/models/city_model.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr int kSkylineBins = 360;
// GPS - UTC since 2017-01-01.
constexpr int kLeapSeconds = 18;

struct Options {
    std::string nav_path;
    std::string city_path;
    std::string out_path;
    std::string point_json_path;
    std::string track_csv_path;
    std::string track_json_path;
    double lat = 0.0;
    double lon = 0.0;
    bool has_center = false;
    double point_lat = 0.0;
    double point_lon = 0.0;
    bool has_point = false;
    bool paths = false;
    double radius_m = 200.0;
    double step_m = 5.0;
    double antenna_height_m = 1.5;
    double geoid_height_m = 36.7;
    double mask_deg = 10.0;
    std::string systems = "GRECJ";
    std::string start;  // YYYY-MM-DDTHH:MM (UTC)
    double hours = 24.0;
    double interval_min = 60.0;
    double kepler_age_h = 6.0;
    double glonass_age_h = 1.0;
    bool quiet = false;
};

void printUsage(const char* program_name) {
    std::cout
        << "Usage: " << program_name
        << " --nav <nav.rnx> --city-model <gml> --center <lat> <lon> --out <grid.json> [options]\n"
        << "Street-level visibility map: line-of-sight satellites and PDOP on a grid around\n"
        << "--center, past the LOD1 buildings of a PLATEAU CityGML file, at every time step.\n"
        << "Options:\n"
        << "  --radius <m>                     Grid radius around the centre (default: 200)\n"
        << "  --step <m>                       Grid spacing (default: 5)\n"
        << "  --antenna-height <m>             Antenna above the ground (default: 1.5)\n"
        << "  --geoid-height <m>               Geoid height added to the model's heights (default: 36.7)\n"
        << "  --elevation-mask-deg <deg>       Elevation mask (default: 10)\n"
        << "  --systems <letters>              Constellations among G R E C J (default: GRECJ)\n"
        << "  --start <YYYY-MM-DDTHH:MM>       First time step, UTC (default: 00:00 UTC of the day\n"
        << "                                   of the median GPS ephemeris)\n"
        << "  --hours <h>                      Time span (default: 24)\n"
        << "  --interval-min <min>             Time step (default: 60)\n"
        << "  --max-ephemeris-age-h <h>        Keplerian ephemeris age limit (default: 6)\n"
        << "  --max-glonass-age-h <h>          GLONASS ephemeris age limit (default: 1)\n"
        << "  --point <lat> <lon>              Also write the skyline and satellites at one point\n"
        << "  --point-json <path>              ... to this file (needs --point)\n"
        << "  --paths                          At the point, also ray-trace every satellite (line of\n"
        << "                                   sight and wall reflections) and the position error\n"
        << "                                   that tracking the NLOS reflections gives\n"
        << "  --track-csv <path>               A route: one \"lat,lon\" point per line (at most 5000)\n"
        << "  --track-json <path>              Ray-trace every satellite at every route point, as\n"
        << "                                   --paths does at --point, to this file\n"
        << "  --quiet                          Suppress stdout summary\n"
        << "  -h, --help                       Show this help\n";
}

[[noreturn]] void argumentError(const std::string& message, const char* program_name) {
    std::cerr << "Argument error: " << message << "\n\n";
    printUsage(program_name);
    std::exit(1);
}

Options parseArguments(int argc, char* argv[]) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto number = [&](int k) { return libgnss_apps::optionDouble(arg, argv[i + k]); };
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--nav" && i + 1 < argc) {
            o.nav_path = argv[++i];
        } else if (arg == "--city-model" && i + 1 < argc) {
            o.city_path = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            o.out_path = argv[++i];
        } else if (arg == "--point-json" && i + 1 < argc) {
            o.point_json_path = argv[++i];
        } else if (arg == "--track-csv" && i + 1 < argc) {
            o.track_csv_path = argv[++i];
        } else if (arg == "--track-json" && i + 1 < argc) {
            o.track_json_path = argv[++i];
        } else if (arg == "--paths") {
            o.paths = true;
        } else if (arg == "--center" && i + 2 < argc) {
            o.lat = number(1);
            o.lon = number(2);
            o.has_center = true;
            i += 2;
        } else if (arg == "--point" && i + 2 < argc) {
            o.point_lat = number(1);
            o.point_lon = number(2);
            o.has_point = true;
            i += 2;
        } else if (arg == "--radius" && i + 1 < argc) {
            o.radius_m = number(1);
            ++i;
        } else if (arg == "--step" && i + 1 < argc) {
            o.step_m = number(1);
            ++i;
        } else if (arg == "--antenna-height" && i + 1 < argc) {
            o.antenna_height_m = number(1);
            ++i;
        } else if (arg == "--geoid-height" && i + 1 < argc) {
            o.geoid_height_m = number(1);
            ++i;
        } else if (arg == "--elevation-mask-deg" && i + 1 < argc) {
            o.mask_deg = number(1);
            ++i;
        } else if (arg == "--systems" && i + 1 < argc) {
            o.systems = argv[++i];
        } else if (arg == "--start" && i + 1 < argc) {
            o.start = argv[++i];
        } else if (arg == "--hours" && i + 1 < argc) {
            o.hours = number(1);
            ++i;
        } else if (arg == "--interval-min" && i + 1 < argc) {
            o.interval_min = number(1);
            ++i;
        } else if (arg == "--max-ephemeris-age-h" && i + 1 < argc) {
            o.kepler_age_h = number(1);
            ++i;
        } else if (arg == "--max-glonass-age-h" && i + 1 < argc) {
            o.glonass_age_h = number(1);
            ++i;
        } else if (arg == "--quiet") {
            o.quiet = true;
        } else {
            argumentError("unknown or incomplete argument: " + arg, argv[0]);
        }
    }
    if (o.nav_path.empty()) argumentError("--nav is required", argv[0]);
    if (o.city_path.empty()) argumentError("--city-model is required", argv[0]);
    if (!o.has_center) argumentError("--center is required", argv[0]);
    if (o.out_path.empty() && o.point_json_path.empty() && o.track_json_path.empty()) {
        argumentError("--out, --point-json or --track-json is required", argv[0]);
    }
    if (o.track_csv_path.empty() != o.track_json_path.empty()) {
        argumentError("--track-csv and --track-json go together", argv[0]);
    }
    if (!o.point_json_path.empty() && !o.has_point) {
        argumentError("--point-json needs --point", argv[0]);
    }
    if (o.paths && o.point_json_path.empty()) {
        argumentError("--paths needs --point and --point-json", argv[0]);
    }
    if (!(o.radius_m > 0.0 && o.radius_m <= 2000.0)) argumentError("--radius must be in (0, 2000]", argv[0]);
    if (!(o.step_m >= 1.0)) argumentError("--step must be at least 1 m", argv[0]);
    if (o.radius_m / o.step_m > 400.0) argumentError("--radius / --step must be at most 400", argv[0]);
    if (!(o.hours > 0.0 && o.hours <= 240.0)) argumentError("--hours must be in (0, 240]", argv[0]);
    if (!(o.interval_min >= 1.0)) argumentError("--interval-min must be at least 1", argv[0]);
    if (o.hours * 60.0 / o.interval_min > 1440.0) argumentError("at most 1440 time steps", argv[0]);
    for (char c : o.systems) {
        if (std::string("GRECJ").find(c) == std::string::npos) {
            argumentError("--systems takes letters among G R E C J", argv[0]);
        }
    }
    return o;
}

// Days from 1970-01-01 of a proleptic Gregorian date (H. Hinnant's algorithm).
long long daysFromCivil(long long y, unsigned m, unsigned d) {
    y -= m <= 2;
    const long long era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + static_cast<long long>(doe) - 719468;
}

void civilFromDays(long long z, int& y, unsigned& m, unsigned& d) {
    z += 719468;
    const long long era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = static_cast<unsigned>(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    d = doy - (153 * mp + 2) / 5 + 1;
    m = mp < 10 ? mp + 3 : mp - 9;
    y = static_cast<int>(static_cast<long long>(yoe) + era * 400 + (m <= 2));
}

const long long kGpsEpochDays = daysFromCivil(1980, 1, 6);

// GPS seconds since 1980-01-06 of a UTC "YYYY-MM-DDTHH:MM" string.
double parseUtc(const std::string& text) {
    int y = 0;
    unsigned mo = 0;
    unsigned d = 0;
    unsigned h = 0;
    unsigned mi = 0;
    char sep = 0;
    if (std::sscanf(text.c_str(), "%d-%u-%u%c%u:%u", &y, &mo, &d, &sep, &h, &mi) != 6 ||
        (sep != 'T' && sep != ' ') || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59) {
        throw std::invalid_argument("--start must be YYYY-MM-DDTHH:MM (UTC): " + text);
    }
    return static_cast<double>(daysFromCivil(y, mo, d) - kGpsEpochDays) * 86400.0 + h * 3600.0 +
           mi * 60.0 + kLeapSeconds;
}

std::string utcString(double gps_seconds) {
    const double utc = gps_seconds - kLeapSeconds;
    const long long days = static_cast<long long>(std::floor(utc / 86400.0));
    const long long sod = std::llround(utc - static_cast<double>(days) * 86400.0);
    int y = 0;
    unsigned m = 0;
    unsigned d = 0;
    civilFromDays(days + kGpsEpochDays, y, m, d);
    char buf[64];
    std::snprintf(buf, sizeof buf, "%04d-%02u-%02uT%02lld:%02lld:%02lldZ", y, m, d, sod / 3600,
                  (sod / 60) % 60, sod % 60);
    return buf;
}

libgnss::GNSSTime gpsTime(double gps_seconds) {
    const int week = static_cast<int>(std::floor(gps_seconds / 604800.0));
    return libgnss::GNSSTime(week, gps_seconds - week * 604800.0);
}

double gpsSeconds(const libgnss::GNSSTime& t) { return t.week * 604800.0 + t.tow; }

char systemLetter(libgnss::GNSSSystem s) {
    switch (s) {
        case libgnss::GNSSSystem::GPS: return 'G';
        case libgnss::GNSSSystem::GLONASS: return 'R';
        case libgnss::GNSSSystem::Galileo: return 'E';
        case libgnss::GNSSSystem::BeiDou: return 'C';
        case libgnss::GNSSSystem::QZSS: return 'J';
        default: return '?';
    }
}

struct SkySatellite {
    std::string id;
    int system = 0;  // index into Options::systems
    double az = 0.0;  // rad
    double el = 0.0;  // rad
};

// Satellites above the mask at `t`, seen from `rx`, from the ephemeris
// nearest in time (within the age limits).
std::vector<SkySatellite> skyAt(const libgnss::NavigationData& nav, const Options& o,
                                const libgnss::Vector3d& rx, const libgnss::GNSSTime& t) {
    std::vector<SkySatellite> out;
    for (const auto& [sat, ephs] : nav.ephemeris_data) {
        const char letter = systemLetter(sat.system);
        const auto sys = o.systems.find(letter);
        if (sys == std::string::npos || ephs.empty()) {
            continue;
        }
        const double limit_s =
            3600.0 * (sat.system == libgnss::GNSSSystem::GLONASS ? o.glonass_age_h : o.kepler_age_h);
        const libgnss::Ephemeris* best = nullptr;
        double best_age = std::numeric_limits<double>::infinity();
        for (const auto& eph : ephs) {
            if (!eph.valid) {
                continue;
            }
            const double age = std::abs(t - eph.toe);
            if (age < best_age) {
                best_age = age;
                best = &eph;
            }
        }
        if (best == nullptr || best_age > limit_s) {
            continue;
        }
        libgnss::Vector3d pos;
        libgnss::Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        if (!best->calculateSatelliteState(t, pos, vel, clk, drift) || pos.norm() < 1e6) {
            continue;
        }
        const auto geom = nav.calculateGeometry(rx, pos);
        if (geom.elevation < o.mask_deg * kDeg) {
            continue;
        }
        out.push_back({sat.toString(), static_cast<int>(sys), geom.azimuth, geom.elevation});
    }
    return out;
}

int skylineBin(double az) {
    const int k = static_cast<int>(std::lround(az / (2.0 * kPi / kSkylineBins)));
    return ((k % kSkylineBins) + kSkylineBins) % kSkylineBins;
}

// PDOP with one receiver clock per constellation in use; 0 without enough
// satellites.
double pdop(const std::vector<const SkySatellite*>& sats, int systems) {
    std::vector<int> column(static_cast<std::size_t>(systems), -1);
    int params = 3;
    for (const auto* s : sats) {
        if (column[static_cast<std::size_t>(s->system)] < 0) {
            column[static_cast<std::size_t>(s->system)] = params++;
        }
    }
    if (static_cast<int>(sats.size()) < params) {
        return 0.0;
    }
    Eigen::MatrixXd n = Eigen::MatrixXd::Zero(params, params);
    Eigen::VectorXd row(params);
    for (const auto* s : sats) {
        row.setZero();
        row(0) = -std::cos(s->el) * std::sin(s->az);
        row(1) = -std::cos(s->el) * std::cos(s->az);
        row(2) = -std::sin(s->el);
        row(column[static_cast<std::size_t>(s->system)]) = 1.0;
        n.noalias() += row * row.transpose();
    }
    const Eigen::LDLT<Eigen::MatrixXd> ldlt(n);
    if (ldlt.info() != Eigen::Success || ldlt.rcond() < 1e-12) {
        return 0.0;
    }
    const Eigen::MatrixXd q = ldlt.solve(Eigen::MatrixXd::Identity(params, params));
    const double v = q(0, 0) + q(1, 1) + q(2, 2);
    return v > 0.0 ? std::sqrt(v) : 0.0;
}

// Position error (ENU, m) of a least-squares fix whose pseudoranges carry
// `bias` (m) on top of the true range, one receiver clock per constellation;
// NaN without enough satellites.
libgnss::Vector3d biasError(const std::vector<const SkySatellite*>& sats, const std::vector<double>& bias,
                            int systems) {
    const libgnss::Vector3d none = libgnss::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    std::vector<int> column(static_cast<std::size_t>(systems), -1);
    int params = 3;
    for (const auto* s : sats) {
        if (column[static_cast<std::size_t>(s->system)] < 0) {
            column[static_cast<std::size_t>(s->system)] = params++;
        }
    }
    if (static_cast<int>(sats.size()) < params) {
        return none;
    }
    Eigen::MatrixXd n = Eigen::MatrixXd::Zero(params, params);
    Eigen::VectorXd rhs = Eigen::VectorXd::Zero(params);
    Eigen::VectorXd row(params);
    for (std::size_t i = 0; i < sats.size(); ++i) {
        const auto* s = sats[i];
        row.setZero();
        row(0) = -std::cos(s->el) * std::sin(s->az);
        row(1) = -std::cos(s->el) * std::cos(s->az);
        row(2) = -std::sin(s->el);
        row(column[static_cast<std::size_t>(s->system)]) = 1.0;
        n.noalias() += row * row.transpose();
        rhs += row * bias[i];
    }
    const Eigen::LDLT<Eigen::MatrixXd> ldlt(n);
    if (ldlt.info() != Eigen::Success || ldlt.rcond() < 1e-12) {
        return none;
    }
    const Eigen::VectorXd dx = ldlt.solve(rhs);
    return libgnss::Vector3d(dx(0), dx(1), dx(2));
}

double round1(double v) { return std::round(10.0 * v) / 10.0; }

// A route of "lat,lon" lines (blank lines and lines starting with # skipped).
std::vector<std::pair<double, double>> readTrack(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("cannot read " + path);
    }
    std::vector<std::pair<double, double>> track;
    std::string line;
    int number = 0;
    while (std::getline(in, line)) {
        ++number;
        const auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos || line[first] == '#') {
            continue;
        }
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream fields(line);
        double lat = 0.0;
        double lon = 0.0;
        if (!(fields >> lat >> lon) || !std::isfinite(lat) || !std::isfinite(lon) || std::abs(lat) > 90.0 ||
            std::abs(lon) > 180.0) {
            throw std::runtime_error(path + ":" + std::to_string(number) + ": expected \"lat,lon\"");
        }
        track.emplace_back(lat, lon);
        if (track.size() > 5000) {
            throw std::runtime_error(path + ": more than 5000 route points");
        }
    }
    if (track.empty()) {
        throw std::runtime_error(path + ": no route point");
    }
    return track;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const Options o = parseArguments(argc, argv);
        libgnss::NavigationData nav;
        libgnss::io::RINEXReader reader;
        if (!reader.open(o.nav_path) || !reader.readNavigationData(nav)) {
            std::cerr << "Error: cannot read navigation file " << o.nav_path << "\n";
            return 1;
        }

        double start_s = 0.0;
        if (!o.start.empty()) {
            start_s = parseUtc(o.start);
        } else {
            // The day most GPS ephemerides are from (a daily file also holds
            // a few of the previous evening).
            std::vector<double> toes;
            for (const auto& [sat, ephs] : nav.ephemeris_data) {
                if (sat.system == libgnss::GNSSSystem::GPS) {
                    for (const auto& eph : ephs) {
                        toes.push_back(gpsSeconds(eph.toe));
                    }
                }
            }
            if (toes.empty()) {
                std::cerr << "Error: no GPS ephemeris in " << o.nav_path << " to take the day from; give --start\n";
                return 1;
            }
            std::nth_element(toes.begin(), toes.begin() + toes.size() / 2, toes.end());
            const double utc = toes[toes.size() / 2] - kLeapSeconds;
            start_s = std::floor(utc / 86400.0) * 86400.0 + kLeapSeconds;
        }
        const int steps = std::max(1, static_cast<int>(std::floor(o.hours * 60.0 / o.interval_min + 1e-9)));

        // The model in a local frame at the centre, at height 0: ENU up is
        // then (to millimetres over the grid) the ellipsoidal height.
        const auto city = libgnss::models::CityModel::loadCityGml(
            o.city_path, o.lat, o.lon, 0.0, o.geoid_height_m, o.radius_m + 300.0);
        if (city.buildingCount() == 0) {
            std::cerr << "Error: no LOD1 building of " << o.city_path << " within "
                      << o.radius_m + 300.0 << " m of the centre\n";
            return 1;
        }
        double centre_ground = city.groundUp(0.0, 0.0);
        if (!std::isfinite(centre_ground)) {
            centre_ground = 0.0;
        }
        const auto antennaAt = [&](double x, double y) {
            double g = city.groundUp(x, y);
            if (!std::isfinite(g)) {
                g = centre_ground;
            }
            return libgnss::Vector3d(x, y, g + o.antenna_height_m);
        };
        // Satellites are far enough for one direction over the whole grid.
        const libgnss::Vector3d centre_ecef = city.toEcef(antennaAt(0.0, 0.0));

        std::vector<double> times;
        std::vector<std::vector<SkySatellite>> skies;
        for (int k = 0; k < steps; ++k) {
            const double s = start_s + k * o.interval_min * 60.0;
            times.push_back(s);
            skies.push_back(skyAt(nav, o, centre_ecef, gpsTime(s)));
        }
        std::size_t with_satellites = 0;
        for (const auto& sky : skies) {
            with_satellites += sky.empty() ? 0 : 1;
        }
        if (with_satellites == 0) {
            std::cerr << "Error: no satellite with an ephemeris in the time span from "
                      << utcString(start_s) << "\n";
            return 1;
        }
        const int systems = static_cast<int>(o.systems.size());

        const auto timesJson = [&](std::ostream& js) {
            js << "[";
            for (std::size_t k = 0; k < times.size(); ++k) {
                const auto t = gpsTime(times[k]);
                js << (k ? ", " : "") << "{\"utc\": \"" << utcString(times[k]) << "\", \"week\": " << t.week
                   << ", \"tow\": " << t.tow << ", \"satellites\": " << skies[k].size() << "}";
            }
            js << "]";
        };

        if (!o.out_path.empty()) {
            const int half = static_cast<int>(std::floor(o.radius_m / o.step_m + 1e-9));
            const int n = 2 * half + 1;
            // 0 open ground, 1 inside a building, 2 outside the radius.
            std::vector<int> cell(static_cast<std::size_t>(n) * n, 2);
            std::vector<std::vector<int>> los(times.size(), std::vector<int>(cell.size(), -1));
            std::vector<std::vector<int>> dop(times.size(), std::vector<int>(cell.size(), -1));
            std::vector<double> open_fraction_sum(times.size(), 0.0);
            std::size_t open_cells = 0;
            std::vector<const SkySatellite*> visible;
            for (int iy = 0; iy < n; ++iy) {
                for (int ix = 0; ix < n; ++ix) {
                    const double x = (ix - half) * o.step_m;
                    const double y = (iy - half) * o.step_m;
                    const std::size_t c = static_cast<std::size_t>(iy) * n + ix;
                    if (std::hypot(x, y) > o.radius_m + 1e-9) {
                        continue;
                    }
                    const auto p = antennaAt(x, y);
                    if (city.indoor(p)) {
                        cell[c] = 1;
                        continue;
                    }
                    cell[c] = 0;
                    ++open_cells;
                    const auto sky = city.skyline(p, kSkylineBins);
                    for (std::size_t k = 0; k < times.size(); ++k) {
                        visible.clear();
                        for (const auto& s : skies[k]) {
                            if (s.el > sky[static_cast<std::size_t>(skylineBin(s.az))]) {
                                visible.push_back(&s);
                            }
                        }
                        los[k][c] = static_cast<int>(visible.size());
                        dop[k][c] = static_cast<int>(std::lround(std::min(99.9, pdop(visible, systems)) * 10.0));
                        if (!skies[k].empty()) {
                            open_fraction_sum[k] += static_cast<double>(visible.size()) / skies[k].size();
                        }
                    }
                }
            }

            std::ofstream js(o.out_path);
            if (!js) {
                std::cerr << "Error: cannot write " << o.out_path << "\n";
                return 1;
            }
            js << std::setprecision(10);
            js << "{\n  \"center\": {\"lat\": " << o.lat << ", \"lon\": " << o.lon
               << ", \"ground_height_m\": " << centre_ground << "},\n  \"radius_m\": " << o.radius_m
               << ",\n  \"step_m\": " << o.step_m << ",\n  \"n\": " << n
               << ",\n  \"antenna_height_m\": " << o.antenna_height_m
               << ",\n  \"elevation_mask_deg\": " << o.mask_deg << ",\n  \"systems\": \"" << o.systems
               << "\",\n  \"open_cells\": " << open_cells << ",\n  \"times\": ";
            timesJson(js);
            js << ",\n  \"mean_los_fraction\": [";
            for (std::size_t k = 0; k < times.size(); ++k) {
                js << (k ? ", " : "")
                   << std::round(1000.0 * (open_cells ? open_fraction_sum[k] / open_cells : 0.0)) / 1000.0;
            }
            js << "],\n  \"cells\": [";
            for (std::size_t c = 0; c < cell.size(); ++c) {
                js << (c ? "," : "") << cell[c];
            }
            js << "],\n  \"los\": [";
            for (std::size_t k = 0; k < times.size(); ++k) {
                js << (k ? ",\n    [" : "\n    [");
                for (std::size_t c = 0; c < cell.size(); ++c) {
                    js << (c ? "," : "") << los[k][c];
                }
                js << "]";
            }
            js << "],\n  \"pdop_x10\": [";
            for (std::size_t k = 0; k < times.size(); ++k) {
                js << (k ? ",\n    [" : "\n    [");
                for (std::size_t c = 0; c < cell.size(); ++c) {
                    js << (c ? "," : "") << dop[k][c];
                }
                js << "]";
            }
            js << "],\n  \"buildings\": [";
            js << std::setprecision(6);
            for (std::size_t b = 0; b < city.buildingCount(); ++b) {
                const auto& ring = city.buildingRing(b);
                js << (b ? ",\n    " : "\n    ") << "{\"height_m\": "
                   << std::round(10.0 * (city.buildingTop(b) - city.buildingBottom(b))) / 10.0
                   << ", \"top_m\": " << std::round(10.0 * city.buildingTop(b)) / 10.0 << ", \"ring\": [";
                for (std::size_t i = 0; i < ring.size(); ++i) {
                    js << (i ? "," : "") << "[" << std::round(10.0 * ring[i].x()) / 10.0 << ","
                       << std::round(10.0 * ring[i].y()) / 10.0 << "]";
                }
                js << "]}";
            }
            js << "\n  ]\n}\n";

            if (!o.quiet) {
                std::cout << "City model: " << city.buildingCount() << " buildings; grid " << n << " x " << n
                          << " at " << o.step_m << " m, " << open_cells << " open points\n";
                std::cout << " UTC                   sats  mean LOS\n";
                for (std::size_t k = 0; k < times.size(); ++k) {
                    std::cout << " " << utcString(times[k]) << std::setw(7) << skies[k].size() << std::setw(9)
                              << std::fixed << std::setprecision(0)
                              << 100.0 * (open_cells ? open_fraction_sum[k] / open_cells : 0.0) << "%\n";
                    std::cout.unsetf(std::ios::floatfield);
                }
                std::cout << "Wrote " << o.out_path << "\n";
            }
        }

        const double m_lat = 111320.0;
        const double m_lon = 111320.0 * std::cos(o.lat * kDeg);
        // One street point as JSON: where it is, and at every time step the
        // satellites (with `paths`, each ray-traced) and the NLOS fix error.
        const auto writePoint = [&](std::ostream& js, double lat, double lon, bool paths, bool skyline,
                                    const std::string& indent) {
            // East / north of the centre: the local frame's axes to well under
            // a metre over a few hundred metres.
            const double x = (lon - o.lon) * m_lon;
            const double y = (lat - o.lat) * m_lat;
            const auto p = antennaAt(x, y);
            const bool indoor = city.indoor(p);
            const auto sky = city.skyline(p, kSkylineBins);
            js << std::setprecision(10) << "{\n" << indent << "  \"lat\": " << lat << ", \"lon\": " << lon
               << ", \"east_m\": " << x << ", \"north_m\": " << y << ", \"antenna_up_m\": " << p.z()
               << ", \"indoor\": " << (indoor ? "true" : "false");
            if (skyline) {
                js << ",\n" << indent << "  \"times\": ";
                timesJson(js);
                js << ",\n" << indent << "  \"skyline_deg\": [" << std::setprecision(4);
                for (int k = 0; k < kSkylineBins; ++k) {
                    js << (k ? "," : "") << std::round(10.0 * sky[static_cast<std::size_t>(k)] / kDeg) / 10.0;
                }
                js << "]";
            }
            js << std::setprecision(10) << ",\n" << indent << "  \"sky\": [";
            std::vector<const SkySatellite*> visible;
            std::vector<const SkySatellite*> tracked;  // paths: LOS and NLOS (reflection only)
            std::vector<double> bias;
            for (std::size_t k = 0; k < times.size(); ++k) {
                visible.clear();
                tracked.clear();
                bias.clear();
                int nlos = 0;
                int blocked = 0;
                js << (k ? ",\n" : "\n") << indent << "    {\"satellites\": [";
                bool first = true;
                for (const auto& s : skies[k]) {
                    const bool los = !indoor && s.el > sky[static_cast<std::size_t>(skylineBin(s.az))];
                    if (los) {
                        visible.push_back(&s);
                    }
                    js << (first ? "" : ",") << "{\"id\": \"" << s.id << "\", \"az\": "
                       << std::round(10.0 * s.az / kDeg) / 10.0 << ", \"el\": " << std::round(10.0 * s.el / kDeg) / 10.0
                       << ", \"los\": " << (los ? "true" : "false");
                    first = false;
                    if (paths && !indoor) {
                        // The ray tracer itself, not the skyline: exact walls,
                        // and the specular reflections within 150 m.
                        const auto traced = city.paths(p, s.az, s.el, 2, 150.0, true);
                        const char* state = "blocked";
                        if (traced.los) {
                            state = "los";
                            tracked.push_back(&s);
                            bias.push_back(0.0);
                        } else if (!traced.reflections.empty()) {
                            state = "nlos";
                            ++nlos;
                            tracked.push_back(&s);
                            bias.push_back(traced.reflections.front().excess_m);
                        } else {
                            ++blocked;
                        }
                        js << ", \"state\": \"" << state << "\", \"reflections\": [";
                        for (std::size_t r = 0; r < traced.reflections.size(); ++r) {
                            const auto& ref = traced.reflections[r];
                            js << (r ? "," : "") << "{\"excess_m\": " << round1(ref.excess_m) << ", \"at\": ["
                               << round1(ref.point_enu.x()) << "," << round1(ref.point_enu.y()) << ","
                               << round1(ref.point_enu.z()) << "]}";
                        }
                        js << "]";
                    }
                    js << "}";
                }
                js << "], \"los\": " << visible.size() << ", \"pdop\": "
                   << std::round(10.0 * std::min(99.9, pdop(visible, systems))) / 10.0;
                if (paths && !indoor) {
                    const auto err = biasError(tracked, bias, systems);
                    js << ", \"nlos\": " << nlos << ", \"blocked\": " << blocked << ", \"error_enu\": ";
                    if (std::isfinite(err.x())) {
                        js << "[" << round1(err.x()) << "," << round1(err.y()) << "," << round1(err.z())
                           << "], \"error_2d_m\": " << round1(std::hypot(err.x(), err.y()));
                    } else {
                        js << "null, \"error_2d_m\": null";
                    }
                }
                js << "}";
            }
            js << "\n" << indent << "  ]\n" << indent << "}";
            return indoor;
        };

        if (!o.point_json_path.empty()) {
            std::ofstream js(o.point_json_path);
            if (!js) {
                std::cerr << "Error: cannot write " << o.point_json_path << "\n";
                return 1;
            }
            const bool indoor = writePoint(js, o.point_lat, o.point_lon, o.paths, true, "");
            js << "\n";
            if (!o.quiet) {
                std::cout << "Wrote " << o.point_json_path << (indoor ? " (the point is inside a building)" : "") << "\n";
            }
        }

        if (!o.track_json_path.empty()) {
            const auto track = readTrack(o.track_csv_path);
            std::ofstream js(o.track_json_path);
            if (!js) {
                std::cerr << "Error: cannot write " << o.track_json_path << "\n";
                return 1;
            }
            js << "{\n  \"times\": ";
            timesJson(js);
            js << ",\n  \"points\": [";
            std::size_t indoors = 0;
            for (std::size_t i = 0; i < track.size(); ++i) {
                js << (i ? ",\n    " : "\n    ");
                indoors += writePoint(js, track[i].first, track[i].second, true, false, "    ") ? 1 : 0;
            }
            js << "\n  ]\n}\n";
            if (!o.quiet) {
                std::cout << "Wrote " << o.track_json_path << ": " << track.size() << " route points";
                if (indoors) {
                    std::cout << ", " << indoors << " inside buildings";
                }
                std::cout << "\n";
            }
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
