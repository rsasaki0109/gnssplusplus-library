// 3D-map NLOS detection: from a first-pass solution (.pos) and a 3D city
// model, the probability that each satellite reaches the antenna on a direct
// path, as the `tow,sat,los_prob` CSV that `gnss solve --nlos-weights` reads.
//
// A ray traced from the solution itself trusts a position that, in a street
// canyon, is the least trustworthy thing there is: a float or SPP solution a
// few metres off moves the antenna to the other side of a building edge and
// flips the verdict. So the antenna position is treated as uncertain: rays
// are traced from a fixed 2D Gauss-Hermite sample set spread over the
// solution's own horizontal covariance (sdn/sde/sdne columns, floored and
// capped), samples that fall inside a building get no weight (a vehicle is
// on the street), the antenna height is put on the ground under each sample,
// and los_prob is the weighted fraction of samples with line of sight.
//
// --paths-out writes, from the solution point itself, each satellite's
// shortest specular path per number of wall bounces (1..--max-bounces), and
// with --rover / --base the measured code excess there: the rover - base
// single difference of the first-frequency pseudorange minus that of the
// geometric ranges, with the solution taken as the truth (feed it the
// reference trajectory). The receiver clock is left in; remove it per
// system and epoch (the median over line-of-sight satellites).
// See docs/city_rtk_integrity.md.
#include "cli_numbers.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/solution.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/models/city_model.hpp>

namespace {

using libgnss::Vector3d;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

struct Options {
    std::string pos_path;
    std::string nav_path;
    std::string city_path;
    std::string out_path;
    double lat = 0.0;
    double lon = 0.0;
    bool has_center = false;
    double geoid_height_m = 36.7;
    double antenna_height_m = 1.8;
    double mask_deg = 10.0;
    double sigma_floor_m = 0.5;
    double sigma_max_m = 10.0;
    double fixed_sigma_m = -1.0;  // >= 0: ignore the .pos covariance
    int order = 5;                // Gauss-Hermite points per axis
    std::string systems = "GRECJ";
    bool quiet = false;
    double edge_margin_deg = 0.0;
    bool lod2 = false;
    std::string paths_out;
    int max_bounces = 1;
    std::string rover_path;
    std::string base_path;
    // C/N0 fusion (--cn0-obs): the map verdict corrected by the rover's
    // first-frequency C/N0.
    std::string cn0_path;
    double cn0_keep_dbhz = 45.0;
    double cn0_shallow_deg = 3.0;
    double cn0_shallow_dbhz = 35.0;
    double cn0_los_min_dbhz = 30.0;
};

void printUsage(const char* program) {
    std::cout
        << "Usage: " << program
        << " --pos <solution.pos> --nav <nav.rnx> --city-model <gml> --center <lat> <lon>\n"
        << "       --out <nlos.csv> [options]\n"
        << "Per-epoch, per-satellite line-of-sight probability through a PLATEAU / CityGML\n"
        << "LOD1 city model, around a first-pass solution and its uncertainty, as the\n"
        << "tow,sat,los_prob CSV of `gnss solve --nlos-weights`.\n"
        << "Options:\n"
        << "  --sigma-floor <m>          Smallest horizontal 1-sigma used (default: 0.5)\n"
        << "  --sigma-max <m>            Largest horizontal 1-sigma used (default: 10)\n"
        << "  --sigma <m>                Use this horizontal 1-sigma for every epoch instead of\n"
        << "                             the .pos sdn/sde columns (0: trace from the point only)\n"
        << "  --order <n>                Gauss-Hermite points per axis, 1-7 (default: 5)\n"
        << "  --antenna-height <m>       Antenna above the ground (default: 1.8)\n"
        << "  --geoid-height <m>         Geoid height added to the model (default: 36.7)\n"
        << "  --elevation-mask-deg <deg> (default: 10)\n"
        << "  --systems <letters>        Among G R E C J (default: GRECJ)\n"
        << "  --lod2                     Trace against the LOD2 walls, roofs and installations\n"
        << "                             of buildings that have them (extract with --lod2)\n"
        << "  --edge-margin-deg <deg>    Count a ray that clears the buildings when raised by\n"
        << "                             this much as line of sight (default: 0). On PPC,\n"
        << "                             signals blocked by < 3 deg carry a median code\n"
        << "                             excess of 0.3-0.5 m (diffraction), deeper ones 3-5 m\n"
        << "  --paths-out <csv>          Also write each satellite's shortest wall-reflection\n"
        << "                             excess per bounce count, and how many degrees a\n"
        << "                             blocked ray must rise to clear the edge, at the\n"
        << "                             solution point\n"
        << "  --max-bounces <n>          Bounces traced for --paths-out, 1-3 (default: 1)\n"
        << "  --rover <obs> --base <obs> Add C/N0 and the measured code excess (rover - base\n"
        << "                             single difference at the solution) to --paths-out;\n"
        << "                             the base position is its RINEX header's\n"
        << "                             APPROX POSITION XYZ\n"
        << "  --cn0-obs <rover obs>      Correct the map verdict with the rover's first-frequency\n"
        << "                             C/N0 (satellites not tracked there keep the map's):\n"
        << "  --cn0-keep <dB-Hz>         a blocked satellite this strong is line of sight\n"
        << "                             (default: 45)\n"
        << "  --cn0-shallow <deg> <dB-Hz>\n"
        << "                             a ray that clears the buildings when raised by <deg>\n"
        << "                             is line of sight if at least <dB-Hz> (default: 3 35)\n"
        << "  --cn0-los-min <dB-Hz>      a line-of-sight satellite weaker than this is NLOS\n"
        << "                             (default: 30; 0 disables)\n"
        << "                             On PPC with LOD2, the share of signals biased > 3 m:\n"
        << "                             blocked 45+ dB-Hz 6 %, blocked < 3 deg 35+ dB-Hz 11 %,\n"
        << "                             line of sight < 30 dB-Hz 44 %\n"
        << "  --quiet                    No summary\n";
}

[[noreturn]] void argumentError(const std::string& message, const char* program) {
    std::cerr << "Argument error: " << message << "\n\n";
    printUsage(program);
    std::exit(1);
}

Options parseArguments(int argc, char* argv[]) {
    Options o;
    const auto number = [&](int& i, const std::string& opt) {
        if (i + 1 >= argc) argumentError(opt + " needs a value", argv[0]);
        return libgnss_apps::optionDouble(opt, argv[++i]);
    };
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto text = [&]() -> std::string {
            if (i + 1 >= argc) argumentError(arg + " needs a value", argv[0]);
            return argv[++i];
        };
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--pos") {
            o.pos_path = text();
        } else if (arg == "--nav") {
            o.nav_path = text();
        } else if (arg == "--city-model") {
            o.city_path = text();
        } else if (arg == "--out") {
            o.out_path = text();
        } else if (arg == "--center") {
            o.lat = number(i, arg);
            o.lon = number(i, arg);
            o.has_center = true;
        } else if (arg == "--sigma-floor") {
            o.sigma_floor_m = number(i, arg);
        } else if (arg == "--sigma-max") {
            o.sigma_max_m = number(i, arg);
        } else if (arg == "--sigma") {
            o.fixed_sigma_m = number(i, arg);
        } else if (arg == "--order") {
            o.order = static_cast<int>(number(i, arg));
        } else if (arg == "--antenna-height") {
            o.antenna_height_m = number(i, arg);
        } else if (arg == "--geoid-height") {
            o.geoid_height_m = number(i, arg);
        } else if (arg == "--elevation-mask-deg") {
            o.mask_deg = number(i, arg);
        } else if (arg == "--systems") {
            o.systems = text();
        } else if (arg == "--quiet") {
            o.quiet = true;
        } else if (arg == "--lod2") {
            o.lod2 = true;
        } else if (arg == "--edge-margin-deg") {
            o.edge_margin_deg = number(i, arg);
        } else if (arg == "--paths-out") {
            o.paths_out = text();
        } else if (arg == "--max-bounces") {
            o.max_bounces = static_cast<int>(number(i, arg));
        } else if (arg == "--rover") {
            o.rover_path = text();
        } else if (arg == "--base") {
            o.base_path = text();
        } else if (arg == "--cn0-obs") {
            o.cn0_path = text();
        } else if (arg == "--cn0-keep") {
            o.cn0_keep_dbhz = number(i, arg);
        } else if (arg == "--cn0-shallow") {
            o.cn0_shallow_deg = number(i, arg);
            o.cn0_shallow_dbhz = number(i, arg);
        } else if (arg == "--cn0-los-min") {
            o.cn0_los_min_dbhz = number(i, arg);
        } else {
            argumentError("unknown argument " + arg, argv[0]);
        }
    }
    if (o.pos_path.empty() || o.nav_path.empty() || o.city_path.empty() || o.out_path.empty()) {
        argumentError("--pos, --nav, --city-model and --out are required", argv[0]);
    }
    if (!o.has_center) argumentError("--center is required", argv[0]);
    if (o.order < 1 || o.order > 7) argumentError("--order must be 1..7", argv[0]);
    if (!(o.edge_margin_deg >= 0.0 && o.edge_margin_deg <= 30.0)) {
        argumentError("--edge-margin-deg must be 0..30", argv[0]);
    }
    if (o.max_bounces < 1 || o.max_bounces > 3) argumentError("--max-bounces must be 1..3", argv[0]);
    if (o.rover_path.empty() != o.base_path.empty()) {
        argumentError("--rover and --base go together", argv[0]);
    }
    if (!o.rover_path.empty() && o.paths_out.empty()) {
        argumentError("--rover / --base need --paths-out", argv[0]);
    }
    if (!(o.cn0_shallow_deg >= 0.0 && o.cn0_shallow_deg <= 30.0)) {
        argumentError("--cn0-shallow degrees must be 0..30", argv[0]);
    }
    if (!(o.sigma_floor_m >= 0.0) || !(o.sigma_max_m >= o.sigma_floor_m)) {
        argumentError("need 0 <= --sigma-floor <= --sigma-max", argv[0]);
    }
    return o;
}

// Probabilists' Gauss-Hermite nodes and weights (weights sum to 1) for a
// standard normal variable.
void gaussHermite(int n, std::vector<double>& x, std::vector<double>& w) {
    // Golub-Welsch: eigenvalues of the Jacobi matrix of He_n.
    Eigen::MatrixXd j = Eigen::MatrixXd::Zero(n, n);
    for (int i = 1; i < n; ++i) {
        j(i, i - 1) = j(i - 1, i) = std::sqrt(static_cast<double>(i));
    }
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(j);
    x.resize(n);
    w.resize(n);
    for (int i = 0; i < n; ++i) {
        x[i] = es.eigenvalues()(i);
        const double v = es.eigenvectors()(0, i);
        w[i] = v * v;
    }
}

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

// First-frequency code and C/N0 of every satellite, per epoch (key: tow in ms).
struct CodeObs {
    double pseudorange = 0.0;
    double snr = 0.0;
};
using EpochCodes = std::map<long long, std::map<libgnss::SatelliteId, CodeObs>>;

bool firstFrequency(libgnss::SignalType s) {
    using libgnss::SignalType;
    return s == SignalType::GPS_L1CA || s == SignalType::GLO_L1CA || s == SignalType::GAL_E1 ||
           s == SignalType::BDS_B1I || s == SignalType::QZS_L1CA;
}

long long towKey(double tow) { return std::llround(tow * 1000.0); }

bool readCodes(const std::string& path, EpochCodes& out, Vector3d* approx) {
    libgnss::io::RINEXReader reader;
    if (!reader.open(path)) return false;
    libgnss::io::RINEXReader::RINEXHeader header;
    if (!reader.readHeader(header)) return false;
    if (approx != nullptr) {
        if (!header.has_approximate_position) return false;
        *approx = header.approximate_position;
    }
    libgnss::ObservationData epoch;
    while (reader.readObservationEpoch(epoch)) {
        auto& row = out[towKey(epoch.time.tow)];
        for (const auto& ob : epoch.observations) {
            if (!ob.has_pseudorange || !firstFrequency(ob.signal) || row.count(ob.satellite)) continue;
            row[ob.satellite] = {ob.pseudorange, ob.snr};
        }
    }
    return true;
}

// Geometric range from a receiver to a satellite at signal transmission,
// with the Earth's rotation during the flight (Sagnac).
bool geometricRange(const libgnss::NavigationData& nav, const libgnss::SatelliteId& sat,
                    const libgnss::GNSSTime& t_rx, const Vector3d& rx, double& range) {
    range = 0.075 * libgnss::constants::SPEED_OF_LIGHT;
    for (int it = 0; it < 3; ++it) {
        Vector3d spos;
        Vector3d svel;
        double clk = 0.0;
        double drift = 0.0;
        if (!nav.calculateSatelliteState(sat, t_rx - range / libgnss::constants::SPEED_OF_LIGHT, spos, svel,
                                         clk, drift)) {
            return false;
        }
        const double rot = libgnss::constants::OMEGA_E * range / libgnss::constants::SPEED_OF_LIGHT;
        const Vector3d s(spos.x() * std::cos(rot) + spos.y() * std::sin(rot),
                         -spos.x() * std::sin(rot) + spos.y() * std::cos(rot), spos.z());
        range = (s - rx).norm();
    }
    return true;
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
        libgnss::Solution solution;
        if (!solution.loadFromFile(o.pos_path) || solution.isEmpty()) {
            std::cerr << "Error: cannot read solutions from " << o.pos_path << "\n";
            return 1;
        }
        const auto city =
            libgnss::models::CityModel::loadCityGml(o.city_path, o.lat, o.lon, 0.0, o.geoid_height_m, 0.0, o.lod2);
        if (city.buildingCount() == 0) {
            std::cerr << "Error: no LOD1 building in " << o.city_path << "\n";
            return 1;
        }

        std::vector<double> gx;
        std::vector<double> gw;
        gaussHermite(o.order, gx, gw);
        const Eigen::Matrix3d r_enu = [&] {
            const double la = city.originLat();
            const double lo = city.originLon();
            Eigen::Matrix3d r;
            r << -std::sin(lo), std::cos(lo), 0.0, -std::sin(la) * std::cos(lo),
                -std::sin(la) * std::sin(lo), std::cos(la), std::cos(la) * std::cos(lo),
                std::cos(la) * std::sin(lo), std::sin(la);
            return r;
        }();

        std::ofstream out(o.out_path);
        if (!out) {
            std::cerr << "Error: cannot write " << o.out_path << "\n";
            return 1;
        }
        out << "tow,sat,los_prob\n" << std::fixed;
        std::ofstream paths_out;
        EpochCodes rover_codes;
        EpochCodes base_codes;
        Vector3d base_ecef = Vector3d::Zero();
        const bool measured = !o.rover_path.empty();
        if (!o.paths_out.empty()) {
            if (measured && (!readCodes(o.rover_path, rover_codes, nullptr) ||
                             !readCodes(o.base_path, base_codes, &base_ecef))) {
                std::cerr << "Error: cannot read --rover / --base (the base needs APPROX POSITION XYZ)\n";
                return 1;
            }
            paths_out.open(o.paths_out);
            if (!paths_out) {
                std::cerr << "Error: cannot write " << o.paths_out << "\n";
                return 1;
            }
            paths_out << "tow,sat,el_deg,az_deg,los,clear_deg";
            for (int k = 1; k <= o.max_bounces; ++k) paths_out << ",excess" << k << "_m";
            if (measured) paths_out << ",cn0,sd_code_m";
            paths_out << "\n" << std::fixed;
        }
        EpochCodes cn0_codes;
        if (!o.cn0_path.empty() && !readCodes(o.cn0_path, cn0_codes, nullptr)) {
            std::cerr << "Error: cannot read --cn0-obs " << o.cn0_path << "\n";
            return 1;
        }
        long long cn0_changed = 0;
        long long rows = 0;
        long long nlos_rows = 0;
        long long uncertain_rows = 0;
        int epochs = 0;
        for (const auto& sol : solution.solutions) {
            if (!sol.position_ecef.allFinite() || sol.position_ecef.norm() < 1e6) continue;
            const Vector3d enu = city.toEnu(sol.position_ecef);
            // Horizontal covariance (east, north) from the solution, floored
            // and capped per principal axis.
            Eigen::Matrix2d cov = Eigen::Matrix2d::Identity() * o.sigma_floor_m * o.sigma_floor_m;
            if (o.fixed_sigma_m >= 0.0) {
                cov = Eigen::Matrix2d::Identity() * o.fixed_sigma_m * o.fixed_sigma_m;
            } else if (sol.position_covariance.allFinite()) {
                const Eigen::Matrix3d c = r_enu * sol.position_covariance * r_enu.transpose();
                cov = c.topLeftCorner<2, 2>();
            }
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(0.5 * (cov + cov.transpose()));
            Eigen::Vector2d sd = es.eigenvalues().cwiseMax(0.0).cwiseSqrt();
            if (o.fixed_sigma_m < 0.0) {
                sd = sd.cwiseMax(o.sigma_floor_m).cwiseMin(o.sigma_max_m);
            }
            const Eigen::Matrix2d axes = es.eigenvectors() * sd.asDiagonal();

            // Samples on the street, each with its antenna on the ground.
            struct Sample {
                Vector3d p;
                double w;
            };
            std::vector<Sample> samples;
            double weight_sum = 0.0;
            for (int a = 0; a < o.order; ++a) {
                for (int b = 0; b < o.order; ++b) {
                    const Eigen::Vector2d d = axes * Eigen::Vector2d(gx[a], gx[b]);
                    Vector3d p(enu.x() + d.x(), enu.y() + d.y(), enu.z());
                    const double g = city.groundUp(p.x(), p.y());
                    if (std::isfinite(g)) p.z() = g + o.antenna_height_m;
                    if (city.indoor(p)) continue;
                    samples.push_back({p, gw[a] * gw[b]});
                    weight_sum += gw[a] * gw[b];
                }
            }
            if (samples.empty()) {
                // Every sample inside a building: trace from the point itself.
                Vector3d p = enu;
                const double g = city.groundUp(p.x(), p.y());
                if (std::isfinite(g)) p.z() = g + o.antenna_height_m;
                samples.push_back({p, 1.0});
                weight_sum = 1.0;
            }
            ++epochs;
            Vector3d point = enu;
            if (const double g = city.groundUp(point.x(), point.y()); std::isfinite(g)) {
                point.z() = g + o.antenna_height_m;
            }
            const std::map<libgnss::SatelliteId, CodeObs>* rover_row = nullptr;
            const std::map<libgnss::SatelliteId, CodeObs>* base_row = nullptr;
            const std::map<libgnss::SatelliteId, CodeObs>* cn0_row = nullptr;
            if (!cn0_codes.empty()) {
                const auto c = cn0_codes.find(towKey(sol.time.tow));
                if (c != cn0_codes.end()) cn0_row = &c->second;
            }
            if (measured) {
                const auto r = rover_codes.find(towKey(sol.time.tow));
                const auto b = base_codes.find(towKey(sol.time.tow));
                if (r != rover_codes.end()) rover_row = &r->second;
                if (b != base_codes.end()) base_row = &b->second;
            }
            for (const auto& [sat, ephs] : nav.ephemeris_data) {
                if (o.systems.find(systemLetter(sat.system)) == std::string::npos || ephs.empty()) continue;
                Vector3d spos;
                Vector3d svel;
                double clk = 0.0;
                double drift = 0.0;
                if (!nav.calculateSatelliteState(sat, sol.time, spos, svel, clk, drift) || spos.norm() < 1e6) {
                    continue;
                }
                const auto geom = nav.calculateGeometry(sol.position_ecef, spos);
                if (geom.elevation < o.mask_deg * kDeg) continue;
                const Vector3d dir(std::sin(geom.azimuth) * std::cos(geom.elevation),
                                   std::cos(geom.azimuth) * std::cos(geom.elevation), std::sin(geom.elevation));
                const double raised = std::min(geom.elevation + o.edge_margin_deg * kDeg, 0.5 * kPi - 1e-6);
                const Vector3d dir_raised(std::sin(geom.azimuth) * std::cos(raised),
                                          std::cos(geom.azimuth) * std::cos(raised), std::sin(raised));
                double cn0 = std::numeric_limits<double>::quiet_NaN();
                if (cn0_row != nullptr) {
                    const auto it = cn0_row->find(sat);
                    if (it != cn0_row->end() && it->second.snr > 0.0) cn0 = it->second.snr;
                }
                // A strong signal blocked only just under an edge is let
                // through (diffraction there costs a few decimetres).
                const bool shallow_ok = cn0 >= o.cn0_shallow_dbhz && o.cn0_shallow_deg > o.edge_margin_deg;
                const double up =
                    std::min(geom.elevation + o.cn0_shallow_deg * kDeg, 0.5 * kPi - 1e-6);
                const Vector3d dir_shallow(std::sin(geom.azimuth) * std::cos(up),
                                           std::cos(geom.azimuth) * std::cos(up), std::sin(up));
                double los = 0.0;       // the map's verdict
                double los_cn0 = 0.0;   // with the shallow-edge allowance
                for (const auto& s : samples) {
                    if (city.lineOfSight(s.p, dir) ||
                        (o.edge_margin_deg > 0.0 && city.lineOfSight(s.p, dir_raised))) {
                        los += s.w;
                        los_cn0 += s.w;
                    } else if (shallow_ok && city.lineOfSight(s.p, dir_shallow)) {
                        los_cn0 += s.w;
                    }
                }
                double prob = los / weight_sum;
                if (std::isfinite(cn0)) {
                    const double map_prob = prob;
                    prob = los_cn0 / weight_sum;
                    if (cn0 >= o.cn0_keep_dbhz) prob = 1.0;
                    if (cn0 < o.cn0_los_min_dbhz) prob = 0.0;
                    if ((map_prob < 0.5) != (prob < 0.5)) ++cn0_changed;
                }
                out << std::setprecision(3) << sol.time.tow << "," << sat.toString() << ","
                    << std::setprecision(4) << prob << "\n";
                if (paths_out.is_open()) {
                    const CodeObs* ro = nullptr;
                    if (rover_row != nullptr) {
                        const auto it = rover_row->find(sat);
                        if (it != rover_row->end()) ro = &it->second;
                    }
                    if (measured && ro == nullptr) continue;  // not tracked
                    const auto traced =
                        city.paths(point, geom.azimuth, geom.elevation, 64, 150.0, true, o.max_bounces);
                    paths_out << std::setprecision(3) << sol.time.tow << "," << sat.toString() << ","
                              << std::setprecision(2) << geom.elevation / kDeg << ","
                              << geom.azimuth / kDeg << "," << (traced.los ? 1 : 0) << ",";
                    if (!traced.los) {
                        // How far below the building edge the ray runs: the
                        // smallest elevation increase (0.25 deg steps, up to
                        // 15 deg) that clears it.
                        for (double up = 0.25; up <= 15.0 + 1e-9; up += 0.25) {
                            const double el = std::min(geom.elevation + up * kDeg, 0.5 * kPi - 1e-6);
                            const Vector3d d(std::sin(geom.azimuth) * std::cos(el),
                                             std::cos(geom.azimuth) * std::cos(el), std::sin(el));
                            if (city.lineOfSight(point, d)) {
                                paths_out << std::setprecision(2) << up;
                                break;
                            }
                        }
                    }
                    for (int k = 1; k <= o.max_bounces; ++k) {
                        paths_out << ",";
                        for (const auto& r : traced.reflections) {
                            if (r.bounces == k) {
                                paths_out << std::setprecision(3) << r.excess_m;
                                break;
                            }
                        }
                    }
                    if (measured) {
                        paths_out << "," << std::setprecision(1) << ro->snr << ",";
                        const CodeObs* bo = nullptr;
                        if (base_row != nullptr) {
                            const auto it = base_row->find(sat);
                            if (it != base_row->end()) bo = &it->second;
                        }
                        double rr = 0.0;
                        double rb = 0.0;
                        if (bo != nullptr && geometricRange(nav, sat, sol.time, sol.position_ecef, rr) &&
                            geometricRange(nav, sat, sol.time, base_ecef, rb)) {
                            paths_out << std::setprecision(3)
                                      << (ro->pseudorange - bo->pseudorange) - (rr - rb);
                        }
                    }
                    paths_out << "\n";
                }
                ++rows;
                if (prob < 0.5) ++nlos_rows;
                if (prob > 0.05 && prob < 0.95) ++uncertain_rows;
            }
        }
        if (!o.quiet) {
            std::cout << "City model: " << city.buildingCount() << " buildings";
            if (o.lod2) std::cout << ", " << city.lod2BuildingCount() << " traced in LOD2";
            std::cout << "\n";
            std::cout << "Epochs " << epochs << ", satellite-epochs " << rows << ": " << nlos_rows
                      << " NLOS (los_prob < 0.5), " << uncertain_rows
                      << " uncertain (0.05..0.95)\n";
            if (!cn0_codes.empty()) {
                std::cout << "C/N0 changed the verdict of " << cn0_changed << " satellite-epochs\n";
            }
            std::cout << "Wrote " << o.out_path << "\n";
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
