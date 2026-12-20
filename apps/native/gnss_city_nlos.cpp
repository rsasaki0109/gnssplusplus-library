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
// See docs/city_rtk_integrity.md.
#include "cli_numbers.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>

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
        } else {
            argumentError("unknown argument " + arg, argv[0]);
        }
    }
    if (o.pos_path.empty() || o.nav_path.empty() || o.city_path.empty() || o.out_path.empty()) {
        argumentError("--pos, --nav, --city-model and --out are required", argv[0]);
    }
    if (!o.has_center) argumentError("--center is required", argv[0]);
    if (o.order < 1 || o.order > 7) argumentError("--order must be 1..7", argv[0]);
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
            libgnss::models::CityModel::loadCityGml(o.city_path, o.lat, o.lon, 0.0, o.geoid_height_m, 0.0);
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
                double los = 0.0;
                for (const auto& s : samples) {
                    if (city.lineOfSight(s.p, dir)) los += s.w;
                }
                const double prob = los / weight_sum;
                out << std::setprecision(3) << sol.time.tow << "," << sat.toString() << ","
                    << std::setprecision(4) << prob << "\n";
                ++rows;
                if (prob < 0.5) ++nlos_rows;
                if (prob > 0.05 && prob < 0.95) ++uncertain_rows;
            }
        }
        if (!o.quiet) {
            std::cout << "Epochs " << epochs << ", satellite-epochs " << rows << ": " << nlos_rows
                      << " NLOS (los_prob < 0.5), " << uncertain_rows
                      << " uncertain (0.05..0.95)\nWrote " << o.out_path << "\n";
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
