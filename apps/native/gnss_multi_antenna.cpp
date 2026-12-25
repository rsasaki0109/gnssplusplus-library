// Attitude of a small vehicle from the carrier phase of several antennas
// (docs/multi_antenna_attitude.md).
#include "cli_numbers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <libgnss++/fusion/attitude.hpp>
#include <libgnss++/fusion/multi_antenna_attitude.hpp>
#include <libgnss++/fusion/multi_antenna_inertial.hpp>
#include <libgnss++/io/imu.hpp>
#include <libgnss++/io/rinex.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Options {
    std::vector<std::string> obs_paths;
    std::vector<libgnss::Vector3d> antennas;
    std::string nav_path;
    std::string imu_path;
    std::string out_path;
    std::string method = "joint";
    libgnss::attitude::MultiAntennaConfig config;
    libgnss::attitude::BaselineWiseConfig baseline;
    libgnss::attitude::MultiAntennaInertialConfig inertial;
    bool quiet = false;
};

void printUsage(const char* name) {
    std::cout
        << "Usage: " << name << " --nav <nav.rnx> --out <attitude.csv> --obs <1.obs> --antenna <x,y,z>\n"
        << "       [--obs <2.obs> --antenna <x,y,z> ...] [--imu <imu.csv>] [options]\n"
        << "Roll, pitch and heading from the L1 carrier phase of several antennas on one vehicle.\n"
        << "Options:\n"
        << "  --obs <rnx> --antenna <x,y,z>    One antenna: its RINEX observations and its place on the\n"
        << "                                   vehicle (m, x forward, y left, z up). Repeat for each, in\n"
        << "                                   the same order\n"
        << "  --imu <csv>                      Inertial data (columns of gnss fuse, x forward, y left,\n"
        << "                                   z up), at the origin of the antenna places. The vehicle\n"
        << "                                   stands still for --rest seconds at the start. With one\n"
        << "                                   antenna: Doppler velocity and IMU only\n"
        << "  --method <joint|baselines>       joint: one search over the attitude with every antenna.\n"
        << "                                   baselines: every pair of antennas on its own, then the\n"
        << "                                   attitude of the pairs that agree; for comparison, no IMU\n"
        << "                                   (default: joint)\n"
        << "  --initial-heading <deg>          Heading at the start (one antenna needs it)\n"
        << "  --initial-heading-sigma <deg>    (default: 5)\n"
        << "  --rest <s>                       Standstill at the start (default: 2)\n"
        << "  --carrier-sigma <m>              Carrier phase error at the zenith (default: 0.004)\n"
        << "  --range-rate-sigma <m/s>         Doppler error (default: 0.1)\n"
        << "  --gyro-noise <rad/s/rtHz>        (default: 0.003)\n"
        << "  --accel-noise <m/s2/rtHz>        (default: 0.03)\n"
        << "  --multipath-time <s>             With IMU: how long an error of the carrier phase lasts;\n"
        << "                                   epochs closer than this count for less (default: 5)\n"
        << "  --min-margin <x>                 How much worse the next integers must fit (default: 25)\n"
        << "  --max-tilt <deg>                 Largest tilt searched without IMU (default: 60)\n"
        << "  --elevation-mask-deg <deg>       (default: 10)\n"
        << "  --min-cn0 <dB-Hz>                (default: 30)\n"
        << "  --baseline-ratio <x>             baselines: second best / best cost needed (default: 1)\n"
        << "  --quiet                          Suppress stdout summary\n"
        << "  -h, --help                       Show this help\n"
        << "Output columns: tow, roll_deg, pitch_deg, heading_deg (forward-right-down in north-east-down),\n"
        << "their standard deviations, fixed (carrier phase used), satellites, margin.\n";
}

[[noreturn]] void argumentError(const std::string& message, const char* name) {
    std::cerr << "Argument error: " << message << "\n\n";
    printUsage(name);
    std::exit(1);
}

Options parseArguments(int argc, char* argv[]) {
    Options o;
    const double deg = kPi / 180.0;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        }
        if (arg == "--quiet") {
            o.quiet = true;
            continue;
        }
        if (i + 1 >= argc) {
            argumentError("unknown option or missing value: " + arg, argv[0]);
        }
        const std::string value = argv[++i];
        const auto number = [&] { return libgnss_apps::optionDouble(arg, value); };
        if (arg == "--obs") {
            o.obs_paths.push_back(value);
        } else if (arg == "--antenna") {
            std::stringstream ss(value);
            std::string item;
            std::vector<double> v;
            while (std::getline(ss, item, ',')) {
                v.push_back(libgnss_apps::optionDouble(arg, item));
            }
            if (v.size() != 3) {
                argumentError("--antenna needs x,y,z", argv[0]);
            }
            o.antennas.emplace_back(v[0], v[1], v[2]);
        } else if (arg == "--nav") {
            o.nav_path = value;
        } else if (arg == "--imu") {
            o.imu_path = value;
        } else if (arg == "--out") {
            o.out_path = value;
        } else if (arg == "--method") {
            o.method = value;
        } else if (arg == "--initial-heading") {
            o.inertial.initial_yaw_rad = (90.0 - number()) * deg;
        } else if (arg == "--initial-heading-sigma") {
            o.inertial.initial_yaw_sigma_rad = number() * deg;
        } else if (arg == "--rest") {
            o.inertial.rest_s = number();
        } else if (arg == "--carrier-sigma") {
            o.config.carrier_sigma_m = number();
        } else if (arg == "--range-rate-sigma") {
            o.inertial.range_rate_sigma_mps = number();
        } else if (arg == "--gyro-noise") {
            o.inertial.gyro_noise = number();
        } else if (arg == "--accel-noise") {
            o.inertial.accel_noise = number();
        } else if (arg == "--multipath-time") {
            o.inertial.multipath_time_s = number();
        } else if (arg == "--min-margin") {
            o.config.min_margin = number();
        } else if (arg == "--max-tilt") {
            o.config.max_tilt_deg = number();
        } else if (arg == "--elevation-mask-deg") {
            o.config.elevation_mask_deg = number();
        } else if (arg == "--min-cn0") {
            o.config.min_cn0_dbhz = number();
        } else if (arg == "--baseline-ratio") {
            o.baseline.min_ratio = number();
        } else {
            argumentError("unknown option: " + arg, argv[0]);
        }
    }
    if (o.nav_path.empty() || o.out_path.empty() || o.obs_paths.empty()) {
        argumentError("--nav, --out and --obs are required", argv[0]);
    }
    if (o.obs_paths.size() != o.antennas.size()) {
        argumentError("one --antenna per --obs", argv[0]);
    }
    if (o.method != "joint" && o.method != "baselines") {
        argumentError("--method must be joint or baselines", argv[0]);
    }
    if (o.imu_path.empty() && o.antennas.size() < 3) {
        argumentError("without --imu at least three antennas are needed", argv[0]);
    }
    if (o.method == "baselines" && !o.imu_path.empty()) {
        argumentError("--method baselines does not use an IMU", argv[0]);
    }
    if (!o.imu_path.empty() && o.antennas.size() == 1 && !o.inertial.initial_yaw_rad) {
        argumentError("one antenna needs --initial-heading", argv[0]);
    }
    if (!(o.config.carrier_sigma_m > 0.0) || !(o.inertial.range_rate_sigma_mps > 0.0)) {
        argumentError("the measurement errors must be positive", argv[0]);
    }
    return o;
}

/// Epochs of several receivers side by side, by time tag (1 ms).
std::vector<std::vector<libgnss::ObservationData>> readObservations(const std::vector<std::string>& paths) {
    std::vector<std::vector<libgnss::ObservationData>> per_antenna;
    for (const auto& path : paths) {
        libgnss::io::RINEXReader reader;
        libgnss::io::RINEXReader::RINEXHeader header;
        if (!reader.open(path) || !reader.readHeader(header)) {
            throw std::runtime_error("cannot read observation file " + path);
        }
        std::vector<libgnss::ObservationData> epochs;
        libgnss::ObservationData epoch;
        while (reader.readObservationEpoch(epoch)) {
            epochs.push_back(epoch);
        }
        per_antenna.push_back(std::move(epochs));
    }
    std::vector<std::size_t> next(paths.size(), 0);
    std::vector<std::vector<libgnss::ObservationData>> out;
    while (true) {
        const libgnss::GNSSTime* earliest = nullptr;
        for (std::size_t a = 0; a < paths.size(); ++a) {
            if (next[a] < per_antenna[a].size() &&
                (earliest == nullptr || per_antenna[a][next[a]].time < *earliest)) {
                earliest = &per_antenna[a][next[a]].time;
            }
        }
        if (earliest == nullptr) {
            return out;
        }
        const libgnss::GNSSTime time = *earliest;
        std::vector<libgnss::ObservationData> row;
        for (std::size_t a = 0; a < paths.size(); ++a) {
            if (next[a] < per_antenna[a].size() && std::abs(per_antenna[a][next[a]].time - time) < 1e-3) {
                row.push_back(std::move(per_antenna[a][next[a]]));
                ++next[a];
            } else {
                row.emplace_back(time);
            }
        }
        out.push_back(std::move(row));
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const Options o = parseArguments(argc, argv);
        libgnss::NavigationData nav;
        libgnss::io::RINEXReader nav_reader;
        if (!nav_reader.open(o.nav_path) || !nav_reader.readNavigationData(nav)) {
            std::cerr << "Error: cannot read navigation file " << o.nav_path << "\n";
            return 1;
        }
        const auto epochs = readObservations(o.obs_paths);
        libgnss::ImuSeries imu;
        if (!o.imu_path.empty()) {
            const auto loaded = libgnss::loadImuCsv(o.imu_path, imu);
            if (!loaded.ok) {
                std::cerr << "Error: cannot read IMU file: " << loaded.error << "\n";
                return 1;
            }
            imu.sortByTime();
        }
        Eigen::Matrix3Xd body(3, static_cast<Eigen::Index>(o.antennas.size()));
        for (std::size_t a = 0; a < o.antennas.size(); ++a) {
            body.col(static_cast<Eigen::Index>(a)) = o.antennas[a];
        }
        std::ofstream out(o.out_path);
        if (!out) {
            std::cerr << "Error: cannot write " << o.out_path << "\n";
            return 1;
        }
        out << "tow,roll_deg,pitch_deg,heading_deg,roll_sigma_deg,pitch_sigma_deg,heading_sigma_deg,"
               "fixed,satellites,margin\n"
            << std::fixed;

        libgnss::Vector3d position = libgnss::Vector3d::Zero();
        libgnss::attitude::MultiAntennaInertial filter(body, o.config, o.inertial);
        std::size_t next_imu = 0;
        std::size_t written = 0;
        std::size_t fixed = 0;
        for (const auto& antennas : epochs) {
            const libgnss::GNSSTime time = antennas.front().time;
            for (; next_imu < imu.samples.size() && imu.samples[next_imu].time <= time; ++next_imu) {
                filter.processImu(imu.samples[next_imu]);
            }
            for (const auto& antenna : antennas) {
                if (libgnss::attitude::approximatePosition(antenna, nav, &position)) {
                    break;
                }
            }
            if (position.norm() < 1.0) {
                continue;
            }
            // With an IMU a lone antenna's satellites still give its velocity.
            const auto epoch = libgnss::attitude::prepareMultiAntennaEpoch(antennas, nav, position, o.config);
            libgnss::attitude::MultiAntennaFix fix;
            Eigen::Quaterniond q;
            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            if (!o.imu_path.empty()) {
                fix = filter.processEpoch(epoch);
                if (!filter.initialized()) {
                    continue;
                }
                q = filter.attitude();
                covariance = filter.attitudeCovariance();
            } else {
                fix = o.method == "joint"
                          ? libgnss::attitude::solveMultiAntennaAttitude(epoch, body, {}, o.config)
                          : libgnss::attitude::solveBaselineWiseAttitude(epoch, body, o.config, o.baseline);
                if (!fix.fixed) {
                    continue;
                }
                q = fix.q;
                if (o.method == "joint") {
                    covariance = fix.information.inverse() * std::max(1.0, fix.chi2 / fix.dof);
                }
            }
            const Eigen::Vector3d rpy = libgnss::attitude::fluEnuToFrdNedRpyDegrees(q);
            const Eigen::Vector3d sigma =
                libgnss::attitude::fluEnuToFrdNedRpyCovarianceDeg2(q, covariance).diagonal().cwiseSqrt();
            out << std::setprecision(3) << time.tow << std::setprecision(4);
            for (int k = 0; k < 3; ++k) {
                out << "," << rpy(k);
            }
            for (int k = 0; k < 3; ++k) {
                out << "," << sigma(k);
            }
            out << "," << (fix.fixed ? 1 : 0) << "," << epoch.satellites.size() << "," << std::setprecision(1)
                << std::min(fix.margin, 9999.0) << "\n";
            ++written;
            fixed += fix.fixed ? 1 : 0;
        }
        if (!o.quiet) {
            std::cout << epochs.size() << " epochs of " << o.antennas.size() << " antennas: attitude at " << written
                      << ", carrier phase fixed at " << fixed;
            if (!o.imu_path.empty()) {
                std::cout << ", " << filter.restarts() << " restarts";
            }
            std::cout << " -> " << o.out_path << "\n";
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
