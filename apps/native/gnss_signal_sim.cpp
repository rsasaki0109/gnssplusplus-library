// GPS L1 C/A baseband I/Q simulator: broadcast nav + static receiver -> sc8/sc16 file.
#include "cli_numbers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/navigation.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/signal/signal_simulator.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Options {
    std::string nav_path;
    std::string out_path;
    std::string summary_json_path;
    std::string obs_path;
    double obs_interval_s = 0.1;
    libgnss::signal::SignalSimulatorConfig sim;
    bool has_position = false;
    bool has_week = false;
    bool has_tow = false;
    int bits = 8;
    double scale = 0.0;
    bool quiet = false;
    std::string city_path;
    double geoid_height_m = 36.7;
    bool has_spoof_offset = false;
    libgnss::Vector3d spoof_offset_enu = libgnss::Vector3d::Zero();
};

void printUsage(const char* program_name) {
    std::cout
        << "Usage: " << program_name << " --nav <nav.rnx> --out <capture.bin> (--receiver-llh <lat> <lon> <h> | --receiver-ecef <x> <y> <z>) [options]\n"
        << "Writes GPS L1 C/A complex baseband samples (interleaved I/Q) for a static receiver,\n"
        << "or a moving one with --motion.\n"
        << "Options:\n"
        << "  --gps-week <week> --tow <s>      Start time of the first sample (default: the earliest GPS\n"
        << "                                   ephemeris toe in the nav file)\n"
        << "  --motion <csv>                   Move the antenna: rows seconds,x,y,z (ECEF m, seconds from\n"
        << "                                   the first sample, linear in between); replaces --receiver-*.\n"
        << "                                   Three more columns are the ECEF direction the antenna points\n"
        << "                                   to: satellites below its own horizon are not received\n"
        << "  --antenna-edge-loss <dB>         With those columns: C/N0 lost at 90 deg off the direction\n"
        << "                                   (default: 0)\n"
        << "  --body-reflector <m>,<dB>        With those columns: a plane of the vehicle this far below\n"
        << "                                   the antenna adds an echo this much weaker (try 0.05,14)\n"
        << "  --obs-out <rnx>                  Write what a receiver would measure as RINEX, with thermal\n"
        << "                                   noise from the C/N0, instead of or besides the samples\n"
        << "                                   (thousands of times faster than --out and signal-rx)\n"
        << "  --obs-interval <s>               Interval of --obs-out (default: 0.1)\n"
        << "  --duration <s>                   Capture length (default: 1)\n"
        << "  --sample-rate <Hz>               Complex sample rate (default: 2048000)\n"
        << "  --if <Hz>                        Intermediate frequency (default: 0)\n"
        << "  --cn0 <dB-Hz>                    C/N0 of every satellite (default: 45)\n"
        << "  --elevation-mask-deg <deg>       Skip satellites below this elevation (default: 10)\n"
        << "  --prns <a,b,...>                 Only these GPS PRNs\n"
        << "  --bits <8|16>                    Sample format sc8 or sc16 (default: 8)\n"
        << "  --scale <factor>                 Sample scale; noise sigma is 1 before scaling\n"
        << "                                   (default: 16 for sc8, 1000 for sc16)\n"
        << "  --seed <n>                       Noise seed (default: 1)\n"
        << "  --no-noise                       Noise-free samples\n"
        << "  --no-iono / --no-tropo           Leave out the ionosphere / troposphere delay\n"
        << "  --urban-canyon <az> <w> <h>      Street running along azimuth az [deg] with walls w m\n"
        << "                                   either side, h m above the antenna: walls block line\n"
        << "                                   of sight and the far wall reflects (NLOS/multipath)\n"
        << "  --reflection-loss-db <dB>        Power lost at a wall reflection (default: 6)\n"
        << "  --canyon-cross-offset <m>        Antenna offset from the street centre line,\n"
        << "                                   positive to the right of the street (default: 0)\n"
        << "  --city-model <gml>               3D city model (PLATEAU CityGML LOD1, EPSG:6697) around\n"
        << "                                   the receiver: walls block line of sight and reflect\n"
        << "  --geoid-height <m>               Geoid height added to the model's heights (default: 36.7)\n"
        << "  --echo <prn>,<excess m>,<dB>[,<phase deg>]\n"
        << "                                   Extra path for one PRN (repeatable)\n"
        << "  --block-los <a,b,...>            Remove the direct path of these PRNs\n"
        << "  --cn0-elevation-loss <dB>        C/N0 lost from the zenith to the horizon, scaled by\n"
        << "                                   1 - sin(elevation) (default: 0)\n"
        << "  --spoof-llh <lat> <lon> <h>      Add a spoofer that leads the receiver to this position\n"
        << "  --spoof-offset <e> <n> <u>       ... or to this offset (m) from the receiver\n"
        << "  --spoof-cn0 <dB-Hz>              C/N0 of every spoofed signal (default: 50)\n"
        << "  --spoof-delay-m <m>              Common extra path of the spoofed signals (default: 3000)\n"
        << "  --spoof-only                     Leave out the real signals (jammed)\n"
        << "  --summary-json <path>            Write the simulated satellites as JSON\n"
        << "  --quiet                          Suppress stdout summary\n"
        << "  -h, --help                       Show this help\n";
}

[[noreturn]] void argumentError(const std::string& message, const char* program_name) {
    std::cerr << "Argument error: " << message << "\n\n";
    printUsage(program_name);
    std::exit(1);
}

std::vector<int> parsePrns(const std::string& arg, const std::string& value) {
    std::vector<int> prns;
    std::stringstream ss(value);
    std::string item;
    while (std::getline(ss, item, ',')) {
        if (item.empty()) {
            continue;
        }
        const int prn = libgnss_apps::optionInt(arg, item);
        if (prn < 1 || prn > 32) {
            throw std::invalid_argument(arg + ": PRN must be 1-32");
        }
        prns.push_back(prn);
    }
    return prns;
}

/// Rows `seconds,x,y,z[,ux,uy,uz]`: position and, if given, boresight; a header line is skipped.
void loadMotion(const std::string& path, libgnss::signal::SignalSimulatorConfig& sim) {
    struct Row {
        double t = 0.0;
        libgnss::Vector3d position;
        libgnss::Vector3d boresight;
    };
    std::ifstream in(path);
    auto rows = std::make_shared<std::vector<Row>>();
    std::string line;
    int columns = 0;
    while (std::getline(in, line)) {
        double v[7] = {};
        const int got = std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2],
                                    &v[3], &v[4], &v[5], &v[6]);
        if (got < 1) {
            continue;
        }
        if ((got != 4 && got != 7) || (columns != 0 && got != columns)) {
            throw std::invalid_argument("--motion: every row needs seconds,x,y,z or seconds,x,y,z,ux,uy,uz in " + path);
        }
        columns = got;
        if (!rows->empty() && v[0] <= rows->back().t) {
            throw std::invalid_argument("--motion: times must increase in " + path);
        }
        rows->push_back({v[0], libgnss::Vector3d(v[1], v[2], v[3]), libgnss::Vector3d(v[4], v[5], v[6])});
    }
    if (rows->empty()) {
        throw std::invalid_argument("--motion: no rows seconds,x,y,z in " + path);
    }
    const auto at = [rows](double t, auto member) {
        const auto after = std::upper_bound(rows->begin(), rows->end(), t,
                                            [](double v, const Row& row) { return v < row.t; });
        if (after == rows->begin()) {
            return libgnss::Vector3d(rows->front().*member);
        }
        if (after == rows->end()) {
            return libgnss::Vector3d(rows->back().*member);
        }
        const Row& a = *(after - 1);
        const double f = (t - a.t) / (after->t - a.t);
        return libgnss::Vector3d((1.0 - f) * a.*member + f * (*after).*member);
    };
    sim.receiver_ecef = rows->front().position;
    sim.receiver_motion = [at](double t) { return at(t, &Row::position); };
    if (columns == 7) {
        sim.antenna_boresight = [at](double t) { return at(t, &Row::boresight); };
    }
}

/// `--obs-out`: what a receiver would measure, with thermal noise from the
/// C/N0 (20 Hz carrier loop, 1 Hz code loop, 1 chip between early and late).
bool writeObservations(const libgnss::signal::SignalSimulator& sim,
                       const libgnss::signal::SignalSimulatorConfig& config, double interval_s,
                       const std::string& path, std::size_t* epochs) {
    constexpr double kChipM = 293.05;
    constexpr double kLostDbHz = 28.0;
    libgnss::io::RINEXReader::RINEXHeader header;
    header.version = 3.04;
    header.file_type = libgnss::io::RINEXReader::FileType::OBSERVATION;
    header.satellite_system = "G";
    header.program = "gnss_signal_sim";
    header.run_by = "libgnss++";
    header.marker_name = "SIGNAL_SIM";
    header.receiver_type = "LIBGNSS++ SIM";
    header.antenna_type = "UNKNOWN";
    header.interval = interval_s;
    libgnss::io::RINEXWriter writer;
    if (!writer.createObservationFile(path, header)) {
        return false;
    }
    std::mt19937 rng(config.noise_seed);
    std::normal_distribution<double> gauss(0.0, 1.0);
    std::uniform_int_distribution<int> integer(-100000, 100000);
    std::map<int, int> ambiguity;  // drawn anew after every loss of lock
    const long long count = static_cast<long long>(std::floor(config.duration_s / interval_s + 1e-9));
    for (long long k = 0; k < count; ++k) {
        const double t = static_cast<double>(k) * interval_s;
        libgnss::ObservationData epoch(config.start + t);
        std::map<int, int> kept;
        for (const auto& m : sim.measure(t)) {
            if (m.cn0_dbhz < kLostDbHz) {
                continue;
            }
            const auto before = ambiguity.find(m.prn);
            const int n = before != ambiguity.end() ? before->second : integer(rng);
            kept[m.prn] = n;
            const double cn0 = std::pow(10.0, m.cn0_dbhz / 10.0);
            const double noise = config.add_noise ? 1.0 : 0.0;
            const double carrier = std::sqrt(20.0 / cn0 * (1.0 + 500.0 / cn0)) / (2.0 * kPi);
            libgnss::Observation obs(libgnss::SatelliteId(libgnss::GNSSSystem::GPS, static_cast<uint8_t>(m.prn)),
                                     libgnss::SignalType::GPS_L1CA);
            obs.pseudorange = m.pseudorange_m + noise * kChipM * std::sqrt(0.5 / cn0) * gauss(rng);
            obs.has_pseudorange = true;
            obs.pseudorange_observation_type = "C1C";
            obs.carrier_phase = m.carrier_cycles + n + noise * carrier * gauss(rng);
            obs.has_carrier_phase = true;
            obs.carrier_phase_observation_type = "L1C";
            // Phase difference over 20 ms, as gnss signal-rx.
            obs.doppler = m.doppler_hz + noise * std::sqrt(2.0) * carrier / 0.02 * gauss(rng);
            obs.has_doppler = true;
            obs.snr = m.cn0_dbhz;
            obs.loss_of_lock = k > 0 && before == ambiguity.end();
            obs.valid = true;
            epoch.addObservation(obs);
        }
        ambiguity = std::move(kept);
        if (!epoch.observations.empty()) {
            writer.writeObservationEpoch(epoch);
            ++*epochs;
        }
    }
    return true;
}

Options parseArguments(int argc, char* argv[]) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--nav" && i + 1 < argc) {
            o.nav_path = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            o.out_path = argv[++i];
        } else if (arg == "--summary-json" && i + 1 < argc) {
            o.summary_json_path = argv[++i];
        } else if (arg == "--receiver-llh" && i + 3 < argc) {
            const double lat = libgnss_apps::optionDouble(arg, argv[i + 1]);
            const double lon = libgnss_apps::optionDouble(arg, argv[i + 2]);
            const double h = libgnss_apps::optionDouble(arg, argv[i + 3]);
            i += 3;
            o.sim.receiver_ecef = libgnss::geodetic2ecef(lat * kPi / 180.0, lon * kPi / 180.0, h);
            o.has_position = true;
        } else if (arg == "--receiver-ecef" && i + 3 < argc) {
            o.sim.receiver_ecef = libgnss::Vector3d(libgnss_apps::optionDouble(arg, argv[i + 1]),
                                                    libgnss_apps::optionDouble(arg, argv[i + 2]),
                                                    libgnss_apps::optionDouble(arg, argv[i + 3]));
            i += 3;
            o.has_position = true;
        } else if (arg == "--motion" && i + 1 < argc) {
            const std::string path = argv[++i];
            try {
                loadMotion(path, o.sim);
            } catch (const std::exception& e) {
                argumentError(e.what(), argv[0]);
            }
            o.has_position = true;
        } else if (arg == "--antenna-edge-loss" && i + 1 < argc) {
            o.sim.antenna_edge_loss_db = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--body-reflector" && i + 1 < argc) {
            std::stringstream ss(argv[++i]);
            std::string depth;
            std::string loss;
            if (!std::getline(ss, depth, ',') || !std::getline(ss, loss, ',')) {
                argumentError("--body-reflector needs <m>,<dB>", argv[0]);
            }
            o.sim.body_reflector_m = libgnss_apps::optionDouble(arg, depth);
            o.sim.body_reflection_loss_db = libgnss_apps::optionDouble(arg, loss);
        } else if (arg == "--obs-out" && i + 1 < argc) {
            o.obs_path = argv[++i];
        } else if (arg == "--obs-interval" && i + 1 < argc) {
            o.obs_interval_s = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--gps-week" && i + 1 < argc) {
            o.sim.start.week = libgnss_apps::optionInt(arg, argv[++i]);
            o.has_week = true;
        } else if (arg == "--tow" && i + 1 < argc) {
            o.sim.start.tow = libgnss_apps::optionDouble(arg, argv[++i]);
            o.has_tow = true;
        } else if (arg == "--duration" && i + 1 < argc) {
            o.sim.duration_s = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--sample-rate" && i + 1 < argc) {
            o.sim.sample_rate_hz = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--if" && i + 1 < argc) {
            o.sim.if_hz = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--cn0" && i + 1 < argc) {
            o.sim.cn0_dbhz = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--elevation-mask-deg" && i + 1 < argc) {
            o.sim.elevation_mask_deg = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--prns" && i + 1 < argc) {
            o.sim.prns = parsePrns(arg, argv[++i]);
        } else if (arg == "--bits" && i + 1 < argc) {
            o.bits = libgnss_apps::optionInt(arg, argv[++i]);
        } else if (arg == "--scale" && i + 1 < argc) {
            o.scale = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--seed" && i + 1 < argc) {
            o.sim.noise_seed = static_cast<uint32_t>(libgnss_apps::optionUnsigned(arg, argv[++i]));
        } else if (arg == "--urban-canyon" && i + 3 < argc) {
            o.sim.canyon.enabled = true;
            o.sim.canyon.street_azimuth_deg = libgnss_apps::optionDouble(arg, argv[i + 1]);
            o.sim.canyon.half_width_m = libgnss_apps::optionDouble(arg, argv[i + 2]);
            o.sim.canyon.building_height_m = libgnss_apps::optionDouble(arg, argv[i + 3]);
            i += 3;
            if (!(o.sim.canyon.half_width_m > 0.0) || o.sim.canyon.building_height_m < 0.0) {
                argumentError("--urban-canyon needs a positive width and a non-negative height",
                              argv[0]);
            }
        } else if (arg == "--city-model" && i + 1 < argc) {
            o.city_path = argv[++i];
        } else if (arg == "--geoid-height" && i + 1 < argc) {
            o.geoid_height_m = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--canyon-cross-offset" && i + 1 < argc) {
            o.sim.canyon.cross_offset_m = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--reflection-loss-db" && i + 1 < argc) {
            o.sim.canyon.reflection_loss_db = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--echo" && i + 1 < argc) {
            std::stringstream ss(argv[++i]);
            std::string item;
            std::vector<double> v;
            while (std::getline(ss, item, ',')) {
                v.push_back(libgnss_apps::optionDouble(arg, item));
            }
            if (v.size() < 3 || v.size() > 4 || v[0] < 1 || v[0] > 32 || !(v[1] > 0.0)) {
                argumentError("--echo takes <prn 1-32>,<excess m > 0>,<dB>[,<phase deg>]", argv[0]);
            }
            libgnss::signal::SignalEcho echo;
            echo.prn = static_cast<int>(v[0]);
            echo.excess_delay_m = v[1];
            echo.relative_power_db = v[2];
            if (v.size() == 4) {
                echo.phase_deg = v[3];
            }
            o.sim.echoes.push_back(echo);
        } else if (arg == "--block-los" && i + 1 < argc) {
            const auto prns = parsePrns(arg, argv[++i]);
            o.sim.los_blocked.insert(o.sim.los_blocked.end(), prns.begin(), prns.end());
        } else if (arg == "--cn0-elevation-loss" && i + 1 < argc) {
            o.sim.cn0_elevation_loss_db = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--spoof-llh" && i + 3 < argc) {
            const double lat = libgnss_apps::optionDouble(arg, argv[i + 1]);
            const double lon = libgnss_apps::optionDouble(arg, argv[i + 2]);
            const double h = libgnss_apps::optionDouble(arg, argv[i + 3]);
            i += 3;
            o.sim.spoofer.enabled = true;
            o.sim.spoofer.fake_receiver_ecef =
                libgnss::geodetic2ecef(lat * kPi / 180.0, lon * kPi / 180.0, h);
            o.has_spoof_offset = false;
        } else if (arg == "--spoof-offset" && i + 3 < argc) {
            o.spoof_offset_enu = libgnss::Vector3d(libgnss_apps::optionDouble(arg, argv[i + 1]),
                                                   libgnss_apps::optionDouble(arg, argv[i + 2]),
                                                   libgnss_apps::optionDouble(arg, argv[i + 3]));
            i += 3;
            o.sim.spoofer.enabled = true;
            o.has_spoof_offset = true;
        } else if (arg == "--spoof-cn0" && i + 1 < argc) {
            o.sim.spoofer.cn0_dbhz = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--spoof-delay-m" && i + 1 < argc) {
            o.sim.spoofer.delay_m = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--spoof-only") {
            o.sim.spoofer.suppress_authentic = true;
        } else if (arg == "--no-noise") {
            o.sim.add_noise = false;
        } else if (arg == "--no-iono") {
            o.sim.apply_ionosphere = false;
        } else if (arg == "--no-tropo") {
            o.sim.apply_troposphere = false;
        } else if (arg == "--quiet") {
            o.quiet = true;
        } else {
            argumentError("unknown or incomplete argument: " + arg, argv[0]);
        }
    }
    if (o.nav_path.empty()) {
        argumentError("--nav is required", argv[0]);
    }
    if (o.out_path.empty() && o.obs_path.empty()) {
        argumentError("--out or --obs-out is required", argv[0]);
    }
    if (o.obs_interval_s <= 0.0) {
        argumentError("--obs-interval must be positive", argv[0]);
    }
    if ((o.sim.body_reflector_m > 0.0 || o.sim.antenna_edge_loss_db != 0.0) && !o.sim.antenna_boresight) {
        argumentError("--antenna-edge-loss and --body-reflector need the direction columns of --motion", argv[0]);
    }
    if (!o.has_position || o.sim.receiver_ecef.norm() < 1.0) {
        argumentError("--receiver-llh or --receiver-ecef is required", argv[0]);
    }
    if (std::abs(o.sim.canyon.cross_offset_m) >= o.sim.canyon.half_width_m) {
        argumentError("--canyon-cross-offset must be inside the street", argv[0]);
    }
    if (o.has_week != o.has_tow) {
        argumentError("--gps-week and --tow go together", argv[0]);
    }
    if (o.bits != 8 && o.bits != 16) {
        argumentError("--bits must be 8 or 16", argv[0]);
    }
    if (!(o.sim.duration_s > 0.0)) {
        argumentError("--duration must be positive", argv[0]);
    }
    if (o.scale <= 0.0) {
        o.scale = o.bits == 8 ? 16.0 : 1000.0;
    }
    if (o.sim.spoofer.suppress_authentic && !o.sim.spoofer.enabled) {
        argumentError("--spoof-only needs --spoof-llh or --spoof-offset", argv[0]);
    }
    if (o.has_spoof_offset) {
        double lat = 0.0;
        double lon = 0.0;
        double h = 0.0;
        libgnss::ecef2geodetic(o.sim.receiver_ecef, lat, lon, h);
        o.sim.spoofer.fake_receiver_ecef =
            o.sim.receiver_ecef + libgnss::enu2ecef(o.spoof_offset_enu, lat, lon);
    }
    return o;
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
        if (!o.has_week) {
            bool found = false;
            for (const auto& [sat, ephs] : nav.ephemeris_data) {
                if (sat.system != libgnss::GNSSSystem::GPS) {
                    continue;
                }
                for (const auto& eph : ephs) {
                    if (!found || eph.toe - o.sim.start < 0.0) {
                        o.sim.start = eph.toe;
                        found = true;
                    }
                }
            }
            if (!found) {
                std::cerr << "Error: no GPS ephemeris in " << o.nav_path << "\n";
                return 1;
            }
        }

        if (!o.city_path.empty()) {
            double lat = 0.0;
            double lon = 0.0;
            double h = 0.0;
            libgnss::ecef2geodetic(o.sim.receiver_ecef, lat, lon, h);
            auto city = std::make_shared<libgnss::models::CityModel>(
                libgnss::models::CityModel::loadCityGml(o.city_path, lat * 180.0 / kPi,
                                                        lon * 180.0 / kPi, h, o.geoid_height_m,
                                                        500.0));
            if (!o.quiet) {
                std::cout << "City model: " << city->buildingCount() << " buildings, "
                          << city->wallTriangleCount() << " wall triangles within 500 m\n";
            }
            if (city->indoor(city->toEnu(o.sim.receiver_ecef))) {
                std::cerr << "Error: the receiver is inside a building of the city model\n";
                return 1;
            }
            o.sim.city = city;
        }
        libgnss::signal::SignalSimulator sim(o.sim, nav);
        if (sim.satellites().empty()) {
            std::cerr << "Error: no GPS satellite with ephemeris above the mask at week "
                      << o.sim.start.week << " tow " << o.sim.start.tow << "\n";
            return 1;
        }
        std::size_t epochs = 0;
        if (!o.obs_path.empty() && !writeObservations(sim, o.sim, o.obs_interval_s, o.obs_path, &epochs)) {
            std::cerr << "Error: cannot write " << o.obs_path << "\n";
            return 1;
        }
        if (!o.out_path.empty()) {
            std::ofstream out(o.out_path, std::ios::binary);
            if (!out) {
                std::cerr << "Error: cannot write " << o.out_path << "\n";
                return 1;
            }
            const float scale = static_cast<float>(o.scale);
            sim.generate([&](const std::complex<float>* s, std::size_t n) {
                libgnss::signal::writeIqSamples(out, s, n, o.bits, scale);
            });
            out.close();
        }

        if (!o.summary_json_path.empty()) {
            std::ofstream js(o.summary_json_path);
            js << std::setprecision(12) << "{\n  \"gps_week\": " << o.sim.start.week
               << ",\n  \"tow\": " << o.sim.start.tow << ",\n  \"duration_s\": " << o.sim.duration_s
               << ",\n  \"sample_rate_hz\": " << o.sim.sample_rate_hz << ",\n  \"if_hz\": " << o.sim.if_hz
               << ",\n  \"bits\": " << o.bits << ",\n  \"scale\": " << o.scale
               << ",\n  \"receiver_ecef\": [" << o.sim.receiver_ecef.x() << ", "
               << o.sim.receiver_ecef.y() << ", " << o.sim.receiver_ecef.z()
               << "],\n  \"satellites\": [";
            bool first = true;
            for (const auto& s : sim.satellites()) {
                js << (first ? "\n" : ",\n") << "    {\"prn\": " << s.prn << ", \"elevation_deg\": "
                   << s.elevation_deg << ", \"azimuth_deg\": " << s.azimuth_deg
                   << ", \"doppler_hz\": " << s.doppler_hz << ", \"code_phase_chips\": "
                   << s.code_phase_chips << ", \"pseudorange_m\": " << s.pseudorange_m
                   << ", \"propagation\": \"" << libgnss::signal::propagationKindName(s.kind)
                   << "\", \"echo_excess_m\": " << s.echo_excess_m
                   << ", \"echo_relative_db\": " << s.echo_relative_db
                   << ", \"cn0_dbhz\": " << s.cn0_dbhz << "}";
                first = false;
            }
            js << "\n  ]";
            const auto& sp = o.sim.spoofer;
            if (sp.enabled) {
                double lat = 0.0;
                double lon = 0.0;
                double h = 0.0;
                libgnss::ecef2geodetic(sp.fake_receiver_ecef, lat, lon, h);
                js << ",\n  \"spoofer\": {\"fake_receiver_ecef\": [" << sp.fake_receiver_ecef.x() << ", "
                   << sp.fake_receiver_ecef.y() << ", " << sp.fake_receiver_ecef.z()
                   << "], \"fake_receiver_llh\": [" << lat * 180.0 / kPi << ", " << lon * 180.0 / kPi
                   << ", " << h << "], \"cn0_dbhz\": " << sp.cn0_dbhz << ", \"delay_m\": " << sp.delay_m
                   << ", \"suppress_authentic\": " << (sp.suppress_authentic ? "true" : "false")
                   << ",\n    \"satellites\": [";
                bool first_spoofed = true;
                for (const auto& s : sim.spoofedSatellites()) {
                    js << (first_spoofed ? "\n      " : ",\n      ") << "{\"prn\": " << s.prn
                       << ", \"elevation_deg\": " << s.elevation_deg << ", \"azimuth_deg\": "
                       << s.azimuth_deg << ", \"doppler_hz\": " << s.doppler_hz
                       << ", \"code_phase_chips\": " << s.code_phase_chips
                       << ", \"pseudorange_m\": " << s.pseudorange_m << ", \"cn0_dbhz\": " << s.cn0_dbhz << "}";
                    first_spoofed = false;
                }
                js << "\n    ]}";
            }
            js << "\n}\n";
        }

        if (!o.quiet) {
            if (!o.out_path.empty()) {
                std::cout << "Simulated " << sim.totalSamples() << " samples (" << o.sim.duration_s
                          << " s at " << o.sim.sample_rate_hz << " Hz, sc" << o.bits << ") from week "
                          << o.sim.start.week << " tow " << std::fixed << std::setprecision(3)
                          << o.sim.start.tow << " -> " << o.out_path << "\n";
            }
            if (!o.obs_path.empty()) {
                std::cout << "Wrote " << epochs << " epochs -> " << o.obs_path << "\n";
            }
            std::cout << " PRN   el[deg]  az[deg]  doppler[Hz]  code[chip]  path\n";
            for (const auto& s : sim.satellites()) {
                std::cout << " G" << std::setw(2) << std::setfill('0') << s.prn << std::setfill(' ')
                          << std::setw(9) << std::setprecision(1) << s.elevation_deg << std::setw(9)
                          << s.azimuth_deg << std::setw(13) << s.doppler_hz << std::setw(12)
                          << std::setprecision(2) << s.code_phase_chips << "  "
                          << libgnss::signal::propagationKindName(s.kind);
                if (s.kind == libgnss::signal::PropagationKind::Nlos ||
                    s.kind == libgnss::signal::PropagationKind::LosMultipath) {
                    std::cout << " (echo +" << std::setprecision(1) << s.echo_excess_m << " m, "
                              << s.echo_relative_db << " dB)";
                }
                std::cout << "\n";
            }
            if (o.sim.spoofer.enabled) {
                std::cout << "Spoofer: " << sim.spoofedSatellites().size() << " signals at "
                          << std::setprecision(1) << o.sim.spoofer.cn0_dbhz << " dB-Hz"
                          << (o.sim.spoofer.suppress_authentic ? ", real signals left out" : "") << "\n";
            }
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
