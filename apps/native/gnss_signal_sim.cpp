// GPS / QZSS L1 C/A and Galileo E1 baseband I/Q simulator: broadcast nav + static or moving receiver -> sc8/sc16 file.
#include "cli_numbers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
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
#include <libgnss++/signal/l1_satellites.hpp>
#include <libgnss++/signal/receiver_model.hpp>
#include <libgnss++/signal/signal_simulator.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Options {
    std::string nav_path;
    std::string out_path;
    std::string summary_json_path;
    std::string obs_path;
    double obs_interval_s = 0.1;
    std::vector<libgnss::signal::ReceiverBand> obs_bands;  ///< empty: measure() on L1
    int obs_runs = 1;
    libgnss::signal::SignalSimulatorConfig sim;
    std::string track_path;
    double track_speed_mps = 0.0;  ///< > 0: the track is a route without times
    double track_height_m = 0.0;
    bool has_track_height = false;
    std::string truth_csv_path;
    bool has_position = false;
    bool has_duration = false;
    bool has_week = false;
    bool has_tow = false;
    int bits = 8;
    double scale = 0.0;
    bool agc = false;
    bool quiet = false;
    std::vector<std::string> jam_options;  ///< given without --jam so far
    std::string city_path;
    double geoid_height_m = 36.7;
    bool has_spoof_offset = false;
    libgnss::Vector3d spoof_offset_enu = libgnss::Vector3d::Zero();
};

void printUsage(const char* program_name) {
    std::cout
        << "Usage: " << program_name << " --nav <nav.rnx> --out <capture.bin> (--receiver-llh <lat> <lon> <h> | --receiver-ecef <x> <y> <z> | --track <csv>) [options]\n"
        << "Writes GPS L1 C/A complex baseband samples (interleaved I/Q) for a static or moving receiver.\n"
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
        << "  --obs-bands <L1[,L2][,L5]>       With --obs-out: run the tracking loops of a receiver on\n"
        << "                                   computed correlator outputs, so that echoes, loss of lock\n"
        << "                                   and re-acquisition show, in these bands (L2: L2C, E5b,\n"
        << "                                   B3I; L5: L5, E5a, B2a). As gnss signal-rx --reacquire\n"
        << "                                   would receive --out, but in a second and on more bands\n"
        << "  --obs-runs <n>                   With --obs-bands: n files <--obs-out>_1, _2, ... (before the\n"
        << "                                   extension), whose noise seeds count up from --seed\n"
        << "  --track <csv>                    Moving receiver: time[s],lat[deg],lon[deg],height[m]\n"
        << "                                   per line, joined by a smooth curve\n"
        << "  --track-speed <m/s>              The --track lines are lat,lon[,height] without times:\n"
        << "                                   drive that route at this speed, corners rounded\n"
        << "  --track-height <m>               Ellipsoid height of route points without one (default: 0)\n"
        << "  --truth-csv <path>               Write the true positions every 0.1 s (PPC reference CSV)\n"
        << "  --duration <s>                   Capture length (default: 1, or the whole --track)\n"
        << "  --sample-rate <Hz>               Complex sample rate (default: 2048000)\n"
        << "  --if <Hz>                        Intermediate frequency (default: 0)\n"
        << "  --cn0 <dB-Hz>                    C/N0 of every satellite (default: 45)\n"
        << "  --elevation-mask-deg <deg>       Skip satellites below this elevation (default: 10)\n"
        << "  --prns <a,b,...>                 Only these satellites (5 or G05, J02, E11, C24)\n"
        << "  --qzss                           Add the QZSS satellites of the nav file (J01-J09)\n"
        << "  --galileo                        Add the Galileo satellites (E1-B/E1-C, BOC(1,1))\n"
        << "  --beidou                         Add the BeiDou BDS-3 satellites (B1C, BOC(1,1); no orbit in\n"
        << "                                   their messages)\n"
        << "  --no-ephemeris                   Send only the time in the navigation messages, not the\n"
        << "                                   clock, orbit and ionosphere of the nav file\n"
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
        << "  --jam <noise|cw|chirp>           Add a jammer: noise over the whole band, one carrier, or\n"
        << "                                   a carrier swept over --jam-bandwidth\n"
        << "  --jam-js <dB>                    Jammer power over a satellite at --cn0 (default: 40)\n"
        << "  --jam-offset-hz <Hz>             Carrier, or centre of the sweep, from L1 (default: 0)\n"
        << "  --jam-bandwidth <Hz>             Width of the sweep (default: 1000000)\n"
        << "  --jam-sweep-us <us>              Period of the sweep (default: 100)\n"
        << "  --agc                            Automatic gain control: hold the RMS per component at\n"
        << "                                   --scale, so that a strong jammer does not saturate\n"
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
        const int prn = libgnss::signal::parseL1Prn(item);
        if (prn == 0) {
            throw std::invalid_argument(arg + ": unknown satellite (G01-G32, J01-J09 without J06, E01-E36, C19-C50): " +
                                        item);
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

libgnss::io::RINEXReader::RINEXHeader observationHeader(const libgnss::signal::SignalSimulator& sim,
                                                        double interval_s) {
    libgnss::io::RINEXReader::RINEXHeader header;
    header.version = 3.04;
    header.file_type = libgnss::io::RINEXReader::FileType::OBSERVATION;
    header.satellite_system = "G";
    for (const auto& s : sim.satellites()) {
        if (libgnss::signal::l1Satellite(s.prn).system != libgnss::GNSSSystem::GPS) {
            header.satellite_system = "M";
        }
    }
    header.program = "gnss_signal_sim";
    header.run_by = "libgnss++";
    header.marker_name = "SIGNAL_SIM";
    header.receiver_type = "LIBGNSS++ SIM";
    header.antenna_type = "UNKNOWN";
    header.interval = interval_s;
    return header;
}

/// `--obs-out` with `--obs-bands`.
bool writeModelledObservations(const libgnss::signal::SignalSimulator& sim, const Options& o,
                               std::size_t* epochs) {
    libgnss::signal::ReceiverModelConfig config;
    config.bands = o.obs_bands;
    config.interval_s = o.obs_interval_s;
    const auto runs = libgnss::signal::modelReceiverRuns(sim, config, o.obs_runs);
    for (std::size_t run = 0; run < runs.size(); ++run) {
        std::filesystem::path path(o.obs_path);
        if (o.obs_runs > 1) {
            path.replace_filename(path.stem().string() + "_" + std::to_string(run + 1) + path.extension().string());
        }
        libgnss::io::RINEXWriter writer;
        if (!writer.createObservationFile(path.string(), observationHeader(sim, o.obs_interval_s))) {
            return false;
        }
        for (const auto& epoch : runs[run]) {
            writer.writeObservationEpoch(epoch);
        }
        writer.close();
        *epochs = std::max(*epochs, runs[run].size());
    }
    return true;
}

/// `--obs-out`: what a receiver would measure, with thermal noise from the
/// C/N0 (20 Hz carrier loop, 1 Hz code loop, 1 chip between early and late).
bool writeObservations(const libgnss::signal::SignalSimulator& sim,
                       const libgnss::signal::SignalSimulatorConfig& config, double interval_s,
                       const std::string& path, std::size_t* epochs) {
    constexpr double kChipM = 293.05;
    constexpr double kLostDbHz = 28.0;
    libgnss::io::RINEXWriter writer;
    if (!writer.createObservationFile(path, observationHeader(sim, interval_s))) {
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
            const libgnss::SatelliteId sat = libgnss::signal::l1Satellite(m.prn);
            const bool boc = libgnss::signal::isGalileoPrn(m.prn) || libgnss::signal::isBeidouPrn(m.prn);
            libgnss::Observation obs(sat, libgnss::signal::l1SignalType(m.prn));
            obs.pseudorange = m.pseudorange_m + noise * kChipM * std::sqrt(0.5 / cn0) * gauss(rng);
            obs.has_pseudorange = true;
            obs.pseudorange_observation_type = boc ? "C1X" : "C1C";
            obs.carrier_phase = m.carrier_cycles + n + noise * carrier * gauss(rng);
            obs.has_carrier_phase = true;
            obs.carrier_phase_observation_type = boc ? "L1X" : "L1C";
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
        } else if (arg == "--obs-bands" && i + 1 < argc) {
            std::stringstream ss(argv[++i]);
            std::string item;
            while (std::getline(ss, item, ',')) {
                if (item != "L1" && item != "L2" && item != "L5") {
                    argumentError("--obs-bands takes L1, L2 and L5", argv[0]);
                }
                o.obs_bands.push_back(item == "L1"   ? libgnss::signal::ReceiverBand::L1
                                      : item == "L2" ? libgnss::signal::ReceiverBand::L2
                                                     : libgnss::signal::ReceiverBand::L5);
            }
            if (std::find(o.obs_bands.begin(), o.obs_bands.end(), libgnss::signal::ReceiverBand::L1) ==
                o.obs_bands.end()) {
                argumentError("--obs-bands needs L1, which the other bands start from", argv[0]);
            }
        } else if (arg == "--obs-runs" && i + 1 < argc) {
            o.obs_runs = libgnss_apps::optionInt(arg, argv[++i]);
            if (o.obs_runs < 1 || o.obs_runs > 100) {
                argumentError("--obs-runs must be in [1, 100]", argv[0]);
            }
        } else if (arg == "--track" && i + 1 < argc) {
            o.track_path = argv[++i];
        } else if (arg == "--track-speed" && i + 1 < argc) {
            o.track_speed_mps = libgnss_apps::optionDouble(arg, argv[++i]);
            if (!(o.track_speed_mps > 0.0)) {
                argumentError("--track-speed must be positive", argv[0]);
            }
        } else if (arg == "--track-height" && i + 1 < argc) {
            o.track_height_m = libgnss_apps::optionDouble(arg, argv[++i]);
            o.has_track_height = true;
        } else if (arg == "--truth-csv" && i + 1 < argc) {
            o.truth_csv_path = argv[++i];
        } else if (arg == "--gps-week" && i + 1 < argc) {
            o.sim.start.week = libgnss_apps::optionInt(arg, argv[++i]);
            o.has_week = true;
        } else if (arg == "--tow" && i + 1 < argc) {
            o.sim.start.tow = libgnss_apps::optionDouble(arg, argv[++i]);
            o.has_tow = true;
        } else if (arg == "--duration" && i + 1 < argc) {
            o.sim.duration_s = libgnss_apps::optionDouble(arg, argv[++i]);
            o.has_duration = true;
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
        } else if (arg == "--qzss") {
            o.sim.qzss = true;
        } else if (arg == "--galileo") {
            o.sim.galileo = true;
        } else if (arg == "--beidou") {
            o.sim.beidou = true;
        } else if (arg == "--no-ephemeris") {
            o.sim.send_ephemeris = false;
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
                v.push_back(v.empty() ? libgnss::signal::parseL1Prn(item)
                                      : libgnss_apps::optionDouble(arg, item));
            }
            if (v.size() < 3 || v.size() > 4 || v[0] < 1 || !(v[1] > 0.0)) {
                argumentError("--echo takes <prn>,<excess m > 0>,<dB>[,<phase deg>]", argv[0]);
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
        } else if (arg == "--jam" && i + 1 < argc) {
            const std::string kind = argv[++i];
            if (kind == "noise") {
                o.sim.jammer.kind = libgnss::signal::JammerKind::Noise;
            } else if (kind == "cw") {
                o.sim.jammer.kind = libgnss::signal::JammerKind::Cw;
            } else if (kind == "chirp") {
                o.sim.jammer.kind = libgnss::signal::JammerKind::Chirp;
            } else {
                argumentError("--jam takes noise, cw or chirp", argv[0]);
            }
        } else if (arg == "--jam-js" && i + 1 < argc) {
            o.sim.jammer.jammer_to_signal_db = libgnss_apps::optionDouble(arg, argv[++i]);
            o.jam_options.push_back(arg);
        } else if (arg == "--jam-offset-hz" && i + 1 < argc) {
            o.sim.jammer.frequency_offset_hz = libgnss_apps::optionDouble(arg, argv[++i]);
            o.jam_options.push_back(arg);
        } else if (arg == "--jam-bandwidth" && i + 1 < argc) {
            o.sim.jammer.bandwidth_hz = libgnss_apps::optionDouble(arg, argv[++i]);
            o.jam_options.push_back(arg);
        } else if (arg == "--jam-sweep-us" && i + 1 < argc) {
            o.sim.jammer.sweep_period_s = libgnss_apps::optionDouble(arg, argv[++i]) * 1e-6;
            o.jam_options.push_back(arg);
        } else if (arg == "--agc") {
            o.agc = true;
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
    if (!o.obs_bands.empty() && o.obs_path.empty()) {
        argumentError("--obs-bands needs --obs-out", argv[0]);
    }
    if (o.obs_runs > 1 && o.obs_bands.empty()) {
        argumentError("--obs-runs needs --obs-bands", argv[0]);
    }
    if (o.obs_interval_s <= 0.0) {
        argumentError("--obs-interval must be positive", argv[0]);
    }
    if ((o.sim.body_reflector_m > 0.0 || o.sim.antenna_edge_loss_db != 0.0) && !o.sim.antenna_boresight) {
        argumentError("--antenna-edge-loss and --body-reflector need the direction columns of --motion", argv[0]);
    }
    if (o.track_path.empty() && (o.track_speed_mps > 0.0 || o.has_track_height)) {
        argumentError("--track-speed and --track-height need --track", argv[0]);
    }
    if (o.has_track_height && !(o.track_speed_mps > 0.0)) {
        argumentError("--track-height is for a route (--track-speed)", argv[0]);
    }
    if (!o.track_path.empty()) {
        if (o.has_position) {
            argumentError("--track replaces --receiver-llh / --receiver-ecef / --motion", argv[0]);
        }
        if (o.sim.canyon.enabled) {
            argumentError("--urban-canyon is for a static receiver; use --city-model", argv[0]);
        }
        o.sim.track = libgnss::signal::ReceiverTrack::loadCsv(o.track_path, o.track_speed_mps,
                                                              o.track_height_m);
        o.sim.receiver_ecef = o.sim.track.position(0.0);
        o.has_position = true;
        if (!o.has_duration) {
            o.sim.duration_s = o.sim.track.duration();
        } else if (o.sim.duration_s > o.sim.track.duration() + 1e-6) {
            argumentError("--duration is longer than the track", argv[0]);
        }
    }
    if (!o.has_position || o.sim.receiver_ecef.norm() < 1.0) {
        argumentError("--receiver-llh, --receiver-ecef or --track is required", argv[0]);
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
    if (o.sim.jammer.kind == libgnss::signal::JammerKind::None && !o.jam_options.empty()) {
        argumentError(o.jam_options.front() + " needs --jam", argv[0]);
    }
    if (!o.obs_path.empty() && (o.sim.spoofer.enabled || o.sim.jammer.kind != libgnss::signal::JammerKind::None)) {
        argumentError("--obs-out knows no spoofer and no jammer; use --out and signal-rx", argv[0]);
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

const char* jammerName(libgnss::signal::JammerKind kind) {
    switch (kind) {
        case libgnss::signal::JammerKind::Noise:
            return "noise";
        case libgnss::signal::JammerKind::Cw:
            return "cw";
        case libgnss::signal::JammerKind::Chirp:
            return "chirp";
        case libgnss::signal::JammerKind::None:
            break;
    }
    return "none";
}

/// The true positions every 0.1 s, in the reference CSV format of the PPC
/// dataset, which the plots and the comparison tools read.
bool writeTruthCsv(const std::string& path, const libgnss::signal::SignalSimulatorConfig& config,
                   const libgnss::signal::SignalSimulator& sim) {
    std::ofstream csv(path);
    csv << "GPS TOW (s),GPS Week,Latitude (deg),Longitude (deg),Ellipsoid Height (m),"
           "ECEF X (m),ECEF Y (m),ECEF Z (m)\n"
        << std::fixed;
    for (long i = 0; i * 0.1 <= config.duration_s + 1e-9; ++i) {
        const libgnss::GNSSTime t = config.start + i * 0.1;
        const libgnss::Vector3d p = sim.receiverPosition(i * 0.1);
        double lat = 0.0;
        double lon = 0.0;
        double h = 0.0;
        libgnss::ecef2geodetic(p, lat, lon, h);
        csv << std::setprecision(3) << t.tow << ',' << t.week << ',' << std::setprecision(9)
            << lat * 180.0 / kPi << ',' << lon * 180.0 / kPi << ',' << std::setprecision(3) << h
            << ',' << p.x() << ',' << p.y() << ',' << p.z() << '\n';
    }
    csv.close();
    return static_cast<bool>(csv);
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
            // Centred on the middle of the track, out to 500 m from any point of it.
            const libgnss::Vector3d centre =
                o.sim.track.empty() ? o.sim.receiver_ecef
                                    : o.sim.track.position(o.sim.duration_s / 2.0);
            double radius_m = 500.0;
            for (double t = 0.0; !o.sim.track.empty() && t <= o.sim.duration_s; t += 0.5) {
                radius_m = std::max(radius_m, 500.0 + (o.sim.track.position(t) - centre).norm());
            }
            libgnss::ecef2geodetic(centre, lat, lon, h);
            auto city = std::make_shared<libgnss::models::CityModel>(
                libgnss::models::CityModel::loadCityGml(o.city_path, lat * 180.0 / kPi,
                                                        lon * 180.0 / kPi, h, o.geoid_height_m,
                                                        radius_m));
            if (!o.quiet) {
                std::cout << "City model: " << city->buildingCount() << " buildings, "
                          << city->wallTriangleCount() << " wall triangles within "
                          << std::lround(radius_m) << " m\n";
            }
            if (city->indoor(city->toEnu(o.sim.receiver_ecef))) {
                std::cerr << "Error: the receiver is inside a building of the city model\n";
                return 1;
            }
            for (double t = 0.0; !o.sim.track.empty() && t <= o.sim.duration_s; t += 0.1) {
                if (city->indoor(city->toEnu(o.sim.track.position(t)))) {
                    std::cerr << "Error: the track enters a building of the city model at " << t
                              << " s\n";
                    return 1;
                }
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
        if (!o.obs_path.empty() &&
            !(o.obs_bands.empty() ? writeObservations(sim, o.sim, o.obs_interval_s, o.obs_path, &epochs)
                                  : writeModelledObservations(sim, o, &epochs))) {
            std::cerr << "Error: cannot write " << o.obs_path << "\n";
            return 1;
        }
        const float scale = static_cast<float>(o.scale);
        const double full_scale = o.bits == 8 ? 127.0 : 32767.0;
        libgnss::signal::AutomaticGainControl agc(o.scale, o.sim.sample_rate_hz);
        std::vector<std::complex<float>> scaled;
        std::size_t saturated = 0;
        if (!o.out_path.empty()) {
            std::ofstream out(o.out_path, std::ios::binary);
            if (!out) {
                std::cerr << "Error: cannot write " << o.out_path << "\n";
                return 1;
            }
            sim.generate([&](const std::complex<float>* s, std::size_t n) {
                float block_scale = scale;
                if (o.agc) {
                    scaled.assign(s, s + n);
                    agc.apply(scaled.data(), n);
                    s = scaled.data();
                    block_scale = 1.0f;
                }
                for (std::size_t k = 0; k < n; ++k) {
                    if (std::max(std::abs(s[k].real()), std::abs(s[k].imag())) * block_scale > full_scale) {
                        ++saturated;
                    }
                }
                libgnss::signal::writeIqSamples(out, s, n, o.bits, block_scale);
            });
            out.close();
        }
        const double saturated_fraction =
            static_cast<double>(saturated) / static_cast<double>(sim.totalSamples());
        // What the AGC took off the gain that suits thermal noise alone.
        const double agc_drop_db = o.agc ? 20.0 * std::log10(o.scale / agc.gain()) : 0.0;

        if (!o.truth_csv_path.empty() && !writeTruthCsv(o.truth_csv_path, o.sim, sim)) {
            std::cerr << "Error: cannot write " << o.truth_csv_path << "\n";
            return 1;
        }
        if (!o.summary_json_path.empty()) {
            std::ofstream js(o.summary_json_path);
            js << std::setprecision(12) << "{\n  \"gps_week\": " << o.sim.start.week
               << ",\n  \"tow\": " << o.sim.start.tow << ",\n  \"duration_s\": " << o.sim.duration_s
               << ",\n  \"sample_rate_hz\": " << o.sim.sample_rate_hz << ",\n  \"if_hz\": " << o.sim.if_hz
               << ",\n  \"bits\": " << o.bits << ",\n  \"scale\": " << o.scale
               << ",\n  \"saturated_fraction\": " << saturated_fraction
               << ",\n  \"agc\": " << (o.agc ? "true" : "false")
               << ",\n  \"agc_gain_drop_db\": " << agc_drop_db
               << ",\n  \"moving\": " << (o.sim.track.empty() && !o.sim.receiver_motion ? "false" : "true")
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
            const auto& jam = o.sim.jammer;
            if (jam.kind != libgnss::signal::JammerKind::None) {
                js << ",\n  \"jammer\": {\"kind\": \"" << jammerName(jam.kind)
                   << "\", \"jammer_to_signal_db\": " << jam.jammer_to_signal_db
                   << ", \"jammer_to_noise_db\": " << sim.jammerToNoiseDb();
                if (jam.kind != libgnss::signal::JammerKind::Noise) {
                    js << ", \"frequency_offset_hz\": " << jam.frequency_offset_hz;
                }
                if (jam.kind == libgnss::signal::JammerKind::Chirp) {
                    js << ", \"bandwidth_hz\": " << jam.bandwidth_hz << ", \"sweep_period_s\": "
                       << jam.sweep_period_s;
                }
                js << "}";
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
                std::cout << " " << libgnss::signal::l1SatelliteName(s.prn) << std::setw(9) << std::setprecision(1) << s.elevation_deg << std::setw(9)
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
            if (o.sim.jammer.kind != libgnss::signal::JammerKind::None) {
                std::cout << "Jammer: " << jammerName(o.sim.jammer.kind) << ", J/S "
                          << std::setprecision(1) << o.sim.jammer.jammer_to_signal_db
                          << " dB, " << sim.jammerToNoiseDb() << " dB over the noise in the band\n";
            }
            if (o.agc) {
                std::cout << "AGC: gain down " << std::setprecision(1) << agc_drop_db << " dB\n";
            }
            if (saturated_fraction >= 0.001) {
                std::cout << "Warning: " << std::setprecision(1) << 100.0 * saturated_fraction
                          << " % of the samples saturate sc" << o.bits
                          << (o.agc ? " (lower --scale)" : " (use --agc or a lower --scale)") << "\n";
            }
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
