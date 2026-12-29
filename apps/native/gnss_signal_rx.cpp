// GPS / QZSS L1 C/A, Galileo E1 and BeiDou B1C software receiver: sc8/sc16 I/Q capture -> RINEX 3 observations.
#include "cli_numbers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <set>
#include <string>
#include <vector>

#include <libgnss++/io/rinex.hpp>
#include <libgnss++/signal/l1_satellites.hpp>
#include <libgnss++/signal/interference_filter.hpp>
#include <libgnss++/signal/nav_message.hpp>
#include <libgnss++/signal/software_receiver.hpp>
#include <libgnss++/signal/spoofing_monitor.hpp>

namespace {

struct Options {
    std::string iq_path;
    std::string obs_path;
    std::string nav_path;
    std::string summary_json_path;
    std::string profile_json_path;
    std::string spectrum_json_path;
    libgnss::signal::SoftwareReceiverConfig rx;
    int bits = 8;
    double max_seconds = 0.0;
    bool has_week = false;
    bool notch = false;
    bool quiet = false;
};

void printUsage(const char* program_name) {
    std::cout
        << "Usage: " << program_name << " --iq <capture.bin> --gps-week <week> --obs-out <out.obs> [options]\n"
        << "Acquires and tracks GPS L1 C/A (QZSS, Galileo E1, BeiDou B1C on request) in a complex baseband\n"
        << "capture, decodes the time of week and writes code, carrier, Doppler and C/N0. Solve\n"
        << "them with gnss spp and the broadcast nav of the same day, or that of --nav-out.\n"
        << "Options:\n"
        << "  --bits <8|16>                    Sample format sc8 or sc16 (default: 8)\n"
        << "  --sample-rate <Hz>               Complex sample rate; samples per ms must be a power\n"
        << "                                   of two (default: 2048000)\n"
        << "  --if <Hz>                        Intermediate frequency (default: 0)\n"
        << "  --start-tow <s>                  GPS time of week of the first sample, if known\n"
        << "                                   (default: set from the decoded transmit times)\n"
        << "  --interval <s>                   Observation interval (default: 0.1)\n"
        << "  --min-phase-lock <0-1>           Drop observations whose carrier loop is not in lock and\n"
        << "                                   check the half cycle again after every loss (default: 0,\n"
        << "                                   off; 0.6 suits a moving or shadowed antenna)\n"
        << "  --prns <a,b,...>                 Only search these satellites (5 or G05, J02, E11, C24)\n"
        << "  --qzss                           Search the QZSS satellites too (J01-J09)\n"
        << "  --galileo                        Search the Galileo satellites too (E1-B/E1-C, slower)\n"
        << "  --beidou                         Search the BeiDou BDS-3 satellites too (B1C, slower)\n"
        << "  --max-seconds <s>                Read at most this much of the capture\n"
        << "  --doppler-search-hz <Hz>         Acquisition Doppler range +/- (default: 5000)\n"
        << "  --acquisition-threshold <ratio>  Peak / second peak (default: 2.0)\n"
        << "  --reacquire                      For a moving receiver: stop measuring a satellite when\n"
        << "                                   its signal is lost, and search again every second\n"
        << "  --notch                          Zero the frequencies where narrowband or swept\n"
        << "                                   interference stands out before acquisition\n"
        << "  --nav-out <out.nav>              Write the ephemerides decoded from the signals as a\n"
        << "                                   RINEX nav file (each takes 18 to 36 s of signal)\n"
        << "  --summary-json <path>            Write per-channel results, the interference and the\n"
        << "                                   spoofing checks as JSON\n"
        << "  --acq-profile-json <path>        Write each channel's acquisition correlation over the\n"
        << "                                   code phase (highest over Doppler, over the noise floor)\n"
        << "  --spectrum-json <path>           Write the mean power spectrum of the samples, and of\n"
        << "                                   what --notch leaves\n"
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
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--iq" && i + 1 < argc) {
            o.iq_path = argv[++i];
        } else if (arg == "--obs-out" && i + 1 < argc) {
            o.obs_path = argv[++i];
        } else if (arg == "--nav-out" && i + 1 < argc) {
            o.nav_path = argv[++i];
        } else if (arg == "--summary-json" && i + 1 < argc) {
            o.summary_json_path = argv[++i];
        } else if (arg == "--acq-profile-json" && i + 1 < argc) {
            o.profile_json_path = argv[++i];
            o.rx.keep_code_profile = true;
        } else if (arg == "--gps-week" && i + 1 < argc) {
            o.rx.gps_week = libgnss_apps::optionInt(arg, argv[++i]);
            o.has_week = true;
        } else if (arg == "--bits" && i + 1 < argc) {
            o.bits = libgnss_apps::optionInt(arg, argv[++i]);
        } else if (arg == "--sample-rate" && i + 1 < argc) {
            o.rx.sample_rate_hz = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--if" && i + 1 < argc) {
            o.rx.if_hz = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--start-tow" && i + 1 < argc) {
            o.rx.capture_start_tow = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--interval" && i + 1 < argc) {
            o.rx.observation_interval_s = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--min-phase-lock" && i + 1 < argc) {
            o.rx.min_phase_lock = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--max-seconds" && i + 1 < argc) {
            o.max_seconds = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--doppler-search-hz" && i + 1 < argc) {
            o.rx.doppler_search_hz = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--acquisition-threshold" && i + 1 < argc) {
            o.rx.acquisition_threshold = libgnss_apps::optionDouble(arg, argv[++i]);
        } else if (arg == "--prns" && i + 1 < argc) {
            std::stringstream ss(argv[++i]);
            std::string item;
            while (std::getline(ss, item, ',')) {
                if (!item.empty()) {
                    const int prn = libgnss::signal::parseL1Prn(item);
                    if (prn == 0) {
                        argumentError("--prns: unknown satellite (G01-G32, J01-J09 without J06, E01-E36, C19-C50): " + item,
                                      argv[0]);
                    }
                    o.rx.prns.push_back(prn);
                }
            }
        } else if (arg == "--spectrum-json" && i + 1 < argc) {
            o.spectrum_json_path = argv[++i];
        } else if (arg == "--qzss") {
            o.rx.qzss = true;
        } else if (arg == "--galileo") {
            o.rx.galileo = true;
        } else if (arg == "--beidou") {
            o.rx.beidou = true;
        } else if (arg == "--reacquire") {
            o.rx.reacquire = true;
        } else if (arg == "--notch") {
            o.notch = true;
        } else if (arg == "--quiet") {
            o.quiet = true;
        } else {
            argumentError("unknown or incomplete argument: " + arg, argv[0]);
        }
    }
    if (o.iq_path.empty()) {
        argumentError("--iq is required", argv[0]);
    }
    if (o.obs_path.empty()) {
        argumentError("--obs-out is required", argv[0]);
    }
    if (!o.has_week) {
        argumentError("--gps-week is required (LNAV carries only the time of week)", argv[0]);
    }
    if (o.bits != 8 && o.bits != 16) {
        argumentError("--bits must be 8 or 16", argv[0]);
    }
    if (!(o.rx.observation_interval_s > 0.0)) {
        argumentError("--interval must be positive", argv[0]);
    }
    return o;
}

/// With --reacquire a PRN can have several stretches of lock: the first of
/// each, which is all there is without it.
std::vector<libgnss::signal::ChannelResult> firstStretches(
    const std::vector<libgnss::signal::ChannelResult>& channels) {
    std::set<int> seen;
    std::vector<libgnss::signal::ChannelResult> first;
    for (const auto& ch : channels) {
        if (seen.insert(ch.prn).second) {
            first.push_back(ch);
        }
    }
    return first;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const Options o = parseArguments(argc, argv);
        const std::size_t max_samples =
            o.max_seconds > 0.0
                ? static_cast<std::size_t>(std::llround(o.max_seconds * o.rx.sample_rate_hz))
                : 0;
        auto samples = libgnss::signal::readIqFile(o.iq_path, o.bits, max_samples);
        const double duration = static_cast<double>(samples.size()) / o.rx.sample_rate_hz;

        std::vector<double> spectrum_in;
        std::vector<double> spectrum_out;
        if (!o.spectrum_json_path.empty()) {
            spectrum_in = libgnss::signal::powerSpectrum(samples);
        }
        const auto interference =
            o.notch ? libgnss::signal::filterInterference(samples, o.rx.sample_rate_hz)
                    : libgnss::signal::assessInterference(samples, o.rx.sample_rate_hz);

        if (!o.spectrum_json_path.empty() && o.notch) {
            spectrum_out = libgnss::signal::powerSpectrum(samples);
        }

        libgnss::signal::SoftwareReceiver receiver(o.rx);
        const auto channels = receiver.process(samples);
        const auto epochs = receiver.observations(channels, duration);
        const auto spoofing = libgnss::signal::assessSpoofing(firstStretches(channels));

        libgnss::io::RINEXReader::RINEXHeader header;
        header.version = 3.04;
        header.file_type = libgnss::io::RINEXReader::FileType::OBSERVATION;
        const bool mixed = std::any_of(channels.begin(), channels.end(),
                                       [](const auto& ch) { return ch.prn > 32; });
        header.satellite_system = mixed ? "M" : "G";
        header.program = "gnss_signal_rx";
        header.run_by = "libgnss++";
        header.marker_name = "SIGNAL_RX";
        header.receiver_type = "LIBGNSS++ SDR";
        header.antenna_type = "UNKNOWN";
        header.interval = o.rx.observation_interval_s;
        libgnss::io::RINEXWriter writer;
        if (!writer.createObservationFile(o.obs_path, header)) {
            std::cerr << "Error: cannot write " << o.obs_path << "\n";
            return 1;
        }
        for (const auto& epoch : epochs) {
            writer.writeObservationEpoch(epoch);
        }
        writer.close();

        std::size_t ephemerides = 0;
        if (!o.nav_path.empty()) {
            const auto decoded = libgnss::signal::decodeNavigation(channels, o.rx.gps_week);
            ephemerides = decoded.ephemerides.size();
            auto nav_header = header;
            nav_header.file_type = libgnss::io::RINEXReader::FileType::NAVIGATION;
            nav_header.satellite_system = "M";
            libgnss::io::RINEXWriter nav_writer;
            if (!nav_writer.createNavigationFile(o.nav_path, nav_header, decoded.ionosphere)) {
                std::cerr << "Error: cannot write " << o.nav_path << "\n";
                return 1;
            }
            for (const auto& eph : decoded.ephemerides) {
                nav_writer.writeNavigationMessage(eph);
            }
            nav_writer.close();
        }

        if (!o.summary_json_path.empty()) {
            std::ofstream js(o.summary_json_path);
            js << std::setprecision(12) << "{\n  \"samples\": " << samples.size()
               << ",\n  \"duration_s\": " << duration << ",\n  \"epochs\": " << epochs.size()
               << ",\n  \"channels\": [";
            bool first = true;
            for (const auto& ch : channels) {
                js << (first ? "\n" : ",\n") << "    {\"prn\": " << ch.prn
                   << ", \"peak_ratio\": " << ch.acquisition.peak_ratio
                   << ", \"acq_doppler_hz\": " << ch.acquisition.doppler_hz
                   << ", \"acq_code_phase_samples\": " << ch.acquisition.code_phase_samples
                   << ", \"tracked_ms\": " << ch.epochs.size()
                   << ", \"cn0_dbhz\": " << ch.cn0_dbhz
                   << ", \"bit_synced\": " << (ch.bit_synced ? "true" : "false")
                   << ", \"frame_synced\": " << (ch.frame_synced ? "true" : "false")
                   << ", \"subframe_start_tow\": " << ch.subframe_start_tow
                   << ", \"peak_to_noise\": " << ch.acquisition.peak_to_noise
                   << ", \"second_peak_to_noise\": " << ch.acquisition.second_peak_to_noise
                   << ", \"second_code_phase_samples\": " << ch.acquisition.second_code_phase_samples
                   << ", \"second_doppler_hz\": " << ch.acquisition.second_doppler_hz
                   << ", \"second_peak\": "
                   << (libgnss::signal::hasSecondPeak(ch.acquisition) ? "true" : "false") << "}";
                first = false;
            }
            js << "\n  ],\n  \"interference\": {\"detected\": "
               << (interference.detected ? "true" : "false")
               << ", \"excess_power_db\": " << interference.excess_power_db
               << ", \"peak_frequency_hz\": " << interference.peak_frequency_hz
               << ", \"flagged_fraction\": " << interference.flagged_fraction
               << ", \"block_size\": " << interference.block_size
               << ", \"notch\": " << (o.notch ? "true" : "false") << "}";
            js << ",\n  \"spoofing\": {\"alarm\": " << (spoofing.alarm() ? "true" : "false")
               << ", \"duplicate_alarm\": " << (spoofing.duplicate_alarm ? "true" : "false")
               << ", \"duplicate_prns\": [";
            for (std::size_t i = 0; i < spoofing.duplicate_prns.size(); ++i) {
                js << (i ? ", " : "") << spoofing.duplicate_prns[i];
            }
            js << "], \"power_alarm\": " << (spoofing.power_alarm ? "true" : "false")
               << ", \"cn0_mean_dbhz\": " << spoofing.cn0_mean_dbhz
               << ", \"cn0_std_db\": " << spoofing.cn0_std_db << "}\n}\n";
        }

        if (!o.profile_json_path.empty()) {
            std::ofstream js(o.profile_json_path);
            js << "{\n  \"samples_per_chip\": " << std::setprecision(6)
               << o.rx.sample_rate_hz / 1.023e6 << ",\n  \"channels\": [";
            bool first = true;
            for (const auto& ch : channels) {
                js << (first ? "\n    " : ",\n    ") << "{\"prn\": " << ch.prn << ", \"profile\": [";
                const auto& p = ch.acquisition.code_profile;
                for (std::size_t k = 0; k < p.size(); ++k) {
                    js << (k ? "," : "") << std::round(p[k] * 10.0f) / 10.0f;
                }
                js << "]}";
                first = false;
            }
            js << "\n  ]\n}\n";
        }

        if (!o.spectrum_json_path.empty()) {
            std::ofstream js(o.spectrum_json_path);
            const auto write = [&js](const char* name, const std::vector<double>& power) {
                js << ",\n  \"" << name << "\": [";
                for (std::size_t k = 0; k < power.size(); ++k) {
                    js << (k ? "," : "")
                       << std::round(100.0 * std::log10(std::max(power[k], 1e-10))) / 10.0;
                }
                js << "]";
            };
            // Power per bin in dB over one count squared; white noise has its
            // total power in every bin.
            js << "{\n  \"first_hz\": " << -o.rx.sample_rate_hz / 2.0 << ",\n  \"step_hz\": "
               << (spectrum_in.empty() ? 0.0
                                       : o.rx.sample_rate_hz / static_cast<double>(spectrum_in.size()));
            write("input_db", spectrum_in);
            if (o.notch) {
                write("notched_db", spectrum_out);
            }
            js << "\n}\n";
        }

        if (!o.quiet) {
            std::cout << "Read " << samples.size() << " samples (" << std::fixed
                      << std::setprecision(3) << duration << " s)\n";
            std::cout << " PRN  peak  doppler[Hz]  C/N0  bit  frame  subframe TOW\n";
            for (const auto& ch : channels) {
                std::cout << " " << libgnss::signal::l1SatelliteName(ch.prn) << std::setw(6) << std::setprecision(1) << ch.acquisition.peak_ratio
                          << std::setw(13) << ch.acquisition.doppler_hz << std::setw(6)
                          << ch.cn0_dbhz << std::setw(5) << (ch.bit_synced ? "yes" : "no")
                          << std::setw(7) << (ch.frame_synced ? "yes" : "no");
                if (ch.frame_synced) {
                    std::cout << std::setw(14) << std::setprecision(0) << ch.subframe_start_tow;
                }
                std::cout << "\n";
            }
            std::cout << "Wrote " << epochs.size() << " epochs -> " << o.obs_path << "\n";
            if (!o.nav_path.empty()) {
                std::cout << "Decoded " << ephemerides << " ephemerides -> " << o.nav_path << "\n";
            }
            std::cout << "Interference: ";
            if (interference.detected) {
                std::cout << "narrowband or swept, +" << std::setprecision(1)
                          << interference.excess_power_db << " dB, strongest at "
                          << interference.peak_frequency_hz / 1e3 << " kHz"
                          << (o.notch ? " (notched)" : " (try --notch)") << "\n";
            } else {
                std::cout << "none seen in the spectrum\n";
            }
            std::cout << "Spoofing checks: " << (spoofing.alarm() ? "ALARM" : "no alarm")
                      << " (second peak on " << spoofing.duplicate_prns.size() << " of " << spoofing.channels
                      << " channels; C/N0 " << std::setprecision(1) << spoofing.cn0_mean_dbhz << " +/- "
                      << spoofing.cn0_std_db << " dB-Hz" << (spoofing.power_alarm ? ", flat and strong" : "")
                      << ")\n";
        }
        return epochs.empty() ? 2 : 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
