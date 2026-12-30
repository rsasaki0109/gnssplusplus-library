// Attitude of a vehicle from several receivers while their data arrive
// (docs/multi_antenna_attitude.md).
#include "cli_numbers.hpp"
#include "multi_antenna_common.hpp"
#include "rtcm_frame_common.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <libgnss++/fusion/multi_antenna_attitude.hpp>
#include <libgnss++/fusion/multi_antenna_sync.hpp>
#include <libgnss++/io/observation_epoch_assembler.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/io/rtcm.hpp>
#include <libgnss++/io/rtcm_stream.hpp>

namespace {

struct Options {
    std::vector<std::string> sources;
    std::vector<libgnss::Vector3d> antennas;
    std::string nav_path;
    std::string out_path = "-";
    libgnss::attitude::MultiAntennaConfig config;
    double max_wait_ms = 100.0;
    double max_lag_ms = 1000.0;
    int gps_week = -1;
    int reconnect_delay_ms = 2000;
    int stall_timeout_ms = 0;
    bool reconnect = false;
    bool quiet = false;
};

void printUsage(const char* name) {
    std::cout
        << "Usage: " << name << " --obs <source> --antenna <x,y,z> --obs <source> --antenna <x,y,z> ... [options]\n"
        << "  --obs <source>          One antenna: its receiver's RTCM 3 stream (MSM4 to MSM7, 1002, 1004;\n"
        << "                          ephemerides 1019, 1044, 1045, 1046): tcp://host:port, ntrip://...,\n"
        << "                          serial://<device>?baud=<n>, or a file, which is read as fast as possible.\n"
        << "                          At least three.\n"
        << "  --antenna <x,y,z>       Its place on the vehicle (m; x forward, y left, z up)\n"
        << "  --nav <rnx>             Broadcast ephemerides to start with (default: wait for those of the streams)\n"
        << "  --out <csv>             One row per attitude, written at once (default: -, stdout)\n"
        << "  --max-wait-ms <ms>      Wait this long for the other antennas after the first one's data of an\n"
        << "                          epoch, then go on with those that came (default: 100)\n"
        << "  --max-lag-ms <ms>       Skip an epoch that is this late when a newer one is ready (default: 1000)\n"
        << "  --reconnect             Reconnect tcp:// and ntrip:// sources that drop (default: an antenna that\n"
        << "                          drops is left out from then on)\n"
        << "  --reconnect-delay-ms <ms>  (default: 2000)\n"
        << "  --stall-timeout-ms <ms>    A tcp:// or serial source silent for this long has dropped (default: 0, off)\n"
        << "  --gps-week <n>          Week of the data, for recordings (default: that of --nav, else today's)\n"
        << "  --carrier-sigma <m>     Carrier phase error at the zenith (default: 0.004)\n"
        << "  --min-margin <x>        How much worse the next integers must fit (default: 25)\n"
        << "  --max-tilt <deg>        Largest tilt searched (default: 60)\n"
        << "  --elevation-mask-deg <deg>  (default: 10)\n"
        << "  --min-cn0 <dB-Hz>       (default: 30)\n"
        << "  --quiet                 Suppress the messages and the summary (stderr)\n"
        << "  -h, --help              Show this help\n"
        << "Columns: those of gnss multi-antenna without IMU, then antennas (that had data) and latency_ms\n"
        << "(from the arrival of the first antenna's data of the epoch to the row). Ctrl-C ends the run.\n";
}

[[noreturn]] void argumentError(const std::string& message, const char* name) {
    std::cerr << "Error: " << message << "\nTry " << name << " --help\n";
    std::exit(1);
}

Options parseArguments(int argc, char* argv[]) {
    Options o;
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
        if (arg == "--reconnect") {
            o.reconnect = true;
            continue;
        }
        if (i + 1 >= argc) {
            argumentError("unknown option or missing value: " + arg, argv[0]);
        }
        const std::string value = argv[++i];
        const auto number = [&] { return libgnss_apps::optionDouble(arg, value); };
        const auto whole = [&] {
            const double v = number();
            if (!(v >= 0.0 && v <= 1e8) || v != std::floor(v)) {
                argumentError(arg + " needs a whole number", argv[0]);
            }
            return static_cast<int>(v);
        };
        if (arg == "--obs") {
            o.sources.push_back(value);
        } else if (arg == "--antenna") {
            const auto place = libgnss_apps::parseAntennaPlace(arg, value);
            if (!place) {
                argumentError("--antenna needs x,y,z", argv[0]);
            }
            o.antennas.push_back(*place);
        } else if (arg == "--nav") {
            o.nav_path = value;
        } else if (arg == "--out") {
            o.out_path = value;
        } else if (arg == "--max-wait-ms") {
            o.max_wait_ms = number();
        } else if (arg == "--max-lag-ms") {
            o.max_lag_ms = number();
        } else if (arg == "--gps-week") {
            o.gps_week = whole();
        } else if (arg == "--reconnect-delay-ms") {
            o.reconnect_delay_ms = whole();
        } else if (arg == "--stall-timeout-ms") {
            o.stall_timeout_ms = whole();
        } else if (!libgnss_apps::parseMultiAntennaOption(arg, value, &o.config)) {
            argumentError("unknown option: " + arg, argv[0]);
        }
    }
    if (o.sources.size() != o.antennas.size()) {
        argumentError("one --antenna per --obs", argv[0]);
    }
    if (o.sources.size() < 3) {
        argumentError("at least three antennas are needed", argv[0]);
    }
    if (!(o.config.carrier_sigma_m > 0.0) || !(o.max_wait_ms >= 0.0) || !(o.max_lag_ms >= 0.0)) {
        argumentError("the measurement error must be positive, the times not negative", argv[0]);
    }
    return o;
}

using Clock = std::chrono::steady_clock;

double seconds(Clock::time_point t) { return std::chrono::duration<double>(t.time_since_epoch()).count(); }
double now() { return seconds(Clock::now()); }

volatile std::sig_atomic_t g_interrupted = 0;
void onInterrupt(int) { g_interrupted = 1; }

struct Item {
    std::size_t antenna = 0;
    bool closed = false;
    double arrival_s = 0.0;
    libgnss::io::RTCMMessage message;
};

/// Messages of all readers for the one thread that decodes and solves.
class Queue {
public:
    /// Blocks while full; false once stopped.
    bool push(Item item) {
        std::unique_lock<std::mutex> lock(mutex_);
        not_full_.wait(lock, [&] { return items_.size() < kCapacity || stopped_; });
        if (stopped_) {
            return false;
        }
        items_.push_back(std::move(item));
        not_empty_.notify_one();
        return true;
    }

    /// Everything there is, after waiting at most `wait_s` for the first.
    std::deque<Item> take(double wait_s) {
        std::unique_lock<std::mutex> lock(mutex_);
        not_empty_.wait_for(lock, std::chrono::duration<double>(wait_s), [&] { return !items_.empty(); });
        std::deque<Item> out;
        out.swap(items_);
        not_full_.notify_all();
        return out;
    }

    void stop() {
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
        }
        not_full_.notify_all();
    }

private:
    static constexpr std::size_t kCapacity = 4096;
    std::mutex mutex_;
    std::condition_variable not_empty_;
    std::condition_variable not_full_;
    std::deque<Item> items_;
    bool stopped_ = false;
};

struct Antenna {
    libgnss::io::RTCMReader reader;
    libgnss::io::RTCMStreamDecoder decoder;
    libgnss::io::ObservationEpochAssembler assembler;
    std::thread thread;
    bool keep_trying = false;
};

/// Reads only; decoding is for the solving thread.
void readAntenna(std::size_t index, Antenna* antenna, Queue* queue) {
    try {
        while (true) {
            Item item;
            item.antenna = index;
            const bool ok = antenna->reader.readMessage(item.message);
            if (g_interrupted) {
                break;
            }
            if (!ok) {
                if (antenna->keep_trying) {
                    // readMessage() makes the next attempt after its delay; this is for one that returns at once.
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
                break;
            }
            item.arrival_s = now();
            if (!queue->push(std::move(item))) {
                return;
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "Error: " << antenna->reader.source() << ": " << e.what() << "\n";
    }
    Item end;
    end.antenna = index;
    end.closed = true;
    end.arrival_s = now();
    queue->push(std::move(end));
}

/// Ends the readers however the solving thread leaves.
struct Readers {
    std::vector<std::unique_ptr<Antenna>> antennas;
    Queue queue;
    ~Readers() {
        queue.stop();
        for (auto& antenna : antennas) {
            antenna->reader.requestAbort();
        }
        for (auto& antenna : antennas) {
            if (antenna->thread.joinable()) {
                antenna->thread.join();
            }
        }
    }
};

double quantile(std::vector<double> v, double p) {
    const std::size_t k = std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size())));
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(k), v.end());
    return v[k];
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const Options o = parseArguments(argc, argv);
        libgnss::NavigationData nav;
        std::optional<libgnss::GNSSTime> reference;
        if (!o.nav_path.empty()) {
            libgnss::io::RINEXReader reader;
            if (!reader.open(o.nav_path) || !reader.readNavigationData(nav)) {
                std::cerr << "Error: cannot read navigation file " << o.nav_path << "\n";
                return 1;
            }
            reference = libgnss::io::RTCMStreamDecoder::referenceFromNavigation(nav);
        }
        if (o.gps_week >= 0) {
            reference = libgnss::GNSSTime(o.gps_week, 302400.0);
        }
        if (!reference) {
            reference = libgnss::GNSSTime::fromSystemTime(std::chrono::system_clock::now());
        }

        Readers readers;
        bool live = false;
        for (const auto& source : o.sources) {
            readers.antennas.push_back(std::make_unique<Antenna>());
            Antenna& antenna = *readers.antennas.back();
            if (!antenna.reader.open(source)) {
                std::cerr << "Error: cannot open " << source << "\n";
                return 1;
            }
            const bool network = antenna.reader.isTcpStream() || antenna.reader.isNtripSource();
            live = live || antenna.reader.isLiveStream();
            antenna.keep_trying = o.reconnect && network;
            antenna.reader.setAbortable(true);
            antenna.reader.setAutoReconnect(antenna.keep_trying, o.reconnect_delay_ms);
            antenna.reader.setStallTimeoutMs(o.stall_timeout_ms);
            antenna.decoder.setReferenceTime(*reference);
        }

        std::ofstream file;
        if (o.out_path != "-") {
            file.open(o.out_path);
            if (!file) {
                std::cerr << "Error: cannot write " << o.out_path << "\n";
                return 1;
            }
        }
        std::ostream& out = o.out_path == "-" ? std::cout : file;
        out << libgnss_apps::kAttitudeColumns << ",antennas,latency_ms\n" << std::fixed << std::flush;

#ifndef _WIN32
        struct sigaction action {};
        action.sa_handler = onInterrupt;
        sigemptyset(&action.sa_mask);
        sigaction(SIGINT, &action, nullptr);
        sigaction(SIGTERM, &action, nullptr);
#else
        std::signal(SIGINT, onInterrupt);
        std::signal(SIGTERM, onInterrupt);
#endif
        for (std::size_t a = 0; a < readers.antennas.size(); ++a) {
            Antenna* antenna = readers.antennas[a].get();
            antenna->thread = std::thread(readAntenna, a, antenna, &readers.queue);
        }

        const Eigen::Matrix3Xd body = libgnss_apps::antennaShape(o.antennas);
        // Files have no arrival times worth waiting for: every epoch waits for all of them.
        libgnss::attitude::MultiAntennaSynchronizer sync(
            o.sources.size(), live ? o.max_wait_ms * 1e-3 : std::numeric_limits<double>::infinity());
        libgnss::Vector3d position = libgnss::Vector3d::Zero();
        std::size_t open = o.sources.size();
        std::size_t epochs = 0;
        std::size_t incomplete = 0;
        std::size_t skipped = 0;
        std::vector<double> latency_ms;

        const auto solve = [&](const libgnss::attitude::MultiAntennaSynchronizer::Epoch& epoch) {
            ++epochs;
            incomplete += epoch.present < o.sources.size() ? 1 : 0;
            for (const auto& antenna : epoch.antennas) {
                if (libgnss::attitude::approximatePosition(antenna, nav, &position)) {
                    break;
                }
            }
            if (position.norm() < 1.0) {
                return;
            }
            const auto prepared = libgnss::attitude::prepareMultiAntennaEpoch(epoch.antennas, nav, position, o.config);
            const auto fix = libgnss::attitude::solveMultiAntennaAttitude(prepared, body, {}, o.config);
            if (!fix.fixed) {
                return;
            }
            libgnss_apps::writeAttitude(out, epoch.time, fix.q, libgnss_apps::multiAntennaCovariance(fix), fix,
                                        prepared.satellites.size());
            const double latency = (now() - epoch.first_arrival_s) * 1e3;
            out << "," << epoch.present << "," << std::setprecision(1) << latency << std::endl;
            latency_ms.push_back(latency);
        };

        while (!g_interrupted && out) {
            const auto deadline = sync.deadline();
            const double wait = deadline ? std::max(*deadline - now(), 0.0) : 0.2;
            for (Item& item : readers.queue.take(std::min(wait, 0.2))) {
                Antenna& antenna = *readers.antennas[item.antenna];
                const auto push = [&](std::vector<libgnss::ObservationData> parts) {
                    for (auto& part : parts) {
                        sync.push(item.antenna, std::move(part), item.arrival_s);
                    }
                };
                if (item.closed) {
                    push(antenna.assembler.flush());
                    sync.close(item.antenna);
                    --open;
                    if (!o.quiet && live && !g_interrupted) {
                        std::cerr << "antenna " << item.antenna + 1 << " ended: " << antenna.reader.source() << "\n";
                    }
                    continue;
                }
                const auto frame = libgnss_apps::buildRtcmFrame(item.message);
                std::vector<libgnss::io::RTCMStreamDecoder::Event> events;
                antenna.decoder.pushFrame(frame.data(), frame.size(), events);
                for (const auto& event : events) {
                    if (event.has_navigation) {
                        for (const auto& [satellite, ephemerides] : event.navigation.ephemeris_data) {
                            (void)satellite;
                            for (const auto& ephemeris : ephemerides) {
                                nav.addEphemerisIfNew(ephemeris);
                            }
                        }
                    }
                    if (event.has_observation) {
                        push(antenna.assembler.push(event.observation, event.observation_more_follows));
                    }
                }
            }
            auto epoch = sync.pop(now());
            while (epoch && !g_interrupted) {
                auto next = live && (now() - epoch->first_arrival_s) * 1e3 > o.max_lag_ms
                                ? sync.pop(now())
                                : std::nullopt;
                if (next) {
                    ++skipped;
                } else {
                    solve(*epoch);
                    next = sync.pop(now());
                }
                epoch = std::move(next);
            }
            if (open == 0) {
                break;  // the last take() had the ends, and pop() has given everything
            }
        }
        if (!out) {
            std::cerr << "Error: cannot write " << o.out_path << "\n";
            return 1;
        }
        if (!o.quiet) {
            std::cerr << epochs << " epochs of " << o.sources.size() << " antennas: attitude at " << latency_ms.size()
                      << ", " << incomplete << " epochs without all antennas, " << sync.late()
                      << " parts too late, " << skipped << " epochs skipped";
            if (live && !latency_ms.empty()) {
                std::cerr << std::fixed << std::setprecision(1) << "; latency median " << quantile(latency_ms, 0.5)
                          << " ms, 95 % " << quantile(latency_ms, 0.95) << " ms, largest "
                          << quantile(latency_ms, 1.0) << " ms";
            }
            std::cerr << "\n";
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
