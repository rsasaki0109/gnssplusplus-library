// Attitude of a vehicle from several receivers while their data arrive
// (docs/multi_antenna_attitude.md).
#include "cli_numbers.hpp"
#include "line_source.hpp"
#include "multi_antenna_common.hpp"
#include "navigation_merge.hpp"
#include "rtcm_frame_common.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <libgnss++/fusion/multi_antenna_attitude.hpp>
#include <libgnss++/fusion/multi_antenna_diagnosis.hpp>
#include <libgnss++/fusion/multi_antenna_predictor.hpp>
#include <libgnss++/fusion/multi_antenna_sync.hpp>
#include <libgnss++/io/imu.hpp>
#include <libgnss++/io/observation_epoch_assembler.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/io/rtcm.hpp>
#include <libgnss++/io/rtcm_stream.hpp>
#include <libgnss++/io/ubx.hpp>
#include <libgnss++/io/ubx_nav_decode.hpp>

namespace {

struct Options {
    std::vector<std::string> sources;
    std::vector<bool> ubx;  // per source: u-blox UBX, else RTCM
    std::vector<libgnss::Vector3d> antennas;
    std::string nav_path;
    std::string map_path;
    std::string map_out_path;
    std::string imu_source;
    double rate_hz = 0.0;
    std::string out_path = "-";
    std::string status_path;
    libgnss::attitude::MultiAntennaConfig config;
    libgnss::attitude::MultiAntennaInertialConfig inertial;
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
        << "Usage: " << name << " --obs <source> --antenna <x,y,z> [--obs <source> --antenna <x,y,z> ...]\n"
        << "       [--imu <source>] [options]\n"
        << "  --obs <source>          One antenna: its receiver's RTCM 3 stream (MSM4 to MSM7, 1002, 1004;\n"
        << "                          ephemerides 1019, 1044, 1045, 1046): tcp://host:port, ntrip://...,\n"
        << "                          serial://<device>?baud=<n>, or a file, which is read as fast as possible.\n"
        << "                          At least three, or with --imu one.\n"
        << "  --ubx <source>          In place of --obs: the receiver's u-blox UBX data, RXM-RAWX (measurements) and\n"
        << "                          RXM-SFRBX (ephemerides, so --nav is not needed; one receiver is enough):\n"
        << "                          serial://<device>?baud=<n>, tcp://host:port, - (stdin), or a file\n"
        << "  --antenna <x,y,z>       Its place on the vehicle (m; x forward, y left, z up)\n"
        << "  --nav <rnx>             Broadcast ephemerides to start with (default: wait for those of the streams)\n"
        << "  --imu <source>          Inertial data as text lines: tcp://host:port, serial://<device>?baud=<n>,\n"
        << "                          - (stdin), or a file. Columns by the names in the first line, as in\n"
        << "                          gnss multi-antenna; without names: GPS time of week (s), GPS week,\n"
        << "                          acceleration x y z (m/s2), angular rate x y z (deg/s). x forward, y left,\n"
        << "                          z up. The vehicle stands still for --rest seconds at the start\n"
        << "  --antenna-map <csv>     Take out what each antenna adds to the carrier phase by the direction in the\n"
        << "                          vehicle, as gnss multi-antenna --antenna-map-out found it in a recording\n"
        << "  --antenna-map-out <csv> Find that map while the vehicle turns and tilts, and write it at the end\n"
        << "  --rate <Hz>             With --imu: rows at the time of the IMU samples, at most this many a\n"
        << "                          second, also while the antennas are silent (default: one row per epoch)\n"
        << "  --out <csv>             One row per attitude, written at once (default: -, stdout)\n"
        << "  --status <file>         Once a second a line of JSON about every antenna, for gnss attitude-view: satellites\n"
        << "                          and their strength, what is missing, and swapped cables when nothing fits\n"
        << "  --max-wait-ms <ms>      Wait this long for the other antennas and the IMU after the first\n"
        << "                          antenna's data of an epoch, then go on with what came (default: 100)\n"
        << "  --max-lag-ms <ms>       Skip an epoch that is this late when a newer one is ready (default: 1000)\n"
        << "  --reconnect             Reconnect tcp:// and ntrip:// sources that drop (default: an antenna that\n"
        << "                          drops is left out from then on)\n"
        << "  --reconnect-delay-ms <ms>  (default: 2000)\n"
        << "  --stall-timeout-ms <ms>    A tcp:// or serial source silent for this long has dropped (default: 0, off)\n"
        << "  --gps-week <n>          Week of the data, for recordings (default: that of --nav, else today's)\n"
        << "  --carrier-sigma <m>     Carrier phase error at the zenith (default: 0.004)\n"
        << "  --reflections <keep|drop>  With --imu, among buildings: drop leaves out satellites whose signal does\n"
        << "                          not fit the prediction (default: keep)\n"
        << "  --imu-check <off|on>    With --imu: on compares it with the antennas and trusts it as much less as\n"
        << "                          they differ, for vibration it does not filter (default: off)\n"
        << "  --min-margin <x>        How much worse the next integers must fit (default: 25)\n"
        << "  --max-tilt <deg>        Largest tilt searched (default: 60)\n"
        << "  --elevation-mask-deg <deg>  (default: 10)\n"
        << "  --min-cn0 <dB-Hz>       (default: 30)\n"
        << "  With --imu, as in gnss multi-antenna: --initial-heading <deg> (one antenna needs it),\n"
        << "  --initial-heading-sigma, --rest, --range-rate-sigma, --gyro-noise, --accel-noise, --multipath-time\n"
        << "  --quiet                 Suppress the messages and the summary (stderr)\n"
        << "  -h, --help              Show this help\n"
        << "Columns: those of gnss multi-antenna, then antennas (that had data), latency_ms (from the arrival of\n"
        << "the first antenna's data of the epoch to the row; with --rate from that of the IMU sample) and\n"
        << "epoch_age_s (0, with --rate the time since the last epoch, whose fixed, satellites, margin and\n"
        << "antennas the row has). Ctrl-C ends the run.\n";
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
        if (arg == "--obs" || arg == "--ubx") {
            o.sources.push_back(value);
            o.ubx.push_back(arg == "--ubx");
        } else if (arg == "--antenna") {
            const auto place = libgnss_apps::parseAntennaPlace(arg, value);
            if (!place) {
                argumentError("--antenna needs x,y,z", argv[0]);
            }
            o.antennas.push_back(*place);
        } else if (arg == "--nav") {
            o.nav_path = value;
        } else if (arg == "--antenna-map-out") {
            o.map_out_path = value;
        } else if (arg == "--antenna-map") {
            o.map_path = value;
        } else if (arg == "--imu") {
            o.imu_source = value;
        } else if (arg == "--rate") {
            o.rate_hz = number();
        } else if (arg == "--out") {
            o.out_path = value;
        } else if (arg == "--status") {
            o.status_path = value;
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
        } else if (!libgnss_apps::parseMultiAntennaOption(arg, value, &o.config) &&
                   !libgnss_apps::parseMultiAntennaInertialOption(arg, value, &o.inertial)) {
            argumentError("unknown option: " + arg, argv[0]);
        }
    }
    if (o.sources.size() != o.antennas.size()) {
        argumentError("one --antenna per --obs or --ubx", argv[0]);
    }
    if (o.sources.empty() || (o.imu_source.empty() && o.sources.size() < 3)) {
        argumentError(o.sources.empty() ? "--obs or --ubx is required" : "without --imu at least three antennas are needed",
                      argv[0]);
    }
    if (!o.imu_source.empty() && o.sources.size() == 1 && !o.inertial.initial_yaw_rad) {
        argumentError("one antenna needs --initial-heading", argv[0]);
    }
    if (o.inertial.check_imu && (o.imu_source.empty() || o.sources.size() < 3)) {
        argumentError("--imu-check needs --imu and three antennas or more", argv[0]);
    }
    if (o.inertial.check_imu && o.inertial.drop_reflections) {
        argumentError("--imu-check on does not go with --reflections drop", argv[0]);
    }
    if (!o.map_out_path.empty() && o.sources.size() < 2) {
        argumentError("an antenna map needs two antennas or more", argv[0]);
    }
    if (std::count(o.sources.begin(), o.sources.end(), "-") + (o.imu_source == "-" ? 1 : 0) > 1) {
        argumentError("only one source can be stdin", argv[0]);
    }
    if (!(o.rate_hz >= 0.0) || (o.rate_hz > 0.0 && o.imu_source.empty())) {
        argumentError("--rate must be positive and needs --imu", argv[0]);
    }
    if (!(o.config.carrier_sigma_m > 0.0) || !(o.inertial.range_rate_sigma_mps > 0.0) || !(o.max_wait_ms >= 0.0) || !(o.max_lag_ms >= 0.0)) {
        argumentError("the measurement errors must be positive, the times not negative", argv[0]);
    }
    return o;
}

using Clock = std::chrono::steady_clock;

double seconds(Clock::time_point t) { return std::chrono::duration<double>(t.time_since_epoch()).count(); }
double now() { return seconds(Clock::now()); }

std::atomic<bool> g_interrupted{false};
static_assert(std::atomic<bool>::is_always_lock_free);  // set in a signal handler
void onInterrupt(int) { g_interrupted = true; }

constexpr std::size_t kImu = std::numeric_limits<std::size_t>::max();

struct Item {
    std::size_t antenna = 0;  ///< or kImu
    bool closed = false;
    double arrival_s = 0.0;
    libgnss::io::RTCMMessage message;
    std::string bytes;               ///< of a UBX source
    std::vector<std::string> lines;  ///< of the IMU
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
    std::size_t raw_epochs = 0;
    std::optional<double> heard_s;  // arrival of the last bytes
    bool raw_warning = false;
    bool ubx = false;
    libgnss_apps::LineSource bytes;  // ubx
    libgnss::io::UBXStreamDecoder ubx_decoder;
    libgnss::io::RTCMReader reader;  // else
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
            const bool ok = antenna->ubx ? antenna->bytes.readBytes(&item.bytes) : antenna->reader.readMessage(item.message);
            if (g_interrupted) {
                break;
            }
            if (!ok) {
                if (antenna->keep_trying && !antenna->ubx) {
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
        std::cerr << "Error: " << (antenna->ubx ? antenna->bytes.source() : antenna->reader.source()) << ": " << e.what() << "\n";
    }
    Item end;
    end.antenna = index;
    end.closed = true;
    end.arrival_s = now();
    queue->push(std::move(end));
}

void readImu(libgnss_apps::LineSource* imu, Queue* queue) {
    while (true) {
        Item item;
        item.antenna = kImu;
        item.closed = !imu->read(&item.lines);
        item.arrival_s = now();
        const bool closed = item.closed;
        if (!queue->push(std::move(item)) || closed) {
            return;
        }
    }
}

/// IMU samples from lines, with or without the names of the columns first.
class ImuLines {
public:
    std::optional<libgnss::ImuSample> parse(std::string line) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty()) {
            return std::nullopt;
        }
        std::string error;
        if (line.find_first_not_of("0123456789+-.eE, \t") != std::string::npos) {
            // Names, at the start or again after a new connection; else garbage.
            libgnss::ImuCsvParser named;
            if (named.parseHeader(line, &error)) {
                parser_ = named;
            } else {
                note(error);
            }
            return std::nullopt;
        }
        if (!parser_.hasHeader()) {
            // A stream joined in the middle: its first line may be the rest of one.
            if (std::count(line.begin(), line.end(), ',') != 7) {
                note("no column names and not 8 columns");
                return std::nullopt;
            }
            parser_.parseHeader("gps tow,gps week,acc x,acc y,acc z,gyro x,gyro y,gyro z", &error);
        }
        libgnss::ImuSample sample;
        if (!parser_.parseRow(line, &sample, &error)) {
            note(error);
            return std::nullopt;
        }
        if (sample.time.week <= 0 || !(sample.time.tow >= 0.0 && sample.time.tow < 604800.0)) {
            note("invalid GPS time");
            return std::nullopt;
        }
        return sample;
    }

    std::size_t bad() const { return bad_; }
    const std::string& firstError() const { return first_error_; }

private:
    void note(const std::string& error) {
        if (bad_++ == 0) {
            first_error_ = error;
        }
    }

    libgnss::ImuCsvParser parser_;
    std::size_t bad_ = 0;
    std::string first_error_;
};

/// The lines of --status.
class Status {
public:
    Status(const Eigen::Matrix3Xd& body, const libgnss::attitude::MultiAntennaConfig& config, bool mapping)
        : mapping_(mapping), config_(config), diagnosis_(body, config), coverage_(static_cast<std::size_t>(body.cols())) {}

    bool open(const std::string& path) {
        out_.open(path);
        return static_cast<bool>(out_);
    }
    bool wanted() const { return out_.is_open(); }

    /// How long the IMU has not fitted the antennas; none if it was not compared with them.
    void compareImu(const std::optional<double>& misfit_s) {
        if (!misfit_s) {
            imu_fits_.reset();
        } else if (*misfit_s >= libgnss::attitude::MultiAntennaInertial::kMisfitS) {
            imu_fits_ = false;
        } else if (*misfit_s == 0.0 || !imu_fits_) {
            imu_fits_ = true;
        }
    }

    /// `q`: the attitude, if there is one; `fixed`: from the carrier phase of this epoch.
    void add(const std::vector<libgnss::ObservationData>& raw, const std::vector<libgnss::ObservationData>& aligned,
             const libgnss::attitude::MultiAntennaEpoch* prepared, const std::optional<Eigen::Quaterniond>& q, bool fixed) {
        if (!wanted()) {
            return;
        }
        ++epochs_;
        solved_ += q ? 1 : 0;
        fixed_ += fixed ? 1 : 0;
        raw_ = raw;
        prepared_.reset();
        apart_.assign(raw.size(), false);
        if (prepared == nullptr) {
            return;
        }
        prepared_ = *prepared;
        if (q && fixed) {
            coverage_.add(*prepared, *q);
        }
        for (std::size_t a = 0; a < raw.size(); ++a) {
            apart_[a] = !raw[a].observations.empty() && aligned[a].observations.empty();
        }
    }

    void write(const std::vector<std::unique_ptr<Antenna>>& antennas, const libgnss::NavigationData& nav, double now_s,
               bool wait) {
        diagnose(wait);
        out_ << std::fixed << std::setprecision(3) << "{\"tow\":";
        if (raw_.empty()) {
            out_ << "null";
        } else {
            out_ << raw_.front().time.tow;
        }
        out_ << std::setprecision(1) << ",\"epochs\":" << epochs_ << ",\"solved\":" << solved_ << ",\"fixed\":" << fixed_
             << ",\"antennas\":[";
        for (std::size_t a = 0; a < antennas.size(); ++a) {
            out_ << (a > 0 ? "," : "") << "{\"silent_s\":";
            if (antennas[a]->heard_s) {
                out_ << std::max(now_s - *antennas[a]->heard_s, 0.0);
            } else {
                out_ << "null";
            }
            out_ << ",\"measured\":" << (antennas[a]->raw_epochs > 0 ? "true" : "false")
                 << ",\"apart\":" << (a < apart_.size() && apart_[a] ? "true" : "false") << ",\"satellites\":[";
            if (a < raw_.size()) {
                writeSatellites(a, nav);
            }
            out_ << "],\"seen\":\"";
            for (const bool seen : coverage_.seen()[a]) {
                out_ << (seen ? '1' : '0');
            }
            out_ << "\"}";
        }
        const auto& result = result_;
        out_ << "],\"orders\":[";
        for (std::size_t k = 0; k < result.orders.size(); ++k) {
            out_ << (k > 0 ? ",[" : "[");
            for (std::size_t i = 0; i < result.orders[k].size(); ++i) {
                out_ << (i > 0 ? "," : "") << result.orders[k][i];
            }
            out_ << "]";
        }
        out_ << "],\"without\":" << result.without << ",\"mapping\":" << (mapping_ ? "true" : "false")
             << ",\"imu_fits\":" << (!imu_fits_ ? "null" : *imu_fits_ ? "true" : "false") << "}" << std::endl;
        if (epochs_ == 0) {
            raw_.clear();  // nothing came: do not show the old again
            prepared_.reset();
        }
        epochs_ = solved_ = fixed_ = 0;
    }

private:
    /// Beside the attitudes, for one takes up to half a second. `wait`: for its result.
    void diagnose(bool wait) {
        ++lines_since_;
        if (job_.valid()) {
            if (job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
                return;
            }
            job_.get();
            result_ = diagnosis_.result();
        }
        // All is well: every tenth line is enough.
        if (prepared_ && epochs_ > 0 && (!diagnosis_.settled() || 2 * fixed_ < epochs_ || lines_since_ >= 10)) {
            lines_since_ = 0;
            job_ = std::async(std::launch::async, [this, epoch = *prepared_]() { diagnosis_.add(epoch); });
            if (wait) {
                job_.get();
                result_ = diagnosis_.result();
            }
        }
    }

    /// Each as [name, C/N0, elevation or null, state].
    void writeSatellites(std::size_t antenna, const libgnss::NavigationData& nav) {
        bool first = true;
        for (const auto& obs : raw_[antenna].observations) {
            const auto signal = obs.signal;
            if (signal != libgnss::SignalType::GPS_L1CA && signal != libgnss::SignalType::GAL_E1 &&
                signal != libgnss::SignalType::QZS_L1CA) {
                continue;
            }
            std::optional<double> elevation;
            bool used = false;
            if (prepared_) {
                const auto& known = prepared_->satellites;
                const auto at = std::find(known.begin(), known.end(), obs.satellite);
                if (at != known.end()) {
                    const auto column = static_cast<Eigen::Index>(at - known.begin());
                    elevation = std::asin(std::clamp(prepared_->direction(2, column), -1.0, 1.0)) * 180.0 / M_PI;
                    used = !apart_[antenna] && std::isfinite(prepared_->carrier_m(static_cast<Eigen::Index>(antenna), column));
                }
            }
            const char* state = used ? "used"
                                : nav.getEphemeris(obs.satellite, raw_[antenna].time) == nullptr ? "no_orbit"
                                : obs.snr > 0.0 && obs.snr < config_.min_cn0_dbhz                ? "weak"
                                : !obs.has_carrier_phase || (obs.lli & 0x02U) != 0U               ? "no_phase"
                                                                                                  : "low";
            out_ << (first ? "" : ",") << "[\"" << obs.satellite.toString() << "\"," << obs.snr << ",";
            if (elevation) {
                out_ << *elevation;
            } else {
                out_ << "null";
            }
            out_ << ",\"" << state << "\"]";
            first = false;
        }
    }

    bool mapping_;  // --antenna-map-out
    std::optional<bool> imu_fits_;
    libgnss::attitude::MultiAntennaConfig config_;
    libgnss::attitude::MultiAntennaDiagnosis diagnosis_;
    libgnss::attitude::AntennaCoverage coverage_;  // since the start
    std::ofstream out_;
    std::size_t lines_since_ = 0;  // the last look for swapped antennas
    std::size_t epochs_ = 0;
    std::size_t solved_ = 0;
    std::size_t fixed_ = 0;
    std::vector<libgnss::ObservationData> raw_;
    std::vector<bool> apart_;
    std::optional<libgnss::attitude::MultiAntennaEpoch> prepared_;
    libgnss::attitude::MultiAntennaDiagnosis::Result result_;
    std::future<void> job_;  // has diagnosis_ while it runs; last, so that its end is waited for first
};

/// Ends the readers however the solving thread leaves.
struct Readers {
    std::vector<std::unique_ptr<Antenna>> antennas;
    libgnss_apps::LineSource imu;
    std::thread imu_thread;
    Queue queue;
    ~Readers() {
        queue.stop();
        imu.requestAbort();
        if (imu_thread.joinable()) {
            imu_thread.join();
        }
        for (auto& antenna : antennas) {
            antenna->reader.requestAbort();
            antenna->bytes.requestAbort();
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

        const auto map = libgnss_apps::loadAntennaMap(o.map_path, o.antennas.size());
        Readers readers;
        const bool with_imu = !o.imu_source.empty();
        std::size_t live_sources = 0;
        for (std::size_t a = 0; a < o.sources.size(); ++a) {
            const std::string& source = o.sources[a];
            readers.antennas.push_back(std::make_unique<Antenna>());
            Antenna& antenna = *readers.antennas.back();
            antenna.ubx = o.ubx[a];
            if (antenna.ubx) {
                if (!antenna.bytes.open(source)) {
                    std::cerr << "Error: cannot open " << source << "\n";
                    return 1;
                }
                live_sources += antenna.bytes.live() ? 1 : 0;
                antenna.bytes.setReconnect(o.reconnect, o.reconnect_delay_ms);
                antenna.bytes.setStallTimeoutMs(o.stall_timeout_ms);
                continue;
            }
            if (!antenna.reader.open(source)) {
                std::cerr << "Error: cannot open " << source << "\n";
                return 1;
            }
            const bool network = antenna.reader.isTcpStream() || antenna.reader.isNtripSource();
            live_sources += antenna.reader.isLiveStream() ? 1 : 0;
            antenna.keep_trying = o.reconnect && network;
            antenna.reader.setAbortable(true);
            antenna.reader.setAutoReconnect(antenna.keep_trying, o.reconnect_delay_ms);
            antenna.reader.setStallTimeoutMs(o.stall_timeout_ms);
            antenna.decoder.setReferenceTime(*reference);
        }

        if (with_imu) {
            if (!readers.imu.open(o.imu_source)) {
                std::cerr << "Error: cannot open " << o.imu_source << "\n";
                return 1;
            }
            live_sources += readers.imu.live() ? 1 : 0;
            readers.imu.setReconnect(o.reconnect, o.reconnect_delay_ms);
            readers.imu.setStallTimeoutMs(o.stall_timeout_ms);
        }
        const std::size_t sources = o.sources.size() + (with_imu ? 1 : 0);
        const bool live = live_sources > 0;
        if (live && live_sources < sources) {
            std::cerr << "Error: files and live sources cannot be mixed: the files would be over at once\n";
            return 1;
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
        out << libgnss_apps::kAttitudeColumns << ",antennas,latency_ms,epoch_age_s\n" << std::fixed << std::flush;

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
        if (with_imu) {
            readers.imu_thread = std::thread(readImu, &readers.imu, &readers.queue);
        }

        const Eigen::Matrix3Xd body = libgnss_apps::antennaShape(o.antennas);
        Status status(body, o.config, !o.map_out_path.empty());
        libgnss_apps::AntennaCalibration calibration(body);
        if (!o.status_path.empty() && !status.open(o.status_path)) {
            std::cerr << "Error: cannot write " << o.status_path << "\n";
            return 1;
        }
        double status_s = now();
        // Files have no arrival times worth waiting for: every epoch waits for all of them.
        libgnss::attitude::MultiAntennaSynchronizer sync(
            o.sources.size(), live ? o.max_wait_ms * 1e-3 : std::numeric_limits<double>::infinity());
        libgnss::Vector3d position = libgnss::Vector3d::Zero();
        using Epoch = libgnss::attitude::MultiAntennaSynchronizer::Epoch;
        libgnss::attitude::MultiAntennaPredictor predictor(body, o.config, o.inertial, map);
        ImuLines imu_lines;
        bool imu_open = with_imu;
        bool clock_warning = false;
        double last_imu_s = 0.0;  // arrival
        // Epochs together with their antennas, waiting for the IMU.
        std::deque<Epoch> pending;
        libgnss_apps::StaleEphemerisSchedule stale_ephemerides;
        // Files only: IMU samples that wait for the epochs before them, for a file is read in no time.
        std::deque<libgnss::ImuSample> held;
        std::size_t open = sources;
        std::size_t epochs = 0;
        std::size_t incomplete = 0;
        std::size_t skipped = 0;
        std::size_t behind = 0;
        std::vector<double> latency_ms;
        // Of the last epoch, for the rows between epochs.
        std::optional<libgnss::GNSSTime> last_epoch;
        libgnss::attitude::MultiAntennaFix last_fix;
        std::size_t last_satellites = 0;
        std::size_t last_present = 0;
        double last_slot = -1.0;

        // One for all receivers: what one misses of a satellite's message another may have.
        libgnss::io::UBXNavDecoder ubx_ephemerides;
        libgnss::io::UBXNavAcceptConfirm ubx_confirm;
        std::size_t ubx_subframes = 0;
        const bool all_ubx = std::find(o.ubx.begin(), o.ubx.end(), false) == o.ubx.end();
        bool ephemeris_warning = !o.nav_path.empty() || !all_ubx;  // said already, or nothing to say

        const auto decodeUbx = [&](Item& item, Antenna& antenna) {
            std::vector<libgnss::io::UBXStreamDecoder::Event> events;
            antenna.ubx_decoder.pushBytes(reinterpret_cast<const uint8_t*>(item.bytes.data()), item.bytes.size(), events);
            for (auto& event : events) {
                if (event.has_observation && event.observation.time.week > 0) {
                    ubx_ephemerides.setReferenceTime(event.observation.time);
                    ++antenna.raw_epochs;
                    sync.push(item.antenna, std::move(event.observation), item.arrival_s);
                }
                if (event.has_sfrbx) {
                    ++ubx_subframes;
                    std::vector<libgnss::Ephemeris> fresh;
                    std::vector<libgnss::io::UBXNavDecoded> copies;
                    ubx_ephemerides.pushSfrbx(event.sfrbx, fresh, &copies);
                    for (const auto& copy : copies) {
                        ubx_confirm.push(copy, nav);
                    }
                }
            }
        };
        // Receivers that were not told to send what is needed.
        const auto warnMissing = [&] {
            for (std::size_t a = 0; a < readers.antennas.size(); ++a) {
                Antenna& antenna = *readers.antennas[a];
                if (antenna.ubx && antenna.raw_epochs == 0 && !antenna.raw_warning) {
                    antenna.raw_warning = true;
                    std::cerr << "Warning: antenna " << a + 1 << " sends no measurements (UBX-RXM-RAWX): " << o.sources[a] << "\n";
                }
            }
            if (ubx_subframes == 0 && !ephemeris_warning) {
                ephemeris_warning = true;
                std::cerr << "Warning: no receiver sends ephemerides (UBX-RXM-SFRBX) and there is no --nav: no attitude without\n";
            }
        };
        const double begin_s = now();
        bool imu_warning = false;

        const auto write = [&](const libgnss::GNSSTime& time, const Eigen::Quaterniond& q,
                               const Eigen::Matrix3d& covariance, double arrival_s) {
            libgnss_apps::writeAttitude(out, time, q, covariance, last_fix, last_satellites);
            const double latency = (now() - arrival_s) * 1e3;
            out << "," << last_present << "," << std::setprecision(1) << latency << "," << std::setprecision(3)
                << time - *last_epoch << std::endl;
            latency_ms.push_back(latency);
        };

        const auto solve = [&](Epoch& epoch) {
            ++epochs;
            incomplete += epoch.present < o.sources.size() ? 1 : 0;
            for (const auto& antenna : epoch.antennas) {
                if (libgnss::attitude::approximatePosition(antenna, nav, &position)) {
                    break;
                }
            }
            if (position.norm() < 1.0) {
                status.add(epoch.antennas, {}, nullptr, std::nullopt, false);
                return;
            }
            const auto raw = status.wanted() ? epoch.antennas : std::vector<libgnss::ObservationData>{};
            libgnss::attitude::alignReceiverClocks(epoch.antennas, nav, position);
            epoch.time = epoch.antennas.front().time;
            const auto prepared = libgnss::attitude::prepareMultiAntennaEpoch(epoch.antennas, nav, position, o.config);
            libgnss::attitude::MultiAntennaFix fix;
            const bool imu_alive = with_imu && predictor.alive(epoch.time);
            bool filtered = false;
            std::optional<double> imu_misfit_s;
            if (imu_alive) {
                const auto processed = predictor.processEpoch(prepared, held.empty() ? nullptr : &held.front());
                if (!processed) {
                    ++behind;
                    status.add(raw, epoch.antennas, &prepared, std::nullopt, false);
                    return;
                }
                fix = *processed;
                filtered = predictor.valid();
                libgnss_apps::warnOfImu(predictor.atEpoch(), epoch.time, o.inertial.check_imu, &imu_warning);
                if (o.sources.size() >= 3 && !o.inertial.drop_reflections && predictor.atEpoch().initialized()) {
                    imu_misfit_s = predictor.atEpoch().imuMisfit();
                }
            }
            status.compareImu(imu_misfit_s);
            if (live && !clock_warning && predictor.newest() && now() - last_imu_s < 1.0 &&
                std::abs(epoch.time - *predictor.newest()) > 5.0) {
                clock_warning = true;
                std::cerr << "Warning: the IMU is " << std::fixed << std::setprecision(1)
                          << *predictor.newest() - epoch.time << " s from the time of the antennas\n";
            }
            // While there is no filter to rely on, three antennas do without.
            const bool alone = !filtered && o.sources.size() >= 3 && (!imu_alive || predictor.atEpoch().initialized());
            if (alone) {
                fix = libgnss::attitude::solveMultiAntennaAttitude(prepared, body, {}, o.config, map);
            }
            std::optional<Eigen::Quaterniond> attitude;
            if (filtered) {
                attitude = predictor.atEpoch().attitude();
            } else if (alone && fix.fixed) {
                attitude = fix.q;
            }
            status.add(raw, epoch.antennas, &prepared, attitude, fix.fixed);
            if (!o.map_out_path.empty() && attitude && fix.fixed) {
                calibration.add(prepared, *attitude, filtered);
            }
            last_fix = fix;
            last_epoch = epoch.time;
            last_satellites = prepared.satellites.size();
            last_present = epoch.present;
            if (o.rate_hz > 0.0 && filtered) {
                return;  // the IMU samples make the rows
            }
            if (filtered) {
                write(epoch.time, predictor.atEpoch().attitude(), predictor.atEpoch().attitudeCovariance(),
                      epoch.first_arrival_s);
            } else if (alone && fix.fixed) {
                write(epoch.time, fix.q, libgnss_apps::multiAntennaCovariance(fix), epoch.first_arrival_s);
            }
        };

        const auto processImu = [&](const libgnss::ImuSample& sample, double arrival_s) {
            if (!predictor.addImu(sample) || o.rate_hz <= 0.0 || !predictor.valid() || !last_epoch) {
                return;
            }
            const double slot = std::floor(sample.time.tow * o.rate_hz + 1e-6);
            if (slot == last_slot) {
                return;
            }
            last_slot = slot;
            write(sample.time, predictor.atImu().attitude(), predictor.atImu().attitudeCovariance(), arrival_s);
        };

        while (!g_interrupted && out) {
            auto deadline = sync.deadline();
            if (live && !pending.empty()) {
                const double mine = pending.front().first_arrival_s + o.max_wait_ms * 1e-3;
                deadline = deadline ? std::min(*deadline, mine) : mine;
            }
            const double wait = deadline ? std::max(*deadline - now(), 0.0) : 0.2;
            for (Item& item : readers.queue.take(std::min(wait, 0.2))) {
                if (item.antenna == kImu) {
                    for (std::string& line : item.lines) {
                        if (const auto sample = imu_lines.parse(std::move(line))) {
                            last_imu_s = item.arrival_s;
                            if (live) {
                                processImu(*sample, item.arrival_s);
                            } else {
                                held.push_back(*sample);
                            }
                        }
                    }
                    if (item.closed) {
                        imu_open = false;
                        --open;
                        if (!o.quiet && live && !g_interrupted) {
                            std::cerr << "IMU ended: " << readers.imu.source() << "\n";
                        }
                    }
                    continue;
                }
                Antenna& antenna = *readers.antennas[item.antenna];
                if (!item.closed) {
                    antenna.heard_s = item.arrival_s;
                }
                const auto push = [&](std::vector<libgnss::ObservationData> parts) {
                    antenna.raw_epochs += parts.size();
                    for (auto& part : parts) {
                        sync.push(item.antenna, std::move(part), item.arrival_s);
                    }
                };
                if (antenna.ubx && !item.closed) {
                    decodeUbx(item, antenna);
                    continue;
                }
                if (item.closed) {
                    push(antenna.assembler.flush());
                    sync.close(item.antenna);
                    --open;
                    if (!o.quiet && live && !g_interrupted) {
                        std::cerr << "antenna " << item.antenna + 1 << " ended: " << o.sources[item.antenna] << "\n";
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
            if (live && now() - begin_s > 10.0) {  // a subframe takes 6 s
                warnMissing();
            }
            while (auto epoch = sync.pop(now())) {
                pending.push_back(std::move(*epoch));
            }
            const auto ready = [&](const Epoch& epoch) {
                return !imu_open || predictor.covers(epoch.time) || (!held.empty() && held.back().time >= epoch.time) ||
                       (live && now() >= epoch.first_arrival_s + o.max_wait_ms * 1e-3);
            };
            const auto release = [&](const std::optional<libgnss::GNSSTime>& until) {
                while (!held.empty() && (!until || held.front().time <= *until)) {
                    processImu(held.front(), now());
                    held.pop_front();
                }
            };
            while (!pending.empty() && ready(pending.front()) && !g_interrupted) {
                release(pending.front().time);
                const bool late = live && (now() - pending.front().first_arrival_s) * 1e3 > o.max_lag_ms;
                if (late && pending.size() > 1 && ready(pending[1])) {
                    ++skipped;
                } else {
                    solve(pending.front());
                }
                // Two receivers agree on the time, so a wrong clock in one of them drops nothing.
                if (pending.front().present >= 2) {
                    if (const auto limit = stale_ephemerides.due(pending.front().time)) {
                        nav.discardEphemeridesBefore(*limit);
                        for (auto& antenna : readers.antennas) {
                            antenna->decoder.discardEphemeridesBefore(*limit);
                        }
                    }
                }
                pending.pop_front();
                if (status.wanted() && !live) {
                    status.write(readers.antennas, nav, now(), true);
                }
            }
            // Of recordings one line per epoch: they have no seconds to wait for.
            if (status.wanted() && live && now() - status_s >= 1.0) {
                status_s = now();
                status.write(readers.antennas, nav, status_s, false);
            }
            if (live) {
                predictor.trim(2.0 + o.max_wait_ms * 1e-3);
            }
            if (open == 0) {
                release(std::nullopt);
                break;  // the last take() had the ends, and pop() has given everything
            }
        }
        if (!out) {
            std::cerr << "Error: cannot write " << o.out_path << "\n";
            return 1;
        }
        if (!live) {
            warnMissing();
        }
        std::string map_problem;
        if (!o.map_out_path.empty()) {
            map_problem = calibration.save(o.map_out_path);
        }
        if (!o.quiet) {
            std::cerr << epochs << " epochs of " << o.sources.size() << " antennas: "
                      << (o.rate_hz > 0.0 ? "rows " : "attitude at ") << latency_ms.size() << ", " << incomplete << " epochs without all antennas, " << sync.late()
                      << " parts too late, " << skipped << " epochs skipped";
            if (with_imu) {
                if (o.inertial.check_imu) {
                    std::cerr << ", IMU doubted at " << predictor.atEpoch().doubted();
                }
                std::cerr << ", " << predictor.atEpoch().restarts() << " restarts, " << predictor.dropped()
                          << " IMU samples and " << behind << " epochs too late, " << imu_lines.bad()
                          << " IMU lines not understood";
                if (imu_lines.bad() > 0) {
                    std::cerr << " (first: " << imu_lines.firstError() << ")";
                }
            }
            if (live && !latency_ms.empty()) {
                std::cerr << std::fixed << std::setprecision(1) << "; latency median " << quantile(latency_ms, 0.5)
                          << " ms, 95 % " << quantile(latency_ms, 0.95) << " ms, largest "
                          << quantile(latency_ms, 1.0) << " ms";
            }
            std::cerr << "\n";
        }
        if (!map_problem.empty()) {
            std::cerr << "Error: " << map_problem << "\n";
            return 1;
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
