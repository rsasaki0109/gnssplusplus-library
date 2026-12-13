// RTCM 3 input for the tightly coupled pipeline: libgnss++ observation epochs
// presented as RinexObsReader presents their RTCM-to-RINEX conversion
// (gnss_convert), so a streamed run and a converted-file run agree.

#include <libgnss++/algorithms/fgo_tc.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/io/observation_epoch_assembler.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/io/rtcm.hpp>
#include <libgnss++/io/rtcm_stream.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>

namespace libgnss::fgo_tc {

namespace {

constexpr std::array<char, 4> kKindChar = {'C', 'L', 'D', 'S'};

/// RINEX system letter and satellite number as RINEXWriter writes them.
bool rinexSatellite(const SatelliteId& sat, char& sys_char, int& number) {
    switch (sat.system) {
        case GNSSSystem::GPS: sys_char = 'G'; break;
        case GNSSSystem::GLONASS: sys_char = 'R'; break;
        case GNSSSystem::Galileo: sys_char = 'E'; break;
        case GNSSSystem::BeiDou: sys_char = 'C'; break;
        case GNSSSystem::QZSS: sys_char = 'J'; break;
        case GNSSSystem::SBAS: sys_char = 'S'; break;
        case GNSSSystem::NavIC: sys_char = 'I'; break;
        default: return false;
    }
    number = sat.prn;
    if (sat.system == GNSSSystem::SBAS && number >= 100) {
        number -= 100;
    } else if (sat.system == GNSSSystem::QZSS && number >= 193) {
        number -= 192;
    }
    return number >= 1 && number <= 99;
}

int sysFromRinexChar(char c) {
    switch (c) {
        case 'G': return GPS;
        case 'E': return GAL;
        case 'J': return QZS;
        case 'C': return BDS;
        case 'R': return GLO;
        case 'S': return SBS;
        case 'I': return IRN;
        default: return -1;
    }
}

/// A value as it reads back from RINEXWriter's F14.3 field (0 when it does not fit).
double rinexRounded(double v) {
    char buf[48];
    const int n = std::snprintf(buf, sizeof(buf), "%14.3f", v);
    if (n != 14) return 0.0;
    return std::strtod(buf, nullptr);
}

/// A header coordinate as RINEXWriter prints it (F14.4).
std::string fixed4(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%14.4f", v);
    return buf;
}

/// One satellite's channels by tracking code, merged as RINEXWriter merges them.
struct Channel {
    std::array<bool, 4> has{};
    std::array<double, 4> value{};
    int lli = 0;
};

std::map<std::string, Channel> channelsOf(const std::vector<io::RinexObservationValue>& values) {
    std::map<std::string, Channel> out;
    for (const auto& v : values) {
        if (v.kind < 0 || v.kind > 3) continue;
        Channel& ch = out[v.code];
        ch.has[v.kind] = true;
        ch.value[v.kind] = v.value;
        if (v.kind == 1) ch.lli = v.lli;
    }
    return out;
}

GNSSTime roundedEpochTime(const GNSSTime& t) {
    // RINEXWriter prints the epoch on a 1e-7 s grid as a calendar time, and
    // RinexObsReader (gpsTimeFromCalendar) sums day, hour, minute and second
    // back into the TOW; add the same parts so the doubles match exactly.
    constexpr long long kTicks = 10000000LL;  // per second
    long long ticks = std::llround(t.tow * static_cast<double>(kTicks));
    int week = t.week;
    const long long week_ticks = 604800LL * kTicks;
    if (ticks >= week_ticks) {
        ticks -= week_ticks;
        ++week;
    }
    const long long day = ticks / (86400LL * kTicks);
    ticks -= day * 86400LL * kTicks;
    const long long hour = ticks / (3600LL * kTicks);
    ticks -= hour * 3600LL * kTicks;
    const long long minute = ticks / (60LL * kTicks);
    ticks -= minute * 60LL * kTicks;
    const double second = static_cast<double>(ticks) / static_cast<double>(kTicks);
    return GNSSTime(week, static_cast<double>(day) * 86400.0 + static_cast<double>(hour) * 3600.0 +
                              static_cast<double>(minute) * 60.0 + second);
}

}  // namespace

// ── ObservationEpochConverter ─────────────────────────────────────────

ObsHeader ObservationEpochConverter::header(const std::vector<ObservationData>& epochs) {
    std::map<GNSSSystem, std::map<std::string, std::array<bool, 4>>> used;
    std::map<SatelliteId, int> glonass;
    for (const auto& epoch : epochs) {
        for (const auto& [sat, values] : io::rinexObservationValues(epoch, &glonass)) {
            char c = 'G';
            int number = 0;
            if (!rinexSatellite(sat, c, number)) continue;
            for (const auto& v : values) {
                if (v.kind >= 0 && v.kind <= 3) used[sat.system][v.code][v.kind] = true;
            }
        }
    }
    ObsHeader h;
    h.version = 3.04;
    for (const auto& [system, codes] : used) {
        char c = 'G';
        int number = 0;
        if (!rinexSatellite(SatelliteId(system, 1), c, number)) continue;
        const int sys = sysFromRinexChar(c);
        if (sys < 0) continue;
        std::vector<std::string> sorted;
        for (const auto& entry : codes) sorted.push_back(entry.first);
        std::sort(sorted.begin(), sorted.end(),
                  [system = system](const std::string& a, const std::string& b) {
                      return io::rinexTrackingCodeLess(system, a, b);
                  });
        auto& types = h.obs_types[sys];
        for (const auto& code : sorted) {
            const auto& kinds = codes.at(code);
            for (int kind = 0; kind < 4; ++kind) {
                if (kinds[kind]) types.push_back(std::string(1, kKindChar[kind]) + code);
            }
        }
    }
    for (const auto& [sat, channel] : glonass) {
        const int s = satFromRinex('R', sat.prn);
        if (s > 0) h.glonass_channels[s] = channel;
    }
    return h;
}

ObsEpoch ObservationEpochConverter::convert(const ObservationData& epoch, const ObsHeader& header,
                                            const SignalSelection& selection) {
    ObsEpoch out;
    out.time = roundedEpochTime(epoch.time);
    for (const auto& [sat, values] : io::rinexObservationValues(epoch)) {
        char c = 'G';
        int number = 0;
        if (!rinexSatellite(sat, c, number) || values.empty()) continue;
        const int sys = sysFromRinexChar(c);
        const auto types = header.obs_types.find(sys);
        const auto sel = selection.find(sys);
        if (types == header.obs_types.end() || sel == selection.end()) continue;
        const auto channels = channelsOf(values);
        SatObs so;
        so.sat = satFromRinex(c, number);
        // Column i of the RINEX record, as RinexObsReader reads it.
        auto field = [&](int i, int* lli) {
            if (lli != nullptr) *lli = 0;
            if (i < 0 || i >= static_cast<int>(types->second.size())) return 0.0;
            const std::string& type = types->second[static_cast<std::size_t>(i)];
            const int kind = type[0] == 'C' ? 0 : type[0] == 'L' ? 1 : type[0] == 'D' ? 2 : 3;
            const auto ch = channels.find(type.substr(1));
            if (ch == channels.end() || !ch->second.has[kind]) return 0.0;
            if (lli != nullptr && kind == 1 && ch->second.lli >= 1 && ch->second.lli <= 7) {
                *lli = ch->second.lli & 3;
            }
            return rinexRounded(ch->second.value[kind]);
        };
        const auto& sigs = sel->second;
        for (int f = 0; f < kNumFreq; ++f) {
            if (f < static_cast<int>(sigs.code.size()) && sigs.code[f] >= 0) {
                so.P[f] = field(sigs.code[f], nullptr);
            }
            if (f < static_cast<int>(sigs.phase.size()) && sigs.phase[f] >= 0) {
                so.L[f] = field(sigs.phase[f], &so.lli[f]);
            }
            if (f < static_cast<int>(sigs.snr.size()) && sigs.snr[f] >= 0) {
                so.S[f] = field(sigs.snr[f], nullptr);
            }
            if (f < static_cast<int>(sigs.doppler.size()) && sigs.doppler[f] >= 0) {
                so.D[f] = field(sigs.doppler[f], nullptr);
            }
        }
        out.sats.push_back(so);
    }
    return out;
}

// ── RtcmObsReader ─────────────────────────────────────────────────────

struct RtcmObsReader::Impl {
    io::RTCMReader reader;
    io::RTCMProcessor processor;
    io::ObservationEpochAssembler assembler;
    std::deque<ObservationData> ready;
    bool eof = false;
    ObsHeader header;
    SignalSelection selection;
    std::size_t decoded = 0;

    // Week resolution of TOW-only epochs, as gnss_convert does it.
    bool have_reference = false;
    int resolved_week = 0;
    bool have_last_tow = false;
    double last_tow = 0.0;
    std::optional<GNSSTime> last_observation_time;

    NavigationData received;   // every ephemeris seen (reception dating)
    NavigationData pending;    // decoded, not yet handed out
    bool have_station = false;
    Eigen::Vector3d station = Eigen::Vector3d::Zero();

    std::optional<GNSSTime> reference;

    // Background decoding of a live source: the worker owns `reader` and the
    // decoder state; `mu` guards it against takeNavigation()/decodedEpochs()
    // and guards the converted epochs in `live`.
    std::thread worker;
    std::mutex mu;
    std::condition_variable cv;
    std::deque<ObsEpoch> live;
    bool background = false;
    bool live_end = false;
    std::atomic<bool> stop{false};
    std::atomic<int> reconnects{0};
    std::atomic<int> stalls{0};
    double max_lag = 0.0;
    long dropped = 0;  // guarded by mu

    void setReference(const GNSSTime& t) {
        have_reference = true;
        reference = t;
        resolved_week = t.week;
        processor.setReferenceTime(t);
    }

    void onObservation(ObservationData obs) {
        if (obs.time.week <= 1) {
            if (!have_reference) return;  // undatable until a week is known
            const double tow =
                std::fmod(obs.time.week * constants::SECONDS_PER_WEEK + obs.time.tow,
                          constants::SECONDS_PER_WEEK);
            constexpr double kHalfWeek = constants::SECONDS_PER_WEEK / 2.0;
            if (have_last_tow && tow < last_tow - kHalfWeek) {
                ++resolved_week;
            } else if (have_last_tow && tow > last_tow + kHalfWeek) {
                --resolved_week;
            }
            have_last_tow = true;
            last_tow = tow;
            obs.time.week = resolved_week;
            processor.setReferenceTime(GNSSTime(resolved_week, tow));
        }
        if (obs.time.week > 1 && (!last_observation_time || obs.time > *last_observation_time)) {
            last_observation_time = obs.time;
        }
        for (auto& epoch : assembler.push(obs, processor.lastObservationMoreFollows())) {
            ready.push_back(std::move(epoch));
            ++decoded;
        }
    }

    void onNavigation(NavigationData nav) {
        NavigationData before = received;
        stampEphemerisReceptionTimes(nav, received,
                                     last_observation_time ? &*last_observation_time : nullptr);
        for (const auto& [sat, ephs] : received.ephemeris_data) {
            const auto it = before.ephemeris_data.find(sat);
            const std::size_t old = it == before.ephemeris_data.end() ? 0 : it->second.size();
            for (std::size_t i = old; i < ephs.size(); ++i) pending.addEphemeris(ephs[i]);
        }
        if (!have_reference) {
            if (const auto seed = io::RTCMStreamDecoder::referenceFromNavigation(received)) {
                setReference(*seed);
            }
        }
    }

    /// Decode messages until `want` epochs are ready or the input ends.
    bool pump(std::size_t want = 1) {
        while (ready.size() < want && !eof) {
            io::RTCMMessage message;
            if (!reader.readMessage(message)) {
                eof = true;
                for (auto& epoch : assembler.flush()) {
                    ready.push_back(std::move(epoch));
                    ++decoded;
                }
                break;
            }
            handle(message);
        }
        return !ready.empty();
    }

    void handle(const io::RTCMMessage& message) {
        if (!have_station && io::rtcm_utils::isStationMessage(message.type)) {
            Eigen::Vector3d p;
            if (processor.decodeStationPosition(message, p) && p.allFinite() && p.norm() > 0) {
                station = p;
                have_station = true;
            }
        }
        if (io::rtcm_utils::isObservationMessage(message.type)) {
            ObservationData obs;
            if (processor.decodeObservationData(message, obs)) onObservation(std::move(obs));
        }
        if (io::rtcm_utils::isEphemerisMessage(message.type)) {
            NavigationData nav;
            if (processor.decodeNavigationData(message, nav)) onNavigation(std::move(nav));
        }
    }

    /// Convert the next decoded epoch that RINEXWriter would write a record
    /// for (none for an epoch without a value in a system it has columns for,
    /// so RinexObsReader never sees one).
    bool popConverted(ObsEpoch& epoch) {
        while (!ready.empty()) {
            const ObservationData obs = std::move(ready.front());
            ready.pop_front();
            bool written = false;
            for (const auto& [sat, values] : io::rinexObservationValues(obs)) {
                char c = 'G';
                int number = 0;
                if (!values.empty() && rinexSatellite(sat, c, number) &&
                    header.obs_types.count(sysFromRinexChar(c)) != 0) {
                    written = true;
                    break;
                }
            }
            if (!written) continue;
            epoch = ObservationEpochConverter::convert(obs, header, selection);
            return true;
        }
        return false;
    }

    void run(bool reconnect) {
        while (true) {
            io::RTCMMessage message;
            const bool ok = !stop.load() && reader.readMessage(message);
            if (!ok && reader.lastReadStalled()) stalls.fetch_add(1);
            reconnects.store(reader.reconnectCount());
            std::unique_lock<std::mutex> lock(mu);
            if (!ok) {
                if (reconnect && !stop.load()) {
                    // Unreachable or silent peer: the reader reconnects on the
                    // next call; do not spin on an immediate failure.
                    lock.unlock();
                    for (int i = 0; i < 10 && !stop.load(); ++i) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    }
                    continue;
                }
                for (auto& e : assembler.flush()) {
                    ready.push_back(std::move(e));
                    ++decoded;
                }
                ObsEpoch e;
                while (popConverted(e)) live.push_back(std::move(e));
                live_end = true;
                cv.notify_all();
                return;
            }
            handle(message);
            ObsEpoch e;
            bool any = false;
            while (popConverted(e)) {
                live.push_back(std::move(e));
                any = true;
            }
            if (any) cv.notify_all();
        }
    }
};

RtcmObsReader::RtcmObsReader() : impl_(std::make_unique<Impl>()) {}
RtcmObsReader::~RtcmObsReader() {
    if (impl_->worker.joinable()) {
        requestStop();
        impl_->worker.join();
    }
}

bool RtcmObsReader::open(const std::string& source, std::optional<GNSSTime> reference,
                         int warmup_epochs) {
    if (!impl_->reader.open(source)) return false;
    if (reference) impl_->setReference(*reference);
    impl_->pump(static_cast<std::size_t>(std::max(1, warmup_epochs)));
    if (impl_->ready.empty()) return false;
    std::vector<ObservationData> warm(impl_->ready.begin(), impl_->ready.end());
    impl_->header = ObservationEpochConverter::header(warm);
    if (impl_->have_station) {
        // As the RINEX header carries it (F14.4).
        for (int k = 0; k < 3; ++k) {
            impl_->header.approx_position[k] = std::strtod(fixed4(impl_->station[k]).c_str(), nullptr);
        }
    }
    return true;
}

const ObsHeader& RtcmObsReader::header() const { return impl_->header; }

void RtcmObsReader::setSignals(const SignalSelection& selection) { impl_->selection = selection; }

bool RtcmObsReader::next(ObsEpoch& epoch) {
    if (impl_->background) return poll(epoch, -1.0) == Poll::Epoch;
    while (true) {
        if (impl_->popConverted(epoch)) return true;
        if (!impl_->pump()) return false;
    }
}

bool RtcmObsReader::isLive() const { return impl_->reader.isLiveStream(); }

void RtcmObsReader::startBackground(bool reconnect, double stall_timeout_s, double max_lag_s) {
    if (impl_->background) return;
    impl_->max_lag = max_lag_s;
    auto& reader = impl_->reader;
    reader.setAbortable(true);
    if (reconnect) {
        reader.setAutoReconnect(true, 1000);
        reader.setStallTimeoutMs(static_cast<int>(std::lround(stall_timeout_s * 1000.0)));
    }
    // Epochs read ahead by open() go first.
    ObsEpoch e;
    while (impl_->popConverted(e)) impl_->live.push_back(std::move(e));
    if (impl_->eof) {
        impl_->live_end = true;
        impl_->background = true;
        return;
    }
    impl_->background = true;
    impl_->worker = std::thread([this, reconnect] { impl_->run(reconnect); });
}

ObsReader::Poll RtcmObsReader::poll(ObsEpoch& epoch, double timeout_s) {
    if (!impl_->background) return ObsReader::poll(epoch, timeout_s);
    std::unique_lock<std::mutex> lock(impl_->mu);
    auto ready = [this] { return !impl_->live.empty() || impl_->live_end || impl_->stop.load(); };
    if (timeout_s < 0) {
        // Wake now and then so requestStop() from a signal handler is seen.
        while (!ready()) impl_->cv.wait_for(lock, std::chrono::milliseconds(100));
    } else if (!ready()) {
        const auto until = std::chrono::steady_clock::now() +
                           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                               std::chrono::duration<double>(timeout_s));
        while (!ready() && impl_->cv.wait_until(lock, until) != std::cv_status::timeout) {
        }
    }
    if (!impl_->live.empty() && !impl_->stop.load()) {
        auto& q = impl_->live;
        while (impl_->max_lag > 0.0 && q.size() > 1 &&
               q.back().time - q.front().time > impl_->max_lag + 1e-6) {
            q.pop_front();
            ++impl_->dropped;
        }
        epoch = std::move(impl_->live.front());
        impl_->live.pop_front();
        return Poll::Epoch;
    }
    return impl_->live_end || impl_->stop.load() ? Poll::End : Poll::Timeout;
}

void RtcmObsReader::requestStop() {
    impl_->stop.store(true);
    impl_->reader.requestAbort();
}

int RtcmObsReader::reconnects() const { return impl_->reconnects.load(); }
int RtcmObsReader::stalls() const { return impl_->stalls.load(); }

long RtcmObsReader::dropped() const {
    std::lock_guard<std::mutex> lock(impl_->mu);
    return impl_->dropped;
}

std::size_t RtcmObsReader::takeNavigation(NavigationData& nav) {
    std::unique_lock<std::mutex> lock(impl_->mu, std::defer_lock);
    if (impl_->background) lock.lock();
    std::size_t n = 0;
    for (const auto& [sat, ephs] : impl_->pending.ephemeris_data) {
        (void)sat;
        for (const auto& eph : ephs) {
            nav.addEphemeris(eph);
            ++n;
        }
    }
    impl_->pending = NavigationData();
    return n;
}

std::size_t RtcmObsReader::decodedEpochs() const {
    std::unique_lock<std::mutex> lock(impl_->mu, std::defer_lock);
    if (impl_->background) lock.lock();
    return impl_->decoded;
}

std::optional<GNSSTime> RtcmObsReader::weekReference() const {
    std::unique_lock<std::mutex> lock(impl_->mu, std::defer_lock);
    if (impl_->background) lock.lock();
    return impl_->reference;
}

// ── ImuCsvStream ──────────────────────────────────────────────────────

bool ImuCsvStream::open(const std::string& path) {
    if (path == "-") {
        in_ = &std::cin;
    } else {
        file_.open(path);
        if (!file_) return false;
        in_ = &file_;
    }
    std::string line;
    return static_cast<bool>(std::getline(*in_, line));  // header
}

bool ImuCsvStream::next(double& tow, Eigen::Vector3d& acc, Eigen::Vector3d& gyro) {
    if (in_ == nullptr) return false;
    constexpr double kDeg = M_PI / 180.0;
    std::string line;
    while (std::getline(*in_, line)) {
        std::vector<double> v;
        std::stringstream ss(line);
        std::string tok;
        while (std::getline(ss, tok, ',')) v.push_back(std::strtod(tok.c_str(), nullptr));
        if (v.size() < 8) continue;
        tow = v[0];
        acc = Eigen::Vector3d(v[2], v[3], v[4]);
        gyro = Eigen::Vector3d(v[5] * kDeg, v[6] * kDeg, v[7] * kDeg);
        return true;
    }
    return false;
}

}  // namespace libgnss::fgo_tc
