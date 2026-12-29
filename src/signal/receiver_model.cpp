#include <libgnss++/signal/receiver_model.hpp>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/signals.hpp>
#include <libgnss++/signal/gps_l1ca.hpp>
#include <libgnss++/signal/l1_satellites.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <map>
#include <random>
#include <stdexcept>
#include <string>

namespace libgnss {
namespace signal {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kEpochS = 1e-3;
constexpr int kSegmentMs = 20;  // delays and paths in between are interpolated
constexpr int kLockWindow = 100;
constexpr int kSettleExtraMs = 100;
constexpr double kC = constants::SPEED_OF_LIGHT;

struct BandSignal {
    SignalType type = SignalType::GPS_L1CA;
    const char* code = "1C";
    double frequency_hz = 0.0;
    double chip_m = 0.0;
    bool boc = false;
    double power_db = 0.0;
    double spacing = 0.5;  ///< prompt to early, chips

    /// Correlation at `d` chips.
    double correlation(double d) const {
        d = std::abs(d);
        if (d >= 1.0) {
            return 0.0;
        }
        return !boc ? 1.0 - d : d < 0.5 ? 1.0 - 3.0 * d : d - 1.0;
    }
};

BandSignal describe(SignalType type) {
    BandSignal s;
    s.type = type;
    s.frequency_hz = signalFrequencyHz(type);
    double rate = kCaChipRateHz;
    switch (type) {
        case SignalType::GAL_E1:
        case SignalType::BDS_B1C:
            s.code = "1X";
            s.boc = true;
            s.spacing = 0.2;
            break;
        case SignalType::GPS_L2C:
        case SignalType::QZS_L2C:
            s.code = "2L";
            s.power_db = -3.0;
            break;
        case SignalType::GAL_E5B:
            s.code = "7Q";
            rate *= 10.0;
            break;
        case SignalType::BDS_B3I:
            s.code = "6I";
            s.power_db = -3.0;
            rate *= 10.0;
            break;
        case SignalType::BDS_B2A:
            s.code = "5P";
            rate *= 10.0;
            break;
        case SignalType::GPS_L5:
        case SignalType::QZS_L5:
        case SignalType::GAL_E5A:
            s.code = "5Q";
            rate *= 10.0;
            break;
        default:
            break;
    }
    s.chip_m = kC / rate;
    return s;
}

/// Normal numbers that are the same with every standard library.
class Gaussian {
public:
    Gaussian(std::uint32_t seed, int prn, int band) {
        std::seed_seq seq{seed, static_cast<std::uint32_t>(prn), static_cast<std::uint32_t>(band)};
        rng_.seed(seq);
    }
    double uniform() { return (static_cast<double>(rng_()) + 0.5) / 4294967296.0; }
    std::complex<double> pair() {
        const double r = std::sqrt(-2.0 * std::log(uniform()));
        const double a = kTwoPi * uniform();
        return {r * std::cos(a), r * std::sin(a)};
    }

private:
    std::mt19937 rng_;
};

/// The paths of one satellite over a segment, their lengths linear in time.
struct SegmentPath {
    double excess_m = 0.0;
    double rate_m = 0.0;  ///< per millisecond
    double gain = 1.0;
    double phase_cycles = 0.0;
};

struct Segment {
    SignalSimulator::Propagation from;
    double phase_delay_step_s = 0.0;  ///< per millisecond, without the ionosphere
    double iono_step_s = 0.0;
    std::vector<SegmentPath> paths;
};

/// The echo of `later` (or an earlier moment) that is `path` moved on by at
/// most `reach_m`.
const SignalSimulator::Path* match(const std::vector<SignalSimulator::Path>& others,
                                   const SignalSimulator::Path& path, double reach_m) {
    const SignalSimulator::Path* best = nullptr;
    for (const auto& other : others) {
        const double d = std::abs(other.excess_m - path.excess_m);
        if (other.excess_m > 0.0 && d <= reach_m &&
            (best == nullptr || d < std::abs(best->excess_m - path.excess_m))) {
            best = &other;
        }
    }
    return best;
}

std::vector<Segment> makeSegments(const SignalSimulator& sim, std::size_t channel, int total_ms) {
    std::vector<Segment> out;
    const int count = (total_ms + kSegmentMs - 1) / kSegmentMs;
    std::vector<SignalSimulator::Propagation> at;
    for (int k = 0; k <= count; ++k) {
        at.push_back(sim.propagation(channel, k * kSegmentMs * kEpochS));
    }
    for (int k = 0; k < count; ++k) {
        const std::size_t i = static_cast<std::size_t>(k);
        Segment s;
        s.from = at[i];
        s.phase_delay_step_s = (at[i + 1].delay_s - at[i].delay_s) / kSegmentMs;
        s.iono_step_s = (at[i + 1].iono_s - at[i].iono_s) / kSegmentMs;
        const auto moved = [&sim](int a, int b) {
            return (sim.receiverPosition(b * kSegmentMs * kEpochS) -
                    sim.receiverPosition(a * kSegmentMs * kEpochS)).norm();
        };
        for (const auto& path : at[i].paths) {
            SegmentPath p{path.excess_m, 0.0, path.gain, path.phase_cycles};
            if (path.excess_m > 0.0) {
                // Neither the direct nor the reflected ray changes faster than
                // the antenna moves.
                if (const auto* next = match(at[i + 1].paths, path, 2.0 * moved(k, k + 1) + 1e-3)) {
                    p.rate_m = (next->excess_m - path.excess_m) / kSegmentMs;
                } else if (k > 0) {
                    if (const auto* last = match(at[i - 1].paths, path, 2.0 * moved(k - 1, k) + 1e-3)) {
                        p.rate_m = (path.excess_m - last->excess_m) / kSegmentMs;
                    }
                }
            }
            s.paths.push_back(p);
        }
        out.push_back(std::move(s));
    }
    return out;
}

/// One satellite in one band. Code and carrier are kept relative to the
/// direct signal: `code_m` the replica's pseudorange over the true one,
/// `phase` its phase ahead of the received one's.
struct Tracker {
    BandSignal signal;
    Gaussian noise;
    double amplitude = 0.0;  ///< of the prompt in 1 ms for gain 1, noise 1 per component
    std::array<std::array<double, 3>, 3> mix{};  ///< correlated noise of E, P, L

    bool on = false;
    int started_ms = 0;
    double code_m = 0.0;
    double phase = 0.0;
    double doppler_hz = 0.0;  ///< of the replica
    double basis_hz = 0.0;
    double integrator = 0.0;
    double code_push_m = 0.0;  ///< code correction of the next millisecond
    std::complex<double> previous{0.0, 0.0};
    int weak_windows = 0;
    std::array<std::complex<double>, 200> prompts{};
    std::array<int, 20> clean_sign{};
    std::array<double, 21> nco{};  ///< carrier phase of the last milliseconds
    double nco_cycles = 0.0;
    int integer = 0;
    bool carrier_was_lost = false;
    std::vector<std::pair<int, Observation>> pending;  ///< of this stretch: ms, observation
    std::vector<std::pair<int, Observation>> done;

    Tracker(const BandSignal& s, std::uint32_t seed, int prn, int band) : signal(s), noise(seed, prn, band) {
        const double r[3] = {1.0, s.correlation(s.spacing), s.correlation(2.0 * s.spacing)};
        for (int i = 0; i < 3; ++i) {  // Cholesky
            for (int j = 0; j <= i; ++j) {
                double sum = r[i - j];
                for (int k = 0; k < j; ++k) {
                    sum -= mix[static_cast<std::size_t>(i)][static_cast<std::size_t>(k)] *
                           mix[static_cast<std::size_t>(j)][static_cast<std::size_t>(k)];
                }
                mix[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] =
                    i == j ? std::sqrt(std::max(sum, 0.0))
                           : sum / mix[static_cast<std::size_t>(j)][static_cast<std::size_t>(j)];
            }
        }
    }

    double wavelength() const { return kC / signal.frequency_hz; }

    void start(int ms, double code, double doppler) {
        on = true;
        started_ms = ms;
        code_m = code;
        doppler_hz = basis_hz = doppler;
        phase = noise.uniform();
        nco_cycles = 0.0;
        integrator = code_push_m = 0.0;
        previous = 0.0;
        weak_windows = 0;
        integer = static_cast<int>(noise.uniform() * 200000.0) - 100000;
        carrier_was_lost = true;
    }
};

double cn0Of(const Tracker& t, int newest, int count) {
    double sum_i = 0.0;
    double sum_q2 = 0.0;
    for (int k = 0; k < count; ++k) {
        const auto& p = t.prompts[static_cast<std::size_t>((newest - k + 200) % 200)];
        sum_i += std::abs(p.real());
        sum_q2 += p.imag() * p.imag();
    }
    const double noise = sum_q2 / count;
    return noise > 0.0 ? 10.0 * std::log10(sum_i * sum_i / count / count / noise / (2.0 * kEpochS)) : 0.0;
}

}  // namespace

std::optional<SignalType> bandSignal(const SatelliteId& sat, ReceiverBand band) {
    // Block IIR: neither. Block IIR-M: L2C. The rest are IIF and III.
    static constexpr int kIir[] = {2, 13, 16, 19, 20, 22};
    static constexpr int kIirm[] = {5, 7, 12, 15, 17, 29, 31};
    const auto in = [&sat](const auto& list) {
        return std::find(std::begin(list), std::end(list), static_cast<int>(sat.prn)) != std::end(list);
    };
    switch (sat.system) {
        case GNSSSystem::GPS:
            if (band == ReceiverBand::L1) {
                return SignalType::GPS_L1CA;
            }
            if (in(kIir) || (band == ReceiverBand::L5 && in(kIirm))) {
                return std::nullopt;
            }
            return band == ReceiverBand::L2 ? SignalType::GPS_L2C : SignalType::GPS_L5;
        case GNSSSystem::QZSS:
            return band == ReceiverBand::L1   ? SignalType::QZS_L1CA
                   : band == ReceiverBand::L2 ? SignalType::QZS_L2C
                                              : SignalType::QZS_L5;
        case GNSSSystem::Galileo:
            return band == ReceiverBand::L1   ? SignalType::GAL_E1
                   : band == ReceiverBand::L2 ? SignalType::GAL_E5B
                                              : SignalType::GAL_E5A;
        case GNSSSystem::BeiDou:
            return band == ReceiverBand::L1   ? SignalType::BDS_B1C
                   : band == ReceiverBand::L2 ? SignalType::BDS_B3I
                                              : SignalType::BDS_B2A;
        default:
            return std::nullopt;
    }
}

std::vector<ObservationData> modelReceiver(const SignalSimulator& sim, const ReceiverModelConfig& config) {
    return std::move(modelReceiverRuns(sim, config, 1).front());
}

std::vector<std::vector<ObservationData>> modelReceiverRuns(const SignalSimulator& sim,
                                                            const ReceiverModelConfig& config, int runs) {
    const SignalSimulatorConfig& sc = sim.config();
    if (sc.spoofer.enabled || sc.jammer.kind != JammerKind::None) {
        throw std::invalid_argument("receiver model: no spoofer and no jammer; generate and receive the I/Q");
    }
    const int interval_ms = static_cast<int>(std::lround(config.interval_s / kEpochS));
    if (interval_ms < 1 || std::abs(interval_ms * kEpochS - config.interval_s) > 1e-9) {
        throw std::invalid_argument("receiver model: the interval must be whole milliseconds");
    }
    const int total_ms = static_cast<int>(std::floor(sc.duration_s / kEpochS + 1e-6));
    const int fll_ms = static_cast<int>(std::lround(config.fll_pull_in_s / kEpochS));
    const int settle_ms = fll_ms + kSettleExtraMs;
    const int search_ms = std::max(100, static_cast<int>(std::lround(config.reacquire_interval_s / kEpochS)));
    const double wn = config.pll_bandwidth_hz * 8.0 * 0.7 / (4.0 * 0.7 * 0.7 + 1.0);
    const double k1 = (2.0 * 0.7 / wn) / (0.25 / (wn * wn));
    const double k2 = kEpochS / (0.25 / (wn * wn));

    if (runs < 1) {
        throw std::invalid_argument("receiver model: at least one run");
    }
    std::vector<std::map<int, std::vector<Observation>>> epochs(static_cast<std::size_t>(runs));
    for (std::size_t c = 0; c < sim.channelCount(); ++c) {
        const std::vector<Segment> segments = makeSegments(sim, c, total_ms);
        const int prn = segments.empty() ? 0 : segments.front().from.prn;
        const SatelliteId sat = l1Satellite(prn);
        // The runs differ in their noise only, and share the paths.
        for (int run = 0; run < runs; ++run) {
            std::vector<Tracker> trackers;
            for (const ReceiverBand band : {ReceiverBand::L1, ReceiverBand::L2, ReceiverBand::L5}) {
                const bool wanted = band == ReceiverBand::L1 ||
                                    std::find(config.bands.begin(), config.bands.end(), band) != config.bands.end();
                const auto type = bandSignal(sat, band);
                if (wanted && type) {
                    Tracker t(describe(*type), sc.noise_seed + static_cast<std::uint32_t>(run), prn, static_cast<int>(band));
                    t.amplitude = std::sqrt(
                        2.0 * kEpochS * std::pow(10.0, (segments.front().from.cn0_dbhz + t.signal.power_db -
                                                        config.implementation_loss_db) / 10.0));
                    trackers.push_back(std::move(t));
                }
            }

            const auto finish = [&](Tracker& t, int end_ms) {
                // The half cycle of L1 C/A needs a subframe start and its first two
                // words; the shortest stretches are taken for false peaks.
                bool resolved = true;
                if (t.signal.type == SignalType::GPS_L1CA || t.signal.type == SignalType::QZS_L1CA) {
                    const double tow0 = sc.start.tow - segments.front().from.delay_s;  // sent
                    const double edge = std::ceil((tow0 + (t.started_ms + settle_ms) * kEpochS) /
                                                  kLnavSubframePeriodS) * kLnavSubframePeriodS;
                    resolved = edge + 60 * kLnavBitPeriodS <= tow0 + end_ms * kEpochS;
                }
                for (auto& [ms, obs] : t.pending) {
                    if (ms >= end_ms || end_ms - t.started_ms < settle_ms + kLockWindow) {
                        continue;
                    }
                    obs.has_carrier_phase = obs.has_carrier_phase && resolved;
                    t.done.emplace_back(ms, std::move(obs));
                }
                t.pending.clear();
                t.on = false;
            };

            for (int ms = 0; ms < total_ms; ++ms) {
                const Segment& seg = segments[static_cast<std::size_t>(ms / kSegmentMs)];
                const int in = ms % kSegmentMs;
                for (std::size_t b = 0; b < trackers.size(); ++b) {
                    Tracker& t = trackers[b];
                    const double f = t.signal.frequency_hz;
                    const double iono_scale = std::pow(constants::GPS_L1_FREQ / f, 2.0);
                    const double true_doppler =
                        -f * (seg.phase_delay_step_s - iono_scale * seg.iono_step_s) / kEpochS;
                    std::array<double, 8> excess{};
                    std::array<std::complex<double>, 8> weight{};
                    const std::size_t n = std::min<std::size_t>(seg.paths.size(), excess.size());
                    for (std::size_t i = 0; i < n; ++i) {
                        const SegmentPath& p = seg.paths[i];
                        excess[i] = p.excess_m + p.rate_m * in;
                        const double cycles = p.phase_cycles - excess[i] / t.wavelength();
                        weight[i] = std::polar(p.gain, kTwoPi * (cycles - std::floor(cycles)));
                    }
                    const auto correlate = [&](double at_m) {
                        std::complex<double> sum(0.0, 0.0);
                        for (std::size_t i = 0; i < n; ++i) {
                            sum += weight[i] * t.signal.correlation((excess[i] - at_m) / t.signal.chip_m);
                        }
                        return sum;
                    };

                    if (!t.on) {
                        if (b == 0) {
                            // The search: the highest peak, with some error in code
                            // and Doppler.
                            if (ms % search_ms != 0) {
                                continue;
                            }
                            double best = 0.0;
                            double at = 0.0;
                            for (std::size_t i = 0; i < n; ++i) {
                                const double power = std::norm(correlate(excess[i]));
                                if (power > best) {
                                    best = power;
                                    at = excess[i];
                                }
                            }
                            const double cn0 =
                                best > 0.0 ? 10.0 * std::log10(best * t.amplitude * t.amplitude / (2.0 * kEpochS)) : 0.0;
                            if (cn0 < config.acquisition_threshold_dbhz) {
                                continue;
                            }
                            t.start(ms, at + (t.noise.uniform() - 0.5) * 0.1 * t.signal.chip_m,
                                    true_doppler + (t.noise.uniform() - 0.5) * 100.0);
                        } else {
                            // The other bands start from L1 in lock.
                            const Tracker& l1 = trackers.front();
                            if (!l1.on || ms - l1.started_ms < settle_ms || (ms - l1.started_ms) % kLockWindow != 0) {
                                continue;
                            }
                            const double ratio = f / l1.signal.frequency_hz;
                            t.start(ms, l1.code_m, l1.doppler_hz * ratio);
                        }
                    }

                    // Correlators.
                    const std::complex<double> replica = std::polar(1.0, -kTwoPi * (t.phase - std::floor(t.phase)));
                    const double s = t.signal.spacing * t.signal.chip_m;
                    const std::complex<double> clean = correlate(t.code_m) * replica;
                    std::complex<double> e = t.amplitude * correlate(t.code_m - s) * replica;
                    std::complex<double> p = t.amplitude * clean;
                    std::complex<double> l = t.amplitude * correlate(t.code_m + s) * replica;
                    if (sc.add_noise) {
                        const std::complex<double> w[3] = {t.noise.pair(), t.noise.pair(), t.noise.pair()};
                        e += t.mix[0][0] * w[0];
                        p += t.mix[1][0] * w[0] + t.mix[1][1] * w[1];
                        l += t.mix[2][0] * w[0] + t.mix[2][1] * w[1] + t.mix[2][2] * w[2];
                    }
                    const int age = ms - t.started_ms;
                    t.prompts[static_cast<std::size_t>(ms % 200)] = p;
                    t.clean_sign[static_cast<std::size_t>(ms % 20)] = clean.real() < 0.0 ? -1 : 1;
                    t.nco[static_cast<std::size_t>(ms % 21)] = t.nco_cycles;

                    if (age >= settle_ms && ms % interval_ms == 0) {
                        double locked = 0.0;
                        double power = 0.0;
                        int sign = 0;
                        for (int k = 0; k < 20; ++k) {
                            const auto& q = t.prompts[static_cast<std::size_t>((ms - k + 200) % 200)];
                            locked += q.real() * q.real() - q.imag() * q.imag();
                            power += std::norm(q);
                            sign += t.clean_sign[static_cast<std::size_t>(k)];
                        }
                        const double iono = iono_scale * (seg.from.iono_s + seg.iono_step_s * in);
                        const double delay = seg.from.delay_s + seg.phase_delay_step_s * in +
                                             iono_scale * seg.from.group_delay_s;
                        Observation obs(sat, t.signal.type);
                        obs.pseudorange = kC * (delay + iono) + t.code_m;
                        obs.has_pseudorange = true;
                        obs.pseudorange_observation_type = std::string("C") + t.signal.code;
                        const bool phase_ok = locked >= config.min_phase_lock * power;
                        if (phase_ok && t.carrier_was_lost && !t.pending.empty()) {
                            t.integer = static_cast<int>(t.noise.uniform() * 200000.0) - 100000;
                        }
                        obs.carrier_phase = f * (delay - iono) - t.phase + (sign < 0 ? 0.5 : 0.0) + t.integer;
                        obs.has_carrier_phase = phase_ok;
                        obs.carrier_phase_observation_type = std::string("L") + t.signal.code;
                        obs.doppler = (t.nco_cycles - t.nco[static_cast<std::size_t>((ms + 1) % 21)]) / (20.0 * kEpochS);
                        obs.has_doppler = true;
                        obs.snr = cn0Of(t, ms % 200, std::min(200, age - settle_ms + kLockWindow));
                        obs.loss_of_lock = t.carrier_was_lost && phase_ok && !(t.done.empty() && t.pending.empty());
                        obs.lli = obs.loss_of_lock ? 1 : 0;
                        obs.valid = true;
                        t.carrier_was_lost = !phase_ok;
                        t.pending.emplace_back(ms, std::move(obs));
                    }

                    if (age >= settle_ms + kLockWindow && (age - settle_ms) % kLockWindow == 0) {
                        t.weak_windows = cn0Of(t, ms % 200, kLockWindow) < config.lock_threshold_dbhz ? t.weak_windows + 1 : 0;
                        if (t.weak_windows == 2) {
                            finish(t, ms - 3 * kLockWindow);
                            continue;
                        }
                    }

                    // Loops.
                    if (age < fll_ms) {
                        const double cross = t.previous.real() * p.imag() - t.previous.imag() * p.real();
                        const double dot = t.previous.real() * p.real() + t.previous.imag() * p.imag();
                        double next = t.doppler_hz;
                        if (dot != 0.0) {
                            next += (age < fll_ms / 4 ? 0.2 : 0.05) * std::atan(cross / dot) / (kTwoPi * kEpochS);
                        }
                        t.previous = p;
                        t.phase += (t.doppler_hz - true_doppler) * kEpochS;
                        t.nco_cycles += t.doppler_hz * kEpochS;
                        t.code_m -= t.wavelength() * (t.doppler_hz - true_doppler) * kEpochS;
                        t.doppler_hz = t.basis_hz = next;
                    } else {
                        const double error = p.real() != 0.0 ? std::atan(p.imag() / p.real()) / kTwoPi : 0.0;
                        t.phase += (t.doppler_hz - true_doppler) * kEpochS;
                        t.nco_cycles += t.doppler_hz * kEpochS;
                        t.code_m -= t.wavelength() * (t.doppler_hz - true_doppler) * kEpochS;
                        t.integrator += k2 * error;
                        t.doppler_hz = t.basis_hz + k1 * error + t.integrator;
                    }
                    const double ea = std::abs(e);
                    const double la = std::abs(l);
                    const double slope = t.signal.boc ? (1.0 - 3.0 * t.signal.spacing) / 3.0 : 1.0 - t.signal.spacing;
                    const double bandwidth = age < fll_ms ? config.dll_pull_in_bandwidth_hz : config.dll_bandwidth_hz;
                    t.code_push_m = ea + la > 0.0
                                        ? 4.0 * bandwidth * (ea - la) / (ea + la) * slope * t.signal.chip_m * kEpochS
                                        : 0.0;
                    t.code_m -= t.code_push_m;
                }
            }
            for (Tracker& t : trackers) {
                if (t.on) {
                    finish(t, total_ms);
                }
                for (auto& [ms, obs] : t.done) {
                    epochs[static_cast<std::size_t>(run)][ms].push_back(std::move(obs));
                }
            }
        }
    }

    std::vector<std::vector<ObservationData>> out;
    for (const auto& run : epochs) {
        out.emplace_back();
        for (const auto& [ms, observations] : run) {
            ObservationData epoch(sc.start + ms * kEpochS);
            for (const auto& obs : observations) {
                epoch.addObservation(obs);
            }
            out.back().push_back(std::move(epoch));
        }
    }
    return out;
}

}  // namespace signal
}  // namespace libgnss
