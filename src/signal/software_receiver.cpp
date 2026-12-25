#include <libgnss++/signal/software_receiver.hpp>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/signal/gps_l1ca.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace libgnss {
namespace signal {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kCodeEpochS = kCaCodePeriodS;

struct LoopFilter {
    double k1 = 0.0;  // proportional
    double k2 = 0.0;  // integral, per update
    double integrator = 0.0;

    // Second-order (PI) loop filter; gains as in Borre et al., SoftGNSS
    // calcLoopCoef. The integrator is kept apart so the bandwidth can change
    // without a jump in the output.
    LoopFilter(double bandwidth_hz, double zeta, double gain, double pdi) { setBandwidth(bandwidth_hz, zeta, gain, pdi); }
    void setBandwidth(double bandwidth_hz, double zeta, double gain, double pdi) {
        const double wn = bandwidth_hz * 8.0 * zeta / (4.0 * zeta * zeta + 1.0);
        const double tau1 = gain / (wn * wn);
        const double tau2 = 2.0 * zeta / wn;
        k1 = tau2 / tau1;
        k2 = pdi / tau1;
    }
    double update(double error) {
        integrator += k2 * error;
        return k1 * error + integrator;
    }
};

int samplesPerCodePeriod(double fs) {
    return static_cast<int>(std::llround(fs * kCodeEpochS));
}

// Per code epoch: the carrier loop held its phase over the last 20 ms.
std::vector<bool> phaseLocked(const std::vector<TrackingEpoch>& ep, double threshold) {
    constexpr std::size_t kWindow = 20;
    std::vector<bool> locked(ep.size(), false);
    double difference = 0.0;
    double power = 0.0;
    for (std::size_t m = 0; m < ep.size(); ++m) {
        const auto add = [&](const TrackingEpoch& e, double sign) {
            const double i2 = static_cast<double>(e.prompt_i) * e.prompt_i;
            const double q2 = static_cast<double>(e.prompt_q) * e.prompt_q;
            difference += sign * (i2 - q2);
            power += sign * (i2 + q2);
        };
        add(ep[m], 1.0);
        if (m >= kWindow) {
            add(ep[m - kWindow], -1.0);
            locked[m] = difference >= threshold * power;
        }
    }
    return locked;
}

}  // namespace

SoftwareReceiver::SoftwareReceiver(const SoftwareReceiverConfig& config) : config_(config) {
    if (config_.sample_rate_hz < 2.0 * kCaChipRateHz) {
        throw std::invalid_argument("software receiver: sample rate must be at least 2.046 MHz");
    }
}

AcquisitionResult SoftwareReceiver::acquire(const std::vector<std::complex<float>>& samples,
                                            int prn) const {
    return acquire(samples, std::vector<int>{prn}).front();
}

std::vector<AcquisitionResult> SoftwareReceiver::acquire(
    const std::vector<std::complex<float>>& samples, const std::vector<int>& prns) const {
    std::vector<AcquisitionResult> results(prns.size());
    for (std::size_t i = 0; i < prns.size(); ++i) {
        results[i].prn = prns[i];
    }
    const double fs = config_.sample_rate_hz;
    const int n = samplesPerCodePeriod(fs);
    if (!isPowerOfTwo(static_cast<std::size_t>(n))) {
        throw std::invalid_argument(
            "software receiver: samples per millisecond must be a power of two (e.g. 2.048, "
            "4.096 MHz)");
    }
    const int periods = std::max(1, config_.acquisition_ms);
    if (prns.empty() ||
        samples.size() < static_cast<std::size_t>(n) * static_cast<std::size_t>(periods)) {
        return results;
    }
    const std::size_t un = static_cast<std::size_t>(n);

    // Conjugated spectra of the sampled codes.
    std::vector<std::vector<std::complex<float>>> code_fft(prns.size());
    for (std::size_t i = 0; i < prns.size(); ++i) {
        const auto& code = caCode(prns[i]);
        auto& cf = code_fft[i];
        cf.resize(un);
        for (int k = 0; k < n; ++k) {
            const int chip = static_cast<int>(std::floor(k * kCaChipRateHz / fs)) % kCaCodeLength;
            cf[static_cast<std::size_t>(k)] = {static_cast<float>(code[static_cast<std::size_t>(chip)]), 0.0f};
        }
        fft(cf, false);
        for (auto& c : cf) {
            c = std::conj(c);
        }
    }

    const int bins = static_cast<int>(std::floor(config_.doppler_search_hz / config_.doppler_step_hz));
    std::vector<std::vector<float>> power(prns.size(), std::vector<float>(un));
    std::vector<std::vector<float>> best_power(prns.size());
    // Highest power of each code phase over the Doppler bins, and its bin.
    std::vector<std::vector<float>> max_power(prns.size(), std::vector<float>(un, 0.0f));
    std::vector<std::vector<int>> max_bin(prns.size(), std::vector<int>(un, 0));
    std::vector<float> best(prns.size(), -1.0f);
    std::vector<int> best_shift(prns.size(), 0);
    std::vector<std::complex<float>> spectrum(un);
    std::vector<std::complex<float>> corr(un);
    for (int b = -bins; b <= bins; ++b) {
        const double doppler = b * config_.doppler_step_hz;
        const double f = config_.if_hz + doppler;
        for (auto& p : power) {
            std::fill(p.begin(), p.end(), 0.0f);
        }
        for (int m = 0; m < periods; ++m) {
            // Carrier wipe-off and forward FFT, shared by every PRN.
            const std::size_t offset = static_cast<std::size_t>(m) * un;
            const double ph0 = kTwoPi * f * static_cast<double>(offset) / fs;
            const double dph = kTwoPi * f / fs;
            std::complex<double> rot(std::cos(-ph0), std::sin(-ph0));
            const std::complex<double> step(std::cos(-dph), std::sin(-dph));
            for (std::size_t k = 0; k < un; ++k) {
                const std::complex<double> v = std::complex<double>(samples[offset + k]) * rot;
                spectrum[k] = {static_cast<float>(v.real()), static_cast<float>(v.imag())};
                rot *= step;
            }
            fft(spectrum, false);
            for (std::size_t i = 0; i < prns.size(); ++i) {
                for (std::size_t k = 0; k < un; ++k) {
                    corr[k] = spectrum[k] * code_fft[i][k];
                }
                fft(corr, true);
                for (std::size_t k = 0; k < un; ++k) {
                    power[i][k] += std::norm(corr[k]);
                }
            }
        }
        for (std::size_t i = 0; i < prns.size(); ++i) {
            for (std::size_t k = 0; k < un; ++k) {
                if (power[i][k] > max_power[i][k]) {
                    max_power[i][k] = power[i][k];
                    max_bin[i][k] = b;
                }
            }
            const auto it = std::max_element(power[i].begin(), power[i].end());
            if (*it > best[i]) {
                best[i] = *it;
                best_shift[i] = static_cast<int>(it - power[i].begin());
                results[i].doppler_hz = doppler;
                best_power[i] = power[i];
            }
        }
    }

    const int exclude = static_cast<int>(std::ceil(fs / kCaChipRateHz)) + 1;
    for (std::size_t i = 0; i < prns.size(); ++i) {
        const auto& bp = best_power[i];
        const int shift = best_shift[i];
        // Second peak: same Doppler bin, more than one chip from the main peak.
        float second = 0.0f;
        double noise_sum = 0.0;
        int noise_count = 0;
        float other = 0.0f;
        int other_k = -1;
        for (int k = 0; k < n; ++k) {
            int d = std::abs(k - shift);
            d = std::min(d, n - d);
            if (d > exclude) {
                second = std::max(second, bp[static_cast<std::size_t>(k)]);
                noise_sum += bp[static_cast<std::size_t>(k)];
                ++noise_count;
                if (max_power[i][static_cast<std::size_t>(k)] > other) {
                    other = max_power[i][static_cast<std::size_t>(k)];
                    other_k = k;
                }
            }
        }
        results[i].peak_ratio = second > 0.0f ? best[i] / second : 0.0;
        // The noise floor: the mean away from the peak (a second signal in
        // the same bin raises it by under 1 / n of its power).
        const double noise = noise_count > 0 ? noise_sum / noise_count : 0.0;
        results[i].noise_floor = noise;
        if (noise > 0.0) {
            results[i].peak_to_noise = best[i] / noise;
            if (other_k >= 0) {
                results[i].second_peak_to_noise = other / noise;
                results[i].second_code_phase_samples = other_k;
                results[i].second_doppler_hz =
                    max_bin[i][static_cast<std::size_t>(other_k)] * config_.doppler_step_hz;
            }
            if (config_.keep_code_profile) {
                auto& profile = results[i].code_profile;
                profile.resize(un);
                for (std::size_t k = 0; k < un; ++k) {
                    profile[k] = static_cast<float>(max_power[i][k] / noise);
                }
            }
        }
        results[i].detected = results[i].peak_ratio >= config_.acquisition_threshold;
        // Refine the code phase between samples with a parabola through the peak.
        const float ym = bp[static_cast<std::size_t>((shift + n - 1) % n)];
        const float yp = bp[static_cast<std::size_t>((shift + 1) % n)];
        const float y0 = bp[static_cast<std::size_t>(shift)];
        const double denom = static_cast<double>(ym) - 2.0 * y0 + yp;
        const double delta = denom != 0.0 ? 0.5 * (ym - yp) / denom : 0.0;
        results[i].code_phase_samples = shift + std::clamp(delta, -0.5, 0.5);
    }
    return results;
}

ChannelResult SoftwareReceiver::track(const std::vector<std::complex<float>>& samples,
                                      const AcquisitionResult& acq) const {
    ChannelResult out;
    out.prn = acq.prn;
    out.acquisition = acq;
    if (!acq.detected) {
        return out;
    }
    const double fs = config_.sample_rate_hz;
    const double f_l1 = constants::GPS_L1_FREQ;
    const auto& code = caCode(acq.prn);
    const double spacing = config_.early_late_spacing_chips;

    // Carrier-aided first-order DLL (gain 4 Bn): wide while the FLL pulls
    // in, then the configured bandwidth.
    double dll_gain = 4.0 * config_.dll_pull_in_bandwidth_hz;
    LoopFilter pll(config_.pll_bandwidth_hz, 0.7, 0.25, kCodeEpochS);

    // Start on the first whole sample after the acquired code epoch.
    std::size_t block_start = static_cast<std::size_t>(std::ceil(acq.code_phase_samples));
    double rem_code = (static_cast<double>(block_start) - acq.code_phase_samples) *
                      kCaChipRateHz * (1.0 + acq.doppler_hz / f_l1) / fs;  // chips at block_start
    double carr_phase = 0.0;        // NCO phase (cycles) at block_start
    double carr_freq = config_.if_hz + acq.doppler_hz;
    double carr_basis = carr_freq;
    bool pll_on = false;
    double code_nco = 0.0;
    std::complex<double> prev_prompt(0.0, 0.0);
    const std::size_t fll_epochs =
        static_cast<std::size_t>(std::llround(config_.fll_pull_in_s / kCodeEpochS));

    while (true) {
        const double doppler = carr_freq - config_.if_hz;
        const double code_freq = kCaChipRateHz * (1.0 + doppler / f_l1) + code_nco;
        const double code_step = code_freq / fs;
        const std::size_t blk =
            static_cast<std::size_t>(std::ceil((kCaCodeLength - rem_code) / code_step));
        if (block_start + blk > samples.size()) {
            break;
        }

        TrackingEpoch ep;
        const double back = rem_code / code_step;  // samples since the code epoch
        ep.code_epoch_s = (static_cast<double>(block_start) - back) / fs;
        ep.carrier_cycles = carr_phase - carr_freq * back / fs;
        ep.carrier_hz = carr_freq;

        std::complex<double> e(0.0, 0.0);
        std::complex<double> p(0.0, 0.0);
        std::complex<double> l(0.0, 0.0);
        const double frac = carr_phase - std::floor(carr_phase);
        std::complex<double> rot(std::cos(-kTwoPi * frac), std::sin(-kTwoPi * frac));
        const std::complex<double> step(std::cos(-kTwoPi * carr_freq / fs),
                                        std::sin(-kTwoPi * carr_freq / fs));
        auto chip_at = [&code](double phase) {
            int idx = static_cast<int>(std::floor(phase));
            idx %= kCaCodeLength;
            if (idx < 0) {
                idx += kCaCodeLength;
            }
            return static_cast<double>(code[static_cast<std::size_t>(idx)]);
        };
        for (std::size_t i = 0; i < blk; ++i) {
            const std::complex<double> s = std::complex<double>(samples[block_start + i]) * rot;
            const double phase = rem_code + static_cast<double>(i) * code_step;
            e += s * chip_at(phase + spacing);
            p += s * chip_at(phase);
            l += s * chip_at(phase - spacing);
            rot *= step;
        }
        ep.prompt_i = static_cast<float>(p.real());
        ep.prompt_q = static_cast<float>(p.imag());
        out.epochs.push_back(ep);

        // Carrier loop.
        const std::size_t index = out.epochs.size();
        if (!pll_on) {
            if (index > 1) {
                const double cross = prev_prompt.real() * p.imag() - prev_prompt.imag() * p.real();
                const double dot = prev_prompt.real() * p.real() + prev_prompt.imag() * p.imag();
                if (dot != 0.0) {
                    const double fd = std::atan(cross / dot) / (kTwoPi * kCodeEpochS);
                    carr_freq += (index < fll_epochs / 4 ? 0.2 : 0.05) * fd;
                }
            }
            if (index >= fll_epochs) {
                pll_on = true;
                dll_gain = 4.0 * config_.dll_bandwidth_hz;
                carr_basis = carr_freq;
                pll.integrator = 0.0;
            }
        } else {
            const double err = p.real() != 0.0 ? std::atan(p.imag() / p.real()) / kTwoPi : 0.0;
            carr_freq = carr_basis + pll.update(err);
        }
        prev_prompt = p;

        // Code loop: normalised early-minus-late envelope, in chips.
        const double ea = std::abs(e);
        const double la = std::abs(l);
        const double code_err = (ea + la) > 0.0 ? (ea - la) / (ea + la) * (1.0 - spacing) : 0.0;
        code_nco = dll_gain * code_err;

        // Advance to the next code period.
        carr_phase += ep.carrier_hz * static_cast<double>(blk) / fs;
        rem_code += static_cast<double>(blk) * code_step - kCaCodeLength;
        block_start += blk;
    }
    synchronise(out);
    return out;
}

void SoftwareReceiver::synchronise(ChannelResult& ch) const {
    const std::size_t settle = static_cast<std::size_t>(
        std::llround((config_.fll_pull_in_s + 0.1) / kCodeEpochS));
    const auto& ep = ch.epochs;
    if (ep.size() < settle + 40) {
        return;
    }

    // C/N0 from prompt I (signal) and Q (noise) once the PLL holds.
    double sum_abs_i = 0.0;
    double sum_q2 = 0.0;
    for (std::size_t m = settle; m < ep.size(); ++m) {
        sum_abs_i += std::abs(ep[m].prompt_i);
        sum_q2 += static_cast<double>(ep[m].prompt_q) * ep[m].prompt_q;
    }
    const double count = static_cast<double>(ep.size() - settle);
    const double ps = std::pow(sum_abs_i / count, 2.0);
    const double pn = sum_q2 / count;
    ch.cn0_dbhz = pn > 0.0 ? 10.0 * std::log10(ps / pn / (2.0 * kCodeEpochS)) : 0.0;

    // Bit sync: the most frequent prompt sign change modulo 20 ms.
    // Noise while a satellite is out of view would flood the count.
    const std::vector<bool> locked = config_.min_phase_lock > 0.0
                                         ? phaseLocked(ep, config_.min_phase_lock)
                                         : std::vector<bool>(ep.size(), true);
    std::array<int, 20> hist{};
    for (std::size_t m = settle + 1; m < ep.size(); ++m) {
        if (locked[m] && (ep[m].prompt_i > 0.0f) != (ep[m - 1].prompt_i > 0.0f)) {
            ++hist[m % 20];
        }
    }
    const auto top = std::max_element(hist.begin(), hist.end());
    int total = 0;
    for (int h : hist) {
        total += h;
    }
    if (*top < 2 || *top * 2 < total) {
        return;
    }
    ch.bit_synced = true;
    std::size_t edge = settle + ((static_cast<std::size_t>(top - hist.begin()) + 20 - settle % 20) % 20);
    ch.bit_edge_ms = static_cast<int>(edge);

    ch.bits.clear();
    for (std::size_t m = edge; m + 20 <= ep.size(); m += 20) {
        double sum = 0.0;
        for (std::size_t k = 0; k < 20; ++k) {
            sum += ep[m + k].prompt_i;
        }
        ch.bits.push_back(sum >= 0.0 ? 1 : -1);
    }

    // Frame sync: TLM and HOW parity, decoded preamble, sane HOW.
    // Received bit value 1 <-> negative prompt (the simulator's mapping).
    const auto raw = [&ch](std::size_t j) -> uint8_t { return ch.bits[j] < 0 ? 1U : 0U; };
    for (std::size_t j = 2; j + 60 <= ch.bits.size(); ++j) {
        LnavWord tlm{};
        LnavWord how{};
        for (std::size_t i = 0; i < 30; ++i) {
            tlm[i] = raw(j + i);
            how[i] = raw(j + 30 + i);
        }
        std::array<uint8_t, 24> d{};
        if (!checkLnavWord(tlm, raw(j - 2), raw(j - 1), &d)) {
            continue;
        }
        int preamble = 0;
        for (int i = 0; i < 8; ++i) {
            preamble = (preamble << 1) | d[static_cast<std::size_t>(i)];
        }
        if (preamble != 0x8B) {
            continue;
        }
        std::array<uint8_t, 24> h{};
        if (!checkLnavWord(how, tlm[28], tlm[29], &h)) {
            continue;
        }
        uint32_t tow_count = 0;
        for (int i = 0; i < 17; ++i) {
            tow_count = (tow_count << 1) | h[static_cast<std::size_t>(i)];
        }
        const int subframe_id = (h[19] << 2) | (h[20] << 1) | h[21];
        if (tow_count == 0 || tow_count >= 100800 || subframe_id < 1 || subframe_id > 5 ||
            subframe_id != static_cast<int>((tow_count - 1) % 5) + 1) {
            continue;
        }
        ch.frame_synced = true;
        ch.subframe_start_ms = static_cast<int>(edge + 20 * j);
        double tow = static_cast<double>(tow_count) * kLnavSubframePeriodS - kLnavSubframePeriodS;
        if (tow < 0.0) {
            tow += 604800.0;
        }
        ch.subframe_start_tow = tow;
        // The previous word ends in D30* = 0, so a received 1 there means the
        // Costas loop locked half a cycle off.
        ch.inverted = raw(j - 1) == 1U;
        return;
    }
}

// Per code epoch: +1 / -1 (half a cycle off) in lock, 0 where the phase is not to be used.
std::vector<int8_t> SoftwareReceiver::polarity(const ChannelResult& ch) const {
    const auto& ep = ch.epochs;
    if (!(config_.min_phase_lock > 0.0)) {
        return std::vector<int8_t>(ep.size(), ch.inverted ? -1 : 1);
    }
    constexpr int kSubframeMs = 6000;
    std::vector<int8_t> out(ep.size(), 0);
    const std::vector<bool> locked = phaseLocked(ep, config_.min_phase_lock);
    const auto word = [&ep](std::size_t start) {
        LnavWord bits{};
        for (std::size_t b = 0; b < bits.size(); ++b) {
            double sum = 0.0;
            for (std::size_t k = 0; k < 20; ++k) {
                sum += ep[start + 20 * b + k].prompt_i;
            }
            bits[b] = sum < 0.0 ? 1 : 0;
        }
        return bits;
    };
    for (std::size_t a = 0; a < ep.size();) {
        if (!locked[a]) {
            ++a;
            continue;
        }
        std::size_t b = a;
        while (b < ep.size() && locked[b]) {
            ++b;
        }
        // The first subframe start with the word before it, TLM and HOW in lock.
        int8_t sign = 0;
        for (int s = ch.subframe_start_ms % kSubframeMs; sign == 0 && s + 1200 <= static_cast<int>(b);
             s += kSubframeMs) {
            if (s - 600 < static_cast<int>(a)) {
                continue;
            }
            const std::size_t at = static_cast<std::size_t>(s);
            const LnavWord before = word(at - 600);
            const LnavWord tlm = word(at);
            const LnavWord how = word(at + 600);
            std::array<uint8_t, 24> d{};
            if (!checkLnavWord(tlm, before[28], before[29], &d) || !checkLnavWord(how, tlm[28], tlm[29], &d)) {
                continue;
            }
            int count = 0;
            for (std::size_t i = 0; i < 17; ++i) {
                count = (count << 1) | d[i];
            }
            const double tow = ch.subframe_start_tow + (s - ch.subframe_start_ms) * 1e-3;
            if (static_cast<int>(std::lround(tow / kLnavSubframePeriodS)) + 1 == count) {
                sign = before[29] == 1 ? -1 : 1;  // that word ends in D30* = 0
            }
        }
        std::fill(out.begin() + static_cast<std::ptrdiff_t>(a), out.begin() + static_cast<std::ptrdiff_t>(b), sign);
        a = b;
    }
    return out;
}

std::vector<ChannelResult> SoftwareReceiver::process(
    const std::vector<std::complex<float>>& samples) const {
    std::vector<int> prns = config_.prns;
    if (prns.empty()) {
        for (int prn = 1; prn <= 32; ++prn) {
            prns.push_back(prn);
        }
    }
    std::vector<ChannelResult> results;
    for (const auto& acq : acquire(samples, prns)) {
        if (acq.detected) {
            results.push_back(track(samples, acq));
        }
    }
    return results;
}

std::vector<ObservationData> SoftwareReceiver::observations(
    const std::vector<ChannelResult>& channels, double capture_duration_s) const {
    struct Usable {
        const ChannelResult* ch;
        std::size_t first;  // first epoch with a settled loop
        std::vector<int8_t> polarity;
    };
    const std::size_t settle = static_cast<std::size_t>(
        std::llround((config_.fll_pull_in_s + 0.1) / kCodeEpochS));
    std::vector<Usable> usable;
    for (const auto& ch : channels) {
        if (ch.frame_synced && ch.epochs.size() > settle + 2) {
            usable.push_back({&ch, settle, polarity(ch)});
        }
    }
    std::vector<ObservationData> out;
    if (usable.empty()) {
        return out;
    }

    // Satellite (code) time of week at a code epoch.
    const auto sv_tow = [](const ChannelResult& ch, std::size_t m) {
        return ch.subframe_start_tow +
               (static_cast<double>(m) - ch.subframe_start_ms) * kCodeEpochS;
    };
    const auto sv_tow_at = [&sv_tow](const ChannelResult& ch, std::size_t first, double t,
                                     double* out_tow, std::size_t* out_m) {
        const auto& ep = ch.epochs;
        if (t < ep[first].code_epoch_s || t >= ep.back().code_epoch_s) {
            return false;
        }
        auto it = std::upper_bound(ep.begin() + static_cast<std::ptrdiff_t>(first), ep.end(), t,
                                   [](double v, const TrackingEpoch& e) { return v < e.code_epoch_s; });
        const std::size_t m = static_cast<std::size_t>(it - ep.begin()) - 1;
        const double frac = (t - ep[m].code_epoch_s) / (ep[m + 1].code_epoch_s - ep[m].code_epoch_s);
        *out_tow = sv_tow(ch, m) + frac * kCodeEpochS;
        *out_m = m;
        return true;
    };

    // Receiver clock: offset = receiver tow - seconds since the first sample.
    double offset = 0.0;
    if (config_.capture_start_tow) {
        offset = *config_.capture_start_tow;
    } else {
        double t_ref = 0.0;
        for (const auto& u : usable) {
            t_ref = std::max(t_ref, u.ch->epochs[u.first].code_epoch_s);
        }
        double latest = -std::numeric_limits<double>::infinity();
        for (const auto& u : usable) {
            double tow = 0.0;
            std::size_t m = 0;
            if (sv_tow_at(*u.ch, u.first, t_ref, &tow, &m)) {
                latest = std::max(latest, tow);
            }
        }
        offset = std::round((latest + 0.068 - t_ref) * 1000.0) / 1000.0;
    }

    const double interval = config_.observation_interval_s;
    const double first_rx = std::ceil((offset) / interval) * interval;
    const double last_rx = offset + capture_duration_s;
    std::vector<double> phase_offset(usable.size(), std::numeric_limits<double>::quiet_NaN());
    const double lambda = constants::SPEED_OF_LIGHT / constants::GPS_L1_FREQ;
    for (long long k = 0;; ++k) {
        const double rx = first_rx + static_cast<double>(k) * interval;
        if (rx > last_rx) {
            break;
        }
        const double t = rx - offset;
        double rx_tow = std::fmod(rx, 604800.0);
        ObservationData epoch(GNSSTime(config_.gps_week, rx_tow));
        for (std::size_t u = 0; u < usable.size(); ++u) {
            const ChannelResult& ch = *usable[u].ch;
            double tow = 0.0;
            std::size_t m = 0;
            if (!sv_tow_at(ch, usable[u].first, t, &tow, &m)) {
                continue;
            }
            const int8_t sign = usable[u].polarity[m];
            if (sign == 0) {
                continue;
            }
            double dt = rx_tow - tow;
            if (dt < -302400.0) {
                dt += 604800.0;
            }
            const TrackingEpoch& ep = ch.epochs[m];
            const double nco = ep.carrier_cycles + ep.carrier_hz * (t - ep.code_epoch_s);
            // Doppler: carrier phase rate over the last 20 ms (one data bit).
            double doppler = ep.carrier_hz - config_.if_hz;
            if (m >= usable[u].first + 20) {
                const TrackingEpoch& old = ch.epochs[m - 20];
                const double span = ep.code_epoch_s - old.code_epoch_s;
                doppler = (ep.carrier_cycles - old.carrier_cycles) / span - config_.if_hz;
            }
            double phase = config_.if_hz * t - nco + (sign < 0 ? 0.5 : 0.0);
            const double pr = dt * constants::SPEED_OF_LIGHT;
            if (std::isnan(phase_offset[u])) {
                phase_offset[u] = std::round(pr / lambda - phase);
            }
            phase += phase_offset[u];

            Observation obs(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(ch.prn)),
                            SignalType::GPS_L1CA);
            obs.pseudorange = pr;
            obs.has_pseudorange = true;
            obs.pseudorange_observation_type = "C1C";
            obs.carrier_phase = phase;
            obs.has_carrier_phase = true;
            obs.carrier_phase_observation_type = "L1C";
            obs.doppler = doppler;
            obs.has_doppler = true;
            obs.snr = ch.cn0_dbhz;
            obs.valid = true;
            epoch.addObservation(obs);
        }
        if (!epoch.observations.empty()) {
            out.push_back(epoch);
        }
    }
    return out;
}

std::vector<std::complex<float>> readIqFile(const std::string& path, int bits,
                                            std::size_t max_samples) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        throw std::runtime_error("cannot open I/Q file: " + path);
    }
    std::vector<std::complex<float>> out;
    if (bits == 8) {
        std::vector<int8_t> buf(1 << 16);
        while (in) {
            in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
            const std::size_t got = static_cast<std::size_t>(in.gcount()) / 2;
            for (std::size_t i = 0; i < got; ++i) {
                out.emplace_back(buf[2 * i], buf[2 * i + 1]);
            }
            if (max_samples && out.size() >= max_samples) {
                break;
            }
        }
    } else if (bits == 16) {
        std::vector<int16_t> buf(1 << 16);
        while (in) {
            in.read(reinterpret_cast<char*>(buf.data()),
                    static_cast<std::streamsize>(buf.size() * sizeof(int16_t)));
            const std::size_t got = static_cast<std::size_t>(in.gcount()) / 4;
            for (std::size_t i = 0; i < got; ++i) {
                out.emplace_back(buf[2 * i], buf[2 * i + 1]);
            }
            if (max_samples && out.size() >= max_samples) {
                break;
            }
        }
    } else {
        throw std::invalid_argument("readIqFile: bits must be 8 or 16");
    }
    if (max_samples && out.size() > max_samples) {
        out.resize(max_samples);
    }
    return out;
}

}  // namespace signal
}  // namespace libgnss
