#include <libgnss++/signal/software_receiver.hpp>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/signal/beidou_b1c.hpp>
#include <libgnss++/signal/galileo_e1.hpp>
#include <libgnss++/signal/gps_l1ca.hpp>
#include <libgnss++/signal/l1_satellites.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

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

/// Tracking epochs until the loops have settled.
std::size_t settledEpochs(const SoftwareReceiverConfig& config) {
    return static_cast<std::size_t>(std::llround((config.fll_pull_in_s + 0.1) / kCodeEpochS));
}

constexpr double kReacquireSearchHz = 750.0;
constexpr std::size_t kLockWindow = 100;  // epochs of a lock check

/// C/N0 (dB-Hz) from prompt I (signal) and Q (noise) of epochs [first, last).
double promptCn0(const std::vector<TrackingEpoch>& ep, std::size_t first, std::size_t last) {
    double sum_abs_i = 0.0;
    double sum_q2 = 0.0;
    for (std::size_t m = first; m < last; ++m) {
        sum_abs_i += std::abs(ep[m].prompt_i);
        sum_q2 += static_cast<double>(ep[m].prompt_q) * ep[m].prompt_q;
    }
    const double count = static_cast<double>(last - first);
    const double ps = std::pow(sum_abs_i / count, 2.0);
    const double pn = sum_q2 / count;
    return pn > 0.0 ? 10.0 * std::log10(ps / pn / (2.0 * kCodeEpochS)) : 0.0;
}

/// Peak ratio, noise floor, second peak and the code phase between samples of
/// an acquisition: `bp` is the power of the best Doppler bin over the code
/// phase, max_power / max_bin the highest over all bins and its bin.
void assessPeak(const SoftwareReceiverConfig& config, const std::vector<float>& bp,
                const std::vector<float>& max_power, const std::vector<int>& max_bin, int shift,
                double centre_hz, double step_hz, AcquisitionResult& result) {
    const int n = static_cast<int>(bp.size());
    const float peak = bp[static_cast<std::size_t>(shift)];
    const int exclude = static_cast<int>(std::ceil(config.sample_rate_hz / kCaChipRateHz)) + 1;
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
            if (max_power[static_cast<std::size_t>(k)] > other) {
                other = max_power[static_cast<std::size_t>(k)];
                other_k = k;
            }
        }
    }
    result.peak_ratio = second > 0.0f ? peak / second : 0.0;
    // The noise floor: the mean away from the peak (a second signal in
    // the same bin raises it by under 1 / n of its power).
    const double noise = noise_count > 0 ? noise_sum / noise_count : 0.0;
    result.noise_floor = noise;
    if (noise > 0.0) {
        result.peak_to_noise = peak / noise;
        if (other_k >= 0) {
            result.second_peak_to_noise = other / noise;
            result.second_code_phase_samples = other_k;
            result.second_doppler_hz =
                centre_hz +
                max_bin[static_cast<std::size_t>(other_k)] * step_hz;
        }
        if (config.keep_code_profile) {
            auto& profile = result.code_profile;
            profile.resize(bp.size());
            for (std::size_t k = 0; k < bp.size(); ++k) {
                profile[k] = static_cast<float>(max_power[k] / noise);
            }
        }
    }
    result.detected = result.peak_ratio >= config.acquisition_threshold;
    // Refine the code phase between samples with a parabola through the peak.
    const float ym = bp[static_cast<std::size_t>((shift + n - 1) % n)];
    const float yp = bp[static_cast<std::size_t>((shift + 1) % n)];
    const float y0 = bp[static_cast<std::size_t>(shift)];
    const double denom = static_cast<double>(ym) - 2.0 * y0 + yp;
    const double delta = denom != 0.0 ? 0.5 * (ym - yp) / denom : 0.0;
    result.code_phase_samples = shift + std::clamp(delta, -0.5, 0.5);
}

/// A signal of a data and a pilot component on BOC(1,1) sub-carriers.
struct BocSignal {
    const int8_t* data_code = nullptr;  ///< null: not such a signal (C/A)
    const int8_t* pilot_code = nullptr;
    int code_length = kCaCodeLength;
    /// The data component turned by this is in phase with the pilot, or against
    /// it, and has the weight that gives the best sum.
    std::complex<double> align{1.0, 0.0};

    std::size_t codePeriodMs() const { return static_cast<std::size_t>(code_length / kCaCodeLength); }
};

BocSignal bocSignal(int prn) {
    BocSignal s;
    if (isGalileoPrn(prn)) {
        const int svid = l1Satellite(prn).prn;
        s.data_code = e1bCode(svid).data();
        s.pilot_code = e1cCode(svid).data();
        s.code_length = kE1CodeLength;
    } else if (isBeidouPrn(prn)) {
        const int number = l1Satellite(prn).prn;
        s.data_code = b1cDataCode(number).data();
        s.pilot_code = b1cPilotCode(number).data();
        s.code_length = kB1cCodeLength;
        s.align = {0.0, std::sqrt(11.0 / 29.0)};
    }
    return s;
}

/// Samples of B1C that a search uses, in ms: hops of a code period, and 16 ms
/// for the last one. With 8 of them the search is about as sensitive as for C/A.
constexpr int kB1cFftMs = 16;
constexpr int kB1cReplicaMs = 6;
std::size_t b1cSearchPeriods(const SoftwareReceiverConfig& config) {
    return static_cast<std::size_t>(std::max(1, config.acquisition_ms * 2 / 5));
}

/// Circular correlation by FFT. The spectra stay in bit-reversed order, which
/// a product of two does not mind. Real and imaginary parts are apart and the
/// twiddles of each stage in a row, so that the compiler can vectorise it.
class Correlator {
public:
    struct Buffer {
        explicit Buffer(std::size_t n = 0) : re(n), im(n) {}
        std::vector<float> re;
        std::vector<float> im;
    };

    explicit Correlator(std::size_t n) : cos_(n), sin_(n) {
        for (std::size_t half = 1; half < n; half *= 2) {
            for (std::size_t k = 0; k < half; ++k) {
                const double angle = kPi * static_cast<double>(k) / static_cast<double>(half);
                cos_[half + k] = static_cast<float>(std::cos(angle));
                sin_[half + k] = static_cast<float>(std::sin(angle));
            }
        }
    }

    void forward(Buffer& x) const {
        const std::size_t n = x.re.size();
        std::size_t half = n / 2;
        for (; half > 1; half /= 4) {
            const std::size_t quarter = half / 2;
            for (std::size_t i = 0; i < n; i += 2 * half) {
                forwardPair(&x.re[i], &x.im[i], quarter);
            }
        }
        for (std::size_t i = 0; half == 1 && i < n; i += 2) {
            const float dr = x.re[i] - x.re[i + 1];
            const float di = x.im[i] - x.im[i + 1];
            x.re[i] += x.re[i + 1];
            x.im[i] += x.im[i + 1];
            x.re[i + 1] = dr;
            x.im[i + 1] = di;
        }
    }

    /// out = the inverse transform (times n) of spectrum * conj(code).
    void correlate(const Buffer& spectrum, const Buffer& code, Buffer& out) const {
        const std::size_t n = out.re.size();
        for (std::size_t k = 0; k < n; ++k) {
            out.re[k] = spectrum.re[k] * code.re[k] + spectrum.im[k] * code.im[k];
            out.im[k] = spectrum.im[k] * code.re[k] - spectrum.re[k] * code.im[k];
        }
        std::size_t half = 1;
        for (; 2 * half < n; half *= 4) {
            for (std::size_t i = 0; i < n; i += 4 * half) {
                inversePair(&out.re[i], &out.im[i], half);
            }
        }
        if (half < n) {
            const float* c = &cos_[half];
            const float* s = &sin_[half];
            float* ar = out.re.data();
            float* ai = out.im.data();
            float* br = ar + half;
            float* bi = ai + half;
            for (std::size_t k = 0; k < half; ++k) {
                const float tr = br[k] * c[k] - bi[k] * s[k];
                const float ti = bi[k] * c[k] + br[k] * s[k];
                br[k] = ar[k] - tr;
                bi[k] = ai[k] - ti;
                ar[k] += tr;
                ai[k] += ti;
            }
        }
    }

private:
    /// Two stages in one pass over 4 q values, which reads the memory half as often.
    void forwardPair(float* re, float* im, std::size_t q) const {
        const float* c1 = &cos_[2 * q];
        const float* s1 = &sin_[2 * q];
        const float* c2 = &cos_[q];
        const float* s2 = &sin_[q];
        for (std::size_t k = 0; k < q; ++k) {
            const float ar = re[k], ai = im[k], br = re[k + q], bi = im[k + q];
            const float cr = re[k + 2 * q], ci = im[k + 2 * q];
            const float dr = re[k + 3 * q], di = im[k + 3 * q];
            const float ur = ar + cr, ui = ai + ci, vr = br + dr, vi = bi + di;
            const float pr = ar - cr, pi = ai - ci, qr = br - dr, qi = bi - di;
            const float wr = pr * c1[k] + pi * s1[k];
            const float wi = pi * c1[k] - pr * s1[k];
            const float zr = qr * c1[k + q] + qi * s1[k + q];
            const float zi = qi * c1[k + q] - qr * s1[k + q];
            re[k] = ur + vr;
            im[k] = ui + vi;
            re[k + q] = (ur - vr) * c2[k] + (ui - vi) * s2[k];
            im[k + q] = (ui - vi) * c2[k] - (ur - vr) * s2[k];
            re[k + 2 * q] = wr + zr;
            im[k + 2 * q] = wi + zi;
            re[k + 3 * q] = (wr - zr) * c2[k] + (wi - zi) * s2[k];
            im[k + 3 * q] = (wi - zi) * c2[k] - (wr - zr) * s2[k];
        }
    }

    void inversePair(float* re, float* im, std::size_t q) const {
        const float* c1 = &cos_[q];
        const float* s1 = &sin_[q];
        const float* c2 = &cos_[2 * q];
        const float* s2 = &sin_[2 * q];
        for (std::size_t k = 0; k < q; ++k) {
            const float br = re[k + q], bi = im[k + q], dr = re[k + 3 * q], di = im[k + 3 * q];
            const float tr = br * c1[k] - bi * s1[k];
            const float ti = bi * c1[k] + br * s1[k];
            const float wr = dr * c1[k] - di * s1[k];
            const float wi = di * c1[k] + dr * s1[k];
            const float ar = re[k] + tr, ai = im[k] + ti, er = re[k] - tr, ei = im[k] - ti;
            const float cr = re[k + 2 * q] + wr, ci = im[k + 2 * q] + wi;
            const float fr = re[k + 2 * q] - wr, fi = im[k + 2 * q] - wi;
            const float pr = cr * c2[k] - ci * s2[k];
            const float pi = ci * c2[k] + cr * s2[k];
            const float qr = fr * c2[k + q] - fi * s2[k + q];
            const float qi = fi * c2[k + q] + fr * s2[k + q];
            re[k] = ar + pr;
            im[k] = ai + pi;
            re[k + 2 * q] = ar - pr;
            im[k + 2 * q] = ai - pi;
            re[k + q] = er + qr;
            im[k + q] = ei + qi;
            re[k + 3 * q] = er - qr;
            im[k + 3 * q] = ei - qi;
        }
    }

    std::vector<float> cos_;
    std::vector<float> sin_;
};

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
    return acquireAround(samples, prns, 0.0, config_.doppler_search_hz);
}

std::vector<AcquisitionResult> SoftwareReceiver::acquireAround(
    const std::vector<std::complex<float>>& samples, const std::vector<int>& prns,
    double centre_hz, double search_hz) const {
    const auto isBoc = [](int prn) { return isGalileoPrn(prn) || isBeidouPrn(prn); };
    if (std::any_of(prns.begin(), prns.end(), isBoc)) {
        const auto pick = [&prns](auto wanted) {
            std::vector<int> some;
            std::copy_if(prns.begin(), prns.end(), std::back_inserter(some), wanted);
            return some;
        };
        std::map<int, AcquisitionResult> found;
        for (const auto& group :
             {acquireAround(samples, pick([&](int prn) { return !isBoc(prn); }), centre_hz, search_hz),
              acquireBoc(samples, pick(isGalileoPrn), centre_hz, search_hz),
              acquireBoc(samples, pick(isBeidouPrn), centre_hz, search_hz)}) {
            for (const auto& result : group) {
                found[result.prn] = result;
            }
        }
        std::vector<AcquisitionResult> merged;
        for (int prn : prns) {
            merged.push_back(found.at(prn));
        }
        return merged;
    }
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

    const int bins = static_cast<int>(std::floor(search_hz / config_.doppler_step_hz));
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
        const double doppler = centre_hz + b * config_.doppler_step_hz;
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

    for (std::size_t i = 0; i < prns.size(); ++i) {
        assessPeak(config_, best_power[i], max_power[i], max_bin[i], best_shift[i], centre_hz,
                   config_.doppler_step_hz, results[i]);
    }
    return results;
}

std::vector<AcquisitionResult> SoftwareReceiver::acquireBoc(
    const std::vector<std::complex<float>>& samples, const std::vector<int>& prns,
    double centre_hz, double search_hz) const {
    std::vector<AcquisitionResult> results(prns.size());
    for (std::size_t i = 0; i < prns.size(); ++i) {
        results[i].prn = prns[i];
    }
    const double fs = config_.sample_rate_hz;
    if (prns.empty()) {
        return results;
    }
    // Galileo: circular correlation over the code period of 4 ms. The 10 ms of
    // BeiDou are no power of two: there the first 6 ms of the code slide over
    // 16 ms of samples, which holds one such stretch whole for every code phase,
    // with no change of a symbol inside it.
    const bool beidou = isBeidouPrn(prns.front());
    const std::size_t ms = static_cast<std::size_t>(samplesPerCodePeriod(fs));
    const std::size_t un = (beidou ? kB1cFftMs : 4) * ms;
    const std::size_t replica = (beidou ? kB1cReplicaMs : 4) * ms;
    const std::size_t phases = (beidou ? 10 : 4) * ms;  // samples per code period
    if (!isPowerOfTwo(un)) {
        throw std::invalid_argument(
            "software receiver: samples per millisecond must be a power of two (e.g. 2.048, "
            "4.096 MHz)");
    }
    const std::size_t periods = beidou ? b1cSearchPeriods(config_)
                                       : static_cast<std::size_t>(std::max(1, config_.acquisition_ms / 4));
    if (samples.size() < phases * (periods - 1) + un) {
        return results;
    }

    // Spectra of the data and the pilot code, each on a sine and a cosine
    // sub-carrier (a quarter of a chip apart).
    // For BeiDou only the pilot, with 29/40 of the power, and both sub-carriers in
    // one complex replica: the signal is in phase on them, so that the power is the
    // same sum. That takes a quarter of the time, some of which goes into more
    // periods.
    const std::size_t replicas = beidou ? 1 : 4;
    const Correlator correlator(un);
    std::vector<std::vector<Correlator::Buffer>> code_fft(prns.size());
    for (std::size_t i = 0; i < prns.size(); ++i) {
        const BocSignal signal = bocSignal(prns[i]);
        for (std::size_t r = 0; r < replicas; ++r) {
            const int8_t* code = r < 2 && !beidou ? signal.data_code : signal.pilot_code;
            Correlator::Buffer cf(un);
            for (std::size_t k = 0; k < replica; ++k) {
                const double phase = std::fmod(static_cast<double>(k) * kCaChipRateHz / fs,
                                               static_cast<double>(signal.code_length));
                const double sub = e1Subcarrier(phase + (r % 2 == 0 ? 0.0 : 0.25));
                cf.re[k] = static_cast<float>(code[static_cast<std::size_t>(phase)] * sub);
                if (beidou) {
                    cf.im[k] = static_cast<float>(code[static_cast<std::size_t>(phase)] *
                                                  e1Subcarrier(phase + 0.25));
                }
            }
            correlator.forward(cf);
            code_fft[i].push_back(std::move(cf));
        }
    }

    // Four or six times the coherent time of C/A takes a finer Doppler grid.
    const double step_hz = config_.doppler_step_hz / (beidou ? 3.0 : 2.0);
    const int bins = static_cast<int>(std::floor(search_hz / step_hz));
    std::vector<std::vector<float>> power(prns.size(), std::vector<float>(phases));
    std::vector<std::vector<float>> best_power(prns.size());
    std::vector<std::vector<float>> max_power(prns.size(), std::vector<float>(phases, 0.0f));
    std::vector<std::vector<int>> max_bin(prns.size(), std::vector<int>(phases, 0));
    std::vector<float> best(prns.size(), -1.0f);
    std::vector<int> best_shift(prns.size(), 0);
    Correlator::Buffer spectrum(un);
    Correlator::Buffer corr(un);
    // Per satellite, the Doppler bins to search.
    const std::size_t bin_count = static_cast<std::size_t>(2 * bins + 1);
    std::vector<std::vector<bool>> wanted(prns.size(), std::vector<bool>(bin_count, true));
    // The power of bin `bin` over the first `count` code periods.
    const auto correlateBin = [&](std::size_t bin, std::size_t count) {
        const double doppler = centre_hz + (static_cast<int>(bin) - bins) * step_hz;
        const double dph = kTwoPi * (config_.if_hz + doppler) / fs;
        const std::complex<double> step(std::cos(-dph), std::sin(-dph));
        for (auto& p : power) {
            std::fill(p.begin(), p.end(), 0.0f);
        }
        for (std::size_t m = 0; m < count; ++m) {
            double re = 1.0;  // the phase of a period does not matter
            double im = 0.0;
            for (std::size_t k = 0; k < un; ++k) {
                const std::complex<double> x(samples[m * phases + k]);
                spectrum.re[k] = static_cast<float>(x.real() * re - x.imag() * im);
                spectrum.im[k] = static_cast<float>(x.real() * im + x.imag() * re);
                const double next = re * step.real() - im * step.imag();
                im = re * step.imag() + im * step.real();
                re = next;
            }
            correlator.forward(spectrum);
            for (std::size_t i = 0; i < prns.size(); ++i) {
                if (!wanted[i][bin]) {
                    continue;
                }
                for (const auto& cf : code_fft[i]) {
                    correlator.correlate(spectrum, cf, corr);
                    std::vector<float>& sum = power[i];
                    for (std::size_t k = 0; k < phases; ++k) {
                        sum[k] += corr.re[k] * corr.re[k] + corr.im[k] * corr.im[k];
                    }
                }
            }
        }
    };
    // BeiDou: three code periods show which bins are worth all of them.
    constexpr std::size_t kFirstPeriods = 3;
    constexpr std::size_t kBinsKept = 20;
    if (beidou && periods > kFirstPeriods && bin_count > kBinsKept) {
        std::vector<std::vector<float>> peak(prns.size(), std::vector<float>(bin_count));
        for (std::size_t bin = 0; bin < bin_count; ++bin) {
            correlateBin(bin, kFirstPeriods);
            for (std::size_t i = 0; i < prns.size(); ++i) {
                peak[i][bin] = *std::max_element(power[i].begin(), power[i].end());
            }
        }
        for (std::size_t i = 0; i < prns.size(); ++i) {
            std::vector<float> sorted = peak[i];
            std::nth_element(sorted.begin(), sorted.begin() + (kBinsKept - 1), sorted.end(),
                             std::greater<float>());
            for (std::size_t bin = 0; bin < bin_count; ++bin) {
                wanted[i][bin] = peak[i][bin] >= sorted[kBinsKept - 1];
            }
        }
    }
    for (std::size_t bin = 0; bin < bin_count; ++bin) {
        if (std::none_of(wanted.begin(), wanted.end(),
                         [bin](const std::vector<bool>& w) { return w[bin]; })) {
            continue;
        }
        correlateBin(bin, periods);
        for (std::size_t i = 0; i < prns.size(); ++i) {
            if (!wanted[i][bin]) {
                continue;
            }
            const int b = static_cast<int>(bin) - bins;
            for (std::size_t k = 0; k < phases; ++k) {
                if (power[i][k] > max_power[i][k]) {
                    max_power[i][k] = power[i][k];
                    max_bin[i][k] = b;
                }
            }
            const auto it = std::max_element(power[i].begin(), power[i].end());
            if (*it > best[i]) {
                best[i] = *it;
                best_shift[i] = static_cast<int>(it - power[i].begin());
                results[i].doppler_hz = centre_hz + b * step_hz;
                best_power[i] = power[i];
            }
        }
    }
    for (std::size_t i = 0; i < prns.size(); ++i) {
        assessPeak(config_, best_power[i], max_power[i], max_bin[i], best_shift[i], centre_hz,
                   step_hz, results[i]);
        if (results[i].detected) {
            refineBoc(samples, results[i]);
        }
    }
    return results;
}

void SoftwareReceiver::refineBoc(const std::vector<std::complex<float>>& samples,
                                 AcquisitionResult& acq) const {
    const double fs = config_.sample_rate_hz;
    const BocSignal signal = bocSignal(acq.prn);
    const int periods =
        std::max(1, config_.acquisition_ms / static_cast<int>(signal.codePeriodMs()));
    const double chips_per_sample =
        kCaChipRateHz * (1.0 + acq.doppler_hz / constants::GPS_L1_FREQ) / fs;
    const double dph = kTwoPi * (config_.if_hz + acq.doppler_hz) / fs;
    // Whole code periods, so that no symbol changes inside one.
    constexpr double kStepChips = 0.05;
    constexpr int kSteps = 16;  // the side peaks are half a chip away
    double best = -1.0;
    double best_phase = acq.code_phase_samples;
    for (int d = -kSteps; d <= kSteps; ++d) {
        const double start = acq.code_phase_samples + d * kStepChips / chips_per_sample;
        double power = 0.0;
        for (int m = 0; m < periods; ++m) {
            const double epoch = start + m * signal.code_length / chips_per_sample;
            const std::size_t first = static_cast<std::size_t>(std::max(0.0, std::ceil(epoch)));
            const std::size_t last = std::min(
                samples.size(),
                static_cast<std::size_t>(std::max(0.0, std::ceil(epoch + signal.code_length / chips_per_sample))));
            std::complex<double> data(0.0, 0.0);
            std::complex<double> pilot(0.0, 0.0);
            std::complex<double> rot(1.0, 0.0);
            const std::complex<double> step(std::cos(-dph), std::sin(-dph));
            for (std::size_t k = first; k < last; ++k) {
                const double phase = std::clamp((static_cast<double>(k) - epoch) * chips_per_sample,
                                                0.0, signal.code_length - 1e-6);
                const std::complex<double> v =
                    std::complex<double>(samples[k]) * rot * e1Subcarrier(phase);
                data += v * static_cast<double>(signal.data_code[static_cast<std::size_t>(phase)]);
                pilot += v * static_cast<double>(signal.pilot_code[static_cast<std::size_t>(phase)]);
                rot *= step;
            }
            power += std::norm(data) + std::norm(pilot);
        }
        if (power > best) {
            best = power;
            best_phase = start;
        }
    }
    const double period = signal.code_length / chips_per_sample;
    acq.code_phase_samples = best_phase < 0.0 ? best_phase + period : best_phase;
}

ChannelResult SoftwareReceiver::track(const std::vector<std::complex<float>>& samples,
                                      const AcquisitionResult& acq) const {
    return trackFrom(samples, acq, 0);
}

ChannelResult SoftwareReceiver::trackFrom(const std::vector<std::complex<float>>& samples,
                                          const AcquisitionResult& acq, std::size_t start) const {
    ChannelResult out;
    out.prn = acq.prn;
    out.acquisition = acq;
    if (!acq.detected) {
        return out;
    }
    const double fs = config_.sample_rate_hz;
    const double f_l1 = constants::GPS_L1_FREQ;
    // Galileo and BeiDou: their longer codes in parts of a C/A code period each.
    const BocSignal signal = bocSignal(acq.prn);
    const bool boc = signal.data_code != nullptr;
    const bool beidou = isBeidouPrn(acq.prn);
    static const std::array<int8_t, kCaCodeLength> no_code{};
    const auto& code = boc ? no_code : caCode(acq.prn);
    const double spacing =
        boc ? config_.e1_early_late_spacing_chips : config_.early_late_spacing_chips;

    // Carrier-aided first-order DLL (gain 4 Bn): wide while the FLL pulls
    // in, then the configured bandwidth.
    double dll_gain = 4.0 * config_.dll_pull_in_bandwidth_hz;
    LoopFilter pll(config_.pll_bandwidth_hz, 0.7, 0.25, kCodeEpochS);

    // Start on the first whole sample after the acquired code epoch.
    std::size_t block_start = static_cast<std::size_t>(std::ceil(acq.code_phase_samples));
    double rem_code = (static_cast<double>(block_start) - acq.code_phase_samples) *
                      kCaChipRateHz * (1.0 + acq.doppler_hz / f_l1) / fs;  // chips at block_start
    block_start += start;
    double carr_phase = 0.0;        // NCO phase (cycles) at block_start
    double carr_freq = config_.if_hz + acq.doppler_hz;
    double carr_basis = carr_freq;
    bool pll_on = false;
    double code_nco = 0.0;
    std::complex<double> prev_prompt(0.0, 0.0);
    const std::size_t fll_epochs =
        static_cast<std::size_t>(std::llround(config_.fll_pull_in_s / kCodeEpochS));
    const std::size_t settle = settledEpochs(config_);
    int weak_windows = 0;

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
        if (boc) {
            const double length = signal.code_length;
            const double part =
                static_cast<double>(out.epochs.size() % signal.codePeriodMs()) * kCaCodeLength;
            double b_re[3] = {}, b_im[3] = {};  // early, prompt, late of the data
            double c_re[3] = {}, c_im[3] = {};  // of the pilot
            double re = rot.real();
            double im = rot.imag();
            for (std::size_t i = 0; i < blk; ++i) {
                const double x = samples[block_start + i].real();
                const double y = samples[block_start + i].imag();
                const double s_re = x * re - y * im;
                const double s_im = x * im + y * re;
                const double phase = part + rem_code + static_cast<double>(i) * code_step;
                for (int t = 0; t < 3; ++t) {
                    double at = phase + (1 - t) * spacing;
                    at += at < 0.0 ? length : 0.0;
                    at -= at >= length ? length : 0.0;
                    const std::size_t chip = static_cast<std::size_t>(at);
                    const double sub = e1Subcarrier(at);
                    const double data = sub * signal.data_code[chip];
                    const double pilot = sub * signal.pilot_code[chip];
                    b_re[t] += s_re * data;
                    b_im[t] += s_im * data;
                    c_re[t] += s_re * pilot;
                    c_im[t] += s_im * pilot;
                }
                const double next = re * step.real() - im * step.imag();
                im = re * step.imag() + im * step.real();
                re = next;
            }
            const std::complex<double> b[3] = {{b_re[0], b_im[0]}, {b_re[1], b_im[1]}, {b_re[2], b_im[2]}};
            const std::complex<double> c[3] = {{c_re[0], c_im[0]}, {c_re[1], c_im[1]}, {c_re[2], c_im[2]}};
            if (beidou) {
                // The sum keeps the sign of the pilot, which has more power.
                const std::complex<double> data = signal.align * b[1];
                const double sign = std::norm(c[1] + data) > std::norm(c[1] - data) ? 1.0 : -1.0;
                e = c[0] + sign * signal.align * b[0];
                p = c[1] + sign * data;
                l = c[2] + sign * signal.align * b[2];
                ep.data_i = static_cast<float>(data.real());
            } else {
                // The sum keeps the sign of the E1-B data.
                const double sign = std::norm(b[1] + c[1]) > std::norm(b[1] - c[1]) ? 1.0 : -1.0;
                e = b[0] + sign * c[0];
                p = b[1] + sign * c[1];
                l = b[2] + sign * c[2];
            }
        }
        for (std::size_t i = 0; !boc && i < blk; ++i) {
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
        if (config_.reacquire && out.epochs.size() >= settle + kLockWindow &&
            (out.epochs.size() - settle) % kLockWindow == 0) {
            const bool weak = promptCn0(out.epochs, out.epochs.size() - kLockWindow,
                                        out.epochs.size()) < config_.lock_threshold_dbhz;
            weak_windows = weak ? weak_windows + 1 : 0;
            if (weak_windows == 2) {
                // The signal may have gone part of the way through the window
                // before: its noise would upset the bit synchronisation.
                out.epochs.resize(out.epochs.size() -
                                  std::min(out.epochs.size(), 3 * kLockWindow));
                break;
            }
        }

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
        // The BOC(1,1) peak falls three times as steeply as the C/A one.
        const double slope = boc ? (1.0 - 3.0 * spacing) / 3.0 : 1.0 - spacing;
        const double code_err = (ea + la) > 0.0 ? (ea - la) / (ea + la) * slope : 0.0;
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
    const std::size_t settle = settledEpochs(config_);
    const auto& ep = ch.epochs;
    if (ep.size() < settle + 40) {
        return;
    }

    // C/N0 from prompt I (signal) and Q (noise) once the PLL holds.
    ch.cn0_dbhz = promptCn0(ep, settle, ep.size());

    if (isGalileoPrn(ch.prn)) {
        synchroniseGalileo(ch);
        return;
    }
    if (isBeidouPrn(ch.prn)) {
        synchroniseBeidou(ch);
        return;
    }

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
    if (isGalileoPrn(ch.prn)) {
        // Only the stretch around the page that told the polarity.
        const std::size_t page = static_cast<std::size_t>(std::max(ch.subframe_start_ms, 0));
        std::size_t a = page;
        std::size_t b = page;
        while (a > 0 && a < ep.size() && locked[a] && locked[a - 1]) {
            --a;
        }
        while (b < ep.size() && locked[b]) {
            ++b;
        }
        if (b >= page + 4 * static_cast<std::size_t>(kInavSymbolsPerPage)) {
            std::fill(out.begin() + static_cast<std::ptrdiff_t>(a), out.begin() + static_cast<std::ptrdiff_t>(b),
                      static_cast<int8_t>(ch.inverted ? -1 : 1));
        }
        return out;
    }
    if (isBeidouPrn(ch.prn)) {
        // Every stretch from the secondary code of the pilot in it.
        constexpr std::size_t kSymbolMs = 10;
        constexpr int kMinSymbols = 20;
        const auto& secondary = b1cSecondaryCode(l1Satellite(ch.prn).prn);
        // Symbols since the start of a frame, at epoch 0.
        const double start_tow =
            ch.subframe_start_tow - kGpsMinusBdtS - ch.subframe_start_ms * kCodeEpochS + 604800.0;
        const long long at_start = std::llround(start_tow / kB1cCodePeriodS);
        for (std::size_t a = 0; a < ep.size();) {
            std::size_t b = a;
            while (b < ep.size() && locked[b]) {
                ++b;
            }
            int count = 0;
            int sum = 0;
            for (std::size_t m = (a + kSymbolMs - 1) / kSymbolMs * kSymbolMs; m + kSymbolMs <= b;
                 m += kSymbolMs) {
                double prompt = 0.0;
                for (std::size_t k = 0; k < kSymbolMs; ++k) {
                    prompt += ep[m + k].prompt_i;
                }
                const long long symbol = at_start + static_cast<long long>(m / kSymbolMs);
                const int chip = secondary[static_cast<std::size_t>(symbol % kB1cFrameSymbols)];
                sum += prompt >= 0.0 ? chip : -chip;
                ++count;
            }
            if (count >= kMinSymbols && 10 * std::abs(sum) >= 6 * count) {
                std::fill(out.begin() + static_cast<std::ptrdiff_t>(a),
                          out.begin() + static_cast<std::ptrdiff_t>(b), static_cast<int8_t>(sum < 0 ? -1 : 1));
            }
            a = b + 1;
        }
        return out;
    }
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

void SoftwareReceiver::synchroniseGalileo(ChannelResult& ch) const {
    // A symbol is a code period, and tracking starts at the start of one.
    const auto& ep = ch.epochs;
    const std::size_t edge = (settledEpochs(config_) + 3) / 4 * 4;
    std::vector<float> soft;
    for (std::size_t m = edge; m + 4 <= ep.size(); m += 4) {
        soft.push_back(ep[m].prompt_i + ep[m + 1].prompt_i + ep[m + 2].prompt_i +
                       ep[m + 3].prompt_i);
    }
    ch.bit_synced = true;
    ch.bit_edge_ms = static_cast<int>(edge);
    ch.bits.clear();
    for (float v : soft) {
        ch.bits.push_back(v >= 0.0f ? 1 : -1);
    }
    for (std::size_t j = 0; j + kInavSymbolsPerPage <= soft.size(); ++j) {
        const auto page = decodeInavPage(&soft[j]);
        if (!page) {
            continue;
        }
        if (page->tow >= 0 || (ch.partial_tow < 0.0 && page->tow_mod6 >= 0)) {
            ch.subframe_start_ms = static_cast<int>(edge + 4 * j);
            ch.inverted = page->inverted;
            ch.partial_tow = page->tow_mod6;
            ch.partial_tow_modulus = 6.0;
        }
        if (page->tow >= 0) {
            ch.frame_synced = true;
            ch.subframe_start_tow = page->tow;
            return;
        }
    }
}

void SoftwareReceiver::synchroniseBeidou(ChannelResult& ch) const {
    // As for Galileo, the code tells where the symbols are.
    constexpr std::size_t kSymbolMs = 10;
    constexpr std::size_t kWindow = 64;  // symbols
    constexpr int kAgree = 52;           // of them, less those that do not
    const auto& ep = ch.epochs;
    const std::size_t edge = (settledEpochs(config_) + kSymbolMs - 1) / kSymbolMs * kSymbolMs;
    std::vector<float> data;
    std::vector<int8_t> pilot;
    for (std::size_t m = edge; m + kSymbolMs <= ep.size(); m += kSymbolMs) {
        float data_sum = 0.0f;
        float pilot_sum = 0.0f;
        for (std::size_t k = 0; k < kSymbolMs; ++k) {
            data_sum += ep[m + k].data_i;
            pilot_sum += ep[m + k].prompt_i;
        }
        data.push_back(data_sum);
        pilot.push_back(pilot_sum >= 0.0f ? 1 : -1);
    }
    ch.bit_synced = true;
    ch.bit_edge_ms = static_cast<int>(edge);
    ch.bits.clear();
    for (float v : data) {
        ch.bits.push_back(v >= 0.0f ? 1 : -1);
    }
    // The pilot's secondary code takes 18 s, so that any stretch of it tells the
    // time modulo 18 s, and the polarity.
    const int prn = l1Satellite(ch.prn).prn;
    const auto& secondary = b1cSecondaryCode(prn);
    for (std::size_t j = 0; j + kWindow <= pilot.size() && ch.partial_tow < 0.0; j += kWindow / 2) {
        for (std::size_t first = 0; first < secondary.size(); ++first) {
            int sum = 0;
            for (std::size_t i = 0; i < kWindow; ++i) {
                sum += pilot[j + i] * secondary[(first + i) % secondary.size()];
            }
            if (std::abs(sum) >= kAgree) {
                ch.subframe_start_ms = static_cast<int>(edge + kSymbolMs * j);
                ch.inverted = sum < 0;
                ch.partial_tow = std::fmod(kGpsMinusBdtS + static_cast<double>(first) * kB1cCodePeriodS,
                                           kB1cFramePeriodS);
                ch.partial_tow_modulus = kB1cFramePeriodS;
                break;
            }
        }
    }
    if (ch.partial_tow < 0.0) {
        return;
    }
    // A whole frame tells the hour too.
    const int into_frame = static_cast<int>(std::lround(
        std::fmod(ch.partial_tow - kGpsMinusBdtS + kB1cFramePeriodS, kB1cFramePeriodS) / kB1cCodePeriodS));
    const int symbol = (ch.subframe_start_ms - ch.bit_edge_ms) / static_cast<int>(kSymbolMs);
    int start = (symbol - into_frame) % kB1cFrameSymbols;
    start += start < 0 ? kB1cFrameSymbols : 0;
    for (; start + kB1cFrameSymbols <= static_cast<int>(data.size()); start += kB1cFrameSymbols) {
        std::vector<float> soft(data.begin() + start, data.begin() + start + kB1cFrameSymbols);
        if (ch.inverted) {
            std::transform(soft.begin(), soft.end(), soft.begin(), [](float v) { return -v; });
        }
        if (const auto time = decodeB1cFrame(prn, soft.data())) {
            ch.frame_synced = true;
            ch.subframe_start_ms = ch.bit_edge_ms + start * static_cast<int>(kSymbolMs);
            ch.subframe_start_tow = time->tow;
            return;
        }
    }
}

void SoftwareReceiver::shareTime(std::vector<ChannelResult>& channels) {
    const auto synced = std::find_if(channels.begin(), channels.end(),
                                     [](const ChannelResult& ch) { return ch.frame_synced; });
    if (synced == channels.end()) {
        return;
    }
    // Satellite time minus receiver time differs by under 0.1 s between satellites.
    const auto epochSeconds = [](const ChannelResult& ch) {
        return ch.epochs.front().code_epoch_s + ch.subframe_start_ms * kCodeEpochS;
    };
    const double offset = synced->subframe_start_tow - epochSeconds(*synced);
    for (ChannelResult& ch : channels) {
        if (ch.frame_synced || ch.partial_tow < 0.0) {
            continue;
        }
        const double about = offset + epochSeconds(ch);
        const double modulus = ch.partial_tow_modulus;
        double tow = ch.partial_tow + modulus * std::round((about - ch.partial_tow) / modulus);
        if (std::abs(tow - about) > 0.5) {
            continue;
        }
        ch.subframe_start_tow = std::fmod(tow + 604800.0, 604800.0);
        ch.frame_synced = true;
    }
}

std::vector<ChannelResult> SoftwareReceiver::process(
    const std::vector<std::complex<float>>& samples) const {
    std::vector<int> prns = config_.prns;
    if (prns.empty()) {
        prns = l1Prns(config_.qzss, config_.galileo, config_.beidou);
    }
    if (config_.reacquire) {
        return processReacquiring(samples, prns);
    }
    std::vector<ChannelResult> results;
    for (const auto& acq : acquire(samples, prns)) {
        if (acq.detected) {
            results.push_back(track(samples, acq));
        }
    }
    shareTime(results);
    return results;
}

std::vector<ChannelResult> SoftwareReceiver::processReacquiring(
    const std::vector<std::complex<float>>& samples, const std::vector<int>& prns) const {
    const double fs = config_.sample_rate_hz;
    const std::size_t search_step =
        static_cast<std::size_t>(std::llround(std::max(config_.reacquire_interval_s, 0.1) * fs));
    // One code period more than the correlations use.
    const std::size_t search_length =
        static_cast<std::size_t>(samplesPerCodePeriod(fs)) *
        std::max(static_cast<std::size_t>(config_.acquisition_ms + 1),
                 std::any_of(prns.begin(), prns.end(), isBeidouPrn)
                     ? 10 * (b1cSearchPeriods(config_) - 1) + kB1cFftMs
                     : std::size_t{0});
    const std::size_t settle = settledEpochs(config_);

    std::vector<ChannelResult> results;
    struct Known {
        std::size_t end = 0;  // sample where its last channel ended
        double doppler_hz = 0.0;
    };
    std::map<int, Known> known;  // PRNs tracked before
    for (std::size_t start = 0; start + search_length <= samples.size(); start += search_step) {
        const std::vector<std::complex<float>> slice(
            samples.begin() + static_cast<std::ptrdiff_t>(start),
            samples.begin() + static_cast<std::ptrdiff_t>(start + search_length));
        std::vector<int> unseen;
        std::vector<AcquisitionResult> found;
        for (int prn : prns) {
            const auto it = known.find(prn);
            if (it == known.end()) {
                unseen.push_back(prn);
            } else if (it->second.end <= start) {
                // The satellite's motion changes the Doppler by under 1 Hz/s, the
                // receiver's by about 5 Hz per m/s.
                found.push_back(
                    acquireAround(slice, {prn}, it->second.doppler_hz, kReacquireSearchHz).front());
            }
        }
        const auto fresh = acquire(slice, unseen);
        found.insert(found.end(), fresh.begin(), fresh.end());
        for (const auto& acq : found) {
            if (!acq.detected) {
                continue;
            }
            ChannelResult ch = trackFrom(samples, acq, start);
            if (ch.epochs.size() < settle + kLockWindow) {
                continue;  // a false peak, or a signal that left at once
            }
            known[acq.prn] = {
                static_cast<std::size_t>(std::ceil(ch.epochs.back().code_epoch_s * fs)),
                ch.epochs.back().carrier_hz - config_.if_hz};
            results.push_back(std::move(ch));
        }
    }

    shareTime(results);
    // A stretch without a subframe start gets its time of week from the nearest
    // one that has it: the Doppler carries the transmit time across the gap far
    // better than the code period that has to be resolved.
    const std::size_t count = results.size();
    std::vector<bool> decoded(count);
    for (std::size_t i = 0; i < count; ++i) {
        decoded[i] = results[i].frame_synced;
    }
    for (std::size_t i = 0; i < count; ++i) {
        ChannelResult& ch = results[i];
        if (decoded[i]) {
            continue;
        }
        double best_gap = std::numeric_limits<double>::infinity();
        for (std::size_t j = 0; j < count; ++j) {
            const ChannelResult& ref = results[j];
            if (!decoded[j] || ref.prn != ch.prn) {
                continue;
            }
            const bool earlier = ref.epochs.back().code_epoch_s < ch.epochs[settle].code_epoch_s;
            const std::size_t m = earlier ? ref.epochs.size() - 1 : settle;
            const std::size_t n = earlier ? settle : ch.epochs.size() - 1;
            const double dt = ch.epochs[n].code_epoch_s - ref.epochs[m].code_epoch_s;
            if (std::abs(dt) >= best_gap) {
                continue;
            }
            const double doppler =
                0.5 * (ref.epochs[m].carrier_hz + ch.epochs[n].carrier_hz) - config_.if_hz;
            const double elapsed_ms = dt * (1.0 + doppler / constants::GPS_L1_FREQ) / kCodeEpochS;
            if (std::abs(elapsed_ms - std::round(elapsed_ms)) > 0.2) {
                continue;
            }
            best_gap = std::abs(dt);
            const double ref_ms = static_cast<double>(m) - ref.subframe_start_ms;
            double tow = ref.subframe_start_tow +
                         (ref_ms + std::round(elapsed_ms) - static_cast<double>(n)) * kCodeEpochS;
            tow = std::fmod(tow + 604800.0, 604800.0);
            ch.subframe_start_ms = 0;
            ch.subframe_start_tow = tow;
            ch.frame_synced = true;
            ch.tow_propagated = true;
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
    const std::size_t settle = settledEpochs(config_);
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
    std::map<int, std::size_t> last_stretch;  // per PRN, to flag a new lock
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
            double phase = config_.if_hz * t - nco + (sign < 0 ? 0.5 : 0.0) +
                           (isBeidouPrn(ch.prn) ? 0.25 : 0.0);  // tracked on the pilot, a quarter ahead
            const double pr = dt * constants::SPEED_OF_LIGHT;
            if (std::isnan(phase_offset[u])) {
                phase_offset[u] = std::round(pr / lambda - phase);
            }
            phase += phase_offset[u];

            const SatelliteId sat = l1Satellite(ch.prn);
            const bool boc = isGalileoPrn(ch.prn) || isBeidouPrn(ch.prn);
            Observation obs(sat, l1SignalType(ch.prn));
            obs.pseudorange = pr;
            obs.has_pseudorange = true;
            obs.pseudorange_observation_type = boc ? "C1X" : "C1C";
            obs.carrier_phase = phase;
            obs.has_carrier_phase = !ch.tow_propagated;
            obs.carrier_phase_observation_type = boc ? "L1X" : "L1C";
            obs.doppler = doppler;
            obs.has_doppler = true;
            obs.snr = config_.reacquire
                          ? promptCn0(ch.epochs, std::max(usable[u].first, m >= 199 ? m - 199 : 0),
                                      std::min(std::max(m + 1, usable[u].first + kLockWindow),
                                               ch.epochs.size()))
                          : ch.cn0_dbhz;
            const auto previous = last_stretch.find(ch.prn);
            obs.loss_of_lock = previous != last_stretch.end() && previous->second != u;
            obs.lli = obs.loss_of_lock ? 1 : 0;
            last_stretch[ch.prn] = u;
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
    // Reserved in one go: growing would hold the samples twice.
    in.seekg(0, std::ios::end);
    const std::size_t available = static_cast<std::size_t>(std::max<std::streamoff>(0, in.tellg())) /
                                  (bits == 16 ? 4 : 2);
    in.clear();
    in.seekg(0, std::ios::beg);
    std::vector<std::complex<float>> out;
    out.reserve(max_samples ? std::min(max_samples + (1 << 16), available) : available);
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
