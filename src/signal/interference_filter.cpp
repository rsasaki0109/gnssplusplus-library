#include <libgnss++/signal/interference_filter.hpp>

#include <libgnss++/signal/gps_l1ca.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace libgnss {
namespace signal {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kBlockSizes[] = {1024, 256, 64, 16};
/// The capture is looked at in this many stretches of this many samples.
constexpr std::size_t kStretches = 64;
constexpr std::size_t kStretchSamples = 4096;

std::vector<float> hannWindow(std::size_t n) {
    std::vector<float> w(n);
    for (std::size_t i = 0; i < n; ++i) {
        w[i] = static_cast<float>(
            0.5 - 0.5 * std::cos(2.0 * kPi * static_cast<double>(i) / static_cast<double>(n)));
    }
    return w;
}

/// Windowed spectrum of one block and the power above which a bin is notched.
class BlockSpectrum {
public:
    BlockSpectrum(std::size_t n, double threshold)
        : window(hannWindow(n)), spectrum(n), power(n), threshold_(threshold) {}

    void compute(const std::complex<float>* samples) {
        for (std::size_t i = 0; i < window.size(); ++i) {
            spectrum[i] = samples[i] * window[i];
        }
        fft(spectrum, false);
        for (std::size_t i = 0; i < window.size(); ++i) {
            power[i] = std::norm(spectrum[i]);
        }
        sorted_ = power;
        const auto mid = sorted_.begin() + static_cast<std::ptrdiff_t>(sorted_.size() / 2);
        std::nth_element(sorted_.begin(), mid, sorted_.end());
        median = *mid;
        limit = static_cast<float>(threshold_) * std::min(median, floor);
    }

    std::vector<float> window;
    std::vector<std::complex<float>> spectrum;
    std::vector<float> power;
    float median = 0.0f;
    float limit = 0.0f;
    /// The capture's usual median bin. A block that interference fills (the
    /// jump at the end of a sweep) has a higher median of its own.
    float floor = std::numeric_limits<float>::max();

private:
    double threshold_;
    std::vector<float> sorted_;
};

/// First samples of the blocks of n that stand for the whole capture.
std::vector<std::size_t> sampledBlocks(std::size_t samples, std::size_t n) {
    std::vector<std::size_t> starts;
    if (samples < n) {
        return starts;
    }
    const std::size_t stretch = std::min(samples, std::max(kStretchSamples, n));
    const std::size_t spare = samples - stretch;
    const std::size_t count = std::min(kStretches, spare / stretch + 1);
    for (std::size_t s = 0; s < count; ++s) {
        const std::size_t first = count > 1 ? spare / (count - 1) * s : 0;
        for (std::size_t at = first; at + n <= first + stretch; at += n) {
            starts.push_back(at);
        }
    }
    return starts;
}

struct Measurement {
    InterferenceReport report;
    float floor = 0.0f;  ///< median over the blocks of the median bin
    double merit = 0.0;
};

Measurement measure(const std::vector<std::complex<float>>& samples, double fs, std::size_t n,
                    const InterferenceFilterConfig& config) {
    Measurement m;
    m.report.block_size = n;
    BlockSpectrum block(n, config.threshold);
    std::vector<double> mean(n, 0.0);
    double total = 0.0;
    double kept = 0.0;
    std::size_t flagged = 0;
    std::size_t bins = 0;
    const auto starts = sampledBlocks(samples.size(), n);
    if (starts.empty()) {
        return m;
    }
    std::vector<float> medians;
    medians.reserve(starts.size());
    for (const std::size_t at : starts) {
        block.compute(samples.data() + at);
        medians.push_back(block.median);
    }
    const auto mid = medians.begin() + static_cast<std::ptrdiff_t>(medians.size() / 2);
    std::nth_element(medians.begin(), mid, medians.end());
    m.floor = *mid;
    block.floor = m.floor;
    for (const std::size_t at : starts) {
        block.compute(samples.data() + at);
        for (std::size_t k = 0; k < n; ++k) {
            const double p = block.power[k];
            total += p;
            mean[k] += p;
            if (block.power[k] > block.limit) {
                ++flagged;
            } else {
                kept += p;
            }
        }
        bins += n;
    }
    if (bins == 0 || kept <= 0.0) {
        return m;
    }
    auto& r = m.report;
    r.flagged_fraction = static_cast<double>(flagged) / static_cast<double>(bins);
    r.excess_power_db = 10.0 * std::log10(total / kept);
    const auto top = static_cast<std::size_t>(std::max_element(mean.begin(), mean.end()) - mean.begin());
    r.peak_frequency_hz = (static_cast<double>(top) - (top >= n / 2 ? static_cast<double>(n) : 0.0)) *
                          fs / static_cast<double>(n);
    r.detected = r.excess_power_db >= config.detection_db;
    // C/N0 after the notch: the signal's amplitude drops with the share of
    // zeroed bins, the noise is what is left. Bin powers grow with n.
    const double signal = 1.0 - r.flagged_fraction;
    m.merit = signal * signal / kept * static_cast<double>(bins * n);
    return m;
}

Measurement assess(const std::vector<std::complex<float>>& samples, double sample_rate_hz,
                   const InterferenceFilterConfig& config) {
    if (!(config.threshold > 1.0)) {
        throw std::invalid_argument("interference filter: threshold must be above 1");
    }
    if (config.block_size != 0) {
        if (config.block_size < 8 || !isPowerOfTwo(config.block_size)) {
            throw std::invalid_argument(
                "interference filter: block size must be a power of two of at least 8");
        }
        return measure(samples, sample_rate_hz, config.block_size, config);
    }
    Measurement best;
    for (const std::size_t n : kBlockSizes) {
        const Measurement m = measure(samples, sample_rate_hz, n, config);
        // A shorter block has to be clearly better.
        if (best.report.block_size == 0 || m.merit > 1.05 * best.merit) {
            best = m;
        }
    }
    return best;
}

}  // namespace

InterferenceReport assessInterference(const std::vector<std::complex<float>>& samples,
                                      double sample_rate_hz, const InterferenceFilterConfig& config) {
    return assess(samples, sample_rate_hz, config).report;
}

InterferenceReport filterInterference(std::vector<std::complex<float>>& samples,
                                      double sample_rate_hz, const InterferenceFilterConfig& config) {
    const Measurement measured = assess(samples, sample_rate_hz, config);
    const std::size_t n = measured.report.block_size;
    const std::size_t hop = n / 4;
    // Zeros around the capture, so that every sample is in four blocks.
    std::vector<std::complex<float>> in(samples.size() + 2 * n);
    std::copy(samples.begin(), samples.end(), in.begin() + static_cast<std::ptrdiff_t>(n));
    std::fill(samples.begin(), samples.end(), std::complex<float>(0.0f, 0.0f));

    BlockSpectrum block(n, config.threshold);
    if (measured.floor > 0.0f) {
        block.floor = measured.floor;
    }
    // Hann analysis times Hann synthesis window, four blocks deep, adds up
    // to 3/2 at every sample.
    constexpr float kOverlapGain = 1.5f;
    for (std::size_t at = hop; at < samples.size() + n; at += hop) {
        block.compute(in.data() + at);
        for (std::size_t k = 0; k < n; ++k) {
            if (block.power[k] > block.limit) {
                block.spectrum[k] = {0.0f, 0.0f};
            }
        }
        fft(block.spectrum, true);
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t j = at + i;
            if (j >= n && j - n < samples.size()) {
                samples[j - n] += block.spectrum[i] * (block.window[i] / kOverlapGain);
            }
        }
    }
    return measured.report;
}

std::vector<double> powerSpectrum(const std::vector<std::complex<float>>& samples, std::size_t bins) {
    const auto starts = sampledBlocks(samples.size(), bins);
    if (bins == 0 || starts.empty()) {
        return {};
    }
    BlockSpectrum block(bins, 1.0);
    double window_power = 0.0;
    for (const float w : block.window) {
        window_power += static_cast<double>(w) * w;
    }
    std::vector<double> out(bins, 0.0);
    for (const std::size_t at : starts) {
        block.compute(samples.data() + at);
        for (std::size_t k = 0; k < bins; ++k) {
            out[(k + bins / 2) % bins] += block.power[k];
        }
    }
    for (double& p : out) {
        p /= window_power * static_cast<double>(starts.size());
    }
    return out;
}

}  // namespace signal
}  // namespace libgnss
