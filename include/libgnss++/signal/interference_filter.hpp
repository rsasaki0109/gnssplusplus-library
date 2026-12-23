#pragma once

#include <complex>
#include <cstddef>
#include <vector>

namespace libgnss {
namespace signal {

/// Frequency-domain notch against narrowband and swept interference.
///
/// The samples are cut into Hann-windowed blocks that overlap by 75 %. A
/// frequency bin whose power is more than `threshold` times the median bin (of
/// the block, or of the whole capture if that is lower) is zeroed, and the blocks are added back together. GNSS signals
/// lie far below the noise in every bin, so they lose only the zeroed bins.
/// The filter has zero phase: it does not shift the code or the carrier.
///
/// A continuous wave is narrowest in long blocks, a fast sweep in short
/// ones. With `block_size` 0 the size is chosen from 16, 64, 256 and 1024 samples on a
/// sample of the capture. Interference that fills the whole band (noise)
/// raises the median with it and is not removed.
struct InterferenceFilterConfig {
    /// Bin power over the median bin. Noise alone passes 10 in about one
    /// bin of 1000.
    double threshold = 10.0;
    /// Block length in samples, a power of two of at least 8 (0: choose).
    std::size_t block_size = 0;
    /// The interference is reported when it adds at least this to the
    /// total power (dB).
    double detection_db = 0.3;
};

struct InterferenceReport {
    std::size_t block_size = 0;
    /// Share of the time-frequency bins above the threshold.
    double flagged_fraction = 0.0;
    /// Total power over the power left without the flagged bins, dB.
    double excess_power_db = 0.0;
    /// Frequency of the strongest bin on average, Hz in the capture's band.
    double peak_frequency_hz = 0.0;
    bool detected = false;
};

/// Look for interference on a sample of the capture (up to about 0.13 s).
InterferenceReport assessInterference(const std::vector<std::complex<float>>& samples,
                                      double sample_rate_hz,
                                      const InterferenceFilterConfig& config = {});

/// Remove the interference in place. The report covers the same sample as
/// assessInterference() (it describes the input).
InterferenceReport filterInterference(std::vector<std::complex<float>>& samples,
                                      double sample_rate_hz,
                                      const InterferenceFilterConfig& config = {});

/// Mean power spectrum of the capture (Hann windows of `bins` samples over
/// the same stretches as assessInterference()), from -fs/2 upwards in steps
/// of fs / bins. White noise has its total power in every bin. Empty when the
/// capture is shorter than one window.
std::vector<double> powerSpectrum(const std::vector<std::complex<float>>& samples,
                                  std::size_t bins = 256);

}  // namespace signal
}  // namespace libgnss
