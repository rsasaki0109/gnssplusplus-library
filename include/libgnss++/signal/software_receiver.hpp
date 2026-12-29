#pragma once

#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/types.hpp>

#include <complex>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace libgnss {
namespace signal {

/// GPS (and QZSS) L1 C/A, Galileo E1 and BeiDou B1C software receiver (CPU, post-processing).
///
/// acquire(): FFT circular code correlation over a Doppler grid, noncoherent
/// over `acquisition_ms` code periods. track(): early/prompt/late DLL with
/// carrier aiding, FLL pull-in, then a Costas PLL, one update per code period.
/// Bit sync from the prompt sign changes, frame sync from the LNAV preamble
/// with TLM/HOW parity, and the time of week from the HOW. observations():
/// C1C, L1C, D1C and S1C at a fixed receiver-time interval.
///
/// Galileo E1: the 4 ms codes of E1-B and E1-C are searched with a sine and a
/// cosine BOC(1,1) replica, whose powers add up to a peak without the BOC side
/// peaks, and a fine search then finds the main peak. Tracking adds E1-B and
/// E1-C in each millisecond, with the sign that makes the sum larger, so that
/// everything after the correlators is the same as for C/A. The I/NAV pages
/// (Viterbi, CRC) give the time of week. Observations are C1X, L1X, D1X, S1X.
///
/// BeiDou B1C: searched and tracked in the same way, with the first 6 ms of the
/// 10 ms codes in the search. The 18 s secondary code of the pilot gives the
/// time modulo 18 s after 0.64 s; the rest comes from any other satellite, or
/// from a whole B-CNAV1 frame. C1X, L1X, D1X, S1X.
struct SoftwareReceiverConfig {
    double sample_rate_hz = 2.048e6;
    double if_hz = 0.0;
    double doppler_search_hz = 5000.0;
    double doppler_step_hz = 250.0;
    int acquisition_ms = 20;
    /// Peak over the second-highest peak (more than one chip away).
    double acquisition_threshold = 2.0;
    double fll_pull_in_s = 0.25;
    double dll_pull_in_bandwidth_hz = 10.0;
    double dll_bandwidth_hz = 1.0;
    double pll_bandwidth_hz = 20.0;
    double early_late_spacing_chips = 0.5;
    /// Galileo E1 and BeiDou B1C: inside the narrower BOC(1,1) peak.
    double e1_early_late_spacing_chips = 0.2;
    double observation_interval_s = 0.1;
    /// Drop observations where the carrier loop is not in lock: below this
    /// mean of (I^2 - Q^2) / (I^2 + Q^2) over 20 ms (1: no noise). A Costas
    /// loop can come back half a cycle off, so each stretch in lock takes its
    /// polarity from the TLM and HOW words in it, and is dropped without
    /// one. 0: off, one polarity for the whole capture.
    double min_phase_lock = 0.0;
    /// GPS week of the capture (the LNAV HOW carries only the time of week).
    int gps_week = 0;
    /// GPS time of the first sample, when known. Without it the receiver
    /// clock is set so that the earliest transmit time plus 68 ms falls on
    /// a whole millisecond at the first sample (the usual cold-start rule);
    /// the SPP clock bias absorbs the offset.
    std::optional<double> capture_start_tow;
    /// Only these satellites, by the numbers of l1Prns() (empty: search GPS
    /// 1-32, with `qzss`, `galileo` and `beidou` those of the others too).
    std::vector<int> prns;
    bool qzss = false;
    bool galileo = false;
    bool beidou = false;
    /// For a moving receiver, or signals that come and go: a channel ends when
    /// its signal is lost, and every second the PRNs without a channel are
    /// searched again. Each stretch of lock is one ChannelResult, and S1C
    /// follows the signal. Off: one search at the start, tracked to the end.
    bool reacquire = false;
    double reacquire_interval_s = 1.0;
    /// Lock is lost below this C/N0 for two windows of 100 ms in a row.
    double lock_threshold_dbhz = 32.0;
    /// Keep AcquisitionResult::code_profile (for plots).
    bool keep_code_profile = false;
};

struct AcquisitionResult {
    int prn = 0;  ///< see l1Prns()
    bool detected = false;
    double doppler_hz = 0.0;
    double code_phase_samples = 0.0;  ///< samples from the block start to a code epoch
    double peak_ratio = 0.0;
    /// Mean correlation power of the peak's Doppler bin away from the peak.
    double noise_floor = 0.0;
    /// Main peak over noise_floor.
    double peak_to_noise = 0.0;
    /// The strongest other peak, in any Doppler bin, more than one chip
    /// from the main peak's code phase, over noise_floor: a second copy of
    /// the signal (a spoofer next to the real one) stands out here.
    double second_peak_to_noise = 0.0;
    double second_code_phase_samples = 0.0;
    double second_doppler_hz = 0.0;
    /// Over noise_floor, the highest correlation power of each code phase
    /// (sample) across the Doppler bins, when keep_code_profile is set.
    std::vector<float> code_profile;
};

/// Per-millisecond tracking output of one channel.
struct TrackingEpoch {
    double code_epoch_s = 0.0;   ///< receiver time (s from the first sample) of the code epoch
    double carrier_cycles = 0.0; ///< NCO phase at that epoch, cycles
    double carrier_hz = 0.0;     ///< NCO frequency (IF + Doppler)
    float prompt_i = 0.0f;
    float prompt_q = 0.0f;
    float data_i = 0.0f;         ///< BeiDou: the data component alone (the prompt is the pilot)
};

struct ChannelResult {
    int prn = 0;
    AcquisitionResult acquisition;
    std::vector<TrackingEpoch> epochs;
    bool bit_synced = false;
    int bit_edge_ms = -1;         ///< epoch index of a bit edge
    bool frame_synced = false;
    int subframe_start_ms = -1;   ///< epoch index where a subframe starts
    double subframe_start_tow = 0.0;
    /// The time of week was carried over from another stretch of lock of this
    /// PRN (no subframe start seen in this one). The half-cycle of the carrier
    /// is then unknown, so observations() leaves out L1C.
    bool tow_propagated = false;
    bool inverted = false;        ///< Costas half-cycle: prompt I sign vs data
    double cn0_dbhz = 0.0;
    /// Without a frame sync: the time of week at epoch `subframe_start_ms`
    /// modulo `partial_tow_modulus` (Galileo 6 s, BeiDou 18 s); -1 if unknown.
    double partial_tow = -1.0;
    double partial_tow_modulus = 0.0;
    std::vector<int8_t> bits;     ///< +1/-1 data bits (Galileo, BeiDou: symbols) from bit_edge_ms
};

class SoftwareReceiver {
public:
    explicit SoftwareReceiver(const SoftwareReceiverConfig& config);

    AcquisitionResult acquire(const std::vector<std::complex<float>>& samples, int prn) const;
    /// Acquire several PRNs at once (the carrier wipe-off and forward FFT of
    /// each Doppler bin are shared).
    std::vector<AcquisitionResult> acquire(const std::vector<std::complex<float>>& samples,
                                           const std::vector<int>& prns) const;

    ChannelResult track(const std::vector<std::complex<float>>& samples,
                        const AcquisitionResult& acquisition) const;

    /// Acquire and track every configured PRN, then bit/frame sync.
    std::vector<ChannelResult> process(const std::vector<std::complex<float>>& samples) const;

    /// Measurement epochs from frame-synced channels.
    std::vector<ObservationData> observations(const std::vector<ChannelResult>& channels,
                                              double capture_duration_s) const;

private:
    /// acquire() over `search_hz` either side of `centre_hz`.
    std::vector<AcquisitionResult> acquireAround(const std::vector<std::complex<float>>& samples,
                                                 const std::vector<int>& prns, double centre_hz,
                                                 double search_hz) const;
    /// The same for Galileo E1 or BeiDou B1C, one of them at a time.
    std::vector<AcquisitionResult> acquireBoc(const std::vector<std::complex<float>>& samples,
                                              const std::vector<int>& prns, double centre_hz,
                                              double search_hz) const;
    /// Move their code phase to the main peak of the BOC(1,1) correlation.
    void refineBoc(const std::vector<std::complex<float>>& samples, AcquisitionResult& acq) const;
    /// Track from sample `start`, which `acquisition` counts its code phase from.
    ChannelResult trackFrom(const std::vector<std::complex<float>>& samples,
                            const AcquisitionResult& acquisition, std::size_t start) const;
    std::vector<ChannelResult> processReacquiring(const std::vector<std::complex<float>>& samples,
                                                  const std::vector<int>& prns) const;
    void synchronise(ChannelResult& channel) const;
    std::vector<int8_t> polarity(const ChannelResult& channel) const;
    void synchroniseGalileo(ChannelResult& channel) const;
    void synchroniseBeidou(ChannelResult& channel) const;
    /// Channels that know the time only modulo some seconds take the rest from
    /// any other satellite.
    static void shareTime(std::vector<ChannelResult>& channels);

    SoftwareReceiverConfig config_;
};

/// Read interleaved sc8 / sc16 I/Q from a file into complex samples.
std::vector<std::complex<float>> readIqFile(const std::string& path, int bits,
                                            std::size_t max_samples = 0);

}  // namespace signal
}  // namespace libgnss
