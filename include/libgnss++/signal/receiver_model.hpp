#pragma once

#include <libgnss++/core/observation.hpp>
#include <libgnss++/signal/signal_simulator.hpp>

#include <cstdint>
#include <optional>
#include <vector>

namespace libgnss {
namespace signal {

/// Frequency bands of a multi-frequency receiver.
///   L1: GPS / QZSS L1 C/A, Galileo E1, BeiDou B1C (1575.42 MHz)
///   L2: GPS / QZSS L2C (1227.60), Galileo E5b (1207.14), BeiDou B3I (1268.52)
///   L5: GPS / QZSS L5, Galileo E5a, BeiDou B2a (1176.45)
enum class ReceiverBand { L1 = 0, L2 = 1, L5 = 2 };

/// The signal `sat` sends in `band`; nullopt if it sends none there. Only GPS
/// satellites from Block IIR-M on have L2C, and from Block IIF on L5: by PRN,
/// as the constellation was in 2024 and 2025.
std::optional<SignalType> bandSignal(const SatelliteId& sat, ReceiverBand band);

struct ReceiverModelConfig {
    /// L1 is always received, whether listed or not: the others start from it.
    std::vector<ReceiverBand> bands{ReceiverBand::L1};
    double interval_s = 0.5;
    /// The loops, thresholds and search interval of SoftwareReceiverConfig.
    double fll_pull_in_s = 0.25;
    double dll_pull_in_bandwidth_hz = 10.0;
    double dll_bandwidth_hz = 1.0;
    double pll_bandwidth_hz = 20.0;
    double reacquire_interval_s = 1.0;
    double lock_threshold_dbhz = 32.0;
    double acquisition_threshold_dbhz = 35.0;
    /// What sampling at 2.048 MHz with 8 bits and the other satellites cost
    /// SoftwareReceiver, measured as the difference in C/N0.
    double implementation_loss_db = 0.8;
    /// No carrier phase below this mean of (I^2 - Q^2) / (I^2 + Q^2) over 20 ms.
    double min_phase_lock = 0.25;
};

/// What a receiver measures of the signals of `sim`, without making samples:
/// for every satellite and band, the early, prompt and late correlator outputs
/// of each millisecond are computed from the paths generate() would add up
/// and the shape of the code's correlation peak, thermal noise is added, and
/// the same kind of loops as in SoftwareReceiver (FLL pull-in, PLL, DLL) run
/// on them. Echoes, fading, loss of lock, cycle slips and re-acquisition come
/// out of the loops. This takes well under a second for a capture that takes
/// a minute as I/Q, and needs no higher sample rate for the wide L5 signals.
///
/// Against receiving the I/Q: the receiver clock is ideal, the front end has
/// no bandwidth limit and no quantisation, satellites do not disturb each
/// other, and there is neither a jammer nor a spoofer (std::invalid_argument).
///
/// Per band: the ionosphere scales with 1/f^2; the half of the power that is
/// in the pilot is tracked where there is one, which puts L2C 3 dB below L1 C/A
/// and the 1176.45 MHz signals level with it; B3I is 3 dB below. The carrier
/// phase of L1 C/A is given only where the stretch of lock holds the start of
/// a subframe, which settles its half cycle, as in SoftwareReceiver.
std::vector<ObservationData> modelReceiver(const SignalSimulator& sim,
                                           const ReceiverModelConfig& config);

/// `runs` times the same, with the noise seeds SignalSimulatorConfig::noise_seed,
/// noise_seed + 1, ... The paths, most of the work, are computed once.
std::vector<std::vector<ObservationData>> modelReceiverRuns(const SignalSimulator& sim,
                                                            const ReceiverModelConfig& config, int runs);

}  // namespace signal
}  // namespace libgnss
