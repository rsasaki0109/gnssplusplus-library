#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/types.hpp>

#include <complex>
#include <cstdint>
#include <functional>
#include <iosfwd>
#include <string>
#include <vector>

namespace libgnss {
namespace signal {

/// GPS L1 C/A baseband I/Q generator (CPU).
///
/// Every satellite in `nav` that has a valid GPS ephemeris and is above the
/// elevation mask at `start` is synthesised: C/A code, 50 bit/s LNAV
/// (preamble + HOW with the true TOW, see lnavSubframeBits()), carrier with
/// Doppler, broadcast satellite clock (with TGD, as an L1-only receiver sees
/// it), Klobuchar ionosphere (code delay, carrier advance) and Saastamoinen
/// troposphere, all against a static receiver with an ideal clock. Complex
/// white noise of unit variance per component is added, and each satellite's
/// amplitude is set from `cn0_dbhz`.
struct SignalSimulatorConfig {
    double sample_rate_hz = 2.048e6;
    double if_hz = 0.0;
    double duration_s = 1.0;
    GNSSTime start;
    Vector3d receiver_ecef = Vector3d::Zero();
    double cn0_dbhz = 45.0;
    double elevation_mask_deg = 10.0;
    bool apply_ionosphere = true;
    bool apply_troposphere = true;
    bool add_noise = true;
    uint32_t noise_seed = 1;
    /// Only these PRNs (empty: every visible GPS satellite).
    std::vector<int> prns;
};

/// One simulated satellite, as seen at the start time.
struct SimulatedSatellite {
    int prn = 0;
    double elevation_deg = 0.0;
    double azimuth_deg = 0.0;
    double doppler_hz = 0.0;
    double code_phase_chips = 0.0;  ///< at the first sample
    double pseudorange_m = 0.0;     ///< true C1C at the start time
};

class SignalSimulator {
public:
    SignalSimulator(const SignalSimulatorConfig& config, const NavigationData& nav);

    const std::vector<SimulatedSatellite>& satellites() const { return satellites_; }
    std::size_t totalSamples() const;

    /// Generate the whole capture, delivering consecutive 1 ms blocks of
    /// samples to `sink` (one call per block; the final block can be short).
    void generate(const std::function<void(const std::complex<float>*, std::size_t)>& sink);

    /// Convenience: the whole capture in memory.
    std::vector<std::complex<float>> generateAll();

    /// True code pseudorange (with satellite clock, TGD and atmosphere as
    /// simulated) of `prn` at receiver time `t_rx`.
    double truePseudorange(int prn, const GNSSTime& t_rx) const;

private:
    struct Channel {
        int prn = 0;
        double amplitude = 0.0;
        const Ephemeris* eph = nullptr;
    };
    struct Delays {
        double code_s = 0.0;   ///< receiver time minus satellite code time
        double phase_s = 0.0;  ///< same for the carrier (ionosphere advances it)
    };

    Delays delays(const Channel& ch, const GNSSTime& t_rx) const;

    SignalSimulatorConfig config_;
    const NavigationData& nav_;
    std::vector<Channel> channels_;
    std::vector<SimulatedSatellite> satellites_;
    double lat_ = 0.0;
    double lon_ = 0.0;
    double height_ = 0.0;
};

/// Write samples as interleaved signed 8-bit (sc8) or 16-bit (sc16) I/Q,
/// scaling by `scale` and saturating.
void writeIqSamples(std::ostream& out, const std::complex<float>* samples, std::size_t count,
                    int bits, float scale);

}  // namespace signal
}  // namespace libgnss
