#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/types.hpp>
#include <libgnss++/models/city_model.hpp>
#include <libgnss++/signal/receiver_track.hpp>

#include <complex>
#include <cstdint>
#include <functional>
#include <iosfwd>
#include <memory>
#include <string>
#include <vector>

namespace libgnss {
namespace signal {

/// GPS (and QZSS) L1 C/A, Galileo E1 and BeiDou B1C baseband I/Q generator (CPU).
///
/// Every satellite in `nav` that has a valid GPS ephemeris (with `qzss` also
/// the QZSS ones, whose L1 C/A has the same structure, with `galileo` and
/// `beidou` those, see below) and is above the
/// elevation mask at `start` is synthesised: C/A code, 50 bit/s LNAV
/// (time, clock, orbit and ionosphere, see nav_message.hpp), carrier with
/// Doppler, broadcast satellite clock (with TGD, as an L1-only receiver sees
/// it), Klobuchar ionosphere (code delay, carrier advance) and Saastamoinen
/// troposphere, all against a static receiver, or one moving along a
/// ReceiverTrack or `receiver_motion`, with an ideal clock. Complex
/// white noise of unit variance per component is added, and each satellite's
/// amplitude is set from `cn0_dbhz`.
///
/// Galileo: E1-B with I/NAV pages (time, clock and orbit, see inavWord())
/// minus the pilot E1-C with its secondary code, half the power each, both on
/// a BOC(1,1) sub-carrier. The BOC(6,1) part of the real CBOC signal (1/11 of
/// the power, 6 MHz off the carrier) is left out, and all of `cn0_dbhz` is in
/// what is sent.
///
/// BeiDou: B1C of the BDS-3 MEO and IGSO satellites. The data component with
/// B-CNAV1 frames, which carry the time only (see b1cFrameSymbols()), and in
/// quadrature the pilot with its secondary code, 11 to 29 in power, both on a
/// BOC(1,1) sub-carrier. The BOC(6,1) part of the pilot is left out.
///
/// Urban propagation (optional): an `UrbanCanyon` blocks line of sight behind
/// building walls and adds the specular reflection off the far wall, so a
/// satellite is received as LOS, LOS + multipath, NLOS (reflection only) or
/// not at all. `echoes` and `los_blocked` set paths per PRN by hand.
struct UrbanCanyon {
    bool enabled = false;
    double street_azimuth_deg = 0.0;  ///< direction the street runs
    double half_width_m = 10.0;       ///< centre line to each wall, perpendicular
    double building_height_m = 20.0;  ///< wall top above the antenna
    double reflection_loss_db = 6.0;  ///< power lost at the wall
    /// Antenna offset from the street centre line, positive to the right
    /// of the street direction.
    double cross_offset_m = 0.0;
};

/// An extra signal path of one satellite.
struct SignalEcho {
    int prn = 0;
    double excess_delay_m = 0.0;   ///< path length beyond line of sight
    double relative_power_db = -6.0;
    double phase_deg = 180.0;      ///< extra carrier phase at the reflector
};

/// A spoofer: one transmitter that sends every satellite's signal as a
/// receiver at `fake_receiver_ecef` would see it (code, Doppler, LNAV), all
/// at the same C/N0, on top of (or instead of) the real signals. A receiver
/// that tracks them computes the fake position. `delay_m` is the common
/// extra path (spoofer to victim, processing), absorbed by the receiver
/// clock; it also keeps the fake code phases away from the real ones.
struct Spoofer {
    bool enabled = false;
    Vector3d fake_receiver_ecef = Vector3d::Zero();
    double cn0_dbhz = 50.0;
    double delay_m = 3000.0;
    /// Leave out the real signals (they are jammed, or the antenna only
    /// sees the spoofer).
    bool suppress_authentic = false;
};

enum class JammerKind {
    None,
    Noise,  ///< white noise over the whole sampled band
    Cw,     ///< one unmodulated carrier
    Chirp,  ///< a carrier swept linearly over `bandwidth_hz`, again and again
};

/// A jammer: interference of constant power on top of every signal.
struct Jammer {
    JammerKind kind = JammerKind::None;
    /// Received power over that of a satellite at
    /// SignalSimulatorConfig::cn0_dbhz (J/S).
    double jammer_to_signal_db = 40.0;
    /// The carrier, or the centre of the sweep, relative to L1.
    double frequency_offset_hz = 0.0;
    double bandwidth_hz = 1.0e6;     ///< of the sweep
    double sweep_period_s = 100e-6;  ///< of the sweep
};

struct SignalSimulatorConfig {
    double sample_rate_hz = 2.048e6;
    double if_hz = 0.0;
    double duration_s = 1.0;
    GNSSTime start;
    Vector3d receiver_ecef = Vector3d::Zero();
    /// A moving receiver: replaces `receiver_ecef` and must last at least
    /// `duration_s`. Not with `canyon`, whose street has no place on the map.
    ReceiverTrack track;
    /// ECEF position of the antenna, seconds after `start`. Empty: it stays
    /// at `receiver_ecef`, which otherwise only serves to pick the satellites
    /// above the mask and the atmosphere. Several antennas of one vehicle are
    /// several simulators with the same start and their own motion and seed.
    /// Not with `track`, which joins timed or untimed points of a route.
    std::function<Vector3d(double)> receiver_motion;
    /// ECEF unit vector the antenna points along (its zenith), seconds after
    /// `start`. Empty: up. When set, a satellite below the antenna's own
    /// horizon is not received, and one at `a` from the boresight loses
    /// `antenna_edge_loss_db` * (1 - cos a).
    std::function<Vector3d(double)> antenna_boresight;
    double antenna_edge_loss_db = 0.0;
    /// A reflecting plane of the vehicle, perpendicular to the boresight and
    /// this far below the antenna (<= 0: none). It adds one echo per
    /// satellite in view, `body_reflection_loss_db` weaker, half a cycle
    /// shifted: the near-field multipath of a small vehicle.
    double body_reflector_m = 0.0;
    double body_reflection_loss_db = 14.0;
    double cn0_dbhz = 45.0;
    /// C/N0 lost from the zenith to the horizon, scaled by 1 - sin(elevation)
    /// (antenna gain pattern and path): 0 gives every satellite `cn0_dbhz`.
    double cn0_elevation_loss_db = 0.0;
    double elevation_mask_deg = 10.0;
    bool apply_ionosphere = true;
    bool apply_troposphere = true;
    bool add_noise = true;
    uint32_t noise_seed = 1;
    /// Only these satellites, by the numbers of l1Prns() (empty: every visible
    /// GPS satellite, with `qzss`, `galileo` and `beidou` those of the others too).
    std::vector<int> prns;
    bool qzss = false;
    bool galileo = false;
    bool beidou = false;
    /// Send clock, orbit and ionosphere in the navigation messages (see
    /// nav_message.hpp), so that a receiver needs no other source. Without it
    /// they carry only the time.
    bool send_ephemeris = true;
    UrbanCanyon canyon;
    /// A 3D city model (e.g. PLATEAU LOD1): walls block line of sight and
    /// reflect (up to `city_max_reflections` echoes, `canyon.reflection_loss_db`
    /// each). Re-traced every 20 ms, for a moving receiver every 1 ms.
    std::shared_ptr<const models::CityModel> city;
    int city_max_reflections = 2;
    std::vector<SignalEcho> echoes;
    /// PRNs whose direct path is blocked (the echoes still arrive).
    std::vector<int> los_blocked;
    Spoofer spoofer;
    Jammer jammer;
};

/// How a satellite reaches the antenna.
enum class PropagationKind { Los, LosMultipath, Nlos, Blocked };
const char* propagationKindName(PropagationKind kind);

/// One simulated satellite, as seen at the start time.
struct SimulatedSatellite {
    int prn = 0;  ///< see l1Prns()
    double elevation_deg = 0.0;
    double azimuth_deg = 0.0;
    double doppler_hz = 0.0;
    double code_phase_chips = 0.0;  ///< at the first sample
    double pseudorange_m = 0.0;     ///< true (line-of-sight) C1C at the start time
    PropagationKind kind = PropagationKind::Los;
    /// Excess delay of the strongest echo, and its power relative to LOS.
    double echo_excess_m = 0.0;
    double echo_relative_db = 0.0;
    /// C/N0 the signal is sent with (before the propagation).
    double cn0_dbhz = 0.0;
};

/// What a receiver channel in lock would measure, without making samples.
struct SignalMeasurement {
    int prn = 0;
    double pseudorange_m = 0.0;
    double carrier_cycles = 0.0;  ///< same sign as RINEX L1C, no integer ambiguity
    double doppler_hz = 0.0;
    double cn0_dbhz = 0.0;        ///< of the sum of the paths
};

class SignalSimulator {
public:
    /// One received copy of the signal.
    struct Path {
        double excess_m = 0.0;
        double gain = 1.0;          ///< amplitude relative to the unobstructed LOS
        double phase_cycles = 0.0;  ///< extra carrier phase, besides that of excess_m
    };

    /// How one real satellite's signal arrives at a moment, for any frequency.
    struct Propagation {
        int prn = 0;
        double cn0_dbhz = 0.0;       ///< sent, at L1
        double delay_s = 0.0;        ///< receiver minus satellite time, without the two below
        double iono_s = 0.0;         ///< at L1: later code, earlier carrier
        double group_delay_s = 0.0;  ///< of the satellite at L1 (TGD, BGD)
        std::vector<Path> paths;
    };

    SignalSimulator(const SignalSimulatorConfig& config, const NavigationData& nav);

    /// The real satellites (all `Blocked` with Spoofer::suppress_authentic).
    const std::vector<SimulatedSatellite>& satellites() const { return satellites_; }
    /// The spoofer's signals, as seen at the fake position (elevation,
    /// azimuth, Doppler) and at the victim (code phase, pseudorange).
    const std::vector<SimulatedSatellite>& spoofedSatellites() const { return spoofed_; }
    std::size_t totalSamples() const;
    /// Jammer power over the thermal noise power in the sampled band, dB
    /// (0 without a jammer).
    double jammerToNoiseDb() const;

    /// Code, carrier and Doppler `t` seconds after `start`, from the delays
    /// and paths generate() uses: noise free, with the pull of the echoes on
    /// the carrier (exact) and on the code (for echoes much shorter than a
    /// chip). Satellites without a path are left out. Spoofed ones too.
    std::vector<SignalMeasurement> measure(double t) const;

    const SignalSimulatorConfig& config() const { return config_; }
    /// The satellites that generate() sends, spoofed ones included.
    std::size_t channelCount() const { return channels_.size(); }
    Propagation propagation(std::size_t channel, double t) const;

    /// Generate the whole capture, delivering consecutive 1 ms blocks of
    /// samples to `sink` (one call per block; the final block can be short).
    void generate(const std::function<void(const std::complex<float>*, std::size_t)>& sink);

    /// Convenience: the whole capture in memory.
    std::vector<std::complex<float>> generateAll();

    /// True code pseudorange (with satellite clock, TGD and atmosphere as
    /// simulated) of `prn` at receiver time `t_rx`.
    double truePseudorange(int prn, const GNSSTime& t_rx) const;
    /// Where the receiver is `t_s` seconds after the first sample.
    Vector3d receiverPosition(double t_s) const;

private:
    struct Channel {
        int prn = 0;
        double amplitude = 0.0;
        const Ephemeris* eph = nullptr;
        bool spoofed = false;
        Vector3d receiver_ecef = Vector3d::Zero();  // the position the signal is made for
        double lat = 0.0;
        double lon = 0.0;
        double extra_delay_s = 0.0;
    };
    struct Delays {
        double code_s = 0.0;   ///< receiver time minus satellite code time
        double phase_s = 0.0;  ///< same for the carrier (ionosphere advances it)
        double tgd_s = 0.0;    ///< the satellite's group delay in both
        double azimuth = 0.0;
        double elevation = 0.0;
    };
    Delays delays(const Channel& ch, const GNSSTime& t_rx) const;
    std::vector<Path> paths(const Channel& ch, double azimuth, double elevation, double t_s) const;
    void addChannels(bool spoofed);

    SignalSimulatorConfig config_;
    const NavigationData& nav_;
    std::vector<Channel> channels_;
    std::vector<SimulatedSatellite> satellites_;
    std::vector<SimulatedSatellite> spoofed_;
    double lat_ = 0.0;
    double lon_ = 0.0;
    double height_ = 0.0;
};

/// Automatic gain control of a receiver front end: scales the samples so
/// that their RMS per component stays at `target_rms`. Without it a strong
/// jammer saturates the sample format; with it the jammer takes the levels
/// and the thermal noise sinks towards the quantisation step.
class AutomaticGainControl {
public:
    AutomaticGainControl(double target_rms, double sample_rate_hz, double time_constant_s = 0.01);
    /// Scale consecutive samples in place, with one gain per call.
    void apply(std::complex<float>* samples, std::size_t count);
    double gain() const { return gain_; }

private:
    double target_rms_;
    double sample_rate_hz_;
    double time_constant_s_;
    double power_ = -1.0;  // per component, smoothed
    double gain_ = 0.0;
};

/// Write samples as interleaved signed 8-bit (sc8) or 16-bit (sc16) I/Q,
/// scaling by `scale` and saturating.
void writeIqSamples(std::ostream& out, const std::complex<float>* samples, std::size_t count,
                    int bits, float scale);

}  // namespace signal
}  // namespace libgnss
