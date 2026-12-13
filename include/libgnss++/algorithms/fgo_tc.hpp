#pragma once

/**
 * @file fgo_tc.hpp
 * @brief Sequential IMU/GNSS tightly-coupled factor-graph pipeline.
 *
 * A C++ port of the sequential pipeline of inuex35/tightly-coupled-gnss-imu-fgo
 * (``gnss_fgo.runner.ImuGnssTc`` and ``examples/run_imu_gnss_tc.py``) together
 * with the cssrlib front end it drives (RINEX decoding, signal auto-detection,
 * ``sync_obs_hold``, ``satposs`` / ``qcedit`` and rover-base single
 * differences).  Each epoch adds a CombinedImuFactor, double-differenced
 * pseudorange and carrier-phase factors with a lever arm, single-differenced
 * Doppler factors and a non-holonomic constraint with a mounting rotation to an
 * IncrementalFixedLagSmoother, checks for cycle slips before and after the
 * update, and runs LAMBDA (with partial AR and fix-and-hold) on the smoother's
 * joint marginals.
 *
 * The front end and the LAMBDA resolver do not need GTSAM; ImuGnssTc does and
 * is only available when the library is built with GNSSPP_HAS_GTSAM.
 */

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/types.hpp>

#include <Eigen/Dense>

#include <array>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace libgnss::fgo_tc {

// ── Satellite numbering (cssrlib) ─────────────────────────────────────

/// Constellations, numbered as cssrlib's uGNSS (the order the pipeline loops in).
enum Sys : int { GPS = 0, GAL = 1, QZS = 2, BDS = 3, GLO = 4, SBS = 5, IRN = 6 };

constexpr int kMaxSat = 32 + 36 + 17 + 63 + 32 + 39 + 14;
constexpr int kNumFreq = 3;  ///< frequency slots per satellite (nav.nf)

/// cssrlib satellite number for a RINEX system letter and two-digit PRN; 0 if unknown.
int satFromRinex(char sys_char, int prn);
/// Constellation of a cssrlib satellite number, or -1.
int satSys(int sat);
/// cssrlib PRN of a satellite number (QZSS 193.., SBAS 120..).
int satPrn(int sat);
/// RINEX id such as "G05" or "J01".
std::string satId(int sat);
/// libgnss++ satellite id for a cssrlib satellite number.
SatelliteId toSatelliteId(int sat);
/// True for the BeiDou GEO slots (C01-C05, C59-C63).
bool isBdsGeo(int sat);

/// Carrier frequency [Hz] of a RINEX band for one constellation (GLONASS FDMA
/// channel ``k`` for bands 1 and 2), 0 when the band is not modelled.
double bandFrequency(int sys, int band, int glo_channel);

// ── RINEX observation decoding ────────────────────────────────────────

/// Observations of one satellite in the selected slots (0 = absent).
struct SatObs {
    int sat = 0;
    std::array<double, kNumFreq> P{};
    std::array<double, kNumFreq> L{};
    std::array<double, kNumFreq> D{};
    std::array<double, kNumFreq> S{};
    std::array<int, kNumFreq> lli{};
};

/// One observation epoch, satellites in file order.  An epoch with no
/// satellites is the empty record sync_obs_hold emits across rover gaps.
struct ObsEpoch {
    GNSSTime time;
    std::vector<SatObs> sats;
    const SatObs* find(int sat) const;
};

/// Header fields the pipeline reads.
struct ObsHeader {
    double version = 0.0;
    Eigen::Vector3d approx_position = Eigen::Vector3d::Zero();
    std::map<int, std::vector<std::string>> obs_types;  ///< sys -> e.g. {"C1C", "L1C", ...}
    std::map<int, int> glonass_channels;                ///< sat -> FDMA channel
};

/// Column picked per frequency slot and observation type for one constellation.
struct SystemSignals {
    std::vector<int> bands;    ///< RINEX band per slot, in slot order
    std::vector<int> code;     ///< header column per slot, or -1
    std::vector<int> phase;
    std::vector<int> snr;
    std::vector<int> doppler;  ///< in the order Doppler signals were added
    std::vector<std::string> snr_type;  ///< RINEX S type per slot, e.g. "S2W"
};

using SignalSelection = std::map<int, SystemSignals>;

/// A source of observation epochs: a header to pick signals from, then epochs.
class ObsReader {
public:
    virtual ~ObsReader() = default;
    virtual const ObsHeader& header() const = 0;
    virtual void setSignals(const SignalSelection& selection) = 0;
    /// Next epoch; false at end of input.
    virtual bool next(ObsEpoch& epoch) = 0;

    /// Epochs the source skipped to catch up (live sources only).
    virtual long dropped() const { return 0; }

    enum class Poll { Epoch, Timeout, End };
    /// Next epoch if one arrives within `timeout_s` seconds (wall clock).
    /// Sources that never wait (files) ignore the timeout and act as next().
    virtual Poll poll(ObsEpoch& epoch, double timeout_s) {
        (void)timeout_s;
        return next(epoch) ? Poll::Epoch : Poll::End;
    }
};

/// RINEX 3 observation reader decoding exactly as cssrlib's rnxdec does.
class RinexObsReader : public ObsReader {
public:
    bool open(const std::string& path);
    const ObsHeader& header() const override { return header_; }
    void setSignals(const SignalSelection& selection) override { selection_ = selection; }
    const SignalSelection& signals() const { return selection_; }
    /// Next epoch; false at end of file.
    bool next(ObsEpoch& epoch) override;

private:
    std::ifstream in_;
    ObsHeader header_;
    SignalSelection selection_;
};

/// cssrlib ``auto_detect_signals`` (required C, L, S; strict_freq false)
/// followed by the example's rover Doppler on the picked bands.
std::pair<SignalSelection, SignalSelection> autoDetectSignals(
    const ObsHeader& rover, const ObsHeader& base, int max_freq,
    const std::vector<int>& systems);

/// Wavelengths [m] of a satellite's frequency slots (cssrlib get_wavelengths).
std::vector<double> slotWavelengths(const SignalSelection& signals, int sat,
                                    const std::map<int, int>& glonass_channels);

/// cssrlib ``sync_obs_hold``: rover-driven, nearest base held while within maxage.
///
/// The nearest base epoch may lie after the rover epoch, so a live run would
/// wait for the next base epoch before every rover epoch (up to one base
/// interval). Causal pairing instead takes the latest base epoch at or before
/// the rover epoch and waits, at most `base_wait_s`, only for a base epoch
/// that is due by then (its interval learnt from the stream).
class SyncObsHold {
public:
    enum class Pairing { Nearest, Causal };
    SyncObsHold(ObsReader& rover, ObsReader& base, double maxage, double dt_fill,
                Pairing pairing = Pairing::Nearest, double base_wait_s = 0.0);
    /// Next rover epoch and the base epoch to pair it with (null when none).
    bool next(ObsEpoch& rover, const ObsEpoch*& base);
    /// Wall-clock time the last next() spent waiting for the base [s].
    double lastBaseWait() const { return last_base_wait_; }

private:
    void absorbCausal(const GNSSTime& t);

    Pairing pairing_;
    double base_wait_s_;
    double base_dt_ = 0.0;
    double last_base_wait_ = 0.0;
    bool base_ended_ = false;
    ObsReader& rover_;
    ObsReader& base_;
    double maxage_;
    double dt_fill_;
    std::optional<ObsEpoch> base_curr_;
    std::optional<ObsEpoch> base_next_;
    std::optional<GNSSTime> prev_t_;
    std::optional<GNSSTime> fill_t_;
    ObsEpoch pending_;
    bool have_pending_ = false;
};

/// RTCM 3 observation source (file, tcp://, serial:// or ntrip://, as
/// libgnss::io::RTCMReader opens them) presenting the stream as RinexObsReader
/// would present its RTCM-to-RINEX conversion: the same tracking codes, column
/// order and value rounding, so both inputs give the same solution. The header
/// is built from the first epochs (open()'s `warmup_epochs`); signals that
/// appear only later are ignored. Ephemerides and the 1005/1006 station
/// position in the stream are collected as they arrive.
class RtcmObsReader : public ObsReader {
public:
    RtcmObsReader();
    ~RtcmObsReader() override;
    RtcmObsReader(const RtcmObsReader&) = delete;
    RtcmObsReader& operator=(const RtcmObsReader&) = delete;

    /// Open the source and read ahead `warmup_epochs` epochs for the header.
    /// `reference` dates TOW-only epochs (MSM); without one the week comes
    /// from the stream's GPS ephemerides once seen. False when the source
    /// cannot be opened or holds no observation epoch.
    bool open(const std::string& source, std::optional<GNSSTime> reference,
              int warmup_epochs = 10);
    const ObsHeader& header() const override;
    void setSignals(const SignalSelection& selection) override;
    bool next(ObsEpoch& epoch) override;
    /// Add the ephemerides decoded since the last call to `nav`, dated with
    /// their reception time (stampEphemerisReceptionTimes); returns the count.
    std::size_t takeNavigation(NavigationData& nav);
    /// Epochs decoded so far (including those still buffered).
    std::size_t decodedEpochs() const;
    /// The time that dates TOW-only epochs: open()'s `reference`, else the
    /// one taken from the first GPS ephemeris (none before either).
    std::optional<GNSSTime> weekReference() const;

    /// True for a tcp://, ntrip:// or serial source.
    bool isLive() const;
    /// Decode a live source on a background thread (call after setSignals()),
    /// so poll() returns epochs as they arrive. With `reconnect`, a dropped or
    /// silent (`stall_timeout_s`) connection is re-established and the stream
    /// ends only at requestStop(); without, it ends when the connection does.
    /// With `max_lag_s` > 0, poll() skips queued epochs older than the newest
    /// by more than that, so a reader that falls behind catches up (dropped()).
    void startBackground(bool reconnect, double stall_timeout_s = 5.0, double max_lag_s = 0.0);
    Poll poll(ObsEpoch& epoch, double timeout_s) override;
    /// End the stream from any thread (async-signal-safe).
    void requestStop();
    /// Connections re-established and stalls detected so far.
    int reconnects() const;
    int stalls() const;
    /// Epochs skipped to catch up (startBackground's `max_lag_s`).
    long dropped() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/// Converts libgnss++ observation epochs to ObsEpoch the way RinexObsReader
/// reads RINEXWriter's output of them (shared by RtcmObsReader).
class ObservationEpochConverter {
public:
    /// Observation types per system from `epochs`, in RINEXWriter column order.
    static ObsHeader header(const std::vector<ObservationData>& epochs);
    static ObsEpoch convert(const ObservationData& epoch, const ObsHeader& header,
                            const SignalSelection& selection);
};

/// GPS time of a calendar epoch (no leap seconds: RINEX GPS time).
GNSSTime gpsTimeFromCalendar(int year, int month, int day, int hour, int minute,
                             double second);

// ── IMU ───────────────────────────────────────────────────────────────

/// IMU samples in the body FLU frame (accelerometer m/s^2, gyro rad/s).
struct ImuSeries {
    std::vector<double> tow;
    std::vector<Eigen::Vector3d> acc;
    std::vector<Eigen::Vector3d> gyro;
};

/// The upstream IMU CSV: header row, tow, -, acc xyz, gyro xyz [deg/s].
bool loadImuCsv(const std::string& path, ImuSeries& imu);

/// The same CSV read incrementally (a growing file or a pipe works too).
class ImuCsvStream {
public:
    /// Open and skip the header row; "-" reads standard input.
    bool open(const std::string& path);
    /// Next sample (gyro converted to rad/s); false at end of input.
    bool next(double& tow, Eigen::Vector3d& acc, Eigen::Vector3d& gyro);

private:
    std::ifstream file_;
    std::istream* in_ = nullptr;
};

// ── Front end (satposs, qcedit, single differences) ───────────────────

/// Satellite states of one receiver epoch, by row of the epoch.
struct SatStates {
    std::vector<Eigen::Vector3d> pos;
    std::vector<Eigen::Vector3d> vel;
    std::vector<double> clk;
    std::vector<int> svh;
    std::vector<bool> valid;
    int nsat = 0;
};

/// cssrlib ``satposs``: states at transmission time t - P/c - dts (QZSS health
/// with the L1C/A and L1C/B bits masked, as cssrlib decodes it).
SatStates satPositions(const ObsEpoch& epoch, const NavigationData& nav,
                       std::map<int, int>& glonass_channels);

/// Per-receiver quality-control state that persists across epochs.
struct ReceiverQc {
    std::array<std::array<bool, kNumFreq>, kMaxSat> band_seen{};
    std::array<std::array<int, kNumFreq>, kMaxSat> edt{};
    std::array<double, kMaxSat> el{};
};

struct QcConfig {
    double elmin = 15.0 * M_PI / 180.0;
    double cnr_min = 25.0;
    double cnr_min_gpy = 15.0;  ///< GPS P(Y) (1W / 2W) tracking
};

/// cssrlib ``qcedit`` with ``sat_band_plan``: the admitted satellites, sorted.
std::vector<int> qcEdit(const ObsEpoch& epoch, const SatStates& states,
                        const Eigen::Vector3d& receiver, const SignalSelection& signals,
                        const QcConfig& config, ReceiverQc& qc);

/// Rover-base double-difference building blocks (cssrlib DDMeasurements).
struct DdMeasurements {
    std::vector<int> sat;        ///< common admitted satellites, ascending
    std::vector<int> iu;         ///< rover epoch row of each
    std::vector<int> ir;         ///< base epoch row of each
    std::vector<double> el;      ///< rover elevation [rad]
    std::vector<std::array<double, kNumFreq>> sd_P;  ///< rover - base, 0 = absent
    std::vector<std::array<double, kNumFreq>> sd_L;
    SatStates rover;
    SatStates base;
};

/// cssrlib ``prepare_double_difference_measurements``; nullopt when fewer than
/// four satellites survive.
std::optional<DdMeasurements> prepareDoubleDifferences(
    const ObsEpoch& rover, const ObsEpoch& base, const NavigationData& nav,
    const Eigen::Vector3d& rover_position, const Eigen::Vector3d& base_position,
    const SignalSelection& rover_signals, const SignalSelection& base_signals,
    const QcConfig& config, ReceiverQc& rover_qc, ReceiverQc& base_qc,
    std::map<int, int>& glonass_channels);

// ── LAMBDA and the ambiguity resolver (cssrlib mlambda, gnss_fgo.ar) ──

struct LambdaError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

namespace lambda {
/// Q = L^T diag(d) L; throws LambdaError when Q is not positive definite.
void ldlDecompose(const Eigen::MatrixXd& Q, Eigen::MatrixXd& L, Eigen::VectorXd& d);
/// LLL decorrelation, returning Z with z = Z^T a.
void reduction(Eigen::MatrixXd& L, Eigen::VectorXd& d, Eigen::MatrixXd& Z);
/// Bootstrapped success rate.
double successRateBootstrap(const Eigen::VectorXd& d);
/// Search-and-shrink ILS: ``ncands`` best candidates (columns) and their norms.
void estimIls(const Eigen::MatrixXd& L, const Eigen::VectorXd& d,
              const Eigen::VectorXd& ahat, int ncands, Eigen::MatrixXd& afixed,
              Eigen::VectorXd& sqnorm);
/// mlambda(parmode=1): candidates, norms and the number fixed.
int mlambda(const Eigen::VectorXd& ahat, const Eigen::MatrixXd& Q, int ncands,
            Eigen::MatrixXd& afixed, Eigen::VectorXd& sqnorm);
}  // namespace lambda

/// Dimension-adaptive fixed-failure-rate ratio threshold.
double ffrtRatioThreshold(int nb, double p0 = 0.001, double thresar_min = 1.5,
                          double thresar_max = 3.0);

/// C/N0 variance scale 10^((45 - max(snr, 20)) / 10); 1 for snr <= 0.
double snrVarScale(double snr_dbhz);

using SatFreq = std::pair<int, int>;

struct ResolverResult {
    int nb = 0;
    std::map<SatFreq, double> fixed;
    std::optional<Eigen::VectorXd> dd_fixed;
    double s0 = 0.0;
    double s1 = 0.0;
    std::vector<std::pair<SatFreq, SatFreq>> pairs;
    double thres_used = 0.0;
    int dropped = 0;
};

/// gnss_fgo.ar.AmbiguityResolver with the sequential pipeline's settings.
class AmbiguityResolver {
public:
    int min_fix = 12;
    int min_sats = 5;
    double par_p0 = 0.995;
    int par_trials = 8;

    AmbiguityResolver(double thresar, double el_mask, double thresar_min,
                      double thresar_max);
    double ratioThreshold(int nb) const;
    std::vector<std::pair<SatFreq, SatFreq>> doubleDifference(
        const std::vector<SatFreq>& keys, const std::map<int, double>& elevations,
        const std::map<int, double>& snr) const;
    ResolverResult resolve(const std::map<SatFreq, double>& float_values,
                           const Eigen::MatrixXd& covariance,
                           const std::vector<SatFreq>& keys,
                           const std::map<int, double>& elevations, bool allow_partial,
                           const std::map<int, double>& residuals,
                           const std::map<int, double>& snr) const;

private:
    struct Partial {
        Eigen::VectorXd dd_fixed;
        int nb;
        double s0, s1, thres;
        int dropped;
    };
    std::optional<Partial> partialByResidual(
        const Eigen::VectorXd& y, const Eigen::MatrixXd& Q,
        const std::vector<std::pair<SatFreq, SatFreq>>& pairs,
        const std::map<int, double>& residuals) const;
    std::optional<Partial> partial(const Eigen::VectorXd& y, const Eigen::MatrixXd& Q,
                                   const std::vector<std::pair<SatFreq, SatFreq>>& pairs) const;

    double thresar_;
    double el_mask_;
    double thresar_min_;
    double thresar_max_;
};

// ── The pipeline ──────────────────────────────────────────────────────

/// gnss_fgo.config.TcConfig plus the example driver's settings.
struct TcConfig {
    double err_a = 0.003;
    double err_eratio_pr = 300.0;
    double elmin_deg = 15.0;
    double cnr_min_dbhz = 25.0;
    double nhc_sigma_lat = 0.3;
    double nhc_sigma_vert = 0.2;
    Eigen::Vector3d nhc_lever = Eigen::Vector3d::Zero();
    double nhc_calib_rw = 1e-5;
    double thres_slip = 0.15;
    double amb_rw_sigma = 0.001;
    int armode = 2;
    double fls_lag = 1.0;
    double dop_sigma0 = 0.03;
    double acc_noise = 0.0;     ///< 0 = upstream default (datasheet + vibration)
    double gyro_noise = 0.0;
    double acc_bias_rw = 0.0;
    double gyro_bias_rw = 0.0;
    double elmaskar_deg = 20.0;  ///< cssrlib base_config elmaskar
    Eigen::Vector3d lever_arm = Eigen::Vector3d(0.31, 0.0, 0.55);

    // ── Failure detection and recovery (not upstream) ──
    /// Watch the solution and restart the smoother when it fails: an update
    /// that throws, an IMU gap over `max_imu_gap_s`, a non-finite or
    /// implausible state, a velocity away from the Doppler velocity, or a
    /// position away from a robust code-only position (both on non-fixed
    /// epochs only). Off reproduces upstream, which stops updating after an
    /// IMU gap or a failed update. The defaults leave margin over PPC Tokyo
    /// and Nagoya, where urban code positions are up to 100 m off for
    /// seconds and urban Doppler velocities up to 15 m/s off for 3 epochs.
    bool recover = true;
    /// Code test: `monitor_epochs` epochs in a row farther than
    /// max(`monitor_dist_m`, 5 sigma), or 3 beyond max(`monitor_jump_m`, 2x that).
    double monitor_dist_m = 100.0;
    int monitor_epochs = 25;
    double monitor_jump_m = 300.0;
    /// Velocity test: `monitor_vel_epochs` epochs in a row whose velocity
    /// differs from the robust Doppler velocity by more than max(this [m/s],
    /// 5 x max(rms, 0.3 m/s) x velocity DOP); 0 disables. An IMU or filter
    /// fault shows in the velocity long before the code test trips.
    double monitor_vel_mps = 5.0;
    int monitor_vel_epochs = 5;
    double max_imu_gap_s = 0.5;
    double max_speed_mps = 80.0;
    /// When DD rows (and a code position from 6+ satellites) return after
    /// more than this many seconds of IMU-only dead reckoning, restart from
    /// the dead-reckoned state with a position sigma of 1 m + 1 m/s x outage
    /// (every carrier arc has been reset anyway, but the smoother's position
    /// is overconfident after a long outage); 0 disables. After short outages
    /// the dead-reckoned position beats urban code ranges: not restarting
    /// is better there.
    double reacquire_after_s = 5.0;
    /// Start (and restart) with the Doppler velocity and its heading when the
    /// receiver moves faster than this [m/s]; 0 disables. A static start keeps
    /// upstream's zero-velocity, free-heading initialisation.
    double moving_init_speed_mps = 2.0;
};

/// Upstream IMU noise defaults.
double defaultAccelNoise();
double defaultGyroNoise();
double defaultAccelBiasRw();
double defaultGyroBiasRw();

/// Per-epoch outcome (the subset of the upstream ``info`` dict worth keeping).
struct TcEpochResult {
    Eigen::Vector3d ecef = Eigen::Vector3d::Zero();  ///< antenna ECEF
    bool fixed = false;
    int nb = 0;
    int tc_epoch = 0;
    int nsat = 0;
    int n_dd = 0;
    int n_slip = 0;
    int n_postfit_slip = 0;
    int n_imu = 0;
    int doppler_sd_n = 0;
    bool nhc = false;
    bool solved = false;
    double lambda_correction = 0.0;
    Eigen::Vector3d vel_enu = Eigen::Vector3d::Zero();
    /// Fixed DD integers when ``fixed``: (ref sat, target sat, freq index,
    /// N_target - N_ref in cycles); rows left float by partial AR are omitted.
    std::vector<std::array<long, 4>> dd_int;
    std::string error;
    /// FIX, FLOAT, DR (IMU only: no DD rows), WAIT (not initialised: fewer
    /// than four DD satellites or no IMU), SKIP (epoch not after the last)
    /// or FAIL (no solution this epoch).
    std::string status = "WAIT";
    /// Distance [m] from the robust DD code-only position (NaN without one).
    double code_dist = std::numeric_limits<double>::quiet_NaN();
    /// Speed difference [m/s] from the Doppler velocity (NaN without one).
    double vel_dist = std::numeric_limits<double>::quiet_NaN();
    /// Set when this epoch restarted the smoother (why); the next epoch with
    /// four DD satellites initialises it again.
    std::string reinit;
    /// True on the epoch the smoother was (re)initialised.
    bool init = false;
};

/// Sequential IMU/GNSS tightly-coupled processor (gnss_fgo.runner.ImuGnssTc).
class ImuGnssTc {
public:
    ImuGnssTc(const NavigationData& nav, const Eigen::Vector3d& pos0,
              const Eigen::Vector3d& base_ecef, ImuSeries imu,
              SignalSelection rover_signals, SignalSelection base_signals,
              std::map<int, int> glonass_channels, TcConfig config);
    ~ImuGnssTc();
    ImuGnssTc(const ImuGnssTc&) = delete;
    ImuGnssTc& operator=(const ImuGnssTc&) = delete;

    /// Process one rover epoch with its held base epoch (may be null). The IMU
    /// samples up to the epoch time must have been given (constructor or
    /// appendImu()).
    TcEpochResult process(const ObsEpoch& rover, const ObsEpoch* base);

    /// Append one IMU sample (body FLU, m/s^2 and rad/s) after those held, for
    /// streamed input; samples must come in time order.
    void appendImu(double tow, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro);
    /// Time of the last IMU sample held (-inf when none).
    double lastImuTow() const;
    /// The navigation data the solver uses (copied at construction); add
    /// ephemerides decoded from a stream here as they arrive.
    NavigationData& navigation();

    /// True when the library was built with GTSAM (otherwise process() throws).
    static bool available();

private:
    TcEpochResult processEpoch(const ObsEpoch& rover, const ObsEpoch* base);
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// ── Batch (whole-run) pipeline: gnss_fgo.batch ────────────────────────

/// One DD row of the batch front end (batch_preparation row layout).
struct BatchDdRow {
    int epoch = 0;
    int freq = 0;
    double lam_ref = 0.0;   ///< LAM (GLONASS: LAM_REF)
    double lam_tgt = 0.0;   ///< GLONASS only (others: = lam_ref)
    double dch = 0.0;       ///< GLONASS channel difference ref - tgt
    double weight = 1.0;
    int arc_ref = -1;
    int arc_tgt = -1;
    std::array<double, 4> pr{};  ///< rover ref, base ref, rover tgt, base tgt [m]
    std::array<double, 4> cp{};  ///< same order [m]
    std::array<Eigen::Vector3d, 4> sat;  ///< ref@rover, tgt@rover, ref@base, tgt@base
    int sat_ref = 0;
    int sat_tgt = 0;
};

/// One rover Doppler of the batch front end.
struct BatchDopplerRow {
    int epoch = 0;
    int sat = 0;
    double hz = 0.0;
    double lam = 0.0;
    double el = 0.0;
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d vel = Eigen::Vector3d::Zero();
    double snr = 0.0;
};

/// gnss_fgo.batch_preparation.prepare output.
struct BatchMeasurements {
    std::vector<BatchDdRow> rows;         ///< DD PR + CP rows (non-GLONASS)
    std::vector<BatchDdRow> pr_rows;      ///< PR-only rows
    std::vector<BatchDdRow> glo_cp_rows;  ///< GLONASS PR + CP rows
    std::vector<BatchDopplerRow> dop;
    std::vector<double> tow;
    Eigen::Vector3d rb = Eigen::Vector3d::Zero();
    Eigen::Vector3d pos0 = Eigen::Vector3d::Zero();
    int n_arc = 0;
};

/// The batch front end over a whole rover/base run.
BatchMeasurements prepareBatch(RinexObsReader& rover, RinexObsReader& base,
                               const NavigationData& nav, const SignalSelection& rover_signals,
                               const SignalSelection& base_signals,
                               std::map<int, int> glonass_channels,
                               const Eigen::Vector3d& base_ecef, const Eigen::Vector3d& pos0,
                               long max_epochs = 0, double elmin_deg = 15.0,
                               double gf_jump = 0.15, double maxage = 30.0);

/// gnss_fgo.config.BatchConfig defaults.
/// A fixed DD integer from another solver (e.g. ImuGnssTc::dd_int), used to
/// seed the batch integer relations: N(sat_tgt) - N(sat_ref) = n at ``tow``.
struct BatchSeed {
    double tow = 0.0;
    int sat_ref = 0;
    int sat_tgt = 0;
    int freq = 0;
    long n = 0;
};

struct BatchConfig {
    int max_iters = 200;
    double sig_pr = 0.003 * 300.0;
    double sig_cp = 0.003;
    double huber = 1.345;
    double cauchy = 2.385;
    double sig_amb = 30.0;
    double dop_sigma0 = 0.03;
    double huber_dop = 1.0;
    Eigen::Vector3d lever = Eigen::Vector3d(0.31, 0.0, 0.55);
    double acc_noise = 0.0;  ///< 0 = upstream default
    double gyro_noise = 0.0;
    double acc_bias_rw = 0.0;
    double gyro_bias_rw = 0.0;
    double integ_cov = 1e-3;
    double gravity = 9.81;
    double nhc_sigma_lat = 0.3;
    double nhc_sigma_vert = 0.2;
    double ratio = 0.0;  ///< 0 = FFRT
    double sig_fix = 1e-3;
    double fix_res = 0.05;
    int fix_min_pairs = 4;
    int fix_min_sats = 4;
    /// Not upstream: drop an integer relation when the fixed DD carrier
    /// residual at the epoch that fixed it exceeds this many cycles, then
    /// re-solve (0 = off, upstream behaviour).
    double screen_cyc = 0.0;
    int screen_iters = 3;
    /// Not upstream: integer relations entered before the batch LAMBDA
    /// candidates, one epoch at a time (an epoch that conflicts with the
    /// relations already held is skipped whole). Empty = upstream behaviour.
    std::vector<BatchSeed> seeds;
    /// Not upstream: also seed the TC ambiguity resolution with the integer
    /// relations of the GNSS-only stage (after ``seeds``, before the TC LAMBDA
    /// candidates; grouped by the epoch that resolved them, and an epoch that
    /// conflicts is skipped whole). false = upstream behaviour.
    bool gnss_seed = false;
    /// Not upstream: antenna height priors (e.g. road surface + antenna
    /// height): at ``tow`` the antenna is ``sigma`` m (Huber) from ``ecef``
    /// along the local vertical. Empty = upstream behaviour.
    struct HeightPrior {
        double tow = 0.0;
        Eigen::Vector3d ecef = Eigen::Vector3d::Zero();
        double sigma = 0.1;
    };
    std::vector<HeightPrior> height_priors;
    /// Not upstream: epochs (by tow) at which the vehicle is known to stand
    /// still. Each gets a zero-velocity prior (zupt_sigma_v, m/s), and each
    /// pair of consecutive ones a zero-motion pose factor (zupt_sigma_p m,
    /// zupt_sigma_r rad). Empty = upstream behaviour.
    std::vector<double> zupt_tow;
    double zupt_sigma_v = 0.01;
    double zupt_sigma_p = 0.005;
    double zupt_sigma_r = 0.01;
};

struct BatchResult {
    std::vector<double> tow;
    std::vector<Eigen::Vector3d> gnss_fix;  ///< GNSS-only batch (antenna ECEF)
    std::vector<Eigen::Vector3d> tc_float;
    std::vector<Eigen::Vector3d> tc_fix;
    std::vector<bool> fix;
    std::vector<bool> fix_rejected;
    std::vector<bool> ratio_pass;
    std::vector<std::array<long, 3>> accepted;  ///< (arc_ref, arc_tgt, n)
    std::vector<double> cp_res;  ///< fixed DD carrier residual per measurement row [m]
    Eigen::Vector3d mount_rpy_deg = Eigen::Vector3d::Zero();
    std::map<std::string, double> stats;
};

/// gnss_fgo.batch.run_batch: GNSS-only batch -> TC float (Huber, Cauchy)
/// -> LAMBDA on per-epoch arc covariances -> TC fix -> per-epoch validation.
/// Throws std::runtime_error without GTSAM.
BatchResult runBatch(const BatchMeasurements& meas, const ImuSeries& imu,
                     const BatchConfig& config,
                     const std::function<void(const std::string&)>& log = {});

}  // namespace libgnss::fgo_tc
