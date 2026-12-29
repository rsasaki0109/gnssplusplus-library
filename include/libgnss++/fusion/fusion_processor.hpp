#pragma once

#include <deque>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <libgnss++/fusion/gyro_rest_noise.hpp>
#include <libgnss++/fusion/mounting_pitch.hpp>
#include <libgnss++/fusion/rest_vibration.hpp>
#include <libgnss++/fusion/direction_evidence.hpp>
#include <libgnss++/core/solution.hpp>
#include <libgnss++/fusion/fusion_initialization.hpp>
#include <libgnss++/fusion/dd_imu_bridge.hpp>
#include <libgnss++/fusion/fusion_measurement.hpp>
#include <libgnss++/fusion/fusion_process_noise.hpp>
#include <libgnss++/fusion/fusion_types.hpp>
#include <libgnss++/fusion/fusion_update.hpp>
#include <libgnss++/io/imu.hpp>

namespace libgnss {

/**
 * @brief The "loose Kalman bridge" (docs/design.md 1.2, 3): a 15-state
 * error-state EKF that mechanizes 100 Hz IMU samples and opportunistically
 * corrects with whatever the library's existing SPP/RTK processors emit
 * (PositionSolution), i.e. this class sits DOWNSTREAM of
 * SPPProcessor/RTKProcessor rather than re-parsing RINEX itself.
 *
 * The local ENU tangent frame's origin is defined lazily, by the first
 * processGnssSolution() call that provides a usable position: that solution's
 * ECEF position/geodetic lat-lon becomes the frame origin (position_enu =
 * (0,0,0) there), and every later state/measurement is expressed relative to
 * it (flat-Earth simplification, docs/design.md 3.1 -- appropriate for the
 * PPC-Dataset's regional/urban vehicle runs, not for a global-scale run).
 */
class LooseCouplingProcessor {
public:
    struct Config {
        ProcessNoiseConfig process_noise;
        Eigen::Vector3d lever_arm_body = Eigen::Vector3d::Zero();  ///< IMU -> antenna, body FLU

        bool zupt_enable = true;
        double zupt_sigma_mps = 0.5;
        double zupt_max_accel_std = 0.55;
        double zupt_max_gyro_std = 0.030;
        double zupt_max_gyro_median = 0.020;
        // Suppress a stationary-IMU ZUPT after a GNSS Doppler velocity proves
        // the vehicle is moving.  The moving latch remains in force until a
        // later low-speed GNSS velocity releases it; when no GNSS velocity
        // has ever been available, the legacy detector remains enabled.
        bool zupt_gnss_speed_gate_enable = true;
        double zupt_gnss_speed_gate_threshold_mps = 0.5;
        // After the heading latch, a GNSS speed older than this no longer says
        // whether the vehicle stands: the filter's own speed takes its place in
        // the gate. The IMU test alone also passes a car that creeps smoothly
        // through a car park. 0 = the last GNSS speed counts for ever.
        double zupt_gnss_speed_max_age_s = 0.0;
        // The above without its false stand-stills in smooth driving and slow
        // creeping: the IMU has to be steady for 2 s (RestVibration::steady())
        // and the filter's own speed at most 0.5 m/s plus three sigma.
        bool zupt_strict_rest_without_gnss = false;
        // The above believes the filter's own speed for ever, also a wrong one
        // whose sigma is too small. With this a steady IMU overrules it after
        // 3 s if that speed is above 4 m/s, and after 12 s in any case: road
        // vehicles were not that steady at such speeds
        // (docs/navi776_techniques.md). Not for trains or boats.
        bool zupt_rest_overrides_speed = false;

        // process_noise.gyro_noise_density is a table value. Where the gyros
        // are noisier at rest (GyroRestNoise, while RestVibration::steady()),
        // take the measured density instead; never a lower one.
        bool gyro_noise_from_rest = false;

        // A parked vehicle does not turn. After the heading latch, while the
        // ZUPT stationarity test holds and the yaw rate averaged over 0.5 s is
        // within heading_hold_max_rate_radps of the gyro bias:
        //  - the measured yaw rate is not integrated and no update moves the
        //    yaw; its covariance is left alone, so nothing is claimed for it;
        //  - every second at rest gives one measurement of the yaw gyro bias.
        // The rate condition matters: the ZUPT test alone also passes a car that
        // creeps through a turn at 1 deg/s. The limit is not widened for an
        // uncertain bias, which would learn such a turn as bias. False preserves existing users.
        bool heading_hold_at_rest = false;
        double heading_hold_max_rate_radps = 0.05 * 3.14159265358979323846 / 180.0;
        double heading_hold_bias_sigma_radps = 0.01 * 3.14159265358979323846 / 180.0;
        // With heading_hold_at_rest: also at rest, whatever the gyro bias, the
        // vibration and the ZUPT speed gate say, is a vehicle whose yaw rate was
        // constant within its noise for 5 s while the GNSS speed stayed below
        // 3 m/s. A noisy gyro fails the rate condition above half of the time,
        // and a bias that is already wrong by more than the limit always.
        bool heading_hold_steady_rate = false;

        // Measure how far the yaw sigma is from the truth (yawSigmaScale()). The
        // sum of the yaw corrections over 20 s should be as large as the variance
        // they removed says; GNSS errors that last for seconds make it larger.
        // Observes only: state and covariance stay as they are.
        bool yaw_sigma_scale_enable = false;
        // The same for roll and pitch (tiltSigmaScale()): one factor, from the mean
        // of the two ratios.
        bool tilt_sigma_scale_enable = false;

        // Estimate the pitch angle between IMU and vehicle from the direction of
        // travel (mountingPitch()). Observes only. Road vehicles.
        bool mounting_pitch_enable = false;

        bool nhc_enable = false;  ///< off unless platform == vehicle (docs/design.md 3.8)
        // Opt-in vehicle experiment: avoid applying body-velocity constraints
        // while heading is still unobserved. False preserves existing users.
        bool nhc_require_heading_alignment = false;
        // Skip the NHC while the roll or pitch 1-sigma is above this. A long
        // wait for the heading latch leaves the tilt covariance at hundreds of
        // degrees, where the linearized update throws the attitude away.
        // <= 0 disables the gate and preserves existing users.
        double nhc_max_tilt_sigma_rad = 0.0;
        // Least time between two NHC updates. The model error (slip, mounting
        // angle) lasts longer than an IMU sample, so an update per sample
        // counts the same evidence many times. <= 0 updates at every sample.
        double nhc_min_interval_s = 0.0;
        // A GNSS position whose normalized innovation squared per observation
        // exceeds this corrects position and velocity only; attitude and
        // biases are considered, not updated. A wrong FLOAT that claims 0.1 m
        // and is tens of metres off otherwise turns the heading by 10 deg in
        // one update. <= 0 disables this.
        double position_consider_attitude_above_nis_per_observation = 0.0;
        double nhc_sigma_lateral_mps = 0.3;
        // Estimate the IMU's yaw mounting angle with the NHC instead of taking the
        // IMU for aligned with the vehicle: the 16th state, constant, starting from
        // 0 with this 1-sigma. The attitude is then that of the IMU; without it the
        // NHC turns the yaw towards the course.
        bool nhc_estimate_mounting_yaw = false;
        double nhc_mounting_yaw_sigma_rad = 3.0 * 3.14159265358979323846 / 180.0;
        double nhc_sigma_vertical_mps = 0.2;
        // While GNSS is missing, also take zero velocity up and down across the
        // direction of travel, found by mounting_pitch_enable (required), and
        // correct the height and the vertical velocity with it, nothing else. That
        // estimate then learns only while GNSS velocities come.
        bool nhc_vertical_in_outage = false;

        // Alignment.
        double align_static_window_s = 2.0;
        double align_velocity_threshold_mps = 1.0;
        // Heading is latched only once >= align_heading_min_samples GNSS
        // fixes above align_velocity_threshold_mps, all within the trailing
        // align_heading_window_s seconds, agree on course to within
        // align_heading_max_course_scatter_deg (circular standard
        // deviation) -- see fusion_initialization::HeadingAlignmentTracker.
        // A single noisy/unrepresentative epoch (e.g. Doppler picked up
        // during a brief reverse maneuver) can no longer latch heading on
        // its own the way the old one-shot check did.
        double align_heading_window_s = 2.0;
        double align_heading_sigma_deg = 5.0;
        int align_heading_min_samples = 3;
        double align_heading_max_course_scatter_deg = 10.0;

        // Post-alignment recovery: if the recent velocity-update NIS-per-
        // observation (an exponential moving average, reset whenever
        // recovery fires) stays above heading_recovery_nis_threshold for
        // heading_recovery_min_bad_epochs consecutive velocity updates, the
        // current yaw estimate is judged wrong (or stale) and its
        // covariance is re-inflated back to the initial "unobservable"
        // prior -- the nominal attitude itself and the latched/aligned
        // state are left untouched, so the ordinary per-epoch GNSS
        // position/velocity Kalman updates (which already track a turning
        // heading continuously via their normal gain, once given enough
        // covariance to work with) pull the estimate back toward truth,
        // rather than this class forcing a discontinuous override.
        //
        // An earlier version instead tore down heading_aligned_ and forced
        // a fresh HeadingAlignmentTracker re-latch on recovery. Validating
        // on PPC nagoya/run1 (a route with near-continuous turning soon
        // after its initial mis-latch, from a vehicle backing out of a
        // parking space) showed that approach thrashes: the vehicle's
        // heading keeps changing throughout the maneuver, so any freshly
        // re-latched course goes stale again within a few seconds,
        // triggering another hard override on repeat -- each one discarding
        // whatever the gyro-mechanized attitude had already tracked
        // correctly through the turn. Covariance-only inflation avoids that
        // discontinuity while still being what recovers from a latch that
        // passed the multi-epoch consistency check above but was still
        // wrong (e.g. the sustained reverse-out-of-parking course), once
        // genuine forward motion starts disagreeing with it. <= 0 for
        // either knob disables recovery (matches the pre-existing
        // behavior: a latch, once made, is permanent).
        //
        // Disabled (min_bad_epochs=0) by default: PPC nagoya/run1 validation
        // showed the velocity-update NIS, with a nonzero lever arm on a
        // route with frequent turning, is not a reliable per-epoch signal
        // of "yaw is wrong" specifically -- ordinary turning dynamics keep
        // it elevated too (lever-arm x angular-rate coupling amplifies any
        // small residual attitude/IMU/lever-arm-calibration error during
        // every turn, not just a genuinely mislatched yaw), so any
        // threshold/patience tuned tight enough to catch the initial bad
        // latch also fires repeatedly during normal driving and net
        // *hurts* accuracy (empirically: worse roll/pitch/yaw RMSE and
        // H-RMSE than leaving it off). The multi-epoch consistency gate
        // above (align_heading_*) already fixes the dominant failure mode
        // (a single bad epoch permanently mislatching heading); this knob
        // is kept, config-gated off by default, for datasets/tunings where
        // it can be made to help (see the recovery integration test in
        // test_fusion_processor_synthetic.cpp for the mechanism working as
        // intended on a controlled synthetic case).
        double heading_recovery_nis_threshold = 30.0;
        int heading_recovery_min_bad_epochs = 0;
        // Cooldown (in velocity-update epochs) after a recovery fires
        // before it is allowed to fire again. Without this, repeatedly
        // inflating yaw covariance during a stretch where yaw is genuinely
        // unobservable (e.g. constant-velocity cruise, no turning/
        // accelerating) gives each epoch's noisy measurement more freedom
        // to perturb yaw with no corrective information behind it -- an
        // unbounded random walk that gets *worse* over time, not better
        // (observed on the synthetic recovery test when extended well
        // past its acceleration phase into a long cruise). The cooldown
        // caps how often recovery can re-arm, bounding that walk.
        int heading_recovery_cooldown_epochs = 20;

        // NIS gates (<= 0 disables). Applied per fusion_update::applyDenseUpdate.
        double max_position_update_nis_per_observation = 0.0;
        double max_velocity_update_nis_per_observation = 0.0;
        // Carrier DD updates remain shadow-only by default: PPC validation
        // found apparently accepted carrier updates could make the augmented
        // covariance indefinite. Enable only for explicit research ablation.
        bool tight_dd_commit_carrier_updates = false;
        // SSE-PAR external-solution contract: do not feed FLOAT positions
        // back into the independent INS predictor.
        bool position_updates_require_fixed = false;
        double tight_dd_sse_fixed_anchor_max_age_s = 2.0;
        double tight_dd_sse_fixed_anchor_max_nis_per_observation = 10.0;

        // Recovery from a gate "lockout spiral". After this many consecutive
        // position-gate rejections, a trusted FIXED position may perform a
        // deterministic position-only re-anchor. The re-anchor is deliberately
        // not an ungated EKF update: it does not apply to FLOAT/SPP solutions,
        // velocity updates, attitude, or bias states. <= 0 disables this
        // recovery (gate rejections then remain rejected). The application
        // policy uses 30 consecutive FIXED epochs by default; the longer
        // patience is the trust condition for the unbounded default target.
        int max_consecutive_gate_rejections = 30;
        // A trusted FIXED re-anchor may optionally be bounded in local ENU
        // metres by setting a finite positive value. The default +infinity
        // deliberately has no arbitrary distance cap: after the FIXED
        // patience gate, a real outage can leave the inertial position tens
        // or hundreds of metres away even when the returning FIX is accurate.
        // <= 0 disables re-anchoring; a finite value remains available for
        // applications with an independent maximum-jump contract.
        double max_fixed_position_reanchor_m =
            std::numeric_limits<double>::infinity();

        // Recovery from a velocity-gate lockout. After this many consecutive
        // GNSS velocity rejections, a finite/PSD Doppler solution may perform
        // a velocity-only re-anchor. This is deliberately independent of the
        // position patience above: the velocity state is reset to the
        // lever-arm-compensated antenna velocity, while position, attitude,
        // and biases remain untouched. <= 0 disables this recovery.
        int max_consecutive_velocity_gate_rejections = 3;
        // Maximum norm of a velocity-only re-anchor correction in m/s. <= 0
        // disables re-anchoring; a large correction is treated as untrusted.
        double max_gnss_velocity_reanchor_mps = 20.0;

        // Opt-in (velocity_consistency_v1): when the GNSS-course heading is
        // latched, also re-anchor the velocity state to the same epoch's
        // GNSS antenna velocity (the reanchorVelocityFromGnssSolution()
        // reset: lever-arm compensated with the NEW attitude, covariance =
        // GNSS covariance, velocity cross-covariances cleared). The latch
        // rotates only the attitude; velocity and every velocity/attitude/
        // bias correlation were produced by a filter running with an
        // arbitrary pre-latch yaw. False keeps the previous behavior.
        bool reanchor_velocity_on_heading_latch = false;

        // Opt-in (velocity_consistency_v2): lockout-proof recovery of the
        // position NIS gate for the precise (RTK FLOAT/FIXED) class. The
        // consecutive-rejection counter above is shared by every solution
        // class, reset by any accepted update and (for FLOAT/SPP) zeroed by
        // every non-FIXED epoch. A coarse SPP update (sigma metres) can
        // therefore keep passing the gate while every precise FLOAT update
        // (sigma ~0.1 m) is rejected for the whole run, and once the state
        // has drifted beyond the SPP gate as well, nothing is accepted.
        // With a value N > 0, a separate counter counts consecutive gate
        // rejections of FLOAT/FIXED position updates only; SPP/DGPS epochs
        // neither advance nor reset it. A FLOAT/FIXED update accepted by the
        // gate resets it. At N the position-only re-anchor
        // (reanchorPositionFromFixedSolution(): position set from the
        // lever-arm compensated GNSS antenna position, covariance = GNSS
        // covariance + lever-arm attitude term, all position cross-
        // covariances cleared, attitude/velocity/bias untouched) is applied
        // from that FLOAT/FIXED solution, then the counter restarts. <= 0
        // keeps the previous behavior.
        //
        // The re-anchor is additionally refused unless the FLOAT/FIXED
        // position is consistent with the most recent coarse (non-FLOAT/
        // FIXED) GNSS position no older than float_reanchor_max_coarse_age_s:
        // NIS of their difference against both covariances, plus the
        // displacement variance (|velocity| * age)^2, must not exceed
        // max_position_update_nis_per_observation per axis (no gate value
        // means no check). A drifting RTK float (observed: 140 m off while
        // reporting 0.1 m) is otherwise indistinguishable from a recovered
        // one. With no recent coarse position the re-anchor is not taken.
        int float_position_reanchor_after_rejections = 0;
        double float_reanchor_max_coarse_age_s = 1.0;

        // velocity_consistency_v4: post-gap re-anchor. > 0 enables it; the
        // value is the GNSS-absence duration (s) after which the position
        // prior is regarded as unverified. Inertial propagation without any
        // accepted GNSS position update grows the position error through
        // unmodelled terms (attitude/lever/dynamics error) that the 15-state
        // covariance does not carry, so the covariance of the prior is only
        // trustworthy while GNSS keeps verifying it. When a FLOAT/FIXED
        // position update is rejected by the NIS gate and the last accepted
        // GNSS position update of any class is older than this value, the
        // rejection is attributed to the prior (the only element that was
        // propagated unverified) rather than to the measurement, whose
        // reported covariance has been checked against the same epoch's SPP
        // (RTKConfig::ReportedCovarianceMode::SPP_CONSISTENCY_SCALED), and
        // the position-only re-anchor above is applied at once. The coarse
        // cross-check of float_position_reanchor_after_rejections cannot be
        // used here by construction (no coarse position is current after a
        // gap). Steady-state rejections (a recent update was accepted) are
        // untouched. <= 0 keeps the previous behavior.
        double position_reanchor_after_gnss_gap_s = 0.0;

        // velocity_consistency_v8 (l): when true, the FLOAT/FIXED re-anchors
        // of float_position_reanchor_after_rejections (v2) and
        // position_reanchor_after_gnss_gap_s (v4) refuse a solution whose
        // PositionSolution::float_prefit_gate_exceeded is set (its own update
        // prefit residual failed the RTK processor's configured float prefit
        // gate). The NIS gate then stands as the decision for that epoch; the
        // rejection streak and the gap are unchanged. The FIXED-patience
        // re-anchor (max_consecutive_gate_rejections) is not affected. false
        // keeps the previous behavior bit-for-bit.
        bool reanchor_requires_prefit_gate_pass = false;

        // velocity_consistency_v5: direction test at the heading latch. The
        // GNSS course over ground is the direction of travel, which equals the
        // body +X axis only when the vehicle moves forward. When true, the
        // filter integrates a signed longitudinal body velocity from the IMU
        // (v_long += a_x * dt with a_x = [(accel_raw - accel_bias) +
        // R_bn^T * (0, 0, -g)]_x, i.e. the body-forward kinematic
        // acceleration, which depends on roll/pitch but not on the unknown
        // yaw) and zeroes it whenever the ZUPT stationarity condition
        // (gnssSpeedGateAllowsZupt() && detectStationary(), evaluated whether
        // or not zupt_enable is set) holds. v_long is invalid after
        // (re)initialization until that condition first holds. At the heading
        // latch, a valid v_long < 0 means the vehicle moves backward and the
        // latched heading is the tracker's mean course + 180 deg. Latch time,
        // sigma and velocity re-anchoring are unchanged. False keeps the
        // previous behavior bit-for-bit.
        bool heading_latch_direction_test = false;

        // velocity_consistency_v10 (docs/online_pva_candidate_v11.md). While the
        // heading is not latched the yaw is unobservable (sigma 180 deg, the
        // error-state linearization about an arbitrary nominal yaw is invalid),
        // and the measurement updates spread their innovation into roll/pitch
        // and both IMU biases; the latch resets only the yaw, so the tilt and
        // bias learned in that regime stay, with a tight and wrong covariance.
        // When true, every measurement update of this filter (position,
        // velocity, ZUPT, NHC) made while heading_aligned_ is false is a
        // Schmidt-Kalman consider update for the attitude and both bias
        // states: their gain rows are zero, so they are left unchanged, and
        // the covariance is updated in Joseph form (consistent for any gain).
        // Updates after the latch are unchanged. False keeps the previous
        // behavior bit-for-bit.
        //
        // Because nothing corrects the attitude or the biases until the
        // latch, the filter also re-aligns itself while it stands still
        // before the latch: once the current stand-still (ZUPT
        // stationarity) spans 2 s, and then every 1 s, the gyro bias, the
        // tilt and the accel bias are set from the mean raw IMU sample of
        // that stand-still, as the static alignment sets them; the yaw is
        // kept. A start-up transient in the 2 s alignment window otherwise
        // integrates into the tilt for the whole stand-still
        // (docs/smartpnt_prelatch_realign_holdout.md).
        bool consider_attitude_and_biases_before_heading_latch = false;

        // Keep the filter near the GNSS positions while the heading is not
        // latched, unless GNSS velocities have kept coming for 3 s without a gap
        // of over 3 s. Five parts:
        //  - the speed for the ZUPT speed gate comes from the last two
        //    positions. Without it the gate stays open (or
        //    holds an old value), and the IMU test alone calls a smoothly
        //    driving car stationary about a third of the time: false zero
        //    velocities and false re-alignments;
        //  - the velocity is set from the last two positions, if it agrees with
        //    the one before within 10 m/s, else to the last that did;
        //  - when the updated state misses two solutions in a row, or the first
        //    one after a gap of over 3 s, by more than 10 m, the position is set
        //    to the solution;
        //  - roll, pitch and the gyro bias follow gravity (time constant 40 s):
        //    the specific force less the forward and the centripetal
        //    acceleration, from that speed and the yaw rate. Body x has to be
        //    the driving direction;
        //  - from 1.5 s after the last solution the state moves on at the last
        //    horizontal velocity, not by the accelerometers.
        //    While GNSS velocities kept coming, from 10 s on.
        // Nothing changes from the latch on. False preserves existing users.
        bool prelatch_position_guard = false;

        // Heading without a Doppler velocity; needs prelatch_position_guard.
        // While that guard acts, the course between successive FIXED or FLOAT
        // positions is compared with the heading that the gyro carries. Ten
        // differences within 20 s, at 3 m/s or more and within 5 deg of their
        // mean, latch the heading. Then the velocity from the last three
        // positions stands in for the Doppler velocity, with a wide sigma if one
        // of them is coarser than FLOAT. One that is more than 3 m/s from the
        // state's own is left out, up to nine times in a row. After ten in a row
        // that the state misses by more than 10 m it returns to the positions.
        // After a position above position_consider_attitude_above_nis_per_observation
        // the lateral constraint leaves attitude and biases alone until the next
        // good position, 30 s at most: that position has moved the velocity, and
        // the constraint would turn the heading to it. A rest before the latch
        // measures the yaw gyro bias (heading_hold_at_rest), to 0.1 deg/s.
        // For 5 s after such a position the ones that are not FIXED weigh less:
        // FLOAT ones get another 0.7 m (1.4 m in height), and those less than 1 s
        // apart count together as one per second.
        bool heading_from_positions = false;
        // Positions that are not FIXED share their error for 2 s, at rest for
        // 60 s: their covariance grows by that time over the epoch interval.
        bool correlated_position_errors = false;
        // After the heading latch, lowers the sigma of a Doppler velocity to
        // twice the scatter of Doppler less IMU over the last 5 s (0.1 m/s at
        // least), per axis, where that is less than the reported one.
        bool velocity_sigma_from_imu = false;

        /// Upper bound of the roll and pitch sigma at the heading latch from the
        /// Doppler velocity; 0 = none. The consider updates before the latch let
        /// that sigma grow without limit (hundreds of degrees in a long stop),
        /// although gravity levels the attitude at every stand-still. The first
        /// tight velocity after the latch can then turn the vehicle upside down.
        double latch_max_tilt_sigma_rad = 0.0;
        /// Where that bound applies: true scales roll and pitch down with their
        /// correlations unchanged, false (default) sets the correlations to zero.
        bool latch_tilt_limit_keeps_correlations = false;
        /// The re-alignment over a stand-still before the latch
        /// (consider_attitude_and_biases_before_heading_latch) also sets the
        /// covariance of what it measures: tilt 1 deg and accel bias as after the
        /// static alignment, gyro bias 0.1 deg/s, correlations zero. False
        /// (default) sets the values alone: the sigma of the initial gyro bias,
        /// 0.57 deg/s, then adds to the tilt sigma for as long as the stop lasts.
        bool prelatch_realign_resets_covariance = false;
        /// The heading latch from the Doppler velocity turns the attitude by up to
        /// 180 deg. True turns the covariance of position and velocity with it.
        /// False (default) leaves their correlations with tilt and biases along the
        /// old heading: the first updates then correct the tilt the wrong way.
        bool heading_latch_turns_covariance = false;
        /// Above 0, the heading latch from the Doppler velocity waits until the
        /// velocities of the last 10 s give the course to this 1-sigma
        /// (fusion_initialization::CourseOffsetTracker), and follows a turn by the
        /// gyro. 0 (default) latches on align_heading_min_samples courses that
        /// agree, however slow the vehicle and coarse the velocity.
        double heading_latch_max_course_sigma_deg = 0.0;

        /// With a GNSS velocity at most 1 s old, a position above
        /// position_consider_attitude_above_nis_per_observation corrects the
        /// position alone. A FIX that ends metres of FLOAT error would otherwise
        /// kick the velocity, and the next Doppler velocities would take that
        /// kick for a tilt.
        bool gross_position_keeps_velocity = false;

        /// Re-anchor the position after 3 FIXED rejections in a row instead of
        /// max_consecutive_gate_rejections once no position was accepted for
        /// this long; 0 = off. After an outage the covariance can be far too
        /// small for the drift, and a FLOAT in between restarts the count (at one).
        double fixed_reanchor_after_outage_s = 0.0;

        /// The first position after this long without an accepted one starts a
        /// return if it is above
        /// position_consider_attitude_above_nis_per_observation, which this
        /// needs. The return lasts until a position is below that. Once a run of
        /// positions of any class agrees with its own Doppler velocity
        /// (ReturnRunTracker), position and velocity are set to them, whatever
        /// the innovation gates say; 0 = off. The covariance
        /// of a long outage does not hold all of its drift, and the gate then
        /// refuses good positions, or lets the filter share the miss between
        /// position, velocity and attitude.
        double outage_return_after_s = 0.0;

        // Reverse-start check (docs/imu_fusion.md#reverse-starts). The latch
        // takes the GNSS course, which is the body heading only when the
        // vehicle moves forward. When true, DirectionEvidence compares the raw
        // IMU with the GNSS velocity since the last stand-still under both
        // directions; once "reverse" is clearly the likelier, at the latch or
        // within its horizon after it, the attitude is turned by 180 deg about
        // up, the yaw sigma reset to align_heading_sigma_deg and the velocity
        // re-anchored. False keeps the previous behavior bit-for-bit.
        bool heading_latch_direction_check = false;
        DirectionEvidence::Config heading_latch_direction_check_config;
    };

    explicit LooseCouplingProcessor(const Config& config);

    /** @brief 100 Hz mechanization + process-noise propagation + ZUPT/NHC gating. */
    void processImuSample(const ImuSample& sample_body_flu);

    /** @brief Opportunistic GNSS position/velocity update. */
    void processGnssSolution(const PositionSolution& solution);

    /** @brief GNSS velocity of an epoch without a position. Does nothing before the heading latch. */
    void processGnssVelocity(const PositionSolution& velocity);

    struct TightlyCoupledDDResult {
        dd_imu_bridge::UpdateResult update;
        dd_imu_bridge::PartialARResult partial_ar;
        dd_imu_bridge::SSEPartialARResult sse_partial_ar;
        dd_imu_bridge::SoftResetAction reset_action =
            dd_imu_bridge::SoftResetAction::REJECTED;
    };

    /** Apply real DD code/carrier rows to the live INS state and ambiguities.
     * The optional position solution is used only for innovation-gated soft
     * recovery; a valid propagated nominal state is never hard-overwritten.
     */
    TightlyCoupledDDResult processTightlyCoupledDD(
        const std::vector<dd_imu_bridge::DDObservation>& observations,
        const PositionSolution* recovery_solution = nullptr);

    const FusionState& state() const { return state_; }

    bool isInitialized() const { return initialized_; }
    bool isOriginSet() const { return origin_set_; }
    bool hasHealthyFixedAnchor() const;
    Eigen::Matrix3d ecefToLocalEnuRotation() const;
    /** @brief True once a heading latch has been made (see class doc: this alone does NOT mean the
     *  latch is trustworthy -- use isHeadingConverged() for a real health signal). */
    bool isHeadingAligned() const { return heading_aligned_; }
    /** @brief Re-alignments over a stand-still before the latch (consider_attitude_and_biases_before_heading_latch). */
    std::size_t prelatchRealignCount() const { return prelatch_realign_count_; }
    /** @brief Position and velocity re-anchors before the latch (prelatch_position_guard). */
    std::size_t prelatchReanchorCount() const { return prelatch_reanchor_count_; }
    /** @brief Headings latched from positions (heading_from_positions). */
    std::size_t positionHeadingLatchCount() const { return track_latch_count_; }
    /** @brief GNSS velocities whose sigma Config::velocity_sigma_from_imu lowered. */
    std::size_t loweredVelocitySigmaCount() const { return lowered_velocity_sigmas_; }
    /** @brief IMU steps whose yaw variance was capped at the unknown-yaw level before the latch
     *  (consider_attitude_and_biases_before_heading_latch). */
    std::size_t prelatchYawVarianceCapCount() const { return prelatch_yaw_variance_caps_; }
    /**
     * @brief Real heading-health metric, replacing the old always-"aligned"
     * flag: true only while heading_aligned_ AND the recent velocity-update
     * innovation (NIS-per-observation EMA) stays below
     * Config::heading_recovery_nis_threshold, i.e. the current yaw latch is
     * still being corroborated by GNSS velocity, not just "a latch happened
     * at some point in the past."
     */
    bool isHeadingConverged() const {
        return heading_aligned_ &&
               (config_.heading_recovery_nis_threshold <= 0.0 ||
                velocity_nis_ema_ <= config_.heading_recovery_nis_threshold);
    }

    /** @brief Convert the fused ENU state back into the library's PositionSolution shape. */
    PositionSolution toPositionSolution() const;

    /**
     * @brief Convert the fused state to an antenna-frame PositionSolution.
     *
     * Unlike toPositionSolution(), whose position and velocity are the IMU
     * origin by contract, this output applies the configured body-FLU
     * IMU-to-antenna lever arm.  Position uses p + R*r and velocity uses
     * v + R*(omega x r), where omega is the latest bias-corrected gyro
     * sample.  Both reported covariances are H*P*H^T using the same
     * lever-arm Jacobians as the GNSS position/velocity measurement models.
     * The method is intended for external fused .pos/KML products; internal
     * propagated-solution consumers must continue to use toPositionSolution().
     */
    PositionSolution toAntennaPositionSolution() const;

    /**
     * @brief Phase 1 GNSS/IMU coupling (docs/design.md): current best-
     * estimate ANTENNA-frame ECEF position + covariance, lever-arm
     * compensated, for feeding into e.g. RTKProcessor::
     * setExternalPositionPrior() ahead of a KINEMATIC epoch's time update.
     * Uses the same h(x) = position_enu + R*lever_arm model as
     * fusion_measurement::buildGnssPositionUpdate(), so the reported
     * covariance is the position update's own H P H^T (projecting [dp;
     * dtheta] through the lever-arm Jacobian), not just the raw POSITION
     * error-state block -- i.e. it already reflects attitude uncertainty's
     * contribution via the lever arm.
     *
     * Returns false (leaving ecef_pos/ecef_cov untouched) when the filter
     * has no ECEF anchor yet (isOriginSet() == false).
     */
    bool predictedAntennaPositionEcef(Eigen::Vector3d& ecef_pos, Eigen::Matrix3d& ecef_cov) const;

    /**
     * @brief Phase 1b GNSS/IMU coupling (docs/imu_fusion.md): the same
     * velocity-update NIS-per-observation exponential moving average that
     * backs isHeadingConverged()'s health check, exposed directly so a
     * caller (e.g. gnss_fuse.cpp's INS position-prior injection) can gate on
     * a tighter/looser threshold than heading_recovery_nis_threshold without
     * this class needing to know about that caller's policy. 0.0 before the
     * first velocity update (i.e. reads as "healthy" until proven otherwise,
     * matching isHeadingConverged()'s own treatment of the EMA).
     */
    double getVelocityNisEma() const { return velocity_nis_ema_; }

    /** Position-state injection from the most recent accepted GNSS position
     * update, before any same-epoch velocity update. Used by offline
     * GNSS/IMU time-offset scoring; false means no position update applied.
     */
    bool lastGnssPositionUpdateApplied() const {
        return last_gnss_position_update_applied_;
    }
    const Eigen::Vector3d& lastGnssPositionCorrectionEnu() const {
        return last_gnss_position_correction_enu_;
    }
    /** True when the last position correction was a fixed-solution re-anchor. */
    bool lastGnssPositionReanchored() const { return last_gnss_position_reanchored_; }
    /** True when the last solution would have been re-anchored but
     * reanchor_requires_prefit_gate_pass refused it. */
    bool lastGnssPositionReanchorRefusedByPrefitGate() const {
        return last_gnss_position_reanchor_refused_by_prefit_gate_;
    }
    /** True when the last velocity correction was a bounded Doppler re-anchor. */
    bool lastGnssVelocityReanchored() const {
        return last_gnss_velocity_reanchored_;
    }
    const Eigen::Vector3d& lastGnssVelocityCorrectionEnu() const {
        return last_gnss_velocity_correction_enu_;
    }

    /** Number of applied loose-coupling ZUPT updates (diagnostic). */
    std::size_t zuptUpdateCount() const { return zupt_updates_; }
    /// Config::gyro_noise_from_rest, rad/s/sqrt(Hz); 0 while unknown.
    double gyroNoiseDensityAtRest() const { return gyro_rest_noise_.density(); }

    /** Signed longitudinal body velocity integrated for the heading-latch
     * direction test (Config::heading_latch_direction_test); 0 while the
     * option is off. Only meaningful when longitudinalVelocityValid(). */
    double longitudinalVelocityMps() const { return v_long_; }
    bool longitudinalVelocityValid() const { return v_long_valid_; }
    /** velocity_consistency_v6: the next static-window initialization sets
     * the nominal gyro bias to this value instead of the window mean (the
     * seed is consumed by that initialization). Attitude, accel bias and all
     * covariances are those of the unseeded initialization. A second call
     * before the initialization replaces the pending seed. */
    void seedGyroBiasForNextInitialization(const Eigen::Vector3d& gyro_bias) {
        pending_gyro_bias_seed_ = gyro_bias;
    }
    /** True while a seed is waiting for the next initialization. */
    bool hasPendingGyroBiasSeed() const { return pending_gyro_bias_seed_.has_value(); }
    /** True when the most recent initialization used a seeded gyro bias. */
    bool lastInitializationGyroBiasSeeded() const { return last_init_gyro_bias_seeded_; }
    /** Window-mean gyro bias of the most recent initialization that applied a
     * seed (the value the seed replaced); NaN before any seeded one. */
    const Eigen::Vector3d& lastInitializationWindowGyroBias() const {
        return last_init_window_gyro_bias_;
    }
    /** True when the most recent heading latch used course + 180 deg. */
    bool lastLatchDirectionFlipped() const { return last_latch_direction_flipped_; }
    /** Number of heading latches that used course + 180 deg. */
    std::size_t latchDirectionFlipCount() const { return latch_direction_flip_count_; }
    /** v_long at the most recent heading latch (NaN before any latch or when
     * the option is off / v_long was not valid). */
    double lastLatchLongitudinalVelocityMps() const { return last_latch_v_long_mps_; }
    /** Reverse-start check: 180 deg turns it made. */
    std::size_t latchDirectionCheckFlipCount() const { return latch_direction_check_flip_count_; }
    /** Reverse-start check: log-likelihood ratio (positive: reverse) at its
     * most recent decision, NaN before one. */
    double lastLatchDirectionLlr() const { return last_latch_direction_llr_; }
    /** Factor (>= 1) by which the yaw 1-sigma is too small, judged from the yaw
     * corrections since the heading latch. 1 before it, or with
     * Config::yaw_sigma_scale_enable off. */
    double yawSigmaScale() const;
    /** The same for the roll and pitch 1-sigma, with Config::tilt_sigma_scale_enable. */
    double tiltSigmaScale() const;
    /** Heading of the IMU minus heading of the vehicle (rad, compass sense) and
     * its 1-sigma; 0 and the prior without Config::nhc_estimate_mounting_yaw. */
    double mountingYawRad() const { return mounting_yaw_rad_; }
    /** Pitch of the IMU minus pitch of the vehicle, with Config::mounting_pitch_enable. */
    const MountingPitchEstimator& mountingPitch() const { return mounting_pitch_; }
    double mountingYawSigmaRad() const { return std::sqrt(mounting_variance_rad2_); }

private:
    Config config_;
    FusionState state_;
    Eigen::Matrix<double, 15, 1> error_state_ = Eigen::Matrix<double, 15, 1>::Zero();
    bool initialized_ = false;
    bool origin_set_ = false;
    bool heading_aligned_ = false;

    Eigen::Vector3d origin_ecef_ = Eigen::Vector3d::Zero();
    double origin_lat_ = 0.0;
    double origin_lon_ = 0.0;
    double origin_height_ = 0.0;

    std::vector<ImuSample> static_window_;
    std::deque<ImuSample> zupt_window_;
    // Stand-still before the latch (consider_attitude_and_biases_before_heading_latch).
    void realignOverPrelatchStandStill(const GNSSTime& time);
    void updatePrelatchDisplacement(const PositionSolution& solution, const Eigen::Vector3d& antenna_position_enu,
                                    const Eigen::Matrix3d& position_covariance_enu);
    void coastBeforeHeadingLatch(double dt);
    void setPrelatchVelocity();
    void processGnssSolutionImpl(const PositionSolution& solution);
    fusion_update::FusionUpdateResult applyGnssVelocity(const PositionSolution& solution,
                                                        const Eigen::Vector3d& antenna_velocity_enu,
                                                        const Eigen::Matrix3d& velocity_covariance_enu,
                                                        bool& velocity_solution_quality_ok);
    // Config::heading_from_positions.
    struct TrackPoint {
        GNSSTime time;
        bool precise = false;  // FIXED or FLOAT
        Eigen::Vector3d position_enu = Eigen::Vector3d::Zero();
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        double heading_rad = 0.0;  // of body x
    };
    bool addTrackPoint(const PositionSolution& solution);
    void latchHeadingFromTrack();
    void reanchorToTrackIfFar();
    std::deque<TrackPoint> track_;  // the last three positions, about 1 s apart
    std::deque<std::pair<GNSSTime, double>> track_offsets_;  // course minus heading
    bool have_track_velocity_ = false;
    Eigen::Vector3d track_velocity_enu_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d track_velocity_covariance_ = Eigen::Matrix3d::Zero();
    int track_far_epochs_ = 0;
    int track_velocity_rejections_ = 0;
    std::size_t track_latch_count_ = 0;
    bool dopplerIsOld(const GNSSTime& time) const;
    bool measuring_rest_bias_ = false;
    bool gross_position_ = false;  // the last position; see position_consider_attitude_above_nis_per_observation
    bool had_gross_position_ = false;
    // Config::velocity_sigma_from_imu.
    Eigen::Matrix3d loweredVelocityCovariance(const GNSSTime& time, const Eigen::Vector3d& innovation_enu,
                                              const Eigen::Matrix3d& covariance_enu);
    struct VelocityOffset {
        GNSSTime time;
        Eigen::Vector3d offset_enu;
    };
    Eigen::Vector3d imu_velocity_enu_ = Eigen::Vector3d::Zero();  // integrated, never corrected
    std::deque<VelocityOffset> velocity_offsets_;
    std::size_t lowered_velocity_sigmas_ = 0;
    GNSSTime gross_position_time_;
    bool have_last_position_ = false;
    GNSSTime last_position_time_;
    void levelBeforeHeadingLatch(const ImuSample& measured, double dt, ImuSample& propagated);
    void reanchorPrelatchIfFar(const Eigen::Vector3d& antenna_position_enu,
                               const Eigen::Matrix3d& position_covariance_enu);
    Eigen::Vector3d prelatch_still_gyro_sum_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d prelatch_still_accel_sum_ = Eigen::Vector3d::Zero();
    double prelatch_still_count_ = 0.0;
    GNSSTime prelatch_still_start_;
    GNSSTime prelatch_last_realign_;
    bool prelatch_realigned_ = false;
    std::size_t prelatch_realign_count_ = 0;
    // Last GNSS position before the latch and the velocity between the last
    // two (Config::prelatch_position_guard).
    bool have_prelatch_position_ = false;
    bool have_prelatch_displacement_ = false;
    bool prelatch_new_velocity_ = false;  // from the present solution
    bool have_prelatch_speed_ = false;
    double prelatch_speed_mps_ = 0.0;
    double prelatch_acceleration_mps2_ = 0.0;
    bool prelatch_after_gap_ = false;         // the present solution is the first after a gap
    Eigen::Vector3d prelatch_displacement_velocity_enu_ = Eigen::Vector3d::Zero();
    GNSSTime prelatch_position_time_;
    Eigen::Vector3d prelatch_position_enu_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d prelatch_position_covariance_ = Eigen::Matrix3d::Zero();
    Eigen::Vector3d prelatch_velocity_enu_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d prelatch_velocity_covariance_ = Eigen::Matrix3d::Zero();
    int prelatch_far_epochs_ = 0;
    bool have_prelatch_doppler_ = false;
    bool prelatch_guard_acts_ = false;
    GNSSTime prelatch_doppler_time_;
    GNSSTime prelatch_doppler_start_;  // of a series without a gap of over 3 s
    std::size_t prelatch_reanchor_count_ = 0;
    std::size_t prelatch_yaw_variance_caps_ = 0;
    Eigen::Vector3d last_angular_rate_body_ = Eigen::Vector3d::Zero();
    bool has_gnss_velocity_ = false;
    double last_gnss_velocity_speed_mps_ = 0.0;
    GNSSTime last_gnss_velocity_time_;
    RestVibration rest_vibration_;  // Config::zupt_gnss_speed_max_age_s, gyro_noise_from_rest
    GyroRestNoise gyro_rest_noise_;  // Config::gyro_noise_from_rest
    std::size_t zupt_updates_ = 0;

    // velocity_consistency_v6 gyro-bias seed for the next initialization.
    std::optional<Eigen::Vector3d> pending_gyro_bias_seed_;
    bool last_init_gyro_bias_seeded_ = false;
    Eigen::Vector3d last_init_window_gyro_bias_ =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

    // Heading-latch direction test (Config::heading_latch_direction_test).
    double v_long_ = 0.0;
    bool v_long_valid_ = false;
    bool last_latch_direction_flipped_ = false;
    std::size_t latch_direction_flip_count_ = 0;
    double last_latch_v_long_mps_ = std::numeric_limits<double>::quiet_NaN();

    // Reverse-start check (Config::heading_latch_direction_check).
    DirectionEvidence direction_evidence_;
    std::size_t latch_direction_check_flip_count_ = 0;
    double last_latch_direction_llr_ = std::numeric_limits<double>::quiet_NaN();

    int position_consecutive_gate_rejections_ = 0;
    int velocity_consecutive_gate_rejections_ = 0;
    int float_class_consecutive_gate_rejections_ = 0;
    bool have_coarse_position_ = false;
    GNSSTime coarse_position_time_;
    bool have_position_update_time_ = false;
    GNSSTime last_position_update_time_;
    Eigen::Vector3d coarse_antenna_position_enu_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d coarse_position_covariance_enu_ = Eigen::Matrix3d::Zero();
    bool last_gnss_position_update_applied_ = false;
    bool last_gnss_position_reanchored_ = false;
    bool last_gnss_position_reanchor_refused_by_prefit_gate_ = false;
    bool last_gnss_velocity_reanchored_ = false;
    Eigen::Vector3d last_gnss_position_correction_enu_ =
        Eigen::Vector3d::Zero();
    Eigen::Vector3d last_gnss_velocity_correction_enu_ =
        Eigen::Vector3d::Zero();
    std::unique_ptr<dd_imu_bridge::DDIMUBridge> dd_imu_bridge_;
    Eigen::Matrix<double, 15, 15> dd_transition_since_update_ =
        Eigen::Matrix<double, 15, 15>::Identity();

    // Robust heading alignment + post-latch health/recovery (see Config's
    // align_heading_*/heading_recovery_* doc comments and
    // fusion_initialization::HeadingAlignmentTracker).
    fusion_initialization::HeadingAlignmentTracker heading_tracker_;
    fusion_initialization::CourseOffsetTracker course_offsets_;
    bool outage_return_ = false;  // Config::outage_return_after_s
    fusion_initialization::ReturnRunTracker return_run_;
    double velocity_nis_ema_ = 0.0;
    int consecutive_bad_heading_epochs_ = 0;
    int recovery_cooldown_remaining_epochs_ = 0;
    bool has_fixed_anchor_ = false;
    GNSSTime last_fixed_anchor_time_;
    double last_fixed_anchor_nis_per_observation_ =
        std::numeric_limits<double>::infinity();

    void initializeFromStaticWindow();
    bool detectStationary() const;
    // Config::heading_hold_at_rest.
    void updateHeadingHold(const ImuSample& sample_body_flu);
    void observeYawGyroBiasAtRest(const ImuSample& sample_body_flu);
    bool holding_heading_ = false;  ///< from the sample being processed up to the next one
    std::deque<std::pair<GNSSTime, double>> yaw_rate_window_;  // measured rate, the last 0.5 s
    double yaw_rate_window_sum_ = 0.0;
    GNSSTime rest_block_start_;
    double rest_block_sum_ = 0.0;
    int rest_block_count_ = 0;
    // Config::heading_hold_steady_rate.
    bool yawRateIsSteady(const ImuSample& sample_body_flu, double mean_rate);
    struct YawRateBlock {
        double mean = 0.0;
        double white_sigma = 0.0;  // of one sample, from the sample-to-sample differences
        int count = 0;
    };
    std::deque<YawRateBlock> yaw_rate_blocks_;  // complete blocks of 1 s, the last 5
    GNSSTime yaw_rate_block_start_;
    GNSSTime yaw_rate_last_time_;
    double yaw_rate_last_ = 0.0;
    double yaw_rate_block_sum_ = 0.0;
    double yaw_rate_block_difference_sum_ = 0.0;
    int yaw_rate_block_count_ = 0;
    double steady_white_sigma_ = 0.0;
    bool gnssSpeedGateAllowsZupt() const;
    bool ownSpeedAllowsRest() const;
    /// False while config_.nhc_max_tilt_sigma_rad > 0 and roll or pitch is less certain than it.
    bool nhcTiltConverged() const;
    /// True if config_.nhc_min_interval_s has passed since the last NHC update.
    bool nhcIntervalElapsed(const GNSSTime& time) const;
    bool nhc_applied_ = false;
    GNSSTime nhc_last_update_;
    double mounting_yaw_rad_ = 0.0;
    MountingPitchEstimator mounting_pitch_;
    /// Neither a GNSS velocity nor a position for a while (Config::nhc_vertical_in_outage).
    bool gnssIsMissing(const GNSSTime& time) const;
    bool gnssVelocityIsRecent(const GNSSTime& time) const;
    double mounting_variance_rad2_ = 0.0;
    Eigen::Matrix<double, 15, 1> mounting_cross_covariance_ = Eigen::Matrix<double, 15, 1>::Zero();
    void updateSigmaScales(const GNSSTime& time);
    void resetSigmaScales();
    bool yaw_block_started_ = false;
    GNSSTime yaw_block_start_;
    double yaw_block_correction_rad_ = 0.0;        // sum of the corrections in the block
    double yaw_block_variance_removed_rad2_ = 0.0;  // what the covariance expects of its square
    double yaw_scale_weighted_sum_ = 0.0;
    double yaw_scale_weight_ = 0.0;
    Eigen::Vector2d tilt_block_correction_rad_ = Eigen::Vector2d::Zero();  // the same for roll and pitch
    Eigen::Vector2d tilt_block_variance_removed_rad2_ = Eigen::Vector2d::Zero();
    double tilt_scale_weighted_sum_ = 0.0;
    double tilt_scale_weight_ = 0.0;
    fusion_update::FusionUpdateResult applyUpdateAndInject(
        const fusion_measurement::FusionMeasurementSystem& system, double max_nis_per_observation,
        int& consecutive_gate_rejections, bool consider_attitude_and_biases = false,
        bool consider_velocity = false, unsigned also_consider_mask = 0);
    /// True if the position innovation is above
    /// config_.position_consider_attitude_above_nis_per_observation.
    bool positionInnovationIsGross(const fusion_measurement::FusionMeasurementSystem& system) const;
    bool floatPositionConsistentWithCoarse(const GNSSTime& time,
                                           const Eigen::Vector3d& antenna_position_enu,
                                           const Eigen::Matrix3d& position_covariance_enu) const;
    bool reanchorPositionFromFixedSolution(const Eigen::Vector3d& antenna_position_enu,
                                           const Eigen::Matrix3d& position_covariance_enu);
    bool reanchorVelocityFromGnssSolution(
        const Eigen::Vector3d& antenna_velocity_enu,
        const Eigen::Matrix3d& velocity_covariance_enu);
    void setVelocityFromGnss(const Eigen::Vector3d& antenna_velocity_enu,
                             const Eigen::Matrix3d& velocity_covariance_enu);
    /// Config::outage_return_after_s, once per GNSS position; true if it moved the state.
    bool returnAfterOutage(const PositionSolution& solution, const Eigen::Vector3d& antenna_position_enu,
                           const Eigen::Matrix3d& position_covariance_enu, bool gross);
    void injectAndReset();
    void updateHeadingHealthAndMaybeRecover(const fusion_update::FusionUpdateResult& velocity_result);
    void inflateYawUncertainty();
};

}  // namespace libgnss
