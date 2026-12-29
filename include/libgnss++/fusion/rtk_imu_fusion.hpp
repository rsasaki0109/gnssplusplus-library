#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Dense>

#include <libgnss++/algorithms/rtk.hpp>
#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/solution.hpp>
#include <libgnss++/core/types.hpp>
#include <libgnss++/fusion/fusion_processor.hpp>
#include <libgnss++/fusion/preintegration.hpp>
#include <libgnss++/fusion/tight_coupling_processor.hpp>
#include <libgnss++/io/imu.hpp>

namespace libgnss {

/// The first seconds after the RTK has restarted from the code position
/// (Config::output_filter_reseed_settle_s): a position far from the code
/// position of the epoch is replaced by it.
class RtkReseedSettling {
public:
    static constexpr double kMaxHorizontalDifferenceM = 6.0;

    /// One valid RTK epoch. `reseeded`: the RTK restarts after this epoch.
    /// True if `solution` was changed.
    bool apply(bool reseeded, double settle_s, const PositionSolution& spp, PositionSolution& solution);

private:
    bool have_reseed_ = false;
    GNSSTime reseed_time_;
};

/**
 * Epoch-synchronous RTK + IMU fusion: the per-epoch pipeline behind
 * `gnss fuse --base`.
 *
 * Owns the RTK filter (RTKProcessor), the main loose ESKF
 * (LooseCouplingProcessor), the optional independent output filter, the M1
 * INS time-update preintegrator and the M3 closed-loop INS
 * (TightCouplingProcessor), and wires them together exactly as `gnss fuse`
 * does. The caller owns file I/O and time alignment: for each rover epoch it
 * feeds every IMU sample up to the rover time through processImuSample()
 * (body FLU, after any axis remap), then calls processEpoch() with a base
 * epoch already aligned to the rover time (exact or interpolated).
 *
 * This is not OnlineRtkImuProcessor: that class takes received events in
 * arrival order and does its own queueing, base selection and resets.
 * Calls are serialized by the caller; the object is not thread-safe.
 */
class RtkImuFusionProcessor {
public:
    struct Config {
        /// Main loose ESKF configuration (`gnss fuse` fusion flags). The
        /// output filter, the preintegrator and the closed-loop INS take
        /// their process noise, lever arm and ZUPT/NHC settings from it.
        LooseCouplingProcessor::Config fusion_config;
        /// --independent-output-filter: write the output stream from a
        /// second loose ESKF fed the RTK position and the epoch SPP Doppler
        /// velocity (consider update before the heading latch). It never
        /// feeds the RTK filter or the closed-loop INS.
        bool independent_output_filter = false;
        /// --output-lateral-constraint: after its heading latch the output
        /// filter takes zero sideways velocity once per 0.1 s (a car does not
        /// slide), when roll and pitch are known to 1 deg, and a GNSS position
        /// beyond 3 sigma no longer corrects its attitude and biases. Sideways only: the vertical half of the NHC
        /// (fusion_config.nhc_enable) assumes the IMU frame is level with the
        /// direction of travel and tilts the pitch when it is not. The main
        /// ESKF, the closed-loop INS and the RTK stream are unchanged.
        bool output_filter_lateral_constraint = false;
        /// --output-heading-hold: Config::heading_hold_at_rest on the output
        /// filter alone.
        bool output_filter_heading_hold = false;
        /// --output-heading-hold-steady-rate: Config::heading_hold_steady_rate.
        bool output_filter_heading_hold_steady_rate = false;
        /// With output_filter_lateral_constraint: nhc_estimate_mounting_yaw.
        bool output_filter_mounting_yaw = false;
        /// With output_filter_lateral_constraint: while GNSS is missing, also zero velocity
        /// across the direction of travel (Config::nhc_vertical_in_outage).
        bool output_filter_outage_vertical = false;
        /// --output-prelatch-guard: Config::prelatch_position_guard on the
        /// output filter alone.
        bool output_filter_prelatch_guard = false;
        bool output_filter_heading_from_positions = false;  // needs the guard
        // FLOAT positions reach the output filter with an estimated covariance
        // (RTKConfig::SPP_CONSISTENCY_SCALED), not the constant 0.1 m, and
        // Config::correlated_position_errors is on in that filter. The RTK
        // and the coupled filter keep the constant, so the RTK is unchanged.
        bool output_filter_float_covariance = false;
        /// --output-doppler-sigma-from-imu: Config::velocity_sigma_from_imu on
        /// the output filter alone.
        bool output_filter_velocity_sigma_from_imu = false;
        /// --output-doppler-label-check: in epochs with signals whose phase
        /// contradicts their code range, solve the Doppler velocity of the
        /// output filter without them
        /// (spp_velocity::solveVelocityWithoutContradictingSignals). Other
        /// epochs, the RTK stream and the main ESKF are unchanged.
        bool output_filter_doppler_label_check = false;

        /// --output-doppler-robust: velocity of the independent output filter
        /// from spp_velocity::solveRobustVelocity(). An epoch it refuses gives
        /// no velocity. Its small sigma leaves the filter surer of itself after an
        /// outage, so Config::fixed_reanchor_after_outage_s comes with it, and
        /// Config::zupt_gnss_speed_max_age_s. Epochs without an RTK position
        /// give a velocity alone (processGnssVelocity()).
        bool output_filter_robust_doppler = false;
        /// --output-latch-tilt-limit: Config::latch_max_tilt_sigma_rad of the
        /// output filter. --output-doppler-robust needs it: its velocity is tight.
        double output_filter_latch_max_tilt_sigma_rad = 0.0;
        /// --output-latch-tilt-keep-correlations:
        /// Config::latch_tilt_limit_keeps_correlations of the output filter.
        bool output_filter_latch_tilt_limit_keeps_correlations = false;
        /// --output-rest-level-covariance:
        /// Config::prelatch_realign_resets_covariance of the output filter.
        bool output_filter_rest_level_covariance = false;
        /// --output-latch-turn-covariance:
        /// Config::heading_latch_turns_covariance of the output filter.
        bool output_filter_latch_turn_covariance = false;
        /// --output-latch-course-sigma:
        /// Config::heading_latch_max_course_sigma_deg of the output filter.
        double output_filter_latch_course_sigma_deg = 0.0;
        /// --output-outage-return: Config::outage_return_after_s of the output filter.
        double output_filter_outage_return_s = 0.0;
        /// --output-reseed-settle: for this long after
        /// RTKConfig::ins_prior_reseed_after_spp_gate restarted the RTK from
        /// the code position, the output filter takes the epoch SPP instead of
        /// a FLOAT or FIXED position more than 6 m from it horizontally. The
        /// RTK stream is unchanged. 0: off.
        double output_filter_reseed_settle_s = 0.0;
        /// --output-rest-by-vibration: Config::zupt_gnss_speed_max_age_s and
        /// Config::zupt_strict_rest_without_gnss of the output filter. The
        /// first comes with output_filter_robust_doppler too.
        bool output_filter_rest_by_vibration = false;
        /// --output-rest-overrides-speed: Config::zupt_rest_overrides_speed of
        /// the output filter; acts only with output_filter_rest_by_vibration.
        bool output_filter_rest_overrides_speed = false;
        /// --output-gyro-noise-from-rest: Config::gyro_noise_from_rest of the
        /// output filter.
        bool output_filter_gyro_noise_from_rest = false;
        /// --heading-latch-direction-check on the output filter
        /// (LooseCouplingProcessor::Config::heading_latch_direction_check).
        bool output_filter_direction_check = false;
        /// --tc-velocity-check: the closed-loop INS restarts at every epoch from
        /// the RTK velocity state, which beyond the reach of the Doppler rows is
        /// the INS velocity again, so its error grows without bound. When the two
        /// differ by more than this (m/s) it restarts from the epoch SPP Doppler
        /// velocity instead. 0: off.
        double tc_velocity_check_mps = 0.0;
        /// --rtk-ins-prior: hand the main ESKF's predicted antenna position
        /// to RTKProcessor as the epoch's kinematic prior when the filter is
        /// initialized, anchored and heading-converged, subject to the two
        /// gates below.
        bool rtk_ins_prior = false;
        /// Multiplier on the ESKF predicted-position covariance.
        double rtk_ins_prior_inflation = 25.0;
        /// Only inject when the raw rover satellite count is below
        /// rtk_ins_prior_min_sats.
        bool rtk_ins_prior_spp_gate = true;
        int rtk_ins_prior_min_sats = 20;
        /// Only inject when the ESKF velocity NIS EMA is at most this
        /// value; <= 0 disables the gate.
        double rtk_ins_prior_max_nis = 3.0;
        /// Record the satellite count and NIS of each eligible epoch in
        /// Counters (`gnss fuse --verbose`).
        bool record_ins_prior_signals = false;
        /// --tc-ins-time-update: M1 RTK-hosted INS time update.
        bool tc_ins_time_update = false;
        /// --tc-closed-loop: M3 closed-loop INS time update.
        bool tc_closed_loop = false;
        /// --tc-velocity-states: RTK velocity states fed by the closed loop.
        bool tc_velocity_states = false;
        /// --tc-tdcp-diagnostics: accumulate RTK TDCP telemetry.
        bool tc_tdcp_diagnostics = false;
        /// Maximum IMU sample gap for the preintegrator and the closed loop.
        double tc_ins_max_sample_gap_s = 0.1;
        /// --tight-dd-imu: DD rows into the main ESKF after the RTK update.
        bool tightly_coupled_dd_imu = false;
        /// --tight-dd-code-only: drop the carrier rows of that update.
        bool tightly_coupled_dd_code_only = false;
    };

    /// Run counters for the `gnss fuse` summary.
    struct Counters {
        // M1 INS time update.
        int tc_update_supplied_count = 0;
        int tc_anchor_count = 0;
        int tc_invalid_interval_count = 0;
        // CP-vs-PR fixed gate (closed loop).
        int tc_cp_pr_evaluated_count = 0;
        int tc_cp_pr_rejected_count = 0;
        int tc_cp_pr_escalated_count = 0;
        int tc_ddpr_anchor_count = 0;
        int tc_velocity_check_count = 0;  // restarts from the Doppler velocity
        // TDCP diagnostics.
        std::size_t tc_tdcp_candidate_count = 0;
        std::size_t tc_tdcp_residual_count = 0;
        std::size_t tc_tdcp_missing_previous_count = 0;
        std::size_t tc_tdcp_gap_count = 0;
        std::size_t tc_tdcp_loss_of_lock_count = 0;
        std::size_t tc_tdcp_invalid_count = 0;
        double tc_tdcp_residual_sum_squares = 0.0;
        double tc_tdcp_residual_max_abs_m = 0.0;
        // Tightly coupled DD/IMU update.
        int tight_dd_epochs = 0;
        int tight_dd_accepted = 0;
        int tight_dd_rejected = 0;
        int tight_dd_carrier_fallbacks = 0;
        int tight_dd_rows = 0;
        int tight_dd_partial_ar_epochs = 0;
        int tight_dd_fixed_ambiguities = 0;
        int tight_dd_sse_par_available_epochs = 0;
        int tight_dd_sse_par_eligible_epochs = 0;
        int tight_dd_sse_par_passed_epochs = 0;
        int tight_dd_sse_par_fixed_ambiguities = 0;
        int tight_dd_sse_par_subsets_evaluated = 0;
        int tight_dd_sse_par_ratio_passed_subsets = 0;
        int tight_dd_sse_par_separation_rejected_subsets = 0;
        int tight_dd_soft_resets = 0;
        int tight_dd_nis_samples = 0;
        double tight_dd_nis_sum = 0.0;
        double tight_dd_nis_max = 0.0;
        // Independent output filter: epochs handed over, and those among
        // them with an epoch SPP Doppler velocity.
        int output_filter_epochs = 0;
        int output_filter_velocity_epochs = 0;
        // Epochs whose velocity was solved without mislabelled signals
        // (output_filter_doppler_label_check).
        int output_filter_label_checked_epochs = 0;
        int output_filter_robust_doppler_epochs = 0;
        int output_filter_velocity_only_epochs = 0;  // epochs without an RTK position
        int output_filter_float_covariance_epochs = 0;
        int output_filter_settling_epochs = 0;
        // INS position prior: epochs eligible to fire (initialized,
        // anchored, heading-converged) and epochs that injected a prior.
        int ins_prior_eligible_epochs = 0;
        int ins_prior_fire_count = 0;
        // Per eligible epoch, only with Config::record_ins_prior_signals.
        std::vector<int> ins_prior_eligible_nsats;
        std::vector<double> ins_prior_eligible_nis;
    };

    struct EpochResult {
        /// processRTKEpoch()'s solution. When it is valid, its velocity is
        /// replaced by the main ESKF's, and the tightly coupled DD update
        /// may adjust it.
        PositionSolution rtk;
        /// processRTKEpoch() returned a valid solution and the filters took
        /// a GNSS update.
        bool rtk_valid = false;
        /// The output filter (independent or main) has an ECEF origin, so
        /// output and the attitude below are set.
        bool has_output = false;
        /// Antenna position solution of the output filter.
        PositionSolution output;
        GNSSTime attitude_time;
        Eigen::Quaterniond attitude_body_to_enu = Eigen::Quaterniond::Identity();
        /// Body-frame attitude error covariance (rad^2) of the output filter.
        Eigen::Matrix3d attitude_error_cov_rad2 = Eigen::Matrix3d::Zero();
        /// LooseCouplingProcessor::yawSigmaScale() of that filter; not applied above.
        double yaw_sigma_scale = 1.0;
        /// Its tiltSigmaScale(); not applied above either.
        double tilt_sigma_scale = 1.0;
        /// Its mountingYawRad() and mountingYawSigmaRad().
        double mounting_yaw_rad = 0.0;
        double mounting_yaw_sigma_rad = 0.0;
        /// Its mountingPitch().
        double mounting_pitch_rad = 0.0;
        double mounting_pitch_sigma_rad = 0.0;
    };

    /// rtk_config is the caller's RTK tuning; the fields that couple RTK to
    /// the inertial filters (external position prior and time update,
    /// velocity states, TDCP diagnostics, CP-vs-PR gate) are set from
    /// config.
    RtkImuFusionProcessor(const Config& config,
                          RTKProcessor::RTKConfig rtk_config,
                          const Eigen::Vector3d& base_position_ecef);

    /// One IMU sample (body FLU) with time at or before the next rover epoch.
    void processImuSample(const ImuSample& sample_body_flu);

    /// One rover epoch with its time-aligned base epoch.
    EpochResult processEpoch(const ObservationData& rover_obs,
                             const ObservationData& aligned_base_obs,
                             const NavigationData& nav_data);

    const Config& config() const { return config_; }
    const Counters& counters() const { return counters_; }
    const RTKProcessor& rtk() const { return rtk_processor_; }
    const LooseCouplingProcessor& fusion() const { return fusion_processor_; }
    const LooseCouplingProcessor& outputFilter() const { return output_filter_; }
    /// The output part of EpochResult at the last IMU sample, also between epochs.
    EpochResult currentOutput() const;
    const TightCouplingProcessor& closedLoop() const { return tc_closed_loop_processor_; }

private:
    Config config_;
    RTKProcessor rtk_processor_;
    LooseCouplingProcessor fusion_processor_;
    LooseCouplingProcessor output_filter_;
    ImuPreintegrator tc_preintegrator_;
    TightCouplingProcessor tc_closed_loop_processor_;
    double tc_anchor_lat_rad_ = 0.0;
    double tc_anchor_lon_rad_ = 0.0;
    RtkReseedSettling reseed_settling_;
    Counters counters_;
};

}  // namespace libgnss
