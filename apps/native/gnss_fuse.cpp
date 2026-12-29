#include "cli_numbers.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <libgnss++/algorithms/rtk.hpp>
#include <libgnss++/algorithms/spp.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/signals.hpp>
#include <libgnss++/core/solution.hpp>
#include <libgnss++/fusion/attitude.hpp>
#include <libgnss++/fusion/fusion_processor.hpp>
#include <libgnss++/fusion/rtk_imu_fusion.hpp>
#include <libgnss++/io/imu.hpp>
#include <libgnss++/io/rinex.hpp>

#include "cli_toml_config.hpp"
#include "rtk_base_epoch_align.hpp"
#include "cli_output_paths.hpp"

namespace {

constexpr double kExactTimeToleranceSeconds = libgnss_apps::kExactTimeToleranceSeconds;

struct FuseOptions {
    std::string data_dir;
    std::string rover_path;
    std::string base_path;
    std::string nav_path;
    std::string gnss_pos_path;
    std::string imu_path;
    bool rtklibexplorer_imu_format = false;
    bool imu_mount_rotation_enabled = false;
    Eigen::Matrix3d imu_raw_to_body_flu = Eigen::Matrix3d::Identity();
    /// --imu-boresight-rpy-deg: IMU body FLU -> vehicle body FLU, applied
    /// after the axis convention (identity when unset).
    /// --attitude-sigma-floor-deg: added in quadrature to the attitude CSV sigma.
    Eigen::Vector3d attitude_sigma_floor_deg = Eigen::Vector3d::Zero();
    bool imu_boresight_enabled = false;
    Eigen::Matrix3d imu_boresight_flu = Eigen::Matrix3d::Identity();
    std::string out_path = "output/fused_solution.pos";
    std::string kml_path;
    bool write_kml = false;
    std::string attitude_csv_path;  ///< optional roll/pitch/yaw debug export (validation-only)

    // RTK tuning (only consulted when --base is provided; see
    // docs/design.md 5 -- "same defaults/presets" as the `solve` command).
    std::string rtk_preset;
    std::string vehicle_preset;  ///< the --preset that expandVehiclePreset() replaced, or empty
    bool base_position_override = false;
    Eigen::Vector3d base_position_ecef = Eigen::Vector3d::Zero();
    double max_baseline_length_m = 20000.0;
    double ratio_threshold = 3.0;
    bool ratio_threshold_set = false;
    libgnss::RTKProcessor::RTKConfig::ARPolicy ar_policy =
        libgnss::RTKProcessor::RTKConfig::ARPolicy::EXTENDED;
    libgnss::RTKProcessor::RTKConfig::GlonassARMode glonass_ar_mode =
        libgnss::RTKProcessor::RTKConfig::GlonassARMode::OFF;
    double max_position_jump_m = 5.0;
    double rtk_update_outlier_threshold = 0.0;
    double elevation_mask_deg = 15.0;
    bool enable_base_interpolation = true;
    bool tightly_coupled_dd_imu = false;
    bool tightly_coupled_dd_code_only = false;
    bool integrity_student_t_front_end = false;
    bool integrity_student_t_all_measurements = false;
    bool integrity_laplacian_all_measurements = false;
    bool integrity_huber_all_measurements = false;
    double integrity_student_t_degrees_of_freedom = 4.0;
    double integrity_heavy_tail_activation_sigma = 2.5;

    // Phase 1 GNSS/IMU coupling (docs/design.md): feed the ESKF's INS-
    // mechanization-predicted antenna ECEF position back into RTKProcessor
    // as a KINEMATIC-epoch prior, in place of the SPP-only reseed, when the
    // fusion filter is healthy/aligned. Opt-in, off by default -- see
    // runRtkFusion()'s use of these two options for the exact wiring and
    // health gating.
    bool rtk_ins_prior = false;
    // Multiplier applied to the ESKF's own predicted-position covariance
    // before handing it to RTKProcessor as var_pos. Conservative (>> 1) by
    // default: the prior only needs to be tight enough to beat the legacy
    // 900 m^2 kinematic-reset variance during a genuine SPP-degraded
    // stretch (bridges/tunnels/urban canyon), while staying soft enough
    // that a biased ESKF prediction can't dominate the DD phase/code
    // measurement update and entrench itself via the loose-coupling
    // feedback loop (ESKF <- RTK solution <- ESKF prior <- ...).
    double rtk_ins_prior_inflation = 25.0;

    // Phase 1b redesign (docs/imu_fusion.md): Phase 1 v1 injected the prior
    // on every eligible (initialized/anchored/heading-converged) epoch and
    // that regressed at every tested inflation on PPC tokyo/run1 -- the
    // ESKF's predicted mean carries a persistent multi-meter bias that trips
    // RTKProcessor's own magnitude-based jump/reacquisition gates each time
    // it seeds a healthy epoch that RTK itself would have solved just fine.
    // Two additional gates, both on by default whenever --rtk-ins-prior is
    // given, restrict injection to the degraded-GNSS epochs the prior
    // actually exists for (bridges/tunnels/urban canyon):
    //
    // 1. SPP-degraded gate (rtk_ins_prior_spp_gate): only inject when the
    //    current epoch's raw rover observation satellite count is below
    //    rtk_ins_prior_min_sats. This is deliberately the raw pre-solve
    //    count from ObservationData::getNumSatellites(), not a lagged
    //    previous-epoch RTK/SPP solution status: at the point in the epoch
    //    loop where the prior must be handed to RTKProcessor (before
    //    processRTKEpoch() runs its internal resetPositionToSPP() time
    //    update), no current-epoch SPP/RTK quality figure exists yet without
    //    duplicating the solve. Raw satellite count is available immediately,
    //    with zero lag, and is exactly the signal that collapses during a
    //    genuine sky-blockage event. Note this raw count (unique satellites
    //    with ANY observation in the epoch, pre elevation-mask/QC) runs much
    //    higher than PositionSolution::num_satellites (the post-QC count
    //    used-in-solution, mean ~17-18 on this dataset): on PPC tokyo/run1
    //    the epochs eligible for injection (isInitialized/isOriginSet/
    //    isHeadingConverged) have a raw-count median of 32 and p10 of ~24 --
    //    calibrated empirically (docs/imu_fusion.md-style validation, see
    //    this feature's gate verification) by sweeping the threshold and
    //    picking the value that fires on a small (~1-5%) fraction of
    //    eligible epochs rather than 0% or a large fraction.
    // 2. ESKF health gate (rtk_ins_prior_max_nis): only inject when the
    //    ESKF's own velocity-update NIS-per-observation EMA (the same signal
    //    backing isHeadingConverged(), see LooseCouplingProcessor::
    //    getVelocityNisEma()) is below this threshold, i.e. the predicted
    //    mean is currently being corroborated by GNSS velocity innovations
    //    and is less likely to carry the kind of bias v1 tripped over.
    //    <= 0 disables this gate. Deliberately tighter than
    //    isHeadingConverged()'s own heading_recovery_nis_threshold (30.0 by
    //    default): that threshold answers "is yaw still trustworthy", this
    //    one answers "is the filter tight enough right now to seed a
    //    position", a stricter bar.
    //
    // --rtk-ins-prior-always restores exact v1 behavior (unconditional
    // injection on every isInitialized/isOriginSet/isHeadingConverged epoch)
    // for A/B comparison, by disabling both gates at once.
    bool rtk_ins_prior_spp_gate = true;
    int rtk_ins_prior_min_sats = 20;
    double rtk_ins_prior_max_nis = 3.0;

    // M1 RTK-hosted tight coupling: mechanize an incremental antenna
    // displacement from RTK's FLOAT posterior and use it in place of the
    // per-epoch SPP position wipe. Independent of the Phase 1 absolute
    // position prior above; the two modes are mutually exclusive.
    bool tc_ins_time_update = false;
    bool tc_closed_loop = false;
    bool tc_velocity_states = false;
    // navi.776 B2: SD Doppler rows making the M4 velocity states directly
    // observable. Requires --tc-velocity-states.
    bool tc_doppler_rows = false;
    bool tc_reuse_update_factorization = false;
    bool tc_sequential_doppler_update = false;
    double tc_doppler_sigma_mps = 0.2;
    double tc_doppler_max_baseline_m = 0.0;
    double tc_velocity_check_mps = 0.0;
    bool rtk_doppler_slip_mean = false;
    double phase_motion_slip_threshold = 0.0;    // same flags as `gnss solve`; 0 = off
    double low_ratio_guard_threshold = 0.0;
    int low_ratio_min_fixed_ambiguities = 0;
    bool rtk_reseed_after_spp_gate = false;
    // navi.776 C: constant GNSS-IMU time offset (s), applied to all IMU
    // timestamps right after load. Positive = IMU later.
    double imu_time_offset_s = 0.0;
    int imu_time_offset_score_start_epoch = 0;
    bool tc_tdcp_diagnostics = false;
    double tc_ins_position_q_floor_m2 = 25.0;
    double tc_ins_max_sample_gap_s = 0.1;
    double tc_cp_pr_threshold_m = 10.0;
    int tc_cp_pr_min_pairs = 4;
    int tc_cp_pr_max_bad_pairs = 1;
    int tc_cp_pr_escalation_epochs = 2;
    double tc_ddpr_fde_threshold_m = 10.0;
    int tc_ddpr_max_fde_removals = 3;

    // RTK tuning passthroughs mirroring apps/gnss_solve.cpp's flags of the
    // same name, added so gnss_fuse's underlying RTKProcessor config can be
    // made to match a `gnss solve` run exactly (docs/design.md Phase 1 gate
    // 2 verification: scoring the pre-fusion RTK stream against the
    // gnss_solve baseline requires the same RTK tuning on both sides).
    // Preset-set-then-explicit-override semantics only matter for
    // enable_ar_filter (the only field below any preset also touches --
    // see rtk_base_epoch_align.hpp's applyRtkConfigPreset()); the SNR/
    // subset-AR fields are never touched by a preset, so they can just be
    // assigned unconditionally.
    bool arfilter_override = false;
    bool arfilter_value = false;
    bool rtk_snr_weighting = false;
    double rtk_snr_reference_dbhz = 45.0;
    double rtk_snr_max_variance_scale = 25.0;
    int max_subset_ar_drop_steps = -1;  // < 0 leaves RTKConfig's own default (6)
    // Mirror gnss_solve's --hold-kalman-update and --min-fix-satellites; no
    // preset touches them. Off by default.
    bool hold_kalman_update = false;
    bool hold_kalman_update_validated_only = false;
    int min_fix_satellites = 0;
    // --independent-output-filter: write --out and the attitude stream from a
    // second loose ESKF that takes the RTK position and the epoch SPP Doppler
    // velocity (consider update before the heading latch). The RTK filter and
    // the closed-loop INS bootstrap keep using the main loose ESKF. Resolved
    // after parsing: an explicit --independent-output-filter or
    // --no-independent-output-filter (the last one given wins) decides;
    // otherwise --navi776-tc turns it on when --base is given (frozen
    // SmartPNT-POS holdout, docs/smartpnt_fuse_output_holdout_results.md).
    // Off otherwise.
    bool independent_output_filter = false;
    std::optional<bool> independent_output_filter_choice;
    bool output_lateral_constraint = false;
    bool output_heading_hold = false;
    bool output_heading_hold_steady_rate = false;
    bool output_mounting_yaw = false;
    bool output_outage_vertical = false;
    bool output_doppler_label_check = false;
    bool output_doppler_robust = false;
    bool output_latch_tilt_limit = false;
    double output_latch_tilt_sigma_deg = 0.0;  ///< 0: 3 deg with output_latch_tilt_limit, else no limit
    bool output_latch_tilt_keep_correlations = false;
    bool output_rest_level_covariance = false;
    bool output_latch_turn_covariance = false;
    double output_latch_course_sigma_deg = 0.0;
    double output_outage_return_s = 0.0;
    double outage_output_s = 0.0;
    double output_reseed_settle_s = 0.0;
    bool output_rest_by_vibration = false;
    bool output_rest_overrides_speed = false;
    bool output_gyro_noise_from_rest = false;
    bool output_prelatch_guard = false;
    bool output_heading_from_positions = false;
    bool output_float_covariance = false;
    bool output_doppler_sigma_from_imu = false;
    bool navi776_tc = false;
    std::string independent_output_filter_reason;
    // --heading-latch-direction-check: the reverse-start check of the
    // loose ESKF that writes --out (the independent output filter when it is
    // on, the main filter otherwise). Off by default.
    bool heading_latch_direction_check = false;

    // navi.776 A2: innovation-based adaptive measurement variance, mirroring
    // gnss_solve's --rtk-adaptive-noise family. Off by default.
    bool rtk_adaptive_noise = false;
    // Extend the causal fixed-anchor stabilizer to the SPP fallback output.
    bool rtk_single_stabilizer = false;
    double rtk_adaptive_noise_alpha_phase = 0.9;
    double rtk_adaptive_noise_alpha_code = 0.5;
    double rtk_adaptive_noise_min_scale = 0.25;
    double rtk_adaptive_noise_max_scale = 25.0;
    double rtk_adaptive_noise_max_baseline_m = 0.0;
    bool rtk_adaptive_noise_phase_only = false;
    bool rtk_adaptive_noise_per_system_alpha = false;

    // Phase 2a: CMC-aware DD reference-satellite selection with hysteresis
    // (RTKConfig::cmc_aware_reference_selection), mirroring gnss_solve's
    // --cmc-ref family so gnss_fuse's underlying RTKProcessor can be tuned
    // identically. Off by default; see rtk.hpp's doc comment for the
    // algorithm.
    bool cmc_aware_reference_selection = false;
    double cmc_ref_level_m = 0.75;
    int cmc_ref_switch_epochs = 3;
    double cmc_ref_return_min_elev_deg = 5.0;
    double cmc_ref_switch_max_elev_drop_deg = 10.0;
    double cmc_ref_switch_min_elev_deg = 30.0;

    // Opt-in: also write the per-epoch RTK (pre-fusion) PositionSolution
    // stream to its own .pos file, in the same libgnss::Solution format
    // `gnss solve` writes, so the existing PPC scoring pipeline can score
    // the RTK solution in isolation from the ESKF's own smoothing/accuracy
    // characteristics (docs/design.md Phase 1 gate 2). Empty (default): off.
    std::string rtk_pos_out;

    libgnss::LooseCouplingProcessor::Config fusion_config;
    int max_epochs = 0;
    bool quiet = false;
    bool verbose = false;
};

std::string requireValue(const std::string& arg, int& i, int argc, char* argv[]) {
    if (i + 1 >= argc) {
        throw std::invalid_argument("missing value for " + arg);
    }
    return argv[++i];
}

Eigen::Vector3d parseVector3(const std::string& text, const std::string& arg) {
    std::stringstream stream(text);
    std::string component;
    std::vector<double> values;
    while (std::getline(stream, component, ',')) {
        values.push_back(libgnss_apps::optionDouble(arg, component));
    }
    if (values.size() != 3) {
        throw std::invalid_argument(arg + " requires exactly 3 comma-separated values, got: " + text);
    }
    return Eigen::Vector3d(values[0], values[1], values[2]);
}

Eigen::Matrix3d rtklibExplorerRawToBodyFlu(const Eigen::Vector3d& rpy_deg) {
    constexpr double kDegreesToRadians = M_PI / 180.0;
    const Eigen::Vector3d rpy = rpy_deg * kDegreesToRadians;
    const double sphi = std::sin(rpy.x());
    const double cphi = std::cos(rpy.x());
    const double stheta = std::sin(rpy.y());
    const double ctheta = std::cos(rpy.y());
    const double spsi = std::sin(rpy.z());
    const double cpsi = std::cos(rpy.z());

    // Exact Euler_to_CTM convention used by upstream GNSS_IMU.py: raw
    // sensor axes -> body FRD. The diagonal then converts FRD to FLU.
    Eigen::Matrix3d raw_to_body_frd;
    raw_to_body_frd
        << ctheta * cpsi, ctheta * spsi, -stheta,
        -cphi * spsi + sphi * stheta * cpsi,
        cphi * cpsi + sphi * stheta * spsi, sphi * ctheta,
        sphi * spsi + cphi * stheta * cpsi,
        -sphi * cpsi + cphi * stheta * spsi, cphi * ctheta;
    return Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal() * raw_to_body_frd;
}

// IMU body -> vehicle body rotation for a boresight (mounting) angle given
// as the attitude offset it causes: roll/pitch/yaw (deg) of the IMU frame
// relative to the vehicle frame, aerospace 3-2-1 in FRD, i.e. the `mean`
// error `gnss attitude-eval` reports for a run without the correction.
// Returned in FLU, the filter's body frame.
Eigen::Matrix3d boresightImuToVehicleFlu(const Eigen::Vector3d& rpy_deg) {
    const Eigen::Vector3d rpy = rpy_deg * (M_PI / 180.0);
    const Eigen::Matrix3d imu_to_vehicle_frd =
        (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
            .toRotationMatrix();
    const Eigen::Matrix3d flu_frd = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
    return flu_frd * imu_to_vehicle_frd * flu_frd;
}

void transformImuSample(libgnss::ImuSample& sample, const FuseOptions& options,
                        const libgnss::ImuAxisConvention& axis_convention) {
    if (options.imu_mount_rotation_enabled) {
        sample.accel_raw = options.imu_raw_to_body_flu * sample.accel_raw;
        sample.gyro_raw_radps =
            options.imu_raw_to_body_flu * sample.gyro_raw_radps;
    } else {
        sample.accel_raw = axis_convention.apply(sample.accel_raw);
        sample.gyro_raw_radps = axis_convention.apply(sample.gyro_raw_radps);
    }
    if (options.imu_boresight_enabled) {
        sample.accel_raw = options.imu_boresight_flu * sample.accel_raw;
        sample.gyro_raw_radps = options.imu_boresight_flu * sample.gyro_raw_radps;
    }
}

void applyImuGradePreset(const std::string& grade, libgnss::ProcessNoiseConfig& cfg) {
    // Continuous-time spectral-density presets, matching
    // reference_notes.md 7's IMU_PRESETS table (same names/values as the
    // reference so a dataset tuned against both tools shares noise numbers).
    if (grade == "tactical") {
        cfg.accel_noise_density = 2.84e-4;
        cfg.gyro_noise_density = 4.01e-5;
        cfg.accel_bias_random_walk = 3.14e-4;
        cfg.gyro_bias_random_walk = 9.70e-6;
    } else if (grade == "consumer") {
        cfg.accel_noise_density = 2.0e-3;
        cfg.gyro_noise_density = 4.0e-4;
        cfg.accel_bias_random_walk = 1.0e-3;
        cfg.gyro_bias_random_walk = 5.0e-5;
    } else if (grade == "industrial") {
        cfg.accel_noise_density = 6.0e-4;
        cfg.gyro_noise_density = 1.0e-4;
        cfg.accel_bias_random_walk = 5.0e-4;
        cfg.gyro_bias_random_walk = 2.0e-5;
    } else if (grade == "nav_grade") {
        cfg.accel_noise_density = 5.7e-5;
        cfg.gyro_noise_density = 3.5e-6;
        cfg.accel_bias_random_walk = 2.0e-5;
        cfg.gyro_bias_random_walk = 5.0e-7;
    } else {
        throw std::invalid_argument("unknown --imu-grade: " + grade +
                                    " (expected tactical|consumer|industrial|nav_grade)");
    }
}

void printUsage(const char* program_name) {
    std::cout
        << "Usage: " << program_name
        << " --data-dir <run-dir> [--navi776-tc] [options]\n"
        << "       " << program_name
        << " --rover <rover.obs> --nav <nav.rnx> --imu <imu.csv>"
           " [--base <base.obs>] [options]\n\n"
        << "GNSS/IMU fusion with in-process SPP or RTK positioning.\n"
        << "Use --data-dir when a run directory contains rover.obs, base.obs,\n"
        << "base.nav, and imu.csv. Existing advanced flags remain supported.\n\n"
        << "Inputs:\n"
        << "  --data-dir <dir>        Load the standard run files from one directory\n"
        << "  --rover <path>          Rover RINEX observation file\n"
        << "  --base <path>           Base RINEX observation file; enables RTK\n"
        << "  --nav <path>            RINEX navigation file\n"
        << "  --imu <path>            IMU CSV file\n"
        << "  --gnss-pos <path>       Use an existing position/velocity solution\n\n"
        << "Common options:\n"
        << "  --config <path>         Load flat TOML defaults; CLI options override them\n"
        << "  --navi776-tc            Validated short-baseline tight-coupling preset\n"
        << "  --lever-arm x,y,z       IMU-to-antenna lever arm, body FLU, meters\n"
        << "  --preset <name>         RTK preset: survey|low-cost|moving-base|odaiba, or\n"
        << "                          vehicle-attitude: RTK, --navi776-tc and output settings\n"
        << "                          for position and attitude of a road vehicle, or\n"
        << "                          vehicle-attitude-outage: the same, for tunnels too\n"
        << "  --ratio <value>         RTK ambiguity ratio threshold (default: 3.0)\n"
        << "  --max-epochs <n>        Stop after n GNSS epochs (0 = no limit)\n"
        << "  --out <path>            Fused solution output"
           " (default: output/fused_solution.pos)\n"
        << "  --rtk-pos-out <path>    Optional pre-fusion RTK solution output\n"
        << "  --kml <path>            Optional KML trajectory output\n"
        << "  --verbose               Print periodic progress\n"
        << "  --quiet                 Suppress the run summary\n\n"
        << "Help:\n"
        << "  -h, --help              Show this everyday-use help\n"
        << "  --help-advanced         Show every tuning, experiment, and diagnostic option\n\n"
        << "Recommended PPC invocation:\n"
        << "  " << program_name
        << " --data-dir <run-dir> --lever-arm x,y,z --preset low-cost"
           " --navi776-tc --rtk-pos-out output/rtk.pos\n";
}

constexpr const char* kVehicleAttitudePreset = "vehicle-attitude";
constexpr const char* kVehicleAttitudeOutagePreset = "vehicle-attitude-outage";

/// What --preset vehicle-attitude stands for: the options arm of
/// docs/output_options_holdout_v2.md, which passed as a whole. Do not change it
/// without a new holdout.
const std::vector<std::string>& vehicleAttitudePresetArguments() {
    static const std::vector<std::string> arguments{
        "--preset", "low-cost",
        "--ratio", "2.4",
        "--max-subset-ar-drop-steps", "18",
        "--rtk-snr-weighting",
        "--no-arfilter",
        "--navi776-tc",
        "--output-lateral-constraint",
        "--heading-latch-direction-check",
        "--output-heading-hold",
        "--attitude-yaw-sigma-scaling",
        "--output-mounting-yaw",
        "--output-heading-from-positions",
        "--tc-velocity-check", "2",
        "--rtk-doppler-slip-mean",
        "--min-fix-satellites", "4",
        "--output-float-covariance",
        "--output-doppler-sigma-from-imu",
    };
    return arguments;
}

/// What --preset vehicle-attitude-outage adds to it. Chosen on development data
/// (docs/navi776_techniques.md), no holdout yet: not part of vehicle-attitude.
const std::vector<std::string>& vehicleAttitudeOutagePresetArguments() {
    static const std::vector<std::string> arguments{
        "--output-outage-return", "10",
        "--output-rest-by-vibration",
        "--output-rest-overrides-speed",
        "--rtk-reseed-after-spp-gate",
        "--output-reseed-settle", "10",
        "--output-rest-level-covariance",
        "--output-heading-hold-steady-rate",
        "--output-gyro-noise-from-rest",
        "--output-doppler-robust",
    };
    return arguments;
}

std::string presetHelp(const std::vector<std::string>& arguments) {
    std::string help;
    for (const auto& argument : arguments) {
        const bool option = argument.rfind("--", 0) == 0;
        help += option ? (help.empty() ? "" : "\n") + std::string(32, ' ') + argument : " " + argument;
    }
    return help + "\n";
}

/// Replaces --preset vehicle-attitude or vehicle-attitude-outage by its options,
/// put before all others so that the config file and the command line override
/// them. As for the other presets the last --preset counts. Returns the name of
/// the preset replaced, or an empty string.
std::string expandVehiclePreset(std::vector<std::string>& arguments) {
    std::size_t last = 0;
    for (std::size_t i = 1; i + 1 < arguments.size(); ++i) {
        if (arguments[i] == "--preset") last = i++;
    }
    const std::string name = last == 0 ? "" : arguments[last + 1];
    if (name != kVehicleAttitudePreset && name != kVehicleAttitudeOutagePreset) return "";
    for (std::size_t i = 1; i + 1 < arguments.size();) {
        if (arguments[i] == "--preset") {
            arguments.erase(arguments.begin() + static_cast<std::ptrdiff_t>(i),
                            arguments.begin() + static_cast<std::ptrdiff_t>(i) + 2);
        } else {
            ++i;
        }
    }
    auto preset = vehicleAttitudePresetArguments();
    if (name == kVehicleAttitudeOutagePreset) {
        const auto& more = vehicleAttitudeOutagePresetArguments();
        preset.insert(preset.end(), more.begin(), more.end());
    }
    arguments.insert(arguments.begin() + 1, preset.begin(), preset.end());
    return name;
}

void printAdvancedUsage(const char* program_name) {
    std::cout
        << "Usage: " << program_name
        << " --rover <rover.obs> --nav <nav.rnx> --imu <imu.csv> [--base <base.obs>] --out <fused.pos>\n"
        << "Loosely-coupled GNSS/IMU fusion (Stage 1, docs/design.md): a 15-state\n"
        << "error-state EKF mechanizes 100 Hz IMU samples and opportunistically\n"
        << "corrects with a position solution computed in-process from --rover/--nav\n"
        << "(SPP), or from --rover/--base/--nav (RTK, same RTKProcessor pipeline the\n"
        << "`solve` command uses) when --base is supplied.\n\n"
        << "Options:\n"
        << "  --config <path>              Load flat TOML defaults from [gnss_fuse]. CLI\n"
        << "                                options always override config values\n"
        << "  --data-dir <dir>             Use <dir>/rover.obs, base.obs, base.nav, imu.csv as\n"
        << "                                defaults for --rover/--base/--nav/--imu\n"
        << "  --rover <rover.obs>          RINEX observation file (required)\n"
        << "  --gnss-pos <solution.pos>    Read a LibGNSS++/RTKLIB position+velocity log\n"
        << "                                directly instead of solving --rover/--nav\n"
        << "  --base <base.obs>            RINEX base observation file. When given, gnss_fuse\n"
        << "                                runs the RTKProcessor pipeline (same as `solve`) and\n"
        << "                                feeds its per-epoch PositionSolution to the fusion\n"
        << "                                filter instead of an SPP-only solution.\n"
        << "  --nav <nav.rnx>              RINEX navigation file (required)\n"
        << "  --imu <imu.csv>              IMU CSV file (required)\n"
        << "  --imu-format <format>        ppc (default) or rtklibexplorer-sf. The latter\n"
        << "                                converts GPST Unix seconds, accel g, gyro rad/s\n"
        << "  --imu-misalignment-rpy-deg r,p,y\n"
        << "                                Upstream Euler_to_CTM raw -> body-FRD rotation,\n"
        << "                                followed by FRD -> FLU conversion\n"
        << "  --imu-boresight-rpy-deg r,p,y\n"
        << "                                Small IMU-to-vehicle mounting angle (deg): the roll/\n"
        << "                                pitch/heading offset of the IMU frame from the vehicle\n"
        << "                                frame, as `gnss attitude-eval` reports it (`mean`, or\n"
        << "                                its suggested_boresight_rpy_deg). Rotates the IMU samples\n"
        << "                                into the vehicle frame after the axis convention, so\n"
        << "                                attitude output refers to the vehicle. Default: none\n"
        << "  --out <fused.pos>            Output position file (default: output/fused_solution.pos)\n"
        << "  --kml <fused.kml>            Optional KML trajectory output\n"
        << "  --attitude-csv <path>        Optional roll/pitch/yaw (deg) CSV with the filter's\n"
        << "                                1-sigma per angle, one row per fused epoch (score it\n"
        << "                                with `gnss attitude-eval`)\n"
        << "  --attitude-sigma-floor-deg r,p,y\n"
        << "                                Add these 1-sigma floors (deg) in quadrature to the\n"
        << "                                --attitude-csv sigma columns only; the filter is\n"
        << "                                unchanged. The filter's attitude sigma leaves out\n"
        << "                                slowly varying errors (mounting, vehicle flex); take the\n"
        << "                                floor from `gnss attitude-eval` on other drives of the\n"
        << "                                same vehicle (suggested_sigma_floor_deg). Default: 0,0,0\n"
        << "  --attitude-yaw-sigma-scaling Multiply the yaw sigma in --attitude-csv by the factor\n"
        << "                                (>= 1) by which the filter's own yaw corrections exceed\n"
        << "                                what it expects of them; the filter is unchanged. Leaves\n"
        << "                                out the mounting angle. Default: off\n"
        << "  --attitude-tilt-sigma-scaling\n"
        << "                                The same for the roll and pitch sigma. Default: off\n"
        << "  --attitude-mounting-pitch    Two more columns in --attitude-csv: the pitch of the IMU\n"
        << "                                minus that of the vehicle, from the direction of travel\n"
        << "                                above 5 m/s, and its 1-sigma. Pitch of the vehicle =\n"
        << "                                pitch_deg - mounting_pitch_deg. The filter is unchanged.\n"
        << "                                Road vehicles. Default: off\n"
        << "  --integrity-student-t-front-end\n"
        << "                                Enable code-only Student-t covariance\n"
        << "                                inflation before FLOAT updates; it has\n"
        << "                                no direct integer/FIX authority\n"
        << "  --integrity-student-t-all-measurements\n"
        << "                                Apply Student-t inflation to code and\n"
        << "                                carrier rows (implies front-end enable)\n"
        << "  --integrity-student-t-degrees-of-freedom <nu>\n"
        << "                                Student-t tail parameter (default: 4)\n"
        << "  --integrity-laplacian-all-measurements\n"
        << "                                Use an L1/Laplacian IRLS front-end on\n"
        << "                                code and carrier rows\n"
        << "  --integrity-huber-all-measurements\n"
        << "                                Use a continuous Huber IRLS front-end on\n"
        << "                                code and carrier rows\n"
        << "  --integrity-heavy-tail-activation-sigma <sigma>\n"
        << "                                Residual threshold for heavy-tail\n"
        << "                                covariance inflation (default: 2.5)\n"
        << "  --ar-policy <extended|demo5-continuous>\n"
        << "  --glonass-ar <off|on|autocal>\n"
        << "  --max-pos-jump <m>           RTK absolute position jump bound\n"
        << "  --rtk-update-outlier-threshold <sigma>\n"
        << "  --lever-arm x,y,z            IMU -> antenna lever arm, body FLU, meters (default 0,0,0)\n"
        << "  --zupt / --no-zupt           Enable/disable zero-velocity updates (default: enabled)\n"
        << "  --zupt-gnss-speed-gate / --no-zupt-gnss-speed-gate\n"
        << "                                Latch suppression after last-known GNSS\n"
        << "                                speed exceeds 0.5 m/s (default: enabled)\n"
        << "  --zupt-gnss-speed-threshold-mps <mps>\n"
        << "                                Moving-speed threshold for the ZUPT gate\n"
        << "                                (default: 0.5)\n"
        << "  --nhc / --no-nhc             Enable/disable the non-holonomic constraint (default: disabled)\n"
        << "  --imu-grade <grade>          tactical|consumer|industrial|nav_grade (default: tactical)\n"
        << "  --align-vel-thresh <mps>     Minimum GNSS speed to attempt heading alignment (default: 1.0)\n"
        << "  --align-static-window-s <s>  Stationary window duration for coarse leveling (default: 2.0)\n"
        << "  --align-heading-window-s <s> Trailing window of GNSS-course samples considered for a\n"
        << "                                heading latch (default: 2.0)\n"
        << "  --align-heading-min-samples <n>\n"
        << "                                Minimum consistent above-threshold GNSS-course samples\n"
        << "                                (within the window) required before latching heading;\n"
        << "                                a single noisy epoch can no longer latch alone (default: 3)\n"
        << "  --align-heading-max-scatter-deg <deg>\n"
        << "                                Max circular-standard-deviation of buffered course samples\n"
        << "                                allowed for a latch (default: 10.0)\n"
        << "  --heading-recovery-nis <v>   If the velocity-update NIS-per-observation EMA stays above\n"
        << "                                this for --heading-recovery-min-bad-epochs updates, yaw\n"
        << "                                covariance is re-inflated so ordinary updates can pull it\n"
        << "                                back (<=0 disables). Default: 30.0\n"
        << "  --heading-recovery-min-bad-epochs <n>\n"
        << "                                Consecutive bad-NIS velocity updates required to trigger\n"
        << "                                heading recovery. Default: 0 (disabled -- PPC nagoya/run1\n"
        << "                                validation found this fires on routine turning dynamics\n"
        << "                                too, given a nonzero lever arm, and net hurts accuracy;\n"
        << "                                opt in and tune for your own dataset if desired)\n"
        << "  --heading-recovery-cooldown-epochs <n>\n"
        << "                                Velocity-update epochs to wait after a recovery fires\n"
        << "                                before it can fire again. Default: 20\n"
        << "  --heading-latch-direction-check\n"
        << "                                After the heading latch, compare the raw IMU with the GNSS\n"
        << "                                velocity since the last stop to tell forward from reverse;\n"
        << "                                when clearly reversing, turn the heading by 180 deg.\n"
        << "                                Applies to the loose ESKF that writes --out.\n"
        << "                                Default: off\n"
        << "  --consider-before-heading-latch\n"
        << "                                Until the heading is latched, GNSS, ZUPT and NHC updates\n"
        << "                                leave the attitude and IMU biases unchanged (Schmidt\n"
        << "                                consider update), so the unknown yaw cannot corrupt\n"
        << "                                them; while it stands still it re-aligns the gyro bias\n"
        << "                                and tilt over the stand-still instead. Changes the RTK\n"
        << "                                stream with --tc-closed-loop or --navi776-tc. Default: off\n"
        << "  --independent-output-filter  Write --out (and --attitude-csv) from a second loose\n"
        << "                                ESKF that takes the RTK position and the epoch SPP\n"
        << "                                Doppler velocity, with the consider update before the\n"
        << "                                heading latch. The RTK stream is unchanged. --base\n"
        << "                                only; on with --navi776-tc (with --base), off otherwise\n"
        << "  --no-independent-output-filter\n"
        << "                                Keep --out from the main loose ESKF under --navi776-tc,\n"
        << "                                wherever it is given. Of the two explicit flags, the\n"
        << "                                last one wins\n"
        << "  --output-lateral-constraint  Road vehicles: the independent output filter takes zero\n"
        << "                                sideways velocity after its heading latch, which holds\n"
        << "                                the heading, and grossly wrong GNSS positions no longer\n"
        << "                                turn it. The RTK stream is unchanged. Default: off\n"
        << "  --output-heading-hold        The independent output filter keeps its heading while the\n"
        << "                                vehicle stands still, instead of integrating the gyro,\n"
        << "                                and takes the yaw gyro bias from it.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-heading-hold-steady-rate\n"
        << "                                Implies --output-heading-hold and also holds, whatever\n"
        << "                                the gyro bias, after 5 s of constant yaw rate at a GNSS\n"
        << "                                speed below 3 m/s: for a noisy gyro or a poor Doppler\n"
        << "                                velocity at stops. Default: off\n"
        << "  --output-mounting-yaw        With --output-lateral-constraint: estimate the yaw angle\n"
        << "                                between IMU and vehicle, which the constraint otherwise\n"
        << "                                takes for 0. The heading is then that of the IMU; the\n"
        << "                                run summary gives the angle. Default: off\n"
        << "  --output-outage-vertical     With --output-lateral-constraint, road vehicles: while GNSS\n"
        << "                                is missing the independent output filter also takes zero\n"
        << "                                velocity across the direction of travel, against drift\n"
        << "                                in height. Needs some minutes of driving above 5 m/s\n"
        << "                                before. Checked with --preset vehicle-attitude-outage; with\n"
        << "                                vehicle-attitude the horizontal position got worse.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-prelatch-guard      Until the heading latch, and while Doppler velocities do\n"
        << "                                not keep coming, the independent output filter takes its\n"
        << "                                velocity from the RTK positions, keeps it through gaps,\n"
        << "                                and returns to the RTK position when more than 10 m\n"
        << "                                away. Roll and pitch follow gravity; no heading.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-heading-from-positions\n"
        << "                                Implies --output-prelatch-guard. Without Doppler, take the\n"
        << "                                heading of the independent output filter from the course\n"
        << "                                between FIXED or FLOAT positions once ten agree with the\n"
        << "                                gyro at 3 m/s or more; the speed between them then stands\n"
        << "                                in for the Doppler velocity. The RTK stream is unchanged.\n"
        << "                                Default: off\n"
        << "  --output-float-covariance    Give the independent output filter an estimated error of\n"
        << "                                each FLOAT position, from the RTK filter, its residuals\n"
        << "                                and the distance to the SPP position, instead of 0.1 m\n"
        << "                                for all. Positions that are not FIXED and close in time,\n"
        << "                                above all at rest, count as one.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-doppler-sigma-from-imu\n"
        << "                                Trust the Doppler velocity in the independent output\n"
        << "                                filter more while it agrees with the IMU: lower its\n"
        << "                                sigma to twice the scatter of their difference over\n"
        << "                                5 s, 0.1 m/s at least. The RTK stream is unchanged.\n"
        << "                                Default: off\n"
        << "  --output-doppler-label-check\n"
        << "                                For a rover file whose header labels signals wrongly:\n"
        << "                                solve the Doppler velocity of the independent output\n"
        << "                                filter without the signals whose phase contradicts\n"
        << "                                their code range.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-latch-tilt-limit    Take roll and pitch of the independent output filter for\n"
        << "                                good to 3 deg (1-sigma) when the heading latches; the\n"
        << "                                filter's own figure grows without limit before that.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-latch-tilt-sigma <deg>\n"
        << "                                The same with another limit than 3 deg, up to 90\n"
        << "  --output-latch-tilt-keep-correlations\n"
        << "                                The same, but keep the correlations of roll and pitch\n"
        << "                                with the other states instead of dropping them\n"
        << "  --output-rest-level-covariance\n"
        << "                                When the independent output filter levels itself with\n"
        << "                                the accelerometers at a stand-still before the first\n"
        << "                                heading, also set the sigma of roll, pitch and the\n"
        << "                                sensor biases to what that measures. Without it they\n"
        << "                                grow with the length of the stop.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-latch-turn-covariance\n"
        << "                                When the first heading turns the attitude of the\n"
        << "                                independent output filter, turn the covariance of\n"
        << "                                position and velocity with it.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-latch-course-sigma <deg>\n"
        << "                                Take the first heading of the independent output\n"
        << "                                filter only once the Doppler velocities of the last\n"
        << "                                10 s give the course to this 1-sigma (above 0 to 30),\n"
        << "                                and leave out those that climb or sink too steeply.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --outage-output <s>        Where nothing was written for more than 1 s (no GNSS, as\n"
        << "                                in a tunnel), also write the position and attitude\n"
        << "                                carried on by the IMU, every <s> (0.05 to 1) seconds.\n"
        << "                                Needs --base. Default: off\n"
        << "  --output-outage-return <s>  After this long without a position (5 to 600), set\n"
        << "                                position and velocity of the independent output filter\n"
        << "                                to the new ones once three positions over 2 s agree\n"
        << "                                with the Doppler velocity, even if --max-position-nis\n"
        << "                                refuses them.\n"
        << "                                Needs --output-lateral-constraint.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-reseed-settle <s>   For this long after --rtk-reseed-after-spp-gate has\n"
        << "                                restarted the RTK (above 0 to 60), the independent\n"
        << "                                output filter takes the code position instead of an RTK\n"
        << "                                position more than 6 m from it horizontally.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-rest-by-vibration   Without a GNSS speed for 2 s, the independent output\n"
        << "                                filter takes the car to stand still only if the IMU is\n"
        << "                                as quiet as it was at rest so far, its acceleration\n"
        << "                                steady, and the filter's own speed near zero; not\n"
        << "                                because the last GNSS speed was zero.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-rest-overrides-speed With --output-rest-by-vibration: an IMU that is steady\n"
        << "                                for 3 s overrules an own speed above 4 m/s, and any own\n"
        << "                                speed after 12 s. For road vehicles only.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-gyro-noise-from-rest Measure the noise of the gyros while the car stands\n"
        << "                                (from the 11th steady second on) and let the independent\n"
        << "                                output filter use it instead of the density of\n"
        << "                                --imu-grade where it is higher.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --output-doppler-robust      Solve the Doppler velocity of the independent output\n"
        << "                                filter with signals weighted by C/N0 and outliers\n"
        << "                                down-weighted; epochs whose signals disagree give none.\n"
        << "                                Also uses epochs without an RTK position, and tells a\n"
        << "                                stand-still by the vibration once GNSS is lost for 2 s.\n"
        << "                                Implies --output-latch-tilt-limit; combine with\n"
        << "                                --output-latch-tilt-sigma for another limit.\n"
        << "                                The RTK stream is unchanged. Default: off\n"
        << "  --max-position-nis <v>       Reject a GNSS position update if its normalized\n"
        << "                                innovation squared per observation exceeds this (guards\n"
        << "                                against RTK float-reconvergence jumps corrupting attitude\n"
        << "                                via the lever-arm coupling; <=0 disables). Default: 500.0\n"
        << "  --max-velocity-nis <v>       Same gate for the GNSS velocity update. Default: 500.0\n"
        << "  --max-consecutive-velocity-gate-rejections <n>\n"
        << "                                After this many consecutive velocity-gate\n"
        << "                                rejections, allow a bounded Doppler velocity-only\n"
        << "                                re-anchor (<=0 disables). Default: 3\n"
        << "  --max-gnss-velocity-reanchor-mps <mps>\n"
        << "                                Maximum velocity correction accepted by the\n"
        << "                                velocity-only re-anchor. Default: 20.0\n"
        << "  --max-consecutive-gate-rejections <n>\n"
        << "                                After this many consecutive position-gate rejections,\n"
        << "                                allow a trusted FIXED position-only re-anchor; FLOAT,\n"
        << "                                velocity, attitude, and bias updates are never forced\n"
        << "                                through (<=0 disables). Default: 30\n"
        << "  --preset <survey|low-cost|moving-base|odaiba>\n"
        << "                                RTK tuning preset, only used with --base (default: none)\n"
        << "  --preset vehicle-attitude-outage\n"
        << "                                Experimental: tested on development data only. The\n"
        << "                                options of vehicle-attitude, next, and for GNSS\n"
        << "                                outages such as tunnels these as well:\n"
        << presetHelp(vehicleAttitudeOutagePresetArguments())
        << "  --preset vehicle-attitude    Road vehicles, needs --base. Stands for these options;\n"
        << "                                a value given for one of them wins, before or after\n"
        << "                                it, and a later --preset replaces them all:\n"
        << presetHelp(vehicleAttitudePresetArguments())
        << "  --ratio <value>              RTK ambiguity ratio threshold (default: 3.0)\n"
        << "  --max-baseline-m <v>         Max RTK baseline length in meters (default: 20000)\n"
        << "  --elevation-mask-deg <v>     RTK elevation mask in degrees (default: 15)\n"
        << "  --base-ecef <x> <y> <z>      Override base ECEF position in meters\n"
        << "  --no-base-interp             Require exact rover/base epoch alignment (RTK path)\n"
        << "  --tight-dd-imu               Opt-in DD + IMU ESKF update. Code DD is committed; carrier DD\n"
        << "                                and ambiguity/partial-AR updates are shadow-gated by default\n"
        << "  --tight-dd-carrier-experimental\n"
        << "                                Commit carrier/ambiguity updates that pass the innovation\n"
        << "                                gate (research ablation; real-data validation found instability)\n"
        << "  --tight-dd-code-only         Diagnostic ablation: disable DD carrier/PAR rows\n"
        << "                                (requires --base; default: off)\n"
        << "  --max-epochs <n>             Stop after n GNSS observation epochs (0 = no limit)\n"
        << "  --rtk-ins-prior               Phase 1 GNSS/IMU coupling (--base only): feed the\n"
        << "                                ESKF's INS-predicted antenna ECEF position into\n"
        << "                                RTKProcessor as a KINEMATIC-epoch prior (replacing the\n"
        << "                                SPP-only reseed) whenever the fusion filter is\n"
        << "                                initialized, origin-anchored, and heading-converged.\n"
        << "                                Falls back to the legacy SPP reseed on any epoch\n"
        << "                                without a healthy prior (e.g. before alignment, or an\n"
        << "                                IMU gap). Default: off.\n"
        << "  --rtk-ins-prior-inflation <f> Multiplier applied to the ESKF's predicted-position\n"
        << "                                covariance before it seeds RTKProcessor's position\n"
        << "                                states (guards against the ESKF<-RTK<-ESKF feedback\n"
        << "                                loop entrenching a biased prediction). Only used with\n"
        << "                                --rtk-ins-prior. Default: 25.0\n"
        << "  --rtk-ins-prior-spp-gate      Only inject the prior on epochs where the raw rover\n"
        << "                                satellite count is below --rtk-ins-prior-min-sats\n"
        << "                                (the degraded-GNSS case the prior exists for). On by\n"
        << "                                default whenever --rtk-ins-prior is given; this flag is\n"
        << "                                an explicit no-op restating the default. See\n"
        << "                                --rtk-ins-prior-always to disable it.\n"
        << "  --rtk-ins-prior-min-sats <n>  Raw satellite count threshold for the SPP-degraded gate\n"
        << "                                (pre-QC ObservationData::getNumSatellites(), not the\n"
        << "                                post-QC PositionSolution::num_satellites -- runs much\n"
        << "                                higher, calibrate per-dataset). Default: 20\n"
        << "  --rtk-ins-prior-max-nis <f>   Only inject the prior when the ESKF's velocity-update\n"
        << "                                NIS-per-observation EMA is at or below this (the\n"
        << "                                filter's own health signal, see\n"
        << "                                LooseCouplingProcessor::getVelocityNisEma()). <=0\n"
        << "                                disables this gate. Default: 3.0\n"
        << "  --rtk-ins-prior-always        Restore Phase 1 v1 behavior: inject on every\n"
        << "                                isInitialized/isOriginSet/isHeadingConverged epoch,\n"
        << "                                disabling both the SPP-degraded gate and the NIS health\n"
        << "                                gate (for A/B comparison against the gated default).\n"
        << "  --tc-ins-time-update          M1 RTK-hosted tight coupling (--base only): replace the\n"
        << "                                kinematic SPP position wipe with an incremental IMU\n"
        << "                                antenna displacement anchored at RTK's FLOAT posterior.\n"
        << "                                Preserves position/ambiguity cross-covariance. Mutually\n"
        << "                                exclusive with --rtk-ins-prior. Default: off.\n"
        << "  --tc-ins-position-q-floor <m2>\n"
        << "                                Diagonal position process-noise floor added per applied\n"
        << "                                INS interval (default: 25 m^2).\n"
        << "  --tc-ins-max-sample-gap <s>  Invalidate an IMU interval containing a larger sample\n"
        << "                                gap and fall back to legacy RTK reseeding (default: 0.1 s).\n"
        << "  --tc-closed-loop             M3 TightCouplingProcessor path. Owns IMU intervals,\n"
        << "                                re-anchoring, ZUPT/NHC, and enables the M2 gate.\n"
        << "                                Mutually exclusive with --tc-ins-time-update. Default: off.\n"
        << "  --tc-doppler-rows            navi.776: rover-only between-satellite SD Doppler\n"
        << "                                observation rows (velocity observability). Requires\n"
        << "                                --tc-velocity-states. Default: off.\n"
        << "  --tc-reuse-update-factorization\n"
        << "                                Reuse the Kalman LU for NIS/row diagnostics when\n"
        << "                                NIS gates are disabled. Default: off.\n"
        << "  --tc-sequential-doppler-update\n"
        << "                                Apply phase/code and Doppler blocks sequentially\n"
        << "                                to reduce dense KF cost. Default: off.\n"
        << "  --tc-doppler-sigma <mps>     SD Doppler row sigma in m/s (default: 0.2)\n"
        << "  --tc-doppler-max-baseline <m>\n"
        << "                                Build Doppler rows only while the float baseline is\n"
        << "                                at or below this many meters (default: 0 = no gate)\n"
        << "  --tc-velocity-check <mps>    Restart the closed-loop INS from the epoch Doppler\n"
        << "                                velocity when the RTK velocity state is further than\n"
        << "                                this from it. Requires --tc-closed-loop. 0 = off\n"
        << "                                (default)\n"
        << "  --phase-motion-slip-threshold <m>\n"
        << "                                Find cycle slips from all carrier phases together: a\n"
        << "                                signal farther than this from the one displacement the\n"
        << "                                others agree on has slipped (e.g. 0.05; default: 0, off)\n"
        << "  --low-ratio-guard-threshold <ratio>, --low-ratio-min-fixed-ambiguities <n>\n"
        << "                                Below this ratio a FIX needs n fixed ambiguities,\n"
        << "                                as for `gnss solve` (default: 0, off)\n"
        << "  --rtk-doppler-slip-mean      Test for cycle slips with the mean Doppler of both\n"
        << "                                epochs at every interval. Default: only for epochs\n"
        << "                                more than 0.22 s apart\n"
        << "  --rtk-reseed-after-spp-gate  When an INS-seeded FLOAT is rejected for being over\n"
        << "                                150 m from the code position, start the next epoch\n"
        << "                                from the code position, not from the rejected one.\n"
        << "                                Without it RTK may never return after a long outage.\n"
        << "                                Default: off\n"
        << "  --navi776-tc                 Enable the validated navi.776 short-baseline combo:\n"
        << "                                closed loop + velocity states + Doppler rows\n"
        << "                                (sigma 0.5, 1000 m gate) + gated adaptive noise\n"
        << "                                (1000 m), and --independent-output-filter with --base.\n"
        << "                                Flags given after this one override it.\n"
        << "  --imu-time-offset <s>        navi.776: constant GNSS-IMU time offset applied to\n"
        << "                                all IMU timestamps at load (positive = IMU later).\n"
        << "                                Default: 0.0 (exact no-op).\n"
        << "  --imu-time-offset-score-start-epoch <n>\n"
        << "                                With --gnss-pos, exclude the first n GNSS epochs\n"
        << "                                from J while retaining them as filter warm-up\n"
        << "  --tc-velocity-states         M4 ECEF velocity states appended after legacy RTK state.\n"
        << "                                Requires --tc-closed-loop. Default: off.\n"
        << "  --tc-tdcp-diagnostics        M5 measurement-neutral SD-TDCP vs Doppler diagnostics.\n"
        << "                                Requires --tc-velocity-states. Default: off.\n"
        << "  --tc-cp-pr-threshold <m>     M2 fixed-candidate CP-vs-PR gate (on with --tc-closed-loop):\n"
        << "                                per-pair absolute innovation threshold (default: 10).\n"
        << "  --tc-cp-pr-min-pairs <n>     Minimum non-GLONASS DD pairs to evaluate (default: 4).\n"
        << "  --tc-cp-pr-max-bad-pairs <n> Allowed above-threshold pairs (default: 1).\n"
        << "  --tc-cp-pr-escalation <n>    Consecutive vetoes before DDPR-LS anchor (default: 2).\n"
        << "  --tc-ddpr-fde-threshold <m>  DDPR-LS outlier threshold (default: 10).\n"
        << "  --tc-ddpr-max-fde-removals <n> Maximum DDPR-LS row removals (default: 3).\n"
        << "  --arfilter / --no-arfilter   Force RTK subset-AR filter margin on/off, overriding\n"
        << "                                whatever --preset set (mirrors `gnss solve`'s flag).\n"
        << "  --rtk-snr-weighting          Inflate RTK observation variance for low-SNR links\n"
        << "                                (mirrors `gnss solve`; default: off)\n"
        << "  --rtk-snr-reference-dbhz <v> No inflation at/above this SNR (default: 45.0)\n"
        << "  --rtk-snr-max-variance-scale <v>\n"
        << "                                Clamp low-SNR variance inflation (default: 25.0)\n"
        << "  --max-subset-ar-drop-steps <n>\n"
        << "                                Max worst-variance DD pairs dropped during subset AR\n"
        << "                                (mirrors `gnss solve`; default: RTKConfig's own, 6)\n"
        << "  --hold-kalman-update         Apply held DD integers as a Kalman pseudo-observation\n"
        << "                                instead of overwriting the ambiguities\n"
        << "                                (mirrors `gnss solve`; default: off)\n"
        << "  --hold-kalman-update-validated-only\n"
        << "                                With --hold-kalman-update, apply it only after a\n"
        << "                                validated AR fix, not after the hold-fix fallback\n"
        << "                                (mirrors `gnss solve`; default: off)\n"
        << "  --min-fix-satellites <k>     Min non-reference satellites in an ambiguity-resolution\n"
        << "                                FIX (mirrors `gnss solve`; default: 0 = off)\n"
        << "  --rtk-pos-out <path>          Also write the per-epoch RTK (pre-fusion) solution\n"
        << "                                stream to <path>, in the same format `gnss solve`\n"
        << "                                writes -- lets the PPC scoring pipeline evaluate the\n"
        << "                                RTK solution alone, independent of the ESKF's own\n"
        << "                                smoothing (--base only; default: off)\n"
        << "  --cmc-ref                    Phase 2a: CMC-aware DD reference-satellite selection\n"
        << "                                with hysteresis (mirrors `gnss solve`; default: off)\n"
        << "  --cmc-ref-level <m>           CMC suspect-classification threshold in meters\n"
        << "                                (default: 0.75). No effect without --cmc-ref\n"
        << "  --cmc-ref-switch-epochs <k>   Consecutive suspect/non-suspect epochs required\n"
        << "                                before switching away/back (default: 3)\n"
        << "  --cmc-ref-return-min-elev <deg>\n"
        << "                                Elevation margin (degrees) required before a switch-\n"
        << "                                back is considered (default: 5.0)\n"
        << "  --cmc-ref-switch-max-elev-drop <deg>\n"
        << "                                Elevation-quality gate on switch-away only: only\n"
        << "                                switch if the replacement is within this many\n"
        << "                                degrees below the suspect reference (default: 10.0)\n"
        << "  --cmc-ref-switch-min-elev <deg>\n"
        << "                                Companion absolute floor for the switch-away\n"
        << "                                replacement's elevation (default: 30.0)\n"
        << "  --verbose                    Print periodic per-epoch progress\n"
        << "  --quiet                      Suppress run summary\n"
        << "  -h, --help                   Show concise everyday-use help\n"
        << "  --help-advanced              Show this complete option reference\n";
}

// Converts the fusion filter's body(FLU)->ENU attitude quaternion into
// roll/pitch/yaw (degrees), using the same aerospace 3-2-1 (yaw-pitch-roll)
// Euler decomposition reference.csv's Applanix POS LV roll/pitch/heading
// columns follow (body FRD, world NED). FLU/ENU -> FRD/NED is a pure
// axis-sign/permutation change (no physical rotation), so R_frd_ned =
// P * R_flu_enu * D, with D = diag(1,-1,-1) (FLU->FRD: negate left/up) and
// P mapping ENU->NED ((N,E,D) = (y_enu, x_enu, -z_enu)). This is validation
// tooling only (docs/design.md's reference.csv attitude truth, task B), not
// part of the library's public state representation.
struct EulerAnglesDeg {
    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_deg = 0.0;
};

EulerAnglesDeg fluEnuQuaternionToNedEulerDeg(const Eigen::Quaterniond& attitude_body_to_enu) {
    const Eigen::Matrix3d r_flu_enu = attitude_body_to_enu.toRotationMatrix();
    Eigen::Matrix3d d = Eigen::Matrix3d::Identity();
    d(1, 1) = -1.0;
    d(2, 2) = -1.0;
    Eigen::Matrix3d p;
    p << 0.0, 1.0, 0.0,
         1.0, 0.0, 0.0,
         0.0, 0.0, -1.0;
    const Eigen::Matrix3d r_frd_ned = p * r_flu_enu * d;

    EulerAnglesDeg angles;
    angles.yaw_deg = std::atan2(r_frd_ned(1, 0), r_frd_ned(0, 0)) * 180.0 / M_PI;
    if (angles.yaw_deg < 0.0) angles.yaw_deg += 360.0;
    angles.pitch_deg =
        std::atan2(-r_frd_ned(2, 0), std::sqrt(r_frd_ned(2, 1) * r_frd_ned(2, 1) +
                                               r_frd_ned(2, 2) * r_frd_ned(2, 2))) *
        180.0 / M_PI;
    angles.roll_deg = std::atan2(r_frd_ned(2, 1), r_frd_ned(2, 2)) * 180.0 / M_PI;
    return angles;
}

class AttitudeCsvWriter {
public:
    /// Per-axis floor (deg) added in quadrature to the reported sigma only.
    Eigen::Vector3d sigma_floor_deg = Eigen::Vector3d::Zero();
    /// --output-mounting-yaw: two more columns.
    bool write_mounting_yaw = false;
    /// --attitude-mounting-pitch: two more columns after those.
    bool write_mounting_pitch = false;

    struct Mounting {
        double yaw_rad = 0.0, yaw_sigma_rad = 0.0;
        double pitch_rad = 0.0, pitch_sigma_rad = 0.0;
    };

    bool open(const std::string& path) {
        if (path.empty()) {
            return true;
        }
        file_.open(path);
        if (!file_.is_open()) {
            return false;
        }
        file_ << "gps_week,tow,roll_deg,pitch_deg,yaw_deg,roll_sigma_deg,pitch_sigma_deg,yaw_sigma_deg"
              << (write_mounting_yaw ? ",mounting_yaw_deg,mounting_yaw_sigma_deg" : "")
              << (write_mounting_pitch ? ",mounting_pitch_deg,mounting_pitch_sigma_deg\n" : "\n");
        return true;
    }

    /// attitude_error_cov_rad2: the filter's body-frame attitude error
    /// covariance (rad^2); written as 1-sigma roll/pitch/yaw in degrees.
    void write(const libgnss::GNSSTime& time, const Eigen::Quaterniond& attitude_body_to_enu,
               const Eigen::Matrix3d& attitude_error_cov_rad2, double yaw_sigma_scale,
               double tilt_sigma_scale,
               const Mounting& mounting) {
        if (!file_.is_open()) {
            return;
        }
        const auto angles = fluEnuQuaternionToNedEulerDeg(attitude_body_to_enu);
        Eigen::Matrix3d rpy_cov = libgnss::attitude::fluEnuToFrdNedRpyCovarianceDeg2(
            attitude_body_to_enu, attitude_error_cov_rad2);
        rpy_cov(2, 2) *= yaw_sigma_scale * yaw_sigma_scale;
        rpy_cov.topLeftCorner<2, 2>() *= tilt_sigma_scale * tilt_sigma_scale;
        file_ << time.week << "," << std::fixed << std::setprecision(3) << time.tow << ","
              << std::setprecision(4) << angles.roll_deg << "," << angles.pitch_deg << ","
              << angles.yaw_deg;
        for (int k = 0; k < 3; ++k) {
            file_ << "," << std::sqrt(std::max(rpy_cov(k, k), 0.0) +
                                       sigma_floor_deg(k) * sigma_floor_deg(k));
        }
        if (write_mounting_yaw) {
            file_ << "," << mounting.yaw_rad * 180.0 / M_PI << "," << mounting.yaw_sigma_rad * 180.0 / M_PI;
        }
        if (write_mounting_pitch) {
            file_ << "," << mounting.pitch_rad * 180.0 / M_PI << "," << mounting.pitch_sigma_rad * 180.0 / M_PI;
        }
        file_ << "\n";
    }

private:
    std::ofstream file_;
};

AttitudeCsvWriter::Mounting mountingOf(const libgnss::LooseCouplingProcessor& filter) {
    return {filter.mountingYawRad(), filter.mountingYawSigmaRad(), filter.mountingPitch().angleRad(),
            filter.mountingPitch().sigmaRad()};
}

[[noreturn]] void argumentError(const std::string& message, const char* program_name) {
    std::cerr << "Argument error: " << message << "\n\n";
    printUsage(program_name);
    std::exit(1);
}

FuseOptions parseArguments(int argc, char* argv[]) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        }
        if (arg == "--help-advanced") {
            printAdvancedUsage(argv[0]);
            std::exit(0);
        }
    }

    const libgnss_apps::TomlCliSchema schema{
        "gnss_fuse",
        {
            {"--base-interp", ""},
        },
        {
            {"--arfilter", "--no-arfilter"},
            {"--base-interp", "--no-base-interp"},
            {"--independent-output-filter", "--no-independent-output-filter"},
            {"--nhc", "--no-nhc"},
            {"--navi776-tc", ""},
            {"--zupt", "--no-zupt"},
            {"--zupt-gnss-speed-gate", "--no-zupt-gnss-speed-gate"},
        },
        {
            {"--base-ecef", libgnss_apps::TomlArrayStyle::SEPARATE_ARGUMENTS},
            {"--imu-boresight-rpy-deg", libgnss_apps::TomlArrayStyle::COMMA_JOINED},
            {"--attitude-sigma-floor-deg", libgnss_apps::TomlArrayStyle::COMMA_JOINED},
            {"--imu-misalignment-rpy-deg", libgnss_apps::TomlArrayStyle::COMMA_JOINED},
            {"--lever-arm", libgnss_apps::TomlArrayStyle::COMMA_JOINED},
        },
    };
    std::vector<std::string> expanded_arguments =
        libgnss_apps::expandTomlConfigArguments(argc, argv, schema);
    const std::string vehicle_preset = expandVehiclePreset(expanded_arguments);
    std::vector<char*> expanded_argv;
    expanded_argv.reserve(expanded_arguments.size());
    for (auto& argument : expanded_arguments) {
        expanded_argv.push_back(argument.data());
    }
    argc = static_cast<int>(expanded_argv.size());
    argv = expanded_argv.data();

    FuseOptions options;
    options.vehicle_preset = vehicle_preset;
    // LooseCouplingProcessor::Config's own library-wide default for both of
    // these is 0.0 (no innovation gating at all -- see
    // fusion_update::applyDenseUpdate, threshold<=0 disables the check).
    // That default was never exercised against real RTK-outage/reacquisition
    // behavior before this app could supply a GNSS velocity (docs/design.md
    // Doppler-velocity task): validating on PPC tokyo/run1 surfaced that an
    // RTK float solution reconverging after an outage can report a
    // deceptively tight position_covariance while its actual position is
    // tens of meters off (a known RTK/float-ambiguity failure mode already
    // guarded against *inside* RTKProcessor's own float-vs-trusted jump
    // gates -- rtk_validation.hpp -- but those guards don't reach this
    // fusion-filter consumption path). Applied ungated, that single bad
    // epoch's residual gets projected through the position update's
    // lever-arm/attitude Jacobian and can tip the whole attitude estimate
    // over (observed: roll/pitch diverging for the remainder of the run).
    // Set conservative-but-real default gates here (this app's own policy,
    // not a change to the library default) rather than shipping ungated by
    // default; both remain overridable via --max-position-nis/--max-velocity-nis.
    //
    // A gated update is never retried ungated. Once the position channel has
    // rejected this many consecutive epochs, a FIXED solution may perform a
    // position-only re-anchor; velocity, attitude, and bias states remain
    // protected by their ordinary NIS gate.
    options.fusion_config.max_position_update_nis_per_observation = 500.0;
    options.fusion_config.max_velocity_update_nis_per_observation = 500.0;
    options.fusion_config.max_consecutive_gate_rejections = 30;
    options.fusion_config.max_consecutive_velocity_gate_rejections = 3;
    options.fusion_config.max_gnss_velocity_reanchor_mps = 20.0;
    std::string imu_grade = "tactical";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        // MSVC counts every `else if` as one more nesting level and rejects
        // chains deeper than 128 (C1061), so the option chain is split in
        // two: the first half `continue`s once it has consumed `arg`.
        bool matched = true;
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--help-advanced") {
            printAdvancedUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--data-dir") {
            options.data_dir = requireValue(arg, i, argc, argv);
        } else if (arg == "--rover") {
            options.rover_path = requireValue(arg, i, argc, argv);
        } else if (arg == "--base") {
            options.base_path = requireValue(arg, i, argc, argv);
        } else if (arg == "--nav") {
            options.nav_path = requireValue(arg, i, argc, argv);
        } else if (arg == "--gnss-pos") {
            options.gnss_pos_path = requireValue(arg, i, argc, argv);
        } else if (arg == "--imu") {
            options.imu_path = requireValue(arg, i, argc, argv);
        } else if (arg == "--imu-format") {
            const std::string format = requireValue(arg, i, argc, argv);
            if (format == "ppc") {
                options.rtklibexplorer_imu_format = false;
            } else if (format == "rtklibexplorer-sf") {
                options.rtklibexplorer_imu_format = true;
            } else {
                argumentError("--imu-format must be ppc or rtklibexplorer-sf",
                              argv[0]);
            }
        } else if (arg == "--imu-boresight-rpy-deg") {
            options.imu_boresight_flu = boresightImuToVehicleFlu(
                parseVector3(requireValue(arg, i, argc, argv), arg));
            options.imu_boresight_enabled = true;
        } else if (arg == "--imu-misalignment-rpy-deg") {
            options.imu_raw_to_body_flu = rtklibExplorerRawToBodyFlu(
                parseVector3(requireValue(arg, i, argc, argv), arg));
            options.imu_mount_rotation_enabled = true;
        } else if (arg == "--out") {
            options.out_path = requireValue(arg, i, argc, argv);
        } else if (arg == "--kml") {
            options.kml_path = requireValue(arg, i, argc, argv);
            options.write_kml = true;
        } else if (arg == "--attitude-csv") {
            options.attitude_csv_path = requireValue(arg, i, argc, argv);
        } else if (arg == "--attitude-sigma-floor-deg") {
            options.attitude_sigma_floor_deg = parseVector3(requireValue(arg, i, argc, argv), arg);
            if (!options.attitude_sigma_floor_deg.allFinite() ||
                (options.attitude_sigma_floor_deg.array() < 0.0).any()) {
                argumentError("--attitude-sigma-floor-deg needs three finite values >= 0", argv[0]);
            }
        } else if (arg == "--integrity-student-t-front-end") {
            options.integrity_student_t_front_end = true;
        } else if (arg ==
                   "--integrity-student-t-all-measurements") {
            options.integrity_student_t_front_end = true;
            options.integrity_student_t_all_measurements = true;
        } else if (arg ==
                   "--integrity-student-t-degrees-of-freedom") {
            options.integrity_student_t_degrees_of_freedom =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
            if (options.integrity_student_t_degrees_of_freedom <= 0.0) {
                argumentError(
                    "--integrity-student-t-degrees-of-freedom must be > 0",
                    argv[0]);
            }
        } else if (arg ==
                   "--integrity-laplacian-all-measurements") {
            options.integrity_student_t_front_end = true;
            options.integrity_student_t_all_measurements = true;
            options.integrity_laplacian_all_measurements = true;
        } else if (arg ==
                   "--integrity-huber-all-measurements") {
            options.integrity_student_t_front_end = true;
            options.integrity_student_t_all_measurements = true;
            options.integrity_huber_all_measurements = true;
        } else if (arg ==
                   "--integrity-heavy-tail-activation-sigma") {
            options.integrity_heavy_tail_activation_sigma =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
            if (options.integrity_heavy_tail_activation_sigma < 0.0) {
                argumentError(
                    "--integrity-heavy-tail-activation-sigma must be >= 0",
                    argv[0]);
            }
        } else if (arg == "--lever-arm") {
            options.fusion_config.lever_arm_body =
                parseVector3(requireValue(arg, i, argc, argv), arg);
        } else if (arg == "--zupt") {
            options.fusion_config.zupt_enable = true;
        } else if (arg == "--no-zupt") {
            options.fusion_config.zupt_enable = false;
        } else if (arg == "--zupt-gnss-speed-gate") {
            options.fusion_config.zupt_gnss_speed_gate_enable = true;
        } else if (arg == "--no-zupt-gnss-speed-gate") {
            options.fusion_config.zupt_gnss_speed_gate_enable = false;
        } else if (arg == "--zupt-gnss-speed-threshold-mps") {
            options.fusion_config.zupt_gnss_speed_gate_threshold_mps =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--nhc") {
            options.fusion_config.nhc_enable = true;
        } else if (arg == "--no-nhc") {
            options.fusion_config.nhc_enable = false;
        } else if (arg == "--imu-grade") {
            imu_grade = requireValue(arg, i, argc, argv);
        } else if (arg == "--align-vel-thresh") {
            options.fusion_config.align_velocity_threshold_mps =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--align-static-window-s") {
            options.fusion_config.align_static_window_s =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--align-heading-window-s") {
            options.fusion_config.align_heading_window_s =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--align-heading-min-samples") {
            options.fusion_config.align_heading_min_samples =
                libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--align-heading-max-scatter-deg") {
            options.fusion_config.align_heading_max_course_scatter_deg =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--heading-recovery-nis") {
            options.fusion_config.heading_recovery_nis_threshold =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--heading-recovery-min-bad-epochs") {
            options.fusion_config.heading_recovery_min_bad_epochs =
                libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--heading-recovery-cooldown-epochs") {
            options.fusion_config.heading_recovery_cooldown_epochs =
                libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--heading-latch-direction-check") {
            options.heading_latch_direction_check = true;
        } else if (arg == "--consider-before-heading-latch") {
            options.fusion_config.consider_attitude_and_biases_before_heading_latch = true;
        } else if (arg == "--independent-output-filter") {
            options.independent_output_filter_choice = true;
        } else if (arg == "--no-independent-output-filter") {
            options.independent_output_filter_choice = false;
        } else if (arg == "--output-lateral-constraint") {
            options.output_lateral_constraint = true;
        } else if (arg == "--attitude-yaw-sigma-scaling") {
            options.fusion_config.yaw_sigma_scale_enable = true;
        } else if (arg == "--attitude-tilt-sigma-scaling") {
            options.fusion_config.tilt_sigma_scale_enable = true;
        } else if (arg == "--attitude-mounting-pitch") {
            options.fusion_config.mounting_pitch_enable = true;
        } else if (arg == "--output-heading-hold") {
            options.output_heading_hold = true;
        } else if (arg == "--output-heading-hold-steady-rate") {
            options.output_heading_hold = true;
            options.output_heading_hold_steady_rate = true;
        } else if (arg == "--output-mounting-yaw") {
            options.output_mounting_yaw = true;
        } else if (arg == "--output-outage-vertical") {
            options.output_outage_vertical = true;
        } else if (arg == "--output-prelatch-guard") {
            options.output_prelatch_guard = true;
        } else if (arg == "--output-heading-from-positions") {
            options.output_heading_from_positions = true;
            options.output_prelatch_guard = true;
        } else if (arg == "--output-float-covariance") {
            options.output_float_covariance = true;
        } else if (arg == "--output-doppler-sigma-from-imu") {
            options.output_doppler_sigma_from_imu = true;
        } else if (arg == "--output-doppler-label-check") {
            options.output_doppler_label_check = true;
        } else if (arg == "--output-doppler-robust") {
            options.output_doppler_robust = true;
            options.output_latch_tilt_limit = true;
        } else if (arg == "--output-latch-tilt-limit") {
            options.output_latch_tilt_limit = true;
        } else if (arg == "--output-latch-tilt-keep-correlations") {
            options.output_latch_tilt_limit = true;
            options.output_latch_tilt_keep_correlations = true;
        } else if (arg == "--output-rest-level-covariance") {
            options.output_rest_level_covariance = true;
        } else if (arg == "--output-latch-turn-covariance") {
            options.output_latch_turn_covariance = true;
        } else if (arg == "--output-latch-course-sigma") {
            options.output_latch_course_sigma_deg = std::stod(requireValue(arg, i, argc, argv));
            if (!(options.output_latch_course_sigma_deg > 0.0 && options.output_latch_course_sigma_deg <= 30.0)) {
                argumentError("--output-latch-course-sigma must be above 0 and at most 30 deg", argv[0]);
            }
        } else if (arg == "--output-rest-by-vibration") {
            options.output_rest_by_vibration = true;
        } else if (arg == "--output-rest-overrides-speed") {
            options.output_rest_overrides_speed = true;
        } else if (arg == "--output-gyro-noise-from-rest") {
            options.output_gyro_noise_from_rest = true;
        } else if (arg == "--outage-output") {
            options.outage_output_s = std::stod(requireValue(arg, i, argc, argv));
            if (!(options.outage_output_s >= 0.05 && options.outage_output_s <= 1.0)) {
                argumentError("--outage-output must be from 0.05 to 1 s", argv[0]);
            }
        } else if (arg == "--output-outage-return") {
            options.output_outage_return_s = std::stod(requireValue(arg, i, argc, argv));
            if (!(options.output_outage_return_s >= 5.0 && options.output_outage_return_s <= 600.0)) {
                argumentError("--output-outage-return must be from 5 to 600 s", argv[0]);
            }
        } else if (arg == "--output-reseed-settle") {
            options.output_reseed_settle_s = std::stod(requireValue(arg, i, argc, argv));
            if (!(options.output_reseed_settle_s > 0.0 && options.output_reseed_settle_s <= 60.0)) {
                argumentError("--output-reseed-settle must be above 0 and at most 60 s", argv[0]);
            }
        } else if (arg == "--output-latch-tilt-sigma") {
            options.output_latch_tilt_limit = true;
            options.output_latch_tilt_sigma_deg = std::stod(requireValue(arg, i, argc, argv));
            if (!(options.output_latch_tilt_sigma_deg > 0.0 && options.output_latch_tilt_sigma_deg <= 90.0)) {
                argumentError("--output-latch-tilt-sigma must be above 0 and at most 90 deg", argv[0]);
            }
        } else {
            matched = false;
        }
        if (matched) {
            continue;
        }

        if (arg == "--max-position-nis") {
            options.fusion_config.max_position_update_nis_per_observation =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--max-velocity-nis") {
            options.fusion_config.max_velocity_update_nis_per_observation =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--max-consecutive-velocity-gate-rejections") {
            options.fusion_config.max_consecutive_velocity_gate_rejections =
                libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--max-gnss-velocity-reanchor-mps") {
            options.fusion_config.max_gnss_velocity_reanchor_mps =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--max-consecutive-gate-rejections") {
            options.fusion_config.max_consecutive_gate_rejections =
                libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--preset") {
            options.rtk_preset = requireValue(arg, i, argc, argv);
        } else if (arg == "--ratio") {
            options.ratio_threshold = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
            options.ratio_threshold_set = true;
        } else if (arg == "--ar-policy") {
            const auto value = requireValue(arg, i, argc, argv);
            if (value == "extended") {
                options.ar_policy =
                    libgnss::RTKProcessor::RTKConfig::ARPolicy::
                        EXTENDED;
            } else if (value == "demo5-continuous") {
                options.ar_policy =
                    libgnss::RTKProcessor::RTKConfig::ARPolicy::
                        DEMO5_CONTINUOUS;
            } else {
                argumentError(
                    "unsupported --ar-policy value: " + value,
                    argv[0]);
            }
        } else if (arg == "--glonass-ar") {
            const auto value = requireValue(arg, i, argc, argv);
            if (value == "off") {
                options.glonass_ar_mode =
                    libgnss::RTKProcessor::RTKConfig::
                        GlonassARMode::OFF;
            } else if (value == "on") {
                options.glonass_ar_mode =
                    libgnss::RTKProcessor::RTKConfig::
                        GlonassARMode::ON;
            } else if (value == "autocal") {
                options.glonass_ar_mode =
                    libgnss::RTKProcessor::RTKConfig::
                        GlonassARMode::AUTOCAL;
            } else {
                argumentError(
                    "unsupported --glonass-ar value: " + value,
                    argv[0]);
            }
        } else if (arg == "--max-pos-jump") {
            options.max_position_jump_m =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-update-outlier-threshold") {
            options.rtk_update_outlier_threshold =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--max-baseline-m") {
            options.max_baseline_length_m = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--elevation-mask-deg") {
            options.elevation_mask_deg = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--base-ecef") {
            if (i + 3 >= argc) {
                throw std::invalid_argument("--base-ecef requires 3 values");
            }
            options.base_position_ecef =
                Eigen::Vector3d(libgnss_apps::optionDouble(arg, argv[i + 1]), libgnss_apps::optionDouble(arg, argv[i + 2]), libgnss_apps::optionDouble(arg, argv[i + 3]));
            i += 3;
            options.base_position_override = true;
        } else if (arg == "--no-base-interp") {
            options.enable_base_interpolation = false;
        } else if (arg == "--tight-dd-imu") {
            options.tightly_coupled_dd_imu = true;
        } else if (arg == "--tight-dd-carrier-experimental") {
            options.tightly_coupled_dd_imu = true;
            options.fusion_config.tight_dd_commit_carrier_updates = true;
        } else if (arg == "--tight-dd-code-only") {
            options.tightly_coupled_dd_imu = true;
            options.tightly_coupled_dd_code_only = true;
        } else if (arg == "--max-epochs") {
            options.max_epochs = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--verbose") {
            options.verbose = true;
        } else if (arg == "--quiet") {
            options.quiet = true;
        } else if (arg == "--rtk-ins-prior") {
            options.rtk_ins_prior = true;
        } else if (arg == "--rtk-ins-prior-inflation") {
            options.rtk_ins_prior_inflation = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-ins-prior-spp-gate") {
            options.rtk_ins_prior_spp_gate = true;
        } else if (arg == "--rtk-ins-prior-min-sats") {
            options.rtk_ins_prior_min_sats = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-ins-prior-max-nis") {
            options.rtk_ins_prior_max_nis = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-ins-prior-always") {
            options.rtk_ins_prior_spp_gate = false;
            options.rtk_ins_prior_max_nis = 0.0;
        } else if (arg == "--tc-ins-time-update") {
            options.tc_ins_time_update = true;
        } else if (arg == "--navi776-tc") {
            // Validated navi.776 short-baseline combo (docs/navi776_techniques.md,
            // combined-configuration table): M3 closed loop + M4 velocity
            // states + SD Doppler rows (sigma 0.5, gated 1000 m) + gated
            // innovation-adaptive measurement noise. Positional: flags given
            // AFTER this one override its settings.
            options.tc_closed_loop = true;
            options.tc_velocity_states = true;
            options.tc_doppler_rows = true;
            options.tc_reuse_update_factorization = true;
            options.tc_sequential_doppler_update = true;
            options.tc_doppler_sigma_mps = 0.5;
            options.tc_doppler_max_baseline_m = 1000.0;
            options.rtk_adaptive_noise = true;
            options.rtk_adaptive_noise_max_baseline_m = 1000.0;
            // Also requests the independent output filter, resolved after
            // parsing (needs --base); --no-independent-output-filter wins
            // whatever its position.
            options.navi776_tc = true;
        } else if (arg == "--tc-closed-loop") {
            options.tc_closed_loop = true;
        } else if (arg == "--tc-velocity-states") {
            options.tc_velocity_states = true;
        } else if (arg == "--tc-doppler-rows") {
            options.tc_doppler_rows = true;
        } else if (arg == "--tc-reuse-update-factorization") {
            options.tc_reuse_update_factorization = true;
        } else if (arg == "--tc-sequential-doppler-update") {
            options.tc_sequential_doppler_update = true;
        } else if (arg == "--tc-doppler-sigma") {
            options.tc_doppler_sigma_mps = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-doppler-max-baseline") {
            options.tc_doppler_max_baseline_m = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-velocity-check") {
            options.tc_velocity_check_mps = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--phase-motion-slip-threshold") {
            options.phase_motion_slip_threshold =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--low-ratio-guard-threshold") {
            options.low_ratio_guard_threshold =
                libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--low-ratio-min-fixed-ambiguities") {
            options.low_ratio_min_fixed_ambiguities =
                libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-doppler-slip-mean") {
            options.rtk_doppler_slip_mean = true;
        } else if (arg == "--rtk-reseed-after-spp-gate") {
            options.rtk_reseed_after_spp_gate = true;
        } else if (arg == "--imu-time-offset") {
            options.imu_time_offset_s = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--imu-time-offset-score-start-epoch") {
            options.imu_time_offset_score_start_epoch =
                libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-tdcp-diagnostics") {
            options.tc_tdcp_diagnostics = true;
        } else if (arg == "--tc-ins-position-q-floor") {
            options.tc_ins_position_q_floor_m2 = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-ins-max-sample-gap") {
            options.tc_ins_max_sample_gap_s = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-cp-pr-threshold") {
            options.tc_cp_pr_threshold_m = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-cp-pr-min-pairs") {
            options.tc_cp_pr_min_pairs = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-cp-pr-max-bad-pairs") {
            options.tc_cp_pr_max_bad_pairs = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-cp-pr-escalation") {
            options.tc_cp_pr_escalation_epochs = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-ddpr-fde-threshold") {
            options.tc_ddpr_fde_threshold_m = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--tc-ddpr-max-fde-removals") {
            options.tc_ddpr_max_fde_removals = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--arfilter") {
            options.arfilter_override = true;
            options.arfilter_value = true;
        } else if (arg == "--no-arfilter") {
            options.arfilter_override = true;
            options.arfilter_value = false;
        } else if (arg == "--rtk-snr-weighting") {
            options.rtk_snr_weighting = true;
        } else if (arg == "--rtk-snr-reference-dbhz") {
            options.rtk_snr_reference_dbhz = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-snr-max-variance-scale") {
            options.rtk_snr_max_variance_scale = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--max-subset-ar-drop-steps") {
            options.max_subset_ar_drop_steps = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--hold-kalman-update") {
            options.hold_kalman_update = true;
        } else if (arg == "--hold-kalman-update-validated-only") {
            options.hold_kalman_update_validated_only = true;
        } else if (arg == "--min-fix-satellites") {
            options.min_fix_satellites = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
            if (options.min_fix_satellites < 0) {
                argumentError("--min-fix-satellites must be >= 0", argv[0]);
            }
        } else if (arg == "--rtk-adaptive-noise") {
            options.rtk_adaptive_noise = true;
        } else if (arg == "--rtk-single-stabilizer") {
            options.rtk_single_stabilizer = true;
        } else if (arg == "--rtk-adaptive-noise-alpha-phase") {
            options.rtk_adaptive_noise_alpha_phase = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-adaptive-noise-alpha-code") {
            options.rtk_adaptive_noise_alpha_code = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-adaptive-noise-min-scale") {
            options.rtk_adaptive_noise_min_scale = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-adaptive-noise-max-scale") {
            options.rtk_adaptive_noise_max_scale = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-adaptive-noise-max-baseline") {
            options.rtk_adaptive_noise_max_baseline_m = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--rtk-adaptive-noise-phase-only") {
            options.rtk_adaptive_noise_phase_only = true;
        } else if (arg == "--rtk-adaptive-noise-per-system-alpha") {
            options.rtk_adaptive_noise_per_system_alpha = true;
        } else if (arg == "--rtk-pos-out") {
            options.rtk_pos_out = requireValue(arg, i, argc, argv);
        } else if (arg == "--cmc-ref") {
            options.cmc_aware_reference_selection = true;
        } else if (arg == "--cmc-ref-level") {
            options.cmc_ref_level_m = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--cmc-ref-switch-epochs") {
            options.cmc_ref_switch_epochs = libgnss_apps::optionInt(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--cmc-ref-return-min-elev") {
            options.cmc_ref_return_min_elev_deg = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--cmc-ref-switch-max-elev-drop") {
            options.cmc_ref_switch_max_elev_drop_deg = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else if (arg == "--cmc-ref-switch-min-elev") {
            options.cmc_ref_switch_min_elev_deg = libgnss_apps::optionDouble(arg, requireValue(arg, i, argc, argv));
        } else {
            argumentError("unknown or incomplete argument: " + arg, argv[0]);
        }
    }

    applyImuGradePreset(imu_grade, options.fusion_config.process_noise);

    if (!options.data_dir.empty()) {
        if (options.gnss_pos_path.empty()) {
            if (options.rover_path.empty()) options.rover_path = options.data_dir + "/rover.obs";
            if (options.base_path.empty()) options.base_path = options.data_dir + "/base.obs";
            if (options.nav_path.empty()) options.nav_path = options.data_dir + "/base.nav";
        }
        if (options.imu_path.empty()) options.imu_path = options.data_dir + "/imu.csv";
    }

    if (!options.vehicle_preset.empty() && options.base_path.empty()) {
        argumentError("--preset " + options.vehicle_preset + " requires --base", argv[0]);
    }

    if (options.independent_output_filter_choice.has_value()) {
        options.independent_output_filter = *options.independent_output_filter_choice;
        if (!options.independent_output_filter && options.navi776_tc) {
            options.independent_output_filter_reason = "--no-independent-output-filter";
        }
    } else if (options.navi776_tc) {
        if (options.base_path.empty()) {
            options.independent_output_filter_reason = "--navi776-tc without --base";
        } else {
            options.independent_output_filter = true;
            options.independent_output_filter_reason = "--navi776-tc";
        }
    }

    if (options.output_lateral_constraint && !options.independent_output_filter) {
        argumentError(
            "--output-lateral-constraint needs the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.output_mounting_yaw && !options.output_lateral_constraint) {
        argumentError("--output-mounting-yaw needs --output-lateral-constraint", argv[0]);
    }

    if (options.output_outage_vertical && !options.output_lateral_constraint) {
        argumentError("--output-outage-vertical needs --output-lateral-constraint", argv[0]);
    }

    if (options.output_float_covariance && !options.independent_output_filter) {
        argumentError(
            "--output-float-covariance needs the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }
    if (options.output_doppler_sigma_from_imu && !options.independent_output_filter) {
        argumentError(
            "--output-doppler-sigma-from-imu needs the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }
    if (options.output_heading_hold && !options.independent_output_filter) {
        argumentError(
            "--output-heading-hold needs the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.output_prelatch_guard && !options.independent_output_filter) {
        argumentError(
            "--output-prelatch-guard needs the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.output_doppler_label_check && !options.independent_output_filter) {
        argumentError(
            "--output-doppler-label-check needs the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if ((options.output_rest_level_covariance || options.output_latch_turn_covariance ||
         options.output_latch_course_sigma_deg > 0.0) &&
        !options.independent_output_filter) {
        argumentError(
            "--output-rest-level-covariance, --output-latch-turn-covariance and --output-latch-course-sigma "
            "need the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.output_rest_by_vibration && !options.independent_output_filter) {
        argumentError(
            "--output-rest-by-vibration needs the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.output_rest_overrides_speed && !options.output_rest_by_vibration) {
        argumentError("--output-rest-overrides-speed needs --output-rest-by-vibration", argv[0]);
    }

    if (options.output_gyro_noise_from_rest && !options.independent_output_filter) {
        argumentError(
            "--output-gyro-noise-from-rest needs the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.output_reseed_settle_s > 0.0 &&
        !(options.independent_output_filter && options.rtk_reseed_after_spp_gate)) {
        argumentError(
            "--output-reseed-settle needs --rtk-reseed-after-spp-gate and the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.outage_output_s > 0.0 && options.base_path.empty()) {
        argumentError("--outage-output needs --base", argv[0]);
    }

    if (options.output_outage_return_s > 0.0 &&
        !(options.independent_output_filter && options.output_lateral_constraint)) {
        argumentError(
            "--output-outage-return needs --output-lateral-constraint and the independent output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.output_latch_tilt_limit && !options.independent_output_filter) {
        argumentError(
            "--output-doppler-robust, --output-latch-tilt-limit, --output-latch-tilt-keep-correlations and "
            "--output-latch-tilt-sigma need the independent "
            "output filter "
            "(--independent-output-filter, or --navi776-tc with --base)",
            argv[0]);
    }

    if (options.gnss_pos_path.empty() && options.rover_path.empty()) {
        argumentError("--rover is required unless --gnss-pos is supplied", argv[0]);
    }
    if (options.gnss_pos_path.empty() && options.nav_path.empty()) {
        argumentError("--nav is required unless --gnss-pos is supplied", argv[0]);
    }
    if (options.imu_path.empty()) argumentError("--imu is required", argv[0]);
    if (!options.gnss_pos_path.empty() &&
        (!options.rover_path.empty() || !options.base_path.empty() ||
         !options.nav_path.empty())) {
        argumentError("--gnss-pos is mutually exclusive with --rover/--base/--nav",
                      argv[0]);
    }
    if (options.tightly_coupled_dd_imu && options.base_path.empty()) {
        argumentError("--tight-dd-imu requires --base", argv[0]);
    }
    if (options.hold_kalman_update_validated_only && !options.hold_kalman_update) {
        argumentError("--hold-kalman-update-validated-only requires --hold-kalman-update",
                      argv[0]);
    }
    if (options.independent_output_filter && options.base_path.empty()) {
        argumentError("--independent-output-filter requires --base", argv[0]);
    }
    if (options.tightly_coupled_dd_imu) {
        options.fusion_config.position_updates_require_fixed = true;
    }
    if (!std::isfinite(options.fusion_config.zupt_gnss_speed_gate_threshold_mps) ||
        options.fusion_config.zupt_gnss_speed_gate_threshold_mps < 0.0) {
        argumentError(
            "--zupt-gnss-speed-threshold-mps must be finite and non-negative",
            argv[0]);
    }
    if (options.fusion_config.max_consecutive_velocity_gate_rejections < 0) {
        argumentError(
            "--max-consecutive-velocity-gate-rejections must be non-negative",
            argv[0]);
    }
    if (!std::isfinite(options.fusion_config.max_gnss_velocity_reanchor_mps) ||
        options.fusion_config.max_gnss_velocity_reanchor_mps < 0.0) {
        argumentError(
            "--max-gnss-velocity-reanchor-mps must be finite and non-negative",
            argv[0]);
    }
    if (options.max_epochs < 0) argumentError("--max-epochs must be non-negative", argv[0]);
    if (options.imu_time_offset_score_start_epoch < 0) {
        argumentError("--imu-time-offset-score-start-epoch must be non-negative",
                      argv[0]);
    }
    if (options.rtk_ins_prior && options.tc_ins_time_update) {
        argumentError("--rtk-ins-prior and --tc-ins-time-update are mutually exclusive", argv[0]);
    }
    if (options.tc_closed_loop && (options.tc_ins_time_update || options.rtk_ins_prior)) {
        argumentError("--tc-closed-loop is mutually exclusive with legacy INS prior/time-update modes",
                      argv[0]);
    }
    if (options.tc_doppler_rows && !options.tc_velocity_states) {
        argumentError("--tc-doppler-rows requires --tc-velocity-states", argv[0]);
    }
    if (options.tc_velocity_states && !options.tc_closed_loop) {
        argumentError("--tc-velocity-states requires --tc-closed-loop", argv[0]);
    }
    if (options.tc_tdcp_diagnostics && !options.tc_velocity_states) {
        argumentError("--tc-tdcp-diagnostics requires --tc-velocity-states", argv[0]);
    }
    if (!std::isfinite(options.tc_ins_position_q_floor_m2) ||
        options.tc_ins_position_q_floor_m2 < 0.0) {
        argumentError("--tc-ins-position-q-floor must be finite and >= 0", argv[0]);
    }
    if (!std::isfinite(options.tc_ins_max_sample_gap_s) ||
        options.tc_ins_max_sample_gap_s <= 0.0) {
        argumentError("--tc-ins-max-sample-gap must be finite and > 0", argv[0]);
    }
    if (!std::isfinite(options.tc_cp_pr_threshold_m) || options.tc_cp_pr_threshold_m <= 0.0) {
        argumentError("--tc-cp-pr-threshold must be finite and > 0", argv[0]);
    }
    if (options.tc_cp_pr_min_pairs < 1 || options.tc_cp_pr_max_bad_pairs < 0 ||
        options.tc_cp_pr_escalation_epochs < 1) {
        argumentError("CP-vs-PR counts must be positive (max bad pairs may be zero)", argv[0]);
    }
    if (!std::isfinite(options.tc_ddpr_fde_threshold_m) ||
        options.tc_ddpr_fde_threshold_m < 0.0 || options.tc_ddpr_max_fde_removals < 0) {
        argumentError("DDPR FDE settings must be finite and non-negative", argv[0]);
    }
    if (!std::isfinite(options.tc_velocity_check_mps) || options.tc_velocity_check_mps < 0.0) {
        argumentError("--tc-velocity-check must be finite and non-negative", argv[0]);
    }
    if (options.tc_velocity_check_mps > 0.0 && !options.tc_closed_loop) {
        argumentError("--tc-velocity-check requires --tc-closed-loop (or --navi776-tc)", argv[0]);
    }
    if (options.cmc_ref_switch_epochs < 1) {
        argumentError("--cmc-ref-switch-epochs must be >= 1", argv[0]);
    }
    if (options.cmc_ref_return_min_elev_deg < 0.0) {
        argumentError("--cmc-ref-return-min-elev must be >= 0", argv[0]);
    }
    if (options.cmc_ref_switch_max_elev_drop_deg < 0.0) {
        argumentError("--cmc-ref-switch-max-elev-drop must be >= 0", argv[0]);
    }
    if (options.cmc_ref_switch_min_elev_deg < 0.0) {
        argumentError("--cmc-ref-switch-min-elev must be >= 0", argv[0]);
    }

    return options;
}

// SPP-only path (no --base): mirrors the original gnss_fuse behavior, used
// as a fallback when no base station is available.
// Run-summary line for a run where --navi776-tc asked for the independent
// output filter but it stayed off (no --base, or the explicit opt-out).
void printIndependentOutputFilterOffReason(const FuseOptions& options) {
    if (!options.independent_output_filter &&
        !options.independent_output_filter_reason.empty()) {
        std::cout << "Independent output filter: off ("
                  << options.independent_output_filter_reason << ")\n";
    }
}

// Counts the signals that the RINEX header labels as another band
// (libgnss::carrierPhaseContradictsCode); their Doppler is unusable too.
class SignalLabelCheck {
public:
    void add(const libgnss::ObservationData& epoch, const libgnss::NavigationData& nav) {
        for (const auto& obs : epoch.observations) {
            if (!obs.valid || !obs.has_pseudorange || !obs.has_carrier_phase) continue;
            auto& [total, wrong] = counts_[{obs.satellite.system, obs.signal}];
            ++total;
            wrong += libgnss::carrierPhaseContradictsCode(
                obs, nav.getEphemeris(obs.satellite, epoch.time));
        }
    }

    void warn(const std::string& path) const {
        for (const auto& [key, count] : counts_) {
            if (count.first < 100 || count.second < 0.5 * count.first) continue;
            std::cerr << "Warning: in " << path << " the carrier phase of "
                      << libgnss::SatelliteId(key.first, 1).toString().substr(0, 1) << " signal at "
                      << std::fixed << std::setprecision(2)
                      << libgnss::signalFrequencyHz(key.second, nullptr) / 1.0e6
                      << " MHz does not match its code range in " << count.second << " of "
                      << count.first << " observations. "
                         "The header probably labels the columns wrongly: correct it, or use "
                         "--output-doppler-label-check.\n"
                      << std::defaultfloat;
        }
    }

private:
    std::map<std::pair<libgnss::GNSSSystem, libgnss::SignalType>, std::pair<int, int>> counts_;
};

// Run-summary line for --heading-latch-direction-check, from the filter
// that writes --out.
void printHeadingLatchDirectionCheck(const FuseOptions& options,
                                          const libgnss::LooseCouplingProcessor& writer) {
    if (!options.heading_latch_direction_check) return;
    std::cout << "Heading latch direction check: on (flips: "
              << writer.latchDirectionCheckFlipCount()
              << ", last LLR: " << writer.lastLatchDirectionLlr() << ")\n";
}

int runSppFusion(const FuseOptions& options, libgnss::ImuSeries& imu_series,
                 const libgnss::ImuAxisConvention& axis_convention,
                 const libgnss::NavigationData& nav_data) {
    libgnss::io::RINEXReader obs_reader;
    if (!obs_reader.open(options.rover_path)) {
        std::cerr << "Error: failed to open observation file: " << options.rover_path << "\n";
        return 1;
    }
    libgnss::io::RINEXReader::RINEXHeader obs_header;
    if (!obs_reader.readHeader(obs_header)) {
        std::cerr << "Error: failed to read observation header: " << options.rover_path << "\n";
        return 1;
    }

    libgnss::ProcessorConfig spp_processor_config;
    spp_processor_config.mode = libgnss::PositioningMode::SPP;
    libgnss::SPPProcessor spp_processor;
    if (!spp_processor.initialize(spp_processor_config)) {
        std::cerr << "Error: failed to initialize SPP processor\n";
        return 1;
    }

    libgnss::LooseCouplingProcessor::Config main_filter_config = options.fusion_config;
    main_filter_config.heading_latch_direction_check =
        options.heading_latch_direction_check;
    libgnss::LooseCouplingProcessor fusion_processor(main_filter_config);
    libgnss::Solution fused_solution;
    AttitudeCsvWriter attitude_writer;
    attitude_writer.sigma_floor_deg = options.attitude_sigma_floor_deg;
    attitude_writer.write_mounting_pitch = options.fusion_config.mounting_pitch_enable;
    if (!attitude_writer.open(options.attitude_csv_path)) {
        std::cerr << "Error: failed to open attitude CSV: " << options.attitude_csv_path << "\n";
        return 1;
    }
    size_t imu_cursor = 0;
    int processed_epochs = 0;
    int valid_solutions = 0;

    libgnss::ObservationData obs;
    while (obs_reader.readObservationEpoch(obs)) {
        if (options.max_epochs > 0 && processed_epochs >= options.max_epochs) {
            break;
        }
        if (obs_header.approximate_position.norm() > 0.0) {
            obs.receiver_position = obs_header.approximate_position;
        }

        while (imu_cursor < imu_series.samples.size() &&
               imu_series.samples[imu_cursor].time <= obs.time) {
            libgnss::ImuSample sample = imu_series.samples[imu_cursor];
            transformImuSample(sample, options, axis_convention);
            fusion_processor.processImuSample(sample);
            ++imu_cursor;
        }

        const auto spp_solution = spp_processor.processEpoch(obs, nav_data);
        if (spp_solution.isValid()) {
            fusion_processor.processGnssSolution(spp_solution);
            ++valid_solutions;
        }

        if (fusion_processor.isOriginSet()) {
            fused_solution.addSolution(fusion_processor.toAntennaPositionSolution());
            attitude_writer.write(fusion_processor.state().nominal.time,
                                  fusion_processor.state().nominal.attitude_body_to_enu,
                                  fusion_processor.state().covariance.block<3, 3>(
                                      libgnss::fusion_index::ATTITUDE,
                                      libgnss::fusion_index::ATTITUDE),
                                  fusion_processor.yawSigmaScale(), fusion_processor.tiltSigmaScale(), mountingOf(fusion_processor));
        }
        ++processed_epochs;
    }

    if (!fused_solution.writeToFile(options.out_path)) {
        std::cerr << "Error: failed to write fused solution file: " << options.out_path << "\n";
        return 1;
    }
    if (options.write_kml && !fused_solution.writeKML(options.kml_path)) {
        std::cerr << "Error: failed to write KML file: " << options.kml_path << "\n";
        return 1;
    }

    if (!options.quiet) {
        std::cout << "GNSS half: SPP (no --base provided)\n";
        std::cout << "IMU samples loaded: " << imu_series.samples.size() << "\n";
        std::cout << "GNSS epochs processed: " << processed_epochs << "\n";
        std::cout << "Valid SPP solutions: " << valid_solutions << "\n";
        std::cout << "Fused epochs written: " << fused_solution.size() << "\n";
        std::cout << "Fusion initialized: " << (fusion_processor.isInitialized() ? "yes" : "no") << "\n";
        // isHeadingAligned() only means "a latch has happened at some point"
        // -- it used to print "yes" even on runs where the latch was badly
        // wrong and never recovered (PPC nagoya/run1 investigation).
        // isHeadingConverged() is the real health signal: aligned AND the
        // recent velocity-innovation NIS still corroborates that latch.
        std::cout << "Heading aligned: " << (fusion_processor.isHeadingAligned() ? "yes" : "no") << "\n";
        std::cout << "Heading converged: " << (fusion_processor.isHeadingConverged() ? "yes" : "no") << "\n";
        printIndependentOutputFilterOffReason(options);
        printHeadingLatchDirectionCheck(options, fusion_processor);
        std::cout << "Output: " << options.out_path << "\n";
        if (options.write_kml) {
            std::cout << "KML: " << options.kml_path << "\n";
        }
    }
    return 0;
}

// Precomputed-solution path (--gnss-pos): drives the same Stage-1 ESKF from
// a LibGNSS++ or RTKLIB .pos stream. This is useful when raw observations or
// base data are unavailable but an external GNSS position+velocity solution
// and raw IMU are available (for example rtklibexplorer/GNSS_IMU).
int runPositionSolutionFusion(
    const FuseOptions& options, libgnss::ImuSeries& imu_series,
    const libgnss::ImuAxisConvention& axis_convention) {
    libgnss::Solution gnss_solution;
    if (!gnss_solution.loadFromFile(options.gnss_pos_path)) {
        std::cerr << "Error: failed to load GNSS solution file: "
                  << options.gnss_pos_path << "\n";
        return 1;
    }
    gnss_solution.sortByTime();

    libgnss::LooseCouplingProcessor::Config main_filter_config = options.fusion_config;
    main_filter_config.heading_latch_direction_check =
        options.heading_latch_direction_check;
    libgnss::LooseCouplingProcessor fusion_processor(main_filter_config);
    libgnss::Solution fused_solution;
    AttitudeCsvWriter attitude_writer;
    attitude_writer.sigma_floor_deg = options.attitude_sigma_floor_deg;
    attitude_writer.write_mounting_pitch = options.fusion_config.mounting_pitch_enable;
    if (!attitude_writer.open(options.attitude_csv_path)) {
        std::cerr << "Error: failed to open attitude CSV: "
                  << options.attitude_csv_path << "\n";
        return 1;
    }

    size_t imu_cursor = 0;
    int processed_epochs = 0;
    int valid_solutions = 0;
    int correction_epochs = 0;
    double correction_sum_squares = 0.0;

    for (const auto& solution : gnss_solution.solutions) {
        if (options.max_epochs > 0 && processed_epochs >= options.max_epochs) {
            break;
        }
        while (imu_cursor < imu_series.samples.size() &&
               imu_series.samples[imu_cursor].time <= solution.time) {
            libgnss::ImuSample sample = imu_series.samples[imu_cursor];
            transformImuSample(sample, options, axis_convention);
            fusion_processor.processImuSample(sample);
            ++imu_cursor;
        }

        const bool can_measure_correction =
            solution.isValid() && fusion_processor.isInitialized() &&
            fusion_processor.isOriginSet() &&
            processed_epochs >= options.imu_time_offset_score_start_epoch;
        if (solution.isValid()) {
            fusion_processor.processGnssSolution(solution);
            ++valid_solutions;
        }
        if (can_measure_correction &&
            fusion_processor.lastGnssPositionUpdateApplied()) {
            const double correction_sq =
                fusion_processor.lastGnssPositionCorrectionEnu().squaredNorm();
            if (std::isfinite(correction_sq)) {
                correction_sum_squares += correction_sq;
                ++correction_epochs;
            }
        }

        if (fusion_processor.isOriginSet()) {
            fused_solution.addSolution(fusion_processor.toAntennaPositionSolution());
            attitude_writer.write(
                fusion_processor.state().nominal.time,
                fusion_processor.state().nominal.attitude_body_to_enu,
                fusion_processor.state().covariance.block<3, 3>(
                    libgnss::fusion_index::ATTITUDE, libgnss::fusion_index::ATTITUDE),
                fusion_processor.yawSigmaScale(), fusion_processor.tiltSigmaScale(), mountingOf(fusion_processor));
        }
        ++processed_epochs;
    }

    if (!fused_solution.writeToFile(options.out_path)) {
        std::cerr << "Error: failed to write fused solution file: "
                  << options.out_path << "\n";
        return 1;
    }
    if (options.write_kml && !fused_solution.writeKML(options.kml_path)) {
        std::cerr << "Error: failed to write KML file: " << options.kml_path
                  << "\n";
        return 1;
    }

    const double score =
        correction_epochs > 0
            ? correction_sum_squares / static_cast<double>(correction_epochs)
            : std::numeric_limits<double>::quiet_NaN();
    std::cout << "imu_time_offset_score:"
              << " offset_s=" << options.imu_time_offset_s
              << " J_mean_sq_correction_m2=" << score
              << " correction_epochs=" << correction_epochs
              << " applied_updates=" << correction_epochs << "\n";

    if (!options.quiet) {
        std::cout << "GNSS half: precomputed position solution\n"
                  << "IMU samples loaded: " << imu_series.samples.size() << "\n"
                  << "GNSS epochs processed: " << processed_epochs << "\n"
                  << "Valid GNSS solutions: " << valid_solutions << "\n"
                  << "Fused epochs written: " << fused_solution.size() << "\n"
                  << "Fusion initialized: "
                  << (fusion_processor.isInitialized() ? "yes" : "no") << "\n";
        printIndependentOutputFilterOffReason(options);
        printHeadingLatchDirectionCheck(options, fusion_processor);
        std::cout << "Output: " << options.out_path << "\n";
    }
    return 0;
}

// RTK path (--base provided): drives libgnss::RTKProcessor over the
// rover/base RINEX pair using the exact same epoch-alignment helpers
// (libgnss_apps::interpolateBaseEpoch et al.) apps/native/gnss_solve.cpp uses, so
// the GNSS half of `gnss fuse` is the same RTK pipeline as `gnss solve`
// rather than a re-implementation (docs/design.md 5). Solution quality
// flows into the fusion filter for free: RTKProcessor already populates
// PositionSolution::position_covariance (small for FIXED, larger for
// FLOAT), and LooseCouplingProcessor::processGnssSolution() consumes that
// covariance directly (fusion_processor.cpp), so a FIXED epoch pulls the
// filter harder than a FLOAT/degraded epoch with no extra plumbing needed.
int runRtkFusion(const FuseOptions& options, libgnss::ImuSeries& imu_series,
                 const libgnss::ImuAxisConvention& axis_convention,
                 const libgnss::NavigationData& nav_data) {
    libgnss::io::RINEXReader rover_reader;
    if (!rover_reader.open(options.rover_path)) {
        std::cerr << "Error: cannot open rover observation file: " << options.rover_path << "\n";
        return 1;
    }
    libgnss::io::RINEXReader::RINEXHeader rover_header;
    if (!rover_reader.readHeader(rover_header)) {
        std::cerr << "Error: failed to read rover observation header\n";
        return 1;
    }

    libgnss::io::RINEXReader base_reader;
    if (!base_reader.open(options.base_path)) {
        std::cerr << "Error: cannot open base observation file: " << options.base_path << "\n";
        return 1;
    }
    libgnss::io::RINEXReader::RINEXHeader base_header;
    if (!base_reader.readHeader(base_header)) {
        std::cerr << "Error: failed to read base observation header\n";
        return 1;
    }

    Eigen::Vector3d base_position = Eigen::Vector3d::Zero();
    if (options.base_position_override) {
        base_position = options.base_position_ecef;
    } else if (base_header.approximate_position.norm() > 0.0) {
        base_position = base_header.approximate_position;
    } else {
        std::cerr << "Error: base position unavailable. Use --base-ecef to override.\n";
        return 1;
    }

    libgnss::RTKProcessor::RTKConfig rtk_config;
    rtk_config.max_baseline_length = options.max_baseline_length_m;
    rtk_config.ar_mode = libgnss::RTKProcessor::RTKConfig::AmbiguityResolutionMode::CONTINUOUS;
    rtk_config.ar_policy = options.ar_policy;
    rtk_config.glonass_ar_mode = options.glonass_ar_mode;
    rtk_config.max_position_jump_m =
        options.max_position_jump_m;
    if (options.rtk_update_outlier_threshold > 0.0) {
        rtk_config.outlier_threshold =
            options.rtk_update_outlier_threshold;
    }
    if (options.ratio_threshold_set) {
        rtk_config.ratio_threshold = options.ratio_threshold;
        rtk_config.ambiguity_ratio_threshold = options.ratio_threshold;
    }
    rtk_config.elevation_mask = options.elevation_mask_deg * M_PI / 180.0;
    rtk_config.enable_fixed_anchor_float_stabilization =
        options.tc_doppler_rows &&
        options.rtk_adaptive_noise &&
        options.tc_doppler_max_baseline_m == 1000.0 &&
        options.rtk_adaptive_noise_max_baseline_m == 1000.0;
    rtk_config.enable_fixed_anchor_single_stabilization =
        options.rtk_single_stabilizer;
    rtk_config.enable_doppler_measurement_rows = options.tc_doppler_rows;
    rtk_config.reuse_kalman_factorization_for_nis =
        options.tc_reuse_update_factorization;
    rtk_config.sequential_doppler_update =
        options.tc_sequential_doppler_update;
    rtk_config.doppler_row_sigma_mps = options.tc_doppler_sigma_mps;
    rtk_config.doppler_row_max_baseline_m = options.tc_doppler_max_baseline_m;
    rtk_config.doppler_slip_mean_doppler = options.rtk_doppler_slip_mean;
    rtk_config.phase_motion_slip_threshold = options.phase_motion_slip_threshold;
    rtk_config.low_ratio_guard_threshold = options.low_ratio_guard_threshold;
    rtk_config.low_ratio_min_fixed_ambiguities = options.low_ratio_min_fixed_ambiguities;
    rtk_config.ins_prior_reseed_after_spp_gate = options.rtk_reseed_after_spp_gate;
    rtk_config.ins_time_update_position_q_floor_m2 = options.tc_ins_position_q_floor_m2;
    rtk_config.cp_pr_fixed_gate_threshold_m = options.tc_cp_pr_threshold_m;
    rtk_config.cp_pr_fixed_gate_min_pairs = options.tc_cp_pr_min_pairs;
    rtk_config.cp_pr_fixed_gate_max_bad_pairs = options.tc_cp_pr_max_bad_pairs;
    rtk_config.cp_pr_fixed_gate_escalation_epochs = options.tc_cp_pr_escalation_epochs;
    rtk_config.ddpr_anchor_fde_threshold_m = options.tc_ddpr_fde_threshold_m;
    rtk_config.ddpr_anchor_max_fde_removals = options.tc_ddpr_max_fde_removals;
    // RTK tuning passthroughs (see FuseOptions doc comment): never touched
    // by any preset, so safe to assign unconditionally before the preset
    // call runs.
    rtk_config.enable_snr_weighting = options.rtk_snr_weighting;
    rtk_config.snr_reference_dbhz = options.rtk_snr_reference_dbhz;
    rtk_config.snr_max_variance_scale = options.rtk_snr_max_variance_scale;
    rtk_config.enable_adaptive_measurement_noise = options.rtk_adaptive_noise;
    rtk_config.adaptive_noise_alpha_phase = options.rtk_adaptive_noise_alpha_phase;
    rtk_config.adaptive_noise_alpha_code = options.rtk_adaptive_noise_alpha_code;
    rtk_config.adaptive_noise_min_variance_scale = options.rtk_adaptive_noise_min_scale;
    rtk_config.adaptive_noise_max_variance_scale = options.rtk_adaptive_noise_max_scale;
    rtk_config.adaptive_noise_max_baseline_m = options.rtk_adaptive_noise_max_baseline_m;
    rtk_config.adaptive_noise_phase_only = options.rtk_adaptive_noise_phase_only;
    rtk_config.adaptive_noise_per_system_alpha = options.rtk_adaptive_noise_per_system_alpha;
    if (options.max_subset_ar_drop_steps >= 0) {
        rtk_config.max_subset_drop_steps_for_ar = options.max_subset_ar_drop_steps;
    }
    rtk_config.hold_ambiguity_kalman_update = options.hold_kalman_update;
    rtk_config.hold_ambiguity_kalman_update_validated_only =
        options.hold_kalman_update_validated_only;
    rtk_config.min_fix_satellites = options.min_fix_satellites;
    rtk_config.cmc_aware_reference_selection = options.cmc_aware_reference_selection;
    rtk_config.cmc_ref_level_m = options.cmc_ref_level_m;
    rtk_config.cmc_ref_switch_epochs = options.cmc_ref_switch_epochs;
    rtk_config.cmc_ref_return_min_elev_deg = options.cmc_ref_return_min_elev_deg;
    rtk_config.cmc_ref_switch_max_elev_drop_deg = options.cmc_ref_switch_max_elev_drop_deg;
    rtk_config.cmc_ref_switch_min_elev_deg = options.cmc_ref_switch_min_elev_deg;
    if (!libgnss_apps::applyRtkConfigPreset(options.rtk_preset, rtk_config)) {
        std::cerr << "Error: unsupported --preset value: " << options.rtk_preset << "\n";
        return 1;
    }
    // --arfilter/--no-arfilter always win over whatever the preset set,
    // since they were requested explicitly after preset resolution would
    // have run (mirrors apps/gnss_solve.cpp's has_ar_filter_override).
    if (options.arfilter_override) {
        rtk_config.enable_ar_filter = options.arfilter_value;
    }
    // A non-default --ratio always wins over whatever the preset set, since
    // it was requested explicitly after preset resolution would have run.
    if (options.ratio_threshold_set) {
        rtk_config.ratio_threshold = options.ratio_threshold;
        rtk_config.ambiguity_ratio_threshold = options.ratio_threshold;
    }
    // The heavy-tail (Student-t / Huber / Laplacian) front-end: a
    // measurement-domain robust weight on the primary RTK update
    // (docs/ppc_rtk_vs_gnss_imu_fusion.md).
    rtk_config.student_t_front_end.enabled =
        options.integrity_student_t_front_end;
    rtk_config.student_t_front_end.code_only =
        !options.integrity_student_t_all_measurements;
    rtk_config.student_t_front_end.degrees_of_freedom =
        options.integrity_student_t_degrees_of_freedom;
    rtk_config.student_t_front_end.activation_threshold_sigma =
        options.integrity_heavy_tail_activation_sigma;
    if (options.integrity_laplacian_all_measurements) {
        rtk_config.student_t_front_end.weight_model =
            libgnss::rtk_update::HeavyTailWeightModel::
                LAPLACIAN;
    } else if (options.integrity_huber_all_measurements) {
        rtk_config.student_t_front_end.weight_model =
            libgnss::rtk_update::HeavyTailWeightModel::
                HUBER;
    }
    libgnss::RtkImuFusionProcessor::Config rtk_imu_config;
    rtk_imu_config.fusion_config = options.fusion_config;
    rtk_imu_config.independent_output_filter = options.independent_output_filter;
    rtk_imu_config.output_filter_heading_hold = options.output_heading_hold;
    rtk_imu_config.output_filter_heading_hold_steady_rate = options.output_heading_hold_steady_rate;
    rtk_imu_config.output_filter_mounting_yaw = options.output_mounting_yaw;
    rtk_imu_config.output_filter_outage_vertical = options.output_outage_vertical;
    rtk_imu_config.output_filter_prelatch_guard = options.output_prelatch_guard;
    rtk_imu_config.tc_velocity_check_mps = options.tc_velocity_check_mps;
    rtk_imu_config.output_filter_heading_from_positions = options.output_heading_from_positions;
    rtk_imu_config.output_filter_float_covariance = options.output_float_covariance;
    rtk_imu_config.output_filter_velocity_sigma_from_imu = options.output_doppler_sigma_from_imu;
    rtk_imu_config.output_filter_doppler_label_check =
        options.output_doppler_label_check;
    rtk_imu_config.output_filter_robust_doppler = options.output_doppler_robust;
    rtk_imu_config.output_filter_rest_level_covariance = options.output_rest_level_covariance;
    rtk_imu_config.output_filter_latch_turn_covariance = options.output_latch_turn_covariance;
    rtk_imu_config.output_filter_latch_course_sigma_deg = options.output_latch_course_sigma_deg;
    rtk_imu_config.output_filter_outage_return_s = options.output_outage_return_s;
    rtk_imu_config.output_filter_reseed_settle_s = options.output_reseed_settle_s;
    rtk_imu_config.output_filter_rest_by_vibration = options.output_rest_by_vibration;
    rtk_imu_config.output_filter_rest_overrides_speed = options.output_rest_overrides_speed;
    rtk_imu_config.output_filter_gyro_noise_from_rest = options.output_gyro_noise_from_rest;
    constexpr double kLatchTiltSigmaDeg = 3.0;
    if (options.output_latch_tilt_limit) {
        const double sigma_deg =
            options.output_latch_tilt_sigma_deg > 0.0 ? options.output_latch_tilt_sigma_deg : kLatchTiltSigmaDeg;
        rtk_imu_config.output_filter_latch_max_tilt_sigma_rad = sigma_deg * M_PI / 180.0;
        rtk_imu_config.output_filter_latch_tilt_limit_keeps_correlations = options.output_latch_tilt_keep_correlations;
    }
    rtk_imu_config.output_filter_lateral_constraint = options.output_lateral_constraint;
    // The reverse-start check goes to the filter that writes --out.
    rtk_imu_config.output_filter_direction_check = options.heading_latch_direction_check;
    rtk_imu_config.fusion_config.heading_latch_direction_check =
        options.heading_latch_direction_check && !options.independent_output_filter;
    rtk_imu_config.rtk_ins_prior = options.rtk_ins_prior;
    rtk_imu_config.rtk_ins_prior_inflation = options.rtk_ins_prior_inflation;
    rtk_imu_config.rtk_ins_prior_spp_gate = options.rtk_ins_prior_spp_gate;
    rtk_imu_config.rtk_ins_prior_min_sats = options.rtk_ins_prior_min_sats;
    rtk_imu_config.rtk_ins_prior_max_nis = options.rtk_ins_prior_max_nis;
    rtk_imu_config.record_ins_prior_signals = options.verbose;
    rtk_imu_config.tc_ins_time_update = options.tc_ins_time_update;
    rtk_imu_config.tc_closed_loop = options.tc_closed_loop;
    rtk_imu_config.tc_velocity_states = options.tc_velocity_states;
    rtk_imu_config.tc_tdcp_diagnostics = options.tc_tdcp_diagnostics;
    rtk_imu_config.tc_ins_max_sample_gap_s = options.tc_ins_max_sample_gap_s;
    rtk_imu_config.tightly_coupled_dd_imu = options.tightly_coupled_dd_imu;
    rtk_imu_config.tightly_coupled_dd_code_only = options.tightly_coupled_dd_code_only;
    libgnss::RtkImuFusionProcessor rtk_imu(rtk_imu_config, rtk_config, base_position);
    libgnss::Solution fused_solution;
    // Opt-in (--rtk-pos-out): the raw per-epoch RTK PositionSolution stream,
    // before it ever reaches the fusion filter -- see FuseOptions doc
    // comment. Left empty/unused unless options.rtk_pos_out is set.
    libgnss::Solution rtk_solution_log;
    AttitudeCsvWriter attitude_writer;
    attitude_writer.sigma_floor_deg = options.attitude_sigma_floor_deg;
    attitude_writer.write_mounting_pitch = options.fusion_config.mounting_pitch_enable;
    attitude_writer.write_mounting_yaw = options.output_mounting_yaw;
    if (!attitude_writer.open(options.attitude_csv_path)) {
        std::cerr << "Error: failed to open attitude CSV: " << options.attitude_csv_path << "\n";
        return 1;
    }

    libgnss::ObservationData rover_obs;
    libgnss::ObservationData base_obs;
    libgnss::ObservationData previous_base_obs;
    bool has_previous_base = false;
    bool rover_ok = rover_reader.readObservationEpoch(rover_obs);
    bool base_ok = base_reader.readObservationEpoch(base_obs);
    if (!rover_ok) {
        std::cerr << "Error: no rover epochs available\n";
        return 1;
    }
    if (!base_ok) {
        std::cerr << "Error: no base epochs available\n";
        return 1;
    }

    if (rover_header.approximate_position.norm() > 0.0) {
        rover_obs.receiver_position = rover_header.approximate_position;
    } else {
        rover_obs.receiver_position = base_position + Eigen::Vector3d(3000.0, 0.0, 0.0);
    }

    size_t imu_cursor = 0;
    int processed_epochs = 0;
    int valid_solutions = 0;
    int fixed_solutions = 0;
    int exact_base_epochs = 0;
    int interpolated_base_epochs = 0;
    int skipped_rover_epochs = 0;
    SignalLabelCheck signal_labels;

    using EpochOutput = libgnss::RtkImuFusionProcessor::EpochResult;
    size_t outage_rows = 0;
    std::vector<EpochOutput> carried;  // --outage-output: rows since the last one written
    bool has_last_row = false;
    libgnss::GNSSTime last_row_time;
    libgnss::GNSSTime last_written_time;
    const auto write_output = [&](const EpochOutput& row) {
        fused_solution.addSolution(row.output);
        attitude_writer.write(row.attitude_time, row.attitude_body_to_enu, row.attitude_error_cov_rad2,
                              row.yaw_sigma_scale, row.tilt_sigma_scale,
                              {row.mounting_yaw_rad, row.mounting_yaw_sigma_rad, row.mounting_pitch_rad,
                               row.mounting_pitch_sigma_rad});
    };
    // Writes the carried rows if they fill a gap of more than 1 s up to `end`.
    const auto close_gap = [&](const libgnss::GNSSTime& end) {
        if (!carried.empty() && libgnss_apps::timeDiffSeconds(end, last_written_time) > 1.0 + 1e-3) {
            for (const auto& row : carried) {
                if (libgnss_apps::timeDiffSeconds(end, row.attitude_time) >= 0.5 * options.outage_output_s) {
                    write_output(row);
                    ++outage_rows;
                }
            }
        }
        carried.clear();
    };

    while (rover_ok) {
        if (options.max_epochs > 0 && processed_epochs >= options.max_epochs) {
            break;
        }
        libgnss::ObservationData lower_base_obs = previous_base_obs;
        bool have_lower_base = has_previous_base;

        while (base_ok &&
               libgnss_apps::timeDiffSeconds(base_obs.time, rover_obs.time) < -kExactTimeToleranceSeconds) {
            lower_base_obs = base_obs;
            have_lower_base = true;
            previous_base_obs = base_obs;
            has_previous_base = true;

            libgnss::ObservationData next_base_obs;
            base_ok = base_reader.readObservationEpoch(next_base_obs);
            if (base_ok) {
                base_obs = std::move(next_base_obs);
            }
        }

        libgnss::ObservationData aligned_base_obs;
        const double exact_dt = base_ok
            ? std::abs(libgnss_apps::timeDiffSeconds(base_obs.time, rover_obs.time))
            : std::numeric_limits<double>::infinity();
        bool have_aligned_base = false;

        if (base_ok && exact_dt <= kExactTimeToleranceSeconds) {
            aligned_base_obs = base_obs;
            exact_base_epochs++;
            have_aligned_base = true;
        } else if (options.enable_base_interpolation && base_ok && have_lower_base &&
                   libgnss_apps::timeDiffSeconds(rover_obs.time, lower_base_obs.time) >=
                       -kExactTimeToleranceSeconds &&
                   libgnss_apps::timeDiffSeconds(base_obs.time, rover_obs.time) >=
                       -kExactTimeToleranceSeconds &&
                   libgnss_apps::interpolateBaseEpoch(lower_base_obs, base_obs, rover_obs.time,
                                                      base_position, nav_data, aligned_base_obs)) {
            interpolated_base_epochs++;
            have_aligned_base = true;
        }

        if (!have_aligned_base) {
            skipped_rover_epochs++;
            const Eigen::Vector3d saved_rover_pos = rover_obs.receiver_position;
            rover_ok = rover_reader.readObservationEpoch(rover_obs);
            if (rover_ok) {
                rover_obs.receiver_position = saved_rover_pos;
            }
            processed_epochs++;
            continue;
        }

        while (imu_cursor < imu_series.samples.size() &&
               imu_series.samples[imu_cursor].time <= rover_obs.time) {
            libgnss::ImuSample sample = imu_series.samples[imu_cursor];
            transformImuSample(sample, options, axis_convention);
            rtk_imu.processImuSample(sample);
            ++imu_cursor;
            if (options.outage_output_s > 0.0 && has_last_row &&
                libgnss_apps::timeDiffSeconds(sample.time, last_row_time) >= options.outage_output_s - 1e-3) {
                auto row = rtk_imu.currentOutput();
                if (row.has_output) {
                    last_row_time = sample.time;
                    carried.push_back(std::move(row));
                }
            }
        }

        signal_labels.add(rover_obs, nav_data);
        auto epoch = rtk_imu.processEpoch(rover_obs, aligned_base_obs, nav_data);
        const auto& pos_solution = epoch.rtk;
        if (epoch.rtk_valid) {
            ++valid_solutions;
            if (pos_solution.isFixed()) {
                ++fixed_solutions;
            }

            // Opt-in (--rtk-pos-out): log the RTK solution stream
            // (RtkImuFusionProcessor::EpochResult::rtk) for scoring the RTK
            // stream in isolation (see FuseOptions doc comment /
            // gnss_solve.cpp's own solution logging for parity).
            if (!options.rtk_pos_out.empty()) {
                rtk_solution_log.addSolution(pos_solution);
            }
        }

        if (epoch.has_output) {
            close_gap(epoch.attitude_time);
            write_output(epoch);
            last_row_time = last_written_time = epoch.attitude_time;
            has_last_row = true;
        }

        if (options.verbose && (valid_solutions <= 5 || valid_solutions % 200 == 0)) {
            std::cout << "epoch " << processed_epochs << " tow=" << std::fixed
                      << std::setprecision(3) << pos_solution.time.tow
                      << " rtk_status=" << static_cast<int>(pos_solution.status)
                      << " sats=" << pos_solution.num_satellites
                      << " ratio=" << std::setprecision(2) << pos_solution.ratio << "\n";
        }

        const Eigen::Vector3d saved_rover_pos = rover_obs.receiver_position;
        rover_ok = rover_reader.readObservationEpoch(rover_obs);
        if (rover_ok) {
            if (pos_solution.isFixed()) {
                rover_obs.receiver_position = pos_solution.position_ecef;
            } else {
                rover_obs.receiver_position = saved_rover_pos;
            }
        }
        processed_epochs++;
    }
    if (!carried.empty()) {  // the drive ends without GNSS
        libgnss::GNSSTime end = carried.back().attitude_time;
        end.tow += options.outage_output_s;
        close_gap(end);
    }

    if (!options.rtk_pos_out.empty() && !rtk_solution_log.writeToFile(options.rtk_pos_out)) {
        std::cerr << "Error: failed to write RTK solution file: " << options.rtk_pos_out << "\n";
        return 1;
    }

    if (!fused_solution.writeToFile(options.out_path)) {
        std::cerr << "Error: failed to write fused solution file: " << options.out_path << "\n";
        return 1;
    }
    if (options.write_kml && !fused_solution.writeKML(options.kml_path)) {
        std::cerr << "Error: failed to write KML file: " << options.kml_path << "\n";
        return 1;
    }

    const char* unusable = options.output_prelatch_guard
                               ? "heading is not usable"
                               : "attitude is not usable and the position can drift far from RTK "
                                 "(--output-prelatch-guard limits both, --output-heading-from-positions "
                                 "can also give a heading)";
    if (rtk_imu.counters().output_filter_epochs > 0 && !rtk_imu.outputFilter().isHeadingAligned() &&
        rtk_imu.counters().output_filter_velocity_epochs == 0) {
        std::cerr << "Warning: no epoch has a Doppler velocity, so the heading was never aligned and the "
                  << unusable << ". Does " << options.rover_path << " contain Doppler (D1C, ...)?\n";
    } else if (rtk_imu.counters().output_filter_epochs > 0 && !rtk_imu.outputFilter().isHeadingAligned()) {
        std::cerr << "Warning: the heading was never aligned, so the " << unusable << ". "
                  << rtk_imu.counters().output_filter_velocity_epochs << " of "
                  << rtk_imu.counters().output_filter_epochs << " epochs have a Doppler velocity.\n";
    }
    signal_labels.warn(options.rover_path);

    if (!options.quiet) {
        const auto& counters = rtk_imu.counters();
        std::cout << "GNSS half: RTK (--base " << options.base_path << ")\n";
        if (!options.rtk_preset.empty()) {
            std::cout << "RTK preset: " << options.rtk_preset
                      << (options.vehicle_preset.empty() ? "" : " (from " + options.vehicle_preset + ")") << "\n";
        }
        std::cout << "RTK INS position prior: " << (options.rtk_ins_prior ? "on" : "off");
        if (options.rtk_ins_prior) {
            std::cout << " (inflation=" << options.rtk_ins_prior_inflation
                      << ", spp_gate=" << (options.rtk_ins_prior_spp_gate ? "on" : "off")
                      << (options.rtk_ins_prior_spp_gate
                              ? (" min_sats=" + std::to_string(options.rtk_ins_prior_min_sats))
                              : "")
                      << ", max_nis="
                      << (options.rtk_ins_prior_max_nis <= 0.0
                              ? std::string("off")
                              : std::to_string(options.rtk_ins_prior_max_nis))
                      << ")";
        }
        std::cout << "\n";
        if (options.rtk_ins_prior) {
            std::cout << "INS prior eligible epochs (initialized/anchored/heading-converged): "
                      << counters.ins_prior_eligible_epochs << "\n";
            std::cout << "INS prior fired (actually injected): " << counters.ins_prior_fire_count;
            if (counters.ins_prior_eligible_epochs > 0) {
                std::cout << " (" << std::fixed << std::setprecision(2)
                          << (100.0 * counters.ins_prior_fire_count / counters.ins_prior_eligible_epochs)
                          << "% of eligible epochs)";
            }
            std::cout << "\n";
            if (options.verbose && !counters.ins_prior_eligible_nsats.empty()) {
                auto percentile = [](std::vector<double> values, double p) {
                    std::sort(values.begin(), values.end());
                    size_t idx = static_cast<size_t>(p * (values.size() - 1));
                    return values[idx];
                };
                std::vector<double> nsats_as_double(counters.ins_prior_eligible_nsats.begin(),
                                                     counters.ins_prior_eligible_nsats.end());
                std::cout << "  eligible-epoch nsat distribution: min="
                          << percentile(nsats_as_double, 0.0) << " p10=" << percentile(nsats_as_double, 0.10)
                          << " p25=" << percentile(nsats_as_double, 0.25)
                          << " median=" << percentile(nsats_as_double, 0.50)
                          << " p75=" << percentile(nsats_as_double, 0.75)
                          << " max=" << percentile(nsats_as_double, 1.0) << "\n";
                std::cout << "  eligible-epoch velocity-NIS-EMA distribution: min="
                          << percentile(counters.ins_prior_eligible_nis, 0.0)
                          << " p50=" << percentile(counters.ins_prior_eligible_nis, 0.50)
                          << " p90=" << percentile(counters.ins_prior_eligible_nis, 0.90)
                          << " max=" << percentile(counters.ins_prior_eligible_nis, 1.0) << "\n";
            }
        }
        std::cout << "RTK INS time update: "
                  << (options.tc_ins_time_update ? "on" : "off");
        if (options.tc_ins_time_update) {
            const auto tc_diagnostics = rtk_imu.rtk().getInsTimeUpdateDiagnostics();
            std::cout << " (q_floor_m2=" << options.tc_ins_position_q_floor_m2
                      << ", max_sample_gap_s=" << options.tc_ins_max_sample_gap_s << ")\n"
                      << "  anchors=" << counters.tc_anchor_count
                      << " supplied=" << counters.tc_update_supplied_count
                      << " applied=" << tc_diagnostics.applied_count
                      << " rejected=" << tc_diagnostics.rejected_count
                      << " invalid_intervals=" << counters.tc_invalid_interval_count;
        }
        std::cout << "\n";
        std::cout << "RTK tight-coupling closed loop: "
                  << (options.tc_closed_loop ? "on" : "off");
        if (options.tc_closed_loop) {
            const auto diagnostics = rtk_imu.closedLoop().diagnostics();
            std::cout << "\n  anchors="
                      << diagnostics.anchors
                      << " supplied=" << diagnostics.supplied_updates
                      << " invalid_intervals=" << diagnostics.invalid_intervals
                      << " zupt_updates=" << diagnostics.zupt_updates
                      << " nhc_updates=" << diagnostics.nhc_updates;
        }
        std::cout << "\n";
        std::cout << "RTK velocity states: "
                  << (options.tc_velocity_states ? "on" : "off") << "\n";
        std::cout << "RTK TDCP diagnostics: "
                  << (options.tc_tdcp_diagnostics ? "on" : "off");
        if (options.tc_tdcp_diagnostics) {
            const double rms_m = counters.tc_tdcp_residual_count > 0
                ? std::sqrt(counters.tc_tdcp_residual_sum_squares / counters.tc_tdcp_residual_count)
                : std::numeric_limits<double>::quiet_NaN();
            std::cout << "\n  candidates=" << counters.tc_tdcp_candidate_count
                      << " residuals=" << counters.tc_tdcp_residual_count
                      << " missing_previous=" << counters.tc_tdcp_missing_previous_count
                      << " gap=" << counters.tc_tdcp_gap_count
                      << " loss_of_lock=" << counters.tc_tdcp_loss_of_lock_count
                      << " invalid=" << counters.tc_tdcp_invalid_count
                      << " rms_m=" << rms_m
                      << " max_abs_m=" << counters.tc_tdcp_residual_max_abs_m;
        }
        std::cout << "\n";
        if (options.tc_velocity_check_mps > 0.0) {
            std::cout << "Closed-loop INS restarted from the Doppler velocity: "
                      << counters.tc_velocity_check_count << " epochs\n";
        }
        const bool cp_pr_gate_active = options.tc_closed_loop;
        std::cout << "RTK CP-vs-PR fixed gate: " << (cp_pr_gate_active ? "on" : "off");
        if (cp_pr_gate_active) {
            std::cout << " (threshold_m=" << options.tc_cp_pr_threshold_m
                      << ", min_pairs=" << options.tc_cp_pr_min_pairs
                      << ", max_bad_pairs=" << options.tc_cp_pr_max_bad_pairs
                      << ", escalation_epochs=" << options.tc_cp_pr_escalation_epochs << ")\n"
                      << "  evaluated=" << counters.tc_cp_pr_evaluated_count
                      << " rejected=" << counters.tc_cp_pr_rejected_count
                      << " escalated=" << counters.tc_cp_pr_escalated_count
                      << " ddpr_anchors=" << counters.tc_ddpr_anchor_count;
        }
        std::cout << "\n";
        if (!options.rtk_pos_out.empty()) {
            std::cout << "RTK solution stream written: " << options.rtk_pos_out << "\n";
        }
        {
            // navi.776 C: J(dt) line for scripts/search_imu_time_offset.py.
            // correction_epochs counts only INS-time-update epochs; the
            // script must reject candidates whose applied-update coverage is
            // too low for J to be meaningful.
            const auto correction_stats = rtk_imu.rtk().getPositionCorrectionStats();
            const auto tc_diag = rtk_imu.rtk().getInsTimeUpdateDiagnostics();
            std::cout << "imu_time_offset_score:"
                      << " offset_s=" << options.imu_time_offset_s
                      << " J_mean_sq_correction_m2=" << correction_stats.mean_square_m2
                      << " correction_epochs=" << correction_stats.count
                      << " applied_updates=" << tc_diag.applied_count << "\n";
        }
        if (options.cmc_aware_reference_selection) {
            const auto cmc_ref_diag = rtk_imu.rtk().getCmcReferenceDiagnostics();
            std::cout << "CMC-aware reference selection: enabled"
                      << " suspect_epochs=" << cmc_ref_diag.suspect_epoch_count
                      << " switches=" << cmc_ref_diag.switch_count << "\n";
        }
        std::cout << "IMU samples loaded: " << imu_series.samples.size() << "\n";
        std::cout << "Rover epochs processed: " << processed_epochs << "\n";
        std::cout << "Valid RTK solutions: " << valid_solutions << "\n";
        std::cout << "Fixed RTK solutions: " << fixed_solutions;
        if (valid_solutions > 0) {
            std::cout << " (" << std::fixed << std::setprecision(2)
                      << (100.0 * fixed_solutions / valid_solutions) << "%)";
        }
        std::cout << "\n";
        std::cout << "Exact base epochs: " << exact_base_epochs << "\n";
        std::cout << "Interpolated base epochs: " << interpolated_base_epochs << "\n";
        std::cout << "Skipped rover epochs (no aligned base): " << skipped_rover_epochs << "\n";
        if (options.tightly_coupled_dd_imu) {
            std::cout << "Tight DD/IMU epochs: " << counters.tight_dd_epochs
                      << " (accepted=" << counters.tight_dd_accepted
                      << ", innovation_rejected=" << counters.tight_dd_rejected << ")\n";
            std::cout << "Tight DD rows: " << counters.tight_dd_rows << "\n";
            std::cout << "Carrier-to-code fallbacks: "
                      << counters.tight_dd_carrier_fallbacks << "\n";
            std::cout << "Tight DD NIS/observation mean/max: "
                      << (counters.tight_dd_nis_samples > 0
                              ? counters.tight_dd_nis_sum / counters.tight_dd_nis_samples
                              : 0.0)
                      << "/" << counters.tight_dd_nis_max << "\n";
            std::cout << "Partial-AR epochs/fixed ambiguities: "
                      << counters.tight_dd_partial_ar_epochs << "/"
                      << counters.tight_dd_fixed_ambiguities << "\n";
            std::cout << "SSE-PAR available/passed/fixed ambiguities: "
                      << counters.tight_dd_sse_par_available_epochs << "/"
                      << counters.tight_dd_sse_par_passed_epochs << "/"
                      << counters.tight_dd_sse_par_fixed_ambiguities << "\n";
            std::cout << "SSE-PAR eligible/subsets/ratio-pass/SSE-reject: "
                      << counters.tight_dd_sse_par_eligible_epochs << "/"
                      << counters.tight_dd_sse_par_subsets_evaluated << "/"
                      << counters.tight_dd_sse_par_ratio_passed_subsets << "/"
                      << counters.tight_dd_sse_par_separation_rejected_subsets
                      << "\n";
            std::cout << "Innovation-gated soft resets: " << counters.tight_dd_soft_resets << "\n";
        }
        std::cout << "Fused epochs written: " << fused_solution.size() << "\n";
        if (options.outage_output_s > 0.0) {
            std::cout << "Of these without GNSS, carried on by the IMU: " << outage_rows << "\n";
        }
        std::cout << "Fusion initialized: " << (rtk_imu.fusion().isInitialized() ? "yes" : "no") << "\n";
        // isHeadingAligned() only means "a latch has happened at some point"
        // -- it used to print "yes" even on runs where the latch was badly
        // wrong and never recovered (PPC nagoya/run1 investigation).
        // isHeadingConverged() is the real health signal: aligned AND the
        // recent velocity-innovation NIS still corroborates that latch.
        std::cout << "Heading aligned: " << (rtk_imu.fusion().isHeadingAligned() ? "yes" : "no") << "\n";
        std::cout << "Heading converged: " << (rtk_imu.fusion().isHeadingConverged() ? "yes" : "no") << "\n";
        if (options.independent_output_filter) {
            std::cout << "Independent output filter: on (heading aligned: "
                      << (rtk_imu.outputFilter().isHeadingAligned() ? "yes" : "no")
                      << ", converged: " << (rtk_imu.outputFilter().isHeadingConverged() ? "yes" : "no")
                      << ")\n";
            if (options.output_gyro_noise_from_rest) {
                std::cout << "Gyro noise density at rest (1e-5 rad/s/sqrt(Hz), 0: unknown): "
                          << 1e5 * rtk_imu.outputFilter().gyroNoiseDensityAtRest() << "\n";
            }
            if (options.output_prelatch_guard) {
                std::cout << "Returns to the RTK position before the heading latch: "
                          << rtk_imu.outputFilter().prelatchReanchorCount() << "\n";
            }
            if (options.output_heading_from_positions) {
                std::cout << "Heading latched from: "
                          << (!rtk_imu.outputFilter().isHeadingAligned()               ? "nothing"
                              : rtk_imu.outputFilter().positionHeadingLatchCount() > 0 ? "RTK positions"
                                                                                       : "Doppler velocity")
                          << "\n";
            }
            if (options.output_float_covariance) {
                std::cout << "FLOAT positions with an estimated error: "
                          << counters.output_filter_float_covariance_epochs << " epochs\n";
            }
            if (options.output_reseed_settle_s > 0.0) {
                std::cout << "RTK positions replaced by the code position after a restart: "
                          << counters.output_filter_settling_epochs << " epochs\n";
            }
            if (options.output_doppler_sigma_from_imu) {
                std::cout << "Doppler velocities with a lowered sigma: "
                          << rtk_imu.outputFilter().loweredVelocitySigmaCount() << " epochs\n";
            }
            if (options.output_doppler_robust) {
                std::cout << "Robust Doppler velocity in " << counters.output_filter_robust_doppler_epochs << " of "
                          << counters.output_filter_epochs << " epochs, and in "
                          << counters.output_filter_velocity_only_epochs << " without an RTK position\n";
            } else if (options.output_doppler_label_check) {
                std::cout << "Doppler velocity solved without mislabelled signals: "
                          << counters.output_filter_label_checked_epochs << " of "
                          << counters.output_filter_epochs << " epochs\n";
            }
            if (options.output_mounting_yaw) {
                constexpr double kDeg = 180.0 / M_PI;
                std::cout << "IMU mounting yaw (IMU minus vehicle heading): "
                          << rtk_imu.outputFilter().mountingYawRad() * kDeg << " deg, 1-sigma "
                          << rtk_imu.outputFilter().mountingYawSigmaRad() * kDeg << " deg\n";
            }
        } else {
            printIndependentOutputFilterOffReason(options);
        }
        printHeadingLatchDirectionCheck(
            options, options.independent_output_filter ? rtk_imu.outputFilter() : rtk_imu.fusion());
        std::cout << "Output: " << options.out_path << "\n";
        if (options.write_kml) {
            std::cout << "KML: " << options.kml_path << "\n";
        }
    }
    return 0;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const FuseOptions options = parseArguments(argc, argv);
        const std::string output_error = libgnss_apps::prepareOutputFiles(
                {options.out_path,
                 options.kml_path,
                 options.attitude_csv_path,
                 options.rtk_pos_out});
        if (!output_error.empty()) {
            std::cerr << "Error: " << output_error << "\n";
            return 1;
        }

        // Load IMU samples up front (this is the whole file: for the
        // PPC-Dataset's tokyo/run1, ~239k samples / ~2.4 MB in memory).
        libgnss::ImuSeries imu_series;
        const auto imu_result =
            options.rtklibexplorer_imu_format
                ? libgnss::loadRtklibExplorerImuCsv(options.imu_path, imu_series)
                : libgnss::loadImuCsv(options.imu_path, imu_series);
        if (!imu_result.ok) {
            std::cerr << "Error: failed to load IMU CSV: " << imu_result.error << "\n";
            return 1;
        }
        imu_series.sortByTime();
        // navi.776 C: constant GNSS-IMU time offset, applied before the
        // axis remap and monotone cursor ever see a sample. 0.0 (default)
        // is a guarded exact no-op.
        if (options.imu_time_offset_s != 0.0) {
            imu_series.shiftTime(options.imu_time_offset_s);
            std::cout << "IMU time offset applied: " << options.imu_time_offset_s
                      << " s\n";
        }

        // Default axis convention is identity (raw sensor axes already FLU),
        // matching the PPC-Dataset default per docs/design.md 1.1.1. A
        // future CLI revision could expose --forward-axis/--up-axis/etc. if
        // a non-PPC, non-FLU dataset needs it.
        const libgnss::ImuAxisConvention axis_convention;

        if (!options.gnss_pos_path.empty()) {
            return runPositionSolutionFusion(options, imu_series,
                                             axis_convention);
        }

        libgnss::io::RINEXReader nav_reader;
        if (!nav_reader.open(options.nav_path)) {
            std::cerr << "Error: failed to open navigation file: " << options.nav_path << "\n";
            return 1;
        }
        libgnss::NavigationData nav_data;
        if (!nav_reader.readNavigationData(nav_data)) {
            std::cerr << "Error: failed to read navigation data: " << options.nav_path << "\n";
            return 1;
        }

        if (!options.base_path.empty()) {
            return runRtkFusion(options, imu_series, axis_convention, nav_data);
        }
        return runSppFusion(options, imu_series, axis_convention, nav_data);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
