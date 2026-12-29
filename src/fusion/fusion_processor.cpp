#include <libgnss++/fusion/fusion_processor.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/fusion/attitude.hpp>
#include <libgnss++/fusion/fusion_initialization.hpp>
#include <libgnss++/fusion/fusion_update.hpp>
#include <libgnss++/fusion/mechanization.hpp>

namespace libgnss {

namespace {
// Opt-in diagnostic (set LIBGNSS_DEBUG_HEADING=1 in the environment) that
// logs heading-latch and recovery events to stderr: added during the PPC
// nagoya/run1 investigation to see exactly when/why the heading estimate
// latches or gets recovered, and kept because reconstructing that sequence
// after the fact (from the fused .pos/attitude-csv alone) is otherwise slow.
// No effect on filter behavior or output when unset.
bool debugHeadingEnabled() {
    static const bool enabled = std::getenv("LIBGNSS_DEBUG_HEADING") != nullptr;
    return enabled;
}

constexpr double kPrelatchRealignMinStandStillS = 2.0;  // as the 2 s static alignment window
constexpr double kPrelatchRealignIntervalS = 1.0;
// Config::prelatch_position_guard.
constexpr double kPrelatchMinPositionIntervalS = 0.9;  // noise of 5 Hz positions is not speed
constexpr double kPrelatchMaxPositionIntervalS = 3.0;  // longer: average speed says little
constexpr double kPrelatchDopplerAgeS = 3.0;
constexpr double kPrelatchReanchorDistanceM = 10.0;
constexpr int kPrelatchReanchorEpochs = 2;
constexpr double kPrelatchVelocityAgreementMps = 10.0;  // about 1 g over the 1 s between two speeds
constexpr double kPrelatchVelocitySigmaMps = 2.0;       // average over 1 s, not the present speed
constexpr double kPrelatchGapVelocitySigmaMps = 10.0;   // average over a gap
constexpr double kPrelatchUnknownVelocitySigmaMps = 20.0;
constexpr double kPrelatchCoastAfterS = 1.5;          // one missed solution at 1 Hz
constexpr double kPrelatchLevelTimeConstantS = 40.0;
// Config::heading_from_positions.
constexpr std::size_t kTrackLatchSamples = 10;
constexpr double kTrackLatchWindowS = 20.0;
constexpr double kTrackLatchMaxDeviationRad = 5.0 * M_PI / 180.0;
constexpr double kTrackLatchMinSpeedMps = 3.0;
constexpr double kTrackLatchTiltSigmaRad = 2.0 * M_PI / 180.0;  // the guard's levelling
constexpr double kTrackVelocityAgreementMps = 5.0;
constexpr double kTrackVelocitySigmaMps = 0.5;
constexpr double kTrackCoarseVelocitySigmaMps = 3.0;  // with a position that is neither FIXED nor FLOAT
constexpr double kTrackVelocityGateMps = 3.0;
constexpr int kTrackVelocityGateEpochs = 10;
constexpr int kTrackReanchorEpochs = 10;
constexpr double kGrossPositionHoldS = 30.0;
constexpr double kFloatDoubtS = 5.0;           // after a gross position
constexpr double kDoubtfulFloatSigmaM = 0.7;  // twice this in height
constexpr double kPositionErrorTimeS = 1.0;   // positions closer than this share their error
// Config::correlated_position_errors: how long multipath keeps its error.
constexpr double kErrorTimeMovingS = 2.0;
constexpr double kErrorTimeAtRestS = 60.0;
constexpr double kErrorTimeRestSpeedMps = 0.5;
constexpr double kFreshVelocityAgeS = 1.0;  // Config::gross_position_keeps_velocity
constexpr int kOutageReanchorFixes = 3;  // Config::fixed_reanchor_after_outage_s
// Config::velocity_sigma_from_imu: twice the scatter over the window.
constexpr double kVelocityScatterWindowS = 5.0;
// Config::nhc_vertical_in_outage
constexpr double kGnssMissingAfterS = 2.0;
constexpr double kMaxOutagePitchSigmaRad = 0.3 * M_PI / 180.0;
constexpr double kOutagePitchErrorRad = 1.0 * M_PI / 180.0;
constexpr double kOutageVerticalSigmaMps = 0.3;
// The constraint corrects the height and the vertical velocity only. Through the
// correlations it would also turn the tilt and change the speed, and a wrong
// 0.01 deg there is 28 m along the road after 180 s.
constexpr unsigned kAllButHeightMask =
    ~((1u << (fusion_index::POSITION + 2)) | (1u << (fusion_index::VELOCITY + 2)));
constexpr double kVelocityScatterMinSpanS = 3.0;
constexpr std::size_t kVelocityScatterMinEpochs = 5;
constexpr double kVelocityScatterFactor = 2.0;
constexpr double kVelocityScatterFloorMps = 0.1;
constexpr double kPrelatchRestBiasSigmaRadps = 0.1 * M_PI / 180.0;  // what a rest leaves; the bias drifts
constexpr double kPrelatchCoastAfterDopplerS = 10.0;  // tilt and velocity were good
constexpr double kHoldRateWindowS = 0.5;    // Config::heading_hold_at_rest
// Config::yaw_sigma_scale_enable and tilt_sigma_scale_enable: block length, memory, the factor assumed at the
// latch and its weight in blocks, and the most one block may count.
constexpr double kYawScaleBlockS = 20.0;
constexpr double kYawScaleMemoryS = 300.0;
constexpr double kYawScalePrior = 2.0;
constexpr double kYawScalePriorBlocks = 2.0;
constexpr double kYawScaleMaxBlockRatio = 900.0;
constexpr double kRestBlockS = 1.0;
// Config::heading_hold_steady_rate: blocks of kRestBlockS whose means may spread by
// the larger of the two, the second in sigmas of the mean of white noise.
constexpr std::size_t kSteadyBlocks = 5;
constexpr double kSteadySpreadRadps = 0.02 * M_PI / 180.0;
constexpr double kSteadySpreadSigmas = 4.0;
constexpr double kSteadyMaxGnssSpeedMps = 3.0;
constexpr double kSteadyMaxGapS = 0.2;
constexpr size_t kZuptWindowSize = 20;      // 0.2 s at 100 Hz; reference's zupt_min_samples=5 is the floor.
constexpr double kDefaultPositionSigmaM = 5.0;
constexpr double kDefaultVelocitySigmaMps = 0.5;
constexpr double kInitialPositionSigmaM = 1.0;
constexpr double kInitialVelocitySigmaMps = 0.1;
constexpr double kInitialTiltSigmaDeg = 1.0;
constexpr double kInitialYawSigmaDeg = 180.0;
constexpr double kInitialAccelBiasSigmaMps2 = 0.01;
constexpr double kInitialGyroBiasSigmaRadps = 0.01;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Linear map ECEF-difference -> ENU, expressed as a rotation matrix (same
// coefficients as coordinates.hpp's ecef2enu()/enu2ecef(), just materialized
// so covariances can be rotated with a single congruence transform).
Eigen::Matrix3d ecefToEnuRotation(double lat, double lon) {
    const double sinlat = std::sin(lat), coslat = std::cos(lat);
    const double sinlon = std::sin(lon), coslon = std::cos(lon);
    Eigen::Matrix3d r;
    r << -sinlon, coslon, 0.0,
         -sinlat * coslon, -sinlat * sinlon, coslat,
          coslat * coslon, coslat * sinlon, sinlat;
    return r;
}

double standardDeviation(const std::vector<double>& values) {
    if (values.empty()) return 0.0;
    double mean = 0.0;
    for (double v : values) mean += v;
    mean /= static_cast<double>(values.size());
    double variance = 0.0;
    for (double v : values) variance += (v - mean) * (v - mean);
    variance /= static_cast<double>(values.size());
    return std::sqrt(variance);
}

double median(std::vector<double> values) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const size_t n = values.size();
    return (n % 2 == 0) ? 0.5 * (values[n / 2 - 1] + values[n / 2]) : values[n / 2];
}

// Real-data hardening (docs/design.md task-B validation on PPC tokyo/run1
// surfaced this as a live bug, not a hypothetical): RTKProcessor's
// PositionSolution::position_covariance/velocity_covariance is a congruence
// transform of an internal DD Kalman marginal, ECEF -> ENU rotated here.
// Under aggressive kinematic tuning (e.g. the low-cost preset) that marginal
// is occasionally reported with a near-zero eigenvalue in one axis while
// staying nominally "valid" by the old trace()>0.0 check -- i.e. it passes
// the old guard but is numerically singular/ill-conditioned. Feeding that
// straight into fusion_update::applyDenseUpdate() as the update's R can make
// the innovation covariance S = H P H^T + R near-singular, so LDLT::solve()
// returns a finite but astronomically large gain/correction on the very
// next update (observed: a single bad epoch made the ESKF's ECEF position
// jump by 10^9 m within ~1 s, then "coast" at that bogus constant velocity
// for the rest of the run, since no later measurement could out-vote a
// covariance that far gone). Regularize with the same
// symmetrize-then-eigenvalue-floor recipe RTKProcessor::lambdaMethod already
// uses for its own covariance inputs (src/algorithms/rtk.cpp lambdaMethod)
// rather than only checking the trace.
constexpr double kMinCovarianceEigenvalue = 1e-6;  // (1 mm)^2 floor, matches rtk.cpp's MIN_VAR

Eigen::Matrix3d regularizeCovariance3x3(const Eigen::Matrix3d& raw, double default_sigma) {
    const Eigen::Matrix3d fallback = (default_sigma * default_sigma) * Eigen::Matrix3d::Identity();
    if (!raw.allFinite()) {
        return fallback;
    }
    Eigen::Matrix3d sym = 0.5 * (raw + raw.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(sym);
    if (eig.info() != Eigen::Success) {
        return fallback;
    }
    const double min_eig = eig.eigenvalues().minCoeff();
    if (!std::isfinite(min_eig)) {
        return fallback;
    }
    if (min_eig < kMinCovarianceEigenvalue) {
        sym.diagonal().array() += (kMinCovarianceEigenvalue - min_eig);
    }
    return sym;
}

}  // namespace

LooseCouplingProcessor::LooseCouplingProcessor(const Config& config) : config_(config) {}

void LooseCouplingProcessor::initializeFromStaticWindow() {
    state_.nominal =
        fusion_initialization::alignStatic(static_window_, Eigen::Vector3d::Zero(), kStandardGravityMps2);
    // velocity_consistency_v6: a pending seed replaces only the window-mean
    // gyro bias. alignStatic's attitude and accel bias depend on the mean
    // specific force alone, and the covariances below are unchanged.
    last_init_gyro_bias_seeded_ = false;
    if (pending_gyro_bias_seed_) {
        last_init_window_gyro_bias_ = state_.nominal.gyro_bias;
        state_.nominal.gyro_bias = *pending_gyro_bias_seed_;
        last_init_gyro_bias_seeded_ = true;
        if (debugHeadingEnabled()) {
            const auto& seed = state_.nominal.gyro_bias;
            const auto& mean = last_init_window_gyro_bias_;
            std::cerr << "[INIT] tow=" << state_.nominal.time.tow << " seeded=1 seed=("
                      << seed.x() << "," << seed.y() << "," << seed.z() << ") window_mean=("
                      << mean.x() << "," << mean.y() << "," << mean.z() << ")\n";
        }
        pending_gyro_bias_seed_.reset();
    }

    state_.covariance.setZero();
    state_.covariance.block<3, 3>(fusion_index::POSITION, fusion_index::POSITION) =
        (kInitialPositionSigmaM * kInitialPositionSigmaM) * Eigen::Matrix3d::Identity();
    state_.covariance.block<3, 3>(fusion_index::VELOCITY, fusion_index::VELOCITY) =
        (kInitialVelocitySigmaMps * kInitialVelocitySigmaMps) * Eigen::Matrix3d::Identity();
    const double tilt_sigma_rad = kInitialTiltSigmaDeg * M_PI / 180.0;
    const double yaw_sigma_rad = kInitialYawSigmaDeg * M_PI / 180.0;
    state_.covariance.block<3, 3>(fusion_index::ATTITUDE, fusion_index::ATTITUDE) =
        (tilt_sigma_rad * tilt_sigma_rad) * Eigen::Matrix3d::Identity();
    state_.covariance(fusion_index::ATTITUDE + 2, fusion_index::ATTITUDE + 2) =
        yaw_sigma_rad * yaw_sigma_rad;
    state_.covariance.block<3, 3>(fusion_index::ACCEL_BIAS, fusion_index::ACCEL_BIAS) =
        (kInitialAccelBiasSigmaMps2 * kInitialAccelBiasSigmaMps2) * Eigen::Matrix3d::Identity();
    state_.covariance.block<3, 3>(fusion_index::GYRO_BIAS, fusion_index::GYRO_BIAS) =
        (kInitialGyroBiasSigmaRadps * kInitialGyroBiasSigmaRadps) * Eigen::Matrix3d::Identity();

    error_state_.setZero();
    initialized_ = true;
    static_window_.clear();
    course_offsets_.reset();
    outage_return_ = false;
    return_run_.reset();
    prelatch_still_gyro_sum_.setZero();
    prelatch_still_accel_sum_.setZero();
    prelatch_still_count_ = 0.0;
    // The static-alignment window is not evidence of rest after a reset that
    // happens while moving: v_long is invalid until the stationarity
    // condition first holds (Config::heading_latch_direction_test).
    v_long_ = 0.0;
    v_long_valid_ = false;
    holding_heading_ = false;
    measuring_rest_bias_ = false;
    gross_position_ = false;
    had_gross_position_ = false;
    have_last_position_ = false;
    yaw_rate_window_.clear();
    yaw_rate_window_sum_ = 0.0;
    yaw_rate_blocks_.clear();
    yaw_rate_block_count_ = 0;
    rest_block_sum_ = 0.0;
    rest_block_count_ = 0;
    direction_evidence_ = DirectionEvidence(config_.heading_latch_direction_check_config);
    resetSigmaScales();
    mounting_yaw_rad_ = 0.0;
    mounting_pitch_ = MountingPitchEstimator();
    mounting_variance_rad2_ = std::pow(config_.nhc_mounting_yaw_sigma_rad, 2);
    mounting_cross_covariance_.setZero();
}

void LooseCouplingProcessor::realignOverPrelatchStandStill(const GNSSTime& time) {
    const Eigen::Vector3d gyro_mean = prelatch_still_gyro_sum_ / prelatch_still_count_;
    const Eigen::Vector3d accel_mean = prelatch_still_accel_sum_ / prelatch_still_count_;
    const double norm = accel_mean.norm();
    if (!(norm > 1e-9) || !gyro_mean.allFinite()) return;
    const Eigen::Vector3d up_body = accel_mean / norm;
    // The static alignment's tilt (fusion_initialization::alignStatic), turned
    // about up to keep the current yaw: the heading of body +X in ENU.
    const Eigen::Quaterniond level =
        Eigen::Quaterniond::FromTwoVectors(up_body, Eigen::Vector3d::UnitZ()).normalized();
    const Eigen::Matrix3d r_now = state_.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Matrix3d r_level = level.toRotationMatrix();
    const double yaw_now = std::atan2(r_now(1, 0), r_now(0, 0));
    const double yaw_level = std::atan2(r_level(1, 0), r_level(0, 0));
    const Eigen::Quaterniond turn(Eigen::AngleAxisd(yaw_now - yaw_level, Eigen::Vector3d::UnitZ()));
    state_.nominal.attitude_body_to_enu = (turn * level).normalized();
    state_.nominal.gyro_bias = gyro_mean;
    state_.nominal.accel_bias = accel_mean - kStandardGravityMps2 * up_body;
    if (config_.prelatch_realign_resets_covariance) {
        // The three were just measured anew, as by the static alignment. Their
        // old covariance and correlations belong to the values replaced. The
        // yaw is kept, and so is its variance.
        constexpr int kStates[] = {fusion_index::ATTITUDE, fusion_index::ATTITUDE + 1,
                                   fusion_index::ACCEL_BIAS, fusion_index::ACCEL_BIAS + 1, fusion_index::ACCEL_BIAS + 2,
                                   fusion_index::GYRO_BIAS, fusion_index::GYRO_BIAS + 1, fusion_index::GYRO_BIAS + 2};
        for (const int state : kStates) {
            const double sigma = state < fusion_index::ATTITUDE + 2    ? kInitialTiltSigmaDeg * M_PI / 180.0
                                 : state < fusion_index::ACCEL_BIAS + 3 ? kInitialAccelBiasSigmaMps2
                                                                        : kPrelatchRestBiasSigmaRadps;
            state_.covariance.row(state).setZero();
            state_.covariance.col(state).setZero();
            state_.covariance(state, state) = sigma * sigma;
        }
        mounting_cross_covariance_.setZero();
    }
    prelatch_last_realign_ = time;
    prelatch_realigned_ = true;
    ++prelatch_realign_count_;
}

bool LooseCouplingProcessor::detectStationary() const {
    if (zupt_window_.size() < 5) {
        return false;
    }
    std::vector<double> accel_devs;
    std::vector<double> gyro_devs;
    accel_devs.reserve(zupt_window_.size());
    gyro_devs.reserve(zupt_window_.size());
    for (const auto& sample : zupt_window_) {
        accel_devs.push_back((sample.accel_raw - state_.nominal.accel_bias).norm());
        gyro_devs.push_back((sample.gyro_raw_radps - state_.nominal.gyro_bias).norm());
    }
    const double accel_std = standardDeviation(accel_devs);
    const double gyro_std = standardDeviation(gyro_devs);
    const double gyro_median = median(gyro_devs);
    return accel_std <= config_.zupt_max_accel_std && gyro_std <= config_.zupt_max_gyro_std &&
           gyro_median <= config_.zupt_max_gyro_median;
}

bool LooseCouplingProcessor::gnssSpeedGateAllowsZupt() const {
    if (!config_.zupt_gnss_speed_gate_enable || !has_gnss_velocity_) {
        return true;
    }
    if (config_.zupt_gnss_speed_max_age_s > 0.0 && heading_aligned_ &&
        state_.nominal.time - last_gnss_velocity_time_ > config_.zupt_gnss_speed_max_age_s) {
        if (rest_vibration_.learned()) {
            return config_.zupt_strict_rest_without_gnss
                ? rest_vibration_.steady(state_.nominal.time) && ownSpeedAllowsRest()
                : rest_vibration_.quiet();
        }
    }
    return last_gnss_velocity_speed_mps_ <= config_.zupt_gnss_speed_gate_threshold_mps;
}

bool LooseCouplingProcessor::ownSpeedAllowsRest() const {
    constexpr double kMaxOwnSpeedMps = 0.5;
    const double variance =
        state_.covariance.block<3, 3>(fusion_index::VELOCITY, fusion_index::VELOCITY).trace();
    const double speed = state_.nominal.velocity_enu.norm();
    if (speed <= kMaxOwnSpeedMps + 3.0 * std::sqrt(std::max(variance, 0.0))) return true;
    if (!config_.zupt_rest_overrides_speed) return false;
    constexpr double kFastMps = 4.0, kSteadyWhenFastS = 3.0, kSteadyS = 12.0;
    const double steady_s = rest_vibration_.steadyFor(state_.nominal.time);
    return steady_s >= kSteadyS || (speed > kFastMps && steady_s >= kSteadyWhenFastS);
}

void LooseCouplingProcessor::resetSigmaScales() {
    yaw_block_started_ = false;
    yaw_block_correction_rad_ = 0.0;
    yaw_block_variance_removed_rad2_ = 0.0;
    yaw_scale_weighted_sum_ = kYawScalePriorBlocks * kYawScalePrior * kYawScalePrior;
    yaw_scale_weight_ = kYawScalePriorBlocks;
    tilt_block_correction_rad_.setZero();
    tilt_block_variance_removed_rad2_.setZero();
    tilt_scale_weighted_sum_ = kYawScalePriorBlocks * kYawScalePrior * kYawScalePrior;
    tilt_scale_weight_ = kYawScalePriorBlocks;
}

void LooseCouplingProcessor::updateSigmaScales(const GNSSTime& time) {
    if (!heading_aligned_) {
        resetSigmaScales();
        return;
    }
    if (yaw_block_started_ && time - yaw_block_start_ < kYawScaleBlockS) return;
    if (yaw_block_started_ && yaw_block_variance_removed_rad2_ > 0.0) {
        const double fade = std::exp(-kYawScaleBlockS / kYawScaleMemoryS);
        const double ratio = yaw_block_correction_rad_ * yaw_block_correction_rad_ /
                             yaw_block_variance_removed_rad2_;
        yaw_scale_weighted_sum_ = fade * yaw_scale_weighted_sum_ + std::min(ratio, kYawScaleMaxBlockRatio);
        yaw_scale_weight_ = fade * yaw_scale_weight_ + 1.0;
    }
    if (yaw_block_started_ && (tilt_block_variance_removed_rad2_.array() > 0.0).all()) {
        const double fade = std::exp(-kYawScaleBlockS / kYawScaleMemoryS);
        const Eigen::Array2d ratio = tilt_block_correction_rad_.array().square() /
                                     tilt_block_variance_removed_rad2_.array();
        tilt_scale_weighted_sum_ = fade * tilt_scale_weighted_sum_ + ratio.min(kYawScaleMaxBlockRatio).mean();
        tilt_scale_weight_ = fade * tilt_scale_weight_ + 1.0;
    }
    yaw_block_started_ = true;
    yaw_block_start_ = time;
    yaw_block_correction_rad_ = 0.0;
    yaw_block_variance_removed_rad2_ = 0.0;
    tilt_block_correction_rad_.setZero();
    tilt_block_variance_removed_rad2_.setZero();
}

double LooseCouplingProcessor::tiltSigmaScale() const {
    if (!config_.tilt_sigma_scale_enable || !yaw_block_started_ || !heading_aligned_) return 1.0;
    return std::sqrt(std::max(1.0, tilt_scale_weighted_sum_ / tilt_scale_weight_));
}

double LooseCouplingProcessor::yawSigmaScale() const {
    if (!config_.yaw_sigma_scale_enable || !yaw_block_started_ || !heading_aligned_) return 1.0;
    return std::sqrt(std::max(1.0, yaw_scale_weighted_sum_ / yaw_scale_weight_));
}

void LooseCouplingProcessor::injectAndReset() {
    auto& nominal = state_.nominal;
    nominal.position_enu += error_state_.segment<3>(fusion_index::POSITION);
    nominal.velocity_enu += error_state_.segment<3>(fusion_index::VELOCITY);
    nominal.attitude_body_to_enu =
        (nominal.attitude_body_to_enu *
         attitude::smallAngleQuaternion(error_state_.segment<3>(fusion_index::ATTITUDE)))
            .normalized();
    nominal.accel_bias += error_state_.segment<3>(fusion_index::ACCEL_BIAS);
    nominal.gyro_bias += error_state_.segment<3>(fusion_index::GYRO_BIAS);
    error_state_.setZero();
}

fusion_update::FusionUpdateResult LooseCouplingProcessor::applyUpdateAndInject(
    const fusion_measurement::FusionMeasurementSystem& system, double max_nis_per_observation,
    int& consecutive_gate_rejections, bool consider_attitude_and_biases, bool consider_velocity,
    unsigned also_consider_mask) {
    // Schmidt-Kalman consider update while the yaw is unobservable (default off),
    // or when the caller asks for it.
    constexpr unsigned kVelocityMask = 7u << fusion_index::VELOCITY;
    const unsigned consider_mask = also_consider_mask | (consider_velocity ? kVelocityMask : 0u) |
        ((consider_attitude_and_biases ||
         (config_.consider_attitude_and_biases_before_heading_latch && !heading_aligned_))
            ? fusion_update::kConsiderAttitudeAndBiasesMask
            : holding_heading_ ? 1u << (fusion_index::ATTITUDE + 2)
                           : fusion_update::kNoConsiderMask);
    constexpr int kYaw = fusion_index::ATTITUDE + 2;
    const double prior_yaw_variance = state_.covariance(kYaw, kYaw);
    constexpr int kTilt = fusion_index::ATTITUDE;
    const Eigen::Vector2d prior_tilt_variance = state_.covariance.diagonal().segment<2>(kTilt);
    fusion_update::FusionUpdateResult result;
    if (config_.nhc_estimate_mounting_yaw) {
        constexpr int kSize = fusion_index::SIZE;
        Eigen::Matrix<double, kSize + 1, 1> error = Eigen::Matrix<double, kSize + 1, 1>::Zero();
        error.head<kSize>() = error_state_;
        Eigen::Matrix<double, kSize + 1, kSize + 1> covariance;
        covariance << state_.covariance, mounting_cross_covariance_, mounting_cross_covariance_.transpose(),
            mounting_variance_rad2_;
        fusion_measurement::FusionMeasurementSystem joint = system;
        if (joint.design_matrix.cols() == kSize) {
            joint.design_matrix.conservativeResize(Eigen::NoChange, kSize + 1);
            joint.design_matrix.col(kSize).setZero();
        }
        // An update that may not move the yaw may not move the mounting angle either.
        const unsigned mask = consider_mask == fusion_update::kNoConsiderMask ? consider_mask
                                                                             : consider_mask | 1u << kSize;
        result = fusion_update::applyDenseUpdate(error, covariance, joint, max_nis_per_observation, mask);
        if (result.ok) {
            error_state_ = error.head<kSize>();
            state_.covariance = covariance.topLeftCorner<kSize, kSize>();
            mounting_cross_covariance_ = covariance.topRightCorner<kSize, 1>();
            mounting_variance_rad2_ = covariance(kSize, kSize);
            mounting_yaw_rad_ += error(kSize);
        }
    } else {
        result = fusion_update::applyDenseUpdate(error_state_, state_.covariance, system,
                                                 max_nis_per_observation, consider_mask);
    }

    if (result.ok) {
        if (yaw_block_started_ && consider_mask == fusion_update::kNoConsiderMask) {
            yaw_block_correction_rad_ += error_state_(kYaw);
            yaw_block_variance_removed_rad2_ += prior_yaw_variance - state_.covariance(kYaw, kYaw);
        }
        if (yaw_block_started_ && (consider_mask & 3u << kTilt) == 0u) {
            tilt_block_correction_rad_ += error_state_.segment<2>(kTilt);
            tilt_block_variance_removed_rad2_ +=
                prior_tilt_variance - state_.covariance.diagonal().segment<2>(kTilt);
        }
        injectAndReset();
        consecutive_gate_rejections = 0;
    } else if (result.rejected_by_innovation_gate ||
               result.rejected_by_invalid_innovation_covariance) {
        // A prolonged GNSS outage must not wrap this state back to a negative
        // value and accidentally disable a configured fixed-position recovery.
        if (consecutive_gate_rejections < std::numeric_limits<int>::max()) {
            ++consecutive_gate_rejections;
        }
    }
    return result;
}

bool LooseCouplingProcessor::positionInnovationIsGross(
    const fusion_measurement::FusionMeasurementSystem& system) const {
    const double limit = config_.position_consider_attitude_above_nis_per_observation;
    if (!(limit > 0.0)) return false;
    const Eigen::MatrixXd innovation_covariance =
        system.design_matrix * state_.covariance * system.design_matrix.transpose() +
        system.covariance;
    const double nis = system.residuals.dot(innovation_covariance.ldlt().solve(system.residuals));
    // An indefinite or non-finite covariance is not evidence of a good position.
    return !(nis >= 0.0 && nis <= limit * static_cast<double>(system.residuals.size()));
}

bool LooseCouplingProcessor::floatPositionConsistentWithCoarse(
    const GNSSTime& time, const Eigen::Vector3d& antenna_position_enu,
    const Eigen::Matrix3d& position_covariance_enu) const {
    if (!have_coarse_position_) {
        return false;
    }
    const double age_s = time - coarse_position_time_;
    if (!std::isfinite(age_s) || age_s < 0.0 || age_s > config_.float_reanchor_max_coarse_age_s) {
        return false;
    }
    const double max_nis = config_.max_position_update_nis_per_observation;
    if (!(max_nis > 0.0)) {
        return true;  // No NIS gate configured: nothing to compare against.
    }
    const double displacement_m = state_.nominal.velocity_enu.norm() * age_s;
    const Eigen::Matrix3d innovation_covariance =
        position_covariance_enu + coarse_position_covariance_enu_ +
        displacement_m * displacement_m * Eigen::Matrix3d::Identity();
    const Eigen::Vector3d difference = antenna_position_enu - coarse_antenna_position_enu_;
    const Eigen::LDLT<Eigen::Matrix3d> ldlt(innovation_covariance);
    if (!difference.allFinite() || ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
        return false;
    }
    const double nis = difference.dot(ldlt.solve(difference));
    return std::isfinite(nis) && nis / 3.0 <= max_nis;
}

bool LooseCouplingProcessor::reanchorPositionFromFixedSolution(
    const Eigen::Vector3d& antenna_position_enu,
    const Eigen::Matrix3d& position_covariance_enu) {
    const Eigen::Matrix3d rotation = state_.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d target_position_enu =
        antenna_position_enu - rotation * config_.lever_arm_body;
    const Eigen::Vector3d position_before = state_.nominal.position_enu;
    const Eigen::Vector3d position_correction = target_position_enu - position_before;
    const double max_position_correction_m =
        config_.max_fixed_position_reanchor_m;
    const bool finite_correction_bound_exceeded =
        std::isfinite(max_position_correction_m) &&
        position_correction.norm() > max_position_correction_m;
    if (!target_position_enu.allFinite() || !position_before.allFinite() ||
        !position_correction.allFinite() ||
        max_position_correction_m <= 0.0 ||
        std::isnan(max_position_correction_m) ||
        finite_correction_bound_exceeded) {
        return false;
    }

    Eigen::Matrix3d attitude_covariance =
        state_.covariance.block<3, 3>(fusion_index::ATTITUDE, fusion_index::ATTITUDE);
    attitude_covariance = regularizeCovariance3x3(attitude_covariance, 1.0);
    const Eigen::Matrix3d position_attitude_jacobian =
        -rotation * attitude::skew(config_.lever_arm_body);
    const Eigen::Matrix3d reanchor_covariance =
        position_covariance_enu +
        position_attitude_jacobian * attitude_covariance * position_attitude_jacobian.transpose();
    if (!reanchor_covariance.allFinite()) {
        return false;
    }

    state_.nominal.position_enu = target_position_enu;
    state_.covariance.block<3, 15>(fusion_index::POSITION, 0).setZero();
    state_.covariance.block<15, 3>(0, fusion_index::POSITION).setZero();
    mounting_cross_covariance_.segment<3>(fusion_index::POSITION).setZero();
    state_.covariance.block<3, 3>(fusion_index::POSITION, fusion_index::POSITION) =
        reanchor_covariance;
    error_state_.segment<3>(fusion_index::POSITION).setZero();
    last_gnss_position_correction_enu_ = position_correction;
    return last_gnss_position_correction_enu_.allFinite();
}

void LooseCouplingProcessor::levelBeforeHeadingLatch(const ImuSample& measured, double dt,
                                                     ImuSample& propagated) {
    if (!config_.prelatch_position_guard || heading_aligned_ || !prelatch_guard_acts_ ||
        !have_prelatch_speed_) {
        return;
    }
    // The specific force less the acceleration of a vehicle that drives along
    // body x is gravity, whatever the heading. Critically damped
    // proportional-integral correction of the tilt and the gyro bias.
    const bool gap = state_.nominal.time - prelatch_position_time_ > kPrelatchCoastAfterS;
    const double yaw_rate = measured.gyro_raw_radps.z() - state_.nominal.gyro_bias.z();
    const Eigen::Vector3d gravity_body =
        measured.accel_raw - state_.nominal.accel_bias -
        Eigen::Vector3d(gap ? 0.0 : prelatch_acceleration_mps2_, prelatch_speed_mps_ * yaw_rate, 0.0);
    const Eigen::Vector3d up_body =
        state_.nominal.attitude_body_to_enu.conjugate() * Eigen::Vector3d::UnitZ();
    Eigen::Vector3d error = gravity_body.normalized().cross(up_body);
    error -= up_body * up_body.dot(error);
    if (!error.allFinite()) return;
    propagated.gyro_raw_radps += 2.0 / kPrelatchLevelTimeConstantS * error;
    state_.nominal.gyro_bias -= dt / std::pow(kPrelatchLevelTimeConstantS, 2) * error;
}

void LooseCouplingProcessor::coastBeforeHeadingLatch(double dt) {
    if (!config_.prelatch_position_guard || heading_aligned_ || !have_prelatch_position_ ||
        state_.nominal.time - prelatch_position_time_ <=
            (prelatch_guard_acts_ ? kPrelatchCoastAfterS : kPrelatchCoastAfterDopplerS)) {
        return;
    }
    // Without a heading the accelerometers only add an error that grows with
    // the square of the time: keep the last horizontal velocity instead.
    Eigen::Vector3d velocity = prelatch_guard_acts_ ? prelatch_velocity_enu_ : state_.nominal.velocity_enu;
    velocity.z() = 0.0;
    state_.nominal.position_enu += (velocity - state_.nominal.velocity_enu) * dt;
    state_.nominal.velocity_enu = velocity;
}

void LooseCouplingProcessor::updatePrelatchDisplacement(const PositionSolution& solution,
                                                        const Eigen::Vector3d& antenna_position_enu,
                                                        const Eigen::Matrix3d& position_covariance_enu) {
    const bool doppler_is_old = dopplerIsOld(solution.time);
    if (solution.has_velocity) {
        if (doppler_is_old) prelatch_doppler_start_ = solution.time;
        have_prelatch_doppler_ = true;
        prelatch_doppler_time_ = solution.time;
    }
    // A lone velocity does not repair the filter: they have to keep coming.
    prelatch_guard_acts_ = doppler_is_old ||
                           prelatch_doppler_time_ - prelatch_doppler_start_ < kPrelatchDopplerAgeS;
    prelatch_after_gap_ = false;
    prelatch_new_velocity_ = false;
    const double interval = have_prelatch_position_ ? solution.time - prelatch_position_time_ : 0.0;
    if (have_prelatch_position_ && interval < kPrelatchMinPositionIntervalS) return;
    if (have_prelatch_position_) {
        prelatch_new_velocity_ = true;
        prelatch_after_gap_ = interval > kPrelatchMaxPositionIntervalS;
        const Eigen::Vector3d displacement_velocity =
            (antenna_position_enu - prelatch_position_enu_) / interval;
        // A jump of a coarse position is not a speed: it has to agree with the
        // one before, after a gap with the last velocity kept. Else that one
        // stays, with a wide covariance.
        const Eigen::Vector3d& before =
            prelatch_after_gap_ ? prelatch_velocity_enu_ : prelatch_displacement_velocity_enu_;
        const bool plausible =
            (prelatch_after_gap_ || have_prelatch_displacement_) &&
            (displacement_velocity - before).norm() <= kPrelatchVelocityAgreementMps;
        const double sigma = !plausible            ? kPrelatchUnknownVelocitySigmaMps
                             : prelatch_after_gap_ ? kPrelatchGapVelocitySigmaMps
                                                   : kPrelatchVelocitySigmaMps;
        prelatch_velocity_covariance_ = Eigen::Matrix3d::Identity() * sigma * sigma;
        if (plausible) {
            prelatch_velocity_enu_ = displacement_velocity;
            prelatch_velocity_covariance_ +=
                (position_covariance_enu + prelatch_position_covariance_) / (interval * interval);
        }
        const double speed = prelatch_velocity_enu_.head<2>().norm();
        prelatch_acceleration_mps2_ = have_prelatch_speed_ && !prelatch_after_gap_
                                          ? (speed - prelatch_speed_mps_) / interval
                                          : 0.0;
        prelatch_speed_mps_ = speed;
        have_prelatch_speed_ = true;
        prelatch_displacement_velocity_enu_ = displacement_velocity;
        have_prelatch_displacement_ = !prelatch_after_gap_;
        if (prelatch_guard_acts_) {
            has_gnss_velocity_ = true;
            // After a gap nothing says that the vehicle stands still.
            last_gnss_velocity_time_ = solution.time;
            last_gnss_velocity_speed_mps_ = prelatch_after_gap_
                                                ? std::numeric_limits<double>::infinity()
                                                : displacement_velocity.head<2>().norm();
        }
    }
    prelatch_position_enu_ = antenna_position_enu;
    prelatch_position_covariance_ = position_covariance_enu;
    prelatch_position_time_ = solution.time;
    have_prelatch_position_ = true;
}

void LooseCouplingProcessor::setPrelatchVelocity() {
    // Position updates alone overshoot the velocity while the tilt and the
    // heading are uncertain: a state a few metres off can carry hundreds of m/s.
    state_.nominal.velocity_enu = prelatch_velocity_enu_;
    state_.covariance.block<3, 15>(fusion_index::VELOCITY, 0).setZero();
    state_.covariance.block<15, 3>(0, fusion_index::VELOCITY).setZero();
    mounting_cross_covariance_.segment<3>(fusion_index::VELOCITY).setZero();
    state_.covariance.block<3, 3>(fusion_index::VELOCITY, fusion_index::VELOCITY) =
        prelatch_velocity_covariance_;
    error_state_.segment<3>(fusion_index::VELOCITY).setZero();
}

void LooseCouplingProcessor::reanchorPrelatchIfFar(const Eigen::Vector3d& antenna_position_enu,
                                                   const Eigen::Matrix3d& position_covariance_enu) {
    const Eigen::Vector3d miss =
        antenna_position_enu - state_.nominal.position_enu -
        state_.nominal.attitude_body_to_enu.toRotationMatrix() * config_.lever_arm_body;
    if (miss.norm() <= kPrelatchReanchorDistanceM) {
        prelatch_far_epochs_ = 0;
        return;
    }
    // After a gap the state is dead reckoning without a heading: the first
    // position is better.
    if ((++prelatch_far_epochs_ < kPrelatchReanchorEpochs && !prelatch_after_gap_) ||
        !reanchorPositionFromFixedSolution(antenna_position_enu, position_covariance_enu)) {
        return;
    }
    prelatch_far_epochs_ = 0;
    position_consecutive_gate_rejections_ = 0;
    last_gnss_position_update_applied_ = true;
    last_gnss_position_reanchored_ = true;
    ++prelatch_reanchor_count_;
}

bool LooseCouplingProcessor::reanchorVelocityFromGnssSolution(
    const Eigen::Vector3d& antenna_velocity_enu,
    const Eigen::Matrix3d& velocity_covariance_enu) {
    const Eigen::Matrix3d rotation = state_.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d lever_velocity_body =
        last_angular_rate_body_.cross(config_.lever_arm_body);
    const Eigen::Vector3d target_velocity_enu =
        antenna_velocity_enu - rotation * lever_velocity_body;
    const Eigen::Vector3d velocity_before = state_.nominal.velocity_enu;
    const Eigen::Vector3d velocity_correction = target_velocity_enu - velocity_before;
    if (!target_velocity_enu.allFinite() || !velocity_before.allFinite() ||
        !velocity_correction.allFinite() ||
        config_.max_gnss_velocity_reanchor_mps <= 0.0 ||
        !std::isfinite(config_.max_gnss_velocity_reanchor_mps) ||
        velocity_correction.norm() > config_.max_gnss_velocity_reanchor_mps ||
        !velocity_covariance_enu.allFinite()) {
        return false;
    }

    Eigen::Matrix3d attitude_covariance =
        state_.covariance.block<3, 3>(fusion_index::ATTITUDE,
                                      fusion_index::ATTITUDE);
    attitude_covariance = regularizeCovariance3x3(attitude_covariance, 1.0);
    const Eigen::Matrix3d velocity_attitude_jacobian =
        -rotation * attitude::skew(lever_velocity_body);
    Eigen::Matrix3d reanchor_covariance =
        velocity_covariance_enu +
        velocity_attitude_jacobian * attitude_covariance *
            velocity_attitude_jacobian.transpose();
    reanchor_covariance = regularizeCovariance3x3(
        reanchor_covariance, kDefaultVelocitySigmaMps);
    if (!reanchor_covariance.allFinite()) {
        return false;
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(reanchor_covariance);
    if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite() ||
        eig.eigenvalues().minCoeff() < 0.0) {
        return false;
    }

    // This is a velocity-only reset. In particular, do not inject attitude,
    // position, or bias error and do not retain cross-covariances that would
    // immediately reintroduce the rejected velocity innovation.
    state_.nominal.velocity_enu = target_velocity_enu;
    state_.covariance.block<3, 15>(fusion_index::VELOCITY, 0).setZero();
    state_.covariance.block<15, 3>(0, fusion_index::VELOCITY).setZero();
    mounting_cross_covariance_.segment<3>(fusion_index::VELOCITY).setZero();
    state_.covariance.block<3, 3>(fusion_index::VELOCITY,
                                  fusion_index::VELOCITY) = reanchor_covariance;
    error_state_.segment<3>(fusion_index::VELOCITY).setZero();
    last_gnss_velocity_correction_enu_ = velocity_correction;
    return last_gnss_velocity_correction_enu_.allFinite();
}

void LooseCouplingProcessor::setVelocityFromGnss(const Eigen::Vector3d& antenna_velocity_enu,
                                                 const Eigen::Matrix3d& velocity_covariance_enu) {
    state_.nominal.velocity_enu =
        antenna_velocity_enu -
        state_.nominal.attitude_body_to_enu * last_angular_rate_body_.cross(config_.lever_arm_body);
    state_.covariance.block<3, 15>(fusion_index::VELOCITY, 0).setZero();
    state_.covariance.block<15, 3>(0, fusion_index::VELOCITY).setZero();
    mounting_cross_covariance_.segment<3>(fusion_index::VELOCITY).setZero();
    state_.covariance.block<3, 3>(fusion_index::VELOCITY, fusion_index::VELOCITY) = velocity_covariance_enu;
    error_state_.segment<3>(fusion_index::VELOCITY).setZero();
}

bool LooseCouplingProcessor::returnAfterOutage(const PositionSolution& solution,
                                               const Eigen::Vector3d& antenna_position_enu,
                                               const Eigen::Matrix3d& position_covariance_enu, bool gross) {
    if (!(config_.outage_return_after_s > 0.0)) return false;
    // Before last_position_update_time_ moves on to this epoch.
    const bool first_after_outage =
        have_position_update_time_ &&
        solution.time - last_position_update_time_ > config_.outage_return_after_s;
    outage_return_ = heading_aligned_ && gross && (outage_return_ || first_after_outage);
    if (!outage_return_ || !solution.has_velocity || !solution.velocity_ecef.allFinite()) {
        return_run_.reset();
        return false;
    }
    const Eigen::Matrix3d r_e2n = ecefToEnuRotation(origin_lat_, origin_lon_);
    const Eigen::Vector3d antenna_velocity_enu = r_e2n * solution.velocity_ecef;
    if (!return_run_.add(solution.time, antenna_position_enu, antenna_velocity_enu)) return false;
    const Eigen::Vector3d before = state_.nominal.position_enu;
    if (!reanchorPositionFromFixedSolution(antenna_position_enu, position_covariance_enu)) return false;
    setVelocityFromGnss(antenna_velocity_enu,
                        regularizeCovariance3x3(r_e2n * solution.velocity_covariance * r_e2n.transpose(),
                                                kDefaultVelocitySigmaMps));
    outage_return_ = false;
    return_run_.reset();
    if (debugHeadingEnabled()) {
        std::cerr << "[HEADING] OUTAGE_RETURN tow=" << solution.time.tow
                  << " miss_m=" << (state_.nominal.position_enu - before).norm() << "\n";
    }
    return true;
}

void LooseCouplingProcessor::inflateYawUncertainty() {
    // Recovery from an evidently-wrong (or merely stale, e.g. a sustained
    // turn the tight post-latch sigma couldn't keep up with) yaw estimate:
    // re-inflate yaw uncertainty back to the same "unobservable" prior
    // initializeFromStaticWindow() assigns.
    //
    // Earlier version of this recovery also cleared heading_aligned_ and
    // HeadingAlignmentTracker, forcing a fresh multi-epoch-consistency
    // re-latch (a hard, discontinuous override of the nominal attitude).
    // Validating on PPC nagoya/run1 (a route with near-continuous turning
    // soon after the initial mis-latch) showed that approach thrashes: as
    // soon as the vehicle keeps turning, the just-re-latched heading goes
    // stale again within a few seconds, triggering another hard override,
    // repeatedly -- each override discarding whatever the ordinary
    // gyro-mechanized attitude estimate had already tracked correctly
    // through the turn, and replacing it with a short (few-epoch), noisier
    // GNSS-course snapshot. The result was dozens of jarring yaw jumps
    // across the run and much worse roll/pitch RMSE than either the old
    // one-shot-latch code or a plain covariance inflation.
    //
    // Inflating yaw covariance *without* touching the nominal attitude or
    // forcing a re-latch instead lets the ordinary per-epoch GNSS position/
    // velocity Kalman updates -- which already track a turning heading
    // continuously and smoothly via their normal gain, once given enough
    // freedom -- pull a wrong or stale yaw back toward truth, rather than
    // periodically overriding it outright.
    velocity_nis_ema_ = 0.0;
    consecutive_bad_heading_epochs_ = 0;
    recovery_cooldown_remaining_epochs_ = config_.heading_recovery_cooldown_epochs;

    const double yaw_sigma_rad = kInitialYawSigmaDeg * M_PI / 180.0;
    const double current_yaw_variance =
        state_.covariance(fusion_index::ATTITUDE + 2, fusion_index::ATTITUDE + 2);
    state_.covariance.row(fusion_index::ATTITUDE + 2).setZero();
    state_.covariance.col(fusion_index::ATTITUDE + 2).setZero();
    mounting_cross_covariance_(fusion_index::ATTITUDE + 2) = 0.0;
    state_.covariance(fusion_index::ATTITUDE + 2, fusion_index::ATTITUDE + 2) =
        std::max(current_yaw_variance, yaw_sigma_rad * yaw_sigma_rad);
}

void LooseCouplingProcessor::updateHeadingHealthAndMaybeRecover(
    const fusion_update::FusionUpdateResult& velocity_result) {
    if (!heading_aligned_ || velocity_result.observation_count == 0) {
        return;
    }

    // Exponential moving average of the velocity update's NIS-per-
    // observation: smoother than the raw per-epoch value (which is noisy
    // even for a genuinely-good latch), while still reacting within a
    // handful of epochs to a persistently bad fit. alpha=0.2 -> ~5-epoch
    // effective memory, well inside the several-second timescale needed to
    // tell "one noisy epoch" from "this yaw is actually wrong."
    constexpr double kEmaAlpha = 0.2;
    velocity_nis_ema_ = kEmaAlpha * velocity_result.normalized_innovation_squared_per_observation +
                       (1.0 - kEmaAlpha) * velocity_nis_ema_;

    if (config_.heading_recovery_nis_threshold <= 0.0 || config_.heading_recovery_min_bad_epochs <= 0) {
        return;  // Recovery disabled.
    }

    if (recovery_cooldown_remaining_epochs_ > 0) {
        // Give the correction from the last recovery time to actually take
        // effect via the ordinary Kalman updates before considering another
        // one -- see Config::heading_recovery_cooldown_epochs doc comment
        // for why an unthrottled recovery can make things worse, not
        // better, once yaw is genuinely unobservable (e.g. constant-
        // velocity cruise).
        --recovery_cooldown_remaining_epochs_;
        consecutive_bad_heading_epochs_ = 0;
        return;
    }

    if (velocity_nis_ema_ > config_.heading_recovery_nis_threshold) {
        ++consecutive_bad_heading_epochs_;
    } else {
        consecutive_bad_heading_epochs_ = 0;
    }

    if (consecutive_bad_heading_epochs_ >= config_.heading_recovery_min_bad_epochs) {
        if (debugHeadingEnabled()) {
            std::cerr << "[HEADING] RECOVERY (inflate) tow=" << state_.nominal.time.tow
                      << " velocity_nis_ema=" << velocity_nis_ema_
                      << " consecutive_bad=" << consecutive_bad_heading_epochs_ << "\n";
        }
        inflateYawUncertainty();
    }
}

void LooseCouplingProcessor::updateHeadingHold(const ImuSample& sample_body_flu) {
    const double rate = sample_body_flu.gyro_raw_radps.z();
    yaw_rate_window_.emplace_back(sample_body_flu.time, rate);
    yaw_rate_window_sum_ += rate;
    while (sample_body_flu.time - yaw_rate_window_.front().first >= kHoldRateWindowS) {
        yaw_rate_window_sum_ -= yaw_rate_window_.front().second;
        yaw_rate_window_.pop_front();
    }
    const double mean_rate = yaw_rate_window_sum_ / static_cast<double>(yaw_rate_window_.size());
    const bool steady = config_.heading_hold_steady_rate && yawRateIsSteady(sample_body_flu, mean_rate);
    const bool at_rest =
        (heading_aligned_ || (config_.heading_from_positions && config_.prelatch_position_guard &&
                              dopplerIsOld(sample_body_flu.time))) &&
        (steady ||
         (std::abs(mean_rate - state_.nominal.gyro_bias.z()) <= config_.heading_hold_max_rate_radps &&
          gnssSpeedGateAllowsZupt() && detectStationary()));
    holding_heading_ = at_rest && heading_aligned_;
    measuring_rest_bias_ = at_rest;
}

bool LooseCouplingProcessor::yawRateIsSteady(const ImuSample& sample_body_flu, double mean_rate) {
    const double rate = sample_body_flu.gyro_raw_radps.z();
    if (yaw_rate_block_count_ > 0 && sample_body_flu.time - yaw_rate_last_time_ > kSteadyMaxGapS) {
        yaw_rate_blocks_.clear();
        yaw_rate_block_count_ = 0;
    }
    if (yaw_rate_block_count_ > 1 && sample_body_flu.time - yaw_rate_block_start_ >= kRestBlockS) {
        // Mean absolute difference of two samples of white noise: 2 / sqrt(pi) sigma.
        const double sigma = std::sqrt(M_PI) / 2.0 * yaw_rate_block_difference_sum_ / (yaw_rate_block_count_ - 1);
        yaw_rate_blocks_.push_back({yaw_rate_block_sum_ / yaw_rate_block_count_, sigma, yaw_rate_block_count_});
        if (yaw_rate_blocks_.size() > kSteadyBlocks) yaw_rate_blocks_.pop_front();
        yaw_rate_block_count_ = 0;
    }
    if (yaw_rate_block_count_ == 0) {
        yaw_rate_block_start_ = sample_body_flu.time;
        yaw_rate_block_sum_ = 0.0;
        yaw_rate_block_difference_sum_ = 0.0;
    } else {
        yaw_rate_block_difference_sum_ += std::abs(rate - yaw_rate_last_);
    }
    yaw_rate_block_sum_ += rate;
    ++yaw_rate_block_count_;
    yaw_rate_last_ = rate;
    yaw_rate_last_time_ = sample_body_flu.time;

    if (yaw_rate_blocks_.size() < kSteadyBlocks || !has_gnss_velocity_ ||
        last_gnss_velocity_speed_mps_ > kSteadyMaxGnssSpeedMps) {
        return false;
    }
    double low = yaw_rate_blocks_.front().mean, high = low, sum = 0.0;
    std::vector<double> sigmas;
    int samples = yaw_rate_blocks_.front().count;
    for (const auto& block : yaw_rate_blocks_) {
        low = std::min(low, block.mean);
        high = std::max(high, block.mean);
        sum += block.mean;
        sigmas.push_back(block.white_sigma);
        samples = std::min(samples, block.count);
    }
    steady_white_sigma_ = median(sigmas);
    const auto spread = [&](double count) {
        return std::max(kSteadySpreadRadps, kSteadySpreadSigmas * steady_white_sigma_ / std::sqrt(count));
    };
    // The second condition ends the hold within the window when the vehicle turns.
    return high - low <= spread(samples) &&
           std::abs(mean_rate - sum / static_cast<double>(yaw_rate_blocks_.size())) <=
               std::max(config_.heading_hold_max_rate_radps, spread(static_cast<double>(yaw_rate_window_.size())));
}

bool LooseCouplingProcessor::dopplerIsOld(const GNSSTime& time) const {
    return !have_prelatch_doppler_ || time - prelatch_doppler_time_ > kPrelatchDopplerAgeS;
}

void LooseCouplingProcessor::observeYawGyroBiasAtRest(const ImuSample& sample_body_flu) {
    if (!measuring_rest_bias_) {
        rest_block_sum_ = 0.0;
        rest_block_count_ = 0;
        return;
    }
    if (rest_block_count_ == 0) rest_block_start_ = sample_body_flu.time;
    rest_block_sum_ += sample_body_flu.gyro_raw_radps.z();
    ++rest_block_count_;
    if (rest_block_count_ < 2 || sample_body_flu.time - rest_block_start_ < kRestBlockS) return;
    if (!heading_aligned_) {
        // Consider updates leave the biases alone, so this one is made by hand.
        // Without it the first velocities after the latch move a bias that the
        // rest has shown.
        const int i = fusion_index::GYRO_BIAS + 2;
        const double prior = state_.covariance(i, i);
        const double measured = std::pow(config_.heading_hold_bias_sigma_radps, 2);
        const double posterior =
            std::min(prior, std::max(prior * measured / (prior + measured),
                                     std::pow(kPrelatchRestBiasSigmaRadps, 2)));
        state_.nominal.gyro_bias.z() += prior / (prior + measured) *
                                        (rest_block_sum_ / rest_block_count_ - state_.nominal.gyro_bias.z());
        const double keep = std::sqrt(posterior / prior);
        state_.covariance.row(i) *= keep;
        state_.covariance.col(i) *= keep;
        mounting_cross_covariance_(i) *= keep;
        rest_block_sum_ = 0.0;
        rest_block_count_ = 0;
        return;
    }
    fusion_measurement::FusionMeasurementSystem system;
    system.design_matrix = Eigen::MatrixXd::Zero(1, fusion_index::SIZE);
    system.design_matrix(0, fusion_index::GYRO_BIAS + 2) = 1.0;
    system.residuals =
        Eigen::VectorXd::Constant(1, rest_block_sum_ / rest_block_count_ - state_.nominal.gyro_bias.z());
    double variance = std::pow(config_.heading_hold_bias_sigma_radps, 2);
    if (config_.heading_hold_steady_rate) variance += steady_white_sigma_ * steady_white_sigma_ / rest_block_count_;
    system.covariance = Eigen::MatrixXd::Constant(1, 1, variance);
    int unused_rejections = 0;  // ungated: the rate condition of the hold is the gate
    applyUpdateAndInject(system, 0.0, unused_rejections);
    rest_block_sum_ = 0.0;
    rest_block_count_ = 0;
}

void LooseCouplingProcessor::processImuSample(const ImuSample& sample_body_flu) {
    if (!initialized_) {
        static_window_.push_back(sample_body_flu);
        if (static_window_.size() >= 2) {
            const double duration = static_window_.back().time - static_window_.front().time;
            if (duration >= config_.align_static_window_s) {
                initializeFromStaticWindow();
            }
        }
        return;
    }

    const double dt = sample_body_flu.time - state_.nominal.time;
    if (dt <= 0.0) {
        return;
    }

    // The sample the mechanization sees; the stationarity test below keeps the
    // measured one.
    ImuSample propagated_sample = sample_body_flu;
    if (config_.yaw_sigma_scale_enable || config_.tilt_sigma_scale_enable) updateSigmaScales(sample_body_flu.time);
    if (config_.heading_hold_at_rest) updateHeadingHold(sample_body_flu);
    if (holding_heading_) propagated_sample.gyro_raw_radps.z() = state_.nominal.gyro_bias.z();

    levelBeforeHeadingLatch(sample_body_flu, dt, propagated_sample);

    const Eigen::Vector3d specific_force_body = sample_body_flu.accel_raw - state_.nominal.accel_bias;
    const Eigen::Vector3d angular_rate_body = propagated_sample.gyro_raw_radps - state_.nominal.gyro_bias;
    last_angular_rate_body_ = angular_rate_body;
    const bool track_v_long = config_.heading_latch_direction_test;

    const auto phi = fusion_process_noise::transitionMatrix(state_.nominal, specific_force_body,
                                                            angular_rate_body, dt);
    ProcessNoiseConfig process_noise = config_.process_noise;
    if (config_.gyro_noise_from_rest) {
        gyro_rest_noise_.add(sample_body_flu.time, sample_body_flu.gyro_raw_radps,
                             rest_vibration_.steady(sample_body_flu.time));
        process_noise.gyro_noise_density =
            std::max(process_noise.gyro_noise_density, gyro_rest_noise_.density());
    }
    const auto qd = fusion_process_noise::processNoiseCovariance(phi, process_noise, dt);

    const Eigen::Vector3d velocity_before_enu = state_.nominal.velocity_enu;
    state_.nominal = mechanization::propagate(state_.nominal, propagated_sample, dt,
                                              Eigen::Vector3d(0.0, 0.0, -kStandardGravityMps2));
    imu_velocity_enu_ += state_.nominal.velocity_enu - velocity_before_enu;
    state_.covariance = phi * state_.covariance * phi.transpose() + qd;
    coastBeforeHeadingLatch(dt);
    if (config_.nhc_estimate_mounting_yaw) {
        mounting_cross_covariance_ = (phi * mounting_cross_covariance_).eval();
    }
    state_.covariance = 0.5 * (state_.covariance + state_.covariance.transpose());
    // Before the latch the consider update never lowers the yaw variance, and
    // the gyro-bias variance keeps adding to it (on SmartPNT-POS Data16 the
    // yaw sigma reached 794 deg after 1,300 s). Past the unknown-yaw level its
    // linear lever-arm term only weakens every position update, so keep it
    // there: scale the yaw row and column, which keeps the matrix positive
    // semi-definite and the yaw correlations.
    if (config_.consider_attitude_and_biases_before_heading_latch && !heading_aligned_) {
        constexpr int kYaw = fusion_index::ATTITUDE + 2;
        const double max_yaw_variance = std::pow(kInitialYawSigmaDeg * M_PI / 180.0, 2);
        const double yaw_variance = state_.covariance(kYaw, kYaw);
        if (yaw_variance > max_yaw_variance) {
            const double scale = std::sqrt(max_yaw_variance / yaw_variance);
            state_.covariance.row(kYaw) *= scale;
            state_.covariance.col(kYaw) *= scale;
            ++prelatch_yaw_variance_caps_;
        }
    }
    dd_transition_since_update_ = phi * dd_transition_since_update_;
    const double forward_accel_mps2 =
        (state_.nominal.attitude_body_to_enu.conjugate() * (state_.nominal.velocity_enu - velocity_before_enu)).x() / dt;
    if (config_.mounting_pitch_enable &&
        (!config_.nhc_vertical_in_outage || gnssVelocityIsRecent(sample_body_flu.time))) {
        constexpr int kYaw = fusion_index::ATTITUDE + 2, kUp = fusion_index::VELOCITY + 2;
        constexpr double kMaxYawVariance = 100.0 * M_PI * M_PI / (180.0 * 180.0);
        const Eigen::Quaterniond enu_to_body = state_.nominal.attitude_body_to_enu.conjugate();
        mounting_pitch_.add(dt, enu_to_body * state_.nominal.velocity_enu, forward_accel_mps2,
                            std::sqrt(std::max(state_.covariance(kUp, kUp), 0.0)),
                            heading_aligned_ && state_.covariance(kYaw, kYaw) < kMaxYawVariance);
    }

    zupt_window_.push_back(sample_body_flu);
    if (config_.zupt_gnss_speed_max_age_s > 0.0 || config_.gyro_noise_from_rest) {
        rest_vibration_.addImu(sample_body_flu.time, sample_body_flu.accel_raw, sample_body_flu.gyro_raw_radps);
    }
    while (zupt_window_.size() > kZuptWindowSize) {
        zupt_window_.pop_front();
    }

    if (track_v_long) {
        // Body-forward kinematic acceleration of this sample. The bias is the
        // one the mechanization just used (specific_force_body, pre-update)
        // and the attitude is the mechanized attitude at the END of the
        // sample (state_.nominal after propagate()). Gravity is removed in
        // the body frame via R_bn^T (ENU -> body); only roll/pitch enter, so
        // the unknown yaw (and any later heading latch) does not matter.
        // v_long is then zeroed by the stationary condition below, using the
        // same window/thresholds as ZUPT and evaluated before the ZUPT/NHC
        // updates of this sample modify the state. It is a pure function of
        // the sample and does not influence the filter state.
        const Eigen::Matrix3d r_bn = state_.nominal.attitude_body_to_enu.toRotationMatrix();
        const double a_x =
            (specific_force_body + r_bn.transpose() * Eigen::Vector3d(0.0, 0.0, -kStandardGravityMps2))
                .x();
        v_long_ += a_x * dt;
        if (gnssSpeedGateAllowsZupt() && detectStationary()) {
            v_long_ = 0.0;
            v_long_valid_ = true;
        }
    }

    // Before the latch the consider update corrects neither the attitude nor
    // the biases, so re-align over the current stand-still instead
    // (Config::consider_attitude_and_biases_before_heading_latch).
    if (config_.consider_attitude_and_biases_before_heading_latch && !heading_aligned_) {
        if (gnssSpeedGateAllowsZupt() && detectStationary()) {
            if (prelatch_still_count_ == 0.0) prelatch_still_start_ = sample_body_flu.time;
            prelatch_still_gyro_sum_ += sample_body_flu.gyro_raw_radps;
            prelatch_still_accel_sum_ += sample_body_flu.accel_raw;
            prelatch_still_count_ += 1.0;
            if (sample_body_flu.time - prelatch_still_start_ >= kPrelatchRealignMinStandStillS &&
                (!prelatch_realigned_ ||
                 sample_body_flu.time - prelatch_last_realign_ >= kPrelatchRealignIntervalS)) {
                realignOverPrelatchStandStill(sample_body_flu.time);
            }
        } else {
            prelatch_still_gyro_sum_.setZero();
            prelatch_still_accel_sum_.setZero();
            prelatch_still_count_ = 0.0;
        }
    }
    if (config_.heading_latch_direction_check) {
        direction_evidence_.addImu(sample_body_flu.time, sample_body_flu.accel_raw,
                                   sample_body_flu.gyro_raw_radps, dt);
    }

    if (config_.heading_hold_at_rest) observeYawGyroBiasAtRest(sample_body_flu);

    if (config_.zupt_enable && gnssSpeedGateAllowsZupt() && detectStationary()) {
        const auto system = fusion_measurement::buildZuptUpdate(state_, config_.zupt_sigma_mps);
        int unused_rejections = 0;  // ZUPT is always ungated (max_nis=0.0), never rejected.
        applyUpdateAndInject(system, 0.0, unused_rejections);
        ++zupt_updates_;
    }
    if (config_.nhc_enable && (!config_.nhc_require_heading_alignment || heading_aligned_) &&
        nhcTiltConverged() && nhcIntervalElapsed(sample_body_flu.time)) {
        nhc_applied_ = true;
        nhc_last_update_ = sample_body_flu.time;
        const auto system =
            config_.nhc_estimate_mounting_yaw
                ? fusion_measurement::buildNhcUpdateWithMountingYaw(
                      state_, config_.lever_arm_body, angular_rate_body, mounting_yaw_rad_,
                      config_.nhc_sigma_lateral_mps, config_.nhc_sigma_vertical_mps)
                : fusion_measurement::buildNhcUpdate(state_, config_.lever_arm_body, angular_rate_body,
                                                     config_.nhc_sigma_lateral_mps,
                                                     config_.nhc_sigma_vertical_mps);
        int unused_rejections = 0;  // NHC is always ungated (max_nis=0.0), never rejected.
        // A gross position corrects the velocity but not the attitude. The
        // constraint would turn the attitude to that velocity all the same.
        const bool velocity_is_doubtful =
            config_.heading_from_positions && config_.prelatch_position_guard && gross_position_ &&
            state_.nominal.time - gross_position_time_ < kGrossPositionHoldS &&
            dopplerIsOld(state_.nominal.time);
        applyUpdateAndInject(system, 0.0, unused_rejections, velocity_is_doubtful);
        if (config_.nhc_vertical_in_outage && gnssIsMissing(sample_body_flu.time) &&
            mounting_pitch_.sigmaRad() < kMaxOutagePitchSigmaRad) {
            // Roads and the body's motion on its springs, and an error of the angle.
            const double sigma =
                std::hypot(kOutageVerticalSigmaMps, kOutagePitchErrorRad * state_.nominal.velocity_enu.norm());
            const double pitch = mounting_pitch_.angleToTravelRad(std::clamp(forward_accel_mps2, -4.0, 4.0));
            applyUpdateAndInject(fusion_measurement::buildAcrossTravelUpdate(state_, pitch, sigma), 0.0,
                                 unused_rejections, velocity_is_doubtful, false, kAllButHeightMask);
        }
    }
}

bool LooseCouplingProcessor::gnssVelocityIsRecent(const GNSSTime& time) const {
    return has_gnss_velocity_ && time - last_gnss_velocity_time_ <= kGnssMissingAfterS;
}

bool LooseCouplingProcessor::gnssIsMissing(const GNSSTime& time) const {
    return !gnssVelocityIsRecent(time) &&
           !(have_last_position_ && time - last_position_time_ <= kGnssMissingAfterS);
}

bool LooseCouplingProcessor::nhcTiltConverged() const {
    if (config_.nhc_max_tilt_sigma_rad <= 0.0) return true;
    const double limit = config_.nhc_max_tilt_sigma_rad * config_.nhc_max_tilt_sigma_rad;
    constexpr int ATTITUDE = fusion_index::ATTITUDE;
    return state_.covariance(ATTITUDE, ATTITUDE) <= limit &&
           state_.covariance(ATTITUDE + 1, ATTITUDE + 1) <= limit;
}

bool LooseCouplingProcessor::nhcIntervalElapsed(const GNSSTime& time) const {
    if (config_.nhc_min_interval_s <= 0.0 || !nhc_applied_) return true;
    constexpr double kTimeToleranceS = 1e-6;  // a sample due on the interval counts
    return time - nhc_last_update_ >= config_.nhc_min_interval_s - kTimeToleranceS;
}

bool LooseCouplingProcessor::addTrackPoint(const PositionSolution& solution) {
    const Eigen::Matrix3d r_e2n = ecefToEnuRotation(origin_lat_, origin_lon_);
    if (!track_.empty()) {
        const double age = solution.time - track_.back().time;
        if (age < kPrelatchMinPositionIntervalS) return false;
        if (age > kPrelatchMaxPositionIntervalS) track_.clear();
    }
    TrackPoint point;
    point.time = solution.time;
    point.precise = solution.isFixed() || solution.status == SolutionStatus::FLOAT;
    point.position_enu = r_e2n * (solution.position_ecef - origin_ecef_);
    point.covariance = regularizeCovariance3x3(
        r_e2n * solution.position_covariance * r_e2n.transpose(), kDefaultPositionSigmaM);
    const Eigen::Vector3d forward = state_.nominal.attitude_body_to_enu * Eigen::Vector3d::UnitX();
    point.heading_rad = std::atan2(forward.x(), forward.y());
    track_.push_back(point);
    if (track_.size() > 3) track_.pop_front();

    have_track_velocity_ = false;
    if (track_.size() < 3) return true;
    const bool precise = track_[0].precise && track_[1].precise && track_[2].precise;
    if (!precise && !heading_aligned_) return true;
    const double t1 = track_[1].time - track_[0].time;
    const double t2 = track_[2].time - track_[1].time;
    const Eigen::Vector3d v1 = (track_[1].position_enu - track_[0].position_enu) / t1;
    const Eigen::Vector3d v2 = (track_[2].position_enu - track_[1].position_enu) / t2;
    if ((v2 - v1).norm() > kTrackVelocityAgreementMps) return true;
    // Carried on from the middle of the last interval to its end.
    const double k = t2 / (t1 + t2);
    track_velocity_enu_ = v2 + k * (v2 - v1);
    track_velocity_covariance_ =
        std::pow((1.0 + k) / t2, 2) * track_[2].covariance +
        std::pow((1.0 + k) / t2 + k / t1, 2) * track_[1].covariance +
        std::pow(k / t1, 2) * track_[0].covariance +
        std::pow(precise ? kTrackVelocitySigmaMps : kTrackCoarseVelocitySigmaMps, 2) *
            Eigen::Matrix3d::Identity();
    have_track_velocity_ = true;
    return true;
}

void LooseCouplingProcessor::latchHeadingFromTrack() {
    const TrackPoint& before = track_[1];
    const TrackPoint& now = track_[2];
    if (config_.heading_latch_direction_check) {
        direction_evidence_.addVelocity(
            now.time, track_velocity_enu_.head<2>(),
            std::sqrt(0.5 * (track_velocity_covariance_(0, 0) + track_velocity_covariance_(1, 1))));
    }
    // Before the latch the gyro carries the heading but for a constant. The
    // course over the last interval against the heading in its middle gives
    // that constant, in a turn as well.
    while (!track_offsets_.empty() && now.time - track_offsets_.front().first > kTrackLatchWindowS) {
        track_offsets_.pop_front();
    }
    const Eigen::Vector3d step = now.position_enu - before.position_enu;
    if (step.head<2>().norm() / (now.time - before.time) < kTrackLatchMinSpeedMps) return;
    const double turn = std::remainder(now.heading_rad - before.heading_rad, 2.0 * M_PI);
    track_offsets_.emplace_back(
        now.time, std::atan2(step.x(), step.y()) - before.heading_rad - 0.5 * turn);
    if (track_offsets_.size() < kTrackLatchSamples) return;
    double sum_sin = 0.0;
    double sum_cos = 0.0;
    for (const auto& offset : track_offsets_) {
        sum_sin += std::sin(offset.second);
        sum_cos += std::cos(offset.second);
    }
    const double mean = std::atan2(sum_sin, sum_cos);
    for (const auto& offset : track_offsets_) {
        if (std::abs(std::remainder(offset.second - mean, 2.0 * M_PI)) > kTrackLatchMaxDeviationRad) return;
    }
    const double heading = now.heading_rad + mean;
    if (!fusion_initialization::tryAlignHeading(
            state_, Eigen::Vector3d(std::sin(heading), std::cos(heading), 0.0),
            /*min_speed_mps=*/0.5, config_.align_heading_sigma_deg)) {
        return;
    }
    heading_aligned_ = true;
    ++track_latch_count_;
    track_offsets_.clear();
    mounting_cross_covariance_.setZero();
    velocity_nis_ema_ = 0.0;
    consecutive_bad_heading_epochs_ = 0;
    // The turn moves the antenna around the IMU. The position and the velocity
    // start anew, or the next update takes that move for a velocity error.
    state_.nominal.position_enu =
        now.position_enu - state_.nominal.attitude_body_to_enu * config_.lever_arm_body;
    state_.nominal.velocity_enu = track_velocity_enu_;
    const auto restart = [&](int first, const Eigen::Matrix3d& covariance) {
        state_.covariance.middleRows<3>(first).setZero();
        state_.covariance.middleCols<3>(first).setZero();
        state_.covariance.block<3, 3>(first, first) = covariance;
    };
    restart(fusion_index::POSITION, now.covariance);
    restart(fusion_index::VELOCITY, track_velocity_covariance_);
    // The consider updates let the tilt covariance grow; the levelling did not
    // let the tilt itself.
    for (int axis = fusion_index::ATTITUDE; axis < fusion_index::ATTITUDE + 2; ++axis) {
        state_.covariance.row(axis).setZero();
        state_.covariance.col(axis).setZero();
        state_.covariance(axis, axis) = std::pow(kTrackLatchTiltSigmaRad, 2);
    }
    if (debugHeadingEnabled()) {
        std::cerr << "[HEADING] LATCH_FROM_POSITIONS tow=" << now.time.tow
                  << " heading_deg=" << heading * 180.0 / M_PI << "\n";
    }
    if (config_.heading_latch_direction_check) direction_evidence_.latch(heading);
}

void LooseCouplingProcessor::reanchorToTrackIfFar() {
    const TrackPoint& now = track_.back();
    const Eigen::Vector3d miss = now.position_enu - state_.nominal.position_enu -
                                 state_.nominal.attitude_body_to_enu * config_.lever_arm_body;
    if (miss.norm() <= kPrelatchReanchorDistanceM) {
        track_far_epochs_ = 0;
        return;
    }
    if (++track_far_epochs_ < kTrackReanchorEpochs ||
        !reanchorPositionFromFixedSolution(now.position_enu, now.covariance)) {
        return;
    }
    prelatch_velocity_enu_ = track_velocity_enu_;
    prelatch_velocity_covariance_ = track_velocity_covariance_;
    setPrelatchVelocity();
    track_far_epochs_ = 0;
    position_consecutive_gate_rejections_ = 0;
    velocity_consecutive_gate_rejections_ = 0;
    last_gnss_position_update_applied_ = true;
    last_gnss_position_reanchored_ = true;
}

void LooseCouplingProcessor::processGnssSolution(const PositionSolution& solution) {
    if (!config_.heading_from_positions || !config_.prelatch_position_guard || !initialized_ ||
        !solution.isValid()) {
        processGnssSolutionImpl(solution);
        return;
    }
    if (!heading_aligned_) {
        processGnssSolutionImpl(solution);
        const bool added = addTrackPoint(solution);
        if (added && have_track_velocity_ && prelatch_guard_acts_ && !heading_aligned_) {
            latchHeadingFromTrack();
        }
        return;
    }

    // After the latch the speed between positions stands in for the Doppler
    // velocity: without one the stationarity test and the heading degrade.
    const bool added = addTrackPoint(solution);
    if (solution.has_velocity) {
        have_prelatch_doppler_ = true;
        prelatch_doppler_time_ = solution.time;
    }
    const bool doppler_is_old = dopplerIsOld(solution.time);
    if (!added || !doppler_is_old) {
        if (!doppler_is_old) track_far_epochs_ = 0;
        processGnssSolutionImpl(solution);
        return;
    }
    // Wrong ambiguities can drift for seconds and give velocities that agree
    // with each other. The filter's own velocity is better for that long.
    bool use_velocity = have_track_velocity_;
    if (use_velocity) {
        if ((track_velocity_enu_ - state_.nominal.velocity_enu).norm() <= kTrackVelocityGateMps ||
            ++track_velocity_rejections_ >= kTrackVelocityGateEpochs) {
            track_velocity_rejections_ = 0;
        } else {
            use_velocity = false;
        }
    }
    if (!use_velocity) {
        // Nothing says that the vehicle stands still.
        has_gnss_velocity_ = true;
        last_gnss_velocity_time_ = solution.time;
        last_gnss_velocity_speed_mps_ = std::numeric_limits<double>::infinity();
        if (track_.size() < 3) track_far_epochs_ = 0;
        processGnssSolutionImpl(solution);
        if (have_track_velocity_) reanchorToTrackIfFar();
        return;
    }
    PositionSolution with_velocity = solution;
    const Eigen::Matrix3d r_n2e = ecefToEnuRotation(origin_lat_, origin_lon_).transpose();
    with_velocity.has_velocity = true;
    with_velocity.velocity_ecef = r_n2e * track_velocity_enu_;
    with_velocity.velocity_covariance = r_n2e * track_velocity_covariance_ * r_n2e.transpose();
    processGnssSolutionImpl(with_velocity);
    reanchorToTrackIfFar();
}

Eigen::Matrix3d LooseCouplingProcessor::loweredVelocityCovariance(const GNSSTime& time,
                                                                  const Eigen::Vector3d& innovation_enu,
                                                                  const Eigen::Matrix3d& covariance_enu) {
    // Doppler less the free integral of the IMU. An error of the state's own
    // velocity is a constant in it, the errors of the Doppler are its scatter.
    const Eigen::Vector3d offset = innovation_enu + state_.nominal.velocity_enu - imu_velocity_enu_;
    while (!velocity_offsets_.empty() && time - velocity_offsets_.front().time > kVelocityScatterWindowS) {
        velocity_offsets_.pop_front();
    }
    velocity_offsets_.push_back({time, offset});
    const std::size_t count = velocity_offsets_.size();
    if (count < kVelocityScatterMinEpochs ||
        time - velocity_offsets_.front().time < kVelocityScatterMinSpanS) {
        return covariance_enu;
    }
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& entry : velocity_offsets_) mean += entry.offset_enu;
    mean /= static_cast<double>(count);
    Eigen::Vector3d variance = Eigen::Vector3d::Zero();
    for (const auto& entry : velocity_offsets_) variance += (entry.offset_enu - mean).cwiseAbs2();
    variance /= static_cast<double>(count - 1);
    // An outlier in this epoch counts in full.
    variance = variance.cwiseMax((offset - mean).cwiseAbs2());
    variance.head<2>().setConstant(variance.head<2>().maxCoeff());

    Eigen::Vector3d scale;
    for (int axis = 0; axis < 3; ++axis) {
        const double shown = std::max(kVelocityScatterFloorMps * kVelocityScatterFloorMps,
                                      kVelocityScatterFactor * kVelocityScatterFactor * variance(axis));
        scale(axis) = std::sqrt(std::min(1.0, shown / covariance_enu(axis, axis)));
    }
    if (scale.minCoeff() < 1.0) ++lowered_velocity_sigmas_;
    return scale.asDiagonal() * covariance_enu * scale.asDiagonal();
}

fusion_update::FusionUpdateResult LooseCouplingProcessor::applyGnssVelocity(
    const PositionSolution& solution, const Eigen::Vector3d& antenna_velocity_enu,
    const Eigen::Matrix3d& velocity_covariance_enu, bool& velocity_solution_quality_ok) {
    // A velocity-only recovery is allowed only for an independently
    // solved, finite/PSD Doppler covariance. regularizeCovariance3x3()
    // is intentionally not the quality gate here: replacing a NaN or a
    // grossly indefinite covariance with a fallback would turn an
    // untrusted solution into an unconditional reset.
    velocity_solution_quality_ok = solution.velocity_ecef.allFinite() &&
        solution.velocity_covariance.allFinite();
    if (velocity_solution_quality_ok) {
        const Eigen::Matrix3d raw_velocity_covariance =
            0.5 * (solution.velocity_covariance +
                    solution.velocity_covariance.transpose());
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(
            raw_velocity_covariance);
        velocity_solution_quality_ok =
            eig.info() == Eigen::Success && eig.eigenvalues().allFinite() &&
            eig.eigenvalues().minCoeff() >= -1e-9;
    }

    auto velocity_system = fusion_measurement::buildGnssVelocityUpdate(
        state_, antenna_velocity_enu, velocity_covariance_enu, config_.lever_arm_body,
        last_angular_rate_body_);
    const bool from_positions = config_.heading_from_positions && config_.prelatch_position_guard &&
        dopplerIsOld(solution.time);
    if (config_.velocity_sigma_from_imu && heading_aligned_ && !from_positions) {
        velocity_system.covariance = loweredVelocityCovariance(
            solution.time, velocity_system.residuals, velocity_covariance_enu);
    }
    const auto velocity_result = applyUpdateAndInject(
        velocity_system, config_.max_velocity_update_nis_per_observation,
        velocity_consecutive_gate_rejections_);
    if (!velocity_result.ok &&
        (velocity_result.rejected_by_innovation_gate ||
         velocity_result.rejected_by_invalid_innovation_covariance) &&
        velocity_solution_quality_ok &&
        config_.max_consecutive_velocity_gate_rejections > 0 &&
        velocity_consecutive_gate_rejections_ >=
            config_.max_consecutive_velocity_gate_rejections &&
        reanchorVelocityFromGnssSolution(
            antenna_velocity_enu, velocity_covariance_enu)) {
        velocity_consecutive_gate_rejections_ = 0;
        last_gnss_velocity_reanchored_ = true;
    }
    return velocity_result;
}

void LooseCouplingProcessor::processGnssVelocity(const PositionSolution& velocity) {
    if (!initialized_ || !origin_set_ || !heading_aligned_ || !velocity.has_velocity ||
        !velocity.velocity_ecef.allFinite()) {
        return;
    }
    const Eigen::Matrix3d r_e2n = ecefToEnuRotation(origin_lat_, origin_lon_);
    const Eigen::Vector3d velocity_enu = r_e2n * velocity.velocity_ecef;
    has_gnss_velocity_ = true;
    last_gnss_velocity_speed_mps_ = velocity_enu.norm();
    last_gnss_velocity_time_ = velocity.time;
    rest_vibration_.addGnssSpeed(last_gnss_velocity_speed_mps_);
    have_prelatch_doppler_ = true;
    prelatch_doppler_time_ = velocity.time;
    bool quality_ok = false;
    applyGnssVelocity(velocity, velocity_enu,
                      regularizeCovariance3x3(r_e2n * velocity.velocity_covariance * r_e2n.transpose(),
                                              kDefaultVelocitySigmaMps),
                      quality_ok);
}

void LooseCouplingProcessor::processGnssSolutionImpl(const PositionSolution& solution) {
    last_gnss_position_update_applied_ = false;
    last_gnss_position_reanchored_ = false;
    last_gnss_position_reanchor_refused_by_prefit_gate_ = false;
    last_gnss_velocity_reanchored_ = false;
    last_gnss_position_correction_enu_.setZero();
    last_gnss_velocity_correction_enu_.setZero();
    if (!initialized_ || !solution.isValid()) {
        return;
    }

    if (!origin_set_) {
        origin_ecef_ = solution.position_ecef;
        ecef2geodetic(origin_ecef_, origin_lat_, origin_lon_, origin_height_);
        origin_set_ = true;
    }

    const Eigen::Matrix3d r_e2n = ecefToEnuRotation(origin_lat_, origin_lon_);

    if (solution.has_velocity && solution.velocity_ecef.allFinite()) {
        const Eigen::Vector3d velocity_enu = r_e2n * solution.velocity_ecef;
        if (velocity_enu.allFinite()) {
            has_gnss_velocity_ = true;
            last_gnss_velocity_time_ = solution.time;
            last_gnss_velocity_speed_mps_ = velocity_enu.norm();
            rest_vibration_.addGnssSpeed(last_gnss_velocity_speed_mps_);
        }
    }

    const Eigen::Vector3d antenna_position_enu = r_e2n * (solution.position_ecef - origin_ecef_);
    Eigen::Matrix3d position_covariance_enu = regularizeCovariance3x3(
        r_e2n * solution.position_covariance * r_e2n.transpose(), kDefaultPositionSigmaM);
    // A gross position shows that the ones around it are not as good as they
    // report. The filter would take their error for a tilt.
    const double position_interval = have_last_position_ ? solution.time - last_position_time_ : 0.0;
    have_last_position_ = true;
    last_position_time_ = solution.time;
    if (config_.correlated_position_errors && !solution.isFixed() && position_interval > 0.0) {
        // n epochs with the same error tell no more than one.
        const bool at_rest = state_.nominal.velocity_enu.norm() < kErrorTimeRestSpeedMps &&
            (!solution.has_velocity || solution.velocity_ecef.norm() < kErrorTimeRestSpeedMps);
        position_covariance_enu *=
            std::max(1.0, (at_rest ? kErrorTimeAtRestS : kErrorTimeMovingS) / position_interval);
    }
    if (config_.heading_from_positions && config_.prelatch_position_guard && heading_aligned_ &&
        !solution.isFixed() && had_gross_position_ &&
        solution.time - gross_position_time_ < kFloatDoubtS && dopplerIsOld(solution.time)) {
        if (solution.status == SolutionStatus::FLOAT) {
            constexpr double kVariance = kDoubtfulFloatSigmaM * kDoubtfulFloatSigmaM;
            position_covariance_enu += Eigen::Vector3d(kVariance, kVariance, 4.0 * kVariance).asDiagonal();
        }
        if (position_interval > 0.0 && position_interval < kPositionErrorTimeS) {
            position_covariance_enu *= kPositionErrorTimeS / position_interval;
        }
    }

    if (config_.float_position_reanchor_after_rejections > 0 && !solution.isFixed() &&
        solution.status != SolutionStatus::FLOAT) {
        have_coarse_position_ = true;
        coarse_position_time_ = solution.time;
        coarse_antenna_position_enu_ = antenna_position_enu;
        coarse_position_covariance_enu_ = position_covariance_enu;
    }

    const bool guard = config_.prelatch_position_guard && !heading_aligned_;
    if (guard) updatePrelatchDisplacement(solution, antenna_position_enu, position_covariance_enu);

    // A non-FIXED solution is never trusted for position recovery. Reset the
    // FIX patience even when position_updates_require_fixed skips the normal
    // FLOAT/SPP EKF update entirely; otherwise a stale rejection streak could
    // survive a FLOAT epoch and arm a later FIX too early.
    if (!solution.isFixed()) {
        position_consecutive_gate_rejections_ = 0;
    }

    if (!config_.position_updates_require_fixed ||
        solution.isFixed()) {
        const auto position_system =
            fusion_measurement::buildGnssPositionUpdate(
                state_, antenna_position_enu,
                position_covariance_enu,
                config_.lever_arm_body);
        const Eigen::Vector3d position_before =
            state_.nominal.position_enu;
        // Time since the last accepted GNSS position update of any class
        // (position_reanchor_after_gnss_gap_s).
        const bool after_gnss_gap =
            config_.position_reanchor_after_gnss_gap_s > 0.0 && have_position_update_time_ &&
            (solution.time - last_position_update_time_) >
                config_.position_reanchor_after_gnss_gap_s;
        const bool gross = positionInnovationIsGross(position_system);
        gross_position_ = gross;
        if (gross) {
            had_gross_position_ = true;
            gross_position_time_ = solution.time;
        }
        const bool doppler_holds_velocity = config_.gross_position_keeps_velocity && heading_aligned_ &&
            has_gnss_velocity_ && std::isfinite(last_gnss_velocity_speed_mps_) &&
            solution.time - last_gnss_velocity_time_ <= kFreshVelocityAgeS;
        auto position_result = applyUpdateAndInject(
            position_system,
            config_.max_position_update_nis_per_observation,
            position_consecutive_gate_rejections_, gross, gross && doppler_holds_velocity);
        const bool after_outage = config_.fixed_reanchor_after_outage_s > 0.0 && have_position_update_time_ &&
            solution.time - last_position_update_time_ > config_.fixed_reanchor_after_outage_s;
        const int patience = after_outage
            ? std::min(kOutageReanchorFixes, config_.max_consecutive_gate_rejections)
            : config_.max_consecutive_gate_rejections;
        // Only a consecutive run of trusted FIXED rejections is eligible for
        // the deterministic position re-anchor. SPP/FLOAT rejects must not
        // consume the patience budget or leave a stale budget armed for the
        // next FIX epoch.
        if (!position_result.ok &&
            (position_result.rejected_by_innovation_gate ||
             position_result.rejected_by_invalid_innovation_covariance) &&
            solution.isFixed() && config_.max_consecutive_gate_rejections > 0 &&
            position_consecutive_gate_rejections_ >= patience &&
            reanchorPositionFromFixedSolution(antenna_position_enu, position_covariance_enu)) {
            position_result.ok = true;
            position_consecutive_gate_rejections_ = 0;
            last_gnss_position_update_applied_ = true;
            last_gnss_position_reanchored_ = true;
        }
        if (returnAfterOutage(solution, antenna_position_enu, position_covariance_enu, gross)) {
            position_result.ok = true;
            position_consecutive_gate_rejections_ = 0;
            last_gnss_position_update_applied_ = true;
            last_gnss_position_reanchored_ = true;
        }
        // velocity_consistency_v2: the precise (FLOAT/FIXED) class has its own
        // rejection streak, independent of coarse SPP acceptance.
        if ((config_.float_position_reanchor_after_rejections > 0 ||
             config_.position_reanchor_after_gnss_gap_s > 0.0) &&
            (solution.isFixed() || solution.status == SolutionStatus::FLOAT)) {
            if (position_result.ok) {
                float_class_consecutive_gate_rejections_ = 0;
            } else if (position_result.rejected_by_innovation_gate ||
                       position_result.rejected_by_invalid_innovation_covariance) {
                if (float_class_consecutive_gate_rejections_ < std::numeric_limits<int>::max()) {
                    ++float_class_consecutive_gate_rejections_;
                }
                const bool patience_reanchor =
                    config_.float_position_reanchor_after_rejections > 0 &&
                    float_class_consecutive_gate_rejections_ >=
                        config_.float_position_reanchor_after_rejections &&
                    floatPositionConsistentWithCoarse(solution.time, antenna_position_enu,
                                                      position_covariance_enu);
                const bool reanchor_wanted = after_gnss_gap || patience_reanchor;
                // velocity_consistency_v8 (l): a solution that failed the RTK
                // float prefit gate is never adopted by a re-anchor.
                const bool refused_by_prefit_gate =
                    reanchor_wanted && config_.reanchor_requires_prefit_gate_pass &&
                    solution.float_prefit_gate_exceeded;
                if (refused_by_prefit_gate) {
                    last_gnss_position_reanchor_refused_by_prefit_gate_ = true;
                }
                if (reanchor_wanted && !refused_by_prefit_gate &&
                    reanchorPositionFromFixedSolution(antenna_position_enu, position_covariance_enu)) {
                    position_result.ok = true;
                    position_consecutive_gate_rejections_ = 0;
                    float_class_consecutive_gate_rejections_ = 0;
                    last_gnss_position_update_applied_ = true;
                    last_gnss_position_reanchored_ = true;
                }
            }
        }
        if (position_result.ok) {
            if (!last_gnss_position_reanchored_) {
                last_gnss_position_update_applied_ = true;
                last_gnss_position_correction_enu_ =
                    state_.nominal.position_enu - position_before;
            }
        }
        if (last_gnss_position_update_applied_) {
            have_position_update_time_ = true;
            last_position_update_time_ = solution.time;
        }
        if (solution.isFixed() && position_result.ok &&
            std::isfinite(
                position_result
                    .normalized_innovation_squared_per_observation) &&
            position_result
                    .normalized_innovation_squared_per_observation <=
                config_
                    .tight_dd_sse_fixed_anchor_max_nis_per_observation) {
            has_fixed_anchor_ = true;
            last_fixed_anchor_time_ = solution.time;
            last_fixed_anchor_nis_per_observation_ =
                position_result
                    .normalized_innovation_squared_per_observation;
        }
    }

    if (guard && prelatch_guard_acts_) {
        if (prelatch_new_velocity_) setPrelatchVelocity();
        reanchorPrelatchIfFar(antenna_position_enu, position_covariance_enu);
    } else {
        prelatch_far_epochs_ = 0;
    }

    if (solution.has_velocity) {
        const Eigen::Vector3d antenna_velocity_enu = r_e2n * solution.velocity_ecef;
        const Eigen::Matrix3d velocity_covariance_enu = regularizeCovariance3x3(
            r_e2n * solution.velocity_covariance * r_e2n.transpose(), kDefaultVelocitySigmaMps);

        bool velocity_solution_quality_ok = false;
        const auto velocity_result = applyGnssVelocity(solution, antenna_velocity_enu, velocity_covariance_enu,
                                                       velocity_solution_quality_ok);
        // Post-latch health/recovery (yaw-covariance inflation only -- see
        // Config::heading_recovery_* doc comment) must run before the fresh-
        // latch attempt below, though in practice it only ever affects that
        // branch when heading_aligned_ is still false to begin with.
        updateHeadingHealthAndMaybeRecover(velocity_result);

        // Reverse-start check (Config::heading_latch_direction_check): turns the
        // attitude by 180 deg about up once the evidence says "reverse".
        const auto checkLatchDirection = [&]() {
            const double llr = direction_evidence_.llr();
            const auto decision = direction_evidence_.decide();
            if (decision == DirectionEvidence::Decision::PENDING) return;
            last_latch_direction_llr_ = llr;
            const bool flip = decision == DirectionEvidence::Decision::REVERSE;
            if (flip) {
                const Eigen::Quaterniond half_turn(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()));
                state_.nominal.attitude_body_to_enu =
                    (half_turn * state_.nominal.attitude_body_to_enu).normalized();
                const int yaw = fusion_index::ATTITUDE + 2;
                const double yaw_sigma_rad = config_.align_heading_sigma_deg * M_PI / 180.0;
                state_.covariance.row(yaw).setZero();
                state_.covariance.col(yaw).setZero();
                mounting_cross_covariance_(yaw) = 0.0;
                state_.covariance(yaw, yaw) = yaw_sigma_rad * yaw_sigma_rad;
                if (velocity_solution_quality_ok &&
                    reanchorVelocityFromGnssSolution(antenna_velocity_enu, velocity_covariance_enu)) {
                    velocity_consecutive_gate_rejections_ = 0;
                    last_gnss_velocity_reanchored_ = true;
                }
                ++latch_direction_check_flip_count_;
            }
            if (debugHeadingEnabled()) {
                std::cerr << "[HEADING] DIRECTION tow=" << solution.time.tow << " llr=" << llr
                          << " decision="
                          << (flip ? "reverse"
                                   : decision == DirectionEvidence::Decision::FORWARD ? "forward" : "undecided")
                          << "\n";
            }
        };
        if (config_.heading_latch_direction_check) {
            const Eigen::Matrix3d covariance = r_e2n * solution.velocity_covariance * r_e2n.transpose();
            direction_evidence_.addVelocity(
                solution.time, antenna_velocity_enu.head<2>(),
                std::sqrt(std::max(0.0, 0.5 * (covariance(0, 0) + covariance(1, 1)))));
            if (direction_evidence_.pending() && heading_aligned_) checkLatchDirection();
        }

        heading_tracker_.addSample(solution.time, antenna_velocity_enu,
                                   config_.align_velocity_threshold_mps, config_.align_heading_window_s);

        if (!heading_aligned_) {
            double mean_course_rad = 0.0;
            double scatter_deg = 0.0;
            bool course_ready = false;
            if (config_.heading_latch_max_course_sigma_deg > 0.0) {
                const Eigen::Matrix3d covariance = r_e2n * solution.velocity_covariance * r_e2n.transpose();
                const Eigen::Vector3d forward =
                    state_.nominal.attitude_body_to_enu * Eigen::Vector3d::UnitX();
                const double carried_heading_rad = std::atan2(forward.x(), forward.y());
                course_offsets_.addSample(solution.time, antenna_velocity_enu,
                                          std::sqrt(std::max(0.0, 0.5 * (covariance(0, 0) + covariance(1, 1)))),
                                          carried_heading_rad, config_.align_velocity_threshold_mps);
                double offset_rad = 0.0;
                course_ready = course_offsets_.ready(
                    config_.align_heading_min_samples, config_.heading_latch_max_course_sigma_deg,
                    config_.align_heading_max_course_scatter_deg, &offset_rad, &scatter_deg);
                mean_course_rad = carried_heading_rad + offset_rad;
            } else {
                course_ready = heading_tracker_.ready(config_.align_heading_min_samples,
                                                      config_.align_heading_max_course_scatter_deg,
                                                      &mean_course_rad, &scatter_deg);
            }
            if (course_ready) {
                // Reconstruct a (direction-only) velocity vector from the
                // tracker's consensus course so tryAlignHeading()'s existing
                // math (target_heading = atan2(vx, vy)) can be reused
                // unchanged; magnitude is irrelevant to atan2, so any value
                // above the tracker's own min_speed_mps gate works, and the
                // tracker has already verified every buffered sample cleared
                // that gate.
                //
                // velocity_consistency_v5: the course is the direction of
                // travel; if the integrated longitudinal velocity says the
                // vehicle is moving backward, body +X points the other way.
                const bool flip_direction =
                    config_.heading_latch_direction_test && v_long_valid_ && v_long_ < 0.0;
                const double latch_course_rad =
                    flip_direction ? mean_course_rad + M_PI : mean_course_rad;
                const Eigen::Vector3d consensus_velocity_enu(std::sin(latch_course_rad),
                                                             std::cos(latch_course_rad), 0.0);
                const double honest_sigma_deg = std::max(config_.align_heading_sigma_deg, scatter_deg);
                const Eigen::Matrix3d attitude_before = state_.nominal.attitude_body_to_enu.toRotationMatrix();
                if (fusion_initialization::tryAlignHeading(state_, consensus_velocity_enu,
                                                           /*min_speed_mps=*/0.5, honest_sigma_deg)) {
                    heading_aligned_ = true;
                    mounting_cross_covariance_.setZero();
                    if (config_.heading_latch_turns_covariance) {
                        // A body-frame tilt or bias error moved position and
                        // velocity along the old heading; the same error lies
                        // along the new one. Turning them keeps the matrix valid.
                        const Eigen::Matrix3d turn =
                            state_.nominal.attitude_body_to_enu.toRotationMatrix() * attitude_before.transpose();
                        for (const int first : {fusion_index::POSITION, fusion_index::VELOCITY}) {
                            state_.covariance.middleRows<3>(first) =
                                (turn * state_.covariance.middleRows<3>(first)).eval();
                            state_.covariance.middleCols<3>(first) =
                                (state_.covariance.middleCols<3>(first) * turn.transpose()).eval();
                        }
                    }
                    const double max_tilt_variance = std::pow(config_.latch_max_tilt_sigma_rad, 2);
                    for (int axis = fusion_index::ATTITUDE; axis < fusion_index::ATTITUDE + 2; ++axis) {
                        if (max_tilt_variance <= 0.0 || state_.covariance(axis, axis) <= max_tilt_variance) continue;
                        if (config_.latch_tilt_limit_keeps_correlations) {
                            const double scale = std::sqrt(max_tilt_variance / state_.covariance(axis, axis));
                            state_.covariance.row(axis) *= scale;
                            state_.covariance.col(axis) *= scale;
                            continue;
                        }
                        state_.covariance.row(axis).setZero();
                        state_.covariance.col(axis).setZero();
                        state_.covariance(axis, axis) = max_tilt_variance;
                    }
                    velocity_nis_ema_ = 0.0;
                    consecutive_bad_heading_epochs_ = 0;
                    last_latch_direction_flipped_ = flip_direction;
                    last_latch_v_long_mps_ =
                        (config_.heading_latch_direction_test && v_long_valid_)
                            ? v_long_
                            : std::numeric_limits<double>::quiet_NaN();
                    if (flip_direction) ++latch_direction_flip_count_;
                    // The latch rotated only the attitude. Make velocity and
                    // its correlations consistent with the new attitude by
                    // re-anchoring to this epoch's independent GNSS velocity.
                    if (config_.reanchor_velocity_on_heading_latch &&
                        velocity_solution_quality_ok &&
                        reanchorVelocityFromGnssSolution(antenna_velocity_enu,
                                                         velocity_covariance_enu)) {
                        velocity_consecutive_gate_rejections_ = 0;
                        last_gnss_velocity_reanchored_ = true;
                    }
                    if (debugHeadingEnabled()) {
                        std::cerr << "[HEADING] LATCH tow=" << solution.time.tow
                                  << " mean_course_deg=" << (mean_course_rad * 180.0 / M_PI)
                                  << " scatter_deg=" << scatter_deg << " honest_sigma_deg=" << honest_sigma_deg
                                  << " nsamples=" << heading_tracker_.sampleCount();
                        if (config_.heading_latch_direction_check) std::cerr << " direction_check=1";
                        if (config_.heading_latch_direction_test) {
                            std::cerr << " v_long_mps=" << v_long_
                                      << " v_long_valid=" << (v_long_valid_ ? 1 : 0)
                                      << " direction_flipped=" << (flip_direction ? 1 : 0)
                                      << " latch_course_deg=" << (latch_course_rad * 180.0 / M_PI);
                        }
                        std::cerr << "\n";
                    }
                    if (config_.heading_latch_direction_check) {
                        direction_evidence_.latch(latch_course_rad);
                        checkLatchDirection();
                    }
                }
            }
        }
    }
}

LooseCouplingProcessor::TightlyCoupledDDResult
LooseCouplingProcessor::processTightlyCoupledDD(
    const std::vector<dd_imu_bridge::DDObservation>& observations,
    const PositionSolution* recovery_solution) {
    TightlyCoupledDDResult result;
    if (!initialized_ || !origin_set_ || observations.empty()) {
        return result;
    }
    if (!dd_imu_bridge_) {
        dd_imu_bridge::BridgeConfig bridge_config;
        bridge_config.commit_carrier_updates =
            config_.tight_dd_commit_carrier_updates;
        dd_imu_bridge_.reset(new dd_imu_bridge::DDIMUBridge(state_, bridge_config));
    } else {
        dd_imu_bridge_->acceptPropagatedINS(state_, dd_transition_since_update_);
    }
    dd_transition_since_update_.setIdentity();

    result.update = dd_imu_bridge_->update(observations);
    result.sse_partial_ar =
        dd_imu_bridge_->evaluateSSEPartialAmbiguities(
            observations, hasHealthyFixedAnchor());
    if (result.update.ok && result.update.carrier_update_accepted) {
        result.partial_ar = dd_imu_bridge_->resolvePartialAmbiguities(observations);
    } else if (result.update.rejected_by_innovation_gate &&
               recovery_solution != nullptr && recovery_solution->isValid()) {
        const Eigen::Matrix3d r_e2n = ecefToEnuRotation(origin_lat_, origin_lon_);
        const Eigen::Vector3d antenna_enu =
            r_e2n * (recovery_solution->position_ecef - origin_ecef_);
        const Eigen::Vector3d imu_position_enu = antenna_enu -
            state_.nominal.attitude_body_to_enu * config_.lever_arm_body;
        result.reset_action = dd_imu_bridge_->softResetPosition(
            imu_position_enu, /*propagated_state_valid=*/true);
    }
    state_ = dd_imu_bridge_->state().eskf;
    return result;
}

bool LooseCouplingProcessor::predictedAntennaPositionEcef(Eigen::Vector3d& ecef_pos,
                                                           Eigen::Matrix3d& ecef_cov) const {
    if (!origin_set_) {
        return false;
    }

    const Eigen::Matrix3d r_e2n = ecefToEnuRotation(origin_lat_, origin_lon_);
    const Eigen::Matrix3d r_n2e = r_e2n.transpose();
    const Eigen::Matrix3d rotation = state_.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d antenna_position_enu =
        state_.nominal.position_enu + rotation * config_.lever_arm_body;
    ecef_pos = origin_ecef_ + r_n2e * antenna_position_enu;

    // Same H as fusion_measurement::buildGnssPositionUpdate(): [I 0 -R*skew(lever) 0 0].
    Eigen::MatrixXd h = Eigen::MatrixXd::Zero(3, fusion_index::SIZE);
    h.block<3, 3>(0, fusion_index::POSITION) = Eigen::Matrix3d::Identity();
    h.block<3, 3>(0, fusion_index::ATTITUDE) = -rotation * attitude::skew(config_.lever_arm_body);
    const Eigen::Matrix3d cov_enu = h * state_.covariance * h.transpose();
    ecef_cov = r_n2e * cov_enu * r_e2n;
    return true;
}

bool LooseCouplingProcessor::hasHealthyFixedAnchor() const {
    if (!has_fixed_anchor_ || !isHeadingConverged() ||
        !std::isfinite(last_fixed_anchor_nis_per_observation_) ||
        last_fixed_anchor_nis_per_observation_ >
            config_
                .tight_dd_sse_fixed_anchor_max_nis_per_observation) {
        return false;
    }
    const double age_s =
        state_.nominal.time - last_fixed_anchor_time_;
    return std::isfinite(age_s) && age_s >= -1e-6 &&
           age_s <=
               config_.tight_dd_sse_fixed_anchor_max_age_s;
}

PositionSolution LooseCouplingProcessor::toPositionSolution() const {
    PositionSolution solution;
    solution.time = state_.nominal.time;
    solution.status = SolutionStatus::FLOAT;
    solution.num_satellites = 0;

    if (origin_set_) {
        const Eigen::Matrix3d r_n2e = ecefToEnuRotation(origin_lat_, origin_lon_).transpose();
        solution.position_ecef = origin_ecef_ + r_n2e * state_.nominal.position_enu;
        double lat = 0.0, lon = 0.0, height = 0.0;
        ecef2geodetic(solution.position_ecef, lat, lon, height);
        solution.position_geodetic = GeodeticCoord(lat, lon, height);
        solution.position_covariance =
            r_n2e * state_.covariance.block<3, 3>(fusion_index::POSITION, fusion_index::POSITION) *
            r_n2e.transpose();
        solution.velocity_ecef = r_n2e * state_.nominal.velocity_enu;
        solution.velocity_covariance =
            r_n2e * state_.covariance.block<3, 3>(fusion_index::VELOCITY, fusion_index::VELOCITY) *
            r_n2e.transpose();
        solution.has_velocity = true;
    } else {
        // No GNSS anchor yet: best-effort output in the local tangent frame,
        // not a real ECEF position.
        solution.position_ecef = state_.nominal.position_enu;
        solution.has_velocity = false;
    }

    return solution;
}

PositionSolution LooseCouplingProcessor::toAntennaPositionSolution() const {
    PositionSolution solution = toPositionSolution();
    if (!origin_set_) {
        return solution;
    }

    const Eigen::Matrix3d r_e2n = ecefToEnuRotation(origin_lat_, origin_lon_);
    const Eigen::Matrix3d r_n2e = r_e2n.transpose();
    const Eigen::Matrix3d rotation = state_.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d lever_velocity_body =
        last_angular_rate_body_.cross(config_.lever_arm_body);

    const Eigen::Vector3d antenna_position_enu =
        state_.nominal.position_enu + rotation * config_.lever_arm_body;
    solution.position_ecef = origin_ecef_ + r_n2e * antenna_position_enu;
    double lat = 0.0, lon = 0.0, height = 0.0;
    ecef2geodetic(solution.position_ecef, lat, lon, height);
    solution.position_geodetic = GeodeticCoord(lat, lon, height);

    Eigen::MatrixXd position_h = Eigen::MatrixXd::Zero(3, fusion_index::SIZE);
    position_h.block<3, 3>(0, fusion_index::POSITION) = Eigen::Matrix3d::Identity();
    position_h.block<3, 3>(0, fusion_index::ATTITUDE) =
        -rotation * attitude::skew(config_.lever_arm_body);
    const Eigen::Matrix3d position_covariance_enu =
        position_h * state_.covariance * position_h.transpose();
    solution.position_covariance =
        r_n2e * position_covariance_enu * r_e2n;

    const Eigen::Vector3d antenna_velocity_enu =
        state_.nominal.velocity_enu + rotation * lever_velocity_body;
    solution.velocity_ecef = r_n2e * antenna_velocity_enu;
    solution.has_velocity = true;

    // Keep this Jacobian identical to buildGnssVelocityUpdate().  The latest
    // bias-corrected gyro sample is treated as an observed input, so this
    // H*P*H^T covers state uncertainty but deliberately does not add a
    // separate gyro measurement-noise term.
    Eigen::MatrixXd velocity_h = Eigen::MatrixXd::Zero(3, fusion_index::SIZE);
    velocity_h.block<3, 3>(0, fusion_index::VELOCITY) = Eigen::Matrix3d::Identity();
    velocity_h.block<3, 3>(0, fusion_index::ATTITUDE) =
        -rotation * attitude::skew(lever_velocity_body);
    const Eigen::Matrix3d velocity_covariance_enu =
        velocity_h * state_.covariance * velocity_h.transpose();
    solution.velocity_covariance =
        r_n2e * velocity_covariance_enu * r_e2n;

    return solution;
}

Eigen::Matrix3d LooseCouplingProcessor::ecefToLocalEnuRotation() const {
    return origin_set_ ? ecefToEnuRotation(origin_lat_, origin_lon_)
                       : Eigen::Matrix3d::Identity();
}

}  // namespace libgnss
