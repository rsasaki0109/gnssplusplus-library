#include <gtest/gtest.h>

#include <libgnss++/fusion/fusion_processor.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <limits>
#include <memory>
#include <vector>

#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/fusion/attitude.hpp>
#include <libgnss++/fusion/mechanization.hpp>

namespace libgnss {
namespace {

constexpr double kGravity = 9.80665;
const Eigen::Vector3d kGravityEnu(0.0, 0.0, -kGravity);
constexpr double kDt = 0.01;  // 100 Hz

// Synthetic multi-minute trajectory: stationary (for alignment) -> straight
// acceleration -> straight cruise -> in-place turn (yaw only) -> cruise
// through a simulated GNSS dropout -> cruise with GNSS restored. Truth is
// generated with the *same* mechanization::propagate() the processor itself
// uses (fed a piecewise-constant per-phase specific-force/turn-rate command,
// so it is exactly self-consistent), then a constant sensor bias is added
// only to the copy of each sample handed to the processor -- exactly like a
// real (bias-free-model, biased-sensor) IMU.
struct PhaseCommand {
    double end_time_s;
    Eigen::Vector3d horizontal_accel_enu;  // commanded ENU horizontal acceleration
    double turn_rate_radps;                // commanded yaw rate about body/ENU Up
};

const std::vector<PhaseCommand> kPhases = {
    {3.0, Eigen::Vector3d::Zero(), 0.0},                       // P0: stationary (alignment)
    {8.0, Eigen::Vector3d(1.0, 0.0, 0.0), 0.0},                 // P1: accelerate to 5 m/s East
    {28.0, Eigen::Vector3d::Zero(), 0.0},                       // P2: cruise straight
    {38.0, Eigen::Vector3d::Zero(), 0.05},                      // P3: in-place turn
    {58.0, Eigen::Vector3d::Zero(), 0.0},                       // P4: cruise (dropout inside this phase)
    {70.0, Eigen::Vector3d::Zero(), 0.0},                       // P5: cruise, GNSS restored
};

constexpr double kDropoutStart = 40.0;
constexpr double kDropoutEnd = 50.0;

PhaseCommand commandAt(double t) {
    for (const auto& phase : kPhases) {
        if (t < phase.end_time_s) return phase;
    }
    return kPhases.back();
}

TEST(FusionProcessorSyntheticTest, ReportsAcceptedGnssPositionCorrectionBeforeVelocityUpdate) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.1;
    config.zupt_enable = false;
    LooseCouplingProcessor processor(config);

    GNSSTime time(2200, 100000.0);
    for (int i = 0; i < 20; ++i) {
        ImuSample sample;
        sample.time = time;
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
        processor.processImuSample(sample);
        time = time + kDt;
    }
    ASSERT_TRUE(processor.isInitialized());
    EXPECT_FALSE(processor.lastGnssPositionUpdateApplied());

    PositionSolution solution;
    solution.time = time;
    solution.status = SolutionStatus::FIXED;
    solution.num_satellites = 10;
    solution.position_ecef = geodetic2ecef(
        35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
    solution.position_covariance =
        0.01 * Eigen::Matrix3d::Identity();
    processor.processGnssSolution(solution);
    ASSERT_TRUE(processor.lastGnssPositionUpdateApplied());

    solution.position_ecef +=
        processor.ecefToLocalEnuRotation().transpose() *
        Eigen::Vector3d(1.0, 0.0, 0.0);
    processor.processGnssSolution(solution);
    EXPECT_TRUE(processor.lastGnssPositionUpdateApplied());
    EXPECT_GT(processor.lastGnssPositionCorrectionEnu().x(), 0.0);
    EXPECT_TRUE(processor.lastGnssPositionCorrectionEnu().allFinite());
}

TEST(FusionProcessorSyntheticTest, AntennaFrameOutputAppliesLeverArmToPositionVelocityAndCovariance) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.1;
    config.zupt_enable = false;
    config.nhc_enable = false;
    config.lever_arm_body = Eigen::Vector3d(0.31, 0.0, -0.55);
    LooseCouplingProcessor processor(config);

    GNSSTime time(2200, 100000.0);
    for (int i = 0; i < 20; ++i) {
        ImuSample sample;
        sample.time = time;
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
        sample.gyro_raw_radps.setZero();
        processor.processImuSample(sample);
        time = time + kDt;
    }
    ASSERT_TRUE(processor.isInitialized());

    const double lat = 35.6 * M_PI / 180.0;
    const double lon = 139.7 * M_PI / 180.0;
    PositionSolution anchor;
    anchor.time = time;
    anchor.status = SolutionStatus::FIXED;
    anchor.num_satellites = 10;
    anchor.position_ecef = geodetic2ecef(lat, lon, 50.0);
    anchor.position_covariance = Eigen::Matrix3d::Identity();
    processor.processGnssSolution(anchor);
    ASSERT_TRUE(processor.isOriginSet());

    // Leave a nonzero, known angular rate in the processor so the velocity
    // lever-arm term and its attitude Jacobian are exercised as well.
    const Eigen::Vector3d angular_rate_body(0.0, 0.0, 0.2);
    ImuSample motion;
    motion.time = time;
    motion.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
    motion.gyro_raw_radps = angular_rate_body;
    processor.processImuSample(motion);

    const PositionSolution imu_solution = processor.toPositionSolution();
    const PositionSolution antenna_solution = processor.toAntennaPositionSolution();
    const FusionState& state = processor.state();
    const Eigen::Matrix3d ecef_to_enu = processor.ecefToLocalEnuRotation();
    const Eigen::Matrix3d enu_to_ecef = ecef_to_enu.transpose();
    const Eigen::Matrix3d rotation = state.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d lever_arm = config.lever_arm_body;
    const Eigen::Vector3d corrected_angular_rate_body =
        angular_rate_body - state.nominal.gyro_bias;
    const Eigen::Vector3d lever_velocity_body = corrected_angular_rate_body.cross(lever_arm);

    const Eigen::Vector3d expected_position_ecef =
        imu_solution.position_ecef + enu_to_ecef * (rotation * lever_arm);
    const Eigen::Vector3d expected_velocity_ecef =
        imu_solution.velocity_ecef + enu_to_ecef * (rotation * lever_velocity_body);
    EXPECT_TRUE(antenna_solution.position_ecef.isApprox(expected_position_ecef, 1e-9));
    EXPECT_TRUE(antenna_solution.velocity_ecef.isApprox(expected_velocity_ecef, 1e-9))
        << "actual=" << antenna_solution.velocity_ecef.transpose()
        << " expected=" << expected_velocity_ecef.transpose()
        << " imu=" << imu_solution.velocity_ecef.transpose();
    double expected_lat = 0.0;
    double expected_lon = 0.0;
    double expected_height = 0.0;
    ecef2geodetic(expected_position_ecef, expected_lat, expected_lon, expected_height);
    EXPECT_NEAR(antenna_solution.position_geodetic.latitude, expected_lat, 1e-12);
    EXPECT_NEAR(antenna_solution.position_geodetic.longitude, expected_lon, 1e-12);
    EXPECT_NEAR(antenna_solution.position_geodetic.height, expected_height, 1e-8);
    EXPECT_TRUE(antenna_solution.has_velocity);
    EXPECT_NE(antenna_solution.position_ecef, imu_solution.position_ecef);
    EXPECT_NE(antenna_solution.velocity_ecef, imu_solution.velocity_ecef);

    Eigen::MatrixXd position_h = Eigen::MatrixXd::Zero(3, fusion_index::SIZE);
    position_h.block<3, 3>(0, fusion_index::POSITION) = Eigen::Matrix3d::Identity();
    position_h.block<3, 3>(0, fusion_index::ATTITUDE) =
        -rotation * attitude::skew(lever_arm);
    const Eigen::Matrix3d expected_position_covariance_enu =
        position_h * state.covariance * position_h.transpose();

    Eigen::MatrixXd velocity_h = Eigen::MatrixXd::Zero(3, fusion_index::SIZE);
    velocity_h.block<3, 3>(0, fusion_index::VELOCITY) = Eigen::Matrix3d::Identity();
    velocity_h.block<3, 3>(0, fusion_index::ATTITUDE) =
        -rotation * attitude::skew(lever_velocity_body);
    const Eigen::Matrix3d expected_velocity_covariance_enu =
        velocity_h * state.covariance * velocity_h.transpose();

    EXPECT_TRUE(antenna_solution.position_covariance.isApprox(
        enu_to_ecef * expected_position_covariance_enu * ecef_to_enu, 1e-12));
    EXPECT_TRUE(antenna_solution.velocity_covariance.isApprox(
        enu_to_ecef * expected_velocity_covariance_enu * ecef_to_enu, 1e-12))
        << "actual=\n" << antenna_solution.velocity_covariance
        << " expected=\n"
        << enu_to_ecef * expected_velocity_covariance_enu * ecef_to_enu;
}

TEST(FusionProcessorSyntheticTest, NhcWaitsForTheTiltAndKeepsItsInterval) {
    // Lateral velocity variance after a second of IMU samples without GNSS:
    // the NHC pins it unless the tilt gate holds the constraint back.
    const auto velocityVariance = [](bool nhc, double max_tilt_sigma_rad, double min_interval_s = 0.0) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.1;
        config.zupt_enable = false;
        config.nhc_enable = nhc;
        config.nhc_max_tilt_sigma_rad = max_tilt_sigma_rad;
        config.nhc_min_interval_s = min_interval_s;
        LooseCouplingProcessor processor(config);
        GNSSTime time(2200, 100000.0);
        for (int i = 0; i < 120; ++i) {
            ImuSample sample;
            sample.time = time;
            sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
            sample.gyro_raw_radps.setZero();
            processor.processImuSample(sample);
            time = time + kDt;
        }
        EXPECT_TRUE(processor.isInitialized());
        return processor.state().covariance.diagonal()
            .segment<3>(fusion_index::VELOCITY).eval();
    };
    const Eigen::Vector3d off = velocityVariance(false, 0.0);
    const Eigen::Vector3d ungated = velocityVariance(true, 0.0);
    EXPECT_LT(ungated.minCoeff(), 0.5 * off.minCoeff());
    EXPECT_EQ(velocityVariance(true, 1e-9), off);   // never converged: no update
    EXPECT_EQ(velocityVariance(true, 1e3), ungated);  // always converged

    EXPECT_EQ(velocityVariance(true, 0.0, kDt), ungated);  // one sample: every sample
    const Eigen::Vector3d spaced = velocityVariance(true, 0.0, 10 * kDt);
    EXPECT_GT(spaced.minCoeff(), ungated.minCoeff());
    EXPECT_LT(spaced.minCoeff(), off.minCoeff());
}

// Parked for two minutes with FLOAT positions that are all 10 m off: one error,
// not 120 independent ones.
TEST(FusionProcessorSyntheticTest, CorrelatedPositionErrorsDoNotMoveAParkedCar) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().correlated_position_errors);
    const auto parked = [](bool correlated, SolutionStatus status) {
        LooseCouplingProcessor::Config config;
        config.correlated_position_errors = correlated;
        LooseCouplingProcessor processor(config);
        const Eigen::Vector3d origin = geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
        const GNSSTime start(2200, 100000.0);
        for (int i = 0; i <= 14000; ++i) {
            const double t = i * kDt;
            ImuSample sample;
            sample.time = start + t;
            sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
            sample.gyro_raw_radps.setZero();
            processor.processImuSample(sample);
            if (i % 100 != 0 || t < 3.0) continue;
            const bool off = t > 20.0;
            PositionSolution solution;
            solution.time = sample.time;
            solution.num_satellites = 10;
            solution.status = off ? status : SolutionStatus::FIXED;
            solution.position_covariance = (off ? 9.0 : 1e-4) * Eigen::Matrix3d::Identity();
            solution.position_ecef = origin;
            if (off) {
                solution.position_ecef +=
                    processor.ecefToLocalEnuRotation().transpose() * Eigen::Vector3d(10.0, 0.0, 0.0);
            }
            solution.has_velocity = true;
            solution.velocity_ecef.setZero();
            solution.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
            processor.processGnssSolution(solution);
        }
        return (processor.toAntennaPositionSolution().position_ecef - origin).norm();
    };
    const double independent = parked(false, SolutionStatus::FLOAT);
    const double correlated = parked(true, SolutionStatus::FLOAT);
    std::cout << "parked: " << independent << " m, correlated " << correlated << " m\n";
    EXPECT_LT(correlated, 0.3 * independent);
    EXPECT_EQ(parked(false, SolutionStatus::FIXED), parked(true, SolutionStatus::FIXED));
}

// After 20 s without a position, FLOAT heights that climb by 1 m/s for ten
// seconds on a level road, then none again. The Doppler is right but reports a
// sigma of 3 m/s.
TEST(FusionProcessorSyntheticTest, VelocitySigmaFromImuKeepsAGoodDopplerInCharge) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().velocity_sigma_from_imu);
    const auto drive = [](bool from_imu, double doppler_error_mps, double doppler_sigma_mps) {
        LooseCouplingProcessor::Config config;
        config.velocity_sigma_from_imu = from_imu;
        LooseCouplingProcessor processor(config);
        const Eigen::Vector3d origin = geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
        const GNSSTime start(2200, 100000.0);
        double position = 0.0;
        double speed = 0.0;
        for (int i = 0; i <= 6000; ++i) {
            const double t = i * kDt;
            const double accel = t > 5.0 && t <= 15.0 ? 1.0 : 0.0;
            position += speed * kDt;
            speed += accel * kDt;
            ImuSample sample;
            sample.time = start + t;
            sample.accel_raw = Eigen::Vector3d(accel, 0.0, kGravity);
            sample.gyro_raw_radps.setZero();
            processor.processImuSample(sample);
            if (i % 20 != 0 || t < 3.0) continue;
            const Eigen::Matrix3d to_ecef =
                processor.isOriginSet() ? Eigen::Matrix3d(processor.ecefToLocalEnuRotation().transpose())
                                        : Eigen::Matrix3d(Eigen::Matrix3d::Identity());
            PositionSolution solution;
            solution.time = sample.time;
            solution.num_satellites = 10;
            const bool blind = (t > 20.0 && t <= 40.0) || t > 50.0;
            solution.status = blind ? SolutionStatus::SPP : t > 40.0 ? SolutionStatus::FLOAT : SolutionStatus::FIXED;
            solution.position_covariance = (blind ? 1e6 : t > 40.0 ? 1.0 : 0.01) * Eigen::Matrix3d::Identity();
            const double height = std::max(0.0, std::min(t, 50.0) - 40.0);
            solution.position_ecef = origin + to_ecef * Eigen::Vector3d(0.0, position, height);
            solution.has_velocity = true;
            const double error = (i / 20) % 2 == 0 ? doppler_error_mps : -doppler_error_mps;
            solution.velocity_ecef = to_ecef * Eigen::Vector3d(error, speed + error, error);
            solution.velocity_covariance = doppler_sigma_mps * doppler_sigma_mps * Eigen::Matrix3d::Identity();
            processor.processGnssSolution(solution);
        }
        EXPECT_TRUE(processor.isHeadingAligned());
        return std::make_pair(std::abs(processor.state().nominal.velocity_enu.z()),
                              processor.loweredVelocitySigmaCount());
    };
    const auto plain = drive(false, 0.02, 3.0);
    const auto lowered = drive(true, 0.02, 3.0);
    std::cout << "vertical velocity left: " << plain.first << " m/s, lowered sigma " << lowered.first << " m/s\n";
    EXPECT_EQ(plain.second, 0u);
    EXPECT_GT(lowered.second, 100u);
    EXPECT_GT(plain.first, 0.5);
    EXPECT_LT(lowered.first, 0.1);
    // A Doppler that scatters by more than it reports is left alone.
    EXPECT_EQ(drive(true, 1.0, 0.5), drive(false, 1.0, 0.5));
}

// A smooth drive without any GNSS velocity: the heading never latches, and the
// IMU stationarity test sees a car at constant speed as parked.
TEST(FusionProcessorSyntheticTest, PrelatchGuardKeepsTheFilterAtTheGnssPositions) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().prelatch_position_guard);
    struct Drive {
        std::vector<double> miss_m;
        double gap_error_m;
        std::size_t reanchors;
        int zupts;
    };
    const auto drive = [](bool guard) {
        LooseCouplingProcessor::Config config;
        config.consider_attitude_and_biases_before_heading_latch = true;
        config.max_position_update_nis_per_observation = 500.0;
        config.prelatch_position_guard = guard;
        LooseCouplingProcessor processor(config);
        const Eigen::Vector3d origin = geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
        const GNSSTime start(2200, 100000.0);
        double position = 0.0;
        double speed = 0.0;
        Drive result{};
        for (int i = 0; i <= 10800; ++i) {
            const double t = i * kDt;
            // From 80 s a gap of 20 s with an accelerometer error, as from a wrong tilt.
            const bool blind = t > 80.0 && t < 100.0;
            const double accel = t > 5.0 && t <= 15.0 ? 1.0 : 0.0;
            position += speed * kDt;
            speed += accel * kDt;
            ImuSample sample;
            sample.time = start + t;
            sample.accel_raw = Eigen::Vector3d(accel, blind ? 0.5 : 0.0, kGravity);
            sample.gyro_raw_radps.setZero();
            processor.processImuSample(sample);
            if (i % 100 != 0 || t < 3.0) continue;
            if (blind) {
                const Eigen::Vector3d truth =
                    origin + processor.ecefToLocalEnuRotation().transpose() * Eigen::Vector3d(0.0, position, 0.0);
                result.gap_error_m = (processor.toAntennaPositionSolution().position_ecef - truth).norm();
                continue;
            }
            PositionSolution solution;
            solution.time = sample.time;
            solution.num_satellites = 10;
            // Three coarse positions 300 m off at 60 s; at 70 s two that jump on, then a gap.
            if (t >= 72.0 && t < 76.0) continue;
            const bool coarse = (t >= 60.0 && t < 63.0) || (t >= 70.0 && t < 72.0);
            const double jump = !coarse ? 0.0 : t < 70.0 ? 300.0 : t < 71.0 ? 300.0 : 700.0;
            solution.status = coarse ? SolutionStatus::SPP : SolutionStatus::FIXED;
            solution.position_covariance = (coarse ? 25.0 : 1e-4) * Eigen::Matrix3d::Identity();
            const Eigen::Matrix3d to_ecef =
                processor.isOriginSet() ? Eigen::Matrix3d(processor.ecefToLocalEnuRotation().transpose())
                                        : Eigen::Matrix3d(Eigen::Matrix3d::Identity());
            // North, while the unobserved yaw of the filter starts at another heading.
            solution.position_ecef = origin + to_ecef * Eigen::Vector3d(0.0, position + jump, 0.0);
            processor.processGnssSolution(solution);
            result.miss_m.push_back(
                (processor.toAntennaPositionSolution().position_ecef - solution.position_ecef).norm());
        }
        EXPECT_FALSE(processor.isHeadingAligned());
        result.reanchors = processor.prelatchReanchorCount();
        result.zupts = static_cast<int>(processor.zuptUpdateCount());
        return result;
    };
    const Drive plain = drive(false);
    const Drive guarded = drive(true);
    EXPECT_EQ(plain.reanchors, 0u);
    EXPECT_LT(guarded.zupts, plain.zupts / 2);
    // Cruise at 10 m/s from 15 s on; the first solution is at 3 s.
    EXPECT_GT(plain.miss_m[50], 3.0);
    for (std::size_t i = 25; i < 57; ++i) EXPECT_LT(guarded.miss_m[i], 1.0) << i;
    // Back on track three solutions after the coarse ones.
    EXPECT_GT(guarded.reanchors, 0u);
    for (std::size_t i = 63; i < 67; ++i) EXPECT_LT(guarded.miss_m[i], 1.0) << i;
    // The first solution after the gap (76 s) is taken at once, and the jumps left no velocity.
    EXPECT_GT(plain.gap_error_m, 50.0);
    EXPECT_LT(guarded.gap_error_m, 5.0);
    for (std::size_t i = 69; i < guarded.miss_m.size(); ++i) EXPECT_LT(guarded.miss_m[i], 1.0) << i;
}

TEST(FusionProcessorSyntheticTest, PrelatchGuardKeepsRollAndPitch) {
    // Ten minutes without a stop or a Doppler velocity: accelerating, braking and
    // turning left and right, with 0.02 deg/s gyro bias that appears after the start.
    const auto worst_tilt_deg = [](bool guard) {
        LooseCouplingProcessor::Config config;
        config.consider_attitude_and_biases_before_heading_latch = true;
        config.max_position_update_nis_per_observation = 500.0;
        config.prelatch_position_guard = guard;
        LooseCouplingProcessor processor(config);
        const Eigen::Vector3d origin = geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
        const GNSSTime start(2200, 100000.0);
        const Eigen::Vector3d gyro_bias = Eigen::Vector3d(0.02, -0.02, 0.0) * M_PI / 180.0;
        double east = 0.0, north = 0.0, heading = 0.7, speed = 0.0, worst = 0.0;
        for (int i = 0; i <= 60000; ++i) {
            const double t = i * kDt;
            const bool moving = t > 5.0;
            const double accel = !moving ? 0.0 : t <= 15.0 ? 1.0 : 0.5 * std::sin(t / 7.0);
            const double yaw_rate = t > 20.0 ? 0.1 * std::sin(t / 25.0) : 0.0;  // left positive
            ImuSample sample;
            sample.time = start + t;
            sample.accel_raw = Eigen::Vector3d(accel, speed * yaw_rate, kGravity);
            // Road vibration, so that the car does not look stationary.
            if (moving) sample.accel_raw.z() += i % 2 == 0 ? 0.5 : -0.5;
            sample.gyro_raw_radps = Eigen::Vector3d(0.0, 0.0, yaw_rate);
            if (moving) sample.gyro_raw_radps += gyro_bias;
            processor.processImuSample(sample);
            speed += accel * kDt;
            heading -= yaw_rate * kDt;
            east += speed * std::sin(heading) * kDt;
            north += speed * std::cos(heading) * kDt;
            if (i % 100 != 0 || t < 3.0) continue;
            PositionSolution solution;
            solution.time = sample.time;
            solution.num_satellites = 10;
            solution.status = SolutionStatus::FIXED;
            solution.position_covariance = 1e-4 * Eigen::Matrix3d::Identity();
            const Eigen::Matrix3d to_ecef =
                processor.isOriginSet() ? Eigen::Matrix3d(processor.ecefToLocalEnuRotation().transpose())
                                        : Eigen::Matrix3d(Eigen::Matrix3d::Identity());
            solution.position_ecef = origin + to_ecef * Eigen::Vector3d(east, north, 0.0);
            processor.processGnssSolution(solution);
            const Eigen::Vector3d up =
                processor.state().nominal.attitude_body_to_enu.conjugate() * Eigen::Vector3d::UnitZ();
            worst = std::max(worst, std::acos(std::min(1.0, up.z())) * 180.0 / M_PI);
        }
        EXPECT_FALSE(processor.isHeadingAligned());
        return worst;
    };
    EXPECT_GT(worst_tilt_deg(false), 4.0);
    EXPECT_LT(worst_tilt_deg(true), 1.5);
}

TEST(FusionProcessorSyntheticTest, HeadingFromPositionsWithoutDoppler) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().heading_from_positions);
    struct Result {
        std::size_t latches;
        double latch_time;
        double worst_heading_deg;
        double worst_tilt_deg;
    };
    // Pulls away at 5 s into turns, with position jumps of `jump_m` every other second.
    // `wrong_fix`: the positions drift at 25 m/s from 60 to 65 s, then stay coarse.
    // `gap_after_miss`: soon after the latch, at 21 s, a coarse position is 20 m to the side; the next comes at 31 s.
    // `wander`: from 40 to 80 s FLOAT positions come at 10 Hz, every 8 s they jump by 4 m to the east and up and come back over 4 s.
    const auto drive = [](bool enable, double jump_m, bool wrong_fix = false, bool gap_after_miss = false,
                          bool wander = false) {
        LooseCouplingProcessor::Config config;
        config.consider_attitude_and_biases_before_heading_latch = true;
        config.max_position_update_nis_per_observation = 500.0;
        config.heading_latch_direction_check = true;
        config.prelatch_position_guard = true;
        config.heading_from_positions = enable;
        config.position_consider_attitude_above_nis_per_observation = 9.0;
        config.nhc_enable = gap_after_miss;
        config.nhc_require_heading_alignment = true;
        config.nhc_sigma_vertical_mps = 100.0;
        config.nhc_min_interval_s = 0.1;
        config.lever_arm_body = Eigen::Vector3d(-1.0, 0.5, 1.0);
        LooseCouplingProcessor processor(config);
        const Eigen::Vector3d origin = geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
        const GNSSTime start(2200, 100000.0);
        double east = 0.0, north = 0.0, heading = 2.5, speed = 0.0;
        Result result{0, 0.0, 0.0, 0.0};
        for (int i = 0; i <= 12000; ++i) {
            const double t = i * kDt;
            const bool moving = t > 5.0;
            const double accel = !moving ? 0.0 : t <= 15.0 ? 1.0 : 0.5 * std::sin(t / 7.0);
            const double yaw_rate = t > 8.0 ? 0.15 * std::sin(t / 5.0) : 0.0;  // left positive
            ImuSample sample;
            sample.time = start + t;
            sample.accel_raw = Eigen::Vector3d(accel, speed * yaw_rate, kGravity);
            if (moving) sample.accel_raw.z() += i % 2 == 0 ? 0.5 : -0.5;
            sample.gyro_raw_radps = Eigen::Vector3d(0.0, 0.0, yaw_rate);
            processor.processImuSample(sample);
            speed += accel * kDt;
            heading -= yaw_rate * kDt;
            east += speed * std::sin(heading) * kDt;
            north += speed * std::cos(heading) * kDt;
            const bool wandering = wander && t > 40.0 && t < 80.0;
            if (i % (wandering ? 10 : 100) != 0 || t < 3.0) continue;
            PositionSolution solution;
            solution.time = sample.time;
            solution.num_satellites = 10;
            solution.status = SolutionStatus::FLOAT;
            solution.position_covariance = 1e-2 * Eigen::Matrix3d::Identity();
            const Eigen::Matrix3d to_ecef =
                processor.isOriginSet() ? Eigen::Matrix3d(processor.ecefToLocalEnuRotation().transpose())
                                        : Eigen::Matrix3d(Eigen::Matrix3d::Identity());
            const double jump = moving && i % 200 == 0 ? jump_m : 0.0;
            const double drift = wrong_fix && t > 60.0 && t <= 65.0 ? 25.0 * (t - 60.0) : 0.0;
            if (wrong_fix && t > 65.0) {
                solution.status = SolutionStatus::SPP;
                solution.position_covariance = 25.0 * Eigen::Matrix3d::Identity();
            }
            if (gap_after_miss && t > 21.5 && t < 30.5) continue;
            const double miss = gap_after_miss && t > 20.5 && t < 21.5 ? 20.0 : 0.0;
            if (miss > 0.0) {
                solution.status = SolutionStatus::SPP;
                solution.position_covariance = Eigen::Matrix3d::Identity();
            }
            const Eigen::Vector3d lever_enu(-std::sin(heading) - 0.5 * std::cos(heading),
                                            -std::cos(heading) + 0.5 * std::sin(heading), 1.0);
            const double off = wandering ? std::max(0.0, 4.0 - std::fmod(t - 36.0, 8.0)) : 0.0;
            solution.position_ecef =
                origin + to_ecef * (Eigen::Vector3d(east + jump - drift + miss * std::cos(heading) + off,
                                                    north - miss * std::sin(heading), off) + lever_enu);
            processor.processGnssSolution(solution);
            if (!processor.isHeadingAligned()) continue;
            if (result.latch_time == 0.0) result.latch_time = t;
            const Eigen::Vector3d forward =
                processor.state().nominal.attitude_body_to_enu * Eigen::Vector3d::UnitX();
            const Eigen::Vector3d up =
                processor.state().nominal.attitude_body_to_enu * Eigen::Vector3d::UnitZ();
            result.worst_tilt_deg = std::max(result.worst_tilt_deg, std::acos(std::min(1.0, up.z())) * 180.0 / M_PI);
            const double error = std::remainder(std::atan2(forward.x(), forward.y()) - heading, 2.0 * M_PI);
            result.worst_heading_deg = std::max(result.worst_heading_deg, std::abs(error) * 180.0 / M_PI);
        }
        result.latches = processor.positionHeadingLatchCount();
        return result;
    };
    EXPECT_EQ(drive(false, 0.0).latches, 0u);
    const Result clean = drive(true, 0.0);
    EXPECT_EQ(clean.latches, 1u);
    // 3 m/s at 8 s, then ten intervals.
    EXPECT_GE(clean.latch_time, 16.0);
    EXPECT_LE(clean.latch_time, 20.0);
    EXPECT_LT(clean.worst_heading_deg, 2.0);
    // The turn at the latch moves the antenna; that is no velocity error.
    EXPECT_LT(clean.worst_tilt_deg, 1.0);
    // Positions that disagree give no heading.
    EXPECT_EQ(drive(true, 4.0).latches, 0u);
    // Wrong positions that drift smoothly do not tilt the attitude.
    const Result drifted = drive(true, 0.0, true);
    EXPECT_LT(drifted.worst_tilt_deg, 1.0);
    EXPECT_LT(drifted.worst_heading_deg, 2.0);
    // Nor does the lateral constraint turn the heading to the velocity that a wrong position left behind.
    const Result missed = drive(true, 0.0, false, true);
    EXPECT_EQ(missed.latches, 1u);
    EXPECT_LT(missed.worst_heading_deg, 3.0);
    EXPECT_LT(missed.worst_tilt_deg, 2.0);
    // Positions metres off at a reported 0.1 m, ten a second, are not taken for a tilt.
    const Result wandered = drive(true, 0.0, false, false, true);
    EXPECT_LT(wandered.worst_tilt_deg, 0.5);
    EXPECT_LT(wandered.worst_heading_deg, 2.0);
}

TEST(FusionProcessorSyntheticTest, NhcFindsTheYawMountingAngle) {
    // Vehicle driving east, speeding up and braking, with the IMU turned 3 deg
    // clockwise: its heading is 93 deg.
    constexpr double kMount = 3.0 * M_PI / 180.0;
    const auto drive = [](bool estimate) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.5;
        config.lever_arm_body.setZero();
        config.nhc_enable = true;
        config.nhc_require_heading_alignment = true;
        config.nhc_min_interval_s = 0.1;
        config.nhc_estimate_mounting_yaw = estimate;
        LooseCouplingProcessor processor(config);
        double speed = 0.0, east = 0.0;
        for (int i = 1; i <= 30000; ++i) {
            const double t = i * kDt;
            const double accel = t <= 3.0 ? 0.0 : t <= 13.0 ? 1.0 : std::sin(0.5 * (t - 13.0));
            ImuSample sample;
            sample.time = GNSSTime(2200, 100000.0 + t);
            sample.accel_raw = Eigen::Vector3d(accel * std::cos(kMount), accel * std::sin(kMount), kGravity);
            processor.processImuSample(sample);
            speed += accel * kDt;
            east += speed * kDt;
            if (i % 20 != 0 || !processor.isInitialized()) continue;
            PositionSolution fix;
            fix.time = sample.time;
            fix.status = SolutionStatus::SPP;
            fix.num_satellites = 8;
            fix.position_ecef = Eigen::Vector3d(6378137.0, east, 0.0);
            fix.position_covariance = Eigen::Matrix3d::Identity();
            fix.has_velocity = true;
            fix.velocity_ecef = Eigen::Vector3d(0.0, speed, 0.0);
            fix.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
            processor.processGnssSolution(fix);
        }
        EXPECT_TRUE(processor.isHeadingAligned());
        const Eigen::Vector3d x = processor.state().nominal.attitude_body_to_enu * Eigen::Vector3d::UnitX();
        return std::array<double, 3>{std::atan2(x.x(), x.y()) * 180.0 / M_PI,
                                     processor.mountingYawRad() * 180.0 / M_PI,
                                     processor.mountingYawSigmaRad() * 180.0 / M_PI};
    };
    const auto off = drive(false);
    const auto on = drive(true);
    EXPECT_LT(off[0], 92.0);  // pulled towards the course
    EXPECT_EQ(off[1], 0.0);
    EXPECT_NEAR(on[1], 3.0, 0.3);
    EXPECT_NEAR(on[0], 93.0, 0.3);
    EXPECT_LT(on[2], 1.0);
}

TEST(FusionProcessorSyntheticTest, SigmaScalesGrowWithLastingGnssErrorsOnly) {
    // Straight drive with an accelerating and braking speed; the GNSS velocity
    // error across the track is white, or is kept for 5 s at a time.
    struct Result { double scale; double tilt; Eigen::Matrix<double, 15, 15> covariance; double yaw_x; };
    const auto drive = [](bool yaw, bool tilt, int epochs_per_error) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.5;
        config.lever_arm_body.setZero();
        config.yaw_sigma_scale_enable = yaw;
        config.tilt_sigma_scale_enable = tilt;
        LooseCouplingProcessor processor(config);
        EXPECT_EQ(processor.yawSigmaScale(), 1.0);
        std::mt19937 generator(7);
        std::normal_distribution<double> noise(0.0, 0.1);
        double speed = 0.0, east = 0.0, error = 0.0;
        int epoch = 0;
        for (int i = 1; i <= 60000; ++i) {
            const double t = i * kDt;
            const double accel = t <= 3.0 ? 0.0 : t <= 13.0 ? 1.0 : std::sin(0.5 * (t - 13.0));
            ImuSample sample;
            sample.time = GNSSTime(2200, 100000.0 + t);
            sample.accel_raw = Eigen::Vector3d(accel, 0.0, kGravity);
            processor.processImuSample(sample);
            speed += accel * kDt;
            east += speed * kDt;
            if (i % 20 != 0 || !processor.isInitialized()) continue;
            if (epoch++ % epochs_per_error == 0) error = noise(generator);
            PositionSolution fix;
            fix.time = sample.time;
            fix.status = SolutionStatus::SPP;
            fix.num_satellites = 8;
            fix.position_ecef = Eigen::Vector3d(6378137.0, east, 0.0);
            fix.position_covariance = Eigen::Matrix3d::Identity();
            fix.has_velocity = true;
            fix.velocity_ecef = Eigen::Vector3d(0.0, speed, error);
            fix.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
            processor.processGnssSolution(fix);
        }
        EXPECT_TRUE(processor.isHeadingAligned());
        return Result{processor.yawSigmaScale(), processor.tiltSigmaScale(), processor.state().covariance,
                      processor.state().nominal.attitude_body_to_enu.z()};
    };
    const Result off = drive(false, false, 25);
    const Result white = drive(true, true, 1);
    const Result lasting = drive(true, true, 25);
    EXPECT_EQ(off.scale, 1.0);
    EXPECT_EQ(off.tilt, 1.0);
    EXPECT_LT(white.scale, 1.5);
    EXPECT_LT(white.tilt, 1.5);
    EXPECT_GT(lasting.scale, 2.0);
    EXPECT_GT(lasting.tilt, 2.0);
    const Result yaw_only = drive(true, false, 25);  // the two options do not touch each other
    EXPECT_EQ(yaw_only.scale, lasting.scale);
    EXPECT_EQ(yaw_only.tilt, 1.0);
    const Result tilt_only = drive(false, true, 25);
    EXPECT_EQ(tilt_only.scale, 1.0);
    EXPECT_EQ(tilt_only.tilt, lasting.tilt);
    EXPECT_EQ(off.covariance, lasting.covariance);  // observes only
    EXPECT_EQ(off.yaw_x, lasting.yaw_x);
}

TEST(FusionProcessorSyntheticTest, MountingPitchFromTheDirectionOfTravel) {
    // An IMU whose nose points up by a constant angle in a car on a 3 deg climb, speeding up and braking.
    struct Result { double pitch_deg; double sigma_deg; Eigen::Matrix<double, 15, 15> covariance; double x; };
    const auto drive = [](bool enable, double nose_up_deg, double seconds) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.5;
        config.lever_arm_body.setZero();
        config.mounting_pitch_enable = enable;
        LooseCouplingProcessor processor(config);
        const double slope = 3.0 * M_PI / 180.0, pitch = slope + nose_up_deg * M_PI / 180.0;
        double speed = 0.0, along = 0.0;
        for (int i = 1; i * kDt <= seconds; ++i) {
            const double t = i * kDt;
            const double accel = t <= 3.0 ? 0.0 : t <= 13.0 ? 1.0 : std::sin(0.5 * (t - 13.0));
            const double forward = accel * std::cos(slope), up = accel * std::sin(slope) + kGravity;
            ImuSample sample;
            sample.time = GNSSTime(2200, 100000.0 + t);
            sample.accel_raw = Eigen::Vector3d(forward * std::cos(pitch) + up * std::sin(pitch), 0.0,
                                               up * std::cos(pitch) - forward * std::sin(pitch));
            processor.processImuSample(sample);
            speed += accel * kDt;
            along += speed * kDt;
            if (i % 20 != 0 || !processor.isInitialized()) continue;
            PositionSolution fix;  // at the equator: x up, y east
            fix.time = sample.time;
            fix.status = SolutionStatus::FIXED;
            fix.num_satellites = 8;
            fix.position_ecef = Eigen::Vector3d(6378137.0 + along * std::sin(slope), along * std::cos(slope), 0.0);
            fix.position_covariance = 1e-4 * Eigen::Matrix3d::Identity();
            fix.has_velocity = true;
            fix.velocity_ecef = Eigen::Vector3d(speed * std::sin(slope), speed * std::cos(slope), 0.0);
            fix.velocity_covariance = 1e-3 * Eigen::Matrix3d::Identity();
            processor.processGnssSolution(fix);
        }
        return Result{processor.mountingPitch().angleRad() * 180.0 / M_PI,
                      processor.mountingPitch().sigmaRad() * 180.0 / M_PI, processor.state().covariance,
                      processor.state().nominal.attitude_body_to_enu.x()};
    };
    const Result up = drive(true, 2.0, 200.0);
    EXPECT_NEAR(up.pitch_deg, 2.0, 0.1);
    EXPECT_LT(up.sigma_deg, 0.2);
    EXPECT_NEAR(drive(true, -1.0, 200.0).pitch_deg, -1.0, 0.1);
    const Result parked = drive(true, 2.0, 3.0);  // nothing seen yet
    EXPECT_EQ(parked.pitch_deg, 0.0);
    EXPECT_NEAR(parked.sigma_deg, 3.0, 1e-9);
    const Result off = drive(false, 2.0, 200.0);
    EXPECT_EQ(off.pitch_deg, 0.0);
    EXPECT_EQ(off.covariance, up.covariance);  // observes only
    EXPECT_EQ(off.x, up.x);
}

TEST(FusionProcessorSyntheticTest, OutageVerticalConstraintHoldsTheHeight) {
    // An IMU whose nose points up by 2 deg on a level road; GNSS ends after 200 s, and from then on the
    // vertical accelerometer reads 0.02 m/s^2 too much. Returns height error, pitch and mounting pitch.
    struct Result { double height, along, pitch_deg, mounting_deg; Eigen::Matrix<double, 15, 15> covariance; };
    const auto drive = [](bool vertical, bool mounting_yaw, double seconds) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.5;
        config.lever_arm_body.setZero();
        config.nhc_enable = true;
        config.nhc_require_heading_alignment = true;
        config.nhc_estimate_mounting_yaw = mounting_yaw;
        config.nhc_sigma_vertical_mps = 100.0;
        config.nhc_min_interval_s = 0.1;
        config.mounting_pitch_enable = true;
        config.nhc_vertical_in_outage = vertical;
        LooseCouplingProcessor processor(config);
        const double pitch = 2.0 * M_PI / 180.0;
        double speed = 0.0, along = 0.0;
        for (int i = 1; i * kDt <= seconds; ++i) {
            const double t = i * kDt;
            const double accel = t <= 3.0 ? 0.0 : t <= 13.0 ? 1.0 : std::sin(0.5 * (t - 13.0));
            ImuSample sample;
            sample.time = GNSSTime(2200, 100000.0 + t);
            sample.accel_raw = Eigen::Vector3d(accel * std::cos(pitch) + kGravity * std::sin(pitch), 0.0,
                                               kGravity * std::cos(pitch) - accel * std::sin(pitch) +
                                                   (t > 200.0 ? 0.02 : 0.0));
            processor.processImuSample(sample);
            speed += accel * kDt;
            along += speed * kDt;
            if (i % 20 != 0 || t > 200.0 || !processor.isInitialized()) continue;
            PositionSolution fix;  // at the equator: x up, y east
            fix.time = sample.time;
            fix.status = SolutionStatus::FIXED;
            fix.num_satellites = 8;
            fix.position_ecef = Eigen::Vector3d(6378137.0, along, 0.0);
            fix.position_covariance = 1e-4 * Eigen::Matrix3d::Identity();
            fix.has_velocity = true;
            fix.velocity_ecef = Eigen::Vector3d(0.0, speed, 0.0);
            fix.velocity_covariance = 1e-3 * Eigen::Matrix3d::Identity();
            processor.processGnssSolution(fix);
        }
        const Eigen::Vector3d forward =
            processor.state().nominal.attitude_body_to_enu * Eigen::Vector3d::UnitX();
        return Result{processor.state().nominal.position_enu.z(), processor.state().nominal.position_enu.head<2>().norm(),
                      std::asin(forward.z()) * 180.0 / M_PI,
                      processor.mountingPitch().angleRad() * 180.0 / M_PI, processor.state().covariance};
    };
    for (const bool mounting_yaw : {false, true}) {
        const Result off = drive(false, mounting_yaw, 260.0), on = drive(true, mounting_yaw, 260.0);
        EXPECT_GT(std::abs(off.height), 20.0);
        EXPECT_LT(std::abs(on.height), 0.3 * std::abs(off.height));
        EXPECT_NEAR(on.pitch_deg, off.pitch_deg, 0.01);  // only the height and its rate are corrected
        EXPECT_NEAR(on.along, off.along, 0.01 * std::abs(off.along));
        // Nothing changes while GNSS is there, and the angle is not learnt from the filter alone.
        const Result before = drive(true, mounting_yaw, 200.0);
        EXPECT_EQ(before.covariance, drive(false, mounting_yaw, 200.0).covariance);
        EXPECT_NEAR(on.mounting_deg, before.mounting_deg, 0.01);
    }
}

TEST(FusionProcessorSyntheticTest, HeadingHoldAtRestIgnoresTheGyroOnlyWhileParked) {
    // Drives along body +X for 10 s, turns with 0.1 rad/s in its last 2 s,
    // stops, then stands for 30 s with a gyro reading of `parked_rate_dps`.
    struct Course {
        double latched, stopped, parked, yaw_variance_growth, bias_dps;
    };
    // `swing_dps` is added to it as a sine of 8 s, `parked_doppler` to the GNSS velocity.
    const auto drive = [](bool hold, double parked_rate_dps, bool steady = false, double parked_doppler = 0.0,
                          double swing_dps = 0.0) {
        LooseCouplingProcessor::Config config;
        config.heading_hold_steady_rate = steady;
        config.align_static_window_s = 0.5;
        config.lever_arm_body.setZero();
        config.heading_hold_at_rest = hold;
        LooseCouplingProcessor processor(config);
        const auto course = [&processor] {
            const Eigen::Vector3d x = processor.state().nominal.attitude_body_to_enu * Eigen::Vector3d::UnitX();
            return std::atan2(x.x(), x.y()) * 180.0 / M_PI;
        };
        const auto yawVariance = [&processor] {
            constexpr int kYaw = fusion_index::ATTITUDE + 2;
            return processor.state().covariance(kYaw, kYaw);
        };
        Course result{};
        double speed = 0.0, heading = 0.0, stopped_variance = 0.0;  // heading: from east, counter-clockwise
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        for (int i = 1; i <= 4300; ++i) {
            const double t = i * kDt;
            const double accel = t <= 3.0 ? 0.0 : t <= 8.0 ? 1.0 : t <= 13.0 ? -1.0 : 0.0;
            const double rate = t > 11.0 && t <= 13.0 ? 0.1 : 0.0;
            ImuSample sample;
            sample.time = GNSSTime(2200, 100000.0 + t);
            sample.accel_raw = Eigen::Vector3d(accel, speed * rate, kGravity);
            sample.gyro_raw_radps = Eigen::Vector3d(0.0, 0.0, rate + (t > 13.0 ? (parked_rate_dps + swing_dps * std::sin(t * M_PI / 4.0)) *
                                                              M_PI / 180.0 : 0.0));
            processor.processImuSample(sample);
            speed = std::max(0.0, speed + accel * kDt);
            heading += rate * kDt;
            const Eigen::Vector3d velocity = speed * Eigen::Vector3d(std::cos(heading), std::sin(heading), 0.0);
            position += velocity * kDt;
            if (i % 10 == 0 && processor.isInitialized()) {
                PositionSolution fix;
                fix.time = sample.time;
                fix.status = SolutionStatus::SPP;
                fix.num_satellites = 8;
                // ENU -> ECEF at lat 0, lon 0: east = y, north = z, up = x.
                fix.position_ecef = Eigen::Vector3d(6378137.0, position.x(), position.y());
                fix.position_covariance = Eigen::Matrix3d::Identity();
                fix.has_velocity = true;
                fix.velocity_ecef = Eigen::Vector3d(0.0, velocity.x() + (t > 13.0 ? parked_doppler : 0.0), velocity.y());
                fix.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
                processor.processGnssSolution(fix);
            }
            if (i == 1100) result.latched = course();
            if (i == 1350) {
                result.stopped = course();
                stopped_variance = yawVariance();
            }
        }
        EXPECT_TRUE(processor.isHeadingAligned());
        result.parked = course();
        result.yaw_variance_growth = yawVariance() - stopped_variance;
        result.bias_dps = processor.state().nominal.gyro_bias.z() * 180.0 / M_PI;
        return result;
    };
    const Course off = drive(false, 0.04);
    const Course on = drive(true, 0.04);  // a bias that appeared at the stop
    EXPECT_NEAR(on.stopped - on.latched, -0.2 * 180.0 / M_PI, 1.0);  // the turn is followed
    EXPECT_GT(std::abs(off.parked - off.stopped), 0.1);              // drifts with the gyro
    EXPECT_NEAR(on.parked, on.stopped, 1e-3);                        // held
    EXPECT_GT(on.yaw_variance_growth, 0.0);                          // and nothing claimed for it
    EXPECT_NEAR(on.bias_dps, 0.04, 0.01);                            // but the bias is learned

    // 0.5 deg/s passes the ZUPT test but is a creeping turn: neither held nor
    // taken for a bias.
    const Course creeping_off = drive(false, 0.5);
    const Course creeping_on = drive(true, 0.5);
    EXPECT_GT(std::abs(creeping_off.parked - creeping_off.stopped), 5.0);
    EXPECT_NEAR(creeping_on.parked, creeping_off.parked, 0.5);
    EXPECT_NEAR(creeping_on.bias_dps, creeping_off.bias_dps, 0.02);

    // heading_hold_steady_rate: a constant rate is a bias however large, even if the
    // Doppler velocity at the stop fails the ZUPT speed gate. It takes 5 s to know.
    const Course biased_on = drive(true, 0.3, false, 1.0);
    const Course biased_steady = drive(true, 0.3, true, 1.0);
    EXPECT_GT(std::abs(biased_on.parked - biased_on.stopped), 3.0);
    EXPECT_LT(std::abs(biased_steady.parked - biased_steady.stopped), 2.0);
    EXPECT_NEAR(biased_steady.bias_dps, 0.3, 0.02);
    // A rate that changes is a turn.
    const Course turning_on = drive(true, 0.5, false, 0.0, 0.2);
    const Course turning_steady = drive(true, 0.5, true, 0.0, 0.2);
    EXPECT_NEAR(turning_steady.parked, turning_on.parked, 0.5);
    // Above 3 m/s the vehicle is not at rest.
    const Course moving = drive(true, 0.3, true, 4.0);
    EXPECT_GT(std::abs(moving.bias_dps - 0.3), 0.05);
}

TEST(FusionProcessorSyntheticTest, GrossPositionInnovationLeavesAttitudeAndBiases) {
    // Drives east, then takes one position that claims 0.1 m and is off sideways.
    const auto stateAfter = [](double offset_m, double consider_above_nis) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.1;
        config.zupt_enable = false;
        config.position_consider_attitude_above_nis_per_observation = consider_above_nis;
        LooseCouplingProcessor processor(config);
        GNSSTime time(2200, 100000.0);
        PositionSolution solution;
        solution.status = SolutionStatus::FLOAT;
        solution.num_satellites = 10;
        solution.position_ecef = geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
        solution.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
        const Eigen::Vector3d start = solution.position_ecef;
        double distance = 0.0;
        double speed = 0.0;
        for (int i = 0; i < 1000; ++i) {
            const double accel = i >= 100 ? 1.0 : 0.0;
            ImuSample sample;
            sample.time = time;
            sample.accel_raw = Eigen::Vector3d(accel, 0.0, kGravity);
            sample.gyro_raw_radps.setZero();
            processor.processImuSample(sample);
            speed += accel * kDt;
            distance += speed * kDt;
            time = time + kDt;
            if (i % 100 == 99) {
                Eigen::Vector3d offset(distance, i == 999 ? offset_m : 0.0, 0.0);
                solution.time = time;
                solution.position_ecef = start;
                if (processor.isOriginSet()) {
                    solution.position_ecef +=
                        processor.ecefToLocalEnuRotation().transpose() * offset;
                }
                processor.processGnssSolution(solution);
            }
        }
        return processor.state().nominal;
    };
    const auto good = stateAfter(0.0, 9.0);
    const auto plain = stateAfter(40.0, 0.0);
    const auto held = stateAfter(40.0, 9.0);
    // The plain update turns the vehicle; the held one moves the position only.
    EXPECT_GT(plain.attitude_body_to_enu.angularDistance(good.attitude_body_to_enu), 0.05);
    EXPECT_LT(held.attitude_body_to_enu.angularDistance(good.attitude_body_to_enu), 0.01);
    EXPECT_GT(held.position_enu.y() - good.position_enu.y(), 1.0);
    // A consistent position is untouched by the setting.
    EXPECT_TRUE(stateAfter(0.0, 0.0).position_enu == good.position_enu);
}

TEST(FusionProcessorSyntheticTest, FixedPositionGateReanchorsPositionOnly) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.1;
    config.zupt_enable = false;
    config.nhc_enable = false;
    config.lever_arm_body = Eigen::Vector3d(0.31, 0.0, -0.55);
    config.max_position_update_nis_per_observation = 0.1;
    config.max_velocity_update_nis_per_observation = 0.1;
    config.max_consecutive_gate_rejections = 2;
    config.position_updates_require_fixed = true;
    LooseCouplingProcessor processor(config);

    GNSSTime time(2200, 100000.0);
    for (int i = 0; i < 20; ++i) {
        ImuSample sample;
        sample.time = time;
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
        sample.gyro_raw_radps.setZero();
        processor.processImuSample(sample);
        time = time + kDt;
    }
    ASSERT_TRUE(processor.isInitialized());

    const Eigen::Vector3d origin_ecef =
        geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
    PositionSolution anchor;
    anchor.time = time;
    anchor.status = SolutionStatus::FIXED;
    anchor.num_satellites = 10;
    anchor.position_ecef = origin_ecef;
    // Give the first anchor enough measurement covariance to absorb the
    // initial lever-arm offset without tripping the intentionally strict
    // regression gate below.
    anchor.position_covariance = 100.0 * Eigen::Matrix3d::Identity();
    processor.processGnssSolution(anchor);
    ASSERT_TRUE(processor.isOriginSet());

    const FusionState before_rejections = processor.state();
    const Eigen::Matrix3d ecef_to_enu = processor.ecefToLocalEnuRotation();
    const Eigen::Matrix3d enu_to_ecef = ecef_to_enu.transpose();
    const Eigen::Matrix3d rotation =
        before_rejections.nominal.attitude_body_to_enu.toRotationMatrix();
    // The default library re-anchor bound is intentionally unbounded. A
    // returning, accurate FIX can be more than the old 20 m arbitrary cap
    // away after a long outage; the FIX patience gate is the trust condition.
    const Eigen::Vector3d desired_antenna_position_enu =
        before_rejections.nominal.position_enu +
        rotation * config.lever_arm_body + Eigen::Vector3d(25.0, -2.0, 1.0);

    PositionSolution fixed_outlier = anchor;
    fixed_outlier.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
    fixed_outlier.position_ecef =
        origin_ecef + enu_to_ecef * desired_antenna_position_enu;
    fixed_outlier.time = time + kDt;

    // The first gate rejection only arms the patience counter. It must not
    // change the nominal state or the position correction telemetry.
    processor.processGnssSolution(fixed_outlier);
    EXPECT_FALSE(processor.lastGnssPositionUpdateApplied());
    EXPECT_FALSE(processor.lastGnssPositionReanchored());
    EXPECT_TRUE(processor.state().nominal.position_enu.isApprox(
        before_rejections.nominal.position_enu, 1e-12));

    // The second rejection reaches the configured patience and invokes the
    // fixed-position-only re-anchor. No ungated EKF gain is used here.
    const Eigen::Vector3d velocity_before = processor.state().nominal.velocity_enu;
    const Eigen::Quaterniond attitude_before =
        processor.state().nominal.attitude_body_to_enu;
    const Eigen::Vector3d accel_bias_before = processor.state().nominal.accel_bias;
    const Eigen::Vector3d gyro_bias_before = processor.state().nominal.gyro_bias;
    const Eigen::Matrix3d attitude_covariance =
        before_rejections.covariance.block<3, 3>(fusion_index::ATTITUDE,
                                                 fusion_index::ATTITUDE);
    const Eigen::Matrix3d position_attitude_jacobian =
        -rotation * attitude::skew(config.lever_arm_body);
    const Eigen::Matrix3d expected_position_covariance =
        0.01 * Eigen::Matrix3d::Identity() +
        position_attitude_jacobian * attitude_covariance *
            position_attitude_jacobian.transpose();

    fixed_outlier.time = fixed_outlier.time + kDt;
    processor.processGnssSolution(fixed_outlier);
    ASSERT_TRUE(processor.lastGnssPositionUpdateApplied());
    ASSERT_TRUE(processor.lastGnssPositionReanchored());
    EXPECT_TRUE(processor.state().nominal.position_enu.isApprox(
        desired_antenna_position_enu - rotation * config.lever_arm_body, 1e-10));
    EXPECT_TRUE(processor.lastGnssPositionCorrectionEnu().isApprox(
        processor.state().nominal.position_enu - before_rejections.nominal.position_enu,
        1e-10));
    EXPECT_TRUE(processor.state().nominal.velocity_enu.isApprox(velocity_before, 1e-12));
    EXPECT_TRUE(processor.state().nominal.attitude_body_to_enu.coeffs().isApprox(
        attitude_before.coeffs(), 1e-12));
    EXPECT_TRUE(processor.state().nominal.accel_bias.isApprox(accel_bias_before, 1e-12));
    EXPECT_TRUE(processor.state().nominal.gyro_bias.isApprox(gyro_bias_before, 1e-12));
    EXPECT_TRUE((processor.state().covariance.block<3, 3>(fusion_index::POSITION,
                                                          fusion_index::POSITION)
                     .isApprox(expected_position_covariance, 1e-9)));
    EXPECT_TRUE((processor.state().covariance.block<3, 12>(fusion_index::POSITION, 3)
                     .isZero(1e-12)));
    EXPECT_TRUE((processor.state().covariance.block<12, 3>(3, fusion_index::POSITION)
                     .isZero(1e-12)));
    EXPECT_TRUE(processor.state().covariance.allFinite());

    // A following same-position FIXED solution is handled by the ordinary
    // gated update after the counter reset, not by another forced correction.
    fixed_outlier.time = fixed_outlier.time + kDt;
    processor.processGnssSolution(fixed_outlier);
    EXPECT_TRUE(processor.lastGnssPositionUpdateApplied());
    EXPECT_FALSE(processor.lastGnssPositionReanchored());

    // A velocity gate rejection never invokes the position re-anchor path and
    // does not force an update after its own consecutive-rejection threshold.
    const Eigen::Vector3d velocity_before_rejection = processor.state().nominal.velocity_enu;
    PositionSolution velocity_outlier = fixed_outlier;
    velocity_outlier.has_velocity = true;
    velocity_outlier.velocity_ecef =
        enu_to_ecef * Eigen::Vector3d(10.0, 0.0, 0.0);
    velocity_outlier.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
    velocity_outlier.time = velocity_outlier.time + kDt;
    processor.processGnssSolution(velocity_outlier);
    velocity_outlier.time = velocity_outlier.time + kDt;
    processor.processGnssSolution(velocity_outlier);
    EXPECT_FALSE(processor.lastGnssPositionReanchored());
    EXPECT_TRUE(processor.state().nominal.velocity_enu.isApprox(
        velocity_before_rejection, 1e-10));

    // Arm one FIX rejection, then send FLOAT positions. FLOAT positions are
    // never eligible for recovery, and must reset the FIX patience even when
    // position_updates_require_fixed skips their normal EKF update entirely.
    PositionSolution fixed_before_float = fixed_outlier;
    fixed_before_float.position_ecef += enu_to_ecef * Eigen::Vector3d(8.0, 0.0, 0.0);
    fixed_before_float.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
    fixed_before_float.time = fixed_outlier.time + kDt;
    processor.processGnssSolution(fixed_before_float);
    EXPECT_FALSE(processor.lastGnssPositionReanchored());

    // FLOAT positions are never eligible for the position-only recovery,
    // even after the same consecutive-rejection threshold is reached.
    PositionSolution float_outlier = fixed_outlier;
    float_outlier.status = SolutionStatus::FLOAT;
    float_outlier.position_ecef += enu_to_ecef * Eigen::Vector3d(8.0, 0.0, 0.0);
    float_outlier.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
    const Eigen::Vector3d position_before_float = processor.state().nominal.position_enu;
    for (int i = 0; i < 2; ++i) {
        float_outlier.time = float_outlier.time + kDt;
        processor.processGnssSolution(float_outlier);
    }
    EXPECT_FALSE(processor.lastGnssPositionUpdateApplied());
    EXPECT_FALSE(processor.lastGnssPositionReanchored());
    EXPECT_TRUE(processor.state().nominal.position_enu.isApprox(position_before_float, 1e-12));

    // One FIX rejection after FLOAT must only arm the counter; a stale
    // pre-FLOAT rejection would have incorrectly triggered a re-anchor here.
    float_outlier.status = SolutionStatus::FIXED;
    float_outlier.time = float_outlier.time + kDt;
    processor.processGnssSolution(float_outlier);
    EXPECT_FALSE(processor.lastGnssPositionReanchored());
}

TEST(FusionProcessorSyntheticTest, FixedPositionReanchorDisabledWhenPatienceIsZero) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.1;
    config.zupt_enable = false;
    config.max_position_update_nis_per_observation = 0.1;
    config.max_consecutive_gate_rejections = 0;
    LooseCouplingProcessor processor(config);

    GNSSTime time(2200, 100000.0);
    for (int i = 0; i < 20; ++i) {
        ImuSample sample;
        sample.time = time;
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
        processor.processImuSample(sample);
        time = time + kDt;
    }
    ASSERT_TRUE(processor.isInitialized());

    PositionSolution solution;
    solution.time = time;
    solution.status = SolutionStatus::FIXED;
    solution.num_satellites = 10;
    const Eigen::Vector3d origin_ecef =
        geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
    solution.position_ecef = origin_ecef;
    solution.position_covariance = Eigen::Matrix3d::Identity();
    processor.processGnssSolution(solution);
    const Eigen::Vector3d position_before = processor.state().nominal.position_enu;

    solution.position_ecef += processor.ecefToLocalEnuRotation().transpose() *
                             Eigen::Vector3d(5.0, 0.0, 0.0);
    solution.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
    for (int i = 0; i < 3; ++i) {
        solution.time = solution.time + kDt;
        processor.processGnssSolution(solution);
    }
    EXPECT_FALSE(processor.lastGnssPositionUpdateApplied());
    EXPECT_FALSE(processor.lastGnssPositionReanchored());
    EXPECT_TRUE(processor.state().nominal.position_enu.isApprox(position_before, 1e-12));
}

TEST(FusionProcessorSyntheticTest, VelocityGateReanchorsVelocityOnlyWithLeverArm) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.1;
    config.zupt_enable = false;
    config.nhc_enable = false;
    config.lever_arm_body = Eigen::Vector3d(0.31, 0.0, -0.55);
    config.max_position_update_nis_per_observation = 0.0;
    config.max_velocity_update_nis_per_observation = 0.1;
    config.max_consecutive_velocity_gate_rejections = 2;
    config.max_gnss_velocity_reanchor_mps = 5.0;
    config.position_updates_require_fixed = true;
    config.align_velocity_threshold_mps = 100.0;
    LooseCouplingProcessor processor(config);

    GNSSTime time(2200, 100000.0);
    for (int i = 0; i < 20; ++i) {
        ImuSample sample;
        sample.time = time;
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
        sample.gyro_raw_radps.setZero();
        processor.processImuSample(sample);
        time = time + kDt;
    }
    ASSERT_TRUE(processor.isInitialized());

    const Eigen::Vector3d origin_ecef =
        geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
    PositionSolution anchor;
    anchor.time = time;
    anchor.status = SolutionStatus::FIXED;
    anchor.num_satellites = 10;
    anchor.position_ecef = origin_ecef;
    anchor.position_covariance = 100.0 * Eigen::Matrix3d::Identity();
    processor.processGnssSolution(anchor);
    ASSERT_TRUE(processor.isOriginSet());

    const Eigen::Vector3d angular_rate_body(0.0, 0.0, 0.2);
    ImuSample motion;
    motion.time = time + kDt;
    motion.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
    motion.gyro_raw_radps = angular_rate_body;
    processor.processImuSample(motion);

    const FusionState before = processor.state();
    const Eigen::Matrix3d ecef_to_enu = processor.ecefToLocalEnuRotation();
    const Eigen::Matrix3d enu_to_ecef = ecef_to_enu.transpose();
    const Eigen::Matrix3d rotation =
        before.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d target_velocity_enu(2.0, -1.0, 0.5);
    const Eigen::Vector3d corrected_angular_rate_body =
        angular_rate_body - before.nominal.gyro_bias;
    const Eigen::Vector3d lever_velocity_body =
        corrected_angular_rate_body.cross(config.lever_arm_body);

    PositionSolution velocity_solution = anchor;
    velocity_solution.status = SolutionStatus::FLOAT;
    velocity_solution.time = motion.time + kDt;
    velocity_solution.position_ecef = origin_ecef + enu_to_ecef *
        (before.nominal.position_enu + rotation * config.lever_arm_body);
    velocity_solution.position_covariance = 100.0 * Eigen::Matrix3d::Identity();
    velocity_solution.velocity_ecef = enu_to_ecef *
        (target_velocity_enu + rotation * lever_velocity_body);
    velocity_solution.velocity_covariance =
        0.01 * Eigen::Matrix3d::Identity();
    velocity_solution.has_velocity = true;

    processor.processGnssSolution(velocity_solution);
    EXPECT_FALSE(processor.lastGnssVelocityReanchored());
    EXPECT_TRUE(processor.state().nominal.velocity_enu.isApprox(
        before.nominal.velocity_enu, 1e-8))
        << "actual=" << processor.state().nominal.velocity_enu.transpose()
        << " before=" << before.nominal.velocity_enu.transpose();

    const Eigen::Vector3d position_before = processor.state().nominal.position_enu;
    const Eigen::Quaterniond attitude_before =
        processor.state().nominal.attitude_body_to_enu;
    const Eigen::Vector3d accel_bias_before = processor.state().nominal.accel_bias;
    const Eigen::Vector3d gyro_bias_before = processor.state().nominal.gyro_bias;
    velocity_solution.time = velocity_solution.time + kDt;
    processor.processGnssSolution(velocity_solution);

    ASSERT_TRUE(processor.lastGnssVelocityReanchored());
    EXPECT_TRUE(processor.state().nominal.velocity_enu.isApprox(
        target_velocity_enu, 1e-10));
    EXPECT_TRUE(processor.lastGnssVelocityCorrectionEnu().isApprox(
        target_velocity_enu - before.nominal.velocity_enu, 1e-10));
    EXPECT_TRUE(processor.state().nominal.position_enu.isApprox(
        position_before, 1e-8));
    EXPECT_TRUE(processor.state().nominal.attitude_body_to_enu.coeffs().isApprox(
        attitude_before.coeffs(), 1e-8));
    EXPECT_TRUE(processor.state().nominal.accel_bias.isApprox(accel_bias_before, 1e-8));
    EXPECT_TRUE(processor.state().nominal.gyro_bias.isApprox(gyro_bias_before, 1e-6));

    const Eigen::Matrix3d attitude_covariance =
        before.covariance.block<3, 3>(fusion_index::ATTITUDE,
                                      fusion_index::ATTITUDE);
    const Eigen::Matrix3d velocity_attitude_jacobian =
        -rotation * attitude::skew(lever_velocity_body);
    const Eigen::Matrix3d expected_velocity_covariance =
        0.01 * Eigen::Matrix3d::Identity() +
        velocity_attitude_jacobian * attitude_covariance *
            velocity_attitude_jacobian.transpose();
    const Eigen::Matrix3d velocity_covariance_after =
        processor.state().covariance.block(
            fusion_index::VELOCITY, fusion_index::VELOCITY, 3, 3);
    const Eigen::MatrixXd velocity_cross_position_after =
        processor.state().covariance.block(
            fusion_index::VELOCITY, fusion_index::POSITION, 3, 3);
    const Eigen::MatrixXd velocity_cross_attitude_bias_after =
        processor.state().covariance.block(
            fusion_index::VELOCITY, fusion_index::ATTITUDE, 3, 9);
    const Eigen::MatrixXd velocity_cross_position_transpose_after =
        processor.state().covariance.block(
            fusion_index::POSITION, fusion_index::VELOCITY, 3, 3);
    const Eigen::MatrixXd velocity_cross_attitude_bias_transpose_after =
        processor.state().covariance.block(
            fusion_index::ATTITUDE, fusion_index::VELOCITY, 9, 3);
    EXPECT_TRUE(velocity_covariance_after.isApprox(
        expected_velocity_covariance, 1e-9));
    EXPECT_TRUE(velocity_cross_position_after.isZero(1e-12));
    EXPECT_TRUE(velocity_cross_attitude_bias_after.isZero(1e-12));
    EXPECT_TRUE(velocity_cross_position_transpose_after.isZero(1e-12));
    EXPECT_TRUE(velocity_cross_attitude_bias_transpose_after.isZero(1e-12));
    EXPECT_TRUE(processor.state().covariance.allFinite());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> velocity_covariance_eig(
        velocity_covariance_after);
    ASSERT_EQ(velocity_covariance_eig.info(), Eigen::Success);
    EXPECT_GE(velocity_covariance_eig.eigenvalues().minCoeff(), 0.0);

    // A malformed Doppler covariance cannot be promoted to a recovery target
    // merely because regularizeCovariance3x3() has a conservative fallback.
    velocity_solution.velocity_covariance(0, 0) =
        std::numeric_limits<double>::quiet_NaN();
    velocity_solution.time = velocity_solution.time + kDt;
    processor.processGnssSolution(velocity_solution);
    EXPECT_FALSE(processor.lastGnssVelocityReanchored());
}

TEST(FusionProcessorSyntheticTest, FixedPositionReanchorRejectsUnboundedCorrection) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.1;
    config.zupt_enable = false;
    config.max_position_update_nis_per_observation = 0.1;
    config.max_consecutive_gate_rejections = 2;
    config.max_fixed_position_reanchor_m = 1.0;
    LooseCouplingProcessor processor(config);

    GNSSTime time(2200, 100000.0);
    for (int i = 0; i < 20; ++i) {
        ImuSample sample;
        sample.time = time;
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
        processor.processImuSample(sample);
        time = time + kDt;
    }
    ASSERT_TRUE(processor.isInitialized());

    PositionSolution solution;
    solution.time = time;
    solution.status = SolutionStatus::FIXED;
    solution.num_satellites = 10;
    const Eigen::Vector3d origin_ecef =
        geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
    solution.position_ecef = origin_ecef;
    solution.position_covariance = Eigen::Matrix3d::Identity();
    processor.processGnssSolution(solution);
    const Eigen::Vector3d position_before = processor.state().nominal.position_enu;

    solution.position_ecef += processor.ecefToLocalEnuRotation().transpose() *
                             Eigen::Vector3d(5.0, 0.0, 0.0);
    solution.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
    for (int i = 0; i < 2; ++i) {
        solution.time = solution.time + kDt;
        processor.processGnssSolution(solution);
    }
    EXPECT_FALSE(processor.lastGnssPositionUpdateApplied());
    EXPECT_FALSE(processor.lastGnssPositionReanchored());
    EXPECT_TRUE(processor.state().nominal.position_enu.isApprox(position_before, 1e-12));
}

TEST(FusionProcessorSyntheticTest, AppliesTightlyCoupledDDRowsToLiveINSState) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.1;
    config.zupt_enable = false;
    // This test exercises the committed joint code/carrier path explicitly;
    // production remains shadow-only unless this research flag is enabled.
    config.tight_dd_commit_carrier_updates = true;
    LooseCouplingProcessor processor(config);

    GNSSTime time(2200, 100000.0);
    for (int i = 0; i < 20; ++i) {
        ImuSample sample;
        sample.time = time;
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
        sample.gyro_raw_radps.setZero();
        processor.processImuSample(sample);
        time = time + kDt;
    }
    ASSERT_TRUE(processor.isInitialized());

    PositionSolution anchor;
    anchor.time = time;
    anchor.status = SolutionStatus::FIXED;
    anchor.num_satellites = 10;
    anchor.position_ecef = geodetic2ecef(35.6 * M_PI / 180.0,
                                         139.7 * M_PI / 180.0, 50.0);
    anchor.position_covariance = Eigen::Matrix3d::Identity();
    processor.processGnssSolution(anchor);
    ASSERT_TRUE(processor.isOriginSet());

    dd_imu_bridge::DDObservation row;
    row.key = {3, 0, 0};
    row.key.satellite_system = static_cast<int>(GNSSSystem::GPS);
    row.key.reference_satellite_prn = 20;
    row.key.reference_satellite_system = static_cast<int>(GNSSSystem::GPS);
    row.geometry_enu = Eigen::RowVector3d::UnitX();
    row.code_residual_m = 1.0;
    row.code_variance_m2 = 0.25;
    row.wavelength_m = 0.19;
    // Keep the synthetic ambiguity exactly integral so the test isolates the
    // processor integration path instead of exercising an innovation boundary.
    row.carrier_residual_m = row.wavelength_m * 12.0;
    row.carrier_variance_m2 = 0.0025;
    row.elevation_rad = 0.8;
    row.lock_count = 100;

    const double before_x = processor.state().nominal.position_enu.x();
    const auto result = processor.processTightlyCoupledDD({row}, &anchor);
    EXPECT_TRUE(result.update.ok);
    EXPECT_EQ(result.update.observation_count, 2);
    EXPECT_GT(processor.state().nominal.position_enu.x(), before_x);
    const Eigen::Matrix3d rotation = processor.ecefToLocalEnuRotation();
    EXPECT_TRUE((rotation * rotation.transpose()).isApprox(Eigen::Matrix3d::Identity(), 1e-12));
}

TEST(FusionProcessorSyntheticTest, TracksSyntheticTrajectoryThroughTurnAndDropout) {
    const double origin_lat = 35.6 * M_PI / 180.0;
    const double origin_lon = 139.7 * M_PI / 180.0;
    const double origin_height = 50.0;
    const Eigen::Vector3d origin_ecef = geodetic2ecef(origin_lat, origin_lon, origin_height);

    const Eigen::Vector3d true_accel_bias(0.02, -0.01, 0.015);
    const Eigen::Vector3d true_gyro_bias(0.001, -0.001, 0.0008);

    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 2.0;
    config.zupt_enable = true;
    config.nhc_enable = false;
    LooseCouplingProcessor processor(config);

    NominalState truth;
    truth.attitude_body_to_enu = Eigen::Quaterniond::Identity();
    truth.position_enu.setZero();
    truth.velocity_enu.setZero();

    GNSSTime time(2200, 400000.0);
    double t = 0.0;
    double next_gnss_time = 1.0;  // first GNSS fix at t=1s (after alignment starts)
    double sum_squared_error = 0.0;
    int error_samples = 0;
    double final_error_m = 0.0;

    const double total_duration_s = kPhases.back().end_time_s;
    const int total_steps = static_cast<int>(total_duration_s / kDt);

    for (int step = 0; step < total_steps; ++step) {
        const PhaseCommand phase = commandAt(t);

        ImuSample truth_sample;
        truth_sample.time = time;
        truth_sample.accel_raw =
            truth.attitude_body_to_enu.conjugate() * (phase.horizontal_accel_enu - kGravityEnu);
        truth_sample.gyro_raw_radps = Eigen::Vector3d(0.0, 0.0, phase.turn_rate_radps);

        truth = mechanization::propagate(truth, truth_sample, kDt, kGravityEnu);

        ImuSample sensor_sample = truth_sample;
        sensor_sample.accel_raw += true_accel_bias;
        sensor_sample.gyro_raw_radps += true_gyro_bias;
        processor.processImuSample(sensor_sample);

        t += kDt;
        time = time + kDt;

        const bool in_dropout = (t >= kDropoutStart && t < kDropoutEnd);
        if (t >= next_gnss_time && !in_dropout) {
            PositionSolution solution;
            solution.time = time;
            solution.status = SolutionStatus::FIXED;
            solution.num_satellites = 12;
            solution.position_ecef = origin_ecef + enu2ecef(truth.position_enu, origin_lat, origin_lon);
            solution.position_covariance = (0.02 * 0.02) * Eigen::Matrix3d::Identity();
            solution.velocity_ecef = enu2ecef(truth.velocity_enu, origin_lat, origin_lon);
            solution.velocity_covariance = (0.05 * 0.05) * Eigen::Matrix3d::Identity();
            solution.has_velocity = true;
            processor.processGnssSolution(solution);
            next_gnss_time += 1.0;
        }

        // Track position error every second (regardless of GNSS
        // availability) once the processor has aligned and seen its first
        // fix, so the RMSE reflects steady-state + dropout-coasting
        // performance rather than the initial alignment transient.
        if (processor.isOriginSet() && t >= 10.0 &&
            std::fmod(t, 1.0) < kDt * 0.5) {
            const PositionSolution fused = processor.toPositionSolution();
            const Eigen::Vector3d truth_ecef =
                origin_ecef + enu2ecef(truth.position_enu, origin_lat, origin_lon);
            const double error = (fused.position_ecef - truth_ecef).norm();
            sum_squared_error += error * error;
            ++error_samples;
            final_error_m = error;
        }
    }

    ASSERT_TRUE(processor.isOriginSet());
    ASSERT_GT(error_samples, 0);
    const double rmse_m = std::sqrt(sum_squared_error / error_samples);

    EXPECT_LT(rmse_m, 3.0) << "position RMSE too high: " << rmse_m << " m";
    EXPECT_LT(final_error_m, 3.0) << "final position error too high: " << final_error_m << " m";

    // Bias states should stay in the neighborhood of their true (injected)
    // values -- a loose bound, since gyro-bias observability through
    // GNSS position/velocity alone (via the indirect attitude<->bias
    // coupling in Fc) is weak over a ~1-minute run; this is a
    // did-it-blow-up regression check, not a tight convergence guarantee
    // (full validation is deferred to the dataset-level sign-off phase).
    // Bound loosened slightly (0.02 -> 0.035) after the heading-alignment
    // fix (PPC nagoya/run1 investigation): the multi-epoch consistency gate
    // (Config::align_heading_min_samples) now takes a couple of extra GNSS
    // epochs to latch heading versus the old single-epoch latch, so yaw
    // stays at its large initial uncertainty slightly longer, which shifts
    // (but does not blow up) the gyro-bias trajectory over this short run.
    const Eigen::Vector3d gyro_bias_error = processor.state().nominal.gyro_bias - true_gyro_bias;
    EXPECT_LT(gyro_bias_error.norm(), 0.035);
}

// Regression test for docs/design.md's root-cause finding: neither
// SPPProcessor nor RTKProcessor used to populate PositionSolution's
// has_velocity, so LooseCouplingProcessor::processGnssSolution()'s velocity
// update and GNSS-course heading alignment (fusion_initialization::
// tryAlignHeading(), gated on has_velocity) never fired -- heading stayed
// at whatever alignStatic() left it (unobservable at rest) for an entire
// run. Directly exercises the has_velocity gate: a moving-speed GNSS
// solution with has_velocity=false must NOT collapse the yaw uncertainty,
// while the same solution with has_velocity=true must.
TEST(FusionProcessorSyntheticTest, HeadingAlignmentOnlyFiresWhenSolutionHasVelocity) {
    const Eigen::Vector3d origin_ecef = geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);

    auto buildAlignedProcessor = [&](const LooseCouplingProcessor::Config& config) {
        LooseCouplingProcessor processor(config);
        GNSSTime time(2200, 400000.0);
        ImuSample sample;
        sample.time = time;
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
        sample.gyro_raw_radps = Eigen::Vector3d::Zero();
        // Feed a short stationary window so alignStatic() fires (see
        // config.align_static_window_s below), leaving yaw at its large
        // initial uncertainty (heading is unobservable at rest).
        for (int i = 0; i < 400; ++i) {
            sample.time = time;
            processor.processImuSample(sample);
            time = time + kDt;
        }
        return processor;
    };

    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 2.0;
    config.zupt_enable = false;
    config.nhc_enable = false;
    config.align_velocity_threshold_mps = 1.0;
    config.align_heading_sigma_deg = 5.0;
    // This test's focus is narrowly the has_velocity gate (see doc comment
    // above), not the multi-epoch consistency gate added for the PPC
    // nagoya/run1 fix (HeadingAlignmentTrackerTest and
    // FusionProcessorSyntheticTest.RecoversFromConsistentButWrongInitialHeadingLatch
    // cover that separately) -- relax min_samples to 1 so a single
    // has_velocity=true epoch is still sufficient to latch here.
    config.align_heading_min_samples = 1;

    constexpr int kAttitudeYawIndex = fusion_index::ATTITUDE + 2;
    const double aligned_variance_rad2 =
        (config.align_heading_sigma_deg * M_PI / 180.0) * (config.align_heading_sigma_deg * M_PI / 180.0);

    // Case 1: has_velocity = false -- yaw uncertainty must remain large
    // (well above the post-alignment target variance).
    {
        LooseCouplingProcessor processor = buildAlignedProcessor(config);
        ASSERT_FALSE(processor.isOriginSet());  // no GNSS fix consumed yet

        PositionSolution solution;
        solution.time = GNSSTime(2200, 400000.0 + 4.0);
        solution.status = SolutionStatus::FIXED;
        solution.num_satellites = 10;
        solution.position_ecef = origin_ecef;
        solution.position_covariance = (0.02 * 0.02) * Eigen::Matrix3d::Identity();
        solution.velocity_ecef = Eigen::Vector3d(5.0, 0.0, 0.0);  // would exceed threshold if used
        solution.velocity_covariance = (0.05 * 0.05) * Eigen::Matrix3d::Identity();
        solution.has_velocity = false;  // <-- the bug this fixes: must gate on this
        processor.processGnssSolution(solution);

        const double yaw_variance = processor.state().covariance(kAttitudeYawIndex, kAttitudeYawIndex);
        EXPECT_GT(yaw_variance, aligned_variance_rad2 * 10.0)
            << "heading alignment must not fire without has_velocity";
    }

    // Case 2: has_velocity = true and above the alignment speed threshold --
    // yaw uncertainty must collapse to the configured post-alignment sigma.
    {
        LooseCouplingProcessor processor = buildAlignedProcessor(config);

        PositionSolution solution;
        solution.time = GNSSTime(2200, 400000.0 + 4.0);
        solution.status = SolutionStatus::FIXED;
        solution.num_satellites = 10;
        solution.position_ecef = origin_ecef;
        solution.position_covariance = (0.02 * 0.02) * Eigen::Matrix3d::Identity();
        solution.velocity_ecef = Eigen::Vector3d(5.0, 0.0, 0.0);
        solution.velocity_covariance = (0.05 * 0.05) * Eigen::Matrix3d::Identity();
        solution.has_velocity = true;
        processor.processGnssSolution(solution);

        const double yaw_variance = processor.state().covariance(kAttitudeYawIndex, kAttitudeYawIndex);
        EXPECT_NEAR(yaw_variance, aligned_variance_rad2, 1e-9)
            << "heading alignment must fire once has_velocity is set and speed exceeds threshold";
    }
}

// Regression test for the PPC nagoya/run1 root cause (see
// fusion_processor.hpp Config::heading_recovery_*): a heading latch that is
// internally *consistent* (several agreeing GNSS-course samples) can still
// be flat-out wrong -- e.g. a vehicle backing out of a parking spot reports
// a GNSS course roughly opposite its true nose heading for several
// consecutive epochs, which the multi-epoch consistency gate alone cannot
// catch (see HeadingAlignmentTrackerTest.
// ConsistentCourseIsReadyEvenIfItWouldBePhysicallyWrong in
// test_fusion_initialization.cpp).
//
// This exercises the complementary recovery *detection* mechanism -- the
// "real health metric" the always-yes "Heading aligned" printout is replaced
// with (isHeadingConverged(), and the yaw-covariance re-inflation that backs
// it). It deliberately does NOT assert that the yaw estimate fully
// reconverges to some tight final tolerance: PPC nagoya/run1 validation (and
// repeated attempts at a favorable controlled synthetic case, including a
// nonzero lever arm plus a continuous sustained turn to maximize yaw
// observability) showed re-inflating covariance and letting the ordinary
// Kalman updates take it from there does not reliably converge in bounded
// time -- it can just as easily random-walk to a different wrong heading,
// which is exactly why this mechanism defaults to *disabled*
// (Config::heading_recovery_min_bad_epochs = 0) and is not relied on for the
// PPC dataset fix (that fix is the multi-epoch consistency gate above,
// validated separately). What IS reliable, and worth a regression test, is
// that the detector itself correctly flags a persistently-wrong latch as
// unhealthy (isHeadingConverged() goes false) rather than reporting the old
// code's meaningless permanent "yes".
TEST(FusionProcessorSyntheticTest, DetectsAndFlagsAConsistentButWrongInitialHeadingLatch) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 2.0;
    config.zupt_enable = false;
    config.nhc_enable = false;
    // Zero lever arm deliberately: this keeps the GNSS position/velocity
    // updates' attitude-Jacobian block exactly zero (see
    // fusion_measurement::buildGnssVelocityUpdate), so the only channel
    // through which a wrong yaw can be detected/corrected is the ordinary
    // process-model cross-covariance built up during the acceleration phase
    // below -- the same "heading becomes observable during accelerations"
    // mechanism reference_notes.md and docs/design.md describe, isolated
    // from the (separately-tested, dataset-validated-harmful-by-default)
    // lever-arm/angular-rate coupling.
    config.align_velocity_threshold_mps = 1.0;
    config.align_heading_window_s = 5.0;
    config.align_heading_min_samples = 3;
    config.align_heading_max_course_scatter_deg = 10.0;
    config.align_heading_sigma_deg = 5.0;
    config.heading_recovery_nis_threshold = 30.0;
    config.heading_recovery_min_bad_epochs = 4;
    config.heading_recovery_cooldown_epochs = 10;
    LooseCouplingProcessor processor(config);

    const double origin_lat = 35.6 * M_PI / 180.0;
    const double origin_lon = 139.7 * M_PI / 180.0;
    const double origin_height = 50.0;
    const Eigen::Vector3d origin_ecef = geodetic2ecef(origin_lat, origin_lon, origin_height);

    constexpr int kAttitudeYawIndex = fusion_index::ATTITUDE + 2;
    const double aligned_variance_rad2 =
        (config.align_heading_sigma_deg * M_PI / 180.0) * (config.align_heading_sigma_deg * M_PI / 180.0);

    NominalState truth;
    truth.attitude_body_to_enu = Eigen::Quaterniond::Identity();  // true forward = East (ENU x)
    truth.position_enu.setZero();
    truth.velocity_enu.setZero();

    GNSSTime time(2200, 400000.0);
    double t = 0.0;

    // Truth trajectory: stationary for alignment, then a straight
    // acceleration (East) during which the wrong latch is forced and its
    // IMU-mechanization error accumulates in the velocity residual (heading
    // is unobservable at constant velocity, same reasoning docs/design.md
    // and reference_notes.md document).
    constexpr double kStationaryEnd = 3.0;
    constexpr double kAccelerateEnd = 23.0;
    constexpr double kHorizontalAccel = 0.5;  // m/s^2

    bool latched_wrong_once = false;
    bool observed_unconverged_after_wrong_latch = false;
    bool recovered_once = false;  // yaw covariance observed re-inflated after the wrong latch

    double next_gnss_time = 1.0;
    const int total_steps = static_cast<int>(kAccelerateEnd / kDt);
    for (int step = 0; step < total_steps; ++step) {
        Eigen::Vector3d accel_enu = Eigen::Vector3d::Zero();
        if (t >= kStationaryEnd) {
            accel_enu = Eigen::Vector3d(kHorizontalAccel, 0.0, 0.0);
        }

        ImuSample truth_sample;
        truth_sample.time = time;
        truth_sample.accel_raw = truth.attitude_body_to_enu.conjugate() * (accel_enu - kGravityEnu);
        truth_sample.gyro_raw_radps = Eigen::Vector3d::Zero();
        truth = mechanization::propagate(truth, truth_sample, kDt, kGravityEnu);

        processor.processImuSample(truth_sample);  // bias-free sensor, kept simple on purpose

        t += kDt;
        time = time + kDt;

        if (t >= next_gnss_time) {
            PositionSolution solution;
            solution.time = time;
            solution.status = SolutionStatus::FIXED;
            solution.num_satellites = 12;
            solution.position_ecef = origin_ecef + enu2ecef(truth.position_enu, origin_lat, origin_lon);
            solution.position_covariance = (0.02 * 0.02) * Eigen::Matrix3d::Identity();

            // Until the processor latches for the first time, report a
            // velocity rotated 90 deg from the truth -- self-consistent
            // (so the scatter gate alone does not catch it) but wrong,
            // exactly the "reverse-out-of-parking" failure mode this fix
            // targets. Once latched, switch to truthful GNSS velocity for
            // the remainder of the run.
            Eigen::Vector3d reported_velocity_enu = truth.velocity_enu;
            if (!latched_wrong_once) {
                reported_velocity_enu =
                    Eigen::Vector3d(-truth.velocity_enu.y(), truth.velocity_enu.x(), 0.0);
            }

            solution.velocity_ecef = enu2ecef(reported_velocity_enu, origin_lat, origin_lon);
            solution.velocity_covariance = (0.05 * 0.05) * Eigen::Matrix3d::Identity();
            solution.has_velocity = true;
            processor.processGnssSolution(solution);
            next_gnss_time += 1.0;

            const double yaw_variance = processor.state().covariance(kAttitudeYawIndex, kAttitudeYawIndex);

            if (!latched_wrong_once && processor.isHeadingAligned()) {
                latched_wrong_once = true;
            } else if (latched_wrong_once && !recovered_once) {
                if (!processor.isHeadingConverged()) {
                    observed_unconverged_after_wrong_latch = true;
                }
                if (yaw_variance > aligned_variance_rad2 * 10.0) {
                    // Covariance was re-inflated well above the tight
                    // post-latch sigma -- recovery fired (the nominal
                    // attitude and heading_aligned_ are deliberately left
                    // untouched by design, see Config::heading_recovery_*
                    // doc comment).
                    recovered_once = true;
                }
            }
        }
    }

    ASSERT_TRUE(latched_wrong_once) << "test setup did not even reach the initial (wrong) latch";
    EXPECT_TRUE(observed_unconverged_after_wrong_latch)
        << "isHeadingConverged() never flagged the wrong latch as unhealthy -- the replacement for "
           "the old always-yes 'Heading aligned' printout is not doing its job";
    EXPECT_TRUE(recovered_once) << "processor never re-inflated yaw covariance via velocity NIS";
}

// velocity_consistency_v2: lockout-proof recovery of the precise-class
// position gate. Shared harness: zero lever arm so antenna == IMU position.
class FloatGateRecoveryHarness {
public:
    explicit FloatGateRecoveryHarness(int reanchor_after, double gap_reanchor_s = 0.0,
                                      bool require_prefit_gate_pass = false,
                                      int fixed_patience = 0, double fixed_outage_s = 0.0) {
        config_.align_static_window_s = 0.1;
        config_.zupt_enable = false;
        config_.nhc_enable = false;
        config_.lever_arm_body.setZero();
        config_.max_position_update_nis_per_observation = 9.0;
        config_.max_consecutive_gate_rejections = fixed_patience;  // 0: existing FIXED path off
        config_.fixed_reanchor_after_outage_s = fixed_outage_s;
        config_.float_position_reanchor_after_rejections = reanchor_after;
        config_.position_reanchor_after_gnss_gap_s = gap_reanchor_s;
        config_.reanchor_requires_prefit_gate_pass = require_prefit_gate_pass;
        processor_ = std::make_unique<LooseCouplingProcessor>(config_);
        for (int i = 0; i < 20; ++i) {
            ImuSample sample;
            sample.time = time_;
            sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity);
            sample.gyro_raw_radps.setZero();
            processor_->processImuSample(sample);
            time_ = time_ + kDt;
        }
        origin_ecef_ = geodetic2ecef(35.6 * M_PI / 180.0, 139.7 * M_PI / 180.0, 50.0);
        // Origin-setting coarse epoch at the state position.
        send(SolutionStatus::SPP, Eigen::Vector3d::Zero(), 5.0);
    }
    // ENU antenna offset from the origin -> solution of the given class.
    void send(SolutionStatus status, const Eigen::Vector3d& enu, double sigma_m,
              bool prefit_gate_exceeded = false) {
        time_ = time_ + 0.2;
        PositionSolution solution;
        solution.float_prefit_gate_exceeded = prefit_gate_exceeded;
        solution.time = time_;
        solution.status = status;
        solution.num_satellites = 10;
        solution.position_covariance = sigma_m * sigma_m * Eigen::Matrix3d::Identity();
        const Eigen::Matrix3d enu_to_ecef = rotationOrIdentity().transpose();
        solution.position_ecef = origin_ecef_ + enu_to_ecef * enu;
        processor_->processGnssSolution(solution);
    }
    void skip(double seconds) { time_ = time_ + seconds; }
    LooseCouplingProcessor& processor() { return *processor_; }
    Eigen::Vector3d antennaEnu() const { return processor_->state().nominal.position_enu; }

private:
    Eigen::Matrix3d rotationOrIdentity() const {
        return processor_ ? processor_->ecefToLocalEnuRotation() : Eigen::Matrix3d::Identity();
    }
    LooseCouplingProcessor::Config config_;
    std::unique_ptr<LooseCouplingProcessor> processor_;
    GNSSTime time_{2200, 100000.0};
    Eigen::Vector3d origin_ecef_ = Eigen::Vector3d::Zero();
};

TEST(FusionProcessorSyntheticTest, FloatGateRecoveryDefaultsOffAndKeepsFloatRejected) {
    EXPECT_EQ(LooseCouplingProcessor::Config().float_position_reanchor_after_rejections, 0);
    FloatGateRecoveryHarness h(0);
    ASSERT_TRUE(h.processor().isOriginSet());
    for (int i = 0; i < 8; ++i) {
        h.send(SolutionStatus::SPP, Eigen::Vector3d(12.0, 0.0, 0.0), 5.0);
        h.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1);
        EXPECT_FALSE(h.processor().lastGnssPositionUpdateApplied()) << i;
        EXPECT_FALSE(h.processor().lastGnssPositionReanchored()) << i;
    }
}

TEST(FusionProcessorSyntheticTest, FloatGateRecoveryReanchorsDespiteInterleavedCoarseAcceptance) {
    FloatGateRecoveryHarness h(3);
    ASSERT_TRUE(h.processor().isOriginSet());
    const Eigen::Vector3d float_enu(25.0, 0.0, 0.0);
    for (int i = 0; i < 2; ++i) {
        h.send(SolutionStatus::SPP, Eigen::Vector3d(12.0, 0.0, 0.0), 5.0);
        // The coarse update is accepted and resets the shared streak counter,
        // which is exactly what starves the existing recovery.
        EXPECT_TRUE(h.processor().lastGnssPositionUpdateApplied());
        h.send(SolutionStatus::FLOAT, float_enu, 0.1);
        EXPECT_FALSE(h.processor().lastGnssPositionUpdateApplied()) << i;
        EXPECT_FALSE(h.processor().lastGnssPositionReanchored()) << i;
    }
    const auto before = h.processor().state();
    h.send(SolutionStatus::SPP, Eigen::Vector3d(12.0, 0.0, 0.0), 5.0);
    const Eigen::Vector3d attitude_before_vel = h.processor().state().nominal.velocity_enu;
    const Eigen::Quaterniond attitude_before = h.processor().state().nominal.attitude_body_to_enu;
    const Eigen::Vector3d gyro_before = h.processor().state().nominal.gyro_bias;
    h.send(SolutionStatus::FLOAT, float_enu, 0.1);
    EXPECT_TRUE(h.processor().lastGnssPositionReanchored());
    EXPECT_TRUE(h.processor().lastGnssPositionUpdateApplied());
    EXPECT_NEAR((h.antennaEnu() - float_enu).norm(), 0.0, 1e-6);
    // Position only: velocity, attitude and biases untouched, position
    // cross-covariances cleared, position covariance = GNSS covariance.
    EXPECT_TRUE(h.processor().state().nominal.velocity_enu.isApprox(attitude_before_vel, 1e-12));
    EXPECT_TRUE(h.processor().state().nominal.attitude_body_to_enu.isApprox(attitude_before, 1e-12));
    EXPECT_TRUE(h.processor().state().nominal.gyro_bias.isApprox(gyro_before, 1e-12));
    const auto& cov = h.processor().state().covariance;
    constexpr int p = fusion_index::POSITION;
    const double cross_norm = cov.block<3, 12>(p, 3).norm();
    const double position_variance = cov(p, p);
    EXPECT_NEAR(cross_norm, 0.0, 1e-12);
    EXPECT_NEAR(position_variance, 0.01, 0.01);
    (void)before;
    // Counter restarted: the next rejected FLOAT does not re-anchor again
    // (state is now at the FLOAT position, so move the FLOAT away again).
    h.send(SolutionStatus::SPP, float_enu, 5.0);
    h.send(SolutionStatus::FLOAT, float_enu + Eigen::Vector3d(30.0, 0.0, 0.0), 0.1);
    EXPECT_FALSE(h.processor().lastGnssPositionReanchored());
}

TEST(FusionProcessorSyntheticTest, FloatGateRecoveryRefusesFloatInconsistentWithCoarse) {
    FloatGateRecoveryHarness h(3);
    // A drifting float, 140 m from both the state and the coarse position.
    for (int i = 0; i < 8; ++i) {
        h.send(SolutionStatus::SPP, Eigen::Vector3d(2.0, 0.0, 0.0), 5.0);
        h.send(SolutionStatus::FLOAT, Eigen::Vector3d(140.0, 0.0, 0.0), 0.1);
        EXPECT_FALSE(h.processor().lastGnssPositionReanchored()) << i;
        EXPECT_FALSE(h.processor().lastGnssPositionUpdateApplied()) << i;
    }
    EXPECT_LT(h.antennaEnu().norm(), 20.0);
}

TEST(FusionProcessorSyntheticTest, FloatGateRecoveryNeedsRecentCoarseAndAcceptedFloatResetsStreak) {
    FloatGateRecoveryHarness stale(2);
    stale.skip(5.0);  // coarse origin epoch is now stale (> 1 s)
    for (int i = 0; i < 6; ++i) {
        stale.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1);
        stale.skip(0.8);  // 1 s cadence, never a fresh coarse epoch
        EXPECT_FALSE(stale.processor().lastGnssPositionReanchored()) << i;
    }
    FloatGateRecoveryHarness reset(3);
    for (int round = 0; round < 3; ++round) {
        reset.send(SolutionStatus::SPP, Eigen::Vector3d(12.0, 0.0, 0.0), 5.0);
        reset.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1);
        EXPECT_FALSE(reset.processor().lastGnssPositionReanchored());
        reset.send(SolutionStatus::SPP, Eigen::Vector3d(12.0, 0.0, 0.0), 5.0);
        reset.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1);
        EXPECT_FALSE(reset.processor().lastGnssPositionReanchored());
        // A FLOAT the gate accepts (consistent with the state) resets the streak.
        reset.send(SolutionStatus::FLOAT, reset.antennaEnu(), 1.0);
        EXPECT_TRUE(reset.processor().lastGnssPositionUpdateApplied());
        EXPECT_FALSE(reset.processor().lastGnssPositionReanchored());
    }
}

// velocity_consistency_v4: a FLOAT/FIXED position rejected by the NIS gate after
// a GNSS-absence longer than the configured horizon re-anchors at once; the
// same rejection in steady state does not.
TEST(FusionProcessorSyntheticTest, PostGapReanchorDefaultsOff) {
    EXPECT_EQ(LooseCouplingProcessor::Config().position_reanchor_after_gnss_gap_s, 0.0);
    FloatGateRecoveryHarness h(0);
    h.send(SolutionStatus::SPP, Eigen::Vector3d(0.0, 0.0, 0.0), 5.0);
    h.skip(10.0);
    h.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1);
    EXPECT_FALSE(h.processor().lastGnssPositionUpdateApplied());
    EXPECT_FALSE(h.processor().lastGnssPositionReanchored());
}

TEST(FusionProcessorSyntheticTest, PostGapReanchorAppliesOnlyAfterTheHorizon) {
    FloatGateRecoveryHarness h(0, 1.0);
    // Steady state: SPP updates every 0.2 s keep the prior verified, so a
    // rejected FLOAT is not re-anchored (the existing NIS gate stays in force).
    for (int i = 0; i < 4; ++i) {
        h.send(SolutionStatus::SPP, Eigen::Vector3d(0.0, 0.0, 0.0), 5.0);
        EXPECT_TRUE(h.processor().lastGnssPositionUpdateApplied());
        h.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1);
        EXPECT_FALSE(h.processor().lastGnssPositionUpdateApplied()) << i;
        EXPECT_FALSE(h.processor().lastGnssPositionReanchored()) << i;
    }
    // A silence shorter than the horizon (0.4 s + two 0.2 s send steps = 0.8 s
    // since the last accepted update) is not a gap.
    h.skip(0.4);
    h.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1);
    EXPECT_FALSE(h.processor().lastGnssPositionReanchored());
    // A 10 s GNSS absence: the rejected FLOAT is trusted over the prior.
    h.skip(10.0);
    const Eigen::Vector3d velocity_before = h.processor().state().nominal.velocity_enu;
    const Eigen::Quaterniond attitude_before = h.processor().state().nominal.attitude_body_to_enu;
    h.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1);
    EXPECT_TRUE(h.processor().lastGnssPositionReanchored());
    EXPECT_TRUE(h.processor().lastGnssPositionUpdateApplied());
    EXPECT_NEAR((h.antennaEnu() - Eigen::Vector3d(25.0, 0.0, 0.0)).norm(), 0.0, 1e-6);
    // Position only, covariance = the measurement's, cross terms cleared.
    EXPECT_TRUE(h.processor().state().nominal.velocity_enu.isApprox(velocity_before, 1e-12));
    EXPECT_TRUE(h.processor().state().nominal.attitude_body_to_enu.isApprox(attitude_before, 1e-12));
    const auto& cov = h.processor().state().covariance;
    constexpr int p = fusion_index::POSITION;
    const double cross_norm = cov.block<3, 12>(p, 3).norm();
    EXPECT_NEAR(cross_norm, 0.0, 1e-12);
    EXPECT_NEAR(cov(p, p), 0.01, 0.01);
    // The reference clock restarted: an immediate further rejected FLOAT is
    // steady state again and is not re-anchored.
    h.send(SolutionStatus::FLOAT, Eigen::Vector3d(60.0, 0.0, 0.0), 0.1);
    EXPECT_FALSE(h.processor().lastGnssPositionReanchored());
}

TEST(FusionProcessorSyntheticTest, PostGapReanchorIgnoresCoarseClassAndAcceptedUpdates) {
    FloatGateRecoveryHarness h(0, 1.0);
    h.skip(10.0);
    // A consistent FLOAT after the gap is an ordinary accepted update.
    h.send(SolutionStatus::FLOAT, h.antennaEnu(), 1.0);
    EXPECT_TRUE(h.processor().lastGnssPositionUpdateApplied());
    EXPECT_FALSE(h.processor().lastGnssPositionReanchored());
    // A rejected coarse (SPP) update after a gap is never re-anchored.
    h.skip(10.0);
    h.send(SolutionStatus::SPP, Eigen::Vector3d(500.0, 0.0, 0.0), 1.0);
    EXPECT_FALSE(h.processor().lastGnssPositionReanchored());
}

TEST(FusionProcessorSyntheticTest, FixedReanchorAfterAnOutageNeedsThreeRejections) {
    EXPECT_EQ(LooseCouplingProcessor::Config().fixed_reanchor_after_outage_s, 0.0);
    const Eigen::Vector3d far(25.0, 0.0, 0.0);
    for (const double outage_s : {0.0, 10.0}) {
        FloatGateRecoveryHarness h(0, 0.0, false, 30, outage_s);
        const auto rejected = [&](int fixes) {
            for (int i = 0; i < fixes; ++i) {
                h.send(SolutionStatus::FIXED, far, 0.1);
                EXPECT_FALSE(h.processor().lastGnssPositionReanchored()) << outage_s << " " << i;
            }
        };
        h.send(SolutionStatus::FLOAT, Eigen::Vector3d::Zero(), 0.1);
        rejected(5);  // no outage: the ordinary patience
        h.send(SolutionStatus::SPP, Eigen::Vector3d::Zero(), 5.0);  // accepted: the count is 0
        h.skip(10.0);
        rejected(1);
        h.send(SolutionStatus::FLOAT, far, 0.1);  // not adopted; the count restarts with it
        EXPECT_FALSE(h.processor().lastGnssPositionReanchored());
        rejected(1);
        h.send(SolutionStatus::FIXED, far, 0.1);
        EXPECT_EQ(h.processor().lastGnssPositionReanchored(), outage_s > 0.0);
    }
}

// Rest, drive, stop; then GNSS is lost and the car creeps off at 2 m/s, too
// smoothly for the thresholds of the ZUPT test. Returns the speed at the end.
// `quiet_drive`: the vibration does not rise, only the acceleration shows the start.
double speedAfterCreepingWithoutGnss(double max_age_s, bool velocity_only_epochs, bool lose_rest_level = false,
                                     bool strict = false, bool quiet_drive = false) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.5;
    config.lever_arm_body.setZero();
    config.zupt_gnss_speed_max_age_s = max_age_s;
    config.zupt_strict_rest_without_gnss = strict;
    LooseCouplingProcessor processor(config);
    Eigen::Matrix3d r0 = Eigen::Matrix3d::Identity();
    double speed = 0.0, distance = 0.0;
    for (int i = 0; i <= 3000; ++i) {
        const double t = i * kDt;
        const double accel = t > 5.0 && t <= 11.0 ? 1.0 : t > 11.0 && t <= 17.0 ? -1.0 : t > 20.0 && t <= 22.0 ? 1.0 : 0.0;
        const bool moving = t > 5.0 && (t <= 17.0 || t > 20.0);
        if (i == 500) r0 = processor.state().nominal.attitude_body_to_enu.toRotationMatrix();
        speed += accel * kDt;
        distance += speed * kDt;
        const double vibration = (moving && !quiet_drive ? 3.0 : 1.0) * (i % 2 == 0 ? 1.0 : -1.0);
        ImuSample sample;
        sample.time = GNSSTime(2200, 100000.0 + t);
        sample.accel_raw = Eigen::Vector3d(accel, 0.0, kGravity + 0.02 * vibration);
        sample.gyro_raw_radps = Eigen::Vector3d(0.001 * vibration, 0.0, 0.0);
        processor.processImuSample(sample);
        if (i % 10 != 0 || !processor.isInitialized()) continue;
        const Eigen::Vector3d velocity = r0 * Eigen::Vector3d(speed + (lose_rest_level && !moving ? 0.3 : 0.0), 0.0, 0.0);
        const Eigen::Vector3d position = r0 * Eigen::Vector3d(distance, 0.0, 0.0);
        PositionSolution fix;
        fix.time = sample.time;
        fix.has_velocity = true;
        fix.velocity_ecef = Eigen::Vector3d(velocity.z(), velocity.x(), velocity.y());
        fix.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
        if (t <= 18.0) {
            fix.status = SolutionStatus::FIXED;
            fix.num_satellites = 10;
            fix.position_ecef = Eigen::Vector3d(6378137.0 + position.z(), position.x(), position.y());
            fix.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
            processor.processGnssSolution(fix);
        } else if (velocity_only_epochs) {
            processor.processGnssVelocity(fix);
        }
    }
    EXPECT_TRUE(processor.isHeadingAligned());
    return processor.state().nominal.velocity_enu.norm();
}

TEST(FusionProcessorSyntheticTest, AnOldGnssSpeedDoesNotStopACreepingCar) {
    EXPECT_EQ(LooseCouplingProcessor::Config().zupt_gnss_speed_max_age_s, 0.0);
    EXPECT_LT(speedAfterCreepingWithoutGnss(0.0, false), 1.0);  // taken for a stand-still
    EXPECT_NEAR(speedAfterCreepingWithoutGnss(2.0, false), 2.0, 0.2);
    // Without a level learned at rest the last speed still decides.
    EXPECT_LT(speedAfterCreepingWithoutGnss(2.0, false, true), 1.0);
}

TEST(FusionProcessorSyntheticTest, AQuietStartWithoutGnssIsNoStandStill) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().zupt_strict_rest_without_gnss);
    EXPECT_LT(speedAfterCreepingWithoutGnss(2.0, false, false, false, true), 1.0);  // vibration alone misses it
    EXPECT_NEAR(speedAfterCreepingWithoutGnss(2.0, false, false, true, true), 2.0, 0.2);
    EXPECT_NEAR(speedAfterCreepingWithoutGnss(2.0, false, false, true), 2.0, 0.2);
}

// GNSS is lost at a stop, then the car drives and stops again while the IMU
// reads `missed` m/s^2 too little. Returns the speed after 20 s at rest.
double speedAtRestAfterAWrongDrive(bool overrides, double missed) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.5;
    config.lever_arm_body.setZero();
    config.zupt_gnss_speed_max_age_s = 2.0;
    config.zupt_strict_rest_without_gnss = true;
    config.zupt_rest_overrides_speed = overrides;
    LooseCouplingProcessor processor(config);
    Eigen::Matrix3d r0 = Eigen::Matrix3d::Identity();
    double speed = 0.0, distance = 0.0;
    for (int i = 0; i <= 6000; ++i) {
        const double t = i * kDt;
        const bool first = t > 5.0 && t <= 17.0, second = t > 20.0 && t <= 40.0;
        const double accel = first ? (t <= 11.0 ? 1.0 : -1.0) : second ? (t <= 30.0 ? 1.0 : -1.0) : 0.0;
        if (i == 500) r0 = processor.state().nominal.attitude_body_to_enu.toRotationMatrix();
        speed += accel * kDt;
        distance += speed * kDt;
        const double vibration = (first || second ? 3.0 : 1.0) * (i % 2 == 0 ? 1.0 : -1.0);
        ImuSample sample;
        sample.time = GNSSTime(2200, 100000.0 + t);
        sample.accel_raw = Eigen::Vector3d(accel - (second ? missed : 0.0), 0.0, kGravity + 0.02 * vibration);
        sample.gyro_raw_radps = Eigen::Vector3d(0.001 * vibration, 0.0, 0.0);
        processor.processImuSample(sample);
        if (i % 10 != 0 || !processor.isInitialized() || t > 18.0) continue;
        const Eigen::Vector3d velocity = r0 * Eigen::Vector3d(speed, 0.0, 0.0);
        const Eigen::Vector3d position = r0 * Eigen::Vector3d(distance, 0.0, 0.0);
        PositionSolution fix;
        fix.time = sample.time;
        fix.has_velocity = true;
        fix.velocity_ecef = Eigen::Vector3d(velocity.z(), velocity.x(), velocity.y());
        fix.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
        fix.status = SolutionStatus::FIXED;
        fix.num_satellites = 10;
        fix.position_ecef = Eigen::Vector3d(6378137.0 + position.z(), position.x(), position.y());
        fix.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
        processor.processGnssSolution(fix);
    }
    EXPECT_TRUE(processor.isHeadingAligned());
    return processor.state().nominal.velocity_enu.norm();
}

TEST(FusionProcessorSyntheticTest, ASteadyImuOverridesAWrongOwnSpeed) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().zupt_rest_overrides_speed);
    for (const double missed : {0.3, 0.6}) {  // 6 and 12 m/s off
        EXPECT_GT(speedAtRestAfterAWrongDrive(false, missed), 4.0) << missed;
        // The tilt learned from the wrong drive leaves some speed.
        EXPECT_LT(speedAtRestAfterAWrongDrive(true, missed), 1.5) << missed;
    }
}

TEST(GyroRestNoiseTest, MeasuresTheDensityWhateverTheBiasAndASingleKnock) {
    std::mt19937 random(1);
    std::normal_distribution<double> normal;
    const double density = 1e-3, sigma = density / std::sqrt(kDt);
    GyroRestNoise noise;
    const GNSSTime start(2200, 1000.0);
    for (int i = 0; i <= 20000; ++i) {
        const double t = i * kDt;
        Eigen::Vector3d gyro(0.01, -0.02, 0.03);
        for (int k = 0; k < 3; ++k) gyro(k) += sigma * normal(random);
        if (t > 50.0 && t < 50.5) gyro.y() += 0.2;
        const bool at_rest = t < 80.0 || t > 100.0;
        noise.add(start + t, at_rest ? gyro : Eigen::Vector3d(1.0, 1.0, 1.0), at_rest);
        if (t < 10.0) EXPECT_EQ(noise.density(), 0.0);
    }
    EXPECT_NEAR(noise.density(), density, 0.15 * density);
}

// Rest with GNSS until 40 s, then without. Returns the pitch sigma at 60 s.
double pitchSigmaAfterRest(bool from_rest, double gyro_density) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.5;
    config.gyro_noise_from_rest = from_rest;
    LooseCouplingProcessor processor(config);
    std::mt19937 random(2);
    std::normal_distribution<double> normal;
    for (int i = 0; i <= 6000; ++i) {
        ImuSample sample;
        sample.time = GNSSTime(2200, 100000.0 + i * kDt);
        sample.accel_raw = Eigen::Vector3d(0.0, 0.0, kGravity + 0.01 * normal(random));
        for (int k = 0; k < 3; ++k) sample.gyro_raw_radps(k) = gyro_density / std::sqrt(kDt) * normal(random);
        processor.processImuSample(sample);
        if (i % 10 != 0 || i > 4000 || !processor.isInitialized()) continue;
        PositionSolution fix;
        fix.time = sample.time;
        fix.has_velocity = true;
        fix.velocity_ecef.setZero();
        fix.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
        fix.status = SolutionStatus::FIXED;
        fix.num_satellites = 10;
        fix.position_ecef = Eigen::Vector3d(6378137.0, 0.0, 0.0);
        fix.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
        processor.processGnssSolution(fix);
    }
    if (from_rest) EXPECT_NEAR(processor.gyroNoiseDensityAtRest(), gyro_density, 0.3 * gyro_density);
    constexpr int kPitch = fusion_index::ATTITUDE + 1;
    return std::sqrt(processor.state().covariance(kPitch, kPitch));
}

TEST(FusionProcessorSyntheticTest, NoisyGyrosAtRestRaiseTheGyroNoise) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().gyro_noise_from_rest);
    EXPECT_GT(pitchSigmaAfterRest(true, 1e-3), 1.5 * pitchSigmaAfterRest(false, 1e-3));
    EXPECT_EQ(pitchSigmaAfterRest(true, 1e-5), pitchSigmaAfterRest(false, 1e-5));  // never lower
}

TEST(RestVibrationTest, SteadyNeedsTwoQuietSecondsWithoutAChangeOfTheMeanAcceleration) {
    RestVibration rest;
    const GNSSTime start(2200, 1000.0);
    // The times at which steady() holds: at rest until 20 s, 0.3 m/s^2 for 5 s, then a constant 1.5 m/s.
    std::vector<double> steady;
    for (int i = 0; i <= 3500; ++i) {
        const double t = i * kDt, sign = i % 2 == 0 ? 1.0 : -1.0;
        rest.addImu(start + t, Eigen::Vector3d(t > 20.0 && t <= 25.0 ? 0.3 : 0.0, 0.0, kGravity + 0.02 * sign),
                    Eigen::Vector3d(0.001 * sign, 0.0, 0.0));
        if (i % 20 == 0 && t < 18.0) rest.addGnssSpeed(0.0);
        EXPECT_FALSE(t > 20.1 && t < 22.0 && !rest.quiet()) << t;
        if (rest.steady(start + t)) steady.push_back(t);
    }
    ASSERT_FALSE(steady.empty());
    const auto count = [&](double from, double to) {
        return std::count_if(steady.begin(), steady.end(), [&](double t) { return t > from && t < to; });
    };
    EXPECT_GT(count(10.0, 20.0), 950);
    EXPECT_EQ(count(20.4, 23.5), 0);  // the start
    EXPECT_EQ(count(25.4, 28.5), 0);  // the end of the acceleration
}

TEST(FusionProcessorSyntheticTest, VelocityWithoutAPositionCorrectsTheSpeed) {
    EXPECT_NEAR(speedAfterCreepingWithoutGnss(0.0, true), 2.0, 0.1);
    LooseCouplingProcessor processor{LooseCouplingProcessor::Config()};  // before the latch, or the first position, it is ignored
    PositionSolution velocity;
    velocity.has_velocity = true;
    velocity.velocity_ecef = Eigen::Vector3d(1.0, 2.0, 3.0);
    processor.processGnssVelocity(velocity);
    EXPECT_TRUE(processor.state().nominal.velocity_enu.isZero());
}

// Largest tilt after a FIX that ends 5 m of FLOAT error, with a good Doppler
// velocity throughout; *final_position_error_m is the error 5 s later.
double tiltAfterAFixEndsAFloatError(bool keep_velocity, bool with_doppler, double* final_position_error_m) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.5;
    config.lever_arm_body.setZero();
    config.zupt_enable = false;
    config.position_consider_attitude_above_nis_per_observation = 9.0;
    config.gross_position_keeps_velocity = keep_velocity;
    LooseCouplingProcessor processor(config);
    Eigen::Matrix3d r0 = Eigen::Matrix3d::Identity();
    double speed = 0.0, distance = 0.0, max_tilt = 0.0;
    for (int i = 0; i <= 3500; ++i) {
        const double t = i * kDt;
        const double accel = t > 3.0 && t <= 8.0 ? 1.0 : 0.0;
        if (i == 300) r0 = processor.state().nominal.attitude_body_to_enu.toRotationMatrix();
        speed += accel * kDt;
        distance += speed * kDt;
        ImuSample sample;
        sample.time = GNSSTime(2200, 100000.0 + t);
        sample.accel_raw = Eigen::Vector3d(accel, 0.0, kGravity);
        processor.processImuSample(sample);
        if (!processor.isInitialized()) continue;
        const bool wrong_float = t > 20.0 && t <= 30.0;
        if (t > 30.0) {
            const Eigen::Vector3d up = processor.state().nominal.attitude_body_to_enu * Eigen::Vector3d::UnitZ();
            max_tilt = std::max(max_tilt, std::acos(std::min(1.0, up.z())));
        }
        if (i % 20 != 0) continue;
        const Eigen::Vector3d velocity = r0 * Eigen::Vector3d(speed, 0.0, 0.0);
        const Eigen::Vector3d truth = r0 * Eigen::Vector3d(distance, 0.0, 0.0);
        const double error = wrong_float ? 5.0 : 0.0;
        const Eigen::Vector3d position = truth + r0 * Eigen::Vector3d(0.0, error, 0.0);
        PositionSolution fix;
        fix.time = sample.time;
        fix.status = wrong_float ? SolutionStatus::FLOAT : SolutionStatus::FIXED;
        fix.num_satellites = 10;
        fix.position_ecef = Eigen::Vector3d(6378137.0 + position.z(), position.x(), position.y());
        fix.position_covariance = (wrong_float ? 0.25 : 0.01) * Eigen::Matrix3d::Identity();
        fix.has_velocity = with_doppler || t <= 18.0;
        fix.velocity_ecef = Eigen::Vector3d(velocity.z(), velocity.x(), velocity.y());
        fix.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
        processor.processGnssSolution(fix);
        *final_position_error_m = (processor.state().nominal.position_enu - truth).norm();
    }
    EXPECT_TRUE(processor.isHeadingAligned());
    return max_tilt * 180.0 / M_PI;
}

TEST(FusionProcessorSyntheticTest, AFixThatEndsAFloatErrorDoesNotTiltTheVehicle) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().gross_position_keeps_velocity);
    double off_error = 0.0, on_error = 0.0;
    const double off = tiltAfterAFixEndsAFloatError(false, true, &off_error);
    const double on = tiltAfterAFixEndsAFloatError(true, true, &on_error);
    EXPECT_LT(on, 0.5 * off);
    EXPECT_LT(on_error, 0.1);
    // Without a recent velocity the position still corrects it: no difference.
    double off_alone = 0.0, on_alone = 0.0;
    const double tilt_alone = tiltAfterAFixEndsAFloatError(false, false, &off_alone);
    EXPECT_EQ(tiltAfterAFixEndsAFloatError(true, false, &on_alone), tilt_alone);
    EXPECT_EQ(on_alone, off_alone);
}

// Position error (m) at the given seconds after 60 s without GNSS in which the
// accelerometer is off by 0.3 m/s^2. `drift`: m/s of the new positions that their
// Doppler velocity does not have.
std::vector<double> errorsAfterAnOutage(double return_after_s, double drift, const std::vector<double>& at) {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.5;
    config.lever_arm_body = Eigen::Vector3d(0.5, 0.0, 1.0);
    config.zupt_enable = false;
    config.max_position_update_nis_per_observation = 9.0;
    config.max_velocity_update_nis_per_observation = 500.0;
    config.position_consider_attitude_above_nis_per_observation = 9.0;
    config.outage_return_after_s = return_after_s;
    LooseCouplingProcessor processor(config);
    Eigen::Matrix3d r0 = Eigen::Matrix3d::Identity();
    double speed = 0.0, distance = 0.0;
    std::vector<double> errors;
    for (int i = 0; i <= 10000 && errors.size() < at.size(); ++i) {
        const double t = i * kDt;
        const double accel = t > 3.0 && t <= 8.0 ? 1.0 : 0.0;
        const bool outage = t > 20.0 && t < 80.0;
        if (i == 300) r0 = processor.state().nominal.attitude_body_to_enu.toRotationMatrix();
        speed += accel * kDt;
        distance += speed * kDt;
        ImuSample sample;
        sample.time = GNSSTime(2200, 100000.0 + t);
        sample.accel_raw = Eigen::Vector3d(accel + (outage ? 0.3 : 0.0), 0.0, kGravity);
        processor.processImuSample(sample);
        if (!processor.isInitialized() || i % 20 != 0 || outage) continue;
        const Eigen::Vector3d velocity = r0 * Eigen::Vector3d(speed, 0.0, 0.0);
        const Eigen::Vector3d truth = r0 * Eigen::Vector3d(distance, 0.0, 0.0);
        const Eigen::Vector3d position =
            truth + r0 * (config.lever_arm_body + Eigen::Vector3d(0.0, t >= 80.0 ? drift * (t - 80.0) : 0.0, 0.0));
        PositionSolution fix;
        fix.time = sample.time;
        fix.status = SolutionStatus::SPP;
        fix.num_satellites = 10;
        fix.position_ecef = Eigen::Vector3d(6378137.0 + position.z(), position.x(), position.y());
        fix.position_covariance = 0.25 * Eigen::Matrix3d::Identity();
        fix.has_velocity = true;
        fix.velocity_ecef = Eigen::Vector3d(velocity.z(), velocity.x(), velocity.y());
        fix.velocity_covariance = 0.01 * Eigen::Matrix3d::Identity();
        processor.processGnssSolution(fix);
        if (t - 80.0 >= at[errors.size()] - 1e-6) {
            // The origin is the first antenna position.
            const Eigen::Vector3d imu = processor.state().nominal.position_enu + r0 * config.lever_arm_body;
            errors.push_back((imu - truth).norm());
        }
    }
    EXPECT_TRUE(processor.isHeadingAligned());
    return errors;
}

TEST(FusionProcessorSyntheticTest, ReturnsToThePositionsAfterAnOutage) {
    EXPECT_EQ(LooseCouplingProcessor::Config().outage_return_after_s, 0.0);
    const auto off = errorsAfterAnOutage(0.0, 0.0, {1.0, 3.0, 10.0});
    const auto on = errorsAfterAnOutage(10.0, 0.0, {1.0, 3.0, 10.0});
    ASSERT_EQ(on.size(), 3u);
    EXPECT_GT(off[0], 100.0);
    EXPECT_GT(off[1], 100.0);
    EXPECT_EQ(on[0], off[0]);  // not before 2 s
    EXPECT_LT(on[1], 2.0);
    EXPECT_LT(on[2], 2.0);
    // Shorter than asked for, or positions that do not move as their velocity says.
    EXPECT_EQ(errorsAfterAnOutage(100.0, 0.0, {10.0}), errorsAfterAnOutage(0.0, 0.0, {10.0}));
    EXPECT_EQ(errorsAfterAnOutage(10.0, 20.0, {10.0}), errorsAfterAnOutage(0.0, 20.0, {10.0}));
}

// velocity_consistency_v8 (l): reanchor_requires_prefit_gate_pass. Both
// re-anchors refuse a solution flagged float_prefit_gate_exceeded.
TEST(FusionProcessorSyntheticTest, ReanchorPrefitGateDefaultsOffAndFlagIsIgnored) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().reanchor_requires_prefit_gate_pass);
    EXPECT_FALSE(PositionSolution{}.float_prefit_gate_exceeded);
    FloatGateRecoveryHarness h(0, 1.0);  // option off
    h.send(SolutionStatus::SPP, Eigen::Vector3d(0.0, 0.0, 0.0), 5.0);
    h.skip(10.0);
    h.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1, /*prefit_gate_exceeded=*/true);
    EXPECT_TRUE(h.processor().lastGnssPositionReanchored());
    EXPECT_FALSE(h.processor().lastGnssPositionReanchorRefusedByPrefitGate());
    EXPECT_NEAR((h.antennaEnu() - Eigen::Vector3d(25.0, 0.0, 0.0)).norm(), 0.0, 1e-6);
}

TEST(FusionProcessorSyntheticTest, PostGapReanchorRefusesFlaggedSolutionOnlyWhenRequired) {
    FloatGateRecoveryHarness h(0, 1.0, /*require_prefit_gate_pass=*/true);
    h.send(SolutionStatus::SPP, Eigen::Vector3d(0.0, 0.0, 0.0), 5.0);
    h.skip(10.0);
    const Eigen::Vector3d before = h.antennaEnu();
    h.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1, true);
    EXPECT_FALSE(h.processor().lastGnssPositionReanchored());
    EXPECT_FALSE(h.processor().lastGnssPositionUpdateApplied());
    EXPECT_TRUE(h.processor().lastGnssPositionReanchorRefusedByPrefitGate());
    EXPECT_LT((h.antennaEnu() - before).norm(), 1.0);
    // The gap is still open: an unflagged solution is re-anchored at once.
    h.send(SolutionStatus::FLOAT, Eigen::Vector3d(25.0, 0.0, 0.0), 0.1, false);
    EXPECT_TRUE(h.processor().lastGnssPositionReanchored());
    EXPECT_FALSE(h.processor().lastGnssPositionReanchorRefusedByPrefitGate());
    EXPECT_NEAR((h.antennaEnu() - Eigen::Vector3d(25.0, 0.0, 0.0)).norm(), 0.0, 1e-6);
}

TEST(FusionProcessorSyntheticTest, RejectionPatienceReanchorRefusesFlaggedSolutionOnlyWhenRequired) {
    for (const bool required : {false, true}) {
        FloatGateRecoveryHarness h(3, 0.0, required);
        const Eigen::Vector3d float_enu(25.0, 0.0, 0.0);
        for (int i = 0; i < 2; ++i) {
            h.send(SolutionStatus::SPP, Eigen::Vector3d(12.0, 0.0, 0.0), 5.0);
            h.send(SolutionStatus::FLOAT, float_enu, 0.1, true);
        }
        h.send(SolutionStatus::SPP, Eigen::Vector3d(12.0, 0.0, 0.0), 5.0);
        h.send(SolutionStatus::FLOAT, float_enu, 0.1, true);
        EXPECT_EQ(h.processor().lastGnssPositionReanchored(), !required) << required;
        EXPECT_EQ(h.processor().lastGnssPositionReanchorRefusedByPrefitGate(), required) << required;
        if (required) {
            // The streak is not consumed: the next unflagged solution re-anchors.
            h.send(SolutionStatus::SPP, Eigen::Vector3d(12.0, 0.0, 0.0), 5.0);
            h.send(SolutionStatus::FLOAT, float_enu, 0.1, false);
            EXPECT_TRUE(h.processor().lastGnssPositionReanchored());
            EXPECT_NEAR((h.antennaEnu() - float_enu).norm(), 0.0, 1e-6);
        }
    }
}

// velocity_consistency_v5: direction test at the heading latch. A paired
// "off"/"on" processor sees identical input; the body moves along +X
// (body_accel_x > 0) or -X (< 0) of the filter's own pre-motion attitude R0,
// so the GNSS course is the direction of travel and the true body +X course
// is the course of R0 * UnitX.
class LatchDirectionHarness {
public:
    LatchDirectionHarness(double body_accel_x, bool vibrate, bool zupt_enable)
        : body_accel_x_(body_accel_x), vibrate_(vibrate) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.5;
        config.zupt_enable = zupt_enable;
        config.lever_arm_body.setZero();
        off_ = std::make_unique<LooseCouplingProcessor>(config);
        config.heading_latch_direction_test = true;
        on_ = std::make_unique<LooseCouplingProcessor>(config);
    }

    // Runs until both processors latched (or 10 s) and records the body +X
    // course at each processor's own latch epoch.
    void run() {
        const double t0 = 100000.0;
        Eigen::Matrix3d r0 = Eigen::Matrix3d::Identity();
        for (int i = 0; i <= 1000; ++i) {
            const double t = i * kDt;
            const bool moving = t > 3.0 + 1e-9;
            if (!moving && i == 300) r0 = on_->state().nominal.attitude_body_to_enu.toRotationMatrix();
            const double a_x = moving ? body_accel_x_ : 0.0;
            ImuSample sample;
            sample.time = GNSSTime(2200, t0 + t);
            const double vib = vibrate_ ? ((i % 2 == 0) ? 1.5 : -1.5) : 0.0;
            sample.accel_raw = Eigen::Vector3d(a_x, 0.0, kGravity + vib);
            off_->processImuSample(sample);
            on_->processImuSample(sample);
            if (i % 10 != 0 || !on_->isInitialized()) continue;
            const double age = moving ? t - 3.0 : 0.0;
            const Eigen::Vector3d velocity_enu = r0 * Eigen::Vector3d(body_accel_x_ * age, 0.0, 0.0);
            const Eigen::Vector3d position_enu =
                r0 * Eigen::Vector3d(0.5 * body_accel_x_ * age * age, 0.0, 0.0);
            PositionSolution fix;
            fix.time = sample.time;
            fix.status = SolutionStatus::SPP;
            fix.num_satellites = 8;
            // ENU -> ECEF at lat 0, lon 0: east = y, north = z, up = x.
            fix.position_ecef = Eigen::Vector3d(6378137.0 + position_enu.z(), position_enu.x(), position_enu.y());
            fix.position_covariance = Eigen::Matrix3d::Identity();
            fix.has_velocity = true;
            fix.velocity_ecef = Eigen::Vector3d(velocity_enu.z(), velocity_enu.x(), velocity_enu.y());
            fix.velocity_covariance = 0.04 * Eigen::Matrix3d::Identity();
            const bool off_before = off_->isHeadingAligned();
            const bool on_before = on_->isHeadingAligned();
            off_->processGnssSolution(fix);
            on_->processGnssSolution(fix);
            if (!off_before && off_->isHeadingAligned()) {
                off_latch_time_ = sample.time.tow;
                off_course_deg_ = bodyXCourseDeg(*off_);
            }
            if (!on_before && on_->isHeadingAligned()) {
                on_latch_time_ = sample.time.tow;
                on_course_deg_ = bodyXCourseDeg(*on_);
            }
            if (!off_->isHeadingAligned() && !on_->isHeadingAligned()) {
                // Before the latch the option is observationally inert.
                EXPECT_EQ((off_->state().covariance - on_->state().covariance).norm(), 0.0);
                EXPECT_EQ((off_->state().nominal.velocity_enu - on_->state().nominal.velocity_enu).norm(), 0.0);
                EXPECT_EQ(off_->state().nominal.attitude_body_to_enu.coeffs(),
                          on_->state().nominal.attitude_body_to_enu.coeffs());
            }
            if (off_->isHeadingAligned() && on_->isHeadingAligned()) break;
        }
        true_body_x_course_deg_ = courseDeg(r0.col(0));
        travel_course_deg_ = courseDeg(body_accel_x_ >= 0.0 ? r0.col(0) : Eigen::Vector3d(-r0.col(0)));
    }

    static double courseDeg(const Eigen::Vector3d& enu) {
        return std::atan2(enu.x(), enu.y()) * 180.0 / M_PI;
    }
    static double bodyXCourseDeg(const LooseCouplingProcessor& processor) {
        return courseDeg(processor.state().nominal.attitude_body_to_enu.toRotationMatrix().col(0));
    }
    static double angleDiffDeg(double a, double b) { return std::remainder(a - b, 360.0); }

    LooseCouplingProcessor& off() { return *off_; }
    LooseCouplingProcessor& on() { return *on_; }
    double offCourseDeg() const { return off_course_deg_; }
    double onCourseDeg() const { return on_course_deg_; }
    double offLatchTime() const { return off_latch_time_; }
    double onLatchTime() const { return on_latch_time_; }
    double trueBodyXCourseDeg() const { return true_body_x_course_deg_; }
    double travelCourseDeg() const { return travel_course_deg_; }

private:
    double body_accel_x_;
    bool vibrate_;
    std::unique_ptr<LooseCouplingProcessor> off_, on_;
    double off_course_deg_ = std::numeric_limits<double>::quiet_NaN();
    double on_course_deg_ = std::numeric_limits<double>::quiet_NaN();
    double off_latch_time_ = -1.0, on_latch_time_ = -1.0;
    double true_body_x_course_deg_ = 0.0, travel_course_deg_ = 0.0;
};

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionTestDefaultsOff) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().heading_latch_direction_test);
    LooseCouplingProcessor processor{LooseCouplingProcessor::Config()};
    EXPECT_FALSE(processor.longitudinalVelocityValid());
    EXPECT_EQ(processor.longitudinalVelocityMps(), 0.0);
    EXPECT_FALSE(processor.lastLatchDirectionFlipped());
    EXPECT_EQ(processor.latchDirectionFlipCount(), 0U);
}

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionTestFlipsAReverseStart) {
    for (const bool zupt_enable : {true, false}) {
        LatchDirectionHarness h(-1.0, /*vibrate=*/false, zupt_enable);
        h.run();
        ASSERT_TRUE(h.off().isHeadingAligned()) << zupt_enable;
        ASSERT_TRUE(h.on().isHeadingAligned()) << zupt_enable;
        // Latch time is unchanged by the option.
        EXPECT_EQ(h.offLatchTime(), h.onLatchTime());
        // Option off: heading = course of travel, 180 deg from the true heading.
        EXPECT_NEAR(LatchDirectionHarness::angleDiffDeg(h.offCourseDeg(), h.travelCourseDeg()), 0.0, 0.1);
        EXPECT_NEAR(std::abs(LatchDirectionHarness::angleDiffDeg(h.offCourseDeg(), h.trueBodyXCourseDeg())),
                    180.0, 0.1);
        // Option on: course + 180 deg, i.e. the true body +X direction.
        EXPECT_NEAR(LatchDirectionHarness::angleDiffDeg(h.onCourseDeg(), h.trueBodyXCourseDeg()), 0.0, 0.1);
        EXPECT_NEAR(std::abs(LatchDirectionHarness::angleDiffDeg(h.onCourseDeg(), h.offCourseDeg())), 180.0, 0.1);
        EXPECT_TRUE(h.on().longitudinalVelocityValid());
        EXPECT_LT(h.on().lastLatchLongitudinalVelocityMps(), -0.3);
        EXPECT_TRUE(h.on().lastLatchDirectionFlipped());
        EXPECT_EQ(h.on().latchDirectionFlipCount(), 1U);
        EXPECT_FALSE(h.off().lastLatchDirectionFlipped());
        EXPECT_EQ(h.off().latchDirectionFlipCount(), 0U);
        EXPECT_FALSE(h.off().longitudinalVelocityValid());
    }
}

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionTestKeepsAForwardStart) {
    LatchDirectionHarness h(1.0, /*vibrate=*/false, /*zupt_enable=*/true);
    h.run();
    ASSERT_TRUE(h.off().isHeadingAligned());
    ASSERT_TRUE(h.on().isHeadingAligned());
    EXPECT_EQ(h.offLatchTime(), h.onLatchTime());
    EXPECT_NEAR(LatchDirectionHarness::angleDiffDeg(h.offCourseDeg(), h.trueBodyXCourseDeg()), 0.0, 0.1);
    EXPECT_NEAR(LatchDirectionHarness::angleDiffDeg(h.onCourseDeg(), h.trueBodyXCourseDeg()), 0.0, 0.1);
    EXPECT_TRUE(h.on().longitudinalVelocityValid());
    EXPECT_GT(h.on().lastLatchLongitudinalVelocityMps(), 0.3);
    EXPECT_FALSE(h.on().lastLatchDirectionFlipped());
    EXPECT_EQ(h.on().latchDirectionFlipCount(), 0U);
    // With nothing flipped, the whole state is identical to the option off.
    EXPECT_EQ(h.off().state().nominal.attitude_body_to_enu.coeffs(),
              h.on().state().nominal.attitude_body_to_enu.coeffs());
    EXPECT_EQ((h.off().state().covariance - h.on().state().covariance).norm(), 0.0);
}

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionTestNeedsAStationarySampleAfterInitialization) {
    // Constant vibration keeps the ZUPT stationarity condition from ever
    // holding after initialization, so v_long is never validated and the
    // (otherwise negative) integral is not trusted: no flip.
    LatchDirectionHarness h(-1.0, /*vibrate=*/true, /*zupt_enable=*/true);
    h.run();
    ASSERT_TRUE(h.off().isHeadingAligned());
    ASSERT_TRUE(h.on().isHeadingAligned());
    EXPECT_FALSE(h.on().longitudinalVelocityValid());
    EXPECT_LT(h.on().longitudinalVelocityMps(), 0.0);
    EXPECT_FALSE(h.on().lastLatchDirectionFlipped());
    EXPECT_EQ(h.on().latchDirectionFlipCount(), 0U);
    EXPECT_TRUE(std::isnan(h.on().lastLatchLongitudinalVelocityMps()));
    EXPECT_NEAR(LatchDirectionHarness::angleDiffDeg(h.onCourseDeg(), h.offCourseDeg()), 0.0, 1e-9);
    EXPECT_EQ(h.offLatchTime(), h.onLatchTime());
}

// Reverse-start check (Config::heading_latch_direction_check). After a
// 3 s static window the body moves along +X (direction > 0) or -X (< 0) of
// the filter's own pre-motion attitude R0, with a speed-change rate that
// varies over time (0.9 +- 0.4 m/s^2, period 2 s), or not at all with
// constant_rate. GNSS fixes
// at 10 Hz give the velocity along R0 * (direction * speed, 0, 0).
class LatchDirectionCheckHarness {
public:
    LatchDirectionCheckHarness(double direction, bool constant_rate,
                               void (*tune)(LooseCouplingProcessor::Config&) = nullptr,
                               double mean_rate = 0.9)
        : direction_(direction), constant_rate_(constant_rate), mean_rate_(mean_rate) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.5;
        config.lever_arm_body.setZero();
        off_ = std::make_unique<LooseCouplingProcessor>(config);
        config.heading_latch_direction_check = true;
        if (tune != nullptr) tune(config);
        on_ = std::make_unique<LooseCouplingProcessor>(config);
    }

    double rate(double moving_s) const {
        return constant_rate_ ? mean_rate_ : mean_rate_ + 0.4 * std::sin(2.0 * M_PI * moving_s / 2.0);
    }
    double speed(double moving_s) const {
        if (constant_rate_) return mean_rate_ * moving_s;
        return mean_rate_ * moving_s + 0.4 * (1.0 - std::cos(2.0 * M_PI * moving_s / 2.0)) * 2.0 / (2.0 * M_PI);
    }

    // Runs for duration_s of motion and records each processor's body +X
    // course at its latch and at the end.
    void run(double duration_s) {
        const double t0 = 100000.0;
        Eigen::Matrix3d r0 = Eigen::Matrix3d::Identity();
        const int samples = static_cast<int>((3.0 + duration_s) / kDt);
        for (int i = 0; i <= samples; ++i) {
            const double t = i * kDt;
            const bool moving = t > 3.0 + 1e-9;
            const double moving_s = moving ? t - 3.0 : 0.0;
            if (!moving && i == 300) r0 = on_->state().nominal.attitude_body_to_enu.toRotationMatrix();
            ImuSample sample;
            sample.time = GNSSTime(2200, t0 + t);
            sample.accel_raw = Eigen::Vector3d(moving ? direction_ * rate(moving_s) : 0.0, 0.0, kGravity);
            off_->processImuSample(sample);
            on_->processImuSample(sample);
            if (i % 10 != 0 || !on_->isInitialized()) continue;
            const double v = moving ? speed(moving_s) : 0.0;
            const Eigen::Vector3d velocity_enu = r0 * Eigen::Vector3d(direction_ * v, 0.0, 0.0);
            position_enu_ += velocity_enu * 0.1;
            PositionSolution fix;
            fix.time = sample.time;
            fix.status = SolutionStatus::SPP;
            fix.num_satellites = 8;
            // ENU -> ECEF at lat 0, lon 0: east = y, north = z, up = x.
            fix.position_ecef =
                Eigen::Vector3d(6378137.0 + position_enu_.z(), position_enu_.x(), position_enu_.y());
            fix.position_covariance = Eigen::Matrix3d::Identity();
            fix.has_velocity = true;
            fix.velocity_ecef = Eigen::Vector3d(velocity_enu.z(), velocity_enu.x(), velocity_enu.y());
            fix.velocity_covariance = 0.04 * Eigen::Matrix3d::Identity();
            const bool off_before = off_->isHeadingAligned();
            const bool on_before = on_->isHeadingAligned();
            off_->processGnssSolution(fix);
            on_->processGnssSolution(fix);
            if (!off_before && off_->isHeadingAligned()) off_latch_course_deg_ = bodyXCourseDeg(*off_);
            if (!on_before && on_->isHeadingAligned()) on_latch_course_deg_ = bodyXCourseDeg(*on_);
        }
        true_body_x_course_deg_ = courseDeg(r0.col(0));
    }

    static double courseDeg(const Eigen::Vector3d& enu) { return std::atan2(enu.x(), enu.y()) * 180.0 / M_PI; }
    static double bodyXCourseDeg(const LooseCouplingProcessor& processor) {
        return courseDeg(processor.state().nominal.attitude_body_to_enu.toRotationMatrix().col(0));
    }
    static double angleDiffDeg(double a, double b) { return std::remainder(a - b, 360.0); }

    LooseCouplingProcessor& off() { return *off_; }
    LooseCouplingProcessor& on() { return *on_; }
    double offLatchCourseDeg() const { return off_latch_course_deg_; }
    double onLatchCourseDeg() const { return on_latch_course_deg_; }
    double errorDeg(const LooseCouplingProcessor& processor) const {
        return angleDiffDeg(bodyXCourseDeg(processor), true_body_x_course_deg_);
    }

private:
    double direction_;
    bool constant_rate_;
    double mean_rate_;
    std::unique_ptr<LooseCouplingProcessor> off_, on_;
    Eigen::Vector3d position_enu_ = Eigen::Vector3d::Zero();
    double off_latch_course_deg_ = std::numeric_limits<double>::quiet_NaN();
    double on_latch_course_deg_ = std::numeric_limits<double>::quiet_NaN();
    double true_body_x_course_deg_ = 0.0;
};

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionCheckDefaultsOff) {
    const LooseCouplingProcessor::Config config;
    EXPECT_FALSE(config.heading_latch_direction_check);
    const LooseCouplingProcessor processor{config};
    EXPECT_EQ(processor.latchDirectionCheckFlipCount(), 0U);
    EXPECT_TRUE(std::isnan(processor.lastLatchDirectionLlr()));
}

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionCheckFlipsAReverseStart) {
    for (const bool constant_rate : {false, true}) {
        LatchDirectionCheckHarness h(-1.0, constant_rate);
        h.run(15.0);
        ASSERT_TRUE(h.off().isHeadingAligned());
        ASSERT_TRUE(h.on().isHeadingAligned());
        // Off: the course of travel, 180 deg from the body heading.
        EXPECT_NEAR(std::abs(h.errorDeg(h.off())), 180.0, 2.0);
        // On: the body heading, after one 180 deg turn.
        EXPECT_NEAR(h.errorDeg(h.on()), 0.0, 2.0);
        EXPECT_EQ(h.on().latchDirectionCheckFlipCount(), 1U);
        EXPECT_GT(h.on().lastLatchDirectionLlr(), 8.0);
        EXPECT_EQ(h.off().latchDirectionCheckFlipCount(), 0U);
    }
}

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionCheckKeepsAForwardStart) {
    LatchDirectionCheckHarness h(1.0, /*constant_rate=*/false);
    h.run(15.0);
    ASSERT_TRUE(h.on().isHeadingAligned());
    EXPECT_LT(h.on().lastLatchDirectionLlr(), -3.0);
    EXPECT_EQ(h.on().latchDirectionCheckFlipCount(), 0U);
    // With nothing flipped, the whole state is identical to the option off.
    EXPECT_EQ(h.off().state().nominal.attitude_body_to_enu.coeffs(),
              h.on().state().nominal.attitude_body_to_enu.coeffs());
    EXPECT_EQ((h.off().state().covariance - h.on().state().covariance).norm(), 0.0);
}

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionCheckWaitsForEvidence) {
    // A higher bar than the latch epoch can clear: latched on the course of
    // travel first, then turned to the body heading.
    LatchDirectionCheckHarness h(-1.0, /*constant_rate=*/false, [](LooseCouplingProcessor::Config& c) {
        c.heading_latch_direction_check_config.reverse_llr = 14.0;
    });
    h.run(15.0);
    EXPECT_NEAR(LatchDirectionCheckHarness::angleDiffDeg(h.onLatchCourseDeg(), h.offLatchCourseDeg()), 0.0, 1e-6);
    EXPECT_EQ(h.on().latchDirectionCheckFlipCount(), 1U);
    EXPECT_NEAR(h.errorDeg(h.on()), 0.0, 2.0);
}

TEST(FusionProcessorSyntheticTest, HeadingLatchDirectionCheckLeavesAWeakSteadyStartUndecided) {
    // A steady 0.5 m/s^2 could also be a wrong zero level (sigma 0.3 m/s^2),
    // which is too likely to turn the heading.
    LatchDirectionCheckHarness h(-1.0, /*constant_rate=*/true, nullptr, /*mean_rate=*/0.5);
    h.run(35.0);
    ASSERT_TRUE(h.on().isHeadingAligned());
    EXPECT_EQ(h.on().latchDirectionCheckFlipCount(), 0U);
    EXPECT_GT(h.on().lastLatchDirectionLlr(), 0.0);
    EXPECT_LT(h.on().lastLatchDirectionLlr(), 8.0);
}

// Feeds DirectionEvidence one vehicle at 100 Hz IMU / 5 Hz GNSS: still for 3 s,
// then body-x acceleration `accel` (sign: direction) and a yaw rate.
DirectionEvidence::Decision directionOf(double accel, double yaw_rate, double level, double* llr = nullptr) {
    DirectionEvidence evidence;
    double speed = 0.0;  // along body +X
    double heading = 0.0;  // counter-clockwise from east
    auto decision = DirectionEvidence::Decision::PENDING;
    for (int i = 1; i <= 1500 && decision == DirectionEvidence::Decision::PENDING; ++i) {
        const GNSSTime time(2200, 100000.0 + i * 0.01);
        const bool moving = i > 300;
        const double a = moving ? accel : 0.0;
        const double w = moving ? yaw_rate : 0.0;
        evidence.addImu(time, Eigen::Vector3d(a + level, speed * w + level, 9.8), Eigen::Vector3d(0.0, 0.0, w), 0.01);
        speed += a * 0.01;
        heading += w * 0.01;
        if (i % 20 != 0) continue;
        evidence.addVelocity(time, speed * Eigen::Vector2d(std::cos(heading), std::sin(heading)), 0.05);
        if (i == 500) {
            const double travel = heading + (speed < 0.0 ? M_PI : 0.0);
            evidence.latch(M_PI / 2.0 - travel);
        }
        if (i >= 500) {
            if (llr != nullptr) *llr = evidence.llr();
            decision = evidence.decide();
        }
    }
    return decision;
}

TEST(DirectionEvidenceTest, TellsReverseFromForwardDespiteAnUnknownLevel) {
    for (const double level : {-0.4, 0.0, 0.4}) {
        for (const double yaw_rate : {-0.2, 0.0, 0.2}) {
            EXPECT_EQ(directionOf(0.8, yaw_rate, level), DirectionEvidence::Decision::FORWARD);
            EXPECT_EQ(directionOf(-0.8, yaw_rate, level), DirectionEvidence::Decision::REVERSE);
        }
    }
}

TEST(DirectionEvidenceTest, IsUndecidedWithoutAStandStill) {
    DirectionEvidence evidence;
    for (int i = 1; i <= 400; ++i) {
        const GNSSTime time(2200, 100000.0 + i * 0.1);
        evidence.addImu(time, Eigen::Vector3d(-1.0, 0.0, 9.8), Eigen::Vector3d::Zero(), 0.1);
        evidence.addVelocity(time, Eigen::Vector2d(5.0, 0.0), 0.05);
        if (i == 10) evidence.latch(M_PI / 2.0);
        if (i < 10) continue;
        EXPECT_EQ(evidence.llr(), 0.0);
        if (evidence.decide() == DirectionEvidence::Decision::UNDECIDED) {
            EXPECT_EQ(i, 310);  // the 30 s horizon
            EXPECT_FALSE(evidence.pending());
            return;
        }
    }
    FAIL() << "no decision at the horizon";
}

// velocity_consistency_v10: consider_attitude_and_biases_before_heading_latch.
// The body accelerates along its +X axis (from rest, after a 3 s static
// window) with a constant 0.3 m/s^2 accelerometer bias along +Y that the
// filter does not know, so every GNSS velocity/position update has a
// nonzero innovation that the plain update spreads into roll/pitch and the
// biases. GNSS is exact; one fix per 0.1 s.
class ConsiderBeforeLatchHarness {
public:
    explicit ConsiderBeforeLatchHarness(bool consider, double max_tilt_sigma_rad = 0.0,
                                        bool keep_correlations = false, bool turn_covariance = false) {
        LooseCouplingProcessor::Config config;
        config.align_static_window_s = 0.5;
        config.lever_arm_body.setZero();
        config.consider_attitude_and_biases_before_heading_latch = consider;
        config.latch_max_tilt_sigma_rad = max_tilt_sigma_rad;
        config.latch_tilt_limit_keeps_correlations = keep_correlations;
        config.heading_latch_turns_covariance = turn_covariance;
        processor_ = std::make_unique<LooseCouplingProcessor>(config);
    }

    // Runs 10 s. For each GNSS call, the change of attitude / accel bias /
    // gyro bias across the call is recorded, split by whether the heading was
    // already latched before the call.
    void run(double course_offset_rad = 0.0) {  // of the drive, from the yaw of the static alignment
        const double t0 = 100000.0;
        Eigen::Matrix3d r0 = Eigen::Matrix3d::Identity();
        for (int i = 0; i <= 1000; ++i) {
            const double t = i * kDt;
            const bool moving = t > 3.0 + 1e-9;
            if (!moving && i == 300) {
                r0 = Eigen::AngleAxisd(course_offset_rad, Eigen::Vector3d::UnitZ()) *
                     processor_->state().nominal.attitude_body_to_enu.toRotationMatrix();
            }
            ImuSample sample;
            sample.time = GNSSTime(2200, t0 + t);
            sample.accel_raw = Eigen::Vector3d(moving ? 1.0 : 0.0, 0.3, kGravity);
            processor_->processImuSample(sample);
            if (i % 10 != 0 || !processor_->isInitialized()) continue;
            const double age = moving ? t - 3.0 : 0.0;
            const Eigen::Vector3d velocity_enu = r0 * Eigen::Vector3d(age, 0.0, 0.0);
            const Eigen::Vector3d position_enu = r0 * Eigen::Vector3d(0.5 * age * age, 0.0, 0.0);
            PositionSolution fix;
            fix.time = sample.time;
            fix.status = SolutionStatus::SPP;
            fix.num_satellites = 8;
            fix.position_ecef = Eigen::Vector3d(6378137.0 + position_enu.z(), position_enu.x(), position_enu.y());
            fix.position_covariance = Eigen::Matrix3d::Identity();
            fix.has_velocity = true;
            fix.velocity_ecef = Eigen::Vector3d(velocity_enu.z(), velocity_enu.x(), velocity_enu.y());
            fix.velocity_covariance = 0.04 * Eigen::Matrix3d::Identity();
            const bool aligned_before = processor_->isHeadingAligned();
            const auto before = processor_->state().nominal;
            const Eigen::Matrix<double, 15, 15> covariance_before = processor_->state().covariance;
            processor_->processGnssSolution(fix);
            if (!processor_->lastGnssPositionUpdateApplied()) continue;
            const auto& after = processor_->state().nominal;
            const double change = (after.accel_bias - before.accel_bias).norm() +
                                  (after.gyro_bias - before.gyro_bias).norm() +
                                  (after.attitude_body_to_enu.coeffs() - before.attitude_body_to_enu.coeffs()).norm();
            const bool latched_in_call = !aligned_before && processor_->isHeadingAligned();
            if (latched_in_call) {
                latch_covariance_ = processor_->state().covariance;
                latch_turn_ = after.attitude_body_to_enu.toRotationMatrix() *
                              before.attitude_body_to_enu.toRotationMatrix().transpose();
            }
            if (!aligned_before && !latched_in_call) {
                ++updates_before_latch_;
                max_change_before_latch_ = std::max(max_change_before_latch_, change);
                // The consider states must keep their prior variance, and the
                // covariance must stay symmetric positive definite.
                const Eigen::Matrix<double, 15, 15>& covariance = processor_->state().covariance;
                EXPECT_LT((covariance - covariance.transpose()).norm(), 1e-9);
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 15, 15>> eig(covariance);
                EXPECT_GT(eig.eigenvalues().minCoeff(), 0.0);
                max_consider_variance_gain_ =
                    std::max(max_consider_variance_gain_,
                             (covariance.diagonal().tail<9>() - covariance_before.diagonal().tail<9>())
                                 .cwiseAbs().maxCoeff());
            } else if (aligned_before) {
                ++updates_after_latch_;
                max_change_after_latch_ = std::max(max_change_after_latch_, change);
            }
        }
    }

    LooseCouplingProcessor& processor() { return *processor_; }
    int updatesBeforeLatch() const { return updates_before_latch_; }
    int updatesAfterLatch() const { return updates_after_latch_; }
    double maxChangeBeforeLatch() const { return max_change_before_latch_; }
    double maxChangeAfterLatch() const { return max_change_after_latch_; }
    const Eigen::Matrix<double, 15, 15>& latchCovariance() const { return latch_covariance_; }
    const Eigen::Matrix3d& latchTurn() const { return latch_turn_; }

private:
    std::unique_ptr<LooseCouplingProcessor> processor_;
    int updates_before_latch_ = 0, updates_after_latch_ = 0;
    double max_change_before_latch_ = 0.0, max_change_after_latch_ = 0.0;
    double max_consider_variance_gain_ = 0.0;
    Eigen::Matrix<double, 15, 15> latch_covariance_ = Eigen::Matrix<double, 15, 15>::Zero();
    Eigen::Matrix3d latch_turn_ = Eigen::Matrix3d::Identity();
};

TEST(FusionProcessorSyntheticTest, ConsiderBeforeHeadingLatchDefaultsOff) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().consider_attitude_and_biases_before_heading_latch);
}

TEST(FusionProcessorSyntheticTest, PlainUpdatesBeforeTheLatchCorrectAttitudeAndBiases) {
    // Guards the premise of the next test: with the option off the same input
    // does move the attitude / bias states before the latch.
    ConsiderBeforeLatchHarness off(false);
    off.run();
    ASSERT_TRUE(off.processor().isHeadingAligned());
    ASSERT_GT(off.updatesBeforeLatch(), 0);
    EXPECT_GT(off.maxChangeBeforeLatch(), 1e-6);
}

TEST(FusionProcessorSyntheticTest, ConsiderBeforeHeadingLatchLeavesAttitudeAndBiasesUnchangedUntilTheLatch) {
    ConsiderBeforeLatchHarness on(true);
    on.run();
    ASSERT_TRUE(on.processor().isHeadingAligned());
    ASSERT_GT(on.updatesBeforeLatch(), 0);
    // Zero gain rows: bit-exact, not approximately, unchanged.
    EXPECT_EQ(on.maxChangeBeforeLatch(), 0.0);
    // After the latch the same updates correct them again.
    ASSERT_GT(on.updatesAfterLatch(), 0);
    EXPECT_GT(on.maxChangeAfterLatch(), 1e-6);
}

TEST(FusionProcessorSyntheticTest, LatchTiltLimitBoundsRollAndPitchOnly) {
    EXPECT_EQ(LooseCouplingProcessor::Config().latch_max_tilt_sigma_rad, 0.0);
    constexpr double kLimitRad = 1e-3;
    ConsiderBeforeLatchHarness off(true), on(true, kLimitRad), loose(true, 100.0);
    off.run();
    on.run();
    loose.run();
    ASSERT_TRUE(on.processor().isHeadingAligned());
    constexpr int kRoll = fusion_index::ATTITUDE, kYaw = kRoll + 2;
    for (int axis = kRoll; axis < kYaw; ++axis) {
        EXPECT_GT(off.latchCovariance()(axis, axis), 2.0 * kLimitRad * kLimitRad);
        EXPECT_NEAR(on.latchCovariance()(axis, axis), kLimitRad * kLimitRad, 1e-12);
    }
    EXPECT_EQ(on.latchCovariance()(kYaw, kYaw), off.latchCovariance()(kYaw, kYaw));
    EXPECT_EQ(loose.latchCovariance(), off.latchCovariance());  // a limit above the sigma does nothing
}

TEST(FusionProcessorSyntheticTest, LatchTiltLimitCanKeepTheCorrelations) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().latch_tilt_limit_keeps_correlations);
    constexpr double kLimitRad = 1e-3;
    ConsiderBeforeLatchHarness off(true), drop(true, kLimitRad), keep(true, kLimitRad, true), loose(true, 100.0, true);
    for (ConsiderBeforeLatchHarness* h : {&off, &drop, &keep, &loose}) h->run();
    const auto correlation = [](const Eigen::Matrix<double, 15, 15>& p) {
        const Eigen::Matrix<double, 15, 1> inverse_sigma = p.diagonal().cwiseSqrt().cwiseInverse();
        return Eigen::Matrix<double, 15, 15>(inverse_sigma.asDiagonal() * p * inverse_sigma.asDiagonal());
    };
    constexpr int kRoll = fusion_index::ATTITUDE;
    for (int axis = kRoll; axis < kRoll + 2; ++axis) {
        EXPECT_NEAR(keep.latchCovariance()(axis, axis), kLimitRad * kLimitRad, 1e-12);
    }
    EXPECT_LT((correlation(keep.latchCovariance()) - correlation(off.latchCovariance())).norm(), 1e-9);
    EXPECT_GT((correlation(drop.latchCovariance()) - correlation(off.latchCovariance())).norm(), 1e-2);
    EXPECT_EQ(loose.latchCovariance(), off.latchCovariance());
}

TEST(FusionProcessorSyntheticTest, HeadingLatchCanTurnTheCovariance) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().heading_latch_turns_covariance);
    ConsiderBeforeLatchHarness off(true), on(true, 0.0, false, /*turn_covariance=*/true);
    off.run(2.0);
    on.run(2.0);
    ASSERT_GT((on.latchTurn() - Eigen::Matrix3d::Identity()).norm(), 0.5);  // the latch does turn the vehicle
    Eigen::Matrix<double, 15, 15> turn = Eigen::Matrix<double, 15, 15>::Identity();
    turn.block<3, 3>(fusion_index::POSITION, fusion_index::POSITION) = on.latchTurn();
    turn.block<3, 3>(fusion_index::VELOCITY, fusion_index::VELOCITY) = on.latchTurn();
    const auto expected = (turn * off.latchCovariance() * turn.transpose()).eval();
    EXPECT_LT((on.latchCovariance() - expected).norm(), 1e-9);
    EXPECT_GT((on.latchCovariance() - off.latchCovariance()).norm(), 1e-6);
}

TEST(FusionProcessorSyntheticTest, ConsiderBeforeHeadingLatchStillCorrectsPositionAndVelocity) {
    ConsiderBeforeLatchHarness off(false), on(true);
    off.run();
    on.run();
    // Position/velocity are corrected by the GNSS fixes in both: the final
    // states agree with the truth to within a few metres / decimetres per second.
    const double expected_age = 7.0;
    for (auto* h : {&off, &on}) {
        EXPECT_NEAR(h->processor().state().nominal.velocity_enu.head<2>().norm(), expected_age, 1.0);
    }
}

// Re-alignment over the stand-still before the latch (part of
// consider_attitude_and_biases_before_heading_latch). The IMU stands still on
// a tilted mount (roll ~5 deg, pitch ~3 deg); its first second carries a gyro
// start-up transient of 0.002 rad/s about body x, which the 2 s static window
// averages into the gyro bias (0.001 rad/s). With nothing else correcting the
// bias, that error would integrate into the roll for the whole stand-still.
namespace {
const Eigen::Vector3d kTiltedStillAccel(-0.51, 0.86, 9.76);
struct StandStillRun {
    double tilt_error_deg = 0.0;   // angle between the estimated and the true body up
    double gyro_bias_norm = 0.0;
    double yaw_change_deg = 0.0;   // across the run, after the initialization
    std::size_t realigns = 0;
    double yaw_sigma_deg = 0.0;    // at the end of the run
    double tilt_sigma_deg = 0.0;   // the larger of roll and pitch
    std::size_t yaw_variance_caps = 0;
    double min_covariance_eigenvalue = 0.0;
};
// `burst` makes the IMU vibrate (not stationary) between 60 s and 61 s.
StandStillRun runStandStill(bool consider, double seconds, bool burst = false, bool reset_covariance = false) {
    LooseCouplingProcessor::Config config;
    config.lever_arm_body.setZero();
    config.consider_attitude_and_biases_before_heading_latch = consider;
    config.prelatch_realign_resets_covariance = reset_covariance;
    LooseCouplingProcessor processor(config);
    StandStillRun run;
    double yaw_after_init = 0.0;
    bool have_yaw = false;
    const int samples = static_cast<int>(seconds / kDt);
    for (int i = 0; i <= samples; ++i) {
        const double t = i * kDt;
        ImuSample sample;
        sample.time = GNSSTime(2200, 100000.0 + t);
        sample.accel_raw = kTiltedStillAccel;
        if (burst && t >= 60.0 && t < 61.0) sample.accel_raw.z() += (i % 2 == 0) ? 3.0 : -3.0;
        sample.gyro_raw_radps = t < 1.0 ? Eigen::Vector3d(0.002, 0.0, 0.0) : Eigen::Vector3d::Zero();
        processor.processImuSample(sample);
        if (processor.isInitialized() && !have_yaw) {
            const Eigen::Matrix3d r = processor.state().nominal.attitude_body_to_enu.toRotationMatrix();
            yaw_after_init = std::atan2(r(1, 0), r(0, 0));
            have_yaw = true;
        }
    }
    const Eigen::Matrix3d r = processor.state().nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d up_estimated = r.transpose() * Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d up_true = kTiltedStillAccel.normalized();
    run.tilt_error_deg = std::acos(std::min(1.0, up_estimated.dot(up_true))) * 180.0 / M_PI;
    run.gyro_bias_norm = processor.state().nominal.gyro_bias.norm();
    run.yaw_change_deg = std::abs(std::atan2(r(1, 0), r(0, 0)) - yaw_after_init) * 180.0 / M_PI;
    run.realigns = processor.prelatchRealignCount();
    const Eigen::MatrixXd& covariance = processor.state().covariance;
    constexpr int kYaw = fusion_index::ATTITUDE + 2;
    run.yaw_sigma_deg = std::sqrt(covariance(kYaw, kYaw)) * 180.0 / M_PI;
    run.tilt_sigma_deg =
        std::sqrt(std::max(covariance(kYaw - 2, kYaw - 2), covariance(kYaw - 1, kYaw - 1))) * 180.0 / M_PI;
    run.yaw_variance_caps = processor.prelatchYawVarianceCapCount();
    run.min_covariance_eigenvalue =
        Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(covariance).eigenvalues().minCoeff();
    return run;
}
}  // namespace

TEST(FusionProcessorSyntheticTest, PrelatchRealignmentRemovesAStartUpTransient) {
    const StandStillRun run = runStandStill(/*consider=*/true, 120.0);
    // The 2 s window alone would leave 0.001 rad/s of bias error, ~6.8 deg of
    // roll over 118 s; the re-alignment takes the bias from the stand-still.
    EXPECT_GT(run.realigns, 100U);
    EXPECT_LT(run.gyro_bias_norm, 2e-5);
    EXPECT_LT(run.tilt_error_deg, 0.1);
    EXPECT_LT(run.yaw_change_deg, 1e-6);   // the yaw is kept
}

TEST(FusionProcessorSyntheticTest, PrelatchRealignmentCanResetTheCovarianceItMeasures) {
    EXPECT_FALSE(LooseCouplingProcessor::Config().prelatch_realign_resets_covariance);
    const StandStillRun off = runStandStill(true, 120.0);
    const StandStillRun on = runStandStill(true, 120.0, false, /*reset_covariance=*/true);
    EXPECT_GT(off.tilt_sigma_deg, 30.0);  // grows with the stop although the tilt is right
    EXPECT_LT(on.tilt_sigma_deg, 1.5);
    EXPECT_GT(on.tilt_sigma_deg, on.tilt_error_deg);
    EXPECT_GT(on.yaw_sigma_deg, 170.0);  // a rest says nothing about the yaw
    EXPECT_GT(on.min_covariance_eigenvalue, 0.0);
    EXPECT_EQ(on.tilt_error_deg, off.tilt_error_deg);
}

TEST(FusionProcessorSyntheticTest, PrelatchRealignmentNeedsTheConsiderUpdate) {
    const StandStillRun run = runStandStill(/*consider=*/false, 120.0);
    EXPECT_EQ(run.realigns, 0U);
}

TEST(FusionProcessorSyntheticTest, PrelatchRealignmentRestartsAfterMotion) {
    const StandStillRun plain = runStandStill(/*consider=*/true, 120.0);
    const StandStillRun burst = runStandStill(/*consider=*/true, 120.0, /*burst=*/true);
    // About 1 s of vibration clears the stand-still sums; the next
    // re-alignment needs 2 s of stand-still again, so about 3 fewer happen.
    EXPECT_LT(burst.realigns, plain.realigns);
    EXPECT_GE(burst.realigns + 4, plain.realigns);
    EXPECT_LT(burst.tilt_error_deg, 0.1);
}

// Before the latch the consider update leaves the yaw variance alone and the
// gyro-bias variance adds to it; it is held at the initial (180 deg)^2.
TEST(FusionProcessorSyntheticTest, PrelatchYawVarianceStaysAtTheUnknownYawLevel) {
    const StandStillRun run = runStandStill(/*consider=*/true, 600.0);
    EXPECT_GT(run.yaw_variance_caps, 0U);
    EXPECT_LE(run.yaw_sigma_deg, 180.0 + 1e-9);
    EXPECT_GT(run.yaw_sigma_deg, 179.0);
    EXPECT_GT(run.min_covariance_eigenvalue, -1e-12);
}

TEST(FusionProcessorSyntheticTest, PrelatchYawVarianceCapNeedsTheConsiderUpdate) {
    const StandStillRun run = runStandStill(/*consider=*/false, 600.0);
    EXPECT_EQ(run.yaw_variance_caps, 0U);
}

TEST(FusionProcessorSyntheticTest, LongitudinalVelocityRemovesGravityOfATiltedMount) {
    // A constant tilted specific force (|f| = g) is gravity only: the
    // body-forward kinematic acceleration is 0, whatever the pitch. The
    // z-axis vibration keeps the stationarity condition from resetting v_long.
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.5;
    config.heading_latch_direction_test = true;
    LooseCouplingProcessor processor(config);
    const double pitch = 10.0 * M_PI / 180.0;
    for (int i = 0; i <= 500; ++i) {
        ImuSample sample;
        sample.time = GNSSTime(2200, 100000.0 + i * kDt);
        const double vib = (i % 2 == 0) ? 1.5 : -1.5;
        sample.accel_raw = Eigen::Vector3d(-kGravity * std::sin(pitch), 0.0, kGravity * std::cos(pitch) + vib);
        processor.processImuSample(sample);
    }
    ASSERT_TRUE(processor.isInitialized());
    EXPECT_FALSE(processor.longitudinalVelocityValid());
    EXPECT_NEAR(processor.longitudinalVelocityMps(), 0.0, 0.05);
}

// velocity_consistency_v6: the gyro-bias seed replaces only the window-mean
// gyro bias of the next static-window initialization.
namespace {
const Eigen::Vector3d kWindowGyro(0.012, -0.021, 0.0875);
// Stops at the initializing sample (stop_at_init) so the state compared is the
// initialization itself, before any propagation with the differing bias.
void feedTiltedWindow(LooseCouplingProcessor& processor, double t0, int samples,
                      const Eigen::Vector3d& gyro, bool stop_at_init = true) {
    // Tilted (roll ~ 5 deg, pitch ~ 3 deg) specific force with a nonzero
    // accel bias so attitude and accel bias are both nontrivial.
    const Eigen::Vector3d accel(-0.51, 0.86, 9.76);
    for (int i = 0; i < samples; ++i) {
        ImuSample sample;
        sample.time = GNSSTime(2200, t0 + i * kDt);
        sample.accel_raw = accel;
        sample.gyro_raw_radps = gyro;
        processor.processImuSample(sample);
        if (stop_at_init && processor.isInitialized()) return;
    }
}
LooseCouplingProcessor::Config seedConfig() {
    LooseCouplingProcessor::Config config;
    config.align_static_window_s = 0.5;
    config.zupt_enable = false;
    return config;
}
}  // namespace

TEST(FusionProcessorSyntheticTest, GyroBiasSeedIsOffByDefault) {
    LooseCouplingProcessor processor(seedConfig());
    EXPECT_FALSE(processor.hasPendingGyroBiasSeed());
    EXPECT_FALSE(processor.lastInitializationGyroBiasSeeded());
    EXPECT_FALSE(processor.lastInitializationWindowGyroBias().allFinite());
    feedTiltedWindow(processor, 100000.0, 60, kWindowGyro);
    ASSERT_TRUE(processor.isInitialized());
    EXPECT_FALSE(processor.lastInitializationGyroBiasSeeded());
    EXPECT_FALSE(processor.lastInitializationWindowGyroBias().allFinite());
    EXPECT_NEAR((processor.state().nominal.gyro_bias - kWindowGyro).norm(), 0.0, 1e-12);
}

TEST(FusionProcessorSyntheticTest, GyroBiasSeedReplacesWindowMeanOnly) {
    LooseCouplingProcessor control(seedConfig());
    LooseCouplingProcessor seeded(seedConfig());
    const Eigen::Vector3d seed(-0.0004, 0.0031, -0.0114);
    seeded.seedGyroBiasForNextInitialization(seed);
    EXPECT_TRUE(seeded.hasPendingGyroBiasSeed());
    EXPECT_FALSE(seeded.isInitialized());
    feedTiltedWindow(control, 100000.0, 60, kWindowGyro);
    feedTiltedWindow(seeded, 100000.0, 60, kWindowGyro);
    ASSERT_TRUE(control.isInitialized());
    ASSERT_TRUE(seeded.isInitialized());
    const auto& c = control.state().nominal;
    const auto& n = seeded.state().nominal;
    EXPECT_NEAR((c.gyro_bias - kWindowGyro).norm(), 0.0, 1e-12);
    EXPECT_EQ(n.gyro_bias, seed);
    // Everything else equals the unseeded initialization exactly.
    EXPECT_EQ(n.attitude_body_to_enu.coeffs(), c.attitude_body_to_enu.coeffs());
    EXPECT_EQ(n.accel_bias, c.accel_bias);
    EXPECT_GT(c.accel_bias.norm(), 1e-3);
    EXPECT_EQ(n.velocity_enu, c.velocity_enu);
    EXPECT_EQ(n.position_enu, c.position_enu);
    EXPECT_EQ(n.time.tow, c.time.tow);
    EXPECT_EQ(seeded.state().covariance, control.state().covariance);
    // Diagnostics: seeded, with the replaced window mean recorded.
    EXPECT_TRUE(seeded.lastInitializationGyroBiasSeeded());
    EXPECT_NEAR((seeded.lastInitializationWindowGyroBias() - kWindowGyro).norm(), 0.0, 1e-12);
    EXPECT_FALSE(control.lastInitializationGyroBiasSeeded());
}

TEST(FusionProcessorSyntheticTest, GyroBiasSeedIsConsumedByTheInitialization) {
    LooseCouplingProcessor processor(seedConfig());
    const Eigen::Vector3d seed(0.001, 0.002, 0.003);
    processor.seedGyroBiasForNextInitialization(seed);
    feedTiltedWindow(processor, 100000.0, 60, kWindowGyro);
    ASSERT_TRUE(processor.isInitialized());
    EXPECT_FALSE(processor.hasPendingGyroBiasSeed());
    EXPECT_EQ(processor.state().nominal.gyro_bias, seed);
    // A seed set after initialization is never applied to the running filter.
    const auto before = processor.state().nominal.gyro_bias;
    processor.seedGyroBiasForNextInitialization(Eigen::Vector3d(9.0, 9.0, 9.0));
    feedTiltedWindow(processor, 100001.0, 20, kWindowGyro, false);
    EXPECT_LT((processor.state().nominal.gyro_bias - before).norm(), 1e-3);
    // The next initialization of a fresh processor without a seed uses the
    // window mean (initialization is once per instance; a reset builds a new one).
    LooseCouplingProcessor next(seedConfig());
    feedTiltedWindow(next, 100000.0, 60, kWindowGyro);
    EXPECT_NEAR((next.state().nominal.gyro_bias - kWindowGyro).norm(), 0.0, 1e-12);
    EXPECT_FALSE(next.lastInitializationGyroBiasSeeded());
}

}  // namespace
}  // namespace libgnss
