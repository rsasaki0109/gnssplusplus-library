#include <gtest/gtest.h>

#include <libgnss++/fusion/rtk_imu_fusion.hpp>

namespace libgnss {
namespace {

const Eigen::Vector3d kBasePositionEcef{-3961904.9530, 3348993.7578, 3698211.7553};

TEST(RtkImuFusionProcessorTest, DefaultConfigLeavesTheRtkFilterUncoupled) {
    RTKProcessor::RTKConfig rtk_config;
    // Caller values of the coupling fields are replaced; the rest is kept.
    rtk_config.use_external_position_prior = true;
    rtk_config.enable_cp_pr_fixed_gate = true;
    rtk_config.ratio_threshold = 2.4;
    const RtkImuFusionProcessor processor(RtkImuFusionProcessor::Config{}, rtk_config,
                                          kBasePositionEcef);
    const auto& applied = processor.rtk().getRTKConfig();
    EXPECT_FALSE(applied.use_external_position_prior);
    EXPECT_FALSE(applied.use_external_position_time_update);
    EXPECT_FALSE(applied.enable_velocity_states);
    EXPECT_FALSE(applied.enable_tdcp_diagnostics);
    EXPECT_FALSE(applied.enable_cp_pr_fixed_gate);
    EXPECT_DOUBLE_EQ(applied.ratio_threshold, 2.4);
}

TEST(RtkImuFusionProcessorTest, ClosedLoopConfigCouplesTheRtkFilter) {
    RtkImuFusionProcessor::Config config;
    config.tc_closed_loop = true;
    config.tc_velocity_states = true;
    config.tc_tdcp_diagnostics = true;
    const RtkImuFusionProcessor processor(config, RTKProcessor::RTKConfig{},
                                          kBasePositionEcef);
    const auto& applied = processor.rtk().getRTKConfig();
    EXPECT_FALSE(applied.use_external_position_prior);
    EXPECT_TRUE(applied.use_external_position_time_update);
    EXPECT_TRUE(applied.enable_velocity_states);
    EXPECT_TRUE(applied.enable_tdcp_diagnostics);
    EXPECT_TRUE(applied.enable_cp_pr_fixed_gate);
}

TEST(RtkImuFusionProcessorTest, InsPriorAndTimeUpdateSetTheirOwnRtkFields) {
    RtkImuFusionProcessor::Config prior_config;
    prior_config.rtk_ins_prior = true;
    const RtkImuFusionProcessor prior(prior_config, RTKProcessor::RTKConfig{},
                                      kBasePositionEcef);
    EXPECT_TRUE(prior.rtk().getRTKConfig().use_external_position_prior);
    EXPECT_FALSE(prior.rtk().getRTKConfig().use_external_position_time_update);

    RtkImuFusionProcessor::Config time_update_config;
    time_update_config.tc_ins_time_update = true;
    const RtkImuFusionProcessor time_update(time_update_config, RTKProcessor::RTKConfig{},
                                            kBasePositionEcef);
    EXPECT_FALSE(time_update.rtk().getRTKConfig().use_external_position_prior);
    EXPECT_TRUE(time_update.rtk().getRTKConfig().use_external_position_time_update);
    EXPECT_FALSE(time_update.rtk().getRTKConfig().enable_cp_pr_fixed_gate);
}

TEST(RtkReseedSettlingTest, TakesTheCodePositionForAFarRtkPositionForAWhileAfterARestart) {
    EXPECT_EQ(RtkImuFusionProcessor::Config{}.output_filter_reseed_settle_s, 0.0);
    PositionSolution spp;
    spp.position_ecef = Eigen::Vector3d(6378137.0, 0.0, 0.0);  // up is x
    spp.position_covariance = 9.0 * Eigen::Matrix3d::Identity();
    const Eigen::Vector3d far(0.0, 5.0, 5.0), near(0.0, 5.0, 3.0), above(20.0, 0.0, 0.0);
    const auto epoch = [&](RtkReseedSettling& settling, double t, SolutionStatus status, const Eigen::Vector3d& offset,
                           bool reseeded, double settle_s, bool expect_changed) {
        PositionSolution rtk;
        rtk.time = GNSSTime(2200, 1000.0 + t);
        rtk.status = status;
        rtk.position_ecef = spp.position_ecef + offset;
        rtk.position_covariance = 0.01 * Eigen::Matrix3d::Identity();
        const Eigen::Vector3d before = rtk.position_ecef;
        EXPECT_EQ(settling.apply(reseeded, settle_s, spp, rtk), expect_changed) << t;
        EXPECT_EQ(rtk.position_ecef, expect_changed ? spp.position_ecef : before) << t;
        EXPECT_EQ(rtk.status, expect_changed ? SolutionStatus::SPP : status) << t;
        EXPECT_DOUBLE_EQ(rtk.position_covariance(0, 0), expect_changed ? 9.0 : 0.01) << t;
    };
    RtkReseedSettling on;
    epoch(on, 0.0, SolutionStatus::FIXED, far, false, 10.0, false);  // no restart yet
    epoch(on, 1.0, SolutionStatus::SPP, far, true, 10.0, false);     // the code position itself
    epoch(on, 2.0, SolutionStatus::FIXED, far, false, 10.0, true);
    epoch(on, 3.0, SolutionStatus::FIXED, near, false, 10.0, false);
    epoch(on, 4.0, SolutionStatus::FIXED, above, false, 10.0, false);
    epoch(on, 11.0, SolutionStatus::FLOAT, far, false, 10.0, true);
    epoch(on, 12.0, SolutionStatus::FIXED, far, false, 10.0, false);
    epoch(on, 13.0, SolutionStatus::SPP, far, true, 10.0, false);    // the next restart
    epoch(on, 14.0, SolutionStatus::FLOAT, far, false, 10.0, true);
    RtkReseedSettling off;
    epoch(off, 1.0, SolutionStatus::SPP, far, true, 0.0, false);
    epoch(off, 2.0, SolutionStatus::FIXED, far, false, 0.0, false);
}

TEST(RtkImuFusionProcessorTest, EpochWithoutObservationsIsInvalidAndHasNoOutput) {
    RtkImuFusionProcessor::Config config;
    config.tc_ins_time_update = true;
    config.tc_closed_loop = true;
    config.independent_output_filter = true;
    RtkImuFusionProcessor processor(config, RTKProcessor::RTKConfig{}, kBasePositionEcef);
    ObservationData rover;
    rover.time = GNSSTime(2200, 100.0);
    ObservationData base;
    base.time = rover.time;
    const NavigationData nav;
    const auto result = processor.processEpoch(rover, base, nav);
    EXPECT_FALSE(result.rtk_valid);
    EXPECT_FALSE(result.rtk.isValid());
    EXPECT_FALSE(result.has_output);
    EXPECT_EQ(processor.counters().tc_update_supplied_count, 0);
    EXPECT_EQ(processor.counters().tc_anchor_count, 0);
    EXPECT_FALSE(processor.fusion().isInitialized());
    EXPECT_FALSE(processor.outputFilter().isOriginSet());
    EXPECT_EQ(processor.closedLoop().diagnostics().anchors, 0u);
}

}  // namespace
}  // namespace libgnss
