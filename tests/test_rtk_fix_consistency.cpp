// Fix-float consistency (false-fix detection) and the reported FIX
// covariance (rtk_fix_consistency.hpp).
#include <gtest/gtest.h>

#include <libgnss++/algorithms/rtk.hpp>
#include <libgnss++/algorithms/rtk_fix_consistency.hpp>

#include <cmath>

namespace {

using libgnss::rtk_fix_consistency::evaluate;
using libgnss::rtk_fix_consistency::kChiSquare3Dof999;
using libgnss::rtk_fix_consistency::reportedFixedCovariance;

// Four ambiguities, independent, 0.01 cycle^2 each, each tied to one axis
// of the position (the fourth to none).
struct Problem {
    Eigen::Matrix3d p_float = Eigen::Matrix3d::Identity() * 0.04;
    Eigen::MatrixXd qab = Eigen::MatrixXd::Zero(3, 4);
    Eigen::MatrixXd qb = Eigen::MatrixXd::Identity(4, 4) * 0.01;
    Eigen::VectorXd fixed = Eigen::VectorXd::Zero(4);

    Problem() {
        qab(0, 0) = qab(1, 1) = qab(2, 2) = 0.015;
        fixed << 10.0, -3.0, 7.0, 1.0;
    }
};

TEST(RtkFixConsistencyTest, CorrectFixFitsItsIntegers) {
    Problem p;
    Eigen::VectorXd fl = p.fixed;
    fl << 10.05, -3.08, 7.02, 0.95;  // within 1 sigma (0.1 cycle)
    const auto c = evaluate(p.p_float, p.qab, p.qb, fl, p.fixed);
    ASSERT_TRUE(c.valid);
    EXPECT_EQ(c.ambiguities, 4);
    // (0.05^2 + 0.08^2 + 0.02^2 + 0.05^2) / 0.01 / 4
    EXPECT_NEAR(c.misfit_per_ambiguity, (0.0025 + 0.0064 + 0.0004 + 0.0025) / 0.01 / 4.0, 1e-9);
    EXPECT_LT(c.position_nis, kChiSquare3Dof999);
    // Jump = -Qab Qb^-1 (a_float - a_fixed).
    EXPECT_NEAR(c.jump.x(), -0.015 * 0.05 / 0.01, 1e-9);
    // Conditional covariance: 0.04 - 0.015^2 / 0.01 on each axis.
    EXPECT_NEAR(c.fixed_covariance(0, 0), 0.04 - 0.0225, 1e-9);
    EXPECT_NEAR(c.fixed_covariance(0, 1), 0.0, 1e-12);
}

TEST(RtkFixConsistencyTest, BiasedFloatMisfitsEveryIntegerVector) {
    Problem p;
    Eigen::VectorXd fl = p.fixed;
    fl << 10.45, -2.55, 7.4, 1.45;  // a half-cycle bias on every ambiguity
    const auto c = evaluate(p.p_float, p.qab, p.qb, fl, p.fixed);
    ASSERT_TRUE(c.valid);
    EXPECT_GT(c.misfit_per_ambiguity, 15.0);
    EXPECT_GT(c.position_nis, kChiSquare3Dof999);
}

TEST(RtkFixConsistencyTest, ReportedCovarianceScalesFloorsAndCoversASuspiciousJump) {
    Problem p;
    Eigen::VectorXd fl = p.fixed;
    fl << 10.05, -3.08, 7.02, 0.95;
    const auto good = evaluate(p.p_float, p.qab, p.qb, fl, p.fixed);
    const Eigen::Matrix3d r = reportedFixedCovariance(good, 0.02);
    // misfit < 1: unscaled conditional covariance plus the floor.
    EXPECT_NEAR(r(0, 0), 0.04 - 0.0225 + 0.0004, 1e-9);

    fl << 10.45, -2.55, 7.4, 1.45;
    const auto bad = evaluate(p.p_float, p.qab, p.qb, fl, p.fixed);
    const Eigen::Matrix3d rb = reportedFixedCovariance(bad, 0.0);
    const double expected_xx =
        bad.misfit_per_ambiguity * bad.fixed_covariance(0, 0) + bad.jump.x() * bad.jump.x();
    EXPECT_NEAR(rb(0, 0), expected_xx, 1e-9);
    EXPECT_GE(rb(0, 0), bad.jump.x() * bad.jump.x());
}

TEST(RtkFixConsistencyTest, RejectsMalformedInput) {
    Problem p;
    EXPECT_FALSE(evaluate(p.p_float, p.qab, p.qb, Eigen::VectorXd::Zero(3), p.fixed).valid);
    Eigen::MatrixXd singular = Eigen::MatrixXd::Zero(4, 4);
    EXPECT_FALSE(evaluate(p.p_float, p.qab, singular, p.fixed, p.fixed).valid);
    Eigen::VectorXd nan = p.fixed;
    nan(0) = std::nan("");
    EXPECT_FALSE(evaluate(p.p_float, p.qab, p.qb, nan, p.fixed).valid);
    EXPECT_FALSE(reportedFixedCovariance(evaluate(p.p_float, p.qab, p.qb, nan, p.fixed), 0.02).allFinite());
}

TEST(RtkFixConsistencyTest, ConfigDefaultsLeaveTheSolverUnchanged) {
    const libgnss::RTKProcessor::RTKConfig config;
    EXPECT_EQ(config.max_fix_ambiguity_misfit, 0.0);
    EXPECT_EQ(config.max_fix_float_position_nis, 0.0);
    EXPECT_FALSE(config.report_fixed_covariance);
}

}  // namespace
