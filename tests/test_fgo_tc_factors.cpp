// Analytic Jacobians of the factors vendored for the sequential and batch
// IMU/GNSS pipelines, against numerical differentiation.

#include <gtest/gtest.h>

#ifdef GNSSPP_HAS_GTSAM

#include "../src/algorithms/fgo_tc_factors.hpp"

#include <gtsam/base/numericalDerivative.h>

namespace tc = libgnss::fgo_tc;

namespace {

const gtsam::Pose3 kEcefTNav(gtsam::Rot3::RzRyRx(0.3, -0.7, 2.1),
                             gtsam::Point3(-3961905.0, 3348993.7, 3698211.8));
const gtsam::Pose3 kPose(gtsam::Rot3::RzRyRx(0.02, -0.03, 1.1), gtsam::Point3(120.0, -40.0, 3.0));
const gtsam::Vector3 kVel(3.0, -1.5, 0.1);

}  // namespace

TEST(FgoTcFactors, NhcFactorCalibJacobians) {
    const gtsam::Rot3 mount = gtsam::Rot3::RzRyRx(0.001, 0.01, -0.02);
    tc::NhcFactorCalib f(1, 2, 3, gtsam::Vector3(0.01, -0.02, 0.3), gtsam::Vector3(-1.0, 0.0, 0.2),
                         gtsam::noiseModel::Unit::Create(2));
    gtsam::Matrix Hp, Hv, Hm;
    f.evaluateError(kPose, kVel, mount, &Hp, &Hv, &Hm);
    auto e = [&](const gtsam::Pose3& p, const gtsam::Vector3& v, const gtsam::Rot3& m) {
        return gtsam::Vector2(f.evaluateError(p, v, m));
    };
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative31<gtsam::Vector2, gtsam::Pose3, gtsam::Vector3, gtsam::Rot3>(
            e, kPose, kVel, mount), Hp, 1e-7));
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative32<gtsam::Vector2, gtsam::Pose3, gtsam::Vector3, gtsam::Rot3>(
            e, kPose, kVel, mount), Hv, 1e-7));
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative33<gtsam::Vector2, gtsam::Pose3, gtsam::Vector3, gtsam::Rot3>(
            e, kPose, kVel, mount), Hm, 1e-7));
}

TEST(FgoTcFactors, SingleDifferenceDopplerArmJacobians) {
    const gtsam::Point3 rr = kEcefTNav.transformFrom(kPose.translation());
    tc::SingleDifferenceDopplerFactorArm f(
        1, 2, 1200.0, -800.0, 0.1903, 0.1903, gtsam::Point3(-1.4e7, 1.7e7, 1.9e7),
        gtsam::Point3(-1500.0, -2100.0, 900.0), gtsam::Point3(-2.0e7, 1.6e7, 1.4e7),
        gtsam::Point3(1200.0, 1800.0, -2500.0), rr, gtsam::Point3(0.31, 0.0, 0.55), kEcefTNav,
        gtsam::Point3(0.01, -0.02, 0.4), gtsam::noiseModel::Unit::Create(1));
    gtsam::Matrix Hp, Hv;
    f.evaluateError(kPose, kVel, &Hp, &Hv);
    auto e = [&](const gtsam::Pose3& p, const gtsam::Vector3& v) {
        return gtsam::Vector1(f.evaluateError(p, v));
    };
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative21<gtsam::Vector1, gtsam::Pose3, gtsam::Vector3>(e, kPose, kVel),
        Hp, 1e-6));
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative22<gtsam::Vector1, gtsam::Pose3, gtsam::Vector3>(e, kPose, kVel),
        Hv, 1e-6));
}

TEST(FgoTcFactors, GlonassIfbCarrierPhaseJacobians) {
    const gtsam::Point3 base(-3961905.0, 3348993.7, 3698211.8);
    tc::DoubleDifferenceCarrierPhaseIfbFactorArm f(
        1, 2, 3, 4, 2.0e7, 2.0e7 + 10.0, 2.1e7, 2.1e7 - 5.0, gtsam::Point3(-1.0e7, -2.2e6, 2.3e7),
        gtsam::Point3(-7.7e6, 1.9e7, 1.5e7), gtsam::Point3(-1.0e7, -2.2e6, 2.3e7),
        gtsam::Point3(-7.7e6, 1.9e7, 1.5e7), base, 0.1872, 0.1868, 3.0,
        gtsam::Point3(0.31, 0.0, 0.55), kEcefTNav, gtsam::noiseModel::Unit::Create(1));
    const double nr = 12.0, nt = -4.0, ifb = 0.02;
    gtsam::Matrix Hp, Hr, Ht, Hi;
    f.evaluateError(kPose, nr, nt, ifb, &Hp, &Hr, &Ht, &Hi);
    // ~2e7 m ranges: a 1e-5 step loses the derivative to cancellation.
    auto e = [&](const gtsam::Pose3& p) { return gtsam::Vector1(f.evaluateError(p, nr, nt, ifb)); };
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative11<gtsam::Vector1, gtsam::Pose3>(e, kPose, 1e-3), Hp, 1e-5));
    EXPECT_DOUBLE_EQ(Hr(0, 0), 0.1872);
    EXPECT_DOUBLE_EQ(Ht(0, 0), -0.1868);
    EXPECT_DOUBLE_EQ(Hi(0, 0), 3.0);
}

TEST(FgoTcFactors, BatchPointFactorsJacobians) {
    const gtsam::Point3 base(-3961905.0, 3348993.7, 3698211.8);
    const gtsam::Point3 rover = base + gtsam::Point3(150.0, -80.0, 20.0);
    const gtsam::Point3 sr(-1.0e7, -2.2e6, 2.3e7), st(-7.7e6, 1.9e7, 1.5e7);

    tc::SingleDifferenceDopplerFactor fd(
        1, 1200.0, -800.0, 0.1903, 0.1903, gtsam::Point3(-1.4e7, 1.7e7, 1.9e7),
        gtsam::Point3(-1500.0, -2100.0, 900.0), gtsam::Point3(-2.0e7, 1.6e7, 1.4e7),
        gtsam::Point3(1200.0, 1800.0, -2500.0), rover, gtsam::noiseModel::Unit::Create(1));
    gtsam::Matrix Hv;
    fd.evaluateError(kVel, &Hv);
    auto ed = [&](const gtsam::Vector3& v) { return gtsam::Vector1(fd.evaluateError(v)); };
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative11<gtsam::Vector1, gtsam::Vector3>(ed, kVel), Hv, 1e-6));

    // GTSAM's DD range model leaves the Sagnac term out of its Jacobian (~1e-6).
    tc::DoubleDifferenceCarrierPhaseIfbFactor fc(
        1, 2, 3, 4, 2.0e7, 2.0e7 + 10.0, 2.1e7, 2.1e7 - 5.0, sr, st, sr, st, base, 0.1872,
        0.1868, 3.0, gtsam::noiseModel::Unit::Create(1));
    gtsam::Matrix Hp, Hr, Ht, Hi;
    fc.evaluateError(rover, 12.0, -4.0, 0.02, &Hp, &Hr, &Ht, &Hi);
    auto ec = [&](const gtsam::Point3& p) {
        return gtsam::Vector1(fc.evaluateError(p, 12.0, -4.0, 0.02));
    };
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative11<gtsam::Vector1, gtsam::Point3>(ec, rover, 1e-3), Hp, 1e-5));
    EXPECT_DOUBLE_EQ(Hr(0, 0), 0.1872);
    EXPECT_DOUBLE_EQ(Ht(0, 0), -0.1868);
    EXPECT_DOUBLE_EQ(Hi(0, 0), 3.0);

    tc::DoubleDifferencePseudorangeIfbFactor fp(1, 2, 2.0e7, 2.0e7 + 10.0, 2.1e7, 2.1e7 - 5.0,
                                                sr, st, sr, st, base, -2.0,
                                                gtsam::noiseModel::Unit::Create(1));
    gtsam::Matrix Hpp, Hpi;
    fp.evaluateError(rover, 0.3, &Hpp, &Hpi);
    auto ep = [&](const gtsam::Point3& p) { return gtsam::Vector1(fp.evaluateError(p, 0.3)); };
    EXPECT_TRUE(gtsam::assert_equal(
        gtsam::numericalDerivative11<gtsam::Vector1, gtsam::Point3>(ep, rover, 1e-3), Hpp, 1e-5));
    EXPECT_DOUBLE_EQ(Hpi(0, 0), -2.0);
}

#endif  // GNSSPP_HAS_GTSAM
