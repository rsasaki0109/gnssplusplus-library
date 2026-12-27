#include <gtest/gtest.h>

#include <libgnss++/fusion/attitude.hpp>

#include <cmath>
#include <cstdint>

namespace libgnss {
namespace {

TEST(AttitudeTest, SkewMatchesCrossProduct) {
    const Eigen::Vector3d v(1.0, -2.0, 3.0);
    const Eigen::Vector3d x(0.5, 0.25, -1.5);
    const Eigen::Matrix3d skew_v = attitude::skew(v);
    EXPECT_TRUE((skew_v * x).isApprox(v.cross(x), 1e-12));
    EXPECT_TRUE(skew_v.isApprox(-skew_v.transpose(), 1e-12));  // skew-symmetric
}

TEST(AttitudeTest, SmallAngleQuaternionRoundTripsThroughLogMap) {
    const Eigen::Vector3d dtheta(0.01, -0.02, 0.03);
    const Eigen::Quaterniond q = attitude::smallAngleQuaternion(dtheta);
    const Eigen::Vector3d recovered = attitude::quaternionToRotationVector(q);
    EXPECT_TRUE(recovered.isApprox(dtheta, 1e-9));
}

TEST(AttitudeTest, LargerAngleRoundTripsThroughLogMap) {
    const Eigen::Vector3d dtheta(0.3, -0.5, 0.8);
    const Eigen::Quaterniond q = attitude::smallAngleQuaternion(dtheta);
    const Eigen::Vector3d recovered = attitude::quaternionToRotationVector(q);
    EXPECT_TRUE(recovered.isApprox(dtheta, 1e-9));
}

TEST(AttitudeTest, ZeroRotationIsIdentity) {
    const Eigen::Quaterniond q = attitude::smallAngleQuaternion(Eigen::Vector3d::Zero());
    EXPECT_NEAR(q.w(), 1.0, 1e-12);
    EXPECT_NEAR(q.x(), 0.0, 1e-12);
    EXPECT_NEAR(q.y(), 0.0, 1e-12);
    EXPECT_NEAR(q.z(), 0.0, 1e-12);
}

TEST(AttitudeTest, DerivedRotationMatrixIsOrthonormal) {
    const Eigen::Vector3d dtheta(0.15, 0.42, -0.31);
    const Eigen::Quaterniond q = attitude::smallAngleQuaternion(dtheta);
    const Eigen::Matrix3d R = q.toRotationMatrix();
    EXPECT_TRUE((R * R.transpose()).isApprox(Eigen::Matrix3d::Identity(), 1e-10));
    EXPECT_NEAR(R.determinant(), 1.0, 1e-10);
}

TEST(AttitudeTest, CompositionMatchesRotationMatrixProduct) {
    const Eigen::Vector3d a(0.1, 0.0, 0.0);
    const Eigen::Vector3d b(0.0, 0.2, 0.0);
    const Eigen::Quaterniond qa = attitude::smallAngleQuaternion(a);
    const Eigen::Quaterniond qb = attitude::smallAngleQuaternion(b);
    const Eigen::Quaterniond qab = (qa * qb).normalized();

    const Eigen::Matrix3d Ra = qa.toRotationMatrix();
    const Eigen::Matrix3d Rb = qb.toRotationMatrix();
    const Eigen::Matrix3d Rab_expected = Ra * Rb;

    EXPECT_TRUE(qab.toRotationMatrix().isApprox(Rab_expected, 1e-10));
}

TEST(AttitudeTest, QuaternionRotatesVectorLikeAngleAxis) {
    const double angle = 0.7;
    const Eigen::Vector3d axis = Eigen::Vector3d(1.0, 1.0, 1.0).normalized();
    const Eigen::Quaterniond q = attitude::smallAngleQuaternion(angle * axis);
    const Eigen::Vector3d v(1.0, 0.0, 0.0);
    const Eigen::Vector3d rotated_by_q = q * v;
    const Eigen::Vector3d rotated_by_angle_axis = Eigen::AngleAxisd(angle, axis) * v;
    EXPECT_TRUE(rotated_by_q.isApprox(rotated_by_angle_axis, 1e-10));
}

TEST(AttitudeTest, RpyCovarianceAtLevelAttitudeMapsBodyAxesToEulerAngles) {
    // Level, heading 0 deg (body forward = north): FLU yaw = +90 deg about ENU up.
    const Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));
    const Eigen::Vector3d sigma_rad(0.01, 0.02, 0.05);
    const Eigen::Matrix3d cov = sigma_rad.cwiseAbs2().asDiagonal();
    const Eigen::Matrix3d rpy_cov = attitude::fluEnuToFrdNedRpyCovarianceDeg2(q, cov);
    const double deg = 180.0 / M_PI;
    // Body x error -> roll, body y error -> pitch (sign flips, variance does not),
    // body z (up) error -> heading.
    EXPECT_NEAR(std::sqrt(rpy_cov(0, 0)), 0.01 * deg, 1e-6);
    EXPECT_NEAR(std::sqrt(rpy_cov(1, 1)), 0.02 * deg, 1e-6);
    EXPECT_NEAR(std::sqrt(rpy_cov(2, 2)), 0.05 * deg, 1e-6);
    EXPECT_NEAR(rpy_cov(0, 1), 0.0, 1e-9);
    EXPECT_NEAR(rpy_cov(0, 2), 0.0, 1e-9);
}

TEST(AttitudeTest, RpyCovarianceIsContinuousAcrossHeadingSeam) {
    // Heading 0 deg sits on the 0/360 seam; the variance must not explode.
    const Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));
    const Eigen::Matrix3d cov = Eigen::Matrix3d::Identity() * 1e-4;
    const Eigen::Matrix3d rpy_cov = attitude::fluEnuToFrdNedRpyCovarianceDeg2(q, cov);
    EXPECT_NEAR(std::sqrt(rpy_cov(2, 2)), 0.01 * 180.0 / M_PI, 1e-6);
}

TEST(AttitudeTest, RpyCovarianceMatchesMonteCarloWhenTilted) {
    // Pitched/rolled/yawed: heading error couples body x/y/z. Check against sampling.
    const Eigen::Quaterniond q =
        Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitX());
    Eigen::Matrix3d cov;
    cov << 4e-6, 1e-6, 0.0,
           1e-6, 9e-6, 2e-6,
           0.0, 2e-6, 2.5e-5;
    const Eigen::Matrix3d rpy_cov = attitude::fluEnuToFrdNedRpyCovarianceDeg2(q, cov);
    const Eigen::Matrix3d chol = cov.llt().matrixL();
    const Eigen::Vector3d mean = attitude::fluEnuToFrdNedRpyDegrees(q);
    Eigen::Matrix3d sample = Eigen::Matrix3d::Zero();
    std::uint32_t state = 12345u;
    auto uniform = [&state]() {
        state = state * 1664525u + 1013904223u;
        return (static_cast<double>(state) + 0.5) / 4294967296.0;
    };
    const int n = 20000;
    for (int i = 0; i < n; ++i) {
        Eigen::Vector3d z;
        for (int k = 0; k < 3; ++k) {
            z(k) = std::sqrt(-2.0 * std::log(uniform())) * std::cos(2.0 * M_PI * uniform());
        }
        Eigen::Vector3d d = attitude::fluEnuToFrdNedRpyDegrees(q * attitude::smallAngleQuaternion(chol * z)) - mean;
        for (int k = 0; k < 3; ++k) d(k) = std::remainder(d(k), 360.0);
        sample += d * d.transpose();
    }
    sample /= n;
    for (int r = 0; r < 3; ++r) {
        EXPECT_NEAR(std::sqrt(sample(r, r)), std::sqrt(rpy_cov(r, r)), 0.03 * std::sqrt(rpy_cov(r, r)));
    }
}

}  // namespace
}  // namespace libgnss
