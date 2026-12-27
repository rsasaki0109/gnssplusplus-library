#pragma once

#include <Eigen/Dense>

namespace libgnss {
namespace attitude {

/**
 * @brief Skew-symmetric ("cross-product") matrix of a 3-vector, so that
 * skew(v) * x == v.cross(x).
 */
Eigen::Matrix3d skew(const Eigen::Vector3d& v);

/**
 * @brief Exact rotation-vector exponential map: converts a 3D rotation vector
 * (axis * angle, radians) into the corresponding unit quaternion.
 *
 * For the error-state EKF's injection step (docs/design.md 3.6) `dtheta` is a
 * small angle by construction, but the exact exponential map (rather than a
 * first-order `[1, dtheta/2]` truncation) is used throughout so this same
 * helper is correct for both the small-angle injection case and the
 * larger-angle mechanization increments exercised in tests.
 */
Eigen::Quaterniond smallAngleQuaternion(const Eigen::Vector3d& dtheta);

/**
 * @brief Inverse of smallAngleQuaternion(): the rotation-vector logarithmic
 * map of a unit quaternion (axis * angle, radians).
 */
Eigen::Vector3d quaternionToRotationVector(const Eigen::Quaterniond& q);

/// Aerospace 3-2-1 roll/pitch/heading (degrees), body FRD -> world NED.
/// Input is the library's body FLU -> local ENU unit quaternion. Heading is
/// clockwise from north in [0,360); this is an axis convention conversion,
/// not a fitted mounting or heading offset.
Eigen::Vector3d fluEnuToFrdNedRpyDegrees(const Eigen::Quaterniond& q);

/// Covariance (deg^2) of fluEnuToFrdNedRpyDegrees(q) given the covariance
/// (rad^2) of a body-frame rotation-vector error dtheta, q_true =
/// q * exp(dtheta) -- the error-state EKFs' injection convention
/// (LooseCouplingProcessor::injectAndReset()). First-order propagation
/// J * P * J^T with J the central-difference Jacobian of the Euler angles,
/// heading differences wrapped, so it holds across the 0/360 heading seam.
/// Near +-90 deg pitch roll and heading are not separable and their
/// variances grow without bound (gimbal lock), as they should.
Eigen::Matrix3d fluEnuToFrdNedRpyCovarianceDeg2(const Eigen::Quaterniond& q,
                                                const Eigen::Matrix3d& body_error_cov_rad2);

}  // namespace attitude
}  // namespace libgnss
