#include <libgnss++/fusion/fusion_measurement.hpp>

#include <cmath>

#include <libgnss++/fusion/attitude.hpp>

namespace libgnss {
namespace fusion_measurement {

FusionMeasurementSystem buildGnssPositionUpdate(const FusionState& state,
                                                const Eigen::Vector3d& antenna_position_enu,
                                                const Eigen::Matrix3d& position_covariance_enu,
                                                const Eigen::Vector3d& lever_arm_body) {
    const Eigen::Matrix3d rotation = state.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d predicted = state.nominal.position_enu + rotation * lever_arm_body;

    FusionMeasurementSystem system;
    system.design_matrix = Eigen::MatrixXd::Zero(3, fusion_index::SIZE);
    system.design_matrix.block<3, 3>(0, fusion_index::POSITION) = Eigen::Matrix3d::Identity();
    system.design_matrix.block<3, 3>(0, fusion_index::ATTITUDE) =
        -rotation * attitude::skew(lever_arm_body);
    system.residuals = antenna_position_enu - predicted;
    system.covariance = position_covariance_enu;
    return system;
}

FusionMeasurementSystem buildGnssVelocityUpdate(const FusionState& state,
                                                const Eigen::Vector3d& antenna_velocity_enu,
                                                const Eigen::Matrix3d& velocity_covariance_enu,
                                                const Eigen::Vector3d& lever_arm_body,
                                                const Eigen::Vector3d& angular_rate_body) {
    const Eigen::Matrix3d rotation = state.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d lever_velocity_body = angular_rate_body.cross(lever_arm_body);
    const Eigen::Vector3d predicted =
        state.nominal.velocity_enu + rotation * lever_velocity_body;

    // Note: angular_rate_body is an opaque, already bias-corrected input
    // supplied by the caller (see header doc) rather than being recomputed
    // here from state.nominal.gyro_bias, so this measurement model has no
    // algebraic dependency on the gyro-bias error state dbg -- H's
    // GYRO_BIAS columns are correctly all-zero (perturbing dbg alone does
    // not change h() as actually implemented; a finite-difference Jacobian
    // check against this exact function confirms it).
    FusionMeasurementSystem system;
    system.design_matrix = Eigen::MatrixXd::Zero(3, fusion_index::SIZE);
    system.design_matrix.block<3, 3>(0, fusion_index::VELOCITY) = Eigen::Matrix3d::Identity();
    system.design_matrix.block<3, 3>(0, fusion_index::ATTITUDE) =
        -rotation * attitude::skew(lever_velocity_body);
    system.residuals = antenna_velocity_enu - predicted;
    system.covariance = velocity_covariance_enu;
    return system;
}

FusionMeasurementSystem buildZuptUpdate(const FusionState& state, double sigma_mps) {
    FusionMeasurementSystem system;
    system.design_matrix = Eigen::MatrixXd::Zero(3, fusion_index::SIZE);
    system.design_matrix.block<3, 3>(0, fusion_index::VELOCITY) = Eigen::Matrix3d::Identity();
    system.residuals = -state.nominal.velocity_enu;
    system.covariance = (sigma_mps * sigma_mps) * Eigen::Matrix3d::Identity();
    return system;
}

FusionMeasurementSystem buildNhcUpdate(const FusionState& state,
                                       const Eigen::Vector3d& lever_arm_body,
                                       const Eigen::Vector3d& angular_rate_body,
                                       double sigma_lateral_mps, double sigma_vertical_mps) {
    const Eigen::Matrix3d rotation = state.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d velocity_body_nominal =
        rotation.transpose() * state.nominal.velocity_enu + angular_rate_body.cross(lever_arm_body);

    // Full 3x3 Jacobian blocks of v_body = R^T*v_enu + (omega x lever) w.r.t.
    // [dv, dtheta]; only the lateral (row 1) and vertical (row 2) rows are
    // kept below (NHC does not constrain the forward component).
    // angular_rate_body is an opaque, already bias-corrected input (see
    // buildGnssVelocityUpdate's comment above) -- no GYRO_BIAS column here
    // for the same reason.
    const Eigen::Matrix3d d_dv = rotation.transpose();
    const Eigen::Matrix3d d_dtheta =
        attitude::skew(rotation.transpose() * state.nominal.velocity_enu);

    FusionMeasurementSystem system;
    system.design_matrix = Eigen::MatrixXd::Zero(2, fusion_index::SIZE);
    system.design_matrix.block<1, 3>(0, fusion_index::VELOCITY) = d_dv.row(1);
    system.design_matrix.block<1, 3>(1, fusion_index::VELOCITY) = d_dv.row(2);
    system.design_matrix.block<1, 3>(0, fusion_index::ATTITUDE) = d_dtheta.row(1);
    system.design_matrix.block<1, 3>(1, fusion_index::ATTITUDE) = d_dtheta.row(2);

    system.residuals = Eigen::VectorXd(2);
    system.residuals(0) = -velocity_body_nominal(1);  // lateral (Left)
    system.residuals(1) = -velocity_body_nominal(2);  // vertical (Up)

    system.covariance = Eigen::MatrixXd::Zero(2, 2);
    system.covariance(0, 0) = sigma_lateral_mps * sigma_lateral_mps;
    system.covariance(1, 1) = sigma_vertical_mps * sigma_vertical_mps;
    return system;
}

FusionMeasurementSystem buildNhcUpdateWithMountingYaw(const FusionState& state,
                                                      const Eigen::Vector3d& lever_arm_body,
                                                      const Eigen::Vector3d& angular_rate_body,
                                                      double mounting_yaw_rad, double sigma_lateral_mps,
                                                      double sigma_vertical_mps) {
    const auto plain =
        buildNhcUpdate(state, lever_arm_body, angular_rate_body, sigma_lateral_mps, sigma_vertical_mps);
    const Eigen::Matrix3d rotation = state.nominal.attitude_body_to_enu.toRotationMatrix();
    const Eigen::Vector3d velocity_imu = rotation.transpose() * state.nominal.velocity_enu;
    const Eigen::Vector3d velocity = velocity_imu + angular_rate_body.cross(lever_arm_body);
    const double c = std::cos(mounting_yaw_rad), s = std::sin(mounting_yaw_rad);

    FusionMeasurementSystem system = plain;
    system.design_matrix = Eigen::MatrixXd::Zero(2, fusion_index::SIZE + 1);
    system.design_matrix.leftCols<fusion_index::SIZE>() = plain.design_matrix;
    // Vehicle-left velocity: v.y cos(m) - v.x sin(m).
    system.design_matrix.block<1, 3>(0, fusion_index::VELOCITY) =
        c * rotation.transpose().row(1) - s * rotation.transpose().row(0);
    const Eigen::Matrix3d d_dtheta = attitude::skew(velocity_imu);
    system.design_matrix.block<1, 3>(0, fusion_index::ATTITUDE) = c * d_dtheta.row(1) - s * d_dtheta.row(0);
    system.design_matrix(0, fusion_index::SIZE) = -(velocity.y() * s + velocity.x() * c);
    system.residuals(0) = -(velocity.y() * c - velocity.x() * s);
    return system;
}

FusionMeasurementSystem buildAcrossTravelUpdate(const FusionState& state, double pitch_rad, double sigma_mps) {
    FusionMeasurementSystem system;
    const Eigen::Matrix3d enu_to_body = state.nominal.attitude_body_to_enu.toRotationMatrix().transpose();
    const Eigen::Vector3d velocity = enu_to_body * state.nominal.velocity_enu;
    // The direction across the travel, in the body frame.
    const Eigen::RowVector3d across(std::sin(pitch_rad), 0.0, std::cos(pitch_rad));
    system.design_matrix = Eigen::MatrixXd::Zero(1, fusion_index::SIZE);
    system.design_matrix.block<1, 3>(0, fusion_index::VELOCITY) = across * enu_to_body;
    system.design_matrix.block<1, 3>(0, fusion_index::ATTITUDE) = across * attitude::skew(velocity);
    system.residuals = Eigen::VectorXd::Constant(1, -across.dot(velocity));
    system.covariance = Eigen::MatrixXd::Constant(1, 1, sigma_mps * sigma_mps);
    return system;
}

}  // namespace fusion_measurement
}  // namespace libgnss
