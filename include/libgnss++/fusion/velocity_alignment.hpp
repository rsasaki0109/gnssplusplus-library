#pragma once

#include <libgnss++/fusion/multi_antenna_attitude.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <deque>

namespace libgnss {
namespace attitude {

/// Attitude from Doppler velocity and IMU without any idea of it to start from.
///
/// With the turns from the gyro, the integrated accelerometer is the change of
/// velocity in the axes of the body at the start; the Doppler velocity, less
/// gravity, is the same in the world. The rotation between the two (Wahba's
/// problem) is found in closed form, then refined together with the velocity
/// at the start and the accelerometer bias. A filter that is linearized about
/// a wrong attitude cannot do this and becomes too sure of itself. The heading
/// shows as soon as the vehicle has accelerated sideways.
class VelocityAlignment {
public:
    /// Error covariance: attitude (body), velocity (world), accelerometer bias.
    struct Result {
        Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
        Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
        Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
        Eigen::Matrix<double, 9, 9> covariance = Eigen::Matrix<double, 9, 9>::Identity();
        double chi2_per_dof = 0.0;
        double sigmaRad() const;  ///< of the axis known worst
    };

    /// Biases as known before and their covariances; noise densities per sqrt(Hz).
    VelocityAlignment(const Eigen::Matrix3Xd& antennas_body, const Eigen::Vector3d& gyro_bias,
                      const Eigen::Matrix3d& gyro_bias_covariance, const Eigen::Vector3d& accel_bias,
                      const Eigen::Matrix3d& accel_bias_covariance, double gyro_noise, double accel_noise)
        : antennas_body_(antennas_body),
          gyro_bias_(gyro_bias),
          accel_bias_(accel_bias),
          accel_bias_information_(accel_bias_covariance.inverse()),
          gyro_noise_(gyro_noise),
          accel_noise_(accel_noise) {
        errors_.block<3, 3>(6, 6) = gyro_bias_covariance;
    }

    void propagate(const Eigen::Vector3d& gyro_raw, const Eigen::Vector3d& accel_raw, double dt);
    void add(const MultiAntennaEpoch& epoch, const Eigen::Vector3d& gyro_raw);
    /// At the last epoch, from the last `span_s`. False: too little data or no fit.
    bool solve(double range_rate_sigma_mps, double span_s, Result* result) const;

private:
    using Matrix9 = Eigen::Matrix<double, 9, 9>;

    struct Moment {
        MultiAntennaEpoch epoch;
        Eigen::Vector3d rate;
        double time = 0.0;
        Eigen::Quaterniond turned;  // body now to body at the start
        Eigen::Vector3d gained;     // integrated specific force, body axes at the start
        Eigen::Matrix3d turns;      // integrated rotation: effect of the accelerometer bias
        Matrix9 errors;             // see below
        Matrix9 transition;
    };

    Eigen::Matrix3Xd antennas_body_;
    Eigen::Vector3d gyro_bias_;
    Eigen::Vector3d accel_bias_;
    Eigen::Matrix3d accel_bias_information_;
    double time_ = 0.0;
    Eigen::Quaterniond turned_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d gained_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d turns_ = Eigen::Matrix3d::Zero();
    // What the noise and the gyro bias have done since the start: errors of turned_, gained_ (body axes at the
    // start) and gyro bias, and how they carry on.
    double gyro_noise_;
    double accel_noise_;
    Matrix9 errors_ = Matrix9::Zero();
    Matrix9 transition_ = Matrix9::Identity();
    std::deque<Moment> moments_;
};

}  // namespace attitude
}  // namespace libgnss
