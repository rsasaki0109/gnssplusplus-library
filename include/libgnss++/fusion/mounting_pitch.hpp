#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>

namespace libgnss {

/**
 * Pitch of the IMU minus pitch of the vehicle, from the direction of travel.
 *
 * A car follows the road, so its velocity lies along the body: what is left
 * between the pitch of the IMU and the slope of the velocity is the mounting
 * angle, plus the squat of the body, which is proportional to the forward
 * acceleration. Both are estimated from one-second means by recursive least
 * squares with Huber weights. Observes the filter only. Nothing here sees the
 * mounting roll.
 */
class MountingPitchEstimator {
public:
    /** One IMU step: body FLU velocity, forward acceleration (without gravity),
     * 1-sigma of the vertical velocity. `usable`: the heading is known. */
    void add(double dt, const Eigen::Vector3d& velocity_body, double forward_accel_mps2,
             double vertical_sigma_mps, bool usable) {
        if (!usable) {
            clearMean();
            return;
        }
        duration_ += dt;
        velocity_sum_ += velocity_body * dt;
        accel_sum_ += forward_accel_mps2 * dt;
        if (duration_ < kMeanS) return;
        const Eigen::Vector3d velocity = velocity_sum_ / duration_;
        const double accel = accel_sum_ / duration_;
        clearMean();
        if (velocity.x() <= kMinSpeedMps || std::abs(accel) >= kMaxAccelMps2) return;
        // The errors last for seconds, hence sigmas well above the scatter.
        const double sigma = std::hypot(kSampleSigmaRad, kVelocityFactor * vertical_sigma_mps / velocity.x());
        if (!(sigma <= kMaxSampleSigmaRad)) return;
        const Eigen::Vector2d design(1.0, accel);
        const double innovation = std::atan2(-velocity.z(), velocity.x()) - design.dot(state_);
        const Eigen::Vector2d cross = covariance_ * design;
        const double expected = std::sqrt(design.dot(cross) + sigma * sigma);
        const double weight = std::min(1.0, kHuber * expected / std::max(std::abs(innovation), 1e-12));
        const double variance = design.dot(cross) + sigma * sigma / (weight * weight);
        state_ += cross * (innovation / variance);
        covariance_ -= cross * cross.transpose() / variance;
    }

    double angleRad() const { return state_(0); }
    /** Pitch of the IMU minus slope of the velocity at this forward acceleration, squat included. */
    double angleToTravelRad(double forward_accel_mps2) const { return state_(0) + state_(1) * forward_accel_mps2; }
    double sigmaRad() const { return std::sqrt(std::max(covariance_(0, 0), 0.0)); }

private:
    static constexpr double kDeg = 3.14159265358979323846 / 180.0;
    static constexpr double kMeanS = 1.0;
    static constexpr double kMinSpeedMps = 5.0;
    static constexpr double kMaxAccelMps2 = 3.0;
    static constexpr double kSampleSigmaRad = 2.0 * kDeg;
    static constexpr double kMaxSampleSigmaRad = 4.0 * kDeg;
    static constexpr double kVelocityFactor = 10.0;
    static constexpr double kHuber = 3.0;

    void clearMean() {
        duration_ = 0.0;
        accel_sum_ = 0.0;
        velocity_sum_.setZero();
    }

    // Mounting pitch (rad), squat (rad per m/s^2); cars squat 0.15 to 0.4 deg per m/s^2.
    Eigen::Vector2d state_ = Eigen::Vector2d(0.0, 0.3 * kDeg);
    Eigen::Matrix2d covariance_ =
        Eigen::Vector2d(9.0 * kDeg * kDeg, 0.01 * kDeg * kDeg).asDiagonal().toDenseMatrix();
    double duration_ = 0.0;
    double accel_sum_ = 0.0;
    Eigen::Vector3d velocity_sum_ = Eigen::Vector3d::Zero();
};

}  // namespace libgnss
