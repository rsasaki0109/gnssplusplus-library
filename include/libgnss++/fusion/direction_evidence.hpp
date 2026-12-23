#pragma once

#include <Eigen/Dense>

#include <deque>
#include <vector>

#include "libgnss++/core/types.hpp"

namespace libgnss {

/**
 * Evidence, from raw IMU samples and GNSS velocities, that a vehicle whose
 * heading was latched to the GNSS course was in fact reversing
 * (docs/imu_fusion.md#reverse-starts).
 *
 * Two cues are compared under "forward" and "reverse", as a log-likelihood
 * ratio (LLR, positive for reverse), since the last stand-still:
 *  - the body-x acceleration integrated from the stand-still, whose mean it is
 *    taken against, is +speed or -speed;
 *  - the body-y acceleration in a turn is +speed * yaw rate or minus that.
 * Nothing depends on the filter's attitude, which a wrong latch disturbs.
 */
class DirectionEvidence {
public:
    struct Config {
        // Stand-still: scatter of the raw accelerometer over still_window_s and
        // GNSS speed both below these.
        double still_window_s = 0.5;
        double still_accel_std_mps2 = 0.5;
        double still_speed_mps = 0.5;
        // A stand-still counts from this length on: a smooth pull-away looks
        // still until still_speed_mps, and would give a wrong zero level.
        double min_still_s = 2.0;
        // Longest stretch of a stand-still used as the zero level.
        double level_window_s = 5.0;
        // Speed cue: floor of the GNSS speed sigma, sigma of the speed at the
        // end of the stand-still (which is also its speed change), drift of the zero level
        // (tilt, slope) and random walk of the integrated acceleration.
        double speed_sigma_mps = 0.3;
        double start_speed_sigma_mps = 0.3;
        double level_sigma_mps2 = 0.3;
        double accel_walk_mps_per_sqrt_s = 0.2;
        // Turn cue: noise, common offset (bank) and share of the turn itself.
        double side_sigma_mps2 = 0.3;
        double side_level_sigma_mps2 = 0.3;
        double side_scale_sigma = 0.2;
        // Epochs closer than this are skipped.
        double min_interval_s = 0.5;
        // Decide "reverse" above, "forward" below minus; otherwise wait.
        double reverse_llr = 8.0;
        double forward_llr = 3.0;
        double horizon_s = 30.0;
    };

    enum class Decision { PENDING, FORWARD, REVERSE, UNDECIDED };

    DirectionEvidence() = default;
    explicit DirectionEvidence(const Config& config) : config_(config) {}

    void reset();
    /** One raw sample, body FLU. */
    void addImu(const GNSSTime& time, const Eigen::Vector3d& accel, const Eigen::Vector3d& gyro, double dt);
    /** One GNSS velocity; call before latch() of the same epoch. */
    void addVelocity(const GNSSTime& time, const Eigen::Vector2d& velocity_en, double sigma_mps);
    /** The heading was latched to this course at the epoch just added. */
    void latch(double course_rad);
    /** True from latch() until a decision other than PENDING was returned. */
    bool pending() const { return latched_; }
    /** The decision at the epoch just added. */
    Decision decide();
    double llr() const;

private:
    struct Epoch {
        GNSSTime time;
        double speed = 0.0;
        double course = 0.0;
        double sigma = 0.0;
        Eigen::Vector3d integral = Eigen::Vector3d::Zero();  // of a_x, a_y, yaw rate
    };
    bool stationary(double speed) const;
    double segmentLlr() const;

    Config config_;
    Eigen::Vector3d integral_ = Eigen::Vector3d::Zero();
    std::deque<std::pair<GNSSTime, Eigen::Vector3d>> window_;  // accelerometer
    std::deque<Epoch> run_;       // current run of still epochs, newest last
    double run_s_ = 0.0;          // its length
    std::deque<Epoch> still_;     // current or last stand-still, newest last
    std::vector<Epoch> segment_;  // epochs used since it
    Epoch last_;
    double banked_llr_ = 0.0;  // segments that ended after the latch
    bool latched_ = false;
    double latch_course_ = 0.0;
    Epoch latch_epoch_;
};

}  // namespace libgnss
