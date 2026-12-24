#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

#include <Eigen/Core>

#include <libgnss++/core/types.hpp>

namespace libgnss {

/**
 * Tells a stand-still from smooth driving by the vibration of this vehicle and
 * this IMU: learns the spread of accelerometer and gyro over 1 s while the
 * GNSS speed says "at rest", and compares the current one with its median.
 */
class RestVibration {
public:
    void addImu(const GNSSTime& time, const Eigen::Vector3d& accel, const Eigen::Vector3d& gyro) {
        if (!samples_.empty() && (time - samples_.back().time > kMaxGapS || time - samples_.back().time < 0.0)) {
            samples_.clear();
            sum_.setZero();
            sum_sq_.setZero();
        }
        Sample sample{time, Eigen::Vector4d(accel.norm(), gyro.x(), gyro.y(), gyro.z())};
        samples_.push_back(sample);
        sum_ += sample.value;
        sum_sq_ += sample.value.cwiseAbs2();
        while (time - samples_.front().time > kWindowS) {
            sum_ -= samples_.front().value;
            sum_sq_ -= samples_.front().value.cwiseAbs2();
            samples_.pop_front();
        }
    }

    /// Call with every GNSS velocity.
    void addGnssSpeed(double speed_mps) {
        // The window lies before the epoch, so the epoch before must be slow as well.
        const bool at_rest = speed_mps <= kRestSpeedMps;
        if (at_rest && last_at_rest_ && windowIsFull()) {
            const Eigen::Vector2d now = spread();
            learned_.push_back(now);
            if (learned_.size() > kMaxLearned) learned_.pop_front();
            for (int k = 0; k < 2; ++k) {
                std::vector<double> values;
                for (const auto& entry : learned_) values.push_back(entry(k));
                std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
                rest_level_(k) = values[values.size() / 2];
            }
        }
        last_at_rest_ = at_rest;
    }

    bool learned() const { return learned_.size() >= kMinLearned; }
    bool quiet() const {
        return windowIsFull() && (spread().array() <= kMaxRatio * rest_level_.array()).all();
    }

private:
    static constexpr double kWindowS = 1.0;
    static constexpr double kMaxGapS = 0.2;
    static constexpr double kRestSpeedMps = 0.2;
    static constexpr double kMaxRatio = 2.0;
    static constexpr std::size_t kMinLearned = 10, kMaxLearned = 300;
    struct Sample {
        GNSSTime time;
        Eigen::Vector4d value;
    };

    bool windowIsFull() const {
        return samples_.size() >= 10 && samples_.back().time - samples_.front().time > kWindowS - kMaxGapS;
    }
    Eigen::Vector2d spread() const {
        const double n = static_cast<double>(samples_.size());
        const Eigen::Vector4d variance = (sum_sq_ / n - (sum_ / n).cwiseAbs2()).cwiseMax(0.0);
        return {std::sqrt(variance(0)), std::sqrt(variance.tail<3>().sum())};
    }

    std::deque<Sample> samples_;
    Eigen::Vector4d sum_ = Eigen::Vector4d::Zero(), sum_sq_ = Eigen::Vector4d::Zero();
    std::deque<Eigen::Vector2d> learned_;
    Eigen::Vector2d rest_level_ = Eigen::Vector2d::Zero();
    bool last_at_rest_ = false;
};

}  // namespace libgnss
