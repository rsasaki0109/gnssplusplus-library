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
            accel_sum_.setZero();
            means_.clear();
            steady_ = false;
        }
        Sample sample{time, Eigen::Vector4d(accel.norm(), gyro.x(), gyro.y(), gyro.z()), accel};
        samples_.push_back(sample);
        sum_ += sample.value;
        accel_sum_ += accel;
        sum_sq_ += sample.value.cwiseAbs2();
        while (time - samples_.front().time > kWindowS) {
            sum_ -= samples_.front().value;
            accel_sum_ -= samples_.front().accel;
            sum_sq_ -= samples_.front().value.cwiseAbs2();
            samples_.pop_front();
        }
        updateSteady(time);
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
    /// quiet() for 2 s in which the mean acceleration did not change either.
    /// A car that pulls away or creeps smoothly is quiet, but not steady.
    bool steady(const GNSSTime& now) const { return steadyFor(now) >= kSteadyS; }
    double steadyFor(const GNSSTime& now) const { return steady_ ? now - steady_since_ : 0.0; }

private:
    static constexpr double kWindowS = 1.0;
    static constexpr double kMaxGapS = 0.2;
    static constexpr double kRestSpeedMps = 0.2;
    static constexpr double kMaxRatio = 2.0;
    static constexpr double kMaxMeanChangeMps2 = 0.05;
    static constexpr double kSteadyS = 2.0;
    static constexpr std::size_t kMinLearned = 10, kMaxLearned = 300;
    struct Sample {
        GNSSTime time;
        Eigen::Vector4d value;
        Eigen::Vector3d accel;
    };
    struct Mean {
        GNSSTime time;
        Eigen::Vector3d accel;
    };

    void updateSteady(const GNSSTime& time) {
        const Eigen::Vector3d mean = accel_sum_ / static_cast<double>(samples_.size());
        means_.push_back({time, mean});
        // The front is the mean of the window that ended just before this one began.
        while (means_.size() > 1 && time - means_[1].time >= kWindowS) means_.pop_front();
        const bool now = learned() && quiet() && time - means_.front().time >= kWindowS &&
                         (mean - means_.front().accel).norm() <= kMaxMeanChangeMps2;
        if (now && !steady_) steady_since_ = time;
        steady_ = now;
    }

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
    Eigen::Vector3d accel_sum_ = Eigen::Vector3d::Zero();
    std::deque<Mean> means_;
    bool steady_ = false;
    GNSSTime steady_since_;
};

}  // namespace libgnss
