#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <vector>

#include <libgnss++/core/types.hpp>

namespace libgnss {

/**
 * @brief Noise density of the gyros, learned while the vehicle stands.
 *
 * From the differences of neighbouring means over 1 s, in which the bias
 * cancels. Their median leaves out the ones in which somebody closed a door.
 */
class GyroRestNoise {
public:
    void add(const GNSSTime& time, const Eigen::Vector3d& gyro, bool at_rest) {
        if (!at_rest) {
            count_ = 0;
            have_mean_ = false;
            return;
        }
        if (count_ == 0) {
            start_ = time;
            sum_.setZero();
        }
        sum_ += gyro;
        ++count_;
        const double duration = time - start_;
        if (duration < kBlockS || count_ < kMinSamples) return;
        const Eigen::Vector3d mean = sum_ / count_;
        count_ = 0;
        if (have_mean_) {
            squares_.push_back((mean - last_mean_).cwiseAbs2() * duration / 2.0);
            if (squares_.size() > kMaxBlocks) squares_.pop_front();
            if (squares_.size() >= kMinBlocks) update();
        }
        last_mean_ = mean;
        have_mean_ = true;
    }

    /// rad/s/sqrt(Hz), root mean square of the three axes; 0 while unknown.
    double density() const { return density_; }

private:
    static constexpr double kBlockS = 1.0;
    static constexpr int kMinSamples = 5;
    static constexpr std::size_t kMinBlocks = 10, kMaxBlocks = 300;
    static constexpr double kMedianOfChiSquare = 0.4549;  // one degree of freedom

    void update() {
        double variance = 0.0;
        for (int axis = 0; axis < 3; ++axis) {
            std::vector<double> values;
            for (const auto& square : squares_) values.push_back(square(axis));
            std::sort(values.begin(), values.end());
            const double median = 0.5 * (values[(values.size() - 1) / 2] + values[values.size() / 2]);
            variance += median / kMedianOfChiSquare / 3.0;
        }
        density_ = std::sqrt(variance);
    }

    Eigen::Vector3d sum_ = Eigen::Vector3d::Zero(), last_mean_ = Eigen::Vector3d::Zero();
    GNSSTime start_;
    int count_ = 0;
    bool have_mean_ = false;
    std::deque<Eigen::Vector3d> squares_;
    double density_ = 0.0;
};

}  // namespace libgnss
