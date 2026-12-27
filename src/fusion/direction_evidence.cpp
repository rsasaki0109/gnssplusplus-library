#include "libgnss++/fusion/direction_evidence.hpp"

#include <algorithm>
#include <cmath>

namespace libgnss {
namespace {
// Bounds the matrices of a segment: 0.5 s apart, one minute.
constexpr std::size_t kMaxSegmentEpochs = 120;

// Half the difference of the squared misfits, scaled down when even the better
// hypothesis fits worse than its covariance says.
double halfMisfitDifference(const Eigen::VectorXd& forward, const Eigen::VectorXd& reverse,
                            const Eigen::MatrixXd& covariance) {
    const Eigen::LDLT<Eigen::MatrixXd> ldlt(covariance);
    if (ldlt.info() != Eigen::Success) return 0.0;
    const double f = forward.dot(ldlt.solve(forward));
    const double r = reverse.dot(ldlt.solve(reverse));
    const double scale = std::max(1.0, std::min(f, r) / static_cast<double>(forward.size()));
    const double llr = 0.5 * (f - r) / scale;
    return std::isfinite(llr) ? llr : 0.0;
}
}  // namespace

void DirectionEvidence::reset() { *this = DirectionEvidence(config_); }

void DirectionEvidence::addImu(const GNSSTime& time, const Eigen::Vector3d& accel, const Eigen::Vector3d& gyro,
                               double dt) {
    integral_ += Eigen::Vector3d(accel.x(), accel.y(), gyro.z()) * dt;
    window_.emplace_back(time, accel);
    while (time - window_.front().first >= config_.still_window_s) window_.pop_front();
}

bool DirectionEvidence::stationary(double speed) const {
    if (speed >= config_.still_speed_mps || window_.size() < 5) return false;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& sample : window_) mean += sample.second;
    mean /= static_cast<double>(window_.size());
    double sum = 0.0;
    for (const auto& sample : window_) sum += (sample.second - mean).squaredNorm();
    return std::sqrt(sum / static_cast<double>(window_.size())) < config_.still_accel_std_mps2;
}

void DirectionEvidence::addVelocity(const GNSSTime& time, const Eigen::Vector2d& velocity_en, double sigma_mps) {
    if (!velocity_en.allFinite()) return;
    Epoch epoch;
    epoch.time = time;
    epoch.speed = velocity_en.norm();
    epoch.course = std::atan2(velocity_en.x(), velocity_en.y());
    epoch.sigma = std::isfinite(sigma_mps) ? std::max(config_.speed_sigma_mps, sigma_mps) : config_.speed_sigma_mps;
    epoch.integral = integral_;

    if (stationary(epoch.speed)) {
        if (!run_.empty()) run_s_ += time - run_.back().time;
        run_.push_back(epoch);
        while (time - run_.front().time > config_.level_window_s) run_.pop_front();
    } else {
        run_.clear();
        run_s_ = 0.0;
    }
    if (run_s_ >= config_.min_still_s) {
        // The segment before ended when this stand-still began.
        while (!segment_.empty() && run_s_ >= time - segment_.back().time) segment_.pop_back();
        if (latched_) banked_llr_ += segmentLlr();
        segment_.clear();
        still_ = run_;
    } else if (!still_.empty() && segment_.size() < kMaxSegmentEpochs) {
        const Epoch& previous = segment_.empty() ? still_.back() : segment_.back();
        if (time - previous.time >= config_.min_interval_s - 1e-3) segment_.push_back(epoch);
    }
    last_ = epoch;
}

void DirectionEvidence::latch(double course_rad) {
    latched_ = true;
    latch_course_ = course_rad;
    latch_epoch_ = last_;
    banked_llr_ = 0.0;
    // Use the latch epoch itself, however close the one before is.
    if (!still_.empty() && segment_.size() < kMaxSegmentEpochs &&
        last_.time - (segment_.empty() ? still_.back() : segment_.back()).time > 1e-3) {
        segment_.push_back(last_);
    }
}

double DirectionEvidence::llr() const { return latched_ ? banked_llr_ + segmentLlr() : 0.0; }

DirectionEvidence::Decision DirectionEvidence::decide() {
    if (!latched_) return Decision::UNDECIDED;
    const double value = llr();
    Decision decision = Decision::PENDING;
    if (value > config_.reverse_llr) {
        decision = Decision::REVERSE;
    } else if (value < -config_.forward_llr) {
        decision = Decision::FORWARD;
    } else if (last_.time - latch_epoch_.time >= config_.horizon_s) {
        decision = Decision::UNDECIDED;
    }
    if (decision != Decision::PENDING) latched_ = false;
    return decision;
}

double DirectionEvidence::segmentLlr() const {
    if (segment_.empty() || still_.size() < 2) return 0.0;
    // Zero level: the mean rates over the end of the stand-still.
    const Epoch& start = still_.back();
    const double level_time = start.time - still_.front().time;
    if (!(level_time > 0.0)) return 0.0;
    const Eigen::Vector3d level = (start.integral - still_.front().integral) / level_time;

    // Speed along the latched course, carried through turns by the gyro.
    const auto along = [&](const Epoch& epoch) {
        const double course = latch_course_ - (epoch.integral.z() - latch_epoch_.integral.z());
        return epoch.speed * std::cos(epoch.course - course);
    };

    const Eigen::Index n = static_cast<Eigen::Index>(segment_.size());
    Eigen::VectorXd time(n), integrated(n), speed(n), side(n), turn(n);
    Eigen::MatrixXd speed_cov(n, n);
    Eigen::MatrixXd side_cov =
        Eigen::MatrixXd::Constant(n, n, config_.side_level_sigma_mps2 * config_.side_level_sigma_mps2);
    const Epoch* previous = &start;
    for (Eigen::Index i = 0; i < n; ++i) {
        const Epoch& epoch = segment_[static_cast<std::size_t>(i)];
        time(i) = epoch.time - start.time;
        integrated(i) = epoch.integral.x() - start.integral.x() - level.x() * time(i);
        speed(i) = along(epoch);
        const Eigen::Vector3d rate = (epoch.integral - previous->integral) / (epoch.time - previous->time);
        side(i) = rate.y() - level.y();
        turn(i) = 0.5 * (speed(i) + along(*previous)) * rate.z();
        side_cov(i, i) += config_.side_sigma_mps2 * config_.side_sigma_mps2 +
                          std::pow(config_.side_scale_sigma * turn(i), 2);
        previous = &epoch;
    }
    const double start_variance = std::pow(config_.start_speed_sigma_mps, 2);
    const double level_variance =
        std::pow(config_.level_sigma_mps2, 2) + start_variance / (level_time * level_time);
    const double walk_variance = std::pow(config_.accel_walk_mps_per_sqrt_s, 2);
    for (Eigen::Index i = 0; i < n; ++i) {
        for (Eigen::Index j = 0; j < n; ++j) {
            speed_cov(i, j) = start_variance + level_variance * time(i) * time(j) +
                              walk_variance * std::min(time(i), time(j));
        }
        speed_cov(i, i) += std::pow(segment_[static_cast<std::size_t>(i)].sigma, 2);
    }
    return halfMisfitDifference(speed - integrated, speed + integrated, speed_cov) +
           halfMisfitDifference(side - turn, side + turn, side_cov);
}

}  // namespace libgnss
