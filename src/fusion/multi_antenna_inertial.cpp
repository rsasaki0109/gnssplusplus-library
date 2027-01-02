#include <libgnss++/fusion/multi_antenna_inertial.hpp>

#include <libgnss++/fusion/attitude.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace libgnss {
namespace attitude {

namespace {
const Eigen::Vector3d kGravity(0.0, 0.0, -9.80665);
constexpr double kApartRad = 10.0 * 3.14159265358979323846 / 180.0;  // not the same attitude
constexpr double kAlignSpanS = 20.0;
constexpr double kAlignChi2 = 4.0;  // per degree of freedom
constexpr double kLongGapS = 0.5;  // the vehicle may have turned anywhere
constexpr double kInterpolatedS = 0.1;  // samples further apart tell nothing of the time between them
constexpr double kMisfit = 3.0;    // standard deviations
constexpr int kPersistent = 5;     // times in a row
// With drop_reflections:
constexpr double kFirstSigmaRad = 0.05;  // of the first attitude, on top: reflections stay the same at rest
constexpr double kFirstTilt = 2.0;       // standard deviations of the tilt from the accelerometer
// To the next best integers: a few satellites agree on a wrong attitude, but not that clearly. One baseline alone
// rarely gets there.
constexpr double kFirstMargin = 150.0;
constexpr double kFirstMarginOfTwo = 50.0;
constexpr double kSureRad = 0.1;          // no other attitude if nearer than this
constexpr double kMovedGyroBias = 0.03;  // rad/s
constexpr double kKnownVelocity = 1.0;    // m/s; if less sure, the Doppler has to agree in itself
constexpr double kCleanChi2 = 2.0;       // per degree of freedom
constexpr double kFirstVelocitySigma = 0.3;  // m/s, on top
constexpr int kDopplerSatellites = 6;
constexpr double kRestWindowS = 0.25;
constexpr double kMoving = 4.0;          // standard deviations of the mean of a window
constexpr double kMostMisfit = 0.7;      // of the satellites: more likely the attitude is wrong than all of them
constexpr double kDoubt = 0.03;          // rad/sqrt(s), reported on top meanwhile
constexpr double kDoubtFadesS = 2.0;
constexpr int kDropped = 4;              // satellites
// With check_imu, found on simulated flights (scripts/analysis/study_vibration.py):
constexpr double kCheckS = 8.0;       // over the last seconds: slow errors only show after some
constexpr double kCheckHoldS = 8.0;   // what was found fades with this time
constexpr double kCheckAddedS = 8.0;  // of it at once, for what was missed meanwhile
constexpr double kExplained = 4.0;    // times the variance of the antennas
constexpr double kTiltRad = 0.006;      // at most: an attitude off by this looks like an acceleration
constexpr double kSameErrorS = 2.0;     // the errors of the antennas stay about the same for so long
constexpr double kAnyBias = 0.3;        // rad/s, to start the fit with
constexpr double kShifted = 3.0;        // standard deviations
constexpr double kBiasKnown = 0.012;    // rad/s, standard deviation: a rough one would have to be corrected soon
constexpr double kLeft = 0.1;           // of the excess, if it was a shift of the bias
constexpr double kShiftAgainS = 20.0;   // sooner it corrects the last one,
constexpr int kCorrected = 1;           // once: after that it is no shift
// The IMU does not fit if the squared distance to the antennas, 3 on average if both are as good as they say, has a mean above
// kMostGap over kGapS. Sound ones stay below (study_vibration.py, study_imu_misfit_car.py).
constexpr double kGapS = 3.0;
constexpr double kMostGap = 8.0;
constexpr double kFitsAgainS = 20.0;
// With check_imu the attitude stays near the antennas all the same. There it is the turn of the last seconds:
constexpr double kMisfitS = 5.0;  // of
constexpr double kMisfitWindowS = 20.0;
constexpr double kSeenInformation = 100.0;  // rad^-2, of the axis the antennas see worst

/// The value most of the others agree with, each within its `reach`; on a circle of length `turn` if that is above 0.
double agreed(const std::vector<double>& values, const std::vector<double>& reach, double turn) {
    const auto less = [turn](double d) { return turn > 0.0 ? d - turn * std::round(d / turn) : d; };
    double best = 0.0;
    double most = -1.0;
    for (std::size_t k = 0; k < values.size(); ++k) {
        double weight = 0.0;
        double sum = 0.0;
        for (std::size_t j = 0; j < values.size(); ++j) {
            const double d = less(values[j] - values[k]);
            if (std::abs(d) < reach[j]) {
                const double w = 1.0 / (reach[j] * reach[j]);
                weight += w;
                sum += w * d;
            }
        }
        if (weight > most) {
            most = weight;
            best = values[k] + sum / weight;
        }
    }
    return best;
}
}

void IntegralCheck::fit(std::size_t from, const Eigen::Vector3d& bias, const Eigen::Matrix3d& covariance) {
    const double n = static_cast<double>(points_.size() - from);
    Eigen::Matrix3d turned = Eigen::Matrix3d::Zero();
    Eigen::Vector3d off = Eigen::Vector3d::Zero();
    for (std::size_t k = from; k < points_.size(); ++k) {
        turned += points_[k].turned / n;
        off += points_[k].off / n;
    }
    const double dt = std::max((points_.back().time - points_[from].time) / (n - 1.0), 1e-3);
    Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    for (std::size_t k = from; k < points_.size(); ++k) {
        const double w = 3.0 / (points_[k].variance * std::max(1.0, kSameErrorS / dt));
        const Eigen::Matrix3d j = points_[k].turned - turned;
        a += w * j.transpose() * j;
        b -= w * j.transpose() * (points_[k].off - off);
    }
    const Eigen::Matrix3d before = covariance + kAnyBias * kAnyBias * Eigen::Matrix3d::Identity();
    bias_covariance_ = (a + before.inverse()).inverse();
    bias_ = bias + bias_covariance_ * (b - a * bias);
}

double IntegralCheck::misfit(std::size_t from, const Eigen::Vector3d& bias) const {
    double most = 0.0;
    const Point& now = points_.back();
    for (std::size_t k = from; k + 1 < points_.size(); ++k) {
        const Point& p = points_[k];
        const double explained = now.variance + p.variance + std::pow(now.drift - p.drift, 2);
        const double beyond = (now.off - p.off + (now.turned - p.turned) * bias).squaredNorm() - kExplained * explained;
        most = std::max(most, beyond / std::max(now.time - p.time, 0.1));
    }
    return most;
}

void IntegralCheck::add(double time, const Eigen::Vector3d& off, double variance, double drift, const Eigen::Matrix3d& turned,
                        const Eigen::Vector3d& bias) {
    while (!points_.empty() && time - points_.front().time > kCheckS + 1e-3) {
        points_.pop_front();
    }
    points_.push_back({time, off, variance, drift, turned});
    raise(time, misfit(0, bias));
}

void IntegralCheck::raise(double time, double excess_now) {
    if (excess_now >= excess(time)) {
        excess_ = excess_now;
        excess_time_ = time;
    }
}

bool IntegralCheck::shifted(const Eigen::Vector3d& bias, const Eigen::Matrix3d& covariance) {
    const double most = points_.empty() ? 0.0 : misfit(0, bias);
    if (most <= 0.0) {
        return false;
    }
    const double time = points_.back().time;
    for (const double seconds : {8.0, 6.0, 4.0, 3.0, 2.0}) {
        std::size_t from = 0;
        while (time - points_[from].time > seconds + 1e-3) {
            ++from;
        }
        if (points_.size() - from < 5) {
            return false;
        }
        fit(from, bias, covariance);
        const Eigen::Vector3d d = bias_ - bias;
        const double left = misfit(from, bias_);
        if (left > kLeft * most || bias_covariance_.trace() > 3.0 * kBiasKnown * kBiasKnown ||
            d.dot((covariance + bias_covariance_).ldlt().solve(d)) < kShifted * kShifted) {
            continue;
        }
        corrected_ = shift_time_ && time - *shift_time_ <= kShiftAgainS ? corrected_ + 1 : 0;
        if (corrected_ <= kCorrected) {
            // The IMU is as good as before: forget the doubt.
            excess_ = left;
            excess_time_ = time;
            points_.erase(points_.begin(), points_.begin() + static_cast<std::ptrdiff_t>(from));
        }
        shift_time_ = time;
        return true;
    }
    return false;
}

double IntegralCheck::excess(double time) const {
    return excess_ * std::exp(-std::max(0.0, time - excess_time_) / kCheckHoldS);
}

void IntegralCheck::clear() { points_.clear(); }

MultiAntennaInertial::MultiAntennaInertial(const Eigen::Matrix3Xd& antennas_body,
                                           const MultiAntennaConfig& antennas,
                                           const MultiAntennaInertialConfig& config, const AntennaPhaseMap& map)
    : antennas_body_(antennas_body), antennas_(antennas), config_(config), map_(map) {
    if (config_.drop_reflections) {
        antennas_.max_chi2_per_dof = std::min(antennas_.max_chi2_per_dof, kCleanChi2);
        antennas_.max_dropped_satellites = std::max(antennas_.max_dropped_satellites, kDropped);
    }
}

void MultiAntennaInertial::initialize(const Eigen::Quaterniond& q, const Eigen::Matrix3d& covariance) {
    q_ = q.normalized();
    v_.setZero();
    p_.setZero();
    p_.topLeftCorner<3, 3>() = covariance;
    p_.block<3, 3>(3, 3) = 100.0 * Eigen::Matrix3d::Identity();
    p_.block<3, 3>(6, 6) = std::pow(config_.initial_gyro_bias, 2) * Eigen::Matrix3d::Identity();
    p_.block<3, 3>(9, 9) = std::pow(config_.initial_accel_bias, 2) * Eigen::Matrix3d::Identity();
    initialized_ = true;
}

void MultiAntennaInertial::propagate(const Eigen::Vector3d& gyro, const Eigen::Vector3d& accel, double dt) {
    if (alignment_) {
        alignment_->propagate(gyro, accel, dt);
    }
    const Eigen::Vector3d w = gyro - bg_;
    const Eigen::Vector3d f = accel - ba_;
    const Eigen::Matrix3d middle = (q_ * smallAngleQuaternion(0.5 * dt * w)).toRotationMatrix();
    Matrix12 phi = Matrix12::Identity();
    phi.block<3, 3>(0, 0) = smallAngleQuaternion(-dt * w).toRotationMatrix();
    phi.block<3, 3>(0, 6) = -dt * Eigen::Matrix3d::Identity();
    phi.block<3, 3>(3, 0) = -dt * middle * skew(f);
    phi.block<3, 3>(3, 9) = -dt * middle;
    q_ = (q_ * smallAngleQuaternion(dt * w)).normalized();
    v_ += dt * (middle * f + kGravity);
    double gyro_variance = config_.gyro_noise * config_.gyro_noise;
    double accel_variance = config_.accel_noise * config_.accel_noise;
    if (config_.check_imu || comparesImu()) {
        turned_ = (turned_ * smallAngleQuaternion(dt * gyro)).normalized();
        axes_ += dt * middle;
        check_clock_ += dt;
    }
    if (config_.check_imu) {
        gained_ += dt * (middle * accel + kGravity);
        tilted_ += dt * 9.80665 * std::min(kTiltRad, std::sqrt(p_.topLeftCorner<2, 2>().trace()));
        gyro_variance = std::max(gyro_variance, turn_check_.excess(check_clock_));
        accel_variance = std::max(accel_variance, velocity_check_.excess(check_clock_));
    }
    p_ = phi * p_ * phi.transpose();
    const double variances[4] = {gyro_variance, accel_variance, config_.gyro_bias_walk * config_.gyro_bias_walk,
                                 config_.accel_bias_walk * config_.accel_bias_walk};
    for (int k = 0; k < 4; ++k) {
        p_.block<3, 3>(3 * k, 3 * k) += dt * variances[k] * Eigen::Matrix3d::Identity();
    }
}

void MultiAntennaInertial::level(const GNSSTime& time) {
    bg_ = rest_gyro_ / rest_count_;
    const Eigen::Vector3d up = rest_accel_.normalized();
    q_ = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitZ());
    leveled_ = true;
    level_time_ = time;
    check_time_ = time;
    if (antennas_body_.cols() == 1 && config_.initial_yaw_rad) {
        // Turn the level attitude so that body x points along the heading.
        const Eigen::Vector3d x = q_ * Eigen::Vector3d::UnitX();
        const double turn = *config_.initial_yaw_rad - std::atan2(x.y(), x.x());
        initialize(smallAngleQuaternion(Eigen::Vector3d(0.0, 0.0, turn)) * q_,
                   std::pow(config_.rest_tilt_sigma_rad, 2) * Eigen::Matrix3d::Identity() +
                       std::pow(config_.initial_yaw_sigma_rad, 2) * up * up.transpose());
    }
}

void MultiAntennaInertial::rest(const ImuSample& sample) {
    // Window by window. waiting_ holds the last one, which counts once the next has shown that the vehicle was still
    // at rest, and from window_ on the one that is being filled.
    const auto sum = [this](std::size_t from, std::size_t to, Eigen::Vector3d* gyro, Eigen::Vector3d* accel) {
        for (std::size_t k = from; k < to; ++k) {
            *gyro += waiting_[k].gyro_raw_radps;
            *accel += waiting_[k].accel_raw;
        }
    };
    const auto count_in = [&](std::size_t end) {
        sum(0, end, &rest_gyro_, &rest_accel_);
        rest_count_ += static_cast<int>(end);
        waiting_.erase(waiting_.begin(), waiting_.begin() + static_cast<std::ptrdiff_t>(end));
        window_ = waiting_.size();
    };
    const bool over = sample.time - *first_time_ > config_.rest_s;
    const double seconds = window_ < waiting_.size() ? sample.time - waiting_[window_].time : 0.0;
    if (seconds >= kRestWindowS || (over && seconds > 0.0)) {
        Eigen::Vector3d gyro_before = rest_gyro_;
        Eigen::Vector3d accel_before = rest_accel_;
        sum(0, window_, &gyro_before, &accel_before);
        const double before = rest_count_ + static_cast<double>(window_);
        Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
        Eigen::Vector3d accel = Eigen::Vector3d::Zero();
        sum(window_, waiting_.size(), &gyro, &accel);
        const double now = static_cast<double>(waiting_.size() - window_);
        const double reach = kMoving / std::sqrt(std::min(seconds, kRestWindowS));
        moved_ = before > 0.0 && ((gyro / now - gyro_before / before).cwiseAbs().maxCoeff() > reach * config_.gyro_noise ||
                                  (accel / now - accel_before / before).cwiseAbs().maxCoeff() > reach * config_.accel_noise);
        if (!moved_) {
            count_in(over ? waiting_.size() : window_);
        } else if (rest_count_ == 0) {
            count_in(window_);  // the first window has to do
        }
        if (moved_ || over) {
            const GNSSTime start = waiting_.empty() ? state_time_ : waiting_.front().time;
            rested_s_ = std::max(start - *first_time_, 0.1);
            level(start);
            for (std::size_t k = 1; k < waiting_.size(); ++k) {
                const double dt = waiting_[k].time - waiting_[k - 1].time;
                if (dt > 0.0 && dt < 0.5) {
                    propagate(0.5 * (waiting_[k - 1].gyro_raw_radps + waiting_[k].gyro_raw_radps),
                              0.5 * (waiting_[k - 1].accel_raw + waiting_[k].accel_raw), dt);
                }
            }
            waiting_.clear();
            return;
        }
    }
    waiting_.push_back(sample);
}

void MultiAntennaInertial::processImu(const ImuSample& sample) {
    if (!first_time_) {
        first_time_ = sample.time;
    }
    if (!leveled_ && config_.drop_reflections) {
        rest(sample);
    } else if (!leveled_) {
        if (sample.time - *first_time_ <= config_.rest_s) {
            rest_gyro_ += sample.gyro_raw_radps;
            rest_accel_ += sample.accel_raw;
            ++rest_count_;
        } else {
            level(state_time_);
        }
    }
    if (leveled_) {
        const double dt = sample.time - state_time_;
        if (last_ && dt > 0.0 && dt < 0.5) {
            propagate(0.5 * (last_->gyro_raw_radps + sample.gyro_raw_radps),
                      0.5 * (last_->accel_raw + sample.accel_raw), dt);
        }
    }
    state_time_ = sample.time;
    last_ = sample;
}

void MultiAntennaInertial::reach(const GNSSTime& time, const ImuSample& next) {
    if (!last_) {
        return;
    }
    const double whole = next.time - last_->time;
    const double part = time - last_->time;
    if (!(part > 0.0 && part < whole && whole < kInterpolatedS)) {
        return;
    }
    const double share = part / whole;
    ImuSample between = *last_;
    between.time = time;
    between.gyro_raw_radps += share * (next.gyro_raw_radps - last_->gyro_raw_radps);
    between.accel_raw += share * (next.accel_raw - last_->accel_raw);
    processImu(between);
}

void MultiAntennaInertial::bridgeGap(double seconds) {
    if (initialized_ && seconds >= kLongGapS) {
        if (!alignment_) {
            gap_gyro_bias_ = bg_;
            gap_accel_bias_ = ba_;
            gap_bias_covariance_ = p_.block<6, 6>(6, 6);
            // As sure as before, or nearly.
            enough_rad_ = std::max(kFoundRad, 1.5 * std::sqrt(p_.topLeftCorner<3, 3>().diagonal().maxCoeff()));
        }
        alignment_.emplace(antennas_body_, gap_gyro_bias_, gap_bias_covariance_.block<3, 3>(0, 0), gap_accel_bias_,
                           gap_bias_covariance_.block<3, 3>(3, 3), config_.gyro_noise, config_.accel_noise);
    }
    // As if turning at 1 rad/s and accelerating at 5 m/s^2, either way.
    p_.block<3, 3>(0, 0) += std::pow(std::min(seconds, 0.5), 2) * Eigen::Matrix3d::Identity();
    p_.block<3, 3>(3, 3) += std::pow(5.0 * std::min(seconds, 4.0), 2) * Eigen::Matrix3d::Identity();
    bridged_s_ = std::max(bridged_s_, seconds);
    seen_.reset();
    gaps_.clear();
    watch_.clear();
    turn_check_.clear();
    velocity_check_.clear();
}

void MultiAntennaInertial::update(const Eigen::MatrixXd& h, const Eigen::VectorXd& residual,
                                  const Eigen::MatrixXd& r) {
    const Eigen::MatrixXd ph = p_ * h.transpose();
    const Eigen::MatrixXd s = h * ph + r;
    const Eigen::MatrixXd k = s.ldlt().solve(ph.transpose()).transpose();
    const Vector12 dx = k * residual;
    const Matrix12 a = Matrix12::Identity() - k * h;
    p_ = a * p_ * a.transpose() + k * r * k.transpose();
    p_ = 0.5 * (p_ + p_.transpose()).eval();
    q_ = (q_ * smallAngleQuaternion(dx.head<3>())).normalized();
    v_ += dx.segment<3>(3);
    bg_ += dx.segment<3>(6);
    ba_ += dx.segment<3>(9);
}

bool MultiAntennaInertial::updateAttitude(const MultiAntennaFix& fix, double inflation) {
    // Whitened axes the carrier phase sees: sqrt(L) V' d = L^-1/2 V' b.
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(fix.information);
    const Eigen::Vector3d apart = quaternionToRotationVector(q_.conjugate() * fix.q);
    std::vector<int> axes;
    for (int k = 0; k < 3; ++k) {
        if (eigen.eigenvalues()(k) > 1.0) {
            axes.push_back(k);
        }
    }
    if (axes.empty()) {
        return false;
    }
    const Eigen::Index n = static_cast<Eigen::Index>(axes.size());
    Eigen::MatrixXd h = Eigen::MatrixXd::Zero(n, 12);
    Eigen::VectorXd z(n);
    for (Eigen::Index i = 0; i < n; ++i) {
        const int k = axes[static_cast<std::size_t>(i)];
        const double root = std::sqrt(eigen.eigenvalues()(k));
        h.block<1, 3>(i, 0) = root * eigen.eigenvectors().col(k).transpose();
        z(i) = eigen.eigenvectors().col(k).dot(fix.gradient) / root + h.block<1, 3>(i, 0).dot(apart);
    }
    const double scale = inflation * std::max(1.0, fix.chi2 / std::max(fix.dof, 1));
    const Eigen::MatrixXd r = scale * Eigen::MatrixXd::Identity(n, n);
    // Far outside the prediction is a wrong set of integers or a lost filter.
    if (z.dot((h * p_ * h.transpose() + r).ldlt().solve(z)) > 30.0) {
        return false;
    }
    update(h, z, r);
    return true;
}

void MultiAntennaInertial::compareTurn(const MultiAntennaFix& fix, double interval) {
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(fix.information);
    if (eigen.eigenvalues()(0) < kSeenInformation) {
        return;  // an axis they do not see to 0.1 rad
    }
    const Eigen::Quaterniond q = (fix.q * smallAngleQuaternion(fix.information.ldlt().solve(fix.gradient))).normalized();
    if (seen_) {
        turned_off_ += q * quaternionToRotationVector((*seen_ * turned_).conjugate() * q);
    }
    seen_ = q;
    turned_.setIdentity();
    const double variance = fix.information.inverse().trace() * std::max(1.0, fix.chi2 / std::max(fix.dof, 1));
    if (!config_.check_imu) {
        compareAttitude(q, fix.information.inverse() * std::max(1.0, fix.chi2 / std::max(fix.dof, 1)), interval);
        return;
    }
    watch_.add(check_clock_, turned_off_, variance, 0.0, axes_, bg_);
    if (watch_.now(bg_) > config_.gyro_noise * config_.gyro_noise) {
        misfits_.emplace_back(check_clock_, std::clamp(interval, 0.0, 1.0));
    }
    double misfit = 0.0;
    while (!misfits_.empty() && check_clock_ - misfits_.front().first > kMisfitWindowS) {
        misfits_.pop_front();
    }
    for (const auto& [when, seconds] : misfits_) {
        misfit += seconds;
    }
    if (misfit >= kMisfitS) {
        misfit_time_ = check_clock_;
    }
    turn_check_.add(check_clock_, turned_off_, variance, 0.0, axes_, bg_);
    if (turn_check_.shifted(bg_, p_.block<3, 3>(6, 6))) {
        const Eigen::Vector3d d = turn_check_.bias() - bg_;
        p_.block<3, 3>(6, 6) += d * d.transpose() + turn_check_.biasCovariance();
        Eigen::MatrixXd h = Eigen::MatrixXd::Zero(3, 12);
        h.block<3, 3>(0, 6).setIdentity();
        update(h, d, turn_check_.biasCovariance());
    }
}

void MultiAntennaInertial::compareAttitude(const Eigen::Quaterniond& seen, const Eigen::Matrix3d& covariance, double interval) {
    const Eigen::Vector3d gap = quaternionToRotationVector(q_.conjugate() * seen);
    gaps_.push_back({check_clock_, std::clamp(interval, 0.0, 1.0), gap.dot((covariance + p_.topLeftCorner<3, 3>()).ldlt().solve(gap))});
    while (check_clock_ - gaps_.front().time >= kGapS) {
        gaps_.pop_front();
    }
    double sum = 0.0;
    for (const Gap& g : gaps_) {
        sum += g.seconds * g.squared;
    }
    if (sum > kMostGap * kGapS) {
        misfit_time_ = check_clock_;
    }
}

bool MultiAntennaInertial::imuFits() const { return !misfit_time_ || check_clock_ - *misfit_time_ > kFitsAgainS; }

void MultiAntennaInertial::restart(const MultiAntennaFix& alone, const GNSSTime& time) {
    const Eigen::Vector3d v = v_;
    initialize(alone.q, alone.information.inverse() * std::max(1.0, alone.chi2 / std::max(alone.dof, 1)) +
                            1e-4 * Eigen::Matrix3d::Identity());
    v_ = v;
    good_time_ = time;
    disagreements_ = 0;
    doubt_ = 0.0;
    ++restarts_;
}

void MultiAntennaInertial::restartAfterGap(const MultiAntennaFix& alone, const GNSSTime& time) {
    const Eigen::Matrix<double, 6, 6> biases = p_.block<6, 6>(6, 6);  // these did not change meanwhile
    restart(alone, time);
    p_.block<6, 6>(6, 6) = biases;
    bridged_s_ = 0.0;
    alignment_.reset();
}

void MultiAntennaInertial::align(const MultiAntennaEpoch& epoch) {
    if (!last_) {
        return;
    }
    alignment_->add(epoch, last_->gyro_raw_radps);
    VelocityAlignment::Result found;
    if (!alignment_->solve(config_.range_rate_sigma_mps, kAlignSpanS, &found) || found.sigmaRad() > enough_rad_ ||
        found.chi2_per_dof > kAlignChi2) {
        return;
    }
    q_ = found.q;
    v_ = found.velocity;
    bg_ = gap_gyro_bias_;
    ba_ = found.accel_bias;
    p_.setZero();
    p_.topLeftCorner<6, 6>() = found.covariance.topLeftCorner<6, 6>();
    p_.block<6, 3>(0, 9) = found.covariance.block<6, 3>(0, 6);
    p_.block<3, 6>(9, 0) = found.covariance.block<3, 6>(6, 0);
    p_.block<3, 3>(9, 9) = found.covariance.block<3, 3>(6, 6);
    p_.block<3, 3>(6, 6) = gap_bias_covariance_.topLeftCorner<3, 3>();
    good_time_ = epoch.time;
    bridged_s_ = 0.0;
    alignment_.reset();
}

MultiAntennaEpoch MultiAntennaInertial::withoutReflections(const MultiAntennaEpoch& epoch) {
    const Eigen::Index n = epoch.carrier_m.rows();
    const Eigen::Index m = epoch.carrier_m.cols();
    std::vector<double> chi2(static_cast<std::size_t>(m), 0.0);
    std::vector<int> count(static_cast<std::size_t>(m), 0);
    // Doppler. A reflection comes from another direction, so its Doppler is wrong as soon as the vehicle moves.
    const Eigen::Vector3d rate = last_ ? Eigen::Vector3d(last_->gyro_raw_radps - bg_) : Eigen::Vector3d::Zero();
    const Eigen::Matrix3d pv = p_.block<3, 3>(3, 3);
    std::vector<double> values;
    std::vector<double> reach;
    std::vector<Eigen::Index> columns;
    const auto judge = [&](double turn) {
        const double middle = agreed(values, reach, turn);
        for (std::size_t k = 0; k < values.size(); ++k) {
            double d = values[k] - middle;
            d -= turn > 0.0 ? turn * std::round(d / turn) : 0.0;
            const auto j = static_cast<std::size_t>(columns[k]);
            const double x = kMisfit * d / reach[k];
            chi2[j] += x * x;
            ++count[j];
        }
        values.clear();
        reach.clear();
        columns.clear();
    };
    std::vector<bool> bad(static_cast<std::size_t>(m), false);
    const auto conclude = [&] {
        for (std::size_t j = 0; j < bad.size(); ++j) {
            bad[j] = bad[j] || (count[j] > 0 && chi2[j] / count[j] > kMisfit * kMisfit);
            chi2[j] = 0.0;
            count[j] = 0;
        }
    };
    for (Eigen::Index i = 0; i < n; ++i) {
        const Eigen::Vector3d v = v_ + q_ * rate.cross(antennas_body_.col(i));
        for (Eigen::Index j = 0; j < m; ++j) {
            const Eigen::Vector3d u = epoch.direction.col(j);
            const double sigma = std::sqrt(std::pow(config_.range_rate_sigma_mps, 2) / u.z() + u.dot(pv * u));
            if (!std::isnan(epoch.range_rate_mps(i, j)) && sigma < 1.0) {
                values.push_back(epoch.range_rate_mps(i, j) + u.dot(v));
                reach.push_back(kMisfit * sigma);
                columns.push_back(j);
            }
        }
        judge(0.0);
    }
    conclude();
    // Carrier phase between the antennas, whole cycles aside.
    const Eigen::Matrix3d pq = p_.topLeftCorner<3, 3>();
    for (Eigen::Index i = 1; i < n; ++i) {
        const Eigen::Vector3d b = antennas_body_.col(i) - antennas_body_.col(0);
        for (Eigen::Index j = 0; j < m; ++j) {
            const double carrier = epoch.carrier_m(i, j) - epoch.carrier_m(0, j);
            const Eigen::Vector3d u = q_.conjugate() * Eigen::Vector3d(epoch.direction.col(j));
            const Eigen::Vector3d lever = b.cross(u);
            const double sigma = std::sqrt(std::pow(epoch.sigma_m(i, j), 2) + std::pow(epoch.sigma_m(0, j), 2) +
                                           lever.dot(pq * lever)) / epoch.wavelength_m;
            if (!std::isnan(carrier) && kMisfit * sigma < 0.4 && !bad[static_cast<std::size_t>(j)]) {
                values.push_back(carrier / epoch.wavelength_m + u.dot(b) / epoch.wavelength_m);
                reach.push_back(kMisfit * sigma);
                columns.push_back(j);
            }
        }
        judge(1.0);
    }
    conclude();
    MultiAntennaEpoch out = epoch;
    for (Eigen::Index j = 0; j < m; ++j) {
        const SatelliteId& satellite = epoch.satellites[static_cast<std::size_t>(j)];
        if (bad[static_cast<std::size_t>(j)]) {
            misfit_[satellite] = epoch.time;
        }
        const auto last = misfit_.find(satellite);
        if (last != misfit_.end() && epoch.time - last->second <= config_.reflection_hold_s) {
            left_out_.push_back(satellite);
            out.carrier_m.col(j).setConstant(std::numeric_limits<double>::quiet_NaN());
            out.range_rate_mps.col(j).setConstant(std::numeric_limits<double>::quiet_NaN());
        }
    }
    return out;
}

bool MultiAntennaInertial::firstVelocity(MultiAntennaEpoch epoch, const Eigen::Vector3d& rate_body, Eigen::Vector3d* velocity,
                                         Eigen::Matrix3d* covariance) const {
    const Eigen::Index m = epoch.range_rate_mps.cols();
    while (solveMultiAntennaVelocity(epoch, antennas_body_, q_, rate_body, config_.range_rate_sigma_mps, velocity, covariance)) {
        Eigen::VectorXd cost = Eigen::VectorXd::Zero(m);
        int satellites = 0;
        int dof = -3;
        for (Eigen::Index i = 0; i < epoch.range_rate_mps.rows(); ++i) {
            const Eigen::Vector3d v = *velocity + q_ * rate_body.cross(antennas_body_.col(i));
            const Eigen::VectorXd d = epoch.range_rate_mps.row(i).transpose() + epoch.direction.transpose() * v;
            const Eigen::VectorXd w = (d.array().isNaN()).select(0.0, epoch.direction.row(2).transpose().array() /
                                                                          std::pow(config_.range_rate_sigma_mps, 2));
            const Eigen::VectorXd known = d.array().isNaN().select(0.0, d.array());
            const int count = static_cast<int>((w.array() > 0.0).count());
            if (count == 0) {
                continue;
            }
            const double middle = w.dot(known) / w.sum();
            cost += (w.array() * (known.array() - middle).square()).matrix();
            dof += count - 1;
            satellites = std::max(satellites, count);
        }
        if (satellites < kDopplerSatellites) {
            return false;
        }
        if (cost.sum() < kCleanChi2 * dof) {
            *covariance += std::pow(kFirstVelocitySigma, 2) * Eigen::Matrix3d::Identity();
            return true;
        }
        Eigen::Index worst = 0;
        cost.maxCoeff(&worst);
        epoch.range_rate_mps.col(worst).setConstant(std::numeric_limits<double>::quiet_NaN());
    }
    return false;
}

bool MultiAntennaInertial::persists(const Eigen::Quaterniond& alone, Repeated* seen) const {
    const Eigen::Quaterniond apart = alone * q_.conjugate();
    seen->count = seen->count > 0 && apart.angularDistance(seen->apart) < 0.5 * kApartRad ? seen->count + 1 : 1;
    seen->apart = apart;
    return seen->count >= kPersistent;
}

MultiAntennaFix MultiAntennaInertial::processEpoch(const MultiAntennaEpoch& given) {
    left_out_.clear();
    const bool screened = config_.drop_reflections && initialized_ && !alignment_ && confirmed() && last_;
    if (screened && given.time - state_time_ > 0.0 && given.time - state_time_ < 0.5) {
        propagate(last_->gyro_raw_radps, last_->accel_raw, given.time - state_time_);
        state_time_ = given.time;
    }
    const MultiAntennaEpoch epoch = screened ? withoutReflections(given) : given;
    if (screened && epoch_time_) {
        const double dt = std::clamp(given.time - *epoch_time_, 0.0, 1.0);
        const bool most = static_cast<double>(left_out_.size()) > kMostMisfit * static_cast<double>(given.satellites.size());
        doubt_ = most ? doubt_ + kDoubt * kDoubt * dt : doubt_ * std::exp(-dt / kDoubtFadesS);
    }
    MultiAntennaFix fix;
    if (!leveled_) {
        return fix;
    }
    const double ahead = epoch.time - state_time_;
    if (last_ && ahead > 0.0 && ahead < 0.5) {
        propagate(last_->gyro_raw_radps, last_->accel_raw, ahead);
        state_time_ = epoch.time;
    }
    const double interval = epoch_time_ ? epoch.time - *epoch_time_ : 0.0;
    epoch_time_ = epoch.time;
    if (!initialized_) {
        // The heading turns freely until the antennas give it.
        AttitudePrior prior;
        prior.up_body = q_.conjugate() * Eigen::Vector3d::UnitZ();
        const double waited = epoch.time - level_time_;
        prior.up_sigma_rad = std::sqrt(std::pow(config_.rest_tilt_sigma_rad, 2) +
                                       std::pow(config_.gyro_noise, 2) * waited +
                                       std::pow(1e-3 * waited, 2));
        MultiAntennaConfig config = antennas_;
        MultiAntennaConfig without_level = antennas_;
        if (config_.drop_reflections) {
            const auto antennas = (!epoch.carrier_m.array().isNaN()).rowwise().any().count();  // that are on
            without_level.min_margin = std::max(without_level.min_margin, antennas > 2 ? kFirstMargin : kFirstMarginOfTwo);
            config.min_margin = without_level.min_margin;
        }
        config.min_dof = 1;  // the level counts too
        fix = solveMultiAntennaAttitude(epoch, antennas_body_, prior, config, map_);
        bool rested = true;
        if (config_.drop_reflections && fix.fixed) {
            // A wrong first attitude would condemn the good satellites.
            const double off = std::acos(std::clamp((fix.q * *prior.up_body).z(), -1.0, 1.0));
            fix.fixed = off < kFirstTilt * prior.up_sigma_rad && persists(fix.q, &with_level_);
        }
        if (config_.drop_reflections && !fix.fixed && antennas_body_.cols() >= 3 &&
            epoch.time - check_time_ >= config_.check_interval_s) {
            // The vehicle may have moved while it was taken to be at rest: do without the level.
            check_time_ = epoch.time;
            fix = solveMultiAntennaAttitude(epoch, antennas_body_, {}, without_level, map_);
            fix.fixed = fix.fixed && persists(fix.q, &without_level_);
            rested = !fix.fixed;
            prior.up_sigma_rad = rested ? prior.up_sigma_rad : 1.0;
        }
        if (!fix.fixed) {
            return fix;
        }
        // With two antennas the turn about their line comes from the level.
        const Eigen::Vector3d up = *prior.up_body;
        const Eigen::Matrix3d level = (Eigen::Matrix3d::Identity() - up * up.transpose()) / std::pow(prior.up_sigma_rad, 2);
        initialize(fix.q, (level + fix.information + Eigen::Matrix3d::Identity()).inverse() *
                              std::max(1.0, fix.chi2 / std::max(fix.dof, 1)));
        if (config_.drop_reflections) {
            p_.topLeftCorner<3, 3>() += std::pow(kFirstSigmaRad, 2) * Eigen::Matrix3d::Identity();
            // The gyro bias is the mean over the rest, not a guess, unless there was none or it was cut short.
            const double mean = 1.5 * config_.gyro_noise / std::sqrt(rested_s_);
            const double guess = config_.initial_gyro_bias;
            const double bias = !rested ? std::max(guess, kMovedGyroBias) : moved_ ? guess : std::min(guess, mean);
            p_.block<3, 3>(6, 6) = bias * bias * Eigen::Matrix3d::Identity();
        }
        good_time_ = epoch.time;
        check_time_ = epoch.time;
        disagreements_ = 0;
    } else if (antennas_body_.cols() >= 2) {
        MultiAntennaFix alone;
        if (bridged_s_ > 0.0 && antennas_body_.cols() >= 3) {
            alone = solveMultiAntennaAttitude(epoch, antennas_body_, {}, antennas_, map_);
        }
        if (alone.fixed && bridged_s_ >= kLongGapS) {
            // It may have turned farther than any search about the prediction goes.
            restartAfterGap(alone, epoch.time);
        }
        AttitudePrior prior;
        prior.q = q_;
        prior.covariance = p_.topLeftCorner<3, 3>();
        MultiAntennaConfig config = antennas_;
        config.min_dof = 1;
        // With one direction between antennas a false set of integers near a poor prediction can look good, and
        // nothing contradicts it later: wait until Doppler and IMU have found it.
        if (alignment_) {
            good_time_ = epoch.time;
        } else {
            fix = solveMultiAntennaAttitude(map_.degree > 0 ? withoutAntennaPhase(epoch, map_, q_) : epoch, antennas_body_, prior, config);
        }
        double inflation = interval > 0.0 ? std::max(1.0, 2.0 * config_.multipath_time_s / interval) : 1.0;
        if (config_.check_imu && !alignment_) {
            const double before = turn_check_.excess(check_clock_);
            if (!fix.fixed && before > 0.0 && antennas_body_.cols() >= 3) {
                fix = solveMultiAntennaAttitude(epoch, antennas_body_, {}, antennas_, map_);
            }
            if (fix.fixed) {
                compareTurn(fix, interval);
            }
            const double excess = turn_check_.excess(check_clock_);
            // What the last moments have added already.
            p_.topLeftCorner<3, 3>() += std::max(0.0, excess - before) * kCheckAddedS * Eigen::Matrix3d::Identity();
            if (excess > config_.gyro_noise * config_.gyro_noise) {
                ++doubted_;
                // The less the IMU says between them, the more each epoch has to.
                inflation = std::max(1.0, inflation * config_.gyro_noise / std::sqrt(excess));
            }
        }
        if (fix.fixed && !config_.check_imu && comparesImu()) {
            compareTurn(fix, interval);
        }
        fix.fixed = fix.fixed && updateAttitude(fix, inflation);
        if (fix.fixed) {
            good_time_ = epoch.time;
        }
        if (alone.fixed && bridged_s_ > 0.0) {
            if (q_.angularDistance(alone.q) > kApartRad) {
                restartAfterGap(alone, epoch.time);
                fix = alone;
            }
            bridged_s_ = 0.0;
        }
        const bool lost = epoch.time - good_time_ > config_.restart_after_s;
        if (antennas_body_.cols() >= 3 && (lost || epoch.time - check_time_ >= config_.check_interval_s)) {
            check_time_ = epoch.time;
            alone = solveMultiAntennaAttitude(given, antennas_body_, {}, antennas_, map_);
            if (alone.fixed) {
                bool other = false;
                if (config_.drop_reflections) {
                    // Without satellites that fit, the inertial attitude is still the better one for long: only one that
                    // its uncertainty cannot explain, again and again, replaces it.
                    const double sure = std::sqrt(p_.topLeftCorner<3, 3>().trace());
                    const bool apart = q_.angularDistance(alone.q) > std::max(kSureRad, 4.0 * sure);
                    other = apart && persists(alone.q, &apart_);
                    apart_.count = apart && !other ? apart_.count : 0;
                } else {
                    disagreements_ = q_.angularDistance(alone.q) > kApartRad ? disagreements_ + 1 : 0;
                    other = lost || disagreements_ >= 3;
                }
                if (other) {
                    restart(alone, epoch.time);
                    fix = alone;
                }
            }
        }
    }
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Matrix3d covariance;
    const Eigen::Vector3d rate = last_ ? Eigen::Vector3d(last_->gyro_raw_radps - bg_) : Eigen::Vector3d::Zero();
    const bool known = p_.block<3, 3>(3, 3).trace() < kKnownVelocity * kKnownVelocity;
    if (config_.drop_reflections && !known ? firstVelocity(epoch, rate, &velocity, &covariance)
                                           : solveMultiAntennaVelocity(epoch, antennas_body_, q_, rate, config_.range_rate_sigma_mps,
                                                                       &velocity, &covariance)) {
        Eigen::MatrixXd h = Eigen::MatrixXd::Zero(3, 12);
        h.block<3, 3>(0, 3).setIdentity();
        if (config_.check_imu) {
            const double before = velocity_check_.excess(check_clock_);
            velocity_check_.add(check_clock_, velocity - gained_, covariance.trace(), tilted_, axes_, ba_);
            const double excess = velocity_check_.excess(check_clock_);
            p_.block<3, 3>(3, 3) += std::max(0.0, excess - before) * kCheckAddedS * Eigen::Matrix3d::Identity();
        }
        const Eigen::Vector3d residual = velocity - v_;
        const Eigen::Matrix3d s = p_.block<3, 3>(3, 3) + covariance;
        if (residual.dot(s.ldlt().solve(residual)) < 30.0) {
            update(h, residual, covariance);
        }
    }
    if (alignment_) {
        align(epoch);
    }
    return fix;
}

}  // namespace attitude
}  // namespace libgnss
