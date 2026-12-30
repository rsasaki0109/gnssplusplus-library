#include <libgnss++/fusion/multi_antenna_inertial.hpp>

#include <libgnss++/fusion/attitude.hpp>

#include <algorithm>
#include <cmath>

namespace libgnss {
namespace attitude {

namespace {
const Eigen::Vector3d kGravity(0.0, 0.0, -9.80665);
constexpr double kApartRad = 10.0 * 3.14159265358979323846 / 180.0;  // not the same attitude
constexpr double kAlignSpanS = 20.0;
constexpr double kAlignChi2 = 4.0;  // per degree of freedom
constexpr double kLongGapS = 0.5;  // the vehicle may have turned anywhere
}

MultiAntennaInertial::MultiAntennaInertial(const Eigen::Matrix3Xd& antennas_body,
                                           const MultiAntennaConfig& antennas,
                                           const MultiAntennaInertialConfig& config, const AntennaPhaseMap& map)
    : antennas_body_(antennas_body), antennas_(antennas), config_(config), map_(map) {}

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
    p_ = phi * p_ * phi.transpose();
    const double densities[4] = {config_.gyro_noise, config_.accel_noise, config_.gyro_bias_walk,
                                 config_.accel_bias_walk};
    for (int k = 0; k < 4; ++k) {
        p_.block<3, 3>(3 * k, 3 * k) += dt * densities[k] * densities[k] * Eigen::Matrix3d::Identity();
    }
}

void MultiAntennaInertial::processImu(const ImuSample& sample) {
    if (!first_time_) {
        first_time_ = sample.time;
    }
    if (!leveled_) {
        if (sample.time - *first_time_ <= config_.rest_s) {
            rest_gyro_ += sample.gyro_raw_radps;
            rest_accel_ += sample.accel_raw;
            ++rest_count_;
        } else {
            bg_ = rest_gyro_ / rest_count_;
            const Eigen::Vector3d up = rest_accel_.normalized();
            q_ = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitZ());
            leveled_ = true;
            level_time_ = state_time_;
            if (antennas_body_.cols() == 1 && config_.initial_yaw_rad) {
                // Turn the level attitude so that body x points along the heading.
                const Eigen::Vector3d x = q_ * Eigen::Vector3d::UnitX();
                const double turn = *config_.initial_yaw_rad - std::atan2(x.y(), x.x());
                initialize(smallAngleQuaternion(Eigen::Vector3d(0.0, 0.0, turn)) * q_,
                           std::pow(config_.rest_tilt_sigma_rad, 2) * Eigen::Matrix3d::Identity() +
                               std::pow(config_.initial_yaw_sigma_rad, 2) * up * up.transpose());
            }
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

void MultiAntennaInertial::restart(const MultiAntennaFix& alone, const GNSSTime& time) {
    const Eigen::Vector3d v = v_;
    initialize(alone.q, alone.information.inverse() * std::max(1.0, alone.chi2 / std::max(alone.dof, 1)) +
                            1e-4 * Eigen::Matrix3d::Identity());
    v_ = v;
    good_time_ = time;
    disagreements_ = 0;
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

MultiAntennaFix MultiAntennaInertial::processEpoch(const MultiAntennaEpoch& epoch) {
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
        config.min_dof = 1;  // the level counts too
        fix = solveMultiAntennaAttitude(epoch, antennas_body_, prior, config, map_);
        if (!fix.fixed) {
            return fix;
        }
        // With two antennas the turn about their line comes from the level.
        const Eigen::Vector3d up = *prior.up_body;
        const Eigen::Matrix3d level = (Eigen::Matrix3d::Identity() - up * up.transpose()) / std::pow(prior.up_sigma_rad, 2);
        initialize(fix.q, (level + fix.information + Eigen::Matrix3d::Identity()).inverse() *
                              std::max(1.0, fix.chi2 / std::max(fix.dof, 1)));
        good_time_ = epoch.time;
        check_time_ = epoch.time;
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
        const double inflation =
            interval > 0.0 ? std::max(1.0, 2.0 * config_.multipath_time_s / interval) : 1.0;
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
            alone = solveMultiAntennaAttitude(epoch, antennas_body_, {}, antennas_, map_);
            if (alone.fixed) {
                const bool apart = q_.angularDistance(alone.q) > kApartRad;
                disagreements_ = apart ? disagreements_ + 1 : 0;
                if (lost || disagreements_ >= 3) {
                    restart(alone, epoch.time);
                    fix = alone;
                }
            }
        }
    }
    Eigen::Vector3d velocity;
    Eigen::Matrix3d covariance;
    const Eigen::Vector3d rate = last_ ? Eigen::Vector3d(last_->gyro_raw_radps - bg_) : Eigen::Vector3d::Zero();
    if (solveMultiAntennaVelocity(epoch, antennas_body_, q_, rate, config_.range_rate_sigma_mps, &velocity,
                                  &covariance)) {
        Eigen::MatrixXd h = Eigen::MatrixXd::Zero(3, 12);
        h.block<3, 3>(0, 3).setIdentity();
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
