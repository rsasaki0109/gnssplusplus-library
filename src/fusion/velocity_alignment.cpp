#include <libgnss++/fusion/velocity_alignment.hpp>

#include <libgnss++/fusion/attitude.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <vector>

namespace libgnss {
namespace attitude {

namespace {
const Eigen::Vector3d kGravity(0.0, 0.0, -9.80665);
constexpr std::size_t kFewest = 5;    // epochs
constexpr std::size_t kMost = 100;    // epochs kept
}  // namespace

double VelocityAlignment::Result::sigmaRad() const {
    return std::sqrt(covariance.topLeftCorner<3, 3>().diagonal().maxCoeff());
}

void VelocityAlignment::propagate(const Eigen::Vector3d& gyro_raw, const Eigen::Vector3d& accel_raw, double dt) {
    const Eigen::Vector3d turn = dt * (gyro_raw - gyro_bias_);
    const Eigen::Matrix3d middle = (turned_ * smallAngleQuaternion(0.5 * turn)).toRotationMatrix();
    const Eigen::Vector3d gain = dt * (middle * (accel_raw - accel_bias_));
    Matrix9 step = Matrix9::Identity();
    step.block<3, 3>(0, 6) = -dt * middle;
    step.block<3, 3>(3, 0) = -skew(gain);
    transition_ = step * transition_;
    errors_ = step * errors_ * step.transpose();
    errors_.block<3, 3>(0, 0) += dt * gyro_noise_ * gyro_noise_ * Eigen::Matrix3d::Identity();
    errors_.block<3, 3>(3, 3) += dt * accel_noise_ * accel_noise_ * Eigen::Matrix3d::Identity();
    gained_ += gain;
    turns_ += dt * middle;
    turned_ = (turned_ * smallAngleQuaternion(turn)).normalized();
    time_ += dt;
}

void VelocityAlignment::add(const MultiAntennaEpoch& epoch, const Eigen::Vector3d& gyro_raw) {
    Moment now;
    now.epoch = epoch;
    now.rate = gyro_raw - gyro_bias_;
    now.time = time_;
    now.turned = turned_;
    now.gained = gained_;
    now.turns = turns_;
    now.errors = errors_;
    now.transition = transition_;
    moments_.push_back(std::move(now));
    if (moments_.size() > kMost) {
        moments_.pop_front();
    }
}

bool VelocityAlignment::solve(double range_rate_sigma_mps, double span_s, Result* result) const {
    std::vector<const Moment*> used;
    for (const Moment& m : moments_) {
        if (m.time >= time_ - span_s) {
            used.push_back(&m);
        }
    }
    if (used.size() < kFewest) {
        return false;
    }
    using Vector9 = Eigen::Matrix<double, 9, 1>;
    Eigen::Quaterniond start = Eigen::Quaterniond::Identity();
    Eigen::Vector3d speed = Eigen::Vector3d::Zero();  // velocity at the last epoch
    const Moment& last = *used.back();
    Eigen::Vector3d bias = Eigen::Vector3d::Zero();   // more than known before
    Matrix9 normal;
    double chi2 = 0.0;
    int count = 0;
    std::vector<Eigen::Vector3d> velocity(used.size());
    std::vector<Eigen::Matrix3d> covariance(used.size());
    std::vector<char> good(used.size(), 0);
    // The velocity of the vehicle depends a little on the attitude, by the turning of the antennas about it.
    const auto measure = [&]() {
        count = 0;
        for (std::size_t k = 0; k < used.size(); ++k) {
            good[k] = solveMultiAntennaVelocity(used[k]->epoch, antennas_body_, start * used[k]->turned, used[k]->rate,
                                                range_rate_sigma_mps, &velocity[k], &covariance[k]) ? 1 : 0;
            count += good[k];
        }
        return count >= static_cast<int>(kFewest);
    };
    for (int round = 0; round < 3; ++round) {
        if (!measure()) {
            return false;
        }
        Eigen::Vector3d world = Eigen::Vector3d::Zero();
        Eigen::Vector3d body = Eigen::Vector3d::Zero();
        for (std::size_t k = 0; k < used.size(); ++k) {
            if (good[k]) {
                world += (velocity[k] - used[k]->time * kGravity) / count;
                body += used[k]->gained / count;
            }
        }
        Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
        for (std::size_t k = 0; k < used.size(); ++k) {
            if (good[k]) {
                scatter += (velocity[k] - used[k]->time * kGravity - world) * (used[k]->gained - body).transpose();
            }
        }
        const Eigen::JacobiSVD<Eigen::Matrix3d> svd(scatter, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const double sign = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0 ? -1.0 : 1.0;
        start = Eigen::Quaterniond(svd.matrixU() * Eigen::Vector3d(1.0, 1.0, sign).asDiagonal() *
                                   svd.matrixV().transpose()).normalized();
        speed = world - start * body + last.time * kGravity + start * last.gained;
    }
    // The unknowns are the attitude and velocity at the last epoch: the filter goes on from there, and what the
    // integrated IMU got wrong before then counts backwards. That error of an epoch is, in terms of the errors since
    // the start here and at the last epoch, gained - gained(last) + [gained difference] x turned(last).
    const int n = 3 * static_cast<int>(used.size());
    Eigen::MatrixXd drift = Eigen::MatrixXd::Zero(n, n);
    std::vector<Eigen::Matrix<double, 3, 9>> of_last(used.size(), Eigen::Matrix<double, 3, 9>::Zero());
    std::vector<Eigen::Matrix<double, 3, 9>> with_last(used.size());  // covariance of gained here, errors at last
    std::vector<Matrix9> back(used.size());
    for (std::size_t k = 0; k < used.size(); ++k) {
        of_last[k].block<3, 3>(0, 0) = skew(used[k]->gained - last.gained);
        of_last[k].block<3, 3>(0, 3) = -Eigen::Matrix3d::Identity();
        back[k] = used[k]->transition.inverse();
        with_last[k] = (last.transition * back[k] * used[k]->errors).middleCols<3>(3).transpose();
    }
    for (std::size_t i = 0; i < used.size(); ++i) {
        const Eigen::Matrix<double, 9, 3> here = back[i] * used[i]->errors.middleCols<3>(3);
        for (std::size_t k = i; k < used.size(); ++k) {
            const Eigen::Matrix3d both = used[k]->transition.middleRows<3>(3) * here +
                                         with_last[k] * of_last[i].transpose() +
                                         of_last[k] * with_last[i].transpose() +
                                         of_last[k] * last.errors * of_last[i].transpose();
            drift.block<3, 3>(3 * k, 3 * i) = both;
            drift.block<3, 3>(3 * i, 3 * k) = both.transpose();
        }
    }
    for (int round = 0; round < 6; ++round) {
        if (!measure()) {
            return false;
        }
        normal.setZero();
        normal.block<3, 3>(6, 6) = accel_bias_information_;
        Vector9 right = Vector9::Zero();
        right.tail<3>() = -accel_bias_information_ * bias;
        chi2 = bias.dot(accel_bias_information_ * bias);
        const Eigen::Matrix3d r = start.toRotationMatrix();
        Eigen::MatrixXd h = Eigen::MatrixXd::Zero(n, 9);
        Eigen::VectorXd residual = Eigen::VectorXd::Zero(n);
        Eigen::MatrixXd noise = drift;
        for (std::size_t k = 0; k < used.size(); ++k) {
            const Moment& m = *used[k];
            const Eigen::Index row = 3 * static_cast<Eigen::Index>(k);
            if (!good[k]) {
                noise.middleRows<3>(row).setZero();
                noise.middleCols<3>(row).setZero();
                noise.block<3, 3>(row, row).setIdentity();
                continue;
            }
            // In the axes of the body at the start.
            const Eigen::Matrix3d turns = m.turns - last.turns;
            const Eigen::Vector3d gained = m.gained - last.gained - turns * bias;
            residual.segment<3>(row) = r.transpose() * (velocity[k] - speed - (m.time - last.time) * kGravity) - gained;
            h.block<3, 3>(row, 0) = -skew(gained);
            h.block<3, 3>(row, 3) = r.transpose();
            h.block<3, 3>(row, 6) = -turns;
            noise.block<3, 3>(row, row) += r.transpose() * covariance[k] * r;
        }
        const Eigen::LLT<Eigen::MatrixXd> root(noise);
        if (root.info() != Eigen::Success) {
            return false;
        }
        root.matrixL().solveInPlace(h);
        root.matrixL().solveInPlace(residual);
        normal += h.transpose() * h;
        right += h.transpose() * residual;
        chi2 += residual.squaredNorm();
        const Vector9 step = normal.ldlt().solve(right);
        if (!step.allFinite()) {
            return false;
        }
        start = (start * smallAngleQuaternion(step.head<3>())).normalized();
        speed += step.segment<3>(3);
        bias += step.tail<3>();
        if (step.head<3>().norm() < 1e-4) {
            break;
        }
    }
    const Matrix9 inverse = normal.inverse();
    if (!inverse.allFinite()) {
        return false;
    }
    result->chi2_per_dof = chi2 / std::max(3 * count - 6, 1);
    result->q = (start * last.turned).normalized();
    result->velocity = speed;
    result->accel_bias = accel_bias_ + bias;
    Matrix9 now = Matrix9::Identity();  // the attitude in the axes of the body now
    now.block<3, 3>(0, 0) = last.turned.toRotationMatrix().transpose();
    result->covariance = std::max(1.0, result->chi2_per_dof) * now * inverse * now.transpose();
    result->covariance = 0.5 * (result->covariance + result->covariance.transpose()).eval();
    return true;
}

}  // namespace attitude
}  // namespace libgnss
