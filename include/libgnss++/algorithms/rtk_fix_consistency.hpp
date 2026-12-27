#pragma once

#include <Eigen/Dense>

#include <limits>

namespace libgnss::rtk_fix_consistency {

/// 99.9 % point of the chi-square distribution with 3 degrees of freedom.
constexpr double kChiSquare3Dof999 = 16.266;

/// How well a LAMBDA integer vector fits the float solution it came from.
struct FixFloatConsistency {
    bool valid = false;
    int ambiguities = 0;
    /// (a_float - a_fixed)' Qb^-1 (a_float - a_fixed) / nb: about 1 for a
    /// correct fix of an unbiased float (chi-square with nb degrees of
    /// freedom over nb), large when the float ambiguities fit no integer.
    double misfit_per_ambiguity = std::numeric_limits<double>::quiet_NaN();
    /// Float-to-fixed position jump d (fixed - float, metres).
    Eigen::Vector3d jump = Eigen::Vector3d::Zero();
    /// d' D^-1 d with D = Qab Qb^-1 Qba, the covariance of d under a correct
    /// fix (chi-square, 3 degrees of freedom).
    double position_nis = std::numeric_limits<double>::quiet_NaN();
    /// Conditional covariance of the fixed position, P_float - D.
    Eigen::Matrix3d fixed_covariance = Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
};

/**
 * @brief Fix-float consistency of an ambiguity resolution.
 *
 * `float_position_covariance` is the float position covariance (3x3),
 * `qab` the position-ambiguity cross covariance (3 x nb, extra state rows
 * are ignored), `qb` the float ambiguity covariance (nb x nb), `dd_float`
 * and `dd_fixed` the float and fixed DD ambiguities (cycles). Returns
 * valid == false for empty, non-finite or indefinite input.
 */
FixFloatConsistency evaluate(const Eigen::Matrix3d& float_position_covariance,
                             const Eigen::MatrixXd& qab,
                             const Eigen::MatrixXd& qb,
                             const Eigen::VectorXd& dd_float,
                             const Eigen::VectorXd& dd_fixed);

/**
 * @brief Covariance to report for a fixed solution.
 *
 * The conditional covariance scaled by max(1, misfit per ambiguity), plus
 * d d' of the float-to-fixed jump when the position NIS exceeds the 99.9 %
 * chi-square(3) point (a fix that moved the solution further than its own
 * statistics allow may be the wrong integer vector, and the error it then
 * has is of the size of that jump), plus `floor_m`^2 per axis: the Kalman
 * filter treats carrier noise as white, so time-correlated multipath and
 * unmodelled NLOS biases leave a fixed solution centimetres off while its
 * conditional covariance has shrunk to millimetres. Symmetric; NaN when `c`
 * is not valid.
 */
Eigen::Matrix3d reportedFixedCovariance(const FixFloatConsistency& c, double floor_m);

}  // namespace libgnss::rtk_fix_consistency
