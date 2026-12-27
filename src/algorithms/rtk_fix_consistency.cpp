#include <libgnss++/algorithms/rtk.hpp>
#include <libgnss++/algorithms/rtk_fix_consistency.hpp>

#include <algorithm>
#include <cmath>

namespace libgnss {
namespace rtk_fix_consistency {

FixFloatConsistency evaluate(const Eigen::Matrix3d& float_position_covariance,
                             const Eigen::MatrixXd& qab,
                             const Eigen::MatrixXd& qb,
                             const Eigen::VectorXd& dd_float,
                             const Eigen::VectorXd& dd_fixed) {
    FixFloatConsistency out;
    const auto nb = dd_float.size();
    if (nb == 0 || dd_fixed.size() != nb || qb.rows() != nb || qb.cols() != nb ||
        qab.rows() < 3 || qab.cols() != nb || !float_position_covariance.allFinite() ||
        !qab.allFinite() || !qb.allFinite() || !dd_float.allFinite() || !dd_fixed.allFinite()) {
        return out;
    }
    const Eigen::MatrixXd q = 0.5 * (qb + qb.transpose());
    const Eigen::LDLT<Eigen::MatrixXd> ldlt(q);
    if (ldlt.info() != Eigen::Success || !(ldlt.vectorD().minCoeff() > 0.0)) return out;
    const Eigen::VectorXd delta = dd_float - dd_fixed;
    const Eigen::MatrixXd qab3 = qab.topRows(3);
    const Eigen::VectorXd w = ldlt.solve(delta);
    const double misfit = delta.dot(w);
    const Eigen::Matrix3d d_cov = qab3 * ldlt.solve(qab3.transpose());
    const Eigen::Matrix3d d = 0.5 * (d_cov + d_cov.transpose());
    out.jump = -qab3 * w;
    out.ambiguities = static_cast<int>(nb);
    out.misfit_per_ambiguity = misfit / static_cast<double>(nb);
    const Eigen::LDLT<Eigen::Matrix3d> dl(d);
    if (dl.info() == Eigen::Success && dl.vectorD().minCoeff() > 0.0) {
        const double nis = out.jump.dot(dl.solve(out.jump));
        if (std::isfinite(nis)) out.position_nis = std::max(0.0, nis);
    }
    Eigen::Matrix3d p = 0.5 * (float_position_covariance + float_position_covariance.transpose()) - d;
    // Keep the conditional covariance positive semi-definite (rounding, or a
    // float covariance the wide-lane constraints already tightened).
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(0.5 * (p + p.transpose()));
    const Eigen::Vector3d ev = es.eigenvalues().cwiseMax(1e-8);
    out.fixed_covariance = es.eigenvectors() * ev.asDiagonal() * es.eigenvectors().transpose();
    out.valid = std::isfinite(out.misfit_per_ambiguity) && out.fixed_covariance.allFinite();
    return out;
}

Eigen::Matrix3d reportedFixedCovariance(const FixFloatConsistency& c, double floor_m) {
    if (!c.valid) return Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
    Eigen::Matrix3d p = std::max(1.0, c.misfit_per_ambiguity) * c.fixed_covariance;
    if (std::isfinite(c.position_nis) && c.position_nis > kChiSquare3Dof999) {
        p += c.jump * c.jump.transpose();
    }
    if (std::isfinite(floor_m) && floor_m > 0.0) p += Eigen::Matrix3d::Identity() * floor_m * floor_m;
    return 0.5 * (p + p.transpose());
}

}  // namespace rtk_fix_consistency

bool RTKProcessor::evaluateFixFloatConsistency(const MatrixXd& Qab, const MatrixXd& Qb,
                                               const VectorXd& dd_float, const VectorXd& dd_fixed) {
    if (filter_state_.covariance.rows() < 3 || filter_state_.covariance.cols() < 3) return true;
    const auto c = rtk_fix_consistency::evaluate(filter_state_.covariance.topLeftCorner<3, 3>(), Qab, Qb,
                                                 dd_float, dd_fixed);
    if (!c.valid) return true;
    debug_telemetry_.fix_ambiguity_misfit = c.misfit_per_ambiguity;
    debug_telemetry_.fix_float_position_nis = c.position_nis;
    debug_telemetry_.fix_ambiguity_count = c.ambiguities;
    const double max_misfit = rtk_config_.max_fix_ambiguity_misfit;
    if (std::isfinite(max_misfit) && max_misfit > 0.0 && c.misfit_per_ambiguity > max_misfit) {
        debug_telemetry_.reject_reason = "fix_ambiguity_misfit";
        return false;
    }
    const double max_nis = rtk_config_.max_fix_float_position_nis;
    if (std::isfinite(max_nis) && max_nis > 0.0 && std::isfinite(c.position_nis) &&
        c.position_nis > max_nis) {
        debug_telemetry_.reject_reason = "fix_float_position_nis";
        return false;
    }
    fixed_float_position_covariance_ = filter_state_.covariance.topLeftCorner<3, 3>();
    fixed_position_covariance_ = rtk_fix_consistency::reportedFixedCovariance(
        c, rtk_config_.fixed_covariance_floor_m);
    return true;
}

}  // namespace libgnss
