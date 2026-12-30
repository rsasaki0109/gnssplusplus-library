#pragma once

#include <Eigen/Dense>

#include <cstddef>
#include <vector>

namespace libgnss {

using Eigen::VectorXd;
using Eigen::MatrixXd;

/**
 * Products with a mostly zero m x n design matrix, over its non-zeros only.
 *
 * A double-difference row touches about seven states. Each sum runs over the
 * non-zeros only, so results equal the dense product to rounding. Matrices
 * that are tiny, or not sparse enough to gain, use the dense product, and so
 * does a non-finite factor, where a skipped zero would hide a NaN.
 */
class SparseDesign {
public:
    explicit SparseDesign(const MatrixXd& design) : dense_(design) {
        const Eigen::Index m = design.rows();
        const Eigen::Index n = design.cols();
        starts_.assign(static_cast<std::size_t>(m) + 1U, 0);
        for (Eigen::Index row = 0; row < m; ++row) {
            for (Eigen::Index col = 0; col < n; ++col) {
                const double value = design(row, col);
                if (value != 0.0) {
                    entries_.push_back({col, value});
                }
            }
            starts_[static_cast<std::size_t>(row) + 1U] = entries_.size();
        }
        sparse_ = m + n >= 20 && 4 * entries_.size() <= static_cast<std::size_t>(m * n) &&
                  design.allFinite();
    }

    /// left * H'
    MatrixXd timesTranspose(const MatrixXd& left) const {
        if (!usable(left)) return left * dense_.transpose();
        MatrixXd result = MatrixXd::Zero(left.rows(), dense_.rows());
        for (Eigen::Index row = 0; row < dense_.rows(); ++row) {
            for (std::size_t e = begin(row); e < end(row); ++e) {
                result.col(row) += left.col(entries_[e].col) * entries_[e].value;
            }
        }
        return result;
    }

    /// H * right
    MatrixXd times(const MatrixXd& right) const {
        if (!usable(right)) return dense_ * right;
        MatrixXd result(dense_.rows(), right.cols());
        for (Eigen::Index col = 0; col < right.cols(); ++col) {
            for (Eigen::Index row = 0; row < dense_.rows(); ++row) {
                double sum = 0.0;
                for (std::size_t e = begin(row); e < end(row); ++e) {
                    sum += entries_[e].value * right(entries_[e].col, col);
                }
                result(row, col) = sum;
            }
        }
        return result;
    }

    /// left * H
    MatrixXd leftTimes(const MatrixXd& left) const {
        if (!usable(left)) return left * dense_;
        MatrixXd result = MatrixXd::Zero(left.rows(), dense_.cols());
        for (Eigen::Index row = 0; row < dense_.rows(); ++row) {
            for (std::size_t e = begin(row); e < end(row); ++e) {
                result.col(entries_[e].col) += left.col(row) * entries_[e].value;
            }
        }
        return result;
    }

private:
    struct Entry {
        Eigen::Index col;
        double value;
    };
    std::size_t begin(Eigen::Index row) const { return starts_[static_cast<std::size_t>(row)]; }
    std::size_t end(Eigen::Index row) const { return starts_[static_cast<std::size_t>(row) + 1U]; }
    bool usable(const MatrixXd& other) const { return sparse_ && other.allFinite(); }

    const MatrixXd& dense_;
    std::vector<Entry> entries_;
    std::vector<std::size_t> starts_;
    bool sparse_ = false;
};

/**
 * Kalman filter measurement update, compatible with RTKLIB's filter() behavior.
 *
 * Performs the standard KF update on active states only (states where
 * x[i] != 0.0 and P[i,i] > 0.0), matching RTKLIB's sparse-state convention.
 * An optional force-active mask admits zero-valued error/velocity states
 * without changing the convention for unmasked states.
 *
 * Algorithm:
 *   ix = active state indices ((x[i] != 0 || force_active[i]) && P[i,i] > 0)
 *   x_ = x[ix],  P_ = P[ix,ix],  H_ = H[:,ix]
 *   F  = P_ * H_'
 *   Q  = H_ * P_ * H_' + R
 *   K  = F * Q^{-1}          (via the Cholesky factor of Q, or LU if it has none)
 *   x_ = x_ + K * v
 *   P_ = (I - K * H_) * P_
 *   Write back: x[ix] = x_, P[ix,ix] = P_
 *   Symmetrize P.
 *
 * @param x  State vector (n x 1), modified in-place
 * @param P  Covariance matrix (n x n), modified in-place
 * @param H  Design/observation matrix (m x n), H maps states to measurements
 * @param v  Innovation vector (m x 1), measurement minus predicted
 * @param R  Measurement noise covariance (m x m)
 * @param force_active Optional n-element active-state override mask
 * @return 0 on success, non-zero on failure (singular Q)
 *
 * Note: RTKLIB's filter() takes H transposed (n x m, column-major).
 * This function takes H in standard form (m x n): z = H * x.
 */
inline int kalmanFilter(VectorXd& x, MatrixXd& P,
                        const MatrixXd& H, const VectorXd& v,
                        const MatrixXd& R,
                        const std::vector<bool>& force_active = {},
                        VectorXd* weighted_innovation = nullptr,
                        VectorXd* hph_diagonal = nullptr) {
    const int n = static_cast<int>(x.size());
    const int m = static_cast<int>(v.size());

    if (!force_active.empty() && static_cast<int>(force_active.size()) != n) return -2;

    // Collect active state indices. The optional mask supports states whose
    // valid nominal value is exactly zero.
    std::vector<int> ix;
    ix.reserve(n);
    for (int i = 0; i < n; ++i) {
        const bool explicitly_active = !force_active.empty() && force_active[i];
        if ((x(i) != 0.0 || explicitly_active) && P(i, i) > 0.0) {
            ix.push_back(i);
        }
    }
    const int k = static_cast<int>(ix.size());
    if (k == 0) return -1;

    // Extract active sub-vectors/matrices
    VectorXd x_(k);
    MatrixXd P_(k, k);
    MatrixXd H_(m, k);

    for (int i = 0; i < k; ++i) {
        x_(i) = x(ix[i]);
        for (int j = 0; j < k; ++j) {
            P_(i, j) = P(ix[i], ix[j]);
        }
        for (int j = 0; j < m; ++j) {
            H_(j, i) = H(j, ix[i]);
        }
    }

    // F = P_ * H_'  (k x m)
    const SparseDesign design(H_);
    MatrixXd F = design.timesTranspose(P_);

    // Q = H_ * P_ * H_' + R = H_ * F + R  (m x m)
    MatrixXd Q = design.times(F) + R;
    if (hph_diagonal != nullptr) {
        *hph_diagonal = Q.diagonal() - R.diagonal();
    }

    VectorXd xp;
    MatrixXd Pp;
    // Q = L * L' and Y = L^{-1} * F' give K * v = Y' * L^{-1} * v and
    // (I - K * H_) * P_ = P_ - Y' * Y.
    const Eigen::LLT<MatrixXd> llt(Q);
    if (llt.info() == Eigen::Success) {
        const MatrixXd Y = llt.matrixL().solve(F.transpose());  // (m x k)
        if (!Y.allFinite()) return -1;
        VectorXd whitened = llt.matrixL().solve(v);
        xp = x_ + Y.transpose() * whitened;
        if (weighted_innovation != nullptr) {
            *weighted_innovation = llt.matrixU().solve(whitened);
            if (!weighted_innovation->allFinite()) return -1;
        }
        Pp = P_;
        Pp.selfadjointView<Eigen::Lower>().rankUpdate(Y.transpose(), -1.0);
        Pp.triangularView<Eigen::StrictlyUpper>() = Pp.transpose();
    } else {
        // Q is not numerically positive definite. LU needs only that it is
        // invertible: Q * K' = F' because Q is symmetric.
        const Eigen::PartialPivLU<MatrixXd> lu(Q);
        const MatrixXd Kt = lu.solve(F.transpose());  // (m x k)
        if (!Kt.allFinite()) return -1;
        if (weighted_innovation != nullptr) {
            *weighted_innovation = lu.solve(v);
            if (!weighted_innovation->allFinite()) return -1;
        }
        const MatrixXd K = Kt.transpose();  // (k x m)
        xp = x_ + K * v;
        const MatrixXd IKH = MatrixXd::Identity(k, k) - design.leftTimes(K);
        Pp = IKH * P_;
        // Only the active block changed. Symmetrize that block before write-back
        // instead of re-symmetrizing the full covariance matrix every update.
        Pp = ((Pp + Pp.transpose()) * 0.5).eval();
    }

    // Write back to full state
    for (int i = 0; i < k; ++i) {
        x(ix[i]) = xp(i);
        for (int j = 0; j < k; ++j) {
            P(ix[i], ix[j]) = Pp(i, j);
        }
    }

    return 0;
}

} // namespace libgnss
