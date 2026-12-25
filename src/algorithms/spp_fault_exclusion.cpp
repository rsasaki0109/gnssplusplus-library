// Joint exclusion of several faulty pseudoranges (see spp_utils::findFaultyRows).

#include <libgnss++/algorithms/spp.hpp>

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace libgnss {
namespace spp_utils {
namespace {

/// Normal equations of the rows that are still in, corrected for an unknown
/// position and one unknown clock per group.
struct Subset {
    MatrixXd normal;
    VectorXd rhs;
    double weighted_square_sum = 0.0;
    std::vector<int> group_counts;
    std::vector<int> excluded;  // ascending
    int dof = 0;
    double cost = 0.0;  ///< to compare with the chi-square limit
    double rank = 0.0;  ///< to choose between sets of the same size
};

/// Upper quantile of the chi-square distribution (Wilson-Hilferty).
double chiSquareLimit(int dof, double sigma) {
    const double k = 2.0 / (9.0 * dof);
    const double root = 1.0 - k + sigma * std::sqrt(k);
    return dof * root * root * root;
}

}  // namespace

std::vector<int> findFaultyRows(const std::vector<FaultTestRow>& rows, const FaultSearch& search) {
    const int count = static_cast<int>(rows.size());
    std::map<GNSSSystem, int> group_index;
    for (const auto& row : rows) {
        if (!row.los.allFinite() || !std::isfinite(row.residual_m) || !(row.variance_m2 > 0.0)) {
            return {};
        }
        group_index.emplace(row.clock_group, static_cast<int>(group_index.size()));
    }
    const int unknowns = 3 + static_cast<int>(group_index.size());

    MatrixXd design = MatrixXd::Zero(count, unknowns);
    VectorXd weights(count);
    Subset all;
    all.normal = MatrixXd::Zero(unknowns, unknowns);
    all.rhs = VectorXd::Zero(unknowns);
    all.group_counts.assign(group_index.size(), 0);
    std::vector<int> group_of(rows.size());
    for (int i = 0; i < count; ++i) {
        const FaultTestRow& row = rows[static_cast<std::size_t>(i)];
        const int group = group_index.at(row.clock_group);
        group_of[static_cast<std::size_t>(i)] = group;
        ++all.group_counts[static_cast<std::size_t>(group)];
        design.block<1, 3>(i, 0) = -row.los.transpose();
        design(i, 3 + group) = 1.0;
        weights(i) = 1.0 / row.variance_m2;
        all.normal.noalias() += weights(i) * design.row(i).transpose() * design.row(i);
        all.rhs.noalias() += weights(i) * row.residual_m * design.row(i).transpose();
        all.weighted_square_sum += weights(i) * row.residual_m * row.residual_m;
    }

    const double best_weight = count > 0 ? weights.maxCoeff() : 1.0;

    // Solves for the subset; false if it leaves no redundancy or no geometry.
    const auto evaluate = [&](Subset& subset) {
        MatrixXd normal = subset.normal;
        int estimated = 3;
        for (std::size_t g = 0; g < subset.group_counts.size(); ++g) {
            const int column = 3 + static_cast<int>(g);
            if (subset.group_counts[g] > 0) {
                ++estimated;
            } else {
                normal.row(column).setZero();
                normal.col(column).setZero();
                normal(column, column) = 1.0;
                subset.rhs(column) = 0.0;
            }
        }
        subset.dof = count - static_cast<int>(subset.excluded.size()) - estimated;
        if (subset.dof < search.min_redundancy) {
            return false;
        }
        const Eigen::LLT<MatrixXd> solver(normal);
        if (solver.info() != Eigen::Success || solver.rcond() < 1e-7) {
            return false;
        }
        const VectorXd x = solver.solve(subset.rhs);
        subset.cost = std::max(0.0, subset.weighted_square_sum - x.dot(subset.rhs));
        double strong = 0.0;
        for (int i : subset.excluded) {
            const double residual =
                rows[static_cast<std::size_t>(i)].residual_m - design.row(i).dot(x);
            if (residual < 0.0) {
                subset.cost += search.short_range_penalty * residual * residual * weights(i);
            }
            strong += weights(i) / best_weight;
        }
        subset.rank = (subset.cost + search.strong_signal_penalty * strong) /
                      chiSquareLimit(subset.dof, search.test_sigma);
        return true;
    };
    const auto passes = [&](const Subset& subset) {
        return subset.cost <= chiSquareLimit(subset.dof, search.test_sigma);
    };

    if (!evaluate(all) || passes(all)) {
        return {};
    }
    std::vector<Subset> beam{all};
    for (int excluded = 1; excluded <= search.max_exclusions; ++excluded) {
        std::vector<Subset> next;
        std::set<std::vector<int>> seen;
        for (const Subset& parent : beam) {
            for (int i = 0; i < count; ++i) {
                std::vector<int> set = parent.excluded;
                const auto at = std::lower_bound(set.begin(), set.end(), i);
                if (at != set.end() && *at == i) {
                    continue;
                }
                set.insert(at, i);
                if (!seen.insert(set).second) {
                    continue;
                }
                Subset subset = parent;
                subset.excluded = std::move(set);
                const double residual = rows[static_cast<std::size_t>(i)].residual_m;
                subset.normal.noalias() -=
                    weights(i) * design.row(i).transpose() * design.row(i);
                subset.rhs.noalias() -= weights(i) * residual * design.row(i).transpose();
                subset.weighted_square_sum -= weights(i) * residual * residual;
                --subset.group_counts[static_cast<std::size_t>(
                    group_of[static_cast<std::size_t>(i)])];
                if (evaluate(subset)) {
                    next.push_back(std::move(subset));
                }
            }
        }
        if (next.empty()) {
            return {};
        }
        // Relative to each one's own limit: the redundancy differs when an
        // exclusion removes a whole group.
        std::sort(next.begin(), next.end(),
                  [](const Subset& a, const Subset& b) { return a.rank < b.rank; });
        const auto found = std::find_if(next.begin(), next.end(), passes);
        if (found != next.end()) {
            return found->excluded;
        }
        if (static_cast<int>(next.size()) > search.beam_width) {
            next.resize(static_cast<std::size_t>(search.beam_width));
        }
        beam = std::move(next);
    }
    return {};
}

}  // namespace spp_utils
}  // namespace libgnss
