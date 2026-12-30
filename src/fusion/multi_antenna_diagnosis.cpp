#include <libgnss++/fusion/multi_antenna_diagnosis.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace libgnss {
namespace attitude {

namespace {

constexpr std::size_t kWindow = 12;
constexpr double kFits = 0.8;      // share of the epochs
constexpr double kDoesNot = 0.4;
constexpr double kBetter = 20.0;   // of chi square, for another order to beat the given one
constexpr double kDropped = 25.0;  // what a satellite left out counts
constexpr std::ptrdiff_t kPutRight = 3;  // epochs in a row that fit: what was wrong before is history
constexpr int kNeededSatellites = 5;

double misfit(const MultiAntennaFix& fix, Eigen::Index satellites) {
    return fix.fixed ? fix.chi2 + kDropped * static_cast<double>(satellites - fix.satellites)
                     : std::numeric_limits<double>::infinity();
}

}  // namespace

MultiAntennaDiagnosis::MultiAntennaDiagnosis(const Eigen::Matrix3Xd& antennas_body, const MultiAntennaConfig& config)
    : antennas_body_(antennas_body), config_(config) {
    const std::size_t n = static_cast<std::size_t>(antennas_body.cols());
    std::vector<std::size_t> order(n);
    std::iota(order.begin(), order.end(), std::size_t{0});
    trials_.push_back({order, -1, 0});
    if (n < 3) {
        return;
    }
    if (n <= 4) {
        while (std::next_permutation(order.begin(), order.end())) {
            std::size_t moved = 0;
            for (std::size_t i = 0; i < n; ++i) {
                moved += order[i] != i ? 1 : 0;
            }
            trials_.push_back({order, -1, moved});
        }
    } else {  // two swapped only, all orders would be too many
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = i + 1; j < n; ++j) {
                std::vector<std::size_t> swapped = trials_.front().places;
                std::swap(swapped[i], swapped[j]);
                trials_.push_back({swapped, -1, 2});
            }
        }
    }
    for (std::size_t i = 0; n >= 4 && i < n; ++i) {
        trials_.push_back({trials_.front().places, static_cast<int>(i), 0});
    }
}

bool MultiAntennaDiagnosis::add(const MultiAntennaEpoch& epoch) {
    if (antennas_body_.cols() < 3 || epoch.carrier_m.rows() != antennas_body_.cols()) {
        return false;
    }
    for (Eigen::Index i = 0; i < epoch.carrier_m.rows(); ++i) {
        if ((epoch.carrier_m.row(i).array().isFinite()).count() < kNeededSatellites) {
            return false;
        }
    }
    // The first: the given places fit and no other order does better. The others: they fit, and the orders better.
    std::vector<bool> votes;
    double given = 0.0;
    bool beaten = false;
    for (const Trial& trial : trials_) {
        Eigen::Matrix3Xd places(3, antennas_body_.cols());
        for (Eigen::Index i = 0; i < places.cols(); ++i) {
            places.col(i) = antennas_body_.col(static_cast<Eigen::Index>(trial.places[static_cast<std::size_t>(i)]));
        }
        if (trial.without < 0) {
            const double cost = misfit(solveMultiAntennaAttitude(epoch, places, {}, config_), epoch.carrier_m.cols());
            if (votes.empty()) {
                given = cost;
                votes.push_back(std::isfinite(cost));
            } else {
                votes.push_back(std::isfinite(cost) && cost + kBetter < given);
                beaten = beaten || votes.back();
            }
            continue;
        }
        MultiAntennaEpoch rest = epoch;
        rest.carrier_m.row(trial.without).setConstant(std::numeric_limits<double>::quiet_NaN());
        votes.push_back(solveMultiAntennaAttitude(rest, places, {}, config_).fixed);
    }
    votes.front() = votes.front() && !beaten;
    votes_.push_back(std::move(votes));
    if (votes_.size() > kWindow) {
        votes_.pop_front();
    }
    if (static_cast<std::ptrdiff_t>(votes_.size()) > kPutRight && share(0) < kFits &&
        std::all_of(votes_.end() - kPutRight, votes_.end(), [](const auto& v) { return v.front(); })) {
        votes_.erase(votes_.begin(), votes_.end() - kPutRight);
    }
    return true;
}

double MultiAntennaDiagnosis::share(std::size_t trial) const {
    const auto count = std::count_if(votes_.begin(), votes_.end(), [&](const auto& votes) { return votes[trial]; });
    return static_cast<double>(count) / static_cast<double>(votes_.size());
}

bool MultiAntennaDiagnosis::settled() const { return votes_.size() == kWindow && share(0) >= kFits; }

MultiAntennaDiagnosis::Result MultiAntennaDiagnosis::result() const {
    Result out;
    if (votes_.size() < kEnough) {
        return out;
    }
    if (share(0) > kDoesNot) {
        return out;
    }
    std::size_t fewest = std::numeric_limits<std::size_t>::max();
    double best = 0.0;
    for (std::size_t k = 1; k < trials_.size(); ++k) {
        const Trial& trial = trials_[k];
        const double fits = share(k);
        if (fits < kFits) {
            continue;
        }
        if (trial.without >= 0) {
            if (fits > best) {
                best = fits;
                out.without = trial.without;
            }
            continue;
        }
        if (trial.moved < fewest) {
            fewest = trial.moved;
            out.orders.clear();
        }
        if (trial.moved == fewest) {
            out.orders.push_back(trial.places);
        }
    }
    if (!out.orders.empty()) {
        out.without = -1;
    }
    return out;
}

}  // namespace attitude
}  // namespace libgnss
