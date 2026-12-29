// Ambiguity resolution without the satellites that keep the set from resolving
// (RTKConfig::max_left_out_satellites_for_ar).

#include <libgnss++/algorithms/rtk.hpp>
#include <libgnss++/algorithms/rtk_ar_evaluation.hpp>
#include <libgnss++/algorithms/rtk_ar_selection.hpp>
#include <libgnss++/algorithms/rtk_measurement.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "rtk_internal.hpp"

namespace libgnss {

using namespace rtk_internal;

bool RTKProcessor::resolveWithoutBiasedSatellites(std::vector<DDPair> dd_pairs) {
    if (!debug_telemetry_.full_lambda_solved || dd_pairs.empty()) {
        return false;
    }
    dd_pairs.erase(std::remove_if(dd_pairs.begin(), dd_pairs.end(),
                                  [&](const DDPair& pair) {
                                      return !isAmbiguityResolutionSystem(
                                          rtk_config_, pair.ref_sat.system);
                                  }),
                   dd_pairs.end());
    const int na = usesGlonassAutocal(rtk_config_) ? REAL_STATES : BASE_STATES;
    // The sizes validateFixedSolution() accepts: fewer than enough_pairs only
    // as a low-count rescue, above its own ratio.
    const bool rescue = rtk_config_.low_count_rescue_ratio_threshold > 0.0 &&
                        rtk_config_.low_count_rescue_min_fixed_ambiguities > 0;
    const int enough_pairs = std::max(4, rtk_config_.low_ratio_min_fixed_ambiguities);
    const int min_pairs =
        rescue ? std::clamp(rtk_config_.low_count_rescue_min_fixed_ambiguities, 4, enough_pairs)
               : enough_pairs;
    // Solutions of one ambiguity set closer than this are the same position.
    constexpr double kSamePositionM = 0.05;

    struct Candidate {
        std::vector<DDPair> pairs;
        double ratio = 0.0;
        double threshold = 0.0;
        Vector3d baseline = Vector3d::Zero();
        bool passes() const { return ratio >= threshold; }
    };

    // The pairs without one satellite. A group that loses its reference takes
    // its first remaining satellite as the new one.
    const auto without = [](const std::vector<DDPair>& pairs, const SatelliteId& out) {
        std::vector<DDPair> kept;
        kept.reserve(pairs.size());
        std::map<std::pair<GNSSSystem, int>, DDPair> new_reference;
        for (const DDPair& pair : pairs) {
            if (pair.sat == out) {
                continue;
            }
            if (!(pair.ref_sat == out)) {
                kept.push_back(pair);
                continue;
            }
            const auto [it, first] =
                new_reference.emplace(std::make_pair(pair.ref_sat.system, pair.freq), pair);
            if (!first) {
                DDPair moved = pair;
                moved.ref_sat = it->second.sat;
                moved.ref_idx = it->second.sat_idx;
                kept.push_back(moved);
            }
        }
        return kept;
    };

    const auto solve = [&](std::vector<DDPair> pairs, Candidate& candidate) {
        if (static_cast<int>(pairs.size()) < min_pairs) {
            return false;
        }
        std::vector<rtk_measurement::AmbiguityDifference> differences;
        std::set<SatelliteId> satellites;
        for (const DDPair& pair : pairs) {
            differences.push_back({pair.ref_idx, pair.sat_idx});
            satellites.insert(pair.ref_sat);
            satellites.insert(pair.sat);
        }
        const auto transform = rtk_measurement::buildAmbiguityTransform(
            filter_state_.state, filter_state_.covariance, na, differences);
        VectorXd fixed;
        VectorXd head;
        if (!lambdaMethod(transform.dd_float, transform.ambiguity_covariance, fixed,
                          candidate.ratio) ||
            !rtk_ar_evaluation::solveFixedHeadState(
                transform.head_state, transform.head_ambiguity_covariance,
                transform.ambiguity_covariance, transform.dd_float, fixed, head)) {
            return false;
        }
        const int count = static_cast<int>(satellites.size());
        candidate.threshold =
            (rtk_config_.enable_satellite_count_ratio_threshold
                 ? satelliteCountRatioThreshold(count)
                 : rtk_config_.ambiguity_ratio_threshold) +
            (rtk_config_.enable_ar_filter ? std::max(0.0, rtk_config_.ar_filter_margin) : 0.0);
        if (static_cast<int>(pairs.size()) < enough_pairs) {
            candidate.threshold =
                std::max(candidate.threshold, rtk_config_.low_count_rescue_ratio_threshold);
        }
        candidate.baseline = head.head<3>();
        candidate.pairs = std::move(pairs);
        return true;
    };

    for (int left_out = 0; left_out < rtk_config_.max_left_out_satellites_for_ar; ++left_out) {
        std::set<SatelliteId> satellites;
        for (const DDPair& pair : dd_pairs) {
            satellites.insert(pair.ref_sat);
            satellites.insert(pair.sat);
        }
        std::vector<Candidate> candidates;
        for (const SatelliteId& satellite : satellites) {
            Candidate candidate;
            if (solve(without(dd_pairs, satellite), candidate)) {
                candidates.push_back(std::move(candidate));
            }
        }
        if (candidates.empty()) {
            return false;
        }
        const auto best = std::max_element(
            candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.ratio < b.ratio; });
        if (best->passes()) {
            // Two passing sets with different positions: no telling which.
            for (const Candidate& other : candidates) {
                if (other.passes() &&
                    (other.baseline - best->baseline).norm() > kSamePositionM) {
                    debug_telemetry_.reject_reason = "left_out_satellites_disagree";
                    return false;
                }
            }
            constexpr double kMaxGapS = 1.5;
            const Vector3d correction = best->baseline - filter_state_.state.head<3>();
            if ((correction - left_out_correction_).norm() > kSamePositionM ||
                std::abs(current_epoch_time_ - left_out_last_) > kMaxGapS) {
                left_out_since_ = current_epoch_time_;
            }
            left_out_correction_ = correction;
            left_out_last_ = current_epoch_time_;
            if (std::abs(current_epoch_time_ - left_out_since_) <
                rtk_config_.left_out_satellites_confirm_s - 1e-3) {
                debug_telemetry_.reject_reason = "left_out_satellites_unconfirmed";
                return false;
            }
            debug_telemetry_.reject_reason.clear();
            debug_telemetry_.ar_skip_reason = ARSkipReason::NONE;
            return resolveAmbiguities(best->pairs);
        }
        dd_pairs = best->pairs;
    }
    return false;
}

}  // namespace libgnss
