#include <libgnss++/algorithms/rtk.hpp>
#include <libgnss++/algorithms/rtk_ar_evaluation.hpp>
#include <libgnss++/algorithms/rtk_ar_selection.hpp>
#include <libgnss++/algorithms/lambda.hpp>
#include <libgnss++/algorithms/rtk_cp_pr_gate.hpp>
#include <libgnss++/algorithms/rtk_ddpr_anchor.hpp>
#include <libgnss++/algorithms/rtk_measurement.hpp>
#include <libgnss++/algorithms/rtk_selection.hpp>
#include <libgnss++/algorithms/rtk_ins_time_update.hpp>
#include <libgnss++/algorithms/rtk_tdcp_diagnostics.hpp>
#include <libgnss++/algorithms/rtk_update.hpp>
#include <libgnss++/algorithms/spp_velocity.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/signal_policy.hpp>
#include <libgnss++/core/signals.hpp>
#include <libgnss++/models/troposphere.hpp>
#include <iostream>
#include <iterator>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

#include "rtk_internal.hpp"

namespace libgnss {

using namespace rtk_internal;

double RTKProcessor::varerr(double elevation, bool is_phase, double snr_dbhz) const {
    double sin_el = std::sin(elevation);
    if (sin_el < 0.1) sin_el = 0.1;
    double a = is_phase ? rtk_config_.carrier_phase_sigma : rtk_config_.pseudorange_sigma;
    double b = is_phase ? rtk_config_.carrier_phase_sigma : rtk_config_.pseudorange_sigma;
    double variance = 2.0 * (a * a + b * b / (sin_el * sin_el));
    const double snr_min_baseline = rtk_config_.snr_min_baseline_m;
    const bool baseline_passes_snr_floor =
        !std::isfinite(snr_min_baseline) ||
        snr_min_baseline <= 0.0 ||
        (filter_state_.state.size() >= BASE_STATES &&
         std::isfinite(filter_state_.state.head<3>().norm()) &&
         filter_state_.state.head<3>().norm() >= snr_min_baseline);
    if (rtk_config_.enable_snr_weighting &&
        baseline_passes_snr_floor &&
        std::isfinite(snr_dbhz) &&
        snr_dbhz > 0.0 &&
        rtk_config_.snr_reference_dbhz > 0.0 &&
        rtk_config_.snr_max_variance_scale >= 1.0) {
        double snr_reference_dbhz = rtk_config_.snr_reference_dbhz;
        if (rtk_config_.snr_elevation_aware) {
            snr_reference_dbhz = std::min(
                snr_reference_dbhz,
                rtk_config_.snr_elevation_floor_dbhz +
                    rtk_config_.snr_elevation_gain_dbhz * sin_el);
        }
        const double snr_deficit_db = std::max(0.0, snr_reference_dbhz - snr_dbhz);
        const double variance_scale =
            std::clamp(std::pow(10.0, snr_deficit_db / 10.0),
                       1.0,
                       rtk_config_.snr_max_variance_scale);
        if (!(rtk_config_.snr_inflate_code_only && is_phase)) {
            variance *= variance_scale;
        }
    }
    return variance;
}

// ============================================================
// State layout: slots for the tracked satellites only
// ============================================================
int RTKProcessor::StateLayout::position(int slot) const {
    if (!compact) return slot;
    const auto it = std::lower_bound(slots.begin(), slots.end(), slot);
    return it != slots.end() && *it == slot ? static_cast<int>(it - slots.begin()) : -1;
}

int RTKProcessor::layoutPosition(const SatelliteId& sat) const {
    const int position = state_layout_.position(satelliteSlot(sat));
    if (position < 0) {
        throw std::logic_error("RTK state has no slot for " + sat.toString());
    }
    return position;
}

std::vector<int> RTKProcessor::observedSlots(const ObservationData& rover_obs) const {
    // collectSatelliteData() can only return satellites that pass these tests.
    std::vector<int> slots;
    slots.reserve(rover_obs.observations.size());
    for (const auto& obs : rover_obs.observations) {
        if (!isEnabledRTKSystem(rtk_config_, obs.satellite.system) ||
            !isUsableRTKSatellite(obs.satellite)) {
            continue;
        }
        slots.push_back(satelliteSlot(obs.satellite));
    }
    std::sort(slots.begin(), slots.end());
    slots.erase(std::unique(slots.begin(), slots.end()), slots.end());
    return slots;
}

void RTKProcessor::initializeStateLayout(const ObservationData& rover_obs) {
    const std::vector<int> observed = observedSlots(rover_obs);
    std::set<int> kept(observed.begin(), observed.end());
    keepHeldPairSlots(kept);
    state_layout_.slots.assign(kept.begin(), kept.end());
    state_layout_.compact = true;
    reindexHeldPairs();
}

void RTKProcessor::keepHeldPairSlots(std::set<int>& slots) const {
    for (const auto& pair : last_dd_pairs_) {
        slots.insert(satelliteSlot(pair.ref_sat));
        slots.insert(satelliteSlot(pair.sat));
    }
}

void RTKProcessor::reindexHeldPairs() {
    for (auto& pair : last_dd_pairs_) {
        pair.ref_idx = IB(pair.ref_sat, pair.freq);
        pair.sat_idx = IB(pair.sat, pair.freq);
    }
}

void RTKProcessor::updateStateLayout(const ObservationData& rover_obs) {
    const std::vector<int> observed = observedSlots(rover_obs);
    if (state_layout_.compact &&
        std::includes(state_layout_.slots.begin(), state_layout_.slots.end(),
                      observed.begin(), observed.end())) {
        return;
    }

    const int old_satellites = state_layout_.satellites();
    const int old_velocity_index = velocityStateIndex();
    const int old_size = static_cast<int>(filter_state_.state.size());
    const int velocity_states = old_size - old_velocity_index;
    if (velocity_states < 0) return;

    // Keep the observed satellites and every one something still refers to.
    std::set<int> kept(observed.begin(), observed.end());
    for (const auto* indices : {&filter_state_.iono_indices, &filter_state_.n1_indices,
                                &filter_state_.n2_indices, &filter_state_.n5_indices}) {
        for (const auto& entry : *indices) kept.insert(satelliteSlot(entry.first));
    }
    keepHeldPairSlots(kept);
    for (int position = 0; position < old_satellites; ++position) {
        for (int block = 0; block < 1 + FREQ_SLOTS; ++block) {
            const int index = REAL_STATES + block * old_satellites + position;
            if (filter_state_.state(index) != 0.0 ||
                filter_state_.covariance(index, index) != 0.0) {
                kept.insert(state_layout_.compact ? state_layout_.slots[position] : position);
                break;
            }
        }
    }

    StateLayout layout;
    layout.compact = true;
    layout.slots.assign(kept.begin(), kept.end());
    const int satellites = layout.satellites();
    const int velocity_index = REAL_STATES + (1 + FREQ_SLOTS) * satellites;
    const int size = velocity_index + velocity_states;

    // moved[old index] = new index, -1 for a dropped slot.
    std::vector<int> moved(static_cast<size_t>(old_size), -1);
    for (int i = 0; i < REAL_STATES; ++i) moved[i] = i;
    for (int position = 0; position < old_satellites; ++position) {
        const int target =
            layout.position(state_layout_.compact ? state_layout_.slots[position] : position);
        if (target < 0) continue;
        for (int block = 0; block < 1 + FREQ_SLOTS; ++block) {
            moved[REAL_STATES + block * old_satellites + position] =
                REAL_STATES + block * satellites + target;
        }
    }
    for (int i = 0; i < velocity_states; ++i) {
        moved[old_velocity_index + i] = velocity_index + i;
    }

    VectorXd state = VectorXd::Zero(size);
    MatrixXd covariance = MatrixXd::Zero(size, size);
    for (int col = 0; col < old_size; ++col) {
        if (moved[col] < 0) continue;
        state(moved[col]) = filter_state_.state(col);
        for (int row = 0; row < old_size; ++row) {
            if (moved[row] >= 0) {
                covariance(moved[row], moved[col]) = filter_state_.covariance(row, col);
            }
        }
    }
    filter_state_.state = std::move(state);
    filter_state_.covariance = std::move(covariance);
    state_layout_ = std::move(layout);
    for (auto& [sat, index] : filter_state_.iono_indices) index = II(sat);
    for (auto& [sat, index] : filter_state_.n1_indices) index = IB(sat, 0);
    for (auto& [sat, index] : filter_state_.n2_indices) index = IB(sat, 1);
    for (auto& [sat, index] : filter_state_.n5_indices) index = IB(sat, 2);
    reindexHeldPairs();
}

// ============================================================
// State vector management (SD ambiguities)
// ============================================================
int RTKProcessor::getOrCreateN1Index(const SatelliteId& sat, double initial_value) {
    int idx = IB(sat, 0);
    if (filter_state_.state(idx) != 0.0) {
        filter_state_.n1_indices[sat] = idx;
        return idx;
    }
    filter_state_.n1_indices[sat] = idx;
    filter_state_.state(idx) = initial_value;
    for (int j = 0; j < filter_state_.state.size(); ++j) {
        filter_state_.covariance(idx, j) = 0.0;
        filter_state_.covariance(j, idx) = 0.0;
    }
    filter_state_.covariance(idx, idx) = 900.0;
    return idx;
}

int RTKProcessor::getOrCreateN2Index(const SatelliteId& sat, double initial_value) {
    int idx = IB(sat, 1);
    if (filter_state_.state(idx) != 0.0) {
        filter_state_.n2_indices[sat] = idx;
        return idx;
    }
    filter_state_.n2_indices[sat] = idx;
    filter_state_.state(idx) = initial_value;
    for (int j = 0; j < filter_state_.state.size(); ++j) {
        filter_state_.covariance(idx, j) = 0.0;
        filter_state_.covariance(j, idx) = 0.0;
    }
    filter_state_.covariance(idx, idx) = 900.0;
    return idx;
}

// Phase 18 Step 4: parallel to N1/N2 index creators.
// IB(sat, 2) maps into the L5 slot of the state vector (FREQ_SLOTS=3 reserved by Step 2).
int RTKProcessor::getOrCreateN5Index(const SatelliteId& sat, double initial_value) {
    int idx = IB(sat, 2);
    if (filter_state_.state(idx) != 0.0) {
        filter_state_.n5_indices[sat] = idx;
        return idx;
    }
    filter_state_.n5_indices[sat] = idx;
    filter_state_.state(idx) = initial_value;
    for (int j = 0; j < filter_state_.state.size(); ++j) {
        filter_state_.covariance(idx, j) = 0.0;
        filter_state_.covariance(j, idx) = 0.0;
    }
    filter_state_.covariance(idx, idx) = 900.0;
    return idx;
}

int RTKProcessor::getOrCreateIonoIndex(const SatelliteId& sat, double initial_value) {
    int idx = II(sat);
    if (filter_state_.covariance(idx, idx) > 0.0) {
        filter_state_.iono_indices[sat] = idx;
        return idx;
    }
    filter_state_.iono_indices[sat] = idx;
    // Keep the state active in the sparse Kalman path even if the initial iono estimate is near zero.
    filter_state_.state(idx) = std::abs(initial_value) > 1e-6 ? initial_value : 1e-3;
    for (int j = 0; j < filter_state_.state.size(); ++j) {
        filter_state_.covariance(idx, j) = 0.0;
        filter_state_.covariance(j, idx) = 0.0;
    }
    filter_state_.covariance(idx, idx) = 100.0;
    return idx;
}

void RTKProcessor::removeSatelliteFromState(const SatelliteId& sat) {
    auto it0 = filter_state_.iono_indices.find(sat);
    if (it0 != filter_state_.iono_indices.end()) {
        int idx = it0->second;
        filter_state_.state(idx) = 0.0;
        for (int j = 0; j < filter_state_.state.size(); ++j) {
            filter_state_.covariance(idx, j) = 0.0;
            filter_state_.covariance(j, idx) = 0.0;
        }
        filter_state_.iono_indices.erase(it0);
    }
    auto it1 = filter_state_.n1_indices.find(sat);
    if (it1 != filter_state_.n1_indices.end()) {
        int idx = it1->second;
        filter_state_.state(idx) = 0.0;
        for (int j = 0; j < filter_state_.state.size(); ++j) {
            filter_state_.covariance(idx, j) = 0.0;
            filter_state_.covariance(j, idx) = 0.0;
        }
        filter_state_.n1_indices.erase(it1);
    }
    auto it2 = filter_state_.n2_indices.find(sat);
    if (it2 != filter_state_.n2_indices.end()) {
        int idx = it2->second;
        filter_state_.state(idx) = 0.0;
        for (int j = 0; j < filter_state_.state.size(); ++j) {
            filter_state_.covariance(idx, j) = 0.0;
            filter_state_.covariance(j, idx) = 0.0;
        }
        filter_state_.n2_indices.erase(it2);
    }
    // Phase 18 Step 2: erase L5 ambiguity slot if present (no-op until Step 3+ populates n5_indices).
    auto it5 = filter_state_.n5_indices.find(sat);
    if (it5 != filter_state_.n5_indices.end()) {
        int idx = it5->second;
        filter_state_.state(idx) = 0.0;
        for (int j = 0; j < filter_state_.state.size(); ++j) {
            filter_state_.covariance(idx, j) = 0.0;
            filter_state_.covariance(j, idx) = 0.0;
        }
        filter_state_.n5_indices.erase(it5);
    }
}

// ============================================================
// Satellite data collection
// ============================================================

}  // namespace libgnss
