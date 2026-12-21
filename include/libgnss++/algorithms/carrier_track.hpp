#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/solution.hpp>
#include <libgnss++/core/types.hpp>

#include <map>
#include <utility>
#include <vector>

namespace libgnss {

/// Rover displacement between consecutive epochs from the time-differenced
/// carrier phase alone: no base station, no code and no integer ambiguity, so
/// it is a motion reference independent of the RTK float and its integers.
///
/// - Rows: every carrier signal (all frequencies) seen on both epochs without
///   loss of lock, above 10 deg.
/// - Solution: displacement and one clock change, by a truncated-quadratic
///   consensus over minimal samples (3 cm) followed by least squares on the
///   inliers; at least 5 inlier satellites. The sampling is deterministic.
class CarrierDisplacement {
public:
    struct Step {
        GNSSTime time;  ///< epoch the displacement leads to
        bool ok = false;
        Vector3d ecef = Vector3d::Zero();  ///< from the previous update's epoch
        int satellites = 0;                ///< inlier satellites
    };

    explicit CarrierDisplacement(double max_gap_s = 1.01) : max_gap_s_(max_gap_s) {}

    /// Displacement from the previous call's epoch to `obs`; records `obs` for
    /// the next call either way. `approximate_ecef` only needs to be within
    /// tens of metres.
    Step update(const ObservationData& obs, const NavigationData& nav,
                const Vector3d& approximate_ecef);

private:
    double max_gap_s_;
    bool has_phases_ = false;
    GNSSTime phase_time_;
    std::map<std::pair<SatelliteId, SignalType>, double> phases_m_;
};

/// Changes to FLOAT a FIX farther than `limit_m` + `drift_mps` * age from the
/// last accepted FIX carried forward by CarrierDisplacement steps (age: time
/// since that FIX). Causal: the verdict uses only the steps and solutions
/// passed so far.
///
/// The track ends at the first step that is not ok; the next FIX is then
/// accepted and starts a new one, so neither a wrong FIX after such a break nor
/// a wrong first FIX is caught. Pass only solutions that are really reported: a
/// FIX another guard removes must not anchor the track.
class CarrierTrackCheck {
public:
    explicit CarrierTrackCheck(double limit_m, double drift_mps = 0.03)
        : limit_m_(limit_m), drift_mps_(drift_mps) {}

    /// Move the track by the next step (every rover epoch, in time order).
    void advance(const CarrierDisplacement::Step& step);

    /// Check the solution of the last step's epoch. A FIX on the track (or
    /// without one) re-anchors it. A FIX off it becomes FLOAT: the position
    /// stays, the covariance grows by the squared distance. True if demoted.
    bool demote(PositionSolution& solution);

private:
    double limit_m_;
    double drift_mps_;
    bool has_track_ = false;
    Vector3d track_ = Vector3d::Zero();
    GNSSTime anchor_time_;
    bool has_step_ = false;
    GNSSTime step_time_;
};

/// CarrierTrackCheck over a finished time-ordered output. Returns the number of
/// demoted epochs.
int demoteFixesOffCarrierTrack(std::vector<PositionSolution>& solutions,
                               const std::vector<CarrierDisplacement::Step>& steps,
                               double limit_m, double drift_mps);

}  // namespace libgnss
