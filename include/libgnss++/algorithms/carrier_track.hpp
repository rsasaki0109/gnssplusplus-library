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

/// Change to FLOAT each FIX farther than `limit_m` + `drift_mps` * age from the
/// last accepted FIX carried forward by `steps` (age: time since that FIX).
/// Both inputs are in time order. The track ends at the first step that is not
/// ok; the next FIX is then accepted and starts a new one, so neither a wrong
/// FIX after such a break nor a wrong first FIX is caught. The position of a
/// demoted epoch stays, and its covariance grows by the squared distance.
/// Returns the number of demoted epochs.
int demoteFixesOffCarrierTrack(std::vector<PositionSolution>& solutions,
                               const std::vector<CarrierDisplacement::Step>& steps,
                               double limit_m, double drift_mps);

}  // namespace libgnss
