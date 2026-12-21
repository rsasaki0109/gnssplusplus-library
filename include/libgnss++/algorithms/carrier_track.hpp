#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/types.hpp>

#include <map>
#include <utility>

namespace libgnss {

/// Position track carried forward from an anchor (an accepted FIX) by the
/// rover's time-differenced carrier phase alone.
///
/// It uses no base station, no code and no integer ambiguity, so it is a
/// motion reference independent of the RTK float and its integers.
///
/// - Rows: every carrier signal (all frequencies) seen on both epochs without
///   loss of lock, above 10 deg.
/// - Solution: displacement and one clock change, by a truncated-quadratic
///   consensus over minimal samples (3 cm) followed by least squares on the
///   inliers; at least 5 inlier satellites. The sampling is deterministic.
/// - An epoch without such a solution drops the track: nothing bridges it.
class CarrierTrack {
public:
    struct Displacement {
        bool ok = false;
        Vector3d ecef = Vector3d::Zero();
        int satellites = 0;  ///< inlier satellites
    };

    explicit CarrierTrack(double max_gap_s = 1.01) : max_gap_s_(max_gap_s) {}

    /// Move the track to `obs` (call once per epoch, in processing order;
    /// time may run backward) and record its phases for the next call.
    /// Returns the displacement since the previous call; without a track it is
    /// not solved.
    Displacement advance(const ObservationData& obs, const NavigationData& nav);

    /// Start the track at `position_ecef` on epoch `time`.
    void anchor(const Vector3d& position_ecef, const GNSSTime& time);

    void reset();

    /// True when the track has been carried to `time`.
    bool validAt(const GNSSTime& time) const;
    const Vector3d& position() const { return position_; }
    /// Seconds between the anchor and the track epoch.
    double age() const;

private:
    double max_gap_s_;
    bool has_track_ = false;
    Vector3d position_ = Vector3d::Zero();
    GNSSTime time_;
    GNSSTime anchor_time_;
    bool has_phases_ = false;
    GNSSTime phase_time_;
    struct Phase {
        double m = 0.0;
        bool loss_of_lock = false;
    };
    std::map<std::pair<SatelliteId, SignalType>, Phase> phases_;
};

}  // namespace libgnss
