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
/// - Where that fails, the mean of the Doppler velocities at both epochs (the
///   same consensus, 0.25 m/s) times the interval bridges the break.
class CarrierDisplacement {
public:
    struct Step {
        GNSSTime time;  ///< epoch the displacement leads to
        bool ok = false;                   ///< `ecef` is from the carrier phase
        Vector3d ecef = Vector3d::Zero();  ///< from the previous update's epoch
        int satellites = 0;                ///< inlier satellites of the carrier phase
        double doppler_s = 0.0;  ///< > 0: not ok, `ecef` bridges this interval by Doppler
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
    ObservationData previous_obs_;  ///< for the Doppler velocity, solved only at a break
};

/// Changes to FLOAT a FIX farther than `limit_m` + min(`drift_mps` * age, 0.2 m)
/// + 0.5 m/s * bridged from a track carried forward by CarrierDisplacement steps
/// (age: time since the last accepted FIX; bridged: the part of it covered by
/// Doppler). Causal: the verdict uses only the steps and solutions passed so far.
///
/// - The track is a running mean of the accepted FIX (3 s), not the last one:
///   small steps in one direction then add up against the limit.
/// - FIX off the track that agree with each other the same way take it over
///   after 20 s, or 2 s when the track has been bridged since its last FIX or
///   its own FIX span less than 2 s (one FIX after a bridge would otherwise
///   lock the right ones out).
/// - The age term is capped: without that, a wrong FIX demoted for 20 s is let
///   in by the limit that has grown meanwhile.
/// - The track ends at a step with neither carrier nor Doppler; the next FIX
///   starts a new one.
///
/// A wrong first FIX is not caught, nor a wrong FIX that outlasts those times.
/// Pass only solutions that are really reported: a FIX another guard removes
/// must not move the track.
class CarrierTrackCheck {
public:
    explicit CarrierTrackCheck(double limit_m, double drift_mps = 0.03)
        : limit_m_(limit_m), drift_mps_(drift_mps) {}

    /// Move the track by the next step (every rover epoch, in time order).
    void advance(const CarrierDisplacement::Step& step);

    /// Check the solution of the last step's epoch. A FIX on the track (or
    /// without one) updates it. A FIX off it becomes FLOAT: the position
    /// stays, the covariance grows by the squared distance. True if demoted.
    bool demote(PositionSolution& solution);

private:
    struct Track {
        bool valid = false;
        Vector3d ecef = Vector3d::Zero();
        GNSSTime start;           ///< first FIX, or the first after a bridge
        GNSSTime last_fix;
        double bridged_s = 0.0;  ///< since the last FIX
    };
    static Track startAt(const PositionSolution& solution);
    static void add(Track& track, const PositionSolution& solution);
    bool agrees(const Track& track, const PositionSolution& solution) const;

    double limit_m_;
    double drift_mps_;
    Track track_;
    Track candidate_;  ///< FIX off the track that agree with each other
    bool has_step_ = false;
    GNSSTime step_time_;
};

/// CarrierTrackCheck over a finished time-ordered output. Returns the number of
/// demoted epochs.
int demoteFixesOffCarrierTrack(std::vector<PositionSolution>& solutions,
                               const std::vector<CarrierDisplacement::Step>& steps,
                               double limit_m, double drift_mps);

}  // namespace libgnss
