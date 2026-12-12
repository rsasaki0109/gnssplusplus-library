#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/types.hpp>

#include <map>
#include <utility>
#include <vector>

namespace libgnss {

/// Code-differential GNSS (DGNSS) from a base station at a known position.
///
/// Each base epoch gives, per satellite and signal, how far the measured
/// pseudorange is from the broadcast model (geometric range, satellite
/// clock, group delay, Klobuchar ionosphere, Saastamoinen troposphere):
/// the base clock plus whatever the model gets wrong. apply() subtracts that
/// from the rover's pseudoranges, so a solver that applies the same model at
/// the rover is left with the base-to-rover change of those errors only.
/// Every receiver clock becomes rover minus base, which a per-constellation
/// clock absorbs.
///
/// GPS, QZSS, Galileo and BeiDou code; a rover pseudorange without a base
/// correction (other systems, a satellite or signal the base does not
/// track) is dropped, since it would carry a different clock.
class CodeDifferential {
public:
    explicit CodeDifferential(const Vector3d& base_ecef) : base_ecef_(base_ecef) {}

    /// Corrections from one base epoch (epochs in time order).
    void addBaseEpoch(const ObservationData& base, const NavigationData& nav);

    /// Correct the rover's pseudoranges in place, interpolating between the
    /// base epochs around it (or the nearest within `max_gap_s`). Returns
    /// the number corrected; 0 when no base epoch is close enough, and then
    /// the epoch is left as it was.
    int apply(ObservationData& rover, double max_gap_s = 1.5) const;

    std::size_t baseEpochCount() const { return epochs_.size(); }
    const Vector3d& baseEcef() const { return base_ecef_; }

private:
    using Key = std::pair<int, int>;  // (system * 256 + prn, signal)
    struct Epoch {
        GNSSTime time;
        std::map<Key, double> correction;  // measured minus modelled, metres
    };
    Vector3d base_ecef_;
    std::vector<Epoch> epochs_;
};

}  // namespace libgnss
