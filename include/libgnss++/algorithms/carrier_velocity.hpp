#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/types.hpp>

#include <map>
#include <utility>

namespace libgnss {

/// Receiver velocity from the time-differenced carrier phase (TDCP) of one
/// receiver, epoch to epoch.
///
/// - Rows: the primary signal of each GPS, QZSS, Galileo and BeiDou
///   satellite with carrier phase on both epochs, no loss of lock, and a
///   phase change that agrees with the mean Doppler within one cycle
///   (|dL + D dt| < 1). Gaps over `max_gap_s` break the arc.
/// - Each row: lambda dL minus the change of the satellite range seen from
///   the previous position, plus the change of the satellite clock. That
///   leaves -los . dx + c d(receiver clock), solved by
///   rtk_carrier_prior::solveTdcpDisplacement() (one clock: the receiver has
///   one oscillator), which drops rows until the residuals pass.
/// - The previous position only needs to be within tens of metres: the
///   line of sight turns by about 0.2 mrad a second.
class CarrierVelocity {
public:
    struct Result {
        bool ok = false;
        Vector3d velocity_ecef = Vector3d::Zero();
        double sigma_mps = 0.0;  ///< horizontal 1-sigma of the velocity
        int rows = 0;
        int rejected = 0;
    };

    explicit CarrierVelocity(double max_gap_s = 1.5) : max_gap_s_(max_gap_s) {}

    /// Velocity over the interval from the previous call to `obs`, with the
    /// receiver at `previous_ecef` on the previous epoch. Records `obs` for
    /// the next call either way.
    Result update(const ObservationData& obs, const NavigationData& nav,
                  const Vector3d& previous_ecef);

private:
    struct Arc {
        double phase_cycles = 0.0;
        double doppler_hz = 0.0;
        bool has_doppler = false;
        double wavelength_m = 0.0;
        Vector3d position = Vector3d::Zero();  ///< ECEF at transmission
        double clock_s = 0.0;
        SignalType signal = SignalType::GPS_L1CA;
    };
    double max_gap_s_;
    GNSSTime last_time_;
    bool has_last_ = false;
    std::map<SatelliteId, Arc> arcs_;
};

}  // namespace libgnss
