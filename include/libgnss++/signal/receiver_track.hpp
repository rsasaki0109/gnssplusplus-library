#pragma once

#include <libgnss++/core/types.hpp>

#include <string>
#include <vector>

namespace libgnss {
namespace signal {

/// Where a simulated receiver is, over the seconds since the capture started.
///
/// Knots are joined by cubic curves with a continuous velocity, because the
/// carrier follows the path to a fraction of a 19 cm wavelength: a velocity
/// that jumps would make every carrier loop of the receiver jump too.
class ReceiverTrack {
public:
    struct Knot {
        double t_s = 0.0;
        Vector3d ecef = Vector3d::Zero();
    };

    ReceiverTrack() = default;
    /// Knots with increasing times; the first must be at 0 s.
    explicit ReceiverTrack(std::vector<Knot> knots);

    /// Drive along `points` (ECEF) at a constant speed. Corners are rounded by
    /// averaging the path over about two seconds of travel.
    static ReceiverTrack alongRoute(const std::vector<Vector3d>& points, double speed_mps);

    /// Read a CSV file. Lines of "time_s,lat_deg,lon_deg,height_m" give a timed
    /// track (the first time becomes 0 s). With `speed_mps` > 0 the lines are
    /// "lat_deg,lon_deg[,height_m]", a route driven at that speed;
    /// `default_height_m` stands in for a missing height. Empty lines, lines
    /// starting with '#' and one header line are skipped.
    static ReceiverTrack loadCsv(const std::string& path, double speed_mps,
                                 double default_height_m);

    bool empty() const { return knots_.empty(); }
    double duration() const { return knots_.empty() ? 0.0 : knots_.back().t_s; }
    /// Times outside the track give its first / last point.
    Vector3d position(double t_s) const;
    Vector3d velocity(double t_s) const;

private:
    std::size_t segment(double t_s) const;

    std::vector<Knot> knots_;
    std::vector<Vector3d> velocities_;
};

}  // namespace signal
}  // namespace libgnss
