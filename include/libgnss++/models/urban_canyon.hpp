#pragma once

#include <cmath>

namespace libgnss {
namespace models {

/// A straight street between two parallel building walls (a 2.5D urban
/// canyon), as seen from an antenna inside it.
struct UrbanCanyonGeometry {
    double street_azimuth_rad = 0.0;  ///< direction the street runs
    double half_width_m = 10.0;       ///< centre line to each wall
    double building_height_m = 20.0;  ///< wall top above the antenna
    /// Antenna offset from the centre line, positive to the right of the
    /// street direction (azimuth + 90 deg). |offset| < half_width.
    double cross_offset_m = 0.0;
};

/// What reaches the antenna from one satellite.
struct UrbanCanyonPaths {
    bool los = true;          ///< direct path clears the wall on the satellite's side
    bool reflected = false;   ///< specular reflection off the far wall arrives
    double excess_m = 0.0;    ///< extra path length of the reflection
};

/// Line of sight: the ray towards the satellite leaves the street after
/// d_near / |sin daz| horizontal metres and must clear the wall top there.
/// Reflection: the mirror image off the far wall (distance d_far) arrives
/// with excess 2 d_far |sin daz| cos el, if the reflection point is below
/// the far wall's top and the incoming ray clears the near wall.
inline UrbanCanyonPaths urbanCanyonPaths(const UrbanCanyonGeometry& g, double azimuth_rad,
                                         double elevation_rad) {
    UrbanCanyonPaths p;
    const double s = std::sin(azimuth_rad - g.street_azimuth_rad);
    const double across = std::abs(s);
    if (across < 1e-6 || elevation_rad <= 0.0) {
        p.los = elevation_rad > 0.0;
        return p;
    }
    // Satellite to the right (s > 0): the right wall is the near one.
    const double d_near = g.half_width_m - (s > 0.0 ? g.cross_offset_m : -g.cross_offset_m);
    const double d_far = 2.0 * g.half_width_m - d_near;
    const double tan_el = std::tan(elevation_rad);
    p.los = d_near / across * tan_el >= g.building_height_m;
    const double rise_far = d_far / across * tan_el;
    const double rise_at_near_wall = rise_far + 2.0 * g.half_width_m / across * tan_el;
    if (rise_far < g.building_height_m && rise_at_near_wall > g.building_height_m) {
        p.reflected = true;
        p.excess_m = 2.0 * d_far * across * std::cos(elevation_rad);
    }
    return p;
}

}  // namespace models
}  // namespace libgnss
