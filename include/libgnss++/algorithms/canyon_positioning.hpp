#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/types.hpp>

#include <vector>

namespace libgnss {

/// A street from a city map: a point on its centre line at antenna height,
/// its direction, and the walls either side.
struct CanyonMap {
    Vector3d centre_point_ecef = Vector3d::Zero();
    double street_azimuth_deg = 0.0;
    double half_width_m = 10.0;
    double building_height_m = 20.0;
};

struct CanyonPositioningConfig {
    /// Along-street search half-length around the seed's projection.
    double along_search_m = 60.0;
    double grid_step_m = 0.5;
    double fine_step_m = 0.1;
    /// Keep the antenna this far from either wall.
    double wall_clearance_m = 0.3;
    /// Residuals beyond this count as this much (robust cost), and a
    /// satellite that the map says cannot be received costs this much.
    double residual_cap_m = 20.0;
    double elevation_mask_deg = 5.0;
};

struct CanyonSatellite {
    SatelliteId satellite;
    bool predicted_los = true;
    bool predicted_reflected = false;
    double predicted_excess_m = 0.0;  ///< subtracted when the satellite is predicted NLOS
    double residual_m = 0.0;
};

struct CanyonPositioningResult {
    bool valid = false;
    Vector3d position_ecef = Vector3d::Zero();
    double along_m = 0.0;  ///< from the map point, along the street
    double cross_m = 0.0;  ///< from the centre line, positive to the right
    double clock_bias_m = 0.0;
    double cost = 0.0;
    std::vector<CanyonSatellite> satellites;
};

/// 3D-mapping-aided ranging in a street canyon (GPS L1 C/A code).
///
/// The antenna is searched on a grid of positions in the street, at the map
/// point's height. At each candidate the map predicts, for every observed
/// satellite, line of sight, a far-wall reflection (NLOS, with its excess
/// path) or no signal. NLOS pseudoranges are corrected by their predicted
/// excess, the receiver clock is the median residual, and the candidate
/// with the lowest capped squared residual sum wins; a finer grid around it
/// refines the answer. `seed_ecef` (an SPP fix, or the map point) centres
/// the along-street search.
CanyonPositioningResult solveCanyonPosition(const ObservationData& obs, const NavigationData& nav,
                                            const CanyonMap& map, const Vector3d& seed_ecef,
                                            const CanyonPositioningConfig& config = {});

}  // namespace libgnss
