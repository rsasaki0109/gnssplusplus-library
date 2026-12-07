#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/types.hpp>
#include <libgnss++/models/city_model.hpp>

#include <memory>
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

struct CityPositioningConfig {
    /// Horizontal search half-width around the seed (an SPP fix in a city can
    /// be tens of metres off).
    double search_m = 100.0;
    double grid_step_m = 4.0;
    double residual_cap_m = 20.0;
    double elevation_mask_deg = 5.0;
    /// Walls farther than this are not considered as reflectors.
    double reflector_distance_m = 150.0;
    /// Use GPS, QZSS, Galileo and BeiDou primary-frequency code (one
    /// receiver clock each) instead of GPS L1 C/A only.
    bool multi_gnss = false;
    /// Do not trust the predicted reflection delay: a satellite the model
    /// says is NLOS only has to arrive late (an early residual costs its
    /// square, on top of `nlos_penalty_m`^2), and the receiver clocks come
    /// from the line-of-sight satellites. Real reflections often take paths
    /// a LOD1 model does not hold (docs/signal_simulation.md).
    bool one_sided_nlos = false;
    double nlos_penalty_m = 5.0;
    /// > 0: add (distance from the seed / seed_sigma_m)^2 to the cost (in
    /// m^2, like the residuals), a prior that the seed is roughly right.
    double seed_sigma_m = 0.0;
    /// Weight residuals by elevation and C/N0 as SPP does (sigma ~ 1 /
    /// sin(el), times up to 4 below 45 dB-Hz), normalised to a mean weight
    /// of one per epoch.
    bool weight_residuals = false;
    /// With weight_residuals: the code variance of MRTKLIB's enhanced SPP
    /// seed instead, 0.09 (1 + 1 / sin^2 el) m^2 (RTKLIB's varerr, 0.3 m
    /// code) plus 0.25 x 10^((50 - C/N0) / 10) m^2 below 50 dB-Hz, uncapped.
    bool cn0_variance = false;
    /// When > 0, a line-of-sight residual costs k^2 log(1 + w r^2 / k^2)
    /// (the Cauchy loss of tightly-coupled-gnss-imu-fgo) instead of w r^2,
    /// so moderate multipath counts less; still capped at residual_cap_m.
    double cauchy_k_m = 0.0;
    /// Put the antenna `antenna_height_m` above the ground the model's
    /// building bases outline (CityModel::groundUp) instead of on the
    /// origin's horizontal plane; the plane where there are no buildings.
    bool follow_terrain = false;
    double antenna_height_m = 2.0;
};

/// ENU up of the antenna at a horizontal point of the city model: 0 (the
/// origin's plane), or the ground plus the antenna height with
/// `config.follow_terrain`.
double cityAntennaUp(const models::CityModel& city, const CityPositioningConfig& config,
                     double x, double y);

struct CityPositioningResult {
    bool valid = false;
    Vector3d position_ecef = Vector3d::Zero();
    Vector3d enu = Vector3d::Zero();  ///< in the city model's frame
    double clock_bias_m = 0.0;  ///< of the constellation with the most satellites
    double cost = 0.0;
    int candidates = 0;               ///< outdoor grid points evaluated
    std::vector<CanyonSatellite> satellites;
};

/// 3D-mapping-aided ranging against a city model (GPS L1 C/A code, or
/// multi-GNSS with `config.multi_gnss`): the
/// same scoring as solveCanyonPosition(), with line of sight and the
/// shortest wall reflection ray-traced through `city` at every candidate.
/// Candidates lie on the model's local horizontal plane (the model origin is
/// at antenna height), or on the terrain (cityAntennaUp), outside buildings, within `search_m` of the seed; a
/// grid of `grid_step_m` is refined twice by a factor of four.
CityPositioningResult solveCityPosition(const ObservationData& obs, const NavigationData& nav,
                                        const models::CityModel& city, const Vector3d& seed_ecef,
                                        const CityPositioningConfig& config = {});

/// Probability that a signal of `snr_dbhz` at `elevation_rad` arrives in line
/// of sight, between 0.1 and 0.9 (shadow matching).
double cityLineOfSightProbability(double snr_dbhz, double elevation_rad);

/// One epoch of city-model ranging, prepared once and scored at any number
/// of points: the measurement model of CityParticleFilter. cost() is the
/// value solveCityPosition() minimises (without the seed prior), infinite
/// indoors or with too few satellites. With `cache_cell_m` > 0 the ray
/// tracing is shared by points in the same cell of that size.
class CityRangingEpoch {
public:
    CityRangingEpoch(const ObservationData& obs, const NavigationData& nav,
                     const models::CityModel& city, const CityPositioningConfig& config = {},
                     double cache_cell_m = 0.0);
    ~CityRangingEpoch();
    CityRangingEpoch(const CityRangingEpoch&) = delete;
    CityRangingEpoch& operator=(const CityRangingEpoch&) = delete;

    std::size_t satelliteCount() const;
    double cost(const Vector3d& p_enu, double* clock_bias_m = nullptr) const;

    /// Shadow matching: log-likelihood of every satellite's C/N0 given the
    /// line of sight the model predicts at `p_enu` (a strong signal from
    /// behind a building, or a weak one in the open, counts against the
    /// point). Satellites without C/N0 are left out; -inf indoors.
    double shadowLogLikelihood(const Vector3d& p_enu) const;

    /// Satellites the model gives line of sight at `p_enu` (0 indoors).
    int lineOfSightCount(const Vector3d& p_enu) const;
    /// Satellites whose C/N0 says line of sight more likely than not
    /// (cityLineOfSightProbability() > 0.5).
    int strongSignalCount() const;
    /// strongSignalCount() over the satellites with a C/N0 (0 without any):
    /// how open the sky is.
    double strongSignalFraction() const;

    /// Least squares on the satellites the model gives line of sight at
    /// `p_enu`: 3D position and one clock per constellation, weighted as
    /// cost(), starting at `p_enu`, dropping residuals over max(4 x the
    /// median absolute residual, 5 m) one at a time. False with fewer than three more rows than
    /// unknowns, or an RMS over 5 m. `used` is the rows kept.
    bool refine(const Vector3d& p_enu, Vector3d* refined_enu, int* used = nullptr) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace libgnss

