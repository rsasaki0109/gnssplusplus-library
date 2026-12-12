#pragma once

#include <libgnss++/algorithms/canyon_positioning.hpp>
#include <libgnss++/algorithms/carrier_velocity.hpp>
#include <libgnss++/core/types.hpp>

#include <random>
#include <vector>

namespace libgnss {

struct CityParticleFilterConfig {
    /// Measurement model (constellations, NLOS treatment, elevation mask).
    CityPositioningConfig ranging;
    int particles = 1000;
    /// Spread of the first particles around the first SPP fix.
    double init_sigma_m = 20.0;
    /// Position noise per second when moved by a Doppler velocity, and when
    /// there is none (random walk).
    double velocity_sigma_mps = 0.5;
    double walk_sigma_mps = 3.0;
    /// A particle's weight is multiplied by exp(-cost / (2 sigma^2)).
    double measurement_sigma_m = 5.0;
    /// Share of the particles drawn again around the SPP fix every epoch, so
    /// the filter can leave a wrong place it has settled in.
    double reset_fraction = 0.02;
    double reset_sigma_m = 15.0;
    /// > 0: the SPP fix is also a measurement, horizontal sigma in metres
    /// (weight factor exp(-d^2 / (2 sigma^2)), d the distance to the fix).
    double spp_sigma_m = 0.0;
    /// > 0: shadow matching, the particle's log weight also gains this times
    /// CityRangingEpoch::shadowLogLikelihood().
    double shadow_weight = 0.0;
    /// Coast (prediction only, no measurement update) under a structure:
    /// fewer than `coast_min_strong` satellites have a line-of-sight C/N0
    /// (cityLineOfSightProbability() > 0.5), and the median particle has at
    /// most `coast_max_los` in line of sight in the model. The ranging is
    /// then all diffracted or reflected, and weighting by it pulls the
    /// particles to wherever some sky is open. At most `coast_max_s` in a
    /// row.
    bool coast_when_blocked = true;
    int coast_min_strong = 4;
    int coast_max_los = 2;
    double coast_max_s = 10.0;
    /// Where the city model has bridges or elevated roads over a particle,
    /// also try the antenna `ranging.antenna_height_m` above each deck there
    /// and keep the level that explains the epoch best: a vehicle can be on
    /// the deck as well as under it.
    bool deck_levels = true;
    /// > 0: the SPP fix is a measurement as open as the sky is. With a
    /// fraction f of line-of-sight C/N0 (CityRangingEpoch::
    /// strongSignalFraction()), its horizontal sigma is this at f >= 0.9,
    /// ten times this at f = 0.7 (log-linear between), and it is not used
    /// below. The penalty is capped at 3 sigma, so one bad fix cannot
    /// empty the filter.
    double spp_open_sigma_m = 0.0;
    /// When > 0, the reported position is polished by least squares on the
    /// satellites in line of sight at the particle mean
    /// (CityRangingEpoch::refine()), horizontally only, and kept when it
    /// moves the mean less than max(this, 2 x spread). The particles are
    /// unchanged.
    double refine_max_shift_m = 0.0;
    /// When > 0 and the polish is kept, it also weighs the particles as a
    /// horizontal measurement of this sigma (penalty capped at 3 sigma), so
    /// the next epoch starts from it.
    double refine_feed_sigma_m = 0.0;
    /// When > 0, the prediction moves the particles by the time-differenced
    /// carrier velocity (CarrierVelocity) where it passes its checks, with
    /// this sigma (or the solution's own, if larger), before the Doppler
    /// velocity and the random walk.
    double carrier_velocity_sigma_mps = 0.0;
    /// When > 0, with no velocity this epoch, the last one is kept for up to
    /// this long, with velocity_sigma_mps, instead of the random walk.
    double hold_velocity_s = 0.0;
    /// Ray-tracing cache cell (CityRangingEpoch).
    double cache_cell_m = 0.5;
    unsigned seed = 1;
};

struct CityParticleFilterResult {
    bool valid = false;
    Vector3d position_ecef = Vector3d::Zero();
    Vector3d enu = Vector3d::Zero();  ///< weighted mean, city model frame
    double spread_m = 0.0;            ///< weighted horizontal standard deviation
    double effective_particles = 0.0; ///< after the update, before resampling
    int satellites = 0;
    bool coasting = false;  ///< under a structure: prediction only
    double spp_sigma_m = 0.0;  ///< the SPP fix's sigma this epoch (0: not used)
    bool refined = false;      ///< enu is the least-squares polish of the mean
    bool carrier_velocity = false;  ///< predicted with the TDCP velocity
};

/// 3D-mapping-aided GNSS over time: a particle filter on the city model's
/// horizontal plane (antenna height = model origin height), or on the
/// terrain with `ranging.follow_terrain`.
///
/// Each epoch the particles move by the receiver's Doppler velocity (or a
/// random walk), a few are redrawn around the SPP fix, every particle is
/// weighted by its city-model ranging cost (CityRangingEpoch: line of sight
/// and reflections ray-traced through the model), and the set is resampled
/// when the weights degenerate. A single epoch often has wrong places that
/// fit as well as the right one; over a drive they do not stay consistent
/// with the motion.
class CityParticleFilter {
public:
    CityParticleFilter(const models::CityModel& city, const CityParticleFilterConfig& config = {});

    /// `spp_ecef` / `velocity_ecef` may be null (no SPP fix / no velocity).
    CityParticleFilterResult update(const ObservationData& obs, const NavigationData& nav,
                                    const Vector3d* spp_ecef, const Vector3d* velocity_ecef);

    bool initialized() const { return initialized_; }
    void reset() { initialized_ = false; }

private:
    CityParticleFilterResult updateImpl(const ObservationData& obs, const NavigationData& nav,
                                        const Vector3d* spp_ecef, const Vector3d* velocity_ecef);
    struct Particle {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;  // antenna level chosen at the last update
        double log_weight = 0.0;
    };
    std::vector<double> levels(double x, double y) const;
    Particle drawAround(double cx, double cy, double sigma);
    double up(double x, double y) const;

    const models::CityModel& city_;
    CityParticleFilterConfig config_;
    std::mt19937 rng_;
    std::vector<Particle> particles_;
    bool initialized_ = false;
    GNSSTime last_time_;
    double coasted_s_ = 0.0;
    CarrierVelocity carrier_;
    bool has_last_fix_ = false;
    Vector3d last_fix_ecef_ = Vector3d::Zero();
    bool has_last_velocity_ = false;
    double last_ve_ = 0.0;
    double last_vn_ = 0.0;
    GNSSTime last_velocity_time_;
};

}  // namespace libgnss
