#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>

#include <Eigen/Dense>

#include <optional>
#include <vector>

namespace libgnss {
namespace attitude {

/// Attitude of a rigid vehicle from the L1 carrier phase of several antennas
/// whose places on the vehicle are known (docs/multi_antenna_attitude.md).
///
/// The baselines are a wavelength or a few long, so the code is of no use to
/// fix the integer ambiguities; the known shape is. An attitude predicts every
/// carrier phase difference, so the integers follow by rounding, and the
/// search runs over attitudes (three numbers) instead of over integers. All
/// antennas and satellites are used at once. Every epoch is fixed on its own:
/// a cycle slip or a loss of lock does not matter to the next epoch.
///
/// Frames: body x forward, y left, z up; world east, north, up. `q` rotates
/// body to world, and small errors are `q_true = q * exp(d)`.

/// The measurements of one epoch, one row per antenna, one column per
/// satellite; NaN where an antenna does not have the satellite.
struct MultiAntennaEpoch {
    GNSSTime time;
    std::vector<SatelliteId> satellites;
    Eigen::Matrix3Xd direction;   ///< unit vectors to the satellites, world frame
    /// Carrier phase less the range from one common point, metres.
    Eigen::MatrixXd carrier_m;
    /// Range rate less that of a receiver at rest, m/s.
    Eigen::MatrixXd range_rate_mps;
    Eigen::MatrixXd sigma_m;      ///< standard deviation of carrier_m
    double wavelength_m = 0.0;
};

struct MultiAntennaConfig {
    /// Carrier phase error of one antenna and satellite: sigma = a / sin(el)^0.5.
    /// Larger than thermal noise: on a small vehicle multipath dominates.
    double carrier_sigma_m = 0.004;
    double elevation_mask_deg = 10.0;
    double min_cn0_dbhz = 30.0;
    /// Without an inertial prior: largest tilt searched.
    double max_tilt_deg = 60.0;
    /// Accept when the next best set of integers costs this much more
    /// (chi-square units, after scaling by a poor fit).
    double min_margin = 25.0;
    /// ... and the fit of the best is this good (chi-square per degree of freedom).
    double max_chi2_per_dof = 4.0;
    int min_dof = 4;
    /// Satellites dropped at most when the fit is poor.
    int max_dropped_satellites = 2;
};

/// What is known before the epoch.
struct AttitudePrior {
    /// World "up" in the body frame with the standard deviation of its
    /// direction (rad), e.g. from an accelerometer at rest. Heading unknown.
    std::optional<Eigen::Vector3d> up_body;
    double up_sigma_rad = 0.0;
    /// Or a full prediction with its covariance (rad^2).
    std::optional<Eigen::Quaterniond> q;
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();
};

struct MultiAntennaFix {
    bool fixed = false;
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    /// The carrier phase alone, about `q`: cost(d) = d' H d - 2 b' d + const.
    /// H is singular when the geometry does not see an axis (two antennas).
    Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
    Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
    double chi2 = 0.0;  ///< of the carrier phase at its own best attitude
    int dof = 0;
    double margin = 0.0;  ///< cost of the next best integers less that of the best
    int satellites = 0;
};

/// Position from the GPS pseudoranges of one antenna without atmosphere: some
/// tens of metres, enough for prepareMultiAntennaEpoch(). False with fewer
/// than four satellites.
bool approximatePosition(const ObservationData& observations, const NavigationData& nav,
                         Vector3d* position_ecef);

/// Time tags of receivers closer than this may belong to one epoch: some, such
/// as those of u-blox in RXM-RAWX, are off by whole milliseconds.
constexpr double kSameEpochS = 9e-3;

/// Takes the whole milliseconds a receiver's clock is off out of its time tag,
/// pseudoranges and carrier phases, so that the tags are GPS time to 0.5 ms.
/// Antennas that measured at another time than the first then lose their
/// observations. Receivers that keep GPS time stay as they are.
void alignReceiverClocks(std::vector<ObservationData>& antennas, const NavigationData& nav,
                         const Vector3d& position_ecef);

/// Satellite geometry removed from the observations of the antennas (same
/// epoch, one receiver each or one clock for all). `position_ecef` only needs
/// to be good to some tens of metres. What the vehicle moved between the
/// antennas' times of measurement, up to a millisecond apart, is taken out
/// with the Doppler.
MultiAntennaEpoch prepareMultiAntennaEpoch(const std::vector<ObservationData>& antennas,
                                           const NavigationData& nav, const Vector3d& position_ecef,
                                           const MultiAntennaConfig& config);

/// All antennas at once.
MultiAntennaFix solveMultiAntennaAttitude(const MultiAntennaEpoch& epoch,
                                          const Eigen::Matrix3Xd& antennas_body,
                                          const AttitudePrior& prior, const MultiAntennaConfig& config);

/// The usual way, for comparison: the integers of every pair of antennas on
/// its own (its known length as constraint, searched over directions), the
/// largest set of baselines that agree with the shape (exhaustive RANSAC), and
/// Wahba's problem over that set. Follows the outline of Suzuki et al. (arXiv
/// 2312.02485); not their code. `min_ratio`: second best cost / best cost.
struct BaselineWiseConfig {
    double min_ratio = 1.0;
    double inlier_m = 0.025;
    double min_inlier_share = 0.5;
};
MultiAntennaFix solveBaselineWiseAttitude(const MultiAntennaEpoch& epoch,
                                          const Eigen::Matrix3Xd& antennas_body,
                                          const MultiAntennaConfig& config,
                                          const BaselineWiseConfig& baseline = {});

/// Velocity of the body origin (world frame) from range rates, given the body
/// rotation rate; false with too few satellites.
bool solveMultiAntennaVelocity(const MultiAntennaEpoch& epoch, const Eigen::Matrix3Xd& antennas_body,
                               const Eigen::Quaterniond& q, const Eigen::Vector3d& rate_body,
                               double range_rate_sigma_mps, Eigen::Vector3d* velocity,
                               Eigen::Matrix3d* covariance);

}  // namespace attitude
}  // namespace libgnss
