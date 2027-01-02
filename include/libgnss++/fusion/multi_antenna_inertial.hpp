#pragma once

#include <libgnss++/fusion/antenna_phase_map.hpp>
#include <libgnss++/fusion/multi_antenna_attitude.hpp>
#include <libgnss++/fusion/velocity_alignment.hpp>
#include <libgnss++/io/imu.hpp>

#include <deque>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace libgnss {
namespace attitude {

struct MultiAntennaInertialConfig {
    double gyro_noise = 0.003;           ///< rad/s/sqrt(Hz)
    double accel_noise = 0.03;           ///< m/s^2/sqrt(Hz)
    double gyro_bias_walk = 1e-4;        ///< rad/s^2/sqrt(Hz)
    double accel_bias_walk = 1e-3;       ///< m/s^3/sqrt(Hz)
    double initial_gyro_bias = 0.01;     ///< rad/s
    double initial_accel_bias = 0.1;     ///< m/s^2
    double range_rate_sigma_mps = 0.1;
    /// The vehicle is taken to stand still for this long at the start: the
    /// mean of the accelerometer gives the tilt, that of the gyro its bias.
    double rest_s = 2.0;
    double rest_tilt_sigma_rad = 0.03;
    /// Heading at the start (rad, counter-clockwise from east) and its sigma,
    /// needed with one antenna only.
    std::optional<double> initial_yaw_rad;
    double initial_yaw_sigma_rad = 0.09;
    /// Multipath and antenna phase centres change with the attitude, not from
    /// epoch to epoch: errors last about this long, so that the epochs within
    /// it are not independent and count for less. 0: independent epochs.
    double multipath_time_s = 5.0;
    /// Start again from the antennas alone after this long without a carrier
    /// phase that fits the prediction although satellites are there.
    double restart_after_s = 2.0;
    /// Every so often the attitude is also found from the antennas alone (three
    /// or more). Three times in a row off by more than 10 degrees: start again.
    double check_interval_s = 1.0;
    /// For places where walls reflect the signals. Satellites whose Doppler or
    /// carrier phase does not fit the prediction are left out for a while, and
    /// another attitude from the antennas alone, the first one included, is
    /// only taken once it has been found several times, turning as the
    /// gyroscope says. The first one also has to agree with the accelerometer,
    /// or to be found for longer, and the next best integers have to be far
    /// worse. If the vehicle moves before rest_s is over
    /// only the rest until then counts, and while most satellites do not fit
    /// attitudeCovariance() grows, as the attitude itself may be wrong.
    bool drop_reflections = false;
    double reflection_hold_s = 1.0;  ///< left out this long after the last misfit
    /// Compare what the IMU says the vehicle did over the last moments with
    /// what the antennas saw (their attitude needs three or more, the velocity
    /// one). Where they differ by more than the noise of the antennas
    /// explains, the IMU counts for as much less, down to the antennas alone:
    /// vibration can look like slow turns once it is sampled. If another bias of
    /// the gyroscope explains it, that one is taken instead. Not for places where walls reflect
    /// the signals: a wrong attitude of the antennas counts against the IMU.
    bool check_imu = false;
};

/// How far the change of an integrated value (attitude, velocity) is from the
/// change that was measured, beyond the noise of the measurements.
class IntegralCheck {
public:
    /// `off`: measured less integrated value, neither ever set back and the
    /// latter without any bias taken off. `variance`: of the measurement, summed
    /// over the axes. `drift`: integral of an error the integrated value may
    /// have for another reason. `turned`: integral of the rotation from body to
    /// world: a bias b of the sensor makes -turned * b of `off`. `bias`: as known.
    void add(double time, const Eigen::Vector3d& off, double variance, double drift, const Eigen::Matrix3d& turned,
             const Eigen::Vector3d& bias);
    /// Does another bias than this one explain the last seconds? If so bias() is that one,
    /// and the excess found so far is forgotten, unless this happens again and again in short time.
    bool shifted(const Eigen::Vector3d& bias, const Eigen::Matrix3d& covariance);
    const Eigen::Vector3d& bias() const { return bias_; }
    const Eigen::Matrix3d& biasCovariance() const { return bias_covariance_; }
    /// Variance per second that explains it, 0 if the noise does.
    double excess(double time) const;
    /// The same of the last point alone, without what was found before it.
    double now(const Eigen::Vector3d& bias) const { return points_.empty() ? 0.0 : misfit(0, bias); }
    void clear();

private:
    struct Point {
        double time;
        Eigen::Vector3d off;
        double variance;
        double drift;
        Eigen::Matrix3d turned;
    };
    void fit(std::size_t from, const Eigen::Vector3d& bias, const Eigen::Matrix3d& covariance);
    double misfit(std::size_t from, const Eigen::Vector3d& bias) const;
    void raise(double time, double excess_now);

    std::deque<Point> points_;
    double excess_ = 0.0;
    double excess_time_ = 0.0;
    std::optional<double> shift_time_;
    int corrected_ = 0;  // shifts, each soon after the last
    Eigen::Vector3d bias_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d bias_covariance_ = Eigen::Matrix3d::Identity();
};

/// Inertial attitude and velocity corrected by the carrier phase and Doppler
/// of the antennas. The prediction narrows the search for the integers, often
/// to a single set, and epochs with too few satellites for an attitude of
/// their own still correct the axes they see. With one antenna it is the
/// usual GNSS/INS filter: Doppler velocity only.
class MultiAntennaInertial {
public:
    /// After a gap the attitude counts as found with this standard deviation, or 1.5 times that from before.
    static constexpr double kFoundRad = 0.05;

    MultiAntennaInertial(const Eigen::Matrix3Xd& antennas_body, const MultiAntennaConfig& antennas,
                         const MultiAntennaInertialConfig& config, const AntennaPhaseMap& map = {});

    void processImu(const ImuSample& sample);
    /// To be called before an epoch at `time` with the first sample after it, if there is one: the filter gets there with the
    /// IMU interpolated between the samples around it. Without this the last sample counts for all the time up to
    /// the epoch and again for half of the time after it, and out of fast vibration comes a steady error.
    void reach(const GNSSTime& time, const ImuSample& next);
    /// Samples are missing for this long: what the vehicle did meanwhile is not
    /// known, so the attitude (to at most 0.5 rad) and velocity become uncertain.
    /// To be called before the first sample after the gap. With three antennas or more the
    /// attitude is then taken from them alone (after half a second) or checked against them.
    /// With fewer, after half a second, it comes from Doppler and IMU (VelocityAlignment).
    void bridgeGap(double seconds);
    /// No gap, or the attitude was found since, without the filter.
    bool confirmed() const { return bridged_s_ == 0.0; }
    /// After a long gap the filter's own attitude is worth nothing until then.
    bool aligning() const { return alignment_.has_value(); }
    /// The epoch must not be older than the last IMU sample.
    MultiAntennaFix processEpoch(const MultiAntennaEpoch& epoch);

    bool initialized() const { return initialized_; }
    const Eigen::Quaterniond& attitude() const { return q_; }
    const Eigen::Vector3d& velocity() const { return v_; }
    const Eigen::Vector3d& gyroBias() const { return bg_; }
    Eigen::Matrix3d attitudeCovariance() const { return p_.topLeftCorner<3, 3>() + doubt_ * Eigen::Matrix3d::Identity(); }
    int restarts() const { return restarts_; }
    /// With check_imu: at how many epochs the IMU counted for less than its noise settings say.
    int doubted() const { return doubted_; }
    /// Three antennas or more, without drop_reflections: false once the attitude of the antennas alone has been too far from the
    /// predicted one (with check_imu: once it has turned too differently), and until that has not happened for 20 s.
    /// It has no effect on the attitude.
    bool imuFits() const;
    /// With drop_reflections: the satellites the last epoch did without.
    const std::vector<SatelliteId>& leftOut() const { return left_out_; }

private:
    using Vector12 = Eigen::Matrix<double, 12, 1>;
    using Matrix12 = Eigen::Matrix<double, 12, 12>;
    struct Repeated {
        Eigen::Quaterniond apart = Eigen::Quaterniond::Identity();  // of the last, world
        int count = 0;
    };

    void propagate(const Eigen::Vector3d& gyro, const Eigen::Vector3d& accel, double dt);
    void initialize(const Eigen::Quaterniond& q, const Eigen::Matrix3d& covariance);
    void update(const Eigen::MatrixXd& h, const Eigen::VectorXd& residual, const Eigen::MatrixXd& r);
    bool updateAttitude(const MultiAntennaFix& fix, double inflation);
    void restart(const MultiAntennaFix& alone, const GNSSTime& time);
    void level(const GNSSTime& time);
    void rest(const ImuSample& sample);
    void align(const MultiAntennaEpoch& epoch);
    /// The epoch without the satellites that do not fit the prediction.
    MultiAntennaEpoch withoutReflections(const MultiAntennaEpoch& epoch);
    /// Velocity without a prediction, from enough satellites whose Doppler agrees.
    bool firstVelocity(MultiAntennaEpoch epoch, const Eigen::Vector3d& rate_body, Eigen::Vector3d* velocity,
                       Eigen::Matrix3d* covariance) const;
    /// Another attitude, often enough and always the same one but for the turning.
    bool persists(const Eigen::Quaterniond& alone, Repeated* seen) const;
    /// Three antennas, and no walls that could make them wrong.
    bool comparesImu() const { return antennas_body_.cols() >= 3 && !config_.drop_reflections; }
    void compareTurn(const MultiAntennaFix& fix, double interval);
    void compareAttitude(const Eigen::Quaterniond& seen, const Eigen::Matrix3d& covariance, double interval);
    void restartAfterGap(const MultiAntennaFix& alone, const GNSSTime& time);

    Eigen::Matrix3Xd antennas_body_;
    MultiAntennaConfig antennas_;
    MultiAntennaInertialConfig config_;
    AntennaPhaseMap map_;
    // Errors: attitude (body), velocity (world), gyro bias, accelerometer bias.
    Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d v_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d bg_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d ba_ = Eigen::Vector3d::Zero();
    Matrix12 p_ = Matrix12::Zero();
    bool leveled_ = false;      // tilt known, heading arbitrary
    bool initialized_ = false;
    std::optional<ImuSample> last_;
    std::optional<GNSSTime> first_time_;
    GNSSTime state_time_;
    GNSSTime good_time_;
    GNSSTime level_time_;
    GNSSTime check_time_;
    std::optional<GNSSTime> epoch_time_;
    int disagreements_ = 0;
    Repeated apart_;          // with drop_reflections: another attitude
    Repeated with_level_;     // first attitudes
    Repeated without_level_;
    std::vector<SatelliteId> left_out_;
    double doubt_ = 0.0;  // rad^2, reported on top while most satellites do not fit
    std::map<SatelliteId, GNSSTime> misfit_;                     // when a satellite last did not fit
    double bridged_s_ = 0.0;  // gap not yet confirmed
    std::optional<VelocityAlignment> alignment_;  // after a long gap
    double enough_rad_ = 0.0;
    Eigen::Vector3d gap_gyro_bias_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d gap_accel_bias_ = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 6, 6> gap_bias_covariance_ = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Vector3d rest_gyro_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d rest_accel_ = Eigen::Vector3d::Zero();
    int rest_count_ = 0;
    // With drop_reflections, to see the end of the rest:
    std::vector<ImuSample> waiting_;
    std::size_t window_ = 0;  // where the last window starts in it
    double rested_s_ = 0.0;
    bool moved_ = false;
    int restarts_ = 0;
    // The IMU compared with the antennas:
    double check_clock_ = 0.0;  // s of IMU data
    struct Gap {
        double time;
        double seconds;
        double squared;  // in standard deviations
    };
    std::deque<Gap> gaps_;  // between the prediction and the antennas
    IntegralCheck watch_;                            // the same with check_imu,
    std::deque<std::pair<double, double>> misfits_;  // when, for how long
    std::optional<double> misfit_time_;
    Eigen::Quaterniond turned_ = Eigen::Quaterniond::Identity();  // by the gyroscope since the last attitude
    std::optional<Eigen::Quaterniond> seen_;                      // the last attitude of the antennas alone
    Eigen::Vector3d turned_off_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d axes_ = Eigen::Matrix3d::Zero();    // integral of the rotation from body to world
    // With check_imu:
    IntegralCheck turn_check_;
    IntegralCheck velocity_check_;
    Eigen::Vector3d gained_ = Eigen::Vector3d::Zero();  // velocity, by the accelerometer
    double tilted_ = 0.0;  // m/s, what an attitude slightly off adds to it
    int doubted_ = 0;
};

}  // namespace attitude
}  // namespace libgnss
