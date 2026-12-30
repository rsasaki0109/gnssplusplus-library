#pragma once

#include <libgnss++/fusion/multi_antenna_attitude.hpp>

#include <Eigen/Dense>

#include <array>
#include <cstddef>
#include <iosfwd>
#include <vector>

namespace libgnss {
namespace attitude {

/// What every antenna of a vehicle adds to the carrier phase, by the direction
/// in the vehicle that the signal comes from: reflections off the vehicle
/// itself, phase centres and errors of the antenna places. They stay as long as
/// nothing on the vehicle is moved. In metres, as real spherical harmonics;
/// only differences between antennas mean anything.
struct AntennaPhaseMap {
    int degree = 0;         ///< 0: no map
    Eigen::MatrixXd metres; ///< (degree + 1)^2 - 1 coefficients by antennas

    double at(int antenna, const Eigen::Vector3d& direction_body) const;
};

/// The epoch without what the map says for the attitude `q` (body to world).
/// Some degrees of error in `q` do little harm.
MultiAntennaEpoch withoutAntennaPhase(const MultiAntennaEpoch& epoch, const AntennaPhaseMap& map,
                                      const Eigen::Quaterniond& q);

/// The antennas alone with a map: solved without it, then with what the map
/// says for that attitude.
MultiAntennaFix solveMultiAntennaAttitude(const MultiAntennaEpoch& epoch, const Eigen::Matrix3Xd& antennas_body,
                                          const AttitudePrior& prior, const MultiAntennaConfig& config,
                                          const AntennaPhaseMap& map);

/// Finds the map from a recording in which the vehicle turned and tilted.
/// Least squares over all epochs, with the attitude of each one, its clocks and
/// the satellites' common part free, and a prior that prefers small and smooth maps.
/// How fine the map is and how far the recording is trusted is decided by what
/// foretells the parts of the recording that were left out: errors that are not
/// the vehicle's, such as reflections off the ground, do not come back there.
class AntennaPhaseCalibrator {
public:
    explicit AntennaPhaseCalibrator(const Eigen::Matrix3Xd& antennas_body, int degree = 8);
    /// `q` with its standard deviation; it has to be good enough for the integers.
    void add(const MultiAntennaEpoch& epoch, const Eigen::Quaterniond& q, double sigma_rad);
    int epochs() const { return epochs_; }
    /// Degree 0 where no map foretells the parts left out, or with fewer than kFewestEpochs.
    AntennaPhaseMap solve() const;
    static constexpr int kFewestEpochs = 40;

private:
    Eigen::Matrix3Xd antennas_body_;
    int degree_;
    int epochs_ = 0;
    /// The sums over consecutive epochs, a part of the recording each.
    struct Part {
        Eigen::MatrixXd normal;
        Eigen::VectorXd right;
    };
    Eigen::VectorXd solve(const Part& sum, int degree, double inflation) const;
    std::vector<Part> parts_;
    int epochs_in_part_ = 1;
    int in_last_ = 0;
};

/// From which directions in the vehicle every antenna has received signals: the part of the sky a map can be
/// found for.  The upper half of the sphere is cut into cells of about the same size, in rings of
/// kRingDeg of elevation from the horizon of the vehicle up; in a ring they go from the front to the left.
class AntennaCoverage {
public:
    static constexpr double kRingDeg = 15.0;
    static constexpr std::array<int, 6> kCells{24, 22, 19, 15, 9, 3};  ///< per ring

    explicit AntennaCoverage(std::size_t antennas);
    /// `q`: body to world.
    void add(const MultiAntennaEpoch& epoch, const Eigen::Quaterniond& q);
    /// By antenna, then by cell.
    const std::vector<std::vector<bool>>& seen() const { return seen_; }
    /// -1 below the horizon of the vehicle.
    static int cell(const Eigen::Vector3d& direction_body);

private:
    std::vector<std::vector<bool>> seen_;
};

/// Text: a line `degree,antennas`, then one line per coefficient.
void writeAntennaPhaseMap(std::ostream& out, const AntennaPhaseMap& map);
/// False if it is not one.
bool readAntennaPhaseMap(std::istream& in, AntennaPhaseMap* map);

}  // namespace attitude
}  // namespace libgnss
