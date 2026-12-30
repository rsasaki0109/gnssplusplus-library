#pragma once

#include <libgnss++/fusion/multi_antenna_attitude.hpp>

#include <cstddef>
#include <deque>
#include <vector>

namespace libgnss {
namespace attitude {

/// Why several antennas with good data give no attitude, or a wrong one. With
/// swapped cables or an antenna that is not where it is said to be, the carrier
/// phases mostly fit no attitude. But a square with opposite corners swapped is
/// its own mirror image, and at half of the headings that fits some wrong
/// attitude, epoch after epoch, only not as well. So other orders of the antennas
/// are tried, and the antennas without one of them. What fits nearly always, and
/// clearly better than the given places, is the reason.
class MultiAntennaDiagnosis {
public:
    MultiAntennaDiagnosis(const Eigen::Matrix3Xd& antennas_body, const MultiAntennaConfig& config);

    /// One epoch, up to half a second of work. False: not every
    /// antenna has enough satellites in it to say anything.
    bool add(const MultiAntennaEpoch& epoch);
    /// Enough epochs seen, and the given places fit: a look now and then will do.
    bool settled() const;

    struct Result {
        /// orders[k][i] is the place, from 0, that data source i fits. The ones with
        /// the fewest moves; a symmetric shape has several. Empty: no other order fits.
        std::vector<std::vector<std::size_t>> orders;
        int without = -1;  ///< the antenna, from 0, without which it fits (four or more)
    };
    /// Nothing before kEnough epochs, or while the given places fit.
    Result result() const;

    static constexpr std::size_t kEnough = 8;

private:
    struct Trial {
        std::vector<std::size_t> places;
        int without = -1;
        std::size_t moved = 0;
    };
    Eigen::Matrix3Xd antennas_body_;
    MultiAntennaConfig config_;
    double share(std::size_t trial) const;

    std::vector<Trial> trials_;  ///< the first: as given
    std::deque<std::vector<bool>> votes_;
};

}  // namespace attitude
}  // namespace libgnss
