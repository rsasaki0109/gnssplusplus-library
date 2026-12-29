#pragma once

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/signal/software_receiver.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace libgnss {
namespace signal {

/// The data bits d1-d24 of the ten words of an LNAV subframe, without parity.
using LnavData = std::array<uint8_t, 240>;
/// An I/NAV word, page data 1/2 and 2/2 together.
using InavWord = std::array<uint8_t, 128>;

/// Broadcast content of the GPS / QZSS LNAV subframe that starts at `tow`
/// (IS-GPS-200 section 20.3.3; TLM and HOW are left to lnavSubframeBits()):
/// clock and orbit of `eph` in subframes 1-3. Subframe 4 of GPS always is page
/// 18, the Klobuchar coefficients and the leap seconds (really one page in 25),
/// or a dummy page without coefficients. Subframe 5 is a dummy page: there is
/// no almanac.
LnavData lnavData(int week, double tow, const Ephemeris& eph, const IonosphereModel& ionosphere);

/// The I/NAV word of the E1-B page that starts at `tow` (an odd second), in
/// the order of the OS SIS ICD (Table 38): words 1-4 with the clock and orbit
/// of `eph`, word 5 with the group delays, the health and the time, word 6
/// with the leap seconds. The words without content here (almanac, reduced
/// ephemeris, FEC2) are replaced by spare words with the time. The
/// ionosphere coefficients of word 5 (NeQuick) are zero.
InavWord inavWord(int week, double tow, const Ephemeris& eph);

/// What the received signals say, without any other source.
struct DecodedNavigation {
    std::vector<Ephemeris> ephemerides;
    IonosphereModel ionosphere;  ///< `valid` if GPS subframe 4 page 18 was received
};

/// Decode the navigation messages of all frame-synced channels. `gps_week`
/// resolves the week number of LNAV (10 bits). A satellite needs 18 to 36 s
/// (Galileo up to 32 s) of unbroken lock. BeiDou is left out: the simulated
/// B1C carries no orbit.
DecodedNavigation decodeNavigation(const std::vector<ChannelResult>& channels, int gps_week);

}  // namespace signal
}  // namespace libgnss
