#pragma once

#include <libgnss++/core/types.hpp>

#include <string>
#include <vector>

namespace libgnss {
namespace signal {

/// One number per satellite for the signals at 1575.42 MHz, `prn` in the
/// simulator and the receiver: GPS 1-32, QZSS 193-201 (J01 is 193; 198 is a
/// non-standard code, IS-QZSS-PNT, and left out), Galileo 301-336 (E01 is
/// 301, as in the extended NMEA numbers).
std::vector<int> l1Prns(bool qzss, bool galileo);

bool isGalileoPrn(int prn);

/// The satellite of a number of l1Prns(true, true): 5 -> G05, 194 -> J02,
/// 311 -> E11. An empty SatelliteId (PRN 0) for any other number.
SatelliteId l1Satellite(int prn);

/// RINEX name of a number of l1Prns(true, true): "G05", "J02", "E11".
std::string l1SatelliteName(int prn);

/// The number of "5", "G05", "194", "J02", "311" or "E11"; 0 for anything else.
int parseL1Prn(const std::string& text);

}  // namespace signal
}  // namespace libgnss
