#pragma once

#include <libgnss++/core/signals.hpp>
#include <libgnss++/core/types.hpp>

#include <string>
#include <vector>

namespace libgnss {
namespace signal {

/// One number per satellite for the signals at 1575.42 MHz, `prn` in the
/// simulator and the receiver: GPS 1-32, QZSS 193-201 (J01 is 193; 198 is a
/// non-standard code, IS-QZSS-PNT, and left out), Galileo 301-336 (E01 is
/// 301, as in the extended NMEA numbers), BeiDou 419-450 (C19 is 419; the
/// MEO and IGSO satellites of BDS-3, which send B1C).
std::vector<int> l1Prns(bool qzss, bool galileo, bool beidou = false);

bool isGalileoPrn(int prn);
bool isBeidouPrn(int prn);

/// The satellite of a number of l1Prns(): 5 -> G05, 194 -> J02,
/// 311 -> E11. An empty SatelliteId (PRN 0) for any other number.
SatelliteId l1Satellite(int prn);

/// The signal that is simulated and received for a number of l1Prns().
SignalType l1SignalType(int prn);

/// RINEX name of a number of l1Prns(): "G05", "J02", "E11", "C24".
std::string l1SatelliteName(int prn);

/// The number of "5", "G05", "194", "J02", "311", "E11" or "C24"; 0 for anything else.
int parseL1Prn(const std::string& text);

}  // namespace signal
}  // namespace libgnss
