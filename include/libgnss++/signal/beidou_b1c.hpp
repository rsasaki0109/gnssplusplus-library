#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace libgnss {
namespace signal {

/// BeiDou B1C signal constants (BDS-SIS-ICD-B1C-1.0): a data and a pilot
/// component with the chip rate of GPS C/A, sent by the MEO and IGSO
/// satellites of BDS-3.
inline constexpr int kB1cPrns = 63;
inline constexpr int kB1cCodeLength = 10230;
inline constexpr double kB1cCodePeriodS = 10e-3;  ///< also one B-CNAV1 symbol
/// Chips of the pilot's secondary code, one per code period, and symbols of a
/// B-CNAV1 frame, which start together.
inline constexpr int kB1cFrameSymbols = 1800;
inline constexpr double kB1cFramePeriodS = 18.0;
/// GPS time minus BeiDou time; the frames start at multiples of 18 s of BDT.
inline constexpr double kGpsMinusBdtS = 14.0;

/// Primary codes of a satellite (PRN 1-63) as +1/-1 chips (logic 0 -> +1).
/// Throws std::out_of_range for any other PRN.
const std::array<int8_t, kB1cCodeLength>& b1cDataCode(int prn);
const std::array<int8_t, kB1cCodeLength>& b1cPilotCode(int prn);

/// Secondary code of the pilot as +1/-1 chips.
const std::array<int8_t, kB1cFrameSymbols>& b1cSecondaryCode(int prn);

/// The 64-ary LDPC codes of B-CNAV1: 100 symbols (0-63) of subframe 2 or 44
/// of subframe 3, followed by as many check symbols. Throws
/// std::invalid_argument for any other length.
std::vector<uint8_t> encodeB1cLdpc(const std::vector<uint8_t>& message);

using B1cFrame = std::array<uint8_t, kB1cFrameSymbols>;

/// The symbols (0/1) of the B-CNAV1 frame that starts at `tow` of GPS week
/// `week` (14 s after a multiple of 18 s): the time in subframes 1 and 2, with
/// all codes, CRCs and the interleaver. There is no orbit in it, so subframe 3
/// says that the satellite is in test.
B1cFrame b1cFrameSymbols(int prn, int week, double tow);

struct B1cTime {
    int week = 0;      ///< GPS week and time of week of the start of the frame
    double tow = 0.0;
};

/// The time of a frame (1800 values, positive for a symbol 0), or nothing if
/// subframe 1 or the CRC of subframe 2 is wrong. The message symbols are read
/// as they are: the LDPC check symbols are not used to correct errors.
std::optional<B1cTime> decodeB1cFrame(int prn, const float* soft);

}  // namespace signal
}  // namespace libgnss
