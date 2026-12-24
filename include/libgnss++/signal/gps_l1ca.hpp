#pragma once

#include <libgnss++/core/types.hpp>

#include <array>
#include <complex>
#include <cstdint>
#include <string>
#include <vector>

namespace libgnss {
namespace signal {

/// GPS L1 C/A signal constants (IS-GPS-200).
inline constexpr double kCaChipRateHz = 1.023e6;
inline constexpr int kCaCodeLength = 1023;
inline constexpr double kCaCodePeriodS = 1e-3;
inline constexpr double kLnavBitPeriodS = 0.02;
inline constexpr int kLnavBitsPerSubframe = 300;
inline constexpr double kLnavSubframePeriodS = 6.0;

/// PRNs with a C/A code: GPS 1-32 and, with `qzss`, QZSS 193-201 (IS-QZSS-PNT;
/// J01 is 193). 198 and 202 are the non-standard codes and left out.
std::vector<int> caPrns(bool qzss);

/// The satellite of a PRN of caPrns(true): 5 -> G05, 194 -> J02. An empty
/// SatelliteId (PRN 0) for any other PRN.
SatelliteId caSatellite(int prn);

/// RINEX name of a PRN of caPrns(true): "G05", "J02".
std::string caSatelliteName(int prn);

/// The PRN of "5", "G05", "194" or "J02"; 0 when it has no C/A code here.
int parseCaPrn(const std::string& text);

/// C/A code of a PRN of caPrns(true) as +1/-1 chips (logic 0 -> +1).
/// Throws std::out_of_range for any other PRN.
const std::array<int8_t, kCaCodeLength>& caCode(int prn);

/// One 30-bit LNAV word, most significant bit first in bits[0].
using LnavWord = std::array<uint8_t, 30>;

/// Encode 24 data bits (d1..d24, d1 first) into a transmitted word using the
/// IS-GPS-200 parity algorithm, given the last two transmitted bits
/// (D29*, D30*) of the previous word.
LnavWord encodeLnavWord(const std::array<uint8_t, 24>& data, uint8_t d29_prev, uint8_t d30_prev);

/// Check a received word's parity against the previous word's D29*, D30*.
/// On success writes the decoded data bits d1..d24 (polarity removed).
bool checkLnavWord(const LnavWord& word, uint8_t d29_prev, uint8_t d30_prev,
                   std::array<uint8_t, 24>* data = nullptr);

/// LNAV subframe (300 bits, 0/1) starting at GPS time of week
/// `subframe_start_tow` (a multiple of 6 s). Only the TLM (preamble) and HOW
/// (TOW count of the next subframe, subframe ID 1-5) carry information;
/// words 3-10 hold zero data bits with valid parity. Word 2 and word 10 end
/// in the two zero parity bits the ICD requires, so subframes chain without
/// a polarity flip.
std::array<uint8_t, kLnavBitsPerSubframe> lnavSubframeBits(double subframe_start_tow);

/// Navigation data bit (+1/-1) transmitted at satellite time of week `tow`.
int lnavDataBit(double tow);

/// In-place radix-2 complex FFT. `data.size()` must be a power of two.
void fft(std::vector<std::complex<float>>& data, bool inverse);

bool isPowerOfTwo(std::size_t n);

}  // namespace signal
}  // namespace libgnss
