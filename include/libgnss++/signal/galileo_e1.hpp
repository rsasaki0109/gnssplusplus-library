#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace libgnss {
namespace signal {

/// Galileo E1 Open Service signal constants (OS SIS ICD). E1-B carries the
/// I/NAV data, E1-C is the pilot; both have the chip rate of GPS C/A.
inline constexpr int kE1CodeLength = 4092;
inline constexpr double kE1CodePeriodS = 4e-3;  ///< also one I/NAV symbol
inline constexpr int kE1SecondaryLength = 25;   ///< of E1-C, one chip per code period
inline constexpr int kInavSymbolsPerPart = 250;  ///< even or odd page part, 1 s
inline constexpr int kInavSymbolsPerPage = 2 * kInavSymbolsPerPart;
inline constexpr double kInavPagePeriodS = 2.0;
/// The E1-B pages start at the odd seconds of the week.
inline constexpr double kInavPageOffsetS = 1.0;

/// E1-B / E1-C primary code of a satellite (SVID 1-36) as +1/-1 chips
/// (logic 0 -> +1). Throws std::out_of_range for any other SVID.
const std::array<int8_t, kE1CodeLength>& e1bCode(int svid);
const std::array<int8_t, kE1CodeLength>& e1cCode(int svid);

/// Secondary code of E1-C (CS25_1) as +1/-1 chips.
const std::array<int8_t, kE1SecondaryLength>& e1SecondaryCode();

/// The BOC(1,1) sub-carrier at `chip` (a code phase in chips, >= 0): +1 in
/// the first half of each chip, -1 in the second.
inline double e1Subcarrier(double chip) {
    return chip - static_cast<double>(static_cast<long long>(chip)) < 0.5 ? 1.0 : -1.0;
}

using InavPart = std::array<uint8_t, 120>;     ///< bits of a page part, with the tail
using InavSymbols = std::array<uint8_t, 240>;  ///< its symbols, without the sync pattern

/// Rate 1/2 convolutional code (171, 133 octal, second branch inverted) and
/// the 30 x 8 block interleaver of the I/NAV page parts.
InavSymbols encodeInavPart(const InavPart& bits);

/// Viterbi decoder for encodeInavPart(). `soft`: 240 values, positive for a
/// symbol 0, larger the surer.
InavPart decodeInavPart(const float* soft);

/// The 500 symbols (0/1) of the nominal I/NAV page that starts at `tow` (an
/// odd second) of GPS week `week`, with CRC and sync patterns: `word` (see
/// inavWord()), or without it a spare word (type 0) with that time. No OSNMA
/// and no SAR data.
std::array<uint8_t, kInavSymbolsPerPage> inavPageSymbols(
    int week, double tow, const std::array<uint8_t, 128>* word = nullptr);

struct InavPage {
    InavPart even{};
    InavPart odd{};
    bool inverted = false;  ///< the symbols came with the wrong sign
    /// GST time of week at the start of the page, s; -1 if the word does not
    /// carry the time (only the types 0 and 5 do).
    int tow = -1;
    int gst_week = 0;  ///< GPS week - 1024, modulo 4096, with `tow`
    int tow_mod6 = -1;  ///< `tow` modulo 6 s, from the secondary sync pattern
};

/// Try to read a page that starts at soft[0] (500 values, positive for a
/// symbol 0): both sync patterns with one polarity, even/odd flags and CRC.
std::optional<InavPage> decodeInavPage(const float* soft);

}  // namespace signal
}  // namespace libgnss
