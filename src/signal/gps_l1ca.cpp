#include <libgnss++/signal/gps_l1ca.hpp>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>

namespace libgnss {
namespace signal {
namespace {

// G2 phase selector taps (1-based) for PRN 1-32, IS-GPS-200 Table 3-Ia.
constexpr int kG2Taps[32][2] = {
    {2, 6},  {3, 7},  {4, 8},  {5, 9},  {1, 9},  {2, 10}, {1, 8},  {2, 9},
    {3, 10}, {2, 3},  {3, 4},  {5, 6},  {6, 7},  {7, 8},  {8, 9},  {9, 10},
    {1, 4},  {2, 5},  {3, 6},  {4, 7},  {5, 8},  {6, 9},  {1, 3},  {4, 6},
    {5, 7},  {6, 8},  {7, 9},  {8, 10}, {1, 6},  {2, 7},  {3, 8},  {4, 9},
};

constexpr int kFirstQzssPrn = 193;
constexpr int kLastQzssPrn = 201;

// G2 register at the first chip for PRN 193-201, IS-QZSS-PNT Table 3.2.2-1
// (stage 10 is the most significant bit). QZSS takes G2 from stage 10 alone.
// 0: PRN 198, a non-standard code that users must not position with.
constexpr int kQzssG2Initial[kLastQzssPrn - kFirstQzssPrn + 1] = {
    01050, 01607, 01747, 01305, 00540, 0, 00727, 00147, 01206};

std::array<int8_t, kCaCodeLength> generateCaCode(int prn) {
    std::array<int, 10> g1;
    std::array<int, 10> g2;
    g1.fill(1);
    g2.fill(1);
    const bool qzss = prn >= kFirstQzssPrn;
    int s1 = 9;
    int s2 = 9;
    if (qzss) {
        for (int k = 0; k < 10; ++k) {
            g2[static_cast<std::size_t>(k)] = (kQzssG2Initial[prn - kFirstQzssPrn] >> k) & 1;
        }
    } else {
        s1 = kG2Taps[prn - 1][0] - 1;
        s2 = kG2Taps[prn - 1][1] - 1;
    }
    std::array<int8_t, kCaCodeLength> code{};
    for (int i = 0; i < kCaCodeLength; ++i) {
        const int chip = g1[9] ^ (qzss ? g2[9] : g2[s1] ^ g2[s2]);
        code[static_cast<std::size_t>(i)] = chip ? -1 : 1;
        const int g1_feedback = g1[2] ^ g1[9];
        const int g2_feedback = g2[1] ^ g2[2] ^ g2[5] ^ g2[7] ^ g2[8] ^ g2[9];
        for (int k = 9; k > 0; --k) {
            g1[static_cast<std::size_t>(k)] = g1[static_cast<std::size_t>(k - 1)];
            g2[static_cast<std::size_t>(k)] = g2[static_cast<std::size_t>(k - 1)];
        }
        g1[0] = g1_feedback;
        g2[0] = g2_feedback;
    }
    return code;
}

// Data-bit membership of the six parity equations (1-based d indices) and
// which previous-word bit (29 or 30) seeds each, IS-GPS-200 Table 20-XIV.
struct ParityEquation {
    int seed;  // 29 or 30
    std::array<int, 15> bits;
    int count;
};

constexpr ParityEquation kParity[6] = {
    {29, {1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23}, 14},
    {30, {2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24}, 14},
    {29, {1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22}, 14},
    {30, {2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23}, 14},
    {30, {1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24}, 15},
    {29, {3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24}, 13},
};

std::array<uint8_t, 6> parityBits(const std::array<uint8_t, 24>& d, uint8_t d29_prev,
                                  uint8_t d30_prev) {
    std::array<uint8_t, 6> p{};
    for (int i = 0; i < 6; ++i) {
        uint8_t v = kParity[i].seed == 29 ? d29_prev : d30_prev;
        for (int k = 0; k < kParity[i].count; ++k) {
            v ^= d[static_cast<std::size_t>(kParity[i].bits[static_cast<std::size_t>(k)] - 1)];
        }
        p[static_cast<std::size_t>(i)] = v & 1U;
    }
    return p;
}

void putBits(std::array<uint8_t, 24>& d, int first, int count, uint32_t value) {
    for (int i = 0; i < count; ++i) {
        d[static_cast<std::size_t>(first + i)] =
            static_cast<uint8_t>((value >> (count - 1 - i)) & 1U);
    }
}

// Choose d23, d24 so that the encoded word ends in D29 = D30 = 0.
LnavWord encodeWithZeroTail(std::array<uint8_t, 24> d, uint8_t d29_prev, uint8_t d30_prev) {
    for (uint8_t t = 0; t < 4; ++t) {
        d[22] = (t >> 1) & 1U;
        d[23] = t & 1U;
        const LnavWord word = encodeLnavWord(d, d29_prev, d30_prev);
        if (word[28] == 0 && word[29] == 0) {
            return word;
        }
    }
    throw std::logic_error("LNAV word: no t bits give a zero parity tail");
}

}  // namespace

std::vector<int> caPrns(bool qzss) {
    std::vector<int> prns;
    for (int prn = 1; prn <= 32; ++prn) {
        prns.push_back(prn);
    }
    for (int prn = kFirstQzssPrn; qzss && prn <= kLastQzssPrn; ++prn) {
        if (kQzssG2Initial[prn - kFirstQzssPrn] != 0) {
            prns.push_back(prn);
        }
    }
    return prns;
}

SatelliteId caSatellite(int prn) {
    if (prn >= 1 && prn <= 32) {
        return SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(prn));
    }
    if (prn >= kFirstQzssPrn && prn <= kLastQzssPrn && kQzssG2Initial[prn - kFirstQzssPrn] != 0) {
        return SatelliteId(GNSSSystem::QZSS, static_cast<uint8_t>(prn - kFirstQzssPrn + 1));
    }
    return SatelliteId();
}

std::string caSatelliteName(int prn) {
    const SatelliteId sat = caSatellite(prn);
    const int number = sat.prn;
    return std::string(sat.system == GNSSSystem::QZSS ? "J" : "G") + (number < 10 ? "0" : "") +
           std::to_string(number);
}

int parseCaPrn(const std::string& text) {
    const bool letter = !text.empty() && (text[0] == 'G' || text[0] == 'J');
    const std::string digits = letter ? text.substr(1) : text;
    if (digits.empty() || digits.size() > 3 ||
        !std::all_of(digits.begin(), digits.end(), [](char c) { return c >= '0' && c <= '9'; })) {
        return 0;
    }
    int prn = std::stoi(digits);
    if (letter) {
        if (prn < 1 || prn > 32) {
            return 0;
        }
        prn += text[0] == 'J' ? kFirstQzssPrn - 1 : 0;
    }
    return caSatellite(prn).prn == 0 ? 0 : prn;
}

const std::array<int8_t, kCaCodeLength>& caCode(int prn) {
    if (caSatellite(prn).prn == 0) {
        throw std::out_of_range("C/A code: PRN must be 1-32, or 193-201 without 198");
    }
    static std::array<std::array<int8_t, kCaCodeLength>, kLastQzssPrn> codes;
    static std::once_flag once;
    std::call_once(once, [] {
        for (int p : caPrns(true)) {
            codes[static_cast<std::size_t>(p - 1)] = generateCaCode(p);
        }
    });
    return codes[static_cast<std::size_t>(prn - 1)];
}

LnavWord encodeLnavWord(const std::array<uint8_t, 24>& data, uint8_t d29_prev, uint8_t d30_prev) {
    LnavWord word{};
    for (int i = 0; i < 24; ++i) {
        word[static_cast<std::size_t>(i)] = (data[static_cast<std::size_t>(i)] ^ d30_prev) & 1U;
    }
    const auto p = parityBits(data, d29_prev, d30_prev);
    for (int i = 0; i < 6; ++i) {
        word[static_cast<std::size_t>(24 + i)] = p[static_cast<std::size_t>(i)];
    }
    return word;
}

bool checkLnavWord(const LnavWord& word, uint8_t d29_prev, uint8_t d30_prev,
                   std::array<uint8_t, 24>* data) {
    std::array<uint8_t, 24> d{};
    for (int i = 0; i < 24; ++i) {
        d[static_cast<std::size_t>(i)] = (word[static_cast<std::size_t>(i)] ^ d30_prev) & 1U;
    }
    const auto p = parityBits(d, d29_prev, d30_prev);
    for (int i = 0; i < 6; ++i) {
        if (p[static_cast<std::size_t>(i)] != word[static_cast<std::size_t>(24 + i)]) {
            return false;
        }
    }
    if (data != nullptr) {
        *data = d;
    }
    return true;
}

std::array<uint8_t, kLnavBitsPerSubframe> lnavSubframeBits(double subframe_start_tow) {
    const long long start = std::llround(subframe_start_tow);
    const long long tow_count_next = ((start / 6) + 1) % 100800;
    const int subframe_id = static_cast<int>((start / 6) % 5) + 1;

    std::array<uint8_t, kLnavBitsPerSubframe> bits{};
    uint8_t d29 = 0;
    uint8_t d30 = 0;
    for (int w = 0; w < 10; ++w) {
        std::array<uint8_t, 24> d{};
        LnavWord word;
        if (w == 0) {
            putBits(d, 0, 8, 0x8B);  // preamble 10001011
            word = encodeLnavWord(d, d29, d30);
        } else if (w == 1) {
            putBits(d, 0, 17, static_cast<uint32_t>(tow_count_next));
            putBits(d, 19, 3, static_cast<uint32_t>(subframe_id));
            word = encodeWithZeroTail(d, d29, d30);
        } else if (w == 9) {
            word = encodeWithZeroTail(d, d29, d30);
        } else {
            word = encodeLnavWord(d, d29, d30);
        }
        for (int i = 0; i < 30; ++i) {
            bits[static_cast<std::size_t>(w * 30 + i)] = word[static_cast<std::size_t>(i)];
        }
        d29 = word[28];
        d30 = word[29];
    }
    return bits;
}

int lnavDataBit(double tow) {
    const double subframe_start = std::floor(tow / kLnavSubframePeriodS) * kLnavSubframePeriodS;
    const int index = static_cast<int>(std::floor((tow - subframe_start) / kLnavBitPeriodS));
    const auto bits = lnavSubframeBits(subframe_start);
    return bits[static_cast<std::size_t>(std::clamp(index, 0, kLnavBitsPerSubframe - 1))] ? -1 : 1;
}

bool isPowerOfTwo(std::size_t n) { return n != 0 && (n & (n - 1)) == 0; }

void fft(std::vector<std::complex<float>>& data, bool inverse) {
    const std::size_t n = data.size();
    if (!isPowerOfTwo(n)) {
        throw std::invalid_argument("fft: size must be a power of two");
    }
    for (std::size_t i = 1, j = 0; i < n; ++i) {
        std::size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            std::swap(data[i], data[j]);
        }
    }
    for (std::size_t len = 2; len <= n; len <<= 1) {
        const double angle = 2.0 * M_PI / static_cast<double>(len) * (inverse ? 1.0 : -1.0);
        const std::complex<double> wlen(std::cos(angle), std::sin(angle));
        for (std::size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (std::size_t k = 0; k < len / 2; ++k) {
                const std::complex<float> u = data[i + k];
                const std::complex<float> v = data[i + k + len / 2] * std::complex<float>(w);
                data[i + k] = u + v;
                data[i + k + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
    if (inverse) {
        const float scale = 1.0f / static_cast<float>(n);
        for (auto& x : data) {
            x *= scale;
        }
    }
}

}  // namespace signal
}  // namespace libgnss
