#include <libgnss++/signal/galileo_e1.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace libgnss {
namespace signal {
namespace {

#include "../../third_party/galileo-e1-codes/galileo_e1_codes.inc"

constexpr int kE1Satellites = 36;
constexpr int kInavColumns = 30;
constexpr int kInavRows = 8;
constexpr std::array<uint8_t, 10> kInavSync = {0, 1, 0, 1, 1, 0, 0, 0, 0, 0};
constexpr int kInavCrcBits = 196;  // of the even and the odd part
// Secondary synchronisation patterns, by the page start modulo 6 s: 1, 3, 5 s.
constexpr std::array<unsigned, 3> kInavSsp = {0x04, 0x2B, 0x2F};

using CodeTable = std::array<std::array<int8_t, kE1CodeLength>, kE1Satellites>;

CodeTable decodeCodes(const char* const (&hex)[kE1Satellites]) {
    CodeTable table{};
    for (std::size_t s = 0; s < table.size(); ++s) {
        for (std::size_t i = 0; i < table[s].size(); ++i) {
            const char c = hex[s][i / 4];
            const int digit = c <= '9' ? c - '0' : c - 'A' + 10;
            table[s][i] = (digit >> (3 - i % 4)) & 1 ? -1 : 1;
        }
    }
    return table;
}

std::size_t e1Index(int svid) {
    if (svid < 1 || svid > kE1Satellites) {
        throw std::out_of_range("Galileo E1 code: SVID must be 1-36");
    }
    return static_cast<std::size_t>(svid - 1);
}

int parity(unsigned v) {
    int p = 0;
    for (; v != 0; v &= v - 1) {
        p ^= 1;
    }
    return p;
}

/// The two coded symbols for `reg`: the new bit (bit 6) and the six before it.
std::array<uint8_t, 2> convolve(unsigned reg) {
    return {static_cast<uint8_t>(parity(reg & 0171U)),
            static_cast<uint8_t>(parity(reg & 0133U) ^ 1)};
}

/// CRC-24Q of single bits.
uint32_t crc24(const uint8_t* bits, int count) {
    uint32_t crc = 0;
    for (int i = 0; i < count; ++i) {
        const uint32_t top = ((crc >> 23) ^ bits[i]) & 1U;
        crc = (crc << 1) & 0xFFFFFFU;
        if (top != 0) {
            crc ^= 0x864CFBU;
        }
    }
    return crc;
}

template <std::size_t N>
void putBits(std::array<uint8_t, N>& bits, std::size_t first, int count, unsigned value) {
    for (int i = 0; i < count; ++i) {
        bits[first + static_cast<std::size_t>(i)] =
            static_cast<uint8_t>((value >> (count - 1 - i)) & 1U);
    }
}

unsigned getBits(const uint8_t* bits, int first, int count) {
    unsigned value = 0;
    for (int i = 0; i < count; ++i) {
        value = (value << 1) | bits[first + i];
    }
    return value;
}

}  // namespace

const std::array<int8_t, kE1CodeLength>& e1bCode(int svid) {
    static const CodeTable codes = decodeCodes(kGalileoE1bCodeHex);
    return codes[e1Index(svid)];
}

const std::array<int8_t, kE1CodeLength>& e1cCode(int svid) {
    static const CodeTable codes = decodeCodes(kGalileoE1cCodeHex);
    return codes[e1Index(svid)];
}

const std::array<int8_t, kE1SecondaryLength>& e1SecondaryCode() {
    static const std::array<int8_t, kE1SecondaryLength> code = [] {
        std::array<int8_t, kE1SecondaryLength> chips{};
        for (std::size_t i = 0; i < chips.size(); ++i) {
            chips[i] = (0x380AD90U >> (27 - i)) & 1U ? -1 : 1;  // 25 chips, 3 filled zeros
        }
        return chips;
    }();
    return code;
}

InavSymbols encodeInavPart(const InavPart& bits) {
    InavSymbols out{};
    unsigned reg = 0;
    for (std::size_t i = 0; i < bits.size(); ++i) {
        reg = (reg >> 1) | (static_cast<unsigned>(bits[i]) << 6);
        const auto pair = convolve(reg);
        for (std::size_t b = 0; b < 2; ++b) {
            // Written column by column, read row by row.
            const std::size_t k = 2 * i + b;
            out[(k % kInavRows) * kInavColumns + k / kInavRows] = pair[b];
        }
    }
    return out;
}

InavPart decodeInavPart(const float* soft) {
    constexpr int kStates = 64;
    InavPart bits{};
    std::array<float, kStates> metric;
    metric.fill(-std::numeric_limits<float>::infinity());
    metric[0] = 0.0f;
    std::array<std::array<uint8_t, kStates>, std::tuple_size<InavPart>::value> from{};
    for (std::size_t i = 0; i < bits.size(); ++i) {
        std::array<float, kStates> next;
        next.fill(-std::numeric_limits<float>::infinity());
        std::array<float, 2> value{};
        for (std::size_t b = 0; b < 2; ++b) {
            const std::size_t k = 2 * i + b;
            value[b] = soft[(k % kInavRows) * kInavColumns + k / kInavRows];
        }
        for (unsigned state = 0; state < kStates; ++state) {
            for (unsigned bit = 0; bit < 2; ++bit) {
                const unsigned reg = state | (bit << 6);
                const auto pair = convolve(reg);
                const float m = metric[state] + (pair[0] ? -value[0] : value[0]) +
                                (pair[1] ? -value[1] : value[1]);
                const unsigned to = reg >> 1;
                if (m > next[to]) {
                    next[to] = m;
                    from[i][to] = static_cast<uint8_t>(state);
                }
            }
        }
        metric = next;
    }
    unsigned state = 0;  // the tail bits end in the zero state
    for (std::size_t i = bits.size(); i-- > 0;) {
        bits[i] = static_cast<uint8_t>(state >> 5);  // the bit that led here
        state = from[i][state];
    }
    return bits;
}

std::array<uint8_t, kInavSymbolsPerPage> inavPageSymbols(int week, double tow,
                                                         const std::array<uint8_t, 128>* content) {
    long long t = std::llround(tow);
    long long gst_week = static_cast<long long>(week) - 1024;
    while (t < 0) {
        t += 604800;
        --gst_week;
    }
    gst_week += t / 604800;
    t %= 604800;

    std::array<uint8_t, 128> word{};  // type 0
    putBits(word, 6, 2, 2);           // "10": the time is valid
    putBits(word, 96, 12, static_cast<unsigned>(((gst_week % 4096) + 4096) % 4096));
    putBits(word, 108, 20, static_cast<unsigned>(t));
    if (content != nullptr) {
        word = *content;
    }

    InavPart even{};  // even/odd 0, page type 0, data (1/2), tail
    std::copy(word.begin(), word.begin() + 112, even.begin() + 2);
    InavPart odd{};  // even/odd 1, page type 0, data (2/2), OSNMA, SAR, spare, CRC, SSP, tail
    odd[0] = 1;
    std::copy(word.begin() + 112, word.end(), odd.begin() + 2);
    std::array<uint8_t, kInavCrcBits> covered{};
    std::copy(even.begin(), even.begin() + 114, covered.begin());
    std::copy(odd.begin(), odd.begin() + 82, covered.begin() + 114);
    putBits(odd, 82, 24, crc24(covered.data(), kInavCrcBits));
    putBits(odd, 106, 8, kInavSsp[static_cast<std::size_t>(t % 6 / 2)]);

    std::array<uint8_t, kInavSymbolsPerPage> out{};
    auto it = out.begin();
    for (const InavPart* part : {&even, &odd}) {
        it = std::copy(kInavSync.begin(), kInavSync.end(), it);
        const auto symbols = encodeInavPart(*part);
        it = std::copy(symbols.begin(), symbols.end(), it);
    }
    return out;
}

std::optional<InavPage> decodeInavPage(const float* soft) {
    int agree = 0;
    for (int part = 0; part < 2; ++part) {
        for (std::size_t i = 0; i < kInavSync.size(); ++i) {
            const float v = soft[static_cast<std::size_t>(part * kInavSymbolsPerPart) + i];
            agree += (v < 0.0f) == (kInavSync[i] == 1) ? 1 : -1;
        }
    }
    const int all = 2 * static_cast<int>(kInavSync.size());
    if (std::abs(agree) != all) {
        return std::nullopt;
    }
    InavPage page;
    page.inverted = agree < 0;
    std::array<uint8_t, kInavCrcBits + 24> covered{};
    for (int part = 0; part < 2; ++part) {
        std::array<float, std::tuple_size<InavSymbols>::value> values{};
        for (std::size_t i = 0; i < values.size(); ++i) {
            const float v = soft[static_cast<std::size_t>(part * kInavSymbolsPerPart) +
                                 kInavSync.size() + i];
            values[i] = page.inverted ? -v : v;
        }
        const InavPart bits = decodeInavPart(values.data());
        if (bits[0] != part || bits[1] != 0) {
            return std::nullopt;  // the odd part first, or an alert page
        }
        if (part == 0) {
            page.even = bits;
            std::copy(bits.begin(), bits.begin() + 114, covered.begin());
        } else {
            page.odd = bits;
            std::copy(bits.begin(), bits.begin() + 106, covered.begin() + 114);
        }
    }
    if (crc24(covered.data(), kInavCrcBits) != getBits(covered.data(), kInavCrcBits, 24)) {
        return std::nullopt;
    }
    std::array<uint8_t, 128> word{};
    std::copy(covered.begin() + 2, covered.begin() + 114, word.begin());
    std::copy(covered.begin() + 116, covered.begin() + 132, word.begin() + 112);
    const auto ssp = std::find(kInavSsp.begin(), kInavSsp.end(), getBits(page.odd.data(), 106, 8));
    if (ssp != kInavSsp.end()) {
        page.tow_mod6 = static_cast<int>(ssp - kInavSsp.begin()) * 2 + 1;
    }
    const unsigned type = getBits(word.data(), 0, 6);
    if (type == 5 || (type == 0 && getBits(word.data(), 6, 2) == 2)) {
        const int first = type == 5 ? 73 : 96;
        const int tow = static_cast<int>(getBits(word.data(), first + 12, 20));
        if (tow < 604800) {
            page.gst_week = static_cast<int>(getBits(word.data(), first, 12));
            page.tow = tow;
        }
    }
    return page;
}

}  // namespace signal
}  // namespace libgnss
