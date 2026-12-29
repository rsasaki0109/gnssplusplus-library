#include <libgnss++/signal/beidou_b1c.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace libgnss {
namespace signal {
namespace {

constexpr int kBdtWeekZero = 1356;  // GPS week of BDT week 0
constexpr int kSubframe1Symbols = 72;
constexpr int kSubframe2Bits = 600;
constexpr int kSubframe3Bits = 264;
constexpr int kCrcBits = 24;
constexpr int kInterleaverRows = 36;
constexpr int kInterleaverColumns = 48;

/// Phase difference w and truncation point p of a truncated Weil code.
struct WeilParameters {
    int w;
    int p;
};

struct LdpcEntry {
    int column;
    int value;
};
using LdpcRow = LdpcEntry[4];  // the non-zero elements of a row

// BDS-SIS-ICD-B1C-1.0, Tables 5-2 to 5-4 (PRN 1-63), and the check matrices of
// sections 6.2.2.2 and 6.2.2.3.
constexpr WeilParameters kDataCodes[kB1cPrns] = {  // data component
    {2678, 699}, {4802, 694}, {958, 7318}, {859, 2127}, {3843, 715}, {2232, 6682}, {124, 7850}, {4352, 5495},
    {1816, 1162}, {1126, 7682}, {1860, 6792}, {4800, 9973}, {2267, 6596}, {424, 2092}, {4192, 19}, {4333, 10151},
    {2656, 6297}, {4148, 5766}, {243, 2359}, {1330, 7136}, {1593, 1706}, {1470, 2128}, {882, 6827}, {3202, 693},
    {5095, 9729}, {2546, 1620}, {1733, 6805}, {4795, 534}, {4577, 712}, {1627, 1929}, {3638, 5355}, {2553, 6139},
    {3646, 6339}, {1087, 1470}, {1843, 6867}, {216, 7851}, {2245, 1162}, {726, 7659}, {1966, 1156}, {670, 2672},
    {4130, 6043}, {53, 2862}, {4830, 180}, {182, 2663}, {2181, 6940}, {2006, 1645}, {1080, 1582}, {2288, 951},
    {2027, 6878}, {271, 7701}, {915, 1823}, {497, 2391}, {139, 2606}, {3693, 822}, {2054, 6403}, {4342, 239},
    {3342, 442}, {2592, 6769}, {1007, 2560}, {310, 2502}, {4203, 5072}, {455, 7268}, {4318, 341}};

constexpr WeilParameters kPilotCodes[kB1cPrns] = {  // pilot component
    {796, 7575}, {156, 2369}, {4198, 5688}, {3941, 539}, {1374, 2270}, {1338, 7306}, {1833, 6457}, {2521, 6254},
    {3175, 5644}, {168, 7119}, {2715, 1402}, {4408, 5557}, {3160, 5764}, {2796, 1073}, {459, 7001}, {3594, 5910},
    {4813, 10060}, {586, 2710}, {1428, 1546}, {2371, 6887}, {2285, 1883}, {3377, 5613}, {4965, 5062}, {3779, 1038},
    {4547, 10170}, {1646, 6484}, {1430, 1718}, {607, 2535}, {2118, 1158}, {4709, 526}, {1149, 7331}, {3283, 5844},
    {2473, 6423}, {1006, 6968}, {3670, 1280}, {1817, 1838}, {771, 1989}, {2173, 6468}, {740, 2091}, {1433, 1581},
    {2458, 1453}, {3459, 6252}, {2155, 7122}, {1205, 7711}, {413, 7216}, {874, 2113}, {2463, 1095}, {1106, 1628},
    {1590, 1713}, {3873, 6102}, {4026, 6123}, {4272, 6070}, {3556, 1115}, {128, 8047}, {1200, 6795}, {130, 2575},
    {4494, 53}, {1871, 1729}, {3073, 6388}, {4386, 682}, {4098, 5565}, {1923, 7160}, {1176, 2277}};

constexpr WeilParameters kSecondaryCodes[kB1cPrns] = {  // secondary code of the pilot
    {269, 1889}, {1448, 1268}, {1028, 1593}, {1324, 1186}, {822, 1239}, {5, 1930}, {155, 176}, {458, 1696},
    {310, 26}, {959, 1344}, {1238, 1271}, {1180, 1182}, {1288, 1381}, {334, 1604}, {885, 1333}, {1362, 1185},
    {181, 31}, {1648, 704}, {838, 1190}, {313, 1646}, {750, 1385}, {225, 113}, {1477, 860}, {309, 1656},
    {108, 1921}, {1457, 1173}, {149, 1928}, {322, 57}, {271, 150}, {576, 1214}, {1103, 1148}, {450, 1458},
    {399, 1519}, {241, 1635}, {1045, 1257}, {164, 1687}, {513, 1382}, {687, 1514}, {422, 1}, {303, 1583},
    {324, 1806}, {495, 1664}, {725, 1338}, {780, 1111}, {367, 1706}, {882, 1543}, {631, 1813}, {37, 228},
    {647, 2871}, {1043, 2884}, {24, 1823}, {120, 75}, {134, 11}, {136, 63}, {158, 1937}, {214, 22},
    {335, 1768}, {340, 1526}, {661, 1402}, {889, 1445}, {929, 1680}, {1002, 1290}, {1149, 1245}};

constexpr LdpcRow kLdpc200[100] = {
    {{11, 35}, {62, 13}, {102, 51}, {150, 60}}, {{4, 1}, {90, 44}, {131, 53}, {177, 24}},
    {{13, 15}, {57, 6}, {135, 1}, {198, 45}}, {{6, 30}, {58, 24}, {106, 1}, {158, 44}},
    {{10, 24}, {61, 1}, {101, 44}, {149, 30}}, {{17, 33}, {98, 42}, {151, 14}, {187, 24}},
    {{21, 30}, {83, 24}, {119, 1}, {153, 44}}, {{40, 1}, {53, 45}, {132, 15}, {159, 6}},
    {{34, 24}, {69, 1}, {125, 44}, {162, 53}}, {{23, 44}, {81, 53}, {117, 24}, {155, 1}},
    {{34, 1}, {82, 44}, {130, 53}, {182, 24}}, {{2, 45}, {54, 15}, {102, 6}, {154, 1}},
    {{36, 35}, {84, 13}, {120, 18}, {169, 60}}, {{28, 6}, {76, 1}, {124, 45}, {176, 15}},
    {{29, 1}, {85, 44}, {112, 30}, {165, 24}}, {{25, 30}, {66, 24}, {121, 1}, {174, 44}},
    {{35, 1}, {70, 44}, {126, 30}, {163, 24}}, {{35, 30}, {83, 24}, {131, 1}, {183, 44}},
    {{33, 35}, {81, 46}, {129, 56}, {181, 15}}, {{30, 44}, {78, 30}, {126, 24}, {178, 1}},
    {{1, 1}, {48, 44}, {143, 53}, {198, 24}}, {{41, 45}, {99, 15}, {147, 6}, {195, 1}},
    {{37, 51}, {91, 60}, {139, 35}, {187, 13}}, {{16, 44}, {97, 53}, {150, 24}, {186, 1}},
    {{38, 24}, {88, 1}, {136, 44}, {184, 30}}, {{9, 1}, {60, 44}, {100, 53}, {148, 24}},
    {{47, 1}, {95, 45}, {138, 15}, {191, 6}}, {{24, 44}, {65, 53}, {120, 24}, {173, 1}},
    {{8, 24}, {60, 1}, {108, 44}, {160, 30}}, {{39, 24}, {87, 1}, {123, 44}, {168, 53}},
    {{46, 33}, {94, 42}, {137, 14}, {190, 24}}, {{31, 24}, {87, 1}, {114, 44}, {167, 53}},
    {{19, 1}, {96, 45}, {149, 15}, {185, 6}}, {{23, 24}, {75, 1}, {119, 44}, {175, 30}},
    {{24, 30}, {93, 24}, {111, 1}, {182, 44}}, {{1, 27}, {53, 28}, {101, 30}, {153, 31}},
    {{18, 30}, {70, 24}, {114, 1}, {170, 44}}, {{25, 45}, {94, 15}, {108, 6}, {183, 1}},
    {{36, 53}, {90, 24}, {138, 1}, {186, 44}}, {{45, 44}, {93, 53}, {136, 24}, {189, 1}},
    {{37, 1}, {85, 44}, {121, 30}, {170, 24}}, {{32, 38}, {80, 23}, {128, 22}, {180, 7}},
    {{10, 53}, {62, 24}, {110, 1}, {162, 44}}, {{41, 5}, {54, 33}, {133, 42}, {156, 14}},
    {{9, 6}, {61, 1}, {109, 45}, {161, 15}}, {{40, 1}, {98, 44}, {146, 30}, {194, 24}},
    {{31, 6}, {79, 1}, {127, 45}, {179, 15}}, {{5, 29}, {91, 28}, {128, 30}, {178, 31}},
    {{11, 44}, {63, 30}, {111, 24}, {163, 1}}, {{47, 24}, {74, 1}, {141, 44}, {189, 30}},
    {{0, 1}, {51, 45}, {142, 15}, {197, 6}}, {{51, 35}, {79, 46}, {146, 56}, {195, 15}},
    {{6, 24}, {88, 1}, {129, 44}, {179, 30}}, {{44, 45}, {92, 15}, {139, 6}, {188, 1}},
    {{15, 24}, {67, 1}, {105, 44}, {167, 53}}, {{14, 45}, {66, 15}, {104, 6}, {166, 1}},
    {{2, 1}, {49, 44}, {140, 30}, {199, 24}}, {{16, 42}, {68, 36}, {112, 12}, {168, 57}},
    {{42, 1}, {96, 45}, {144, 15}, {192, 6}}, {{20, 1}, {72, 44}, {116, 30}, {172, 24}},
    {{46, 53}, {73, 24}, {140, 1}, {188, 44}}, {{26, 1}, {67, 45}, {122, 15}, {175, 6}},
    {{39, 30}, {89, 1}, {137, 44}, {185, 7}}, {{33, 24}, {68, 1}, {124, 44}, {161, 53}},
    {{27, 53}, {64, 24}, {123, 1}, {172, 44}}, {{3, 1}, {50, 44}, {141, 30}, {196, 24}},
    {{0, 44}, {52, 53}, {100, 24}, {152, 1}}, {{19, 6}, {71, 1}, {115, 45}, {171, 15}},
    {{20, 54}, {82, 7}, {118, 38}, {152, 23}}, {{26, 53}, {95, 24}, {109, 1}, {180, 44}},
    {{18, 44}, {99, 30}, {148, 24}, {184, 1}}, {{3, 1}, {55, 44}, {103, 53}, {155, 24}},
    {{30, 6}, {86, 1}, {113, 45}, {166, 15}}, {{32, 38}, {71, 49}, {127, 11}, {160, 17}},
    {{49, 1}, {77, 44}, {144, 53}, {193, 24}}, {{22, 45}, {80, 15}, {116, 6}, {154, 1}},
    {{44, 6}, {75, 1}, {142, 45}, {190, 15}}, {{7, 1}, {89, 45}, {130, 15}, {176, 6}},
    {{4, 17}, {56, 38}, {104, 49}, {156, 11}}, {{50, 30}, {78, 24}, {145, 1}, {194, 44}},
    {{7, 1}, {59, 45}, {107, 15}, {159, 6}}, {{12, 57}, {64, 25}, {106, 9}, {164, 41}},
    {{14, 6}, {58, 1}, {132, 45}, {199, 15}}, {{8, 1}, {63, 45}, {103, 15}, {151, 6}},
    {{17, 53}, {69, 24}, {113, 1}, {169, 44}}, {{13, 24}, {65, 1}, {107, 44}, {165, 30}},
    {{29, 26}, {77, 22}, {125, 14}, {177, 2}}, {{21, 6}, {73, 1}, {117, 45}, {173, 15}},
    {{12, 30}, {56, 24}, {134, 1}, {197, 44}}, {{28, 44}, {84, 30}, {115, 24}, {164, 1}},
    {{48, 41}, {76, 16}, {147, 29}, {192, 51}}, {{43, 1}, {52, 45}, {135, 15}, {158, 6}},
    {{15, 24}, {59, 1}, {133, 44}, {196, 53}}, {{38, 1}, {86, 45}, {122, 15}, {171, 6}},
    {{45, 44}, {72, 53}, {143, 24}, {191, 1}}, {{5, 1}, {57, 44}, {105, 53}, {157, 24}},
    {{22, 42}, {74, 47}, {118, 37}, {174, 32}}, {{43, 24}, {97, 1}, {145, 44}, {193, 53}},
    {{42, 44}, {55, 30}, {134, 24}, {157, 1}}, {{27, 53}, {92, 24}, {110, 1}, {181, 44}}};

constexpr LdpcRow kLdpc88[44] = {
    {{14, 30}, {35, 24}, {56, 1}, {70, 44}}, {{1, 51}, {27, 60}, {45, 35}, {54, 13}},
    {{2, 6}, {26, 1}, {61, 45}, {79, 15}}, {{12, 24}, {38, 1}, {52, 44}, {68, 53}},
    {{17, 1}, {39, 44}, {44, 53}, {75, 24}}, {{17, 13}, {43, 18}, {67, 60}, {81, 35}},
    {{0, 44}, {37, 53}, {70, 24}, {86, 1}}, {{18, 15}, {28, 35}, {67, 46}, {85, 56}},
    {{1, 44}, {36, 30}, {71, 24}, {87, 1}}, {{12, 33}, {37, 42}, {57, 14}, {83, 5}},
    {{7, 45}, {25, 15}, {51, 6}, {60, 1}}, {{11, 24}, {29, 1}, {55, 44}, {73, 30}},
    {{23, 18}, {41, 15}, {63, 32}, {87, 61}}, {{9, 45}, {33, 15}, {59, 6}, {77, 1}},
    {{23, 44}, {43, 30}, {58, 24}, {77, 1}}, {{9, 61}, {35, 47}, {49, 20}, {72, 8}},
    {{22, 45}, {40, 15}, {62, 6}, {86, 1}}, {{5, 39}, {31, 36}, {49, 34}, {75, 33}},
    {{0, 53}, {26, 24}, {44, 1}, {55, 44}}, {{16, 15}, {38, 6}, {45, 1}, {74, 45}},
    {{6, 34}, {31, 3}, {51, 55}, {80, 9}}, {{3, 1}, {27, 44}, {60, 30}, {78, 24}},
    {{13, 40}, {39, 32}, {53, 61}, {69, 18}}, {{2, 15}, {20, 6}, {46, 1}, {68, 45}},
    {{4, 1}, {30, 45}, {48, 15}, {74, 6}}, {{19, 34}, {21, 33}, {63, 45}, {64, 36}},
    {{19, 53}, {29, 24}, {66, 1}, {84, 44}}, {{3, 24}, {21, 1}, {47, 44}, {69, 53}},
    {{4, 44}, {40, 35}, {53, 31}, {84, 50}}, {{10, 1}, {28, 44}, {54, 53}, {72, 24}},
    {{8, 30}, {34, 24}, {48, 1}, {73, 44}}, {{15, 44}, {33, 35}, {47, 61}, {79, 50}},
    {{14, 6}, {32, 1}, {46, 45}, {78, 15}}, {{15, 53}, {34, 24}, {57, 1}, {71, 44}},
    {{6, 30}, {24, 24}, {50, 1}, {61, 44}}, {{22, 1}, {42, 44}, {59, 53}, {76, 24}},
    {{11, 55}, {25, 9}, {65, 34}, {82, 3}}, {{13, 15}, {36, 6}, {56, 1}, {82, 45}},
    {{10, 37}, {24, 32}, {64, 52}, {83, 47}}, {{5, 12}, {41, 25}, {52, 36}, {85, 14}},
    {{7, 24}, {30, 1}, {50, 44}, {81, 30}}, {{8, 2}, {32, 50}, {58, 22}, {76, 14}},
    {{16, 15}, {42, 6}, {66, 1}, {80, 45}}, {{18, 1}, {20, 44}, {62, 53}, {65, 24}}};

/// The Weil codes of length N from the Legendre sequence, cut to `Length`.
template <int N, std::size_t Length>
std::vector<std::array<int8_t, Length>> weilCodes(const WeilParameters (&parameters)[kB1cPrns]) {
    std::vector<uint8_t> legendre(N, 0);
    for (int x = 1; x < N; ++x) {
        legendre[static_cast<std::size_t>(x * x % N)] = 1;
    }
    std::vector<std::array<int8_t, Length>> codes(kB1cPrns);
    for (std::size_t s = 0; s < codes.size(); ++s) {
        for (std::size_t i = 0; i < Length; ++i) {
            const int k = (static_cast<int>(i) + parameters[s].p - 1) % N;
            const int chip = legendre[static_cast<std::size_t>(k)] ^
                             legendre[static_cast<std::size_t>((k + parameters[s].w) % N)];
            codes[s][i] = chip ? -1 : 1;
        }
    }
    return codes;
}

std::size_t prnIndex(int prn) {
    if (prn < 1 || prn > kB1cPrns) {
        throw std::out_of_range("BeiDou B1C code: PRN must be 1-63");
    }
    return static_cast<std::size_t>(prn - 1);
}

/// Multiplication in GF(64), primitive polynomial 1 + x + x^6.
uint8_t multiply(unsigned a, unsigned b) {
    unsigned product = 0;
    for (; b != 0; b >>= 1) {
        if (b & 1U) {
            product ^= a;
        }
        a <<= 1;
        if (a & 0x40U) {
            a ^= 0x43U;
        }
    }
    return static_cast<uint8_t>(product);
}

uint8_t inverse(uint8_t a) {
    uint8_t result = 1;  // a^62
    for (int i = 0; i < 62; ++i) {
        result = multiply(result, a);
    }
    return result;
}

using Matrix = std::vector<std::vector<uint8_t>>;

/// H = [H1, H2] -> H2^-1 H1: the check symbols are this matrix times the message.
template <std::size_t N>
Matrix checkMatrix(const LdpcRow (&rows)[N]) {
    Matrix h(N, std::vector<uint8_t>(2 * N, 0));
    for (std::size_t i = 0; i < N; ++i) {
        for (const LdpcEntry& entry : rows[i]) {
            h[i][static_cast<std::size_t>(entry.column)] = static_cast<uint8_t>(entry.value);
        }
    }
    for (std::size_t c = 0; c < N; ++c) {
        std::size_t pivot = c;
        while (pivot < N && h[pivot][N + c] == 0) {
            ++pivot;
        }
        if (pivot == N) {
            throw std::logic_error("BeiDou B1C: singular LDPC check matrix");
        }
        std::swap(h[c], h[pivot]);
        const uint8_t scale = inverse(h[c][N + c]);
        for (uint8_t& v : h[c]) {
            v = multiply(v, scale);
        }
        for (std::size_t i = 0; i < N; ++i) {
            const uint8_t factor = h[i][N + c];
            if (i == c || factor == 0) {
                continue;
            }
            for (std::size_t j = 0; j < 2 * N; ++j) {
                h[i][j] ^= multiply(h[c][j], factor);
            }
        }
    }
    return h;
}

/// Shift register of the BCH codes: the `k` bits of `value`, MSB first, then
/// each bit from the `k` before it. Bit i of `taps` takes the i-th oldest.
void bch(unsigned value, int k, unsigned taps, int length, uint8_t* out) {
    for (int i = 0; i < length; ++i) {
        if (i < k) {
            out[i] = static_cast<uint8_t>((value >> (k - 1 - i)) & 1U);
            continue;
        }
        out[i] = 0;
        for (int j = 0; j < k; ++j) {
            out[i] ^= static_cast<uint8_t>((taps >> j) & 1U) & out[i - k + j];
        }
    }
}

/// BCH(21,6) of the PRN and BCH(51,8) of the seconds of hour (in 18 s).
std::array<uint8_t, kSubframe1Symbols> subframe1(int prn, unsigned soh) {
    std::array<uint8_t, kSubframe1Symbols> out{};
    bch(static_cast<unsigned>(prn), 6, 0x17U, 21, out.data());
    bch(soh, 8, 0x9FU, 51, out.data() + 21);
    return out;
}

/// CRC-24Q of single bits.
uint32_t crc24(const std::vector<uint8_t>& bits, int count) {
    uint32_t crc = 0;
    for (int i = 0; i < count; ++i) {
        const uint32_t top = ((crc >> 23) ^ bits[static_cast<std::size_t>(i)]) & 1U;
        crc = (crc << 1) & 0xFFFFFFU;
        if (top != 0) {
            crc ^= 0x864CFBU;
        }
    }
    return crc;
}

void putBits(std::vector<uint8_t>& bits, int first, int count, unsigned value) {
    for (int i = 0; i < count; ++i) {
        bits[static_cast<std::size_t>(first + i)] =
            static_cast<uint8_t>((value >> (count - 1 - i)) & 1U);
    }
}

unsigned getBits(const std::vector<uint8_t>& bits, int first, int count) {
    unsigned value = 0;
    for (int i = 0; i < count; ++i) {
        value = (value << 1) | bits[static_cast<std::size_t>(first + i)];
    }
    return value;
}

/// Add the CRC in the last 24 bits and encode, six bits per symbol.
std::vector<uint8_t> encodeSubframe(std::vector<uint8_t> bits) {
    const int covered = static_cast<int>(bits.size()) - kCrcBits;
    putBits(bits, covered, kCrcBits, crc24(bits, covered));
    std::vector<uint8_t> message;
    for (int i = 0; i < static_cast<int>(bits.size()); i += 6) {
        message.push_back(static_cast<uint8_t>(getBits(bits, i, 6)));
    }
    std::vector<uint8_t> coded(2 * bits.size());
    const auto symbols = encodeB1cLdpc(message);
    for (std::size_t i = 0; i < symbols.size(); ++i) {
        putBits(coded, static_cast<int>(6 * i), 6, symbols[i]);
    }
    return coded;
}

/// Where a coded bit of subframe 2 or 3 is sent in the frame. The interleaver
/// is written by rows, two of subframe 2 and one of subframe 3 eleven times and
/// then three of subframe 2, and read by columns.
int framePosition(int subframe, int bit) {
    const int row_in_subframe = bit / kInterleaverColumns;
    const int column = bit % kInterleaverColumns;
    const int row = subframe == 3     ? 3 * row_in_subframe + 2
                    : row_in_subframe < 22 ? row_in_subframe / 2 * 3 + row_in_subframe % 2
                                           : row_in_subframe + 11;
    return kSubframe1Symbols + column * kInterleaverRows + row;
}

}  // namespace

const std::array<int8_t, kB1cCodeLength>& b1cDataCode(int prn) {
    static const auto codes = weilCodes<10243, kB1cCodeLength>(kDataCodes);
    return codes[prnIndex(prn)];
}

const std::array<int8_t, kB1cCodeLength>& b1cPilotCode(int prn) {
    static const auto codes = weilCodes<10243, kB1cCodeLength>(kPilotCodes);
    return codes[prnIndex(prn)];
}

const std::array<int8_t, kB1cFrameSymbols>& b1cSecondaryCode(int prn) {
    static const auto codes = weilCodes<3607, kB1cFrameSymbols>(kSecondaryCodes);
    return codes[prnIndex(prn)];
}

std::vector<uint8_t> encodeB1cLdpc(const std::vector<uint8_t>& message) {
    static const Matrix checks200 = checkMatrix(kLdpc200);
    static const Matrix checks88 = checkMatrix(kLdpc88);
    if (message.size() != checks200.size() && message.size() != checks88.size()) {
        throw std::invalid_argument("BeiDou B1C LDPC: the message must have 100 or 44 symbols");
    }
    std::vector<uint8_t> out = message;
    for (const auto& row : message.size() == checks200.size() ? checks200 : checks88) {
        uint8_t check = 0;
        for (std::size_t j = 0; j < message.size(); ++j) {
            check ^= multiply(row[j], message[j]);
        }
        out.push_back(check);
    }
    return out;
}

B1cFrame b1cFrameSymbols(int prn, int week, double tow) {
    long long t = std::llround(tow - kGpsMinusBdtS);
    long long bdt_week = static_cast<long long>(week) - kBdtWeekZero;
    while (t < 0) {
        t += 604800;
        --bdt_week;
    }
    bdt_week += t / 604800;
    t %= 604800;

    std::vector<uint8_t> second(kSubframe2Bits, 0);
    putBits(second, 0, 13, static_cast<unsigned>(((bdt_week % 8192) + 8192) % 8192));
    putBits(second, 13, 8, static_cast<unsigned>(t / 3600));
    std::vector<uint8_t> third(kSubframe3Bits, 0);
    putBits(third, 0, 6, 1);  // page type 1
    putBits(third, 6, 2, 1);  // health: unhealthy or in test

    B1cFrame out{};
    const auto first = subframe1(prn, static_cast<unsigned>(t % 3600 / 18));
    std::copy(first.begin(), first.end(), out.begin());
    for (int subframe : {2, 3}) {
        const auto coded = encodeSubframe(subframe == 2 ? second : third);
        for (std::size_t i = 0; i < coded.size(); ++i) {
            out[static_cast<std::size_t>(framePosition(subframe, static_cast<int>(i)))] = coded[i];
        }
    }
    return out;
}

std::optional<B1cTime> decodeB1cFrame(int prn, const float* soft) {
    // The best of the 200 codewords of subframe 1, and well ahead of the others.
    int soh = -1;
    int best = 0;
    for (int candidate = 0; candidate < 200; ++candidate) {
        const auto symbols = subframe1(prn, static_cast<unsigned>(candidate));
        int agree = 0;
        for (std::size_t i = 0; i < symbols.size(); ++i) {
            agree += (soft[i] < 0.0f) == (symbols[i] == 1) ? 1 : 0;
        }
        if (agree > best) {
            best = agree;
            soh = candidate;
        }
    }
    if (best < kSubframe1Symbols - 8) {
        return std::nullopt;
    }
    std::vector<uint8_t> bits(kSubframe2Bits);
    for (int i = 0; i < kSubframe2Bits; ++i) {
        bits[static_cast<std::size_t>(i)] = soft[framePosition(2, i)] < 0.0f ? 1 : 0;
    }
    constexpr int kCovered = kSubframe2Bits - kCrcBits;
    const int hour = static_cast<int>(getBits(bits, 13, 8));
    if (crc24(bits, kCovered) != getBits(bits, kCovered, kCrcBits) || hour >= 168) {
        return std::nullopt;
    }
    B1cTime time;
    time.week = kBdtWeekZero + static_cast<int>(getBits(bits, 0, 13));
    time.tow = hour * 3600.0 + soh * kB1cFramePeriodS + kGpsMinusBdtS;
    if (time.tow >= 604800.0) {
        time.tow -= 604800.0;
        ++time.week;
    }
    return time;
}

}  // namespace signal
}  // namespace libgnss
