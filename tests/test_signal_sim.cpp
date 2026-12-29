#include <gtest/gtest.h>

#include <libgnss++/algorithms/canyon_positioning.hpp>
#include <libgnss++/algorithms/carrier_track.hpp>
#include <libgnss++/algorithms/carrier_velocity.hpp>
#include <libgnss++/algorithms/city_particle_filter.hpp>
#include <libgnss++/algorithms/code_differential.hpp>
#include <libgnss++/algorithms/spp.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/signals.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/models/urban_canyon.hpp>
#include <libgnss++/signal/beidou_b1c.hpp>
#include <libgnss++/signal/galileo_e1.hpp>
#include <libgnss++/signal/gps_l1ca.hpp>
#include <libgnss++/signal/l1_satellites.hpp>
#include <libgnss++/signal/nav_message.hpp>
#include <libgnss++/algorithms/phase_coherence.hpp>
#include <libgnss++/signal/receiver_model.hpp>
#include <libgnss++/signal/signal_simulator.hpp>
#include <libgnss++/signal/software_receiver.hpp>
#include <libgnss++/signal/interference_filter.hpp>
#include <libgnss++/signal/spoofing_monitor.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <vector>

using namespace libgnss;
using namespace libgnss::signal;

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string fixturePath(const std::string& name) {
    return std::string(GNSSPP_SOURCE_DIR) + "/tests/fixtures/signal_sim/" + name;
}

NavigationData loadNav() {
    NavigationData nav;
    io::RINEXReader reader;
    EXPECT_TRUE(reader.open(fixturePath("base.nav")));
    EXPECT_TRUE(reader.readNavigationData(nav));
    return nav;
}

Vector3d tokyoEcef() {
    return geodetic2ecef(35.6812 * kPi / 180.0, 139.7671 * kPi / 180.0, 40.0);
}

int firstTenChipsOctal(int prn) {
    const auto& code = caCode(prn);
    int value = 0;
    for (int i = 0; i < 10; ++i) {
        value = (value << 1) | (code[static_cast<std::size_t>(i)] < 0 ? 1 : 0);
    }
    return value;
}

}  // namespace

TEST(SignalGpsL1Ca, CaCodeFirstChipsMatchIsGps200) {
    // IS-GPS-200 Table 3-Ia, "first 10 chips" in octal.
    const std::map<int, int> expected = {{1, 01440}, {2, 01620}, {3, 01710}, {4, 01744},
                                         {5, 01133}, {6, 01455}, {7, 01131}, {8, 01454},
                                         {9, 01626}, {10, 01504}};
    for (const auto& [prn, octal] : expected) {
        EXPECT_EQ(firstTenChipsOctal(prn), octal) << "PRN " << prn;
    }
    EXPECT_THROW(caCode(0), std::out_of_range);
    EXPECT_THROW(caCode(33), std::out_of_range);
}

TEST(SignalGpsL1Ca, QzssCodesMatchIsQzssPnt) {
    // IS-QZSS-PNT Table 3.2.2-1: G2 delay in chips and first 10 chips in octal.
    const std::map<int, std::pair<int, int>> expected = {
        {193, {339, 00727}}, {194, {208, 00170}}, {195, {711, 00030}}, {196, {189, 00472}},
        {197, {263, 01237}}, {199, {663, 01050}}, {200, {942, 01630}}, {201, {173, 00571}}};
    // G1 and G2 as sequences, G2 delayed: a second way to the same code.
    std::array<int, kCaCodeLength> g1{};
    std::array<int, kCaCodeLength> g2{};
    for (int i = 0; i < kCaCodeLength; ++i) {
        const auto at = [i](const std::array<int, kCaCodeLength>& g, int back) {
            return g[static_cast<std::size_t>(i - back)];
        };
        g1[static_cast<std::size_t>(i)] = i < 10 ? 1 : at(g1, 3) ^ at(g1, 10);
        g2[static_cast<std::size_t>(i)] =
            i < 10 ? 1 : at(g2, 2) ^ at(g2, 3) ^ at(g2, 6) ^ at(g2, 8) ^ at(g2, 9) ^ at(g2, 10);
    }
    for (const auto& [prn, values] : expected) {
        EXPECT_EQ(firstTenChipsOctal(prn), values.second) << "PRN " << prn;
        const auto& code = caCode(prn);
        int wrong = 0;
        for (int i = 0; i < kCaCodeLength; ++i) {
            const int j = (i - values.first + kCaCodeLength) % kCaCodeLength;
            const int chip = g1[static_cast<std::size_t>(i)] ^ g2[static_cast<std::size_t>(j)];
            wrong += code[static_cast<std::size_t>(i)] != (chip ? -1 : 1);
        }
        EXPECT_EQ(wrong, 0) << "PRN " << prn;
    }
    EXPECT_EQ(l1Prns(false, false).size(), 32u);
    EXPECT_EQ(l1Prns(true, false).size(), 32u + expected.size());
    EXPECT_EQ(l1Prns(false, true).size(), 32u + 36u);
    EXPECT_EQ(l1Prns(false, false, true).size(), 32u + 32u);
    EXPECT_THROW(caCode(198), std::out_of_range);  // non-standard code
    EXPECT_THROW(caCode(202), std::out_of_range);
}

TEST(SignalGalileoE1, CodesAndSecondaryCode) {
    // OS SIS ICD: the first hexadecimal digits of code 1 (F5D7, B393) and
    // CS25_1 = 0011100000001010110110010.
    const auto first16 = [](const std::array<int8_t, kE1CodeLength>& code) {
        int value = 0;
        for (std::size_t i = 0; i < 16; ++i) {
            value = (value << 1) | (code[i] < 0 ? 1 : 0);
        }
        return value;
    };
    EXPECT_EQ(first16(e1bCode(1)), 0xF5D7);
    EXPECT_EQ(first16(e1cCode(1)), 0xB393);
    std::string secondary;
    for (int8_t c : e1SecondaryCode()) {
        secondary += c < 0 ? '1' : '0';
    }
    EXPECT_EQ(secondary, "0011100000001010110110010");
    EXPECT_THROW(e1bCode(0), std::out_of_range);
    EXPECT_THROW(e1cCode(37), std::out_of_range);
    // The codes keep apart from each other and from their own shifts.
    const auto correlation = [](const std::array<int8_t, kE1CodeLength>& a,
                                const std::array<int8_t, kE1CodeLength>& b, std::size_t shift) {
        int sum = 0;
        for (std::size_t i = 0; i < a.size(); ++i) {
            sum += a[i] * b[(i + shift) % b.size()];
        }
        return std::abs(sum);
    };
    for (int svid = 1; svid <= 36; ++svid) {
        EXPECT_EQ(correlation(e1bCode(svid), e1bCode(svid), 0), kE1CodeLength);
        for (std::size_t shift : {1u, 500u, 2046u}) {
            EXPECT_LT(correlation(e1bCode(svid), e1bCode(svid), shift), 400) << svid;
            EXPECT_LT(correlation(e1cCode(svid), e1cCode(svid), shift), 400) << svid;
        }
        EXPECT_LT(correlation(e1bCode(svid), e1cCode(svid), 0), 400) << svid;
        EXPECT_LT(correlation(e1bCode(svid), e1bCode(svid % 36 + 1), 0), 400) << svid;
    }
}

TEST(SignalGalileoE1, InavCodingMatchesTheIcdExample) {
    // OS SIS ICD, Issue 2.1, Annex D.2: input and output after interleaving.
    const std::string input =
        "111111111111000011001100101010100000000000001111001100110101010111100011111011001101"
        "111110001010000111000001001101000000";
    const std::string output =
        "101000000101111110001100111100000101111010100000000110011110001110101000010100000100"
        "111101010111011110001000011011111010111001111001100000011111111000100000100111110110"
        "000010011100011101100000100101110100100011000110110110010000011100111010";
    InavPart bits{};
    ASSERT_EQ(input.size(), bits.size());
    for (std::size_t i = 0; i < bits.size(); ++i) {
        bits[i] = input[i] == '1';
    }
    const auto symbols = encodeInavPart(bits);
    std::string got;
    std::vector<float> soft;
    for (uint8_t s : symbols) {
        got += s ? '1' : '0';
        soft.push_back(s ? -1.0f : 1.0f);
    }
    EXPECT_EQ(got, output);
    // The decoder takes the errors out.
    for (std::size_t i = 7; i < soft.size(); i += 23) {
        soft[i] = -0.8f * soft[i];
    }
    EXPECT_EQ(decodeInavPart(soft.data()), bits);
}

TEST(SignalGalileoE1, InavPageCarriesTheTime) {
    const auto soft = [](const std::array<uint8_t, kInavSymbolsPerPage>& symbols, float gain) {
        std::vector<float> v;
        for (uint8_t s : symbols) {
            v.push_back(s ? -gain : gain);
        }
        return v;
    };
    for (float gain : {1.0f, -1.0f}) {
        const auto time = decodeInavPage(soft(inavPageSymbols(2324, 187201.0), gain).data());
        ASSERT_TRUE(time.has_value());
        EXPECT_EQ(time->tow, 187201);
        EXPECT_EQ(time->gst_week, 1300);
        EXPECT_EQ(time->inverted, gain < 0.0f);
    }
    // The page before the week starts belongs to the last one.
    const auto before = decodeInavPage(soft(inavPageSymbols(2324, -1.0), 1.0f).data());
    ASSERT_TRUE(before.has_value());
    EXPECT_EQ(before->tow, 604799);
    EXPECT_EQ(before->gst_week, 1299);
    // Secondary synchronisation patterns after the coding (Table 83): the last
    // 16 symbols before the interleaver, by the page start modulo 6 s.
    const std::map<int, std::string> ssp = {
        {1, "1110100100100101"}, {3, "0110110001001110"}, {5, "1101000000111110"}};
    for (const auto& [second, expected] : ssp) {
        const auto page = inavPageSymbols(2324, 187200.0 + second);
        std::string got;
        for (int k = 224; k < 240; ++k) {
            got += page[static_cast<std::size_t>(260 + (k % 8) * 30 + k / 8)] ? '1' : '0';
        }
        EXPECT_EQ(got, expected) << second;
    }
    auto broken = soft(inavPageSymbols(2324, 187201.0), 1.0f);
    for (std::size_t i = 60; i < 110; ++i) {
        broken[i] = -broken[i];
    }
    EXPECT_FALSE(decodeInavPage(broken.data()).has_value());
    EXPECT_FALSE(decodeInavPage(std::vector<float>(kInavSymbolsPerPage, 1.0f).data()).has_value());
}

TEST(SignalBeidouB1c, CodesMatchTheIcdTables) {
    // BDS-SIS-ICD-B1C-1.0, Tables 5-2 to 5-4: the first and the last 24 chips.
    const auto ends = [](const auto& code) {
        unsigned first = 0;
        unsigned last = 0;
        for (std::size_t i = 0; i < 24; ++i) {
            first = (first << 1) | (code[i] < 0 ? 1U : 0U);
            last = (last << 1) | (code[code.size() - 24 + i] < 0 ? 1U : 0U);
        }
        return std::make_pair(first, last);
    };
    const auto pair = [](unsigned a, unsigned b) { return std::make_pair(a, b); };
    EXPECT_EQ(ends(b1cDataCode(1)), pair(053773116, 042711657));
    EXPECT_EQ(ends(b1cDataCode(19)), pair(014463723, 026526763));
    EXPECT_EQ(ends(b1cDataCode(63)), pair(027571255, 047160627));
    EXPECT_EQ(ends(b1cPilotCode(1)), pair(071676756, 013053205));
    EXPECT_EQ(ends(b1cPilotCode(28)), pair(075123401, 040615033));
    EXPECT_EQ(ends(b1cPilotCode(63)), pair(003210227, 056250500));
    EXPECT_EQ(ends(b1cSecondaryCode(1)), pair(027516364, 067377026));
    EXPECT_EQ(ends(b1cSecondaryCode(50)), pair(030472126, 075564321));
    EXPECT_EQ(ends(b1cSecondaryCode(63)), pair(024724407, 027051216));
    EXPECT_THROW(b1cDataCode(0), std::out_of_range);
    EXPECT_THROW(b1cPilotCode(64), std::out_of_range);
}

TEST(SignalBeidouB1c, LdpcMatchesTheIcdExamples) {
    // Annex of the ICD, "Encoding Examples": message and check symbols.
    const std::vector<std::pair<std::vector<uint8_t>, std::vector<uint8_t>>> examples = {
        {{10, 50, 19, 33, 10, 38, 16, 41, 44, 47, 28, 5, 14, 58, 9, 52, 34, 63, 5, 28, 6,
         61, 0, 49, 52, 55, 5, 25, 16, 51, 27, 58, 11, 16, 9, 8, 55, 37, 35, 9, 54, 39,
         22, 32, 25, 4, 15, 7, 11, 15, 26, 3, 57, 60, 31, 31, 21, 57, 23, 7, 49, 24, 15,
         25, 6, 8, 60, 61, 36, 3, 15, 22, 52, 0, 2, 10, 41, 46, 41, 28, 35, 18, 47, 12,
         43, 11, 23, 40, 49, 5, 59, 49, 31, 27, 28, 19, 32, 32, 52, 50},
         {38, 0, 54, 28, 61, 41, 42, 39, 1, 61, 28, 37, 62, 44, 32, 0, 57, 20, 45, 50,
         40, 4, 60, 48, 43, 5, 35, 55, 7, 40, 20, 51, 27, 0, 54, 14, 9, 63, 8, 20, 28,
         23, 26, 15, 25, 35, 36, 15, 17, 37, 32, 27, 45, 50, 40, 12, 21, 56, 14, 45, 59,
         26, 55, 55, 27, 42, 25, 27, 35, 43, 49, 41, 31, 34, 16, 23, 43, 61, 3, 22, 39,
         56, 7, 37, 12, 59, 59, 55, 31, 18, 30, 32, 29, 27, 54, 60, 60, 13, 8, 47}},
        {{10, 50, 19, 33, 10, 38, 16, 41, 44, 47, 28, 5, 14, 58, 9, 52, 34, 63, 5, 28, 6,
         61, 0, 49, 52, 55, 5, 25, 16, 51, 27, 58, 11, 16, 9, 8, 55, 37, 35, 9, 54, 39,
         22, 32},
         {41, 40, 43, 29, 56, 32, 1, 15, 55, 21, 39, 12, 2, 41, 8, 38, 3, 40, 53, 54, 21,
         8, 20, 30, 62, 41, 1, 1, 46, 32, 41, 53, 49, 31, 9, 3, 18, 27, 44, 23, 33, 1,
         6, 5}}};
    for (const auto& [message, checks] : examples) {
        std::vector<uint8_t> expected = message;
        expected.insert(expected.end(), checks.begin(), checks.end());
        EXPECT_EQ(encodeB1cLdpc(message), expected);
    }
    EXPECT_THROW(encodeB1cLdpc(std::vector<uint8_t>(50)), std::invalid_argument);
}

TEST(SignalBeidouB1c, FrameCarriesTheTime) {
    const auto soft = [](const B1cFrame& frame) {
        std::vector<float> v;
        for (uint8_t s : frame) {
            v.push_back(s ? -1.0f : 1.0f);
        }
        return v;
    };
    // 604796 s of GPS time are 604782 s of BeiDou time; -4 s belongs to the week before.
    for (const auto& [week, tow, got_week, got_tow] :
         {std::make_tuple(2324, 187214.0, 2324, 187214.0), std::make_tuple(2324, 604796.0, 2324, 604796.0),
          std::make_tuple(2324, -4.0, 2323, 604796.0), std::make_tuple(2324, 14.0, 2324, 14.0)}) {
        const auto time = decodeB1cFrame(34, soft(b1cFrameSymbols(34, week, tow)).data());
        ASSERT_TRUE(time.has_value()) << tow;
        EXPECT_EQ(time->week, got_week);
        EXPECT_EQ(time->tow, got_tow);
    }
    auto broken = soft(b1cFrameSymbols(34, 2324, 187214.0));
    EXPECT_FALSE(decodeB1cFrame(33, broken.data()).has_value());  // another satellite's
    broken[72] = -broken[72];  // the first bit of the week
    EXPECT_FALSE(decodeB1cFrame(34, broken.data()).has_value());
}

TEST(SignalGpsL1Ca, SatelliteNamesAndPrns) {
    EXPECT_EQ(l1Satellite(5), SatelliteId(GNSSSystem::GPS, 5));
    EXPECT_EQ(l1Satellite(194), SatelliteId(GNSSSystem::QZSS, 2));
    EXPECT_EQ(l1SatelliteName(5), "G05");
    EXPECT_EQ(l1SatelliteName(199), "J07");
    EXPECT_EQ(parseL1Prn("5"), 5);
    EXPECT_EQ(parseL1Prn("G05"), 5);
    EXPECT_EQ(parseL1Prn("J02"), 194);
    EXPECT_EQ(parseL1Prn("194"), 194);
    EXPECT_EQ(l1Satellite(311), SatelliteId(GNSSSystem::Galileo, 11));
    EXPECT_EQ(l1SatelliteName(311), "E11");
    EXPECT_EQ(parseL1Prn("E11"), 311);
    EXPECT_EQ(parseL1Prn("311"), 311);
    EXPECT_EQ(l1Satellite(424), SatelliteId(GNSSSystem::BeiDou, 24));
    EXPECT_EQ(l1SatelliteName(424), "C24");
    EXPECT_EQ(parseL1Prn("C24"), 424);
    for (const char* bad : {"", "0", "33", "G", "G33", "J06", "198", "J10", "E00", "E37", "C05", "C59", "C5", "5x", "-5", "9999"}) {
        EXPECT_EQ(parseL1Prn(bad), 0) << bad;
    }
}

TEST(SignalGpsL1Ca, CaCodesAreBalancedAndNearlyOrthogonal) {
    for (int prn = 1; prn <= 32; ++prn) {
        int sum = 0;
        for (int8_t c : caCode(prn)) {
            sum += c;
        }
        EXPECT_EQ(sum, -1) << "PRN " << prn;  // Gold codes: 512 ones, 511 zeros
    }
    // Cross-correlation of Gold codes takes only -1, -65 and 63.
    const auto& a = caCode(1);
    const auto& b = caCode(2);
    for (int shift = 0; shift < kCaCodeLength; shift += 37) {
        int sum = 0;
        for (int i = 0; i < kCaCodeLength; ++i) {
            sum += a[static_cast<std::size_t>(i)] *
                   b[static_cast<std::size_t>((i + shift) % kCaCodeLength)];
        }
        EXPECT_TRUE(sum == -1 || sum == -65 || sum == 63) << sum;
    }
}

TEST(SignalGpsL1Ca, LnavParityRoundTripAndPolarityInvariance) {
    std::mt19937 rng(7);
    for (int trial = 0; trial < 200; ++trial) {
        std::array<uint8_t, 24> data{};
        for (auto& b : data) {
            b = static_cast<uint8_t>(rng() & 1U);
        }
        const uint8_t d29 = static_cast<uint8_t>(rng() & 1U);
        const uint8_t d30 = static_cast<uint8_t>(rng() & 1U);
        LnavWord word = encodeLnavWord(data, d29, d30);
        std::array<uint8_t, 24> decoded{};
        ASSERT_TRUE(checkLnavWord(word, d29, d30, &decoded));
        EXPECT_EQ(decoded, data);

        // A Costas half-cycle flips every received bit, D29*/D30* included.
        LnavWord inverted = word;
        for (auto& b : inverted) {
            b ^= 1U;
        }
        ASSERT_TRUE(checkLnavWord(inverted, d29 ^ 1U, d30 ^ 1U, &decoded));
        EXPECT_EQ(decoded, data);

        word[static_cast<std::size_t>(rng() % 30)] ^= 1U;
        EXPECT_FALSE(checkLnavWord(word, d29, d30));
    }
}

TEST(SignalGpsL1Ca, LnavSubframeCarriesTowAndChainsParity) {
    const double start = 187200.0;
    uint8_t d29 = 0;
    uint8_t d30 = 0;
    for (int sf = 0; sf < 6; ++sf) {
        const double tow = start + 6.0 * sf;
        const auto bits = lnavSubframeBits(tow);
        for (int w = 0; w < 10; ++w) {
            LnavWord word{};
            for (int i = 0; i < 30; ++i) {
                word[static_cast<std::size_t>(i)] = bits[static_cast<std::size_t>(30 * w + i)];
            }
            std::array<uint8_t, 24> d{};
            ASSERT_TRUE(checkLnavWord(word, d29, d30, &d)) << "subframe " << sf << " word " << w;
            if (w == 0) {
                int preamble = 0;
                for (int i = 0; i < 8; ++i) {
                    preamble = (preamble << 1) | d[static_cast<std::size_t>(i)];
                }
                EXPECT_EQ(preamble, 0x8B);
            } else if (w == 1) {
                int count = 0;
                for (int i = 0; i < 17; ++i) {
                    count = (count << 1) | d[static_cast<std::size_t>(i)];
                }
                EXPECT_EQ(count, static_cast<int>(tow / 6.0) + 1);
                const int id = (d[19] << 2) | (d[20] << 1) | d[21];
                EXPECT_EQ(id, static_cast<int>(std::llround(tow / 6.0)) % 5 + 1);
            }
            if (w == 1 || w == 9) {
                EXPECT_EQ(word[28], 0);
                EXPECT_EQ(word[29], 0);
            }
            d29 = word[28];
            d30 = word[29];
        }
    }
    EXPECT_EQ(lnavDataBit(start), lnavSubframeBits(start)[0] ? -1 : 1);
}

TEST(SignalGpsL1Ca, FftMatchesDft) {
    const std::size_t n = 64;
    std::vector<std::complex<float>> x(n);
    std::mt19937 rng(3);
    std::normal_distribution<float> g;
    for (auto& v : x) {
        v = {g(rng), g(rng)};
    }
    auto y = x;
    fft(y, false);
    for (std::size_t k = 0; k < n; ++k) {
        std::complex<double> sum(0.0, 0.0);
        for (std::size_t i = 0; i < n; ++i) {
            const double a = -2.0 * kPi * static_cast<double>(k * i) / static_cast<double>(n);
            sum += std::complex<double>(x[i]) * std::complex<double>(std::cos(a), std::sin(a));
        }
        EXPECT_NEAR(y[k].real(), sum.real(), 1e-3);
        EXPECT_NEAR(y[k].imag(), sum.imag(), 1e-3);
    }
    fft(y, true);
    for (std::size_t i = 0; i < n; ++i) {
        EXPECT_NEAR(y[i].real(), x[i].real(), 1e-4);
        EXPECT_NEAR(y[i].imag(), x[i].imag(), 1e-4);
    }
    std::vector<std::complex<float>> bad(48);
    EXPECT_THROW(fft(bad, false), std::invalid_argument);
}

TEST(SignalSimulatorTest, AcquisitionFindsSimulatedDopplerAndCodePhase) {
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, 187199.5);
    cfg.duration_s = 0.02;
    cfg.receiver_ecef = tokyoEcef();
    cfg.prns = {5, 13};
    SignalSimulator sim(cfg, nav);
    ASSERT_EQ(sim.satellites().size(), 2u);
    const auto samples = sim.generateAll();
    ASSERT_EQ(samples.size(), sim.totalSamples());

    SoftwareReceiverConfig rcfg;
    SoftwareReceiver rx(rcfg);
    const double samples_per_chip = cfg.sample_rate_hz / kCaChipRateHz;
    for (const auto& sat : sim.satellites()) {
        const auto acq = rx.acquire(samples, sat.prn);
        EXPECT_TRUE(acq.detected) << "PRN " << sat.prn;
        EXPECT_NEAR(acq.doppler_hz, sat.doppler_hz, rcfg.doppler_step_hz);
        // The first code epoch is (1023 - code phase) chips after sample 0.
        double expected = (kCaCodeLength - sat.code_phase_chips) * samples_per_chip;
        expected = std::fmod(expected, cfg.sample_rate_hz * kCaCodePeriodS);
        double diff = std::abs(acq.code_phase_samples - expected);
        diff = std::min(diff, cfg.sample_rate_hz * kCaCodePeriodS - diff);
        EXPECT_LT(diff, 1.0) << "PRN " << sat.prn;
    }
    // A satellite that is not in the capture is not detected.
    EXPECT_FALSE(rx.acquire(samples, 1).detected);
}

namespace {

constexpr double kStartTow = 187199.5;
constexpr double kDuration = 3.0;

// One simulated capture, acquired and tracked once for all end-to-end tests.
struct EndToEnd {
    NavigationData nav;
    std::unique_ptr<SignalSimulator> sim;
    std::vector<ChannelResult> channels;
};

const EndToEnd& endToEnd() {
    static const EndToEnd* shared = [] {
        auto* e = new EndToEnd;
        e->nav = loadNav();
        SignalSimulatorConfig cfg;
        cfg.start = GNSSTime(2324, kStartTow);
        cfg.duration_s = kDuration;
        cfg.receiver_ecef = tokyoEcef();
        e->sim = std::make_unique<SignalSimulator>(cfg, e->nav);
        const auto samples = e->sim->generateAll();
        SoftwareReceiverConfig rcfg;
        e->channels = SoftwareReceiver(rcfg).process(samples);
        return e;
    }();
    return *shared;
}

std::vector<ObservationData> observationsFor(std::optional<double> start_tow) {
    SoftwareReceiverConfig rcfg;
    rcfg.gps_week = 2324;
    rcfg.capture_start_tow = start_tow;
    return SoftwareReceiver(rcfg).observations(endToEnd().channels, kDuration);
}

}  // namespace

TEST(SignalSimulatorTest, EndToEndTracksDecodesTowAndMatchesTruePseudoranges) {
    const auto& e = endToEnd();
    ASSERT_GE(e.sim->satellites().size(), 8u);
    ASSERT_EQ(e.channels.size(), e.sim->satellites().size());
    for (const auto& ch : e.channels) {
        EXPECT_TRUE(ch.frame_synced) << "PRN " << ch.prn;
        EXPECT_DOUBLE_EQ(ch.subframe_start_tow, 187200.0) << "PRN " << ch.prn;
        EXPECT_NEAR(ch.cn0_dbhz, 45.0, 3.0) << "PRN " << ch.prn;
    }

    // With the true start time the receiver clock is ideal, so the measured
    // pseudoranges must equal the simulated ones up to tracking noise.
    const auto epochs = observationsFor(kStartTow);
    ASSERT_GT(epochs.size(), 20u);
    double sum2 = 0.0;
    double doppler_sum2 = 0.0;
    std::size_t n = 0;
    for (const auto& ep : epochs) {
        EXPECT_EQ(ep.time.week, 2324);
        for (const auto& o : ep.observations) {
            const double err = o.pseudorange - e.sim->truePseudorange(o.satellite.prn, ep.time);
            if (std::getenv("SIGNAL_SIM_TRACE")) {
                std::printf("TRACE %.1f G%02d %.2f\n", ep.time.tow, o.satellite.prn, err);
            }
            EXPECT_LT(std::abs(err), 15.0) << "G" << int(o.satellite.prn) << " at " << ep.time.tow;
            sum2 += err * err;
            ++n;
            // Doppler against the true range rate (no ionosphere in this nav).
            const double rate = (e.sim->truePseudorange(o.satellite.prn, ep.time + 5e-4) -
                                 e.sim->truePseudorange(o.satellite.prn, ep.time - 5e-4)) /
                                1e-3;
            EXPECT_NEAR(o.doppler, -rate / constants::GPS_L1_WAVELENGTH, 15.0)
                << "G" << int(o.satellite.prn) << " at " << ep.time.tow;
            doppler_sum2 += std::pow(o.doppler + rate / constants::GPS_L1_WAVELENGTH, 2.0);
        }
    }
    EXPECT_LT(std::sqrt(doppler_sum2 / static_cast<double>(n)), 5.0);
    EXPECT_LT(std::sqrt(sum2 / static_cast<double>(n)), 4.0);
}

TEST(SignalSimulatorTest, EndToEndRinexAndSppRecoverReceiverPosition) {
    const auto& e = endToEnd();
    // Cold start: the receiver sets its own clock from the decoded TOW.
    const auto epochs = observationsFor(std::nullopt);
    ASSERT_GT(epochs.size(), 20u);

    const auto path = std::filesystem::temp_directory_path() / "libgnss_signal_rx_e2e.obs";
    {
        io::RINEXReader::RINEXHeader header;
        header.version = 3.04;
        header.file_type = io::RINEXReader::FileType::OBSERVATION;
        header.satellite_system = "G";
        header.program = "signal test";
        header.marker_name = "SIM";
        io::RINEXWriter writer;
        ASSERT_TRUE(writer.createObservationFile(path.string(), header));
        for (const auto& ep : epochs) {
            ASSERT_TRUE(writer.writeObservationEpoch(ep));
        }
        writer.close();
    }

    io::RINEXReader reader;
    ASSERT_TRUE(reader.open(path.string()));
    io::RINEXReader::RINEXHeader header;
    ASSERT_TRUE(reader.readHeader(header));
    SPPProcessor spp;
    const Vector3d truth = tokyoEcef();
    ObservationData obs;
    std::size_t solved = 0;
    double sum2 = 0.0;
    double clock_m = 0.0;
    while (reader.readObservationEpoch(obs)) {
        const PositionSolution sol = spp.processEpoch(obs, e.nav);
        if (!sol.isValid()) {
            continue;
        }
        const double err = (sol.position_ecef - truth).norm();
        EXPECT_LT(err, 20.0) << "tow " << obs.time.tow;
        sum2 += err * err;
        clock_m = sol.receiver_clock_bias;  // metres
        ++solved;
    }
    std::filesystem::remove(path);
    EXPECT_GT(solved, 20u);
    EXPECT_LT(std::sqrt(sum2 / static_cast<double>(solved)), 6.0);
    // The cold-start clock is within the 68 ms rule of GPS time.
    EXPECT_LT(std::abs(clock_m), 0.03 * constants::SPEED_OF_LIGHT) << clock_m;
}

TEST(SignalSimulatorTest, QzssIsTrackedNextToGps) {
    NavigationData nav;
    io::RINEXReader reader;
    ASSERT_TRUE(reader.open(std::string(GNSSPP_SOURCE_DIR) +
                            "/tests/fixtures/sky_forecast/brdc_2024205_thin.nav"));
    ASSERT_TRUE(reader.readNavigationData(nav));
    SignalSimulatorConfig config;
    config.start = GNSSTime(2324, 187199.5);
    config.receiver_ecef = tokyoEcef();
    config.duration_s = 2.5;
    const SignalSimulator gps_only(config, nav);
    for (const auto& s : gps_only.satellites()) {
        EXPECT_LE(s.prn, 32);  // QZSS only on request
    }
    config.qzss = true;
    std::set<int> visible;
    const SignalSimulator with_qzss(config, nav);
    for (const auto& s : with_qzss.satellites()) {
        visible.insert(s.prn);
    }
    EXPECT_TRUE(visible.count(195) && visible.count(196) && visible.count(199));

    config.prns = {5, 11, 195, 199};
    SignalSimulator sim(config, nav);
    ASSERT_EQ(sim.satellites().size(), 4u);
    SoftwareReceiverConfig rx;
    rx.gps_week = 2324;
    rx.capture_start_tow = config.start.tow;
    rx.prns = {5, 11, 194, 195, 199};
    const SoftwareReceiver receiver(rx);
    const auto channels = receiver.process(sim.generateAll());
    ASSERT_EQ(channels.size(), 4u);  // not J02, which is not in view
    const auto epochs = receiver.observations(channels, config.duration_s);
    ASSERT_GT(epochs.size(), 10u);
    std::map<std::string, int> count;
    for (const auto& epoch : epochs) {
        for (const auto& obs : epoch.observations) {
            const bool qzss = obs.satellite.system == GNSSSystem::QZSS;
            EXPECT_EQ(obs.signal, qzss ? SignalType::QZS_L1CA : SignalType::GPS_L1CA);
            const int prn = obs.satellite.prn + (qzss ? 192 : 0);
            ++count[l1SatelliteName(prn)];
            EXPECT_NEAR(obs.pseudorange, sim.truePseudorange(prn, epoch.time), 15.0) << prn;
        }
    }
    EXPECT_EQ(count.size(), 4u);
    EXPECT_EQ(count["J03"], count["G05"]);
    EXPECT_EQ(count["J07"], count["G05"]);
}

TEST(SignalSimulatorTest, GalileoE1IsTrackedAndReadsItsTime) {
    NavigationData nav;
    io::RINEXReader reader;
    ASSERT_TRUE(reader.open(std::string(GNSSPP_SOURCE_DIR) +
                            "/tests/fixtures/sky_forecast/brdc_2024205_thin.nav"));
    ASSERT_TRUE(reader.readNavigationData(nav));
    SignalSimulatorConfig config;
    config.start = GNSSTime(2324, 187206.6);  // before a page with the time
    config.receiver_ecef = tokyoEcef();
    config.duration_s = 2.8;
    config.prns = {5, 304, 311, 314};
    SignalSimulator sim(config, nav);
    ASSERT_EQ(sim.satellites().size(), 4u);
    SoftwareReceiverConfig rx;
    rx.gps_week = 2324;
    rx.capture_start_tow = config.start.tow;
    rx.prns = {301, 304, 311, 314};
    const SoftwareReceiver receiver(rx);
    const auto channels = receiver.process(sim.generateAll());
    ASSERT_EQ(channels.size(), 3u);  // not E01, which is not in view
    for (const auto& ch : channels) {
        EXPECT_TRUE(ch.frame_synced) << ch.prn;
        EXPECT_EQ(ch.subframe_start_tow, 187207.0) << ch.prn;
        EXPECT_NEAR(ch.cn0_dbhz, 43.5, 1.5) << ch.prn;
    }
    const auto epochs = receiver.observations(channels, config.duration_s);
    ASSERT_GT(epochs.size(), 15u);
    std::map<int, std::vector<double>> errors;
    std::map<int, std::vector<double>> code_minus_carrier;
    for (const auto& epoch : epochs) {
        for (const auto& obs : epoch.observations) {
            EXPECT_EQ(obs.satellite.system, GNSSSystem::Galileo);
            EXPECT_EQ(obs.signal, SignalType::GAL_E1);
            EXPECT_EQ(obs.pseudorange_observation_type, "C1X");
            const int prn = 300 + obs.satellite.prn;
            const double truth = sim.truePseudorange(prn, epoch.time);
            errors[prn].push_back(obs.pseudorange - truth);
            code_minus_carrier[prn].push_back(
                truth - obs.carrier_phase * constants::SPEED_OF_LIGHT / constants::GPS_L1_FREQ);
        }
    }
    ASSERT_EQ(errors.size(), 3u);
    for (const auto& [prn, e] : errors) {
        double mean = 0.0;
        double worst = 0.0;
        for (double v : e) {
            mean += v / static_cast<double>(e.size());
            worst = std::max(worst, std::abs(v));
        }
        std::cout << l1SatelliteName(prn) << " mean " << mean << " m, worst " << worst << " m\n";
        EXPECT_LT(std::abs(mean), 1.5) << prn;  // not on a side peak, 147 m away
        EXPECT_LT(worst, 5.0) << prn;
        const auto [low, high] =
            std::minmax_element(code_minus_carrier[prn].begin(), code_minus_carrier[prn].end());
        EXPECT_LT(*high - *low, 0.05) << prn;  // the carrier follows the range, no slips
    }
    // The phase lock check takes the half cycle from the Galileo page.
    rx.min_phase_lock = 0.6;
    const auto checked = SoftwareReceiver(rx).observations(channels, config.duration_s);
    ASSERT_EQ(checked.size(), epochs.size());
    for (std::size_t k = 0; k < epochs.size(); ++k) {
        ASSERT_EQ(checked[k].observations.size(), epochs[k].observations.size());
        for (std::size_t i = 0; i < epochs[k].observations.size(); ++i) {
            EXPECT_EQ(checked[k].observations[i].carrier_phase, epochs[k].observations[i].carrier_phase);
        }
    }
}

TEST(SignalSimulatorTest, GalileoTakesTheTimeFromGps) {
    // The pages from 187201 to 187206 carry orbits, not the time.
    NavigationData nav;
    io::RINEXReader reader;
    ASSERT_TRUE(reader.open(std::string(GNSSPP_SOURCE_DIR) +
                            "/tests/fixtures/sky_forecast/brdc_2024205_thin.nav"));
    ASSERT_TRUE(reader.readNavigationData(nav));
    SignalSimulatorConfig config;
    config.start = GNSSTime(2324, 187199.5);
    config.receiver_ecef = tokyoEcef();
    config.duration_s = 4.2;
    SoftwareReceiverConfig rx;
    rx.gps_week = 2324;
    for (const std::vector<int>& prns : {std::vector<int>{304, 311}, std::vector<int>{5, 304, 311}}) {
        config.prns = prns;
        rx.prns = prns;
        SignalSimulator sim(config, nav);
        const auto channels = SoftwareReceiver(rx).process(sim.generateAll());
        ASSERT_EQ(channels.size(), prns.size());
        for (const auto& ch : channels) {
            EXPECT_EQ(ch.frame_synced, prns.size() == 3) << ch.prn;
            if (ch.frame_synced && isGalileoPrn(ch.prn)) {
                EXPECT_EQ(ch.subframe_start_tow, 187201.0) << ch.prn;
            }
        }
    }
}

TEST(SignalSimulatorTest, BeidouB1cTakesTheTimeFromGps) {
    NavigationData nav;
    io::RINEXReader reader;
    ASSERT_TRUE(reader.open(std::string(GNSSPP_SOURCE_DIR) +
                            "/tests/fixtures/sky_forecast/brdc_2024205_thin.nav"));
    ASSERT_TRUE(reader.readNavigationData(nav));
    SignalSimulatorConfig config;
    config.start = GNSSTime(2324, 187205.3);
    config.receiver_ecef = tokyoEcef();
    config.duration_s = 2.2;
    config.prns = {5, 421, 434, 439};
    SignalSimulator sim(config, nav);
    ASSERT_EQ(sim.satellites().size(), 4u);
    std::map<int, double> true_cycles;  // at 1 s
    for (const auto& m : sim.measure(1.0)) {
        true_cycles[m.prn] = m.carrier_cycles;
    }
    SoftwareReceiverConfig rx;
    rx.gps_week = 2324;
    rx.capture_start_tow = config.start.tow;
    rx.prns = {5, 419, 421, 434, 439};
    rx.min_phase_lock = 0.6;
    const SoftwareReceiver receiver(rx);
    const auto channels = receiver.process(sim.generateAll());
    ASSERT_EQ(channels.size(), 4u);  // not C19, which is not in view
    for (const auto& ch : channels) {
        EXPECT_TRUE(ch.frame_synced) << ch.prn;
        EXPECT_NEAR(ch.cn0_dbhz, 43.5, 1.5) << ch.prn;
    }
    std::map<int, std::vector<double>> errors;
    for (const auto& epoch : receiver.observations(channels, config.duration_s)) {
        for (const auto& obs : epoch.observations) {
            if (obs.satellite.system != GNSSSystem::BeiDou) {
                continue;
            }
            EXPECT_EQ(obs.signal, SignalType::BDS_B1C);
            EXPECT_EQ(obs.pseudorange_observation_type, "C1X");
            const int prn = 400 + obs.satellite.prn;
            errors[prn].push_back(obs.pseudorange - sim.truePseudorange(prn, epoch.time));
            if (std::abs(epoch.time.tow - 187206.3) < 1e-6) {
                // Whole cycles off: the phase is that of the data component.
                const double off = obs.carrier_phase - true_cycles.at(prn);
                EXPECT_NEAR(off - std::round(off), 0.0, 0.08) << prn;
            }
        }
    }
    ASSERT_EQ(errors.size(), 3u);
    for (const auto& [prn, e] : errors) {
        ASSERT_GT(e.size(), 10u);
        double mean = 0.0;
        double worst = 0.0;
        for (double v : e) {
            mean += v / static_cast<double>(e.size());
            worst = std::max(worst, std::abs(v));
        }
        std::cout << l1SatelliteName(prn) << " mean " << mean << " m, worst " << worst << " m\n";
        EXPECT_LT(std::abs(mean), 1.5) << prn;  // not on a side peak, 147 m away
        EXPECT_LT(worst, 5.0) << prn;
    }
}

TEST(SignalSimulatorTest, BeidouB1cAloneReadsItsTimeFromAWholeFrame) {
    NavigationData nav;
    io::RINEXReader reader;
    ASSERT_TRUE(reader.open(std::string(GNSSPP_SOURCE_DIR) +
                            "/tests/fixtures/sky_forecast/brdc_2024205_thin.nav"));
    ASSERT_TRUE(reader.readNavigationData(nav));
    SignalSimulatorConfig config;
    config.start = GNSSTime(2324, 187213.2);  // the frame starts at 187214
    config.receiver_ecef = tokyoEcef();
    config.duration_s = 19.0;
    config.prns = {434};
    SignalSimulator sim(config, nav);
    SoftwareReceiverConfig rx;
    rx.gps_week = 2324;
    rx.prns = config.prns;
    const auto channels = SoftwareReceiver(rx).process(sim.generateAll());
    ASSERT_EQ(channels.size(), 1u);
    EXPECT_TRUE(channels[0].frame_synced);
    EXPECT_EQ(channels[0].subframe_start_tow, 187214.0);
}

TEST(SignalSimulatorTest, OrbitsAreInTheSignal) {
    // The decoder is the one for u-blox logs (a port of RTKLIB), not the
    // inverse of the encoder.
    NavigationData nav;
    io::RINEXReader reader;
    ASSERT_TRUE(reader.open(std::string(GNSSPP_SOURCE_DIR) +
                            "/tests/fixtures/sky_forecast/brdc_2024205_thin.nav"));
    ASSERT_TRUE(reader.readNavigationData(nav));
    ASSERT_TRUE(nav.ionosphere_model.valid);
    const GNSSTime start(2324, 187200.0);
    // Perfect reception: the channels as synchronise() leaves them.
    std::vector<ChannelResult> channels;
    std::map<SatelliteId, const Ephemeris*> sent;
    for (int prn : l1Prns(true, true)) {
        const SatelliteId sat = l1Satellite(prn);
        const Ephemeris* eph = nav.getEphemeris(sat, start);
        if (eph == nullptr) {
            continue;
        }
        sent[sat] = eph;
        ChannelResult ch;
        ch.prn = prn;
        ch.frame_synced = true;
        const auto push = [&ch](uint8_t bit) { ch.bits.push_back(bit ? -1 : 1); };
        if (isGalileoPrn(prn)) {
            ch.bit_edge_ms = 0;
            ch.subframe_start_ms = 0;
            ch.subframe_start_tow = 187211.0;  // from the middle of a set
            for (int page = 0; page < 16; ++page) {
                const double tow = ch.subframe_start_tow + 2.0 * page;
                const InavWord word = inavWord(2324, tow, *eph);
                for (uint8_t symbol : inavPageSymbols(2324, tow, &word)) {
                    push(symbol);
                }
            }
        } else {
            ch.bit_edge_ms = 0;
            ch.subframe_start_ms = 40;  // the two parity bits before it
            push(0);
            push(0);
            ch.subframe_start_tow = 187206.0;
            for (int subframe = 0; subframe < 5; ++subframe) {
                const double tow = ch.subframe_start_tow + 6.0 * subframe;
                const LnavData data = lnavData(2324, tow, *eph, nav.ionosphere_model);
                for (uint8_t bit : lnavSubframeBits(tow, &data)) {
                    push(bit);
                }
            }
        }
        channels.push_back(ch);
    }
    ASSERT_GT(sent.size(), 40u);
    const DecodedNavigation decoded = decodeNavigation(channels, 2324);
    EXPECT_EQ(decoded.ephemerides.size(), sent.size());
    ASSERT_TRUE(decoded.ionosphere.valid);
    for (int i = 0; i < 4; ++i) {
        EXPECT_NEAR(decoded.ionosphere.alpha[i], nav.ionosphere_model.alpha[i], 1e-11);
        EXPECT_NEAR(decoded.ionosphere.beta[i], nav.ionosphere_model.beta[i], 10.0);
    }
    for (const Ephemeris& got : decoded.ephemerides) {
        const Ephemeris& eph = *sent.at(got.satellite);
        const std::string name = got.satellite.toString();
        EXPECT_NEAR(got.toe - eph.toe, 0.0, 1e-6) << name;
        EXPECT_NEAR(got.toc - eph.toc, 0.0, 1e-6) << name;
        EXPECT_EQ(got.iode, eph.iode) << name;
        EXPECT_NEAR(got.tgd, eph.tgd, 1.2e-10) << name;
        if (got.satellite.system == GNSSSystem::Galileo) {
            EXPECT_NEAR(got.tgd_secondary, eph.tgd_secondary, 1.2e-10) << name;
        } else {
            EXPECT_EQ(got.iodc, eph.iodc) << name;
            EXPECT_EQ(got.health, eph.health & 0x3F) << name;
        }
        for (double dt : {0.0, 3600.0}) {
            Vector3d pos[2];
            Vector3d vel[2];
            double clk[2];
            double drift[2];
            ASSERT_TRUE(got.calculateSatelliteState(eph.toe + dt, pos[0], vel[0], clk[0], drift[0]));
            ASSERT_TRUE(eph.calculateSatelliteState(eph.toe + dt, pos[1], vel[1], clk[1], drift[1]));
            EXPECT_LT((pos[0] - pos[1]).norm(), 0.02) << name;
            EXPECT_NEAR(clk[0], clk[1], 1e-12) << name;
        }
    }
    // Around the end of a week.
    const Ephemeris& eph = *sent.begin()->second;
    EXPECT_EQ(lnavData(2324, 604800.0, eph, nav.ionosphere_model),
              lnavData(2325, 0.0, eph, nav.ionosphere_model));
    EXPECT_EQ(inavWord(2324, -5.0, eph), inavWord(2323, 604795.0, eph));
}

TEST(SignalSimulatorTest, UrbanCanyonBlocksAndReflects) {
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = tokyoEcef();
    cfg.canyon.enabled = true;
    cfg.canyon.street_azimuth_deg = 135.0;
    cfg.canyon.half_width_m = 10.0;
    cfg.canyon.building_height_m = 25.0;
    SignalSimulator sim(cfg, nav);
    std::map<int, PropagationKind> kind;
    for (const auto& s : sim.satellites()) {
        kind[s.prn] = s.kind;
        const double across = std::abs(std::sin((s.azimuth_deg - 135.0) * kPi / 180.0));
        const double rise = 10.0 / std::max(across, 1e-9) * std::tan(s.elevation_deg * kPi / 180.0);
        // Line of sight exactly when the ray clears the wall top.
        EXPECT_EQ(s.kind == PropagationKind::Los, rise >= 25.0) << "G" << s.prn;
        if (s.kind == PropagationKind::Nlos) {
            EXPECT_NEAR(s.echo_excess_m, 20.0 * across * std::cos(s.elevation_deg * kPi / 180.0),
                        1e-6);
            EXPECT_NEAR(s.echo_relative_db, -6.0, 1e-9);
        }
    }
    // Along the street (G29 at azimuth 315) nothing blocks; across it, low
    // satellites are blocked or only reflected.
    EXPECT_EQ(kind[29], PropagationKind::Los);
    EXPECT_EQ(kind[11], PropagationKind::Los);
    EXPECT_EQ(kind[5], PropagationKind::Nlos);
    EXPECT_EQ(kind[30], PropagationKind::Nlos);
    EXPECT_EQ(kind[9], PropagationKind::Blocked);
}

TEST(SignalSimulatorTest, NlosAndMultipathBiasTrackedPseudoranges) {
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.duration_s = kDuration;
    cfg.receiver_ecef = tokyoEcef();
    // No two Dopplers here are close to a multiple of 1 kHz apart, where C/A
    // cross-correlation beats slowly and biases the DLL by metres (G05 and
    // G20 at this epoch are 999.7 Hz apart).
    cfg.prns = {5, 9, 11, 13};
    // G05: reflection only (NLOS), 15 m longer, 6 dB weaker.
    cfg.los_blocked = {5};
    cfg.echoes.push_back({5, 15.0, -6.0, 180.0});
    // G13: line of sight plus a 10 dB weaker echo 30 m later.
    cfg.echoes.push_back({13, 30.0, -10.0, 0.0});
    SignalSimulator sim(cfg, nav);
    ASSERT_EQ(sim.satellites().size(), 4u);
    const auto samples = sim.generateAll();

    SoftwareReceiverConfig rcfg;
    rcfg.gps_week = 2324;
    rcfg.capture_start_tow = kStartTow;
    SoftwareReceiver rx(rcfg);
    const auto channels = rx.process(samples);
    ASSERT_EQ(channels.size(), 4u);
    std::map<int, double> cn0;
    for (const auto& ch : channels) {
        EXPECT_TRUE(ch.frame_synced) << "G" << ch.prn;
        cn0[ch.prn] = ch.cn0_dbhz;
    }
    EXPECT_NEAR(cn0[5] - cn0[11], -6.0, 1.5);

    std::map<int, std::vector<double>> bias;
    for (const auto& ep : rx.observations(channels, kDuration)) {
        for (const auto& o : ep.observations) {
            bias[o.satellite.prn].push_back(o.pseudorange -
                                            sim.truePseudorange(o.satellite.prn, ep.time));
            if (std::getenv("SIGNAL_SIM_TRACE")) {
                std::printf("TRACE %.1f G%02d %.2f\n", ep.time.tow, o.satellite.prn,
                            bias[o.satellite.prn].back());
            }
        }
    }
    const auto mean = [](const std::vector<double>& v) {
        double s = 0.0;
        for (double x : v) {
            s += x;
        }
        return s / static_cast<double>(v.size());
    };
    // NLOS: the receiver locks to the reflection, so C1C is long by the
    // excess path.
    EXPECT_NEAR(mean(bias[5]), 15.0, 3.0);
    // Multipath pulls the DLL early or late (by the echo's carrier phase,
    // here about 216 degrees: early), by less than the echo delay.
    EXPECT_GT(std::abs(mean(bias[13])), 1.0);
    EXPECT_LT(std::abs(mean(bias[13])), 30.0);
    // Clean satellites stay unbiased.
    EXPECT_NEAR(mean(bias[9]), 0.0, 2.0);
    EXPECT_NEAR(mean(bias[11]), 0.0, 2.0);
    for (const auto& [prn, b] : bias) {
        std::printf("G%02d mean bias %.2f m (C/N0 %.1f)\n", prn, mean(b), cn0[prn]);
    }
}

TEST(CanyonPositioningTest, MapAidedRangingCorrectsNlosAndFindsCrossStreetOffset) {
    const NavigationData nav = loadNav();
    const double street_az = 45.0;
    const double offset = -4.0;  // antenna 4 m left of the centre line
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = tokyoEcef();
    cfg.canyon.enabled = true;
    cfg.canyon.street_azimuth_deg = street_az;
    cfg.canyon.half_width_m = 10.0;
    cfg.canyon.building_height_m = 25.0;
    cfg.canyon.cross_offset_m = offset;
    SignalSimulator sim(cfg, nav);

    // Pseudoranges as the receiver would track them: LOS exact, NLOS long by
    // the reflection, blocked satellites absent; plus a receiver clock.
    const double clock_m = 1234.5;
    ObservationData obs(cfg.start);
    int nlos = 0;
    for (const auto& s : sim.satellites()) {
        if (s.kind == PropagationKind::Blocked) {
            continue;
        }
        Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(s.prn)),
                      SignalType::GPS_L1CA);
        o.pseudorange = sim.truePseudorange(s.prn, cfg.start) + clock_m +
                        (s.kind == PropagationKind::Nlos ? s.echo_excess_m : 0.0);
        o.has_pseudorange = true;
        o.valid = true;
        obs.addObservation(o);
        nlos += s.kind == PropagationKind::Nlos ? 1 : 0;
    }
    ASSERT_GE(nlos, 2);

    double lat = 0.0;
    double lon = 0.0;
    double h = 0.0;
    ecef2geodetic(cfg.receiver_ecef, lat, lon, h);
    const double az = street_az * kPi / 180.0;
    const Vector3d right_enu(std::cos(az), -std::sin(az), 0.0);
    const Vector3d along_enu(std::sin(az), std::cos(az), 0.0);
    CanyonMap map;
    map.centre_point_ecef = cfg.receiver_ecef - enu2ecef(offset * right_enu, lat, lon);
    map.street_azimuth_deg = street_az;
    map.half_width_m = 10.0;
    map.building_height_m = 25.0;
    // Seed 25 m down the street, as a poor SPP fix would be.
    const Vector3d seed = cfg.receiver_ecef + enu2ecef(25.0 * along_enu, lat, lon);

    const auto r = solveCanyonPosition(obs, nav, map, seed);
    ASSERT_TRUE(r.valid);
    EXPECT_LT((r.position_ecef - cfg.receiver_ecef).norm(), 0.5);
    EXPECT_NEAR(r.cross_m, offset, 0.3);
    EXPECT_NEAR(r.clock_bias_m, clock_m, 0.5);
    for (const auto& s : r.satellites) {
        for (const auto& t : sim.satellites()) {
            if (t.prn == s.satellite.prn) {
                EXPECT_EQ(!s.predicted_los, t.kind == PropagationKind::Nlos) << "G" << t.prn;
                EXPECT_LT(std::abs(s.residual_m), 0.5) << "G" << t.prn;
            }
        }
    }

    // Ordinary SPP on the same pseudoranges is pulled off by the NLOS rows.
    SPPProcessor::SPPConfig spp_cfg;
    spp_cfg.max_gdop = 0.0;
    SPPProcessor spp(spp_cfg);
    ObservationData seeded = obs;
    seeded.receiver_position = cfg.receiver_ecef;
    const auto sol = spp.processEpoch(seeded, nav);
    if (sol.isValid()) {
        EXPECT_GT((sol.position_ecef - cfg.receiver_ecef).norm(), 5.0);
    }
}

namespace {

std::string plateauFixture() {
    return std::string(GNSSPP_SOURCE_DIR) + "/tests/fixtures/plateau/marunouchi_lod1.gml";
}

}  // namespace

TEST(CityModelTest, SyntheticStreetMatchesCanyonFormula) {
    // A north-south street 20 m wide between two long blocks rising 25 m
    // above the antenna: the city ray tracer must agree with the closed-form
    // canyon (line of sight, far-wall reflection and its excess path).
    models::CityModel city;
    city.setOrigin(35.68 * kPi / 180.0, 139.76 * kPi / 180.0, 40.0);
    city.addBuilding({Vector3d(10, -400, 0), Vector3d(30, -400, 0), Vector3d(30, 400, 0),
                      Vector3d(10, 400, 0)},
                     -2.0, 25.0);
    city.addBuilding({Vector3d(-30, -400, 0), Vector3d(-10, -400, 0), Vector3d(-10, 400, 0),
                      Vector3d(-30, 400, 0)},
                     -2.0, 25.0);
    city.finalize();
    EXPECT_EQ(city.buildingCount(), 2u);
    EXPECT_EQ(city.wallTriangleCount(), 16u);
    EXPECT_TRUE(city.indoor(Vector3d(20, 0, 0)));
    EXPECT_FALSE(city.indoor(Vector3d(0, 0, 0)));
    EXPECT_FALSE(city.indoor(Vector3d(20, 0, 30)));  // above the roof

    for (const double offset : {0.0, 4.0, -6.0}) {
        models::UrbanCanyonGeometry g;
        g.half_width_m = 10.0;
        g.building_height_m = 25.0;
        g.cross_offset_m = offset;
        const Vector3d p(offset, 0.0, 0.0);
        int nlos = 0;
        for (int az_deg = 30; az_deg <= 330; az_deg += 15) {
            if (az_deg > 150 && az_deg < 210) {
                continue;  // along the street: reflections beyond the blocks' ends
            }
            for (int el_deg = 10; el_deg <= 80; el_deg += 5) {
                const double az = az_deg * kPi / 180.0;
                const double el = el_deg * kPi / 180.0;
                const auto expected = models::urbanCanyonPaths(g, az, el);
                const auto got = city.paths(p, az, el);
                ASSERT_EQ(got.los, expected.los) << az_deg << "/" << el_deg << " offset " << offset;
                ASSERT_EQ(!got.reflections.empty(), expected.reflected)
                    << az_deg << "/" << el_deg << " offset " << offset;
                if (expected.reflected) {
                    EXPECT_NEAR(got.reflections[0].excess_m, expected.excess_m, 1e-6);
                }
                nlos += !expected.los && expected.reflected ? 1 : 0;
            }
        }
        EXPECT_GT(nlos, 10);
    }
}

TEST(CityModelTest, GroundFollowsBuildingBases) {
    // A street climbing to the east: blocks either side stand on the ground
    // at 0 m (west) and 4 m (east). The ground in between is interpolated
    // from their bases; far from any building there is none.
    models::CityModel city;
    city.setOrigin(35.68 * kPi / 180.0, 139.76 * kPi / 180.0, 40.0);
    for (const double y : {-30.0, 10.0}) {
        city.addBuilding({Vector3d(-60, y, 0), Vector3d(-40, y, 0), Vector3d(-40, y + 20, 0),
                          Vector3d(-60, y + 20, 0)},
                         0.0, 20.0);
        city.addBuilding({Vector3d(40, y, 0), Vector3d(60, y, 0), Vector3d(60, y + 20, 0),
                          Vector3d(40, y + 20, 0)},
                         4.0, 24.0);
    }
    city.finalize();
    EXPECT_NEAR(city.groundUp(-40.0, 0.0), 0.0, 0.3);
    EXPECT_NEAR(city.groundUp(40.0, 0.0), 4.0, 0.3);
    EXPECT_NEAR(city.groundUp(0.0, 0.0), 2.0, 0.3);
    EXPECT_LT(city.groundUp(-20.0, 0.0), city.groundUp(20.0, 0.0));
    EXPECT_TRUE(std::isnan(city.groundUp(500.0, 0.0)));

    CityPositioningConfig config;
    EXPECT_EQ(cityAntennaUp(city, config, 40.0, 0.0), 0.0);
    config.follow_terrain = true;
    config.antenna_height_m = 1.5;
    EXPECT_NEAR(cityAntennaUp(city, config, 40.0, 0.0), 5.5, 0.3);
    EXPECT_EQ(cityAntennaUp(city, config, 500.0, 0.0), 0.0);  // no ground: the plane
}

TEST(CityModelTest, OverheadDeckBlocksFromBelowOnly) {
    // A 20 m wide elevated road 6 m above the street, running north: under
    // it the sky straight up is gone, beside it a low satellite to the east
    // passes; on the deck (and within the clearance under it) it is not in
    // the way, and it is neither a building nor a reflector.
    models::CityModel city;
    city.setOrigin(35.68 * kPi / 180.0, 139.76 * kPi / 180.0, 40.0);
    city.addOverhead({Vector3d(-10, -200, 6), Vector3d(10, -200, 6), Vector3d(10, 200, 6),
                      Vector3d(-10, 200, 6)});
    city.finalize();
    EXPECT_EQ(city.overheadTriangleCount(), 2u);
    EXPECT_EQ(city.wallTriangleCount(), 0u);
    const Vector3d up(0, 0, 1);
    const double el = 20.0 * kPi / 180.0;
    const Vector3d east_low(std::cos(el), 0.0, std::sin(el));
    EXPECT_FALSE(city.lineOfSight(Vector3d(0, 0, 0), up));
    EXPECT_TRUE(city.lineOfSight(Vector3d(0, 0, 0), east_low));
    EXPECT_TRUE(city.lineOfSight(Vector3d(0, 0, 8), up));
    EXPECT_TRUE(city.lineOfSight(Vector3d(0, 0, 5.5), up));
    EXPECT_TRUE(city.lineOfSight(Vector3d(30, 0, 0), up));
    EXPECT_FALSE(city.indoor(Vector3d(0, 0, 0)));
    const auto paths = city.paths(Vector3d(0, 0, 0), kPi / 2.0, 80.0 * kPi / 180.0, 2);
    EXPECT_FALSE(paths.los);
    EXPECT_TRUE(paths.reflections.empty());

    // The deck as a level a vehicle could drive on; a 1.5 m thick deck and a
    // second one above it give two levels, at their tops.
    ASSERT_EQ(city.deckLevels(0.0, 0.0).size(), 1u);
    EXPECT_NEAR(city.deckLevels(0.0, 0.0)[0], 6.0, 1e-6);
    EXPECT_TRUE(city.deckLevels(30.0, 0.0).empty());
    models::CityModel stacked;
    stacked.setOrigin(35.68 * kPi / 180.0, 139.76 * kPi / 180.0, 40.0);
    for (const double z : {6.0, 7.5, 18.0}) {
        stacked.addOverhead({Vector3d(-10, -50, z), Vector3d(10, -50, z), Vector3d(10, 50, z),
                             Vector3d(-10, 50, z)});
    }
    stacked.finalize();
    const auto levels = stacked.deckLevels(1.0, 1.0);
    ASSERT_EQ(levels.size(), 2u);
    EXPECT_NEAR(levels[0], 7.5, 1e-6);
    EXPECT_NEAR(levels[1], 18.0, 1e-6);
}

TEST(CityModelTest, LoadsPlateauLod1Fixture) {
    const auto city = models::CityModel::loadCityGml(plateauFixture(), 35.6812, 139.7650, 41.5,
                                                     36.7);
    EXPECT_EQ(city.buildingCount(), 81u);
    EXPECT_GT(city.wallTriangleCount(), 1000u);
    // Street level at the two scenes used in docs/signal_simulation.md.
    EXPECT_FALSE(city.indoor(Vector3d(90.0, -100.0, 0.0)));
    EXPECT_FALSE(city.indoor(Vector3d(70.0, 100.0, 0.0)));
    // The open sky straight up, and a building somewhere around.
    EXPECT_TRUE(city.lineOfSight(Vector3d(90.0, -100.0, 0.0), Vector3d(0, 0, 1)));
    int blocked = 0;
    for (int az = 0; az < 360; az += 10) {
        const double a = az * kPi / 180.0;
        const double e = 15.0 * kPi / 180.0;
        blocked += city.lineOfSight(Vector3d(90.0, -100.0, 0.0),
                                    Vector3d(std::sin(a) * std::cos(e), std::cos(a) * std::cos(e),
                                             std::sin(e)))
                       ? 0
                       : 1;
    }
    EXPECT_GT(blocked, 10);
    const auto radius = models::CityModel::loadCityGml(plateauFixture(), 35.6812, 139.7650, 41.5,
                                                       36.7, 100.0);
    EXPECT_GT(radius.buildingCount(), 0u);
    EXPECT_LT(radius.buildingCount(), city.buildingCount());
}

TEST(CityPositioningTest, PlateauMapAidedRangingRecoversStreetPosition) {
    const NavigationData nav = loadNav();
    auto city = std::make_shared<models::CityModel>(
        models::CityModel::loadCityGml(plateauFixture(), 35.6812, 139.7650, 41.5, 36.7));
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city->toEcef(Vector3d(90.0, -100.0, 0.0));
    cfg.city = city;
    SignalSimulator sim(cfg, nav);

    const double clock_m = -321.0;
    ObservationData obs(cfg.start);
    int nlos = 0;
    int blocked = 0;
    for (const auto& s : sim.satellites()) {
        if (s.kind == PropagationKind::Blocked) {
            ++blocked;
            continue;
        }
        Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(s.prn)),
                      SignalType::GPS_L1CA);
        o.pseudorange = sim.truePseudorange(s.prn, cfg.start) + clock_m +
                        (s.kind == PropagationKind::Nlos ? s.echo_excess_m : 0.0);
        o.has_pseudorange = true;
        o.valid = true;
        obs.addObservation(o);
        nlos += s.kind == PropagationKind::Nlos ? 1 : 0;
    }
    ASSERT_GE(nlos, 3);
    ASSERT_GE(blocked, 1);

    // Seed 40 m off, as an SPP fix in this street is.
    const Vector3d seed = city->toEcef(Vector3d(120.0, -75.0, 0.0));
    const auto r = solveCityPosition(obs, nav, *city, seed);
    ASSERT_TRUE(r.valid);
    EXPECT_LT((r.enu - Vector3d(90.0, -100.0, 0.0)).norm(), 0.5);
    EXPECT_NEAR(r.clock_bias_m, clock_m, 0.5);
    EXPECT_GT(r.candidates, 1000);
    for (const auto& s : r.satellites) {
        for (const auto& t : sim.satellites()) {
            if (t.prn == s.satellite.prn) {
                EXPECT_EQ(!s.predicted_los, t.kind == PropagationKind::Nlos) << "G" << t.prn;
                EXPECT_LT(std::abs(s.residual_m), 0.5) << "G" << t.prn;
            }
        }
    }
}

TEST(CityParticleFilterTest, SettlesOnTheStreetDespiteAWrongSppFix) {
    const NavigationData nav = loadNav();
    auto city = std::make_shared<models::CityModel>(
        models::CityModel::loadCityGml(plateauFixture(), 35.6812, 139.7650, 41.5, 36.7));
    const Vector3d truth_enu(90.0, -100.0, 0.0);
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city->toEcef(truth_enu);
    cfg.city = city;
    SignalSimulator sim(cfg, nav);

    const auto epochAt = [&](double dt) {
        const GNSSTime t = cfg.start + dt;
        ObservationData obs(t);
        for (const auto& s : sim.satellites()) {
            if (s.kind == PropagationKind::Blocked) {
                continue;
            }
            Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(s.prn)),
                          SignalType::GPS_L1CA);
            o.pseudorange = sim.truePseudorange(s.prn, t) + 50.0 + 0.3 * dt +
                            (s.kind == PropagationKind::Nlos ? s.echo_excess_m : 0.0);
            o.has_pseudorange = true;
            o.valid = true;
            obs.addObservation(o);
        }
        return obs;
    };

    // The measurement model prefers the true point to its neighbours.
    {
        const ObservationData obs = epochAt(0.0);
        const CityRangingEpoch epoch(obs, nav, *city);
        EXPECT_GE(epoch.satelliteCount(), 6u);
        const double at_truth = epoch.cost(truth_enu);
        EXPECT_LT(at_truth, 1.0);
        EXPECT_GT(epoch.cost(truth_enu + Vector3d(5.0, 0.0, 0.0)), at_truth + 10.0);
    }

    CityParticleFilterConfig pf_config;
    pf_config.particles = 500;
    CityParticleFilter pf(*city, pf_config);
    EXPECT_FALSE(pf.update(epochAt(0.0), nav, nullptr, nullptr).valid);  // nothing to start from
    EXPECT_FALSE(pf.initialized());

    // A static receiver whose SPP fixes wander 25-40 m off, as in a canyon.
    const Vector3d zero = Vector3d::Zero();
    CityParticleFilterResult r;
    for (int k = 0; k < 20; ++k) {
        const double a = 0.7 * k;
        const Vector3d spp = city->toEcef(truth_enu + Vector3d((25.0 + k % 4 * 5.0) * std::cos(a),
                                                               (25.0 + k % 4 * 5.0) * std::sin(a),
                                                               0.0));
        r = pf.update(epochAt(k), nav, &spp, &zero);
        ASSERT_TRUE(r.valid) << k;
    }
    EXPECT_LT((r.enu - truth_enu).norm(), 1.0);
    EXPECT_LT(r.spread_m, 2.0);
    EXPECT_GT(r.effective_particles, 1.0);

    // Elevation / C/N0 weighting keeps exact pseudoranges exact.
    CityPositioningConfig weighted;
    weighted.weight_residuals = true;
    const auto w = solveCityPosition(epochAt(0.0), nav, *city, city->toEcef(truth_enu), weighted);
    ASSERT_TRUE(w.valid);
    EXPECT_LT((w.enu - truth_enu).norm(), 0.5);
    const CityRangingEpoch weighted_epoch(epochAt(0.0), nav, *city, weighted);
    EXPECT_LT(weighted_epoch.cost(truth_enu), 1.0);
}

TEST(CodeDifferentialTest, BaseStationRemovesCommonRangeErrors) {
    // Base and rover 1 km apart see the same per-satellite range errors (an
    // orbit, clock or ionosphere the broadcast model gets wrong) and their
    // own clocks. SPP on the rover is metres off; corrected by the base it
    // is back on the truth.
    const NavigationData nav = loadNav();
    const Vector3d base = geodetic2ecef(35.6812 * kPi / 180.0, 139.7650 * kPi / 180.0, 41.5);
    const Vector3d rover = geodetic2ecef(35.6900 * kPi / 180.0, 139.7700 * kPi / 180.0, 45.0);
    const auto epochAt = [&](const Vector3d& at, double t, double clock_m, int drop_prn) {
        SignalSimulatorConfig cfg;
        cfg.start = GNSSTime(2324, kStartTow);
        cfg.receiver_ecef = at;
        SignalSimulator sim(cfg, nav);
        ObservationData obs(cfg.start + t);
        for (const auto& s : sim.satellites()) {
            if (s.prn == drop_prn) {
                continue;
            }
            Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(s.prn)),
                          SignalType::GPS_L1CA);
            const double common = 2.0 + static_cast<double>((s.prn * 7) % 13);
            o.pseudorange = sim.truePseudorange(s.prn, obs.time) + clock_m + common;
            o.has_pseudorange = true;
            o.valid = true;
            obs.addObservation(o);
        }
        return obs;
    };

    ObservationData plain = epochAt(rover, 0.5, 30.0, -1);
    SPPProcessor spp;
    const auto before = spp.processEpoch(plain, nav);
    ASSERT_TRUE(before.isValid());
    EXPECT_GT((before.position_ecef - rover).norm(), 3.0);

    CodeDifferential dgnss(base);
    dgnss.addBaseEpoch(epochAt(base, 0.0, -80.0, -1), nav);
    dgnss.addBaseEpoch(epochAt(base, 1.0, -80.0, -1), nav);
    EXPECT_EQ(dgnss.baseEpochCount(), 2u);
    ObservationData corrected = epochAt(rover, 0.5, 30.0, -1);
    const int n = dgnss.apply(corrected);
    EXPECT_EQ(n, static_cast<int>(corrected.observations.size()));
    SPPProcessor spp2;
    const auto after = spp2.processEpoch(corrected, nav);
    ASSERT_TRUE(after.isValid());
    EXPECT_LT((after.position_ecef - rover).norm(), 0.3);

    // A satellite the base does not track is dropped; far from any base
    // epoch nothing is corrected.
    CodeDifferential partial(base);
    const ObservationData base_missing = epochAt(base, 0.0, -80.0, corrected.observations[0].satellite.prn);
    partial.addBaseEpoch(base_missing, nav);
    ObservationData some = epochAt(rover, 0.0, 30.0, -1);
    EXPECT_EQ(partial.apply(some), static_cast<int>(some.observations.size()) - 1);
    EXPECT_FALSE(some.observations[0].has_pseudorange);
    ObservationData late = epochAt(rover, 5.0, 30.0, -1);
    EXPECT_EQ(partial.apply(late), 0);
}

TEST(CityShadowMatchingTest, CnoFitsThePredictedLineOfSight) {
    // Strong signals where the PLATEAU fixture leaves line of sight, weak
    // ones where it blocks: the true point explains the C/N0 better than
    // places across the blocks.
    EXPECT_GT(cityLineOfSightProbability(45.0, 0.8), 0.85);
    EXPECT_LT(cityLineOfSightProbability(22.0, 0.8), 0.15);
    EXPECT_GE(cityLineOfSightProbability(0.0, 0.8), 0.1);
    EXPECT_LT(cityLineOfSightProbability(33.0, 1.4), cityLineOfSightProbability(33.0, 0.2));

    const NavigationData nav = loadNav();
    auto city = std::make_shared<models::CityModel>(
        models::CityModel::loadCityGml(plateauFixture(), 35.6812, 139.7650, 41.5, 36.7));
    const Vector3d truth_enu(90.0, -100.0, 0.0);
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city->toEcef(truth_enu);
    cfg.city = city;
    SignalSimulator sim(cfg, nav);
    ObservationData obs(cfg.start);
    int blocked = 0;
    for (const auto& sat : sim.satellites()) {
        Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(sat.prn)),
                      SignalType::GPS_L1CA);
        o.pseudorange = sim.truePseudorange(sat.prn, obs.time) + 50.0;
        const bool los =
            sat.kind == PropagationKind::Los || sat.kind == PropagationKind::LosMultipath;
        o.snr = los ? 45.0 : 25.0;
        blocked += !los;
        o.has_pseudorange = true;
        o.valid = true;
        obs.addObservation(o);
    }
    ASSERT_GT(blocked, 0);
    const CityRangingEpoch epoch(obs, nav, *city);
    const double at_truth = epoch.shadowLogLikelihood(truth_enu);
    EXPECT_GT(at_truth, -0.5 * static_cast<double>(epoch.satelliteCount()));
    int worse = 0;
    int outdoor = 0;
    for (double dx = -60.0; dx <= 60.0; dx += 20.0) {
        for (double dy = -60.0; dy <= 60.0; dy += 20.0) {
            const Vector3d p = truth_enu + Vector3d(dx, dy, 0.0);
            if ((dx == 0.0 && dy == 0.0) || city->indoor(p)) {
                continue;
            }
            ++outdoor;
            worse += epoch.shadowLogLikelihood(p) < at_truth;
        }
    }
    ASSERT_GT(outdoor, 10);
    EXPECT_GT(worse, outdoor * 3 / 4);
}

TEST(CityParticleFilterTest, CoastsUnderAStructure) {
    // A deck from 20 m east onward, 8 m up. The receiver starts in the open
    // and drives east at 10 m/s; under the deck its signals are weak and the
    // model sees almost no sky either, so the filter moves on the velocity
    // alone, for at most coast_max_s.
    const NavigationData nav = loadNav();
    models::CityModel city;
    city.setOrigin(35.6812 * kPi / 180.0, 139.7650 * kPi / 180.0, 41.5);
    city.addOverhead({Vector3d(20, -2000, 8), Vector3d(2000, -2000, 8),
                      Vector3d(2000, 2000, 8), Vector3d(20, 2000, 8)});
    city.finalize();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city.toEcef(Vector3d::Zero());
    SignalSimulator sim(cfg, nav);
    const auto epochAt = [&](double dt, double snr) {
        // Pseudoranges of the start point: under the deck they only feed
        // the (skipped) update.
        ObservationData obs(cfg.start + dt);
        for (const auto& sat : sim.satellites()) {
            Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(sat.prn)),
                          SignalType::GPS_L1CA);
            o.pseudorange = sim.truePseudorange(sat.prn, obs.time) + 50.0;
            o.snr = snr;
            o.has_pseudorange = true;
            o.valid = true;
            obs.addObservation(o);
        }
        return obs;
    };
    CityParticleFilterConfig config;
    config.particles = 200;
    config.init_sigma_m = 1.0;
    config.reset_fraction = 0.0;
    config.coast_max_s = 12.0;
    const Vector3d spp = cfg.receiver_ecef;
    const Vector3d velocity = enu2ecef(Vector3d(10.0, 0.0, 0.0), city.originLat(), city.originLon());

    CityParticleFilter pf(city, config);
    const auto first = pf.update(epochAt(0.0, 45.0), nav, &spp, &velocity);
    ASSERT_TRUE(first.valid);
    EXPECT_FALSE(first.coasting);
    Vector3d last = first.enu;
    for (const double t : {10.0, 11.0, 12.0}) {
        const auto r = pf.update(epochAt(t, 22.0), nav, nullptr, &velocity);
        ASSERT_TRUE(r.valid) << t;
        EXPECT_TRUE(r.coasting) << t;
        EXPECT_NEAR(r.enu.x(), last.x() + (t == 10.0 ? 100.0 : 10.0), 2.0) << t;
        EXPECT_NEAR(r.enu.y(), last.y(), 2.0) << t;
        last = r.enu;
    }
    EXPECT_FALSE(pf.update(epochAt(13.0, 22.0), nav, nullptr, &velocity).coasting);  // limit

    // Strong signals over the deck: the vehicle is on it, no coasting.
    CityParticleFilter strong(city, config);
    strong.update(epochAt(0.0, 45.0), nav, &spp, &velocity);
    const auto on_deck = strong.update(epochAt(10.0, 45.0), nav, nullptr, &velocity);
    EXPECT_FALSE(on_deck.coasting);
    // ... and the antenna is put on the deck (8 m), where the sky is open.
    ASSERT_TRUE(on_deck.valid);
    EXPECT_NEAR(on_deck.enu.z(), 8.0 + config.ranging.antenna_height_m, 0.5);

    config.coast_when_blocked = false;
    CityParticleFilter no_coast(city, config);
    no_coast.update(epochAt(0.0, 45.0), nav, &spp, &velocity);
    EXPECT_FALSE(no_coast.update(epochAt(10.0, 22.0), nav, nullptr, &velocity).coasting);
}

TEST(CityRangingEpochTest, RefineSolvesOnTheSatellitesInLineOfSight) {
    // Open sky plus one wall: least squares from a start 5 m off lands on
    // the truth, and a bad range is dropped.
    const NavigationData nav = loadNav();
    models::CityModel city;
    city.setOrigin(35.6812 * kPi / 180.0, 139.7650 * kPi / 180.0, 41.5);
    city.addBuilding({Vector3d(500, 500, 0), Vector3d(510, 500, 0), Vector3d(510, 510, 0),
                      Vector3d(500, 510, 0)},
                     -2.0, 10.0);
    city.finalize();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city.toEcef(Vector3d::Zero());
    SignalSimulator sim(cfg, nav);
    ObservationData obs(cfg.start);
    int i = 0;
    for (const auto& sat : sim.satellites()) {
        Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(sat.prn)),
                      SignalType::GPS_L1CA);
        o.pseudorange = sim.truePseudorange(sat.prn, obs.time) + 50.0 + (i++ == 0 ? 40.0 : 0.0);
        o.snr = 47.0;
        o.has_pseudorange = true;
        o.valid = true;
        obs.addObservation(o);
    }
    ASSERT_GE(i, 8);
    CityPositioningConfig config;
    const CityRangingEpoch epoch(obs, nav, city, config);
    Vector3d refined;
    int used = 0;
    ASSERT_TRUE(epoch.refine(Vector3d(4.0, 3.0, 0.0), &refined, &used));
    EXPECT_LT(std::hypot(refined.x(), refined.y()), 0.5);
    EXPECT_EQ(used, i - 1);
    // Inside a building there is nothing to refine.
    EXPECT_FALSE(epoch.refine(Vector3d(505.0, 505.0, 0.0), &refined));
}

TEST(CityParticleFilterTest, PolishedFixTightensTheCloud) {
    // Open street: the polish is kept, and fed back it narrows the cloud.
    const NavigationData nav = loadNav();
    models::CityModel city;
    city.setOrigin(35.6812 * kPi / 180.0, 139.7650 * kPi / 180.0, 41.5);
    city.addBuilding({Vector3d(500, 500, 0), Vector3d(510, 500, 0), Vector3d(510, 510, 0),
                      Vector3d(500, 510, 0)},
                     -2.0, 10.0);
    city.finalize();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city.toEcef(Vector3d::Zero());
    SignalSimulator sim(cfg, nav);
    const auto epochAt = [&](double dt) {
        ObservationData obs(cfg.start + dt);
        for (const auto& sat : sim.satellites()) {
            Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(sat.prn)),
                          SignalType::GPS_L1CA);
            o.pseudorange = sim.truePseudorange(sat.prn, obs.time) + 50.0;
            o.snr = 47.0;
            o.has_pseudorange = true;
            o.valid = true;
            obs.addObservation(o);
        }
        return obs;
    };
    const auto spreadAfter = [&](double feed) {
        CityParticleFilterConfig config;
        config.particles = 300;
        config.refine_max_shift_m = 3.0;
        config.refine_feed_sigma_m = feed;
        CityParticleFilter pf(city, config);
        const Vector3d spp = cfg.receiver_ecef;
        CityParticleFilterResult r;
        for (int k = 0; k < 5; ++k) {
            r = pf.update(epochAt(k), nav, &spp, nullptr);
            EXPECT_TRUE(r.valid);
        }
        EXPECT_TRUE(r.refined);
        EXPECT_LT(std::hypot(r.enu.x(), r.enu.y()), 0.5);
        return r.spread_m;
    };
    EXPECT_LT(spreadAfter(1.0), 0.8 * spreadAfter(0.0));
}

// A receiver moving at (5, -3, 0.2) m/s ENU with a drifting clock, seen at 1 Hz.
struct MovingReceiver {
    static constexpr double kLat = 35.6812 * kPi / 180.0;
    static constexpr double kLon = 139.7650 * kPi / 180.0;
    const NavigationData nav = loadNav();
    const Matrix3d r = [] {
        const double lat = kLat;
        const double lon = kLon;
        Matrix3d m;
        m << -std::sin(lon), -std::sin(lat) * std::cos(lon), std::cos(lat) * std::cos(lon),
            std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat) * std::sin(lon), 0.0,
            std::cos(lat), std::sin(lat);
        return m;
    }();
    const Vector3d x0 = geodetic2ecef(kLat, kLon, 40.0);
    const Vector3d v = r * Vector3d(5.0, -3.0, 0.2);

    /// Epoch `k`; from epoch 1 on `slip_prn` (0: none) is slipped by 25 cycles.
    ObservationData epochAt(int k, int slip_prn) const;
};

ObservationData MovingReceiver::epochAt(int k, int slip_prn) const {
    const double c = constants::SPEED_OF_LIGHT;
    const double lambda = c / constants::GPS_L1_FREQ;
    const GNSSTime t0(2324, kStartTow);
    // Range, satellite clock and range rate as CarrierVelocity and CarrierTrack model them.
    const auto model = [&](const Ephemeris& eph, const GNSSTime& t, const Vector3d& x,
                           double* range, double* clk) {
        Vector3d pos;
        Vector3d vel;
        double drift = 0.0;
        GNSSTime tx = t - 0.075;
        eph.calculateSatelliteState(tx, pos, vel, *clk, drift);
        tx = t - (pos - x).norm() / c;
        eph.calculateSatelliteState(tx, pos, vel, *clk, drift);
        const double rho0 = (pos - x).norm() + c * *clk;
        tx = t - rho0 / c - *clk;
        eph.calculateSatelliteState(tx, pos, vel, *clk, drift);
        const double theta = constants::OMEGA_E * (pos - x).norm() / c;
        const Vector3d rot(std::cos(theta) * pos.x() + std::sin(theta) * pos.y(),
                           -std::sin(theta) * pos.x() + std::cos(theta) * pos.y(), pos.z());
        *range = (rot - x).norm();
        return rho0;
    };
    const GNSSTime t = t0 + static_cast<double>(k);
    const Vector3d x = x0 + v * k;
    const double receiver_clock_m = 100.0 + 30.0 * k;  // 30 m/s drift
    ObservationData obs(t);
    for (int prn = 1; prn <= 32; ++prn) {
        const SatelliteId sat(GNSSSystem::GPS, static_cast<uint8_t>(prn));
        const Ephemeris* eph = nav.getEphemeris(sat, t);
        if (eph == nullptr) {
            continue;
        }
        double range = 0.0;
        double clk = 0.0;
        const double pr = model(*eph, t, x, &range, &clk);
        const Vector3d up = r.col(2);
        Vector3d pos;
        Vector3d vel;
        double c2 = 0.0;
        double drift = 0.0;
        eph->calculateSatelliteState(t, pos, vel, c2, drift);
        if ((pos - x).normalized().dot(up) < 0.3) {
            continue;
        }
        double range1 = 0.0;
        double clk1 = 0.0;
        model(*eph, t + 0.01, x + v * 0.01, &range1, &clk1);
        const double rate = (range1 - c * clk1 - (range - c * clk)) / 0.01 + 30.0;
        Observation o(sat, SignalType::GPS_L1CA);
        o.pseudorange = pr;
        o.has_pseudorange = true;
        o.carrier_phase =
            (range - c * clk + receiver_clock_m) / lambda + 1000.0 * prn +
            (prn == slip_prn && k > 0 ? 25.0 : 0.0);
        o.has_carrier_phase = true;
        o.doppler = -rate / lambda;
        o.has_doppler = true;
        o.snr = 45.0;
        o.valid = true;
        obs.addObservation(o);
    }
    return obs;
}

TEST(CarrierVelocityTest, RecoversTheVelocityAndDropsASlip) {
    // The time-differenced carrier gives the velocity back; a slipped satellite
    // fails the Doppler-phase check.
    const MovingReceiver rx;
    const ObservationData first = rx.epochAt(0, 0);
    ASSERT_GE(first.observations.size(), 7u);
    const int slip_prn = first.observations.front().satellite.prn;
    CarrierVelocity tdcp;
    EXPECT_FALSE(tdcp.update(first, rx.nav, rx.x0).ok);  // nothing to difference yet
    const auto result = tdcp.update(rx.epochAt(1, slip_prn), rx.nav, rx.x0);
    ASSERT_TRUE(result.ok);
    EXPECT_LT((result.velocity_ecef - rx.v).norm(), 0.02);
    EXPECT_EQ(result.rows, static_cast<int>(first.observations.size()) - 1);
    EXPECT_LT(result.sigma_mps, 0.05);
}

TEST(CarrierTrackTest, DisplacementSurvivesASlipAndNotAGap) {
    const MovingReceiver rx;
    const int slip_prn = rx.epochAt(0, 0).observations.front().satellite.prn;
    const Vector3d off(30.0, -20.0, 10.0);  // the position need not be exact
    CarrierDisplacement displacement;
    EXPECT_FALSE(displacement.update(rx.epochAt(0, 0), rx.nav, rx.x0 + off).ok);
    const auto step = displacement.update(rx.epochAt(1, slip_prn), rx.nav, rx.x0 + off);
    ASSERT_TRUE(step.ok);
    EXPECT_EQ(step.doppler_s, 0.0);
    EXPECT_LT((step.ecef - rx.v).norm(), 0.02);
    EXPECT_EQ(step.satellites, static_cast<int>(rx.epochAt(1, 0).observations.size()) - 1);
    const auto gap = displacement.update(rx.epochAt(3, slip_prn), rx.nav, rx.x0);  // 2 s
    EXPECT_FALSE(gap.ok);
    EXPECT_EQ(gap.doppler_s, 0.0);
    ObservationData few = rx.epochAt(4, slip_prn);
    few.observations.resize(4);
    EXPECT_FALSE(displacement.update(few, rx.nav, rx.x0).ok);
}

TEST(CarrierTrackTest, DopplerBridgesACarrierBreak) {
    const MovingReceiver rx;
    CarrierDisplacement displacement;
    displacement.update(rx.epochAt(0, 0), rx.nav, rx.x0);
    ObservationData broken = rx.epochAt(1, 0);
    for (auto& o : broken.observations) {
        o.loss_of_lock = true;
    }
    broken.observations.front().doppler += 50.0;  // an outlier
    const auto step = displacement.update(broken, rx.nav, rx.x0);
    EXPECT_FALSE(step.ok);
    EXPECT_NEAR(step.doppler_s, 1.0, 1e-9);
    EXPECT_LT((step.ecef - rx.v).norm(), 0.05);
}

TEST(SatelliteAgreementTest, CountsTheSatellitesThatAgreeInPhaseAndCode) {
    const MovingReceiver rx;
    const ObservationData rover = rx.epochAt(10, 0);
    const ObservationData base = rx.epochAt(9, 0);  // 1 s older, as a held base epoch
    const Vector3d base_ecef = rx.x0 + rx.v * 9;
    const Vector3d truth = rx.x0 + rx.v * 10;
    const auto share = [&](const ObservationData& obs, const Vector3d& position) {
        return satelliteAgreement(obs, base, rx.nav, base_ecef, position);
    };
    EXPECT_DOUBLE_EQ(share(rover, truth), 1.0);
    EXPECT_LT(share(rover, truth + rx.r * Vector3d(0.6, -10.6, 9.6)), 0.5);

    // Reflections: two satellites 8 m long in code, one off by 0.4 cycles in phase.
    ObservationData echoes = rover;
    ASSERT_GE(echoes.observations.size(), 7U);
    echoes.observations[0].pseudorange += 8.0;
    echoes.observations[1].pseudorange += 8.0;
    echoes.observations[2].carrier_phase += 0.4;
    int in_view = 0;
    int bad = 0;
    for (std::size_t i = 0; i < rover.observations.size(); ++i) {
        ObservationData one = rover;  // a single wrong satellite tells whether it is counted
        one.observations[i].pseudorange += 8.0;
        const bool counted = share(one, truth) < 1.0;
        in_view += counted ? 1 : 0;
        bad += counted && i < 3 ? 1 : 0;
    }
    ASSERT_GT(in_view, bad);
    EXPECT_NEAR(share(echoes, truth), 1.0 - static_cast<double>(bad) / in_view, 1e-9);

    ObservationData few = rover;
    few.observations.resize(2);
    EXPECT_TRUE(std::isnan(share(few, truth)));
}

/// Steps and solutions of a rover moving 5 m/s along y at 5 Hz.
struct TrackScene {
    static constexpr double kDt = 0.2;
    const GNSSTime t0{2324, 1000.0};
    const Vector3d move{0.0, 1.0, 0.0};
    std::vector<CarrierDisplacement::Step> steps;
    std::vector<PositionSolution> out;

    /// One epoch whose position is `off_m` off the truth.
    void add(double off_m, SolutionStatus status = SolutionStatus::FIXED) {
        const int k = static_cast<int>(steps.size());
        CarrierDisplacement::Step step;
        step.time = t0 + kDt * k;
        step.ok = k != 0;
        step.ecef = step.ok ? move : Vector3d::Zero();
        steps.push_back(step);
        PositionSolution s;
        s.time = step.time;
        s.status = status;
        s.position_ecef = Vector3d(6378137.0, 0.0, 0.0) + move * k + Vector3d(0.0, 0.0, off_m);
        s.position_covariance = Matrix3d::Identity() * 0.01;
        out.push_back(s);
    }
    void addMany(int count, double off_m, SolutionStatus status = SolutionStatus::FIXED) {
        for (int i = 0; i < count; ++i) {
            add(off_m, status);
        }
    }
    /// The last step has no carrier solution; Doppler bridges it or not.
    void breakLastStep(bool doppler) {
        steps.back().ok = false;
        steps.back().doppler_s = doppler ? kDt : 0.0;
        if (!doppler) {
            steps.back().ecef.setZero();
        }
    }
    int check(double limit_m = 0.3, double drift_mps = 0.03) {
        return demoteFixesOffCarrierTrack(out, steps, limit_m, drift_mps);
    }
};

TEST(CarrierTrackTest, DemotesAFixOffTheTrackUntilTheTrackBreaks) {
    TrackScene scene;
    scene.addMany(20, 0.0);
    scene.add(1.0);                          // 20: off the track
    scene.add(9.0, SolutionStatus::FLOAT);   // 21: not a FIX, not checked
    scene.add(0.1);                          // 22: back on it
    scene.add(1.0);
    scene.breakLastStep(false);              // 23: the track ends, nothing to check against
    scene.add(1.1);                          // 24: on the new one
    scene.out.erase(scene.out.begin() + 10);  // removed by another guard
    EXPECT_EQ(scene.check(), 1);
    EXPECT_EQ(scene.out[19].status, SolutionStatus::FLOAT);
    EXPECT_NEAR(scene.out[19].position_covariance(0, 0), 0.01 + 1.0, 1e-6);
    EXPECT_EQ(scene.out[20].status, SolutionStatus::FLOAT);
    EXPECT_NEAR(scene.out[20].position_covariance(0, 0), 0.01, 1e-9);
    for (std::size_t i = 21; i < scene.out.size(); ++i) {
        EXPECT_EQ(scene.out[i].status, SolutionStatus::FIXED) << i;
    }
}

TEST(CarrierTrackTest, LimitGrowsWithTheAgeOfTheLastFix) {
    TrackScene scene;
    scene.addMany(10, 0.0);
    scene.addMany(10, 9.0, SolutionStatus::FLOAT);
    scene.add(0.45);  // 2.2 s after the last FIX
    TrackScene wide = scene;
    EXPECT_EQ(scene.check(0.3, 0.03), 1);
    EXPECT_EQ(wide.check(0.3, 0.3), 0);
}

TEST(CarrierTrackTest, LimitStopsGrowing) {
    for (const double off_m : {0.45, 0.6}) {  // the limit ends at 0.3 + 0.2 m
        TrackScene scene;
        scene.addMany(10, 0.0);
        scene.addMany(100, 9.0, SolutionStatus::FLOAT);  // 20 s: 0.03 m/s would allow 0.9 m
        scene.add(off_m);
        EXPECT_EQ(scene.check(), off_m > 0.5 ? 1 : 0) << off_m;
    }
}

TEST(CarrierTrackTest, SmallStepsInOneDirectionAddUp) {
    TrackScene scene;
    scene.addMany(25, 0.0);
    for (int i = 1; i <= 10; ++i) {
        scene.add(0.15 * i);  // each within 0.3 m of the one before
    }
    EXPECT_GE(scene.check(), 7);
    EXPECT_EQ(scene.out.back().status, SolutionStatus::FLOAT);
}

TEST(CarrierTrackTest, DopplerBridgeChecksTheFirstFixAfterABreak) {
    for (const double off_m : {0.35, 2.0}) {
        TrackScene scene;
        scene.addMany(10, 0.0);
        scene.add(off_m);
        scene.breakLastStep(true);  // the limit is 0.3 + 0.03 * 0.2 + 0.5 * 0.2 m
        scene.addMany(20, off_m);
        scene.check();
        const auto& first = scene.out[10];
        if (off_m < 0.4) {
            EXPECT_EQ(first.status, SolutionStatus::FIXED);
            continue;
        }
        EXPECT_EQ(first.status, SolutionStatus::FLOAT);
        EXPECT_EQ(scene.out[19].status, SolutionStatus::FLOAT);  // 1.8 s of agreement
        EXPECT_EQ(scene.out[20].status, SolutionStatus::FIXED);  // 2 s take the track over
    }
}

TEST(CarrierTrackTest, LongAgreementOffAnUnbrokenTrackTakesItOver) {
    // A wrong first FIX held for 2 s has settled the track; for less it has not.
    for (const auto& [wrong, demoted] : {std::pair{11, 100}, std::pair{10, 10}}) {
        TrackScene scene;
        scene.addMany(wrong, 2.0);
        scene.addMany(120, 0.0);
        EXPECT_EQ(scene.check(), demoted) << wrong;  // 20 s or 2 s
        EXPECT_EQ(scene.out[wrong + demoted - 1].status, SolutionStatus::FLOAT);
        EXPECT_EQ(scene.out[wrong + demoted].status, SolutionStatus::FIXED);
    }
}

TEST(CarrierTrackTest, OneWrongFixAfterABridgeDoesNotLockTheRightOnesOut) {
    // GICI 4.2, TOW 115758-115778: within the limit that the bridge had widened,
    // one FIX 1.4 m off became the track and kept 15 s of right FIX out.
    TrackScene scene;
    scene.addMany(20, 0.0);
    for (int i = 0; i < 15; ++i) {
        scene.add(0.0, SolutionStatus::FLOAT);
        scene.breakLastStep(true);
    }
    scene.add(1.4);  // the limit is 0.3 + 0.1 + 0.5 * 3 m
    scene.addMany(75, 0.0);
    EXPECT_EQ(scene.check(), 10);
    EXPECT_EQ(scene.out[35].status, SolutionStatus::FIXED);
    EXPECT_EQ(scene.out[36 + 9].status, SolutionStatus::FLOAT);
    EXPECT_EQ(scene.out[36 + 10].status, SolutionStatus::FIXED);
}

TEST(CityRangingEpochTest, Cn0VarianceDiscountsAWeakBiasedRange) {
    // Open sky; one satellite at 25 dB-Hz is 4 m long. MRTKLIB's C/N0
    // variance (uncapped) lets it pull the polish less than the default
    // weighting (at most 4x in sigma).
    const NavigationData nav = loadNav();
    models::CityModel city;
    city.setOrigin(35.6812 * kPi / 180.0, 139.7650 * kPi / 180.0, 41.5);
    city.addBuilding({Vector3d(500, 500, 0), Vector3d(510, 500, 0), Vector3d(510, 510, 0),
                      Vector3d(500, 510, 0)},
                     -2.0, 10.0);
    city.finalize();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city.toEcef(Vector3d::Zero());
    SignalSimulator sim(cfg, nav);
    ObservationData obs(cfg.start);
    int i = 0;
    for (const auto& sat : sim.satellites()) {
        Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(sat.prn)),
                      SignalType::GPS_L1CA);
        const bool weak = i++ == 0;
        o.pseudorange = sim.truePseudorange(sat.prn, obs.time) + 50.0 + (weak ? 4.0 : 0.0);
        o.snr = weak ? 25.0 : 48.0;
        o.has_pseudorange = true;
        o.valid = true;
        obs.addObservation(o);
    }
    ASSERT_GE(i, 8);
    const auto errorWith = [&](bool cn0) {
        CityPositioningConfig config;
        config.weight_residuals = true;
        config.cn0_variance = cn0;
        const CityRangingEpoch epoch(obs, nav, city, config);
        Vector3d refined;
        int used = 0;
        EXPECT_TRUE(epoch.refine(Vector3d::Zero(), &refined, &used));
        EXPECT_EQ(used, i);  // 4 m is not an outlier
        return refined.norm();
    };
    const double mrtklib = errorWith(true);
    EXPECT_LT(mrtklib, 0.5 * errorWith(false));
    EXPECT_LT(mrtklib, 0.1);
}

TEST(CityRangingEpochTest, CauchyLossTempersOneLongRange) {
    // Open sky; one range 8 m long. Its square costs 64 m^2; the Cauchy
    // loss with k = 6 m about 37 m^2.
    const NavigationData nav = loadNav();
    models::CityModel city;
    city.setOrigin(35.6812 * kPi / 180.0, 139.7650 * kPi / 180.0, 41.5);
    city.addBuilding({Vector3d(500, 500, 0), Vector3d(510, 500, 0), Vector3d(510, 510, 0),
                      Vector3d(500, 510, 0)},
                     -2.0, 10.0);
    city.finalize();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city.toEcef(Vector3d::Zero());
    SignalSimulator sim(cfg, nav);
    ObservationData obs(cfg.start);
    int i = 0;
    for (const auto& sat : sim.satellites()) {
        Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(sat.prn)),
                      SignalType::GPS_L1CA);
        o.pseudorange = sim.truePseudorange(sat.prn, obs.time) + 50.0 + (i++ == 0 ? 8.0 : 0.0);
        o.snr = 47.0;
        o.has_pseudorange = true;
        o.valid = true;
        obs.addObservation(o);
    }
    ASSERT_GE(i, 8);
    const auto costWith = [&](double k) {
        CityPositioningConfig config;
        config.cauchy_k_m = k;
        const CityRangingEpoch epoch(obs, nav, city, config);
        return epoch.cost(Vector3d::Zero());
    };
    const double square = costWith(0.0);
    const double cauchy = costWith(6.0);
    EXPECT_NEAR(square, 64.0, 8.0);
    EXPECT_NEAR(cauchy, 36.0 * std::log1p(64.0 / 36.0), 6.0);
}

TEST(CityParticleFilterTest, SppCountsAsMuchAsTheSkyIsOpen) {
    // Open street (no buildings): the SPP fix's sigma follows the share of
    // satellites whose C/N0 says line of sight.
    const NavigationData nav = loadNav();
    models::CityModel city;
    city.setOrigin(35.6812 * kPi / 180.0, 139.7650 * kPi / 180.0, 41.5);
    city.addBuilding({Vector3d(500, 500, 0), Vector3d(510, 500, 0), Vector3d(510, 510, 0),
                      Vector3d(500, 510, 0)},
                     -2.0, 10.0);
    city.finalize();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.receiver_ecef = city.toEcef(Vector3d::Zero());
    SignalSimulator sim(cfg, nav);
    const auto epochAt = [&](double dt, int weak) {
        ObservationData obs(cfg.start + dt);
        int i = 0;
        for (const auto& sat : sim.satellites()) {
            Observation o(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(sat.prn)),
                          SignalType::GPS_L1CA);
            o.pseudorange = sim.truePseudorange(sat.prn, obs.time) + 50.0;
            o.snr = i++ < weak ? 20.0 : 47.0;
            o.has_pseudorange = true;
            o.valid = true;
            obs.addObservation(o);
        }
        return obs;
    };
    const int n = static_cast<int>(epochAt(0.0, 0).observations.size());
    ASSERT_GE(n, 8);
    CityParticleFilterConfig config;
    config.particles = 100;
    config.spp_open_sigma_m = 2.0;
    CityParticleFilter pf(city, config);
    const Vector3d spp = cfg.receiver_ecef;
    const auto open = pf.update(epochAt(0.0, 0), nav, &spp, nullptr);
    ASSERT_TRUE(open.valid);
    EXPECT_DOUBLE_EQ(open.spp_sigma_m, 2.0);
    const int weak = n / 5;  // 80% or a little more in line of sight
    const double f = static_cast<double>(n - weak) / n;
    const auto partial = pf.update(epochAt(1.0, weak), nav, &spp, nullptr);
    EXPECT_NEAR(partial.spp_sigma_m, 2.0 * std::pow(10.0, std::max(0.0, 0.9 - f) / 0.2), 1e-9);
    EXPECT_GT(partial.spp_sigma_m, 2.0);
    EXPECT_EQ(pf.update(epochAt(2.0, n / 2), nav, &spp, nullptr).spp_sigma_m, 0.0);  // closed
    EXPECT_EQ(pf.update(epochAt(3.0, 0), nav, nullptr, nullptr).spp_sigma_m, 0.0);   // no fix
}

TEST(CityModelTest, SkylineMatchesTheStreetWalls) {
    // Walls 10 m either side of a north-south street, 25 m above the antenna:
    // across the street the skyline is atan(25 sin(az) / 10).
    models::CityModel city;
    city.setOrigin(35.68 * kPi / 180.0, 139.76 * kPi / 180.0, 40.0);
    city.addBuilding({Vector3d(10, -400, 0), Vector3d(30, -400, 0), Vector3d(30, 400, 0),
                      Vector3d(10, 400, 0)},
                     -2.0, 25.0);
    city.addBuilding({Vector3d(-30, -400, 0), Vector3d(-10, -400, 0), Vector3d(-10, 400, 0),
                      Vector3d(-30, 400, 0)},
                     -2.0, 25.0);
    city.finalize();
    const auto sky = city.skyline(Vector3d::Zero(), 360);
    ASSERT_EQ(sky.size(), 360u);
    for (int az = 30; az <= 330; ++az) {
        if (az > 150 && az < 210) {
            continue;
        }
        const double a = az * kPi / 180.0;
        EXPECT_NEAR(sky[static_cast<std::size_t>(az)], std::atan(25.0 * std::abs(std::sin(a)) / 10.0), 1e-9)
            << az;
    }
    // Straight along the street the sky is open; 1.5 degrees off it (bin 3
    // of 720) the wall is 10 / sin(1.5 deg) = 382 m away, past the default
    // 300 m.
    EXPECT_EQ(sky[0], 0.0);
    EXPECT_EQ(city.skyline(Vector3d::Zero(), 720)[3], 0.0);
    EXPECT_NEAR(city.skyline(Vector3d::Zero(), 720, 1000.0)[3],
                std::atan2(25.0, 10.0 / std::sin(1.5 * kPi / 180.0)), 1e-9);
    // Above the roofs nothing rises over the antenna.
    for (double v : city.skyline(Vector3d(0, 0, 30), 72)) {
        EXPECT_EQ(v, 0.0);
    }
    EXPECT_THROW(city.skyline(Vector3d::Zero(), 0), std::invalid_argument);
}

TEST(CityModelTest, MultiBouncePathsBetweenParallelWalls) {
    // A 20 m street between a 25 m block (east) and an 80 m block (west).
    // A satellite in the east at 30 deg is blocked, and so is its single
    // bounce off the west wall (the echo leaves it too low to clear the east
    // block). West -> east -> antenna and west -> east -> west -> antenna
    // clear it: excess 40 cos 30 and 60 cos 30 (images at x = -40, -60).
    using libgnss::models::CityModel;
    CityModel city;
    city.addBuilding({Vector3d(10, -100, 0), Vector3d(30, -100, 0), Vector3d(30, 100, 0),
                      Vector3d(10, 100, 0)},
                     0.0, 25.0);
    city.addBuilding({Vector3d(-30, -100, 0), Vector3d(-10, -100, 0), Vector3d(-10, 100, 0),
                      Vector3d(-30, 100, 0)},
                     0.0, 80.0);
    city.finalize();
    const Vector3d p(0.0, 0.0, 1.5);
    const double az = 0.5 * M_PI;
    const double el = M_PI / 6.0;

    const auto single = city.paths(p, az, el, 8, 150.0, true);
    EXPECT_FALSE(single.los);
    EXPECT_TRUE(single.reflections.empty());

    const auto two = city.paths(p, az, el, 8, 150.0, true, 2);
    ASSERT_EQ(two.reflections.size(), 1u);
    EXPECT_NEAR(two.reflections[0].excess_m, 40.0 * std::cos(el), 1e-6);
    EXPECT_EQ(two.reflections[0].bounces, 2);
    // Last wall before the antenna: the east wall, 7.27 m up.
    EXPECT_NEAR(two.reflections[0].point_enu.x(), 10.0, 1e-6);
    EXPECT_NEAR(two.reflections[0].point_enu.z(), 1.5 + 10.0 * std::tan(el), 1e-6);

    const auto three = city.paths(p, az, el, 8, 150.0, true, 3);
    ASSERT_EQ(three.reflections.size(), 2u);
    EXPECT_NEAR(three.reflections[1].excess_m, 60.0 * std::cos(el), 1e-6);
    EXPECT_EQ(three.reflections[1].bounces, 3);

    // Default (one bounce) is unchanged by the option existing.
    const auto low = city.paths(p, az, M_PI / 3.0, 8, 150.0, true);
    const auto low3 = city.paths(p, az, M_PI / 3.0, 8, 150.0, true, 3);
    ASSERT_FALSE(low.reflections.empty());
    EXPECT_NEAR(low3.reflections.front().excess_m, low.reflections.front().excess_m, 1e-9);
}

TEST(CityModelTest, Lod2WallsReplaceTheLod1Box) {
    // One building: a LOD1 box 10 m wide (east), 1 m deep (north), 10 m
    // tall, whose LOD2 south wall is a U with a 4 m wide gap above 4 m
    // (x 3..7), plus a flat roof (left out), a sloped roof over x 20..30
    // (blocks, does not reflect) and a vertical sign (reflects).
    using libgnss::models::CityModel;
    const double lat0 = 35.68;
    const double lon0 = 139.76;
    const double m_lat = 111320.0;
    const double m_lon = 111320.0 * std::cos(lat0 * M_PI / 180.0);
    const auto ring = [&](const std::vector<Vector3d>& pts) {
        std::string out;
        for (std::size_t i = 0; i <= pts.size(); ++i) {
            const Vector3d& v = pts[i % pts.size()];
            char buf[96];
            std::snprintf(buf, sizeof(buf), "%.10f %.10f %.3f ", lat0 + v.y() / m_lat, lon0 + v.x() / m_lon,
                          v.z());
            out += buf;
        }
        return "<gml:surfaceMember><gml:Polygon><gml:exterior><gml:LinearRing><gml:posList>" + out +
               "</gml:posList></gml:LinearRing></gml:exterior></gml:Polygon></gml:surfaceMember>";
    };
    const auto box = [&](double x0, double x1, double y0, double y1, double h) {
        return ring({{x0, y0, 0}, {x0, y1, 0}, {x1, y1, 0}, {x1, y0, 0}}) +
               ring({{x0, y0, 0}, {x1, y0, 0}, {x1, y0, h}, {x0, y0, h}}) +
               ring({{x1, y0, 0}, {x1, y1, 0}, {x1, y1, h}, {x1, y0, h}}) +
               ring({{x1, y1, 0}, {x0, y1, 0}, {x0, y1, h}, {x1, y1, h}}) +
               ring({{x0, y1, 0}, {x0, y0, 0}, {x0, y0, h}, {x0, y1, h}}) +
               ring({{x0, y0, h}, {x1, y0, h}, {x1, y1, h}, {x0, y1, h}});
    };
    std::string gml =
        "<core:CityModel>\n<core:cityObjectMember><bldg:Building gml:id=\"a\">"
        "<bldg:lod1Solid><gml:Solid><gml:exterior><gml:CompositeSurface>" +
        box(0, 10, 0, 1, 10) +
        "</gml:CompositeSurface></gml:exterior></gml:Solid></bldg:lod1Solid>"
        "<bldg:boundedBy><bldg:WallSurface><bldg:lod2MultiSurface><gml:MultiSurface>" +
        ring({{0, 0, 0}, {10, 0, 0}, {10, 0, 10}, {7, 0, 10}, {7, 0, 4}, {3, 0, 4}, {3, 0, 10}, {0, 0, 10}}) +
        "</gml:MultiSurface></bldg:lod2MultiSurface></bldg:WallSurface></bldg:boundedBy>"
        "<bldg:boundedBy><bldg:RoofSurface><bldg:lod2MultiSurface><gml:MultiSurface>" +
        ring({{0, 0, 10}, {3, 0, 10}, {3, 1, 10}, {0, 1, 10}}) +
        ring({{20, 0, 10}, {30, 0, 10}, {30, 5, 14}, {20, 5, 14}}) +
        "</gml:MultiSurface></bldg:lod2MultiSurface></bldg:RoofSurface></bldg:boundedBy>"
        "<bldg:outerBuildingInstallation><bldg:BuildingInstallation><bldg:lod2Geometry><gml:MultiSurface>" +
        ring({{40, 0, 2}, {44, 0, 2}, {44, 0, 5}, {40, 0, 5}}) +
        "</gml:MultiSurface></bldg:lod2Geometry></bldg:BuildingInstallation></bldg:outerBuildingInstallation>"
        "</bldg:Building></core:cityObjectMember>\n</core:CityModel>\n";
    const auto path = std::filesystem::temp_directory_path() / "libgnss_lod2_test.gml";
    {
        std::ofstream out(path);
        out << gml;
    }
    const auto lod1 = CityModel::loadCityGml(path.string(), lat0, lon0, 0.0, 0.0);
    const auto lod2 = CityModel::loadCityGml(path.string(), lat0, lon0, 0.0, 0.0, 0.0, true);
    std::filesystem::remove(path);
    EXPECT_EQ(lod1.lod2BuildingCount(), 0u);
    EXPECT_EQ(lod2.lod2BuildingCount(), 1u);
    EXPECT_EQ(lod1.reflectorTriangleCount(), 8u);  // 4 walls x 2
    // U wall: 6 triangles (ear clipping; a fan would cover the gap), sign: 2.
    EXPECT_EQ(lod2.reflectorTriangleCount(), 8u);
    EXPECT_EQ(lod2.wallTriangleCount(), 10u);     // + the sloped roof, 2

    // Through the gap (x = 5, 7 m up at the wall): blocked by the LOD1 box only.
    const Vector3d p(5.0, -20.0, 1.5);
    const Vector3d through = Vector3d(0.0, 20.0, 5.5).normalized();
    EXPECT_FALSE(lod1.lineOfSight(p, through));
    EXPECT_TRUE(lod2.lineOfSight(p, through));
    // Beside the gap (x = 1.5): the wall blocks in both.
    const Vector3d beside(1.5, -20.0, 1.5);
    EXPECT_FALSE(lod1.lineOfSight(beside, through));
    EXPECT_FALSE(lod2.lineOfSight(beside, through));
    // Under the sloped roof (x = 25): crosses it 2.5 m north, ~12 m up.
    EXPECT_FALSE(lod2.lineOfSight(Vector3d(25.0, -20.0, 1.5), Vector3d(0.0, 22.5, 10.5).normalized()));
    EXPECT_TRUE(lod1.lineOfSight(Vector3d(25.0, -20.0, 1.5), Vector3d(0.0, 22.5, 10.5).normalized()));
    // The sign (2-5 m up) reflects a satellite behind the receiver (south,
    // 15 deg): the echo leaves it 1.5 + 10 tan 15 = 4.2 m up.
    const double el = 15.0 * M_PI / 180.0;
    const auto echo = lod2.paths(Vector3d(42.0, -10.0, 1.5), M_PI, el, 4, 150.0, true);
    ASSERT_EQ(echo.reflections.size(), 1u);
    EXPECT_NEAR(echo.reflections[0].excess_m, 2.0 * 10.0 * std::cos(el), 1e-3);  // lat/lon round trip
    EXPECT_TRUE(lod1.paths(Vector3d(42.0, -10.0, 1.5), M_PI, el, 4, 150.0, true).reflections.empty());
}

TEST(CityModelTest, SkylineAgreesWithRayTracingOnPlateauFixture) {
    const auto city = models::CityModel::loadCityGml(plateauFixture(), 35.6812, 139.7650, 41.5,
                                                     36.7);
    int agree = 0;
    int total = 0;
    int blocked = 0;
    for (const Vector3d p : {Vector3d(90.0, -100.0, 0.0), Vector3d(70.0, 100.0, 0.0),
                             Vector3d(-60.0, 20.0, 0.0)}) {
        ASSERT_FALSE(city.indoor(p));
        const auto sky = city.skyline(p, 360);
        for (int az = 0; az < 360; az += 3) {
            for (int el = 2; el <= 70; el += 4) {
                const double a = az * kPi / 180.0;
                const double e = el * kPi / 180.0;
                const bool los = city.lineOfSight(
                    p, Vector3d(std::sin(a) * std::cos(e), std::cos(a) * std::cos(e), std::sin(e)));
                const bool above = e > sky[static_cast<std::size_t>(az)];
                agree += los == above ? 1 : 0;
                blocked += los ? 0 : 1;
                ++total;
            }
        }
    }
    EXPECT_GT(blocked, total / 10);
    // The skyline is the LOD1 roof outline, sampled every degree: it only
    // differs from the ray tracer at building corners.
    EXPECT_GT(agree, total * 97 / 100) << agree << " of " << total;
}

namespace {

// A spoofer near Tokyo Station that leads the receiver to Tokyo Tower.
Vector3d tokyoTowerEcef() {
    return geodetic2ecef(35.6586 * kPi / 180.0, 139.7454 * kPi / 180.0, 40.0);
}

SignalSimulatorConfig spoofedCapture(bool suppress_authentic) {
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.duration_s = kDuration;
    cfg.receiver_ecef = tokyoEcef();
    cfg.cn0_elevation_loss_db = 10.0;
    cfg.spoofer.enabled = true;
    cfg.spoofer.fake_receiver_ecef = tokyoTowerEcef();
    cfg.spoofer.cn0_dbhz = 50.0;
    cfg.spoofer.suppress_authentic = suppress_authentic;
    return cfg;
}

}  // namespace

TEST(SpoofingTest, SimulatorAddsTheFakeSignals) {
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg = spoofedCapture(false);
    cfg.duration_s = 0.02;
    SignalSimulator sim(cfg, nav);
    ASSERT_GE(sim.satellites().size(), 8u);
    ASSERT_EQ(sim.spoofedSatellites().size(), sim.satellites().size());
    for (std::size_t i = 0; i < sim.satellites().size(); ++i) {
        const auto& real = sim.satellites()[i];
        const auto& fake = sim.spoofedSatellites()[i];
        EXPECT_EQ(real.prn, fake.prn);
        EXPECT_DOUBLE_EQ(fake.cn0_dbhz, 50.0);
        // Elevation-dependent C/N0 for the real signals.
        EXPECT_NEAR(real.cn0_dbhz, 45.0 - 10.0 * (1.0 - std::sin(real.elevation_deg * kPi / 180.0)), 1e-9);
        // 3.2 km away: almost the same sky, a different range (plus the
        // spoofer's 3 km delay).
        EXPECT_NEAR(fake.elevation_deg, real.elevation_deg, 0.1);
        EXPECT_GT(std::abs(fake.pseudorange_m - real.pseudorange_m), 100.0);
        EXPECT_LT(std::abs(fake.pseudorange_m - real.pseudorange_m), 6500.0);
        EXPECT_EQ(real.kind, PropagationKind::Los);
    }
    // The true pseudoranges stay the real satellites'.
    const auto& s0 = sim.satellites().front();
    EXPECT_NEAR(sim.truePseudorange(s0.prn, cfg.start), s0.pseudorange_m, 1e-6);

    cfg.spoofer.suppress_authentic = true;
    SignalSimulator jammed(cfg, nav);
    ASSERT_EQ(jammed.satellites().size(), sim.satellites().size());
    for (const auto& s : jammed.satellites()) {
        EXPECT_EQ(s.kind, PropagationKind::Blocked);
    }
    cfg.spoofer.fake_receiver_ecef = Vector3d::Zero();
    EXPECT_THROW(SignalSimulator(cfg, nav), std::invalid_argument);
}

TEST(SpoofingTest, CleanCaptureRaisesNoAlarm) {
    const auto& e = endToEnd();
    const auto check = assessSpoofing(e.channels);
    EXPECT_EQ(check.channels, static_cast<int>(e.channels.size()));
    EXPECT_TRUE(check.duplicate_prns.empty());
    EXPECT_FALSE(check.alarm());
    for (const auto& ch : e.channels) {
        EXPECT_GT(ch.acquisition.peak_to_noise, ch.acquisition.second_peak_to_noise);
        EXPECT_LT(ch.acquisition.second_peak_to_noise, 4.0) << "PRN " << ch.prn;
    }
}

TEST(SpoofingTest, SpooferMovesTheFixAndTheChecksSeeIt) {
    const NavigationData nav = loadNav();
    for (const bool suppress : {false, true}) {
        SignalSimulator sim(spoofedCapture(suppress), nav);
        const auto samples = sim.generateAll();
        SoftwareReceiverConfig rcfg;
        rcfg.gps_week = 2324;
        rcfg.keep_code_profile = true;
        const SoftwareReceiver rx(rcfg);
        const auto channels = rx.process(samples);
        ASSERT_GE(channels.size(), 6u);
        for (const auto& ch : channels) {
            ASSERT_EQ(ch.acquisition.code_profile.size(), 2048u);
            // The receiver locks on the stronger, spoofed copy.
            EXPECT_NEAR(ch.cn0_dbhz, 47.0, 2.0) << "PRN " << ch.prn;
        }
        const auto check = assessSpoofing(channels);
        // One transmitter: every signal equally strong.
        EXPECT_TRUE(check.power_alarm) << check.cn0_mean_dbhz << " +/- " << check.cn0_std_db;
        if (suppress) {
            EXPECT_TRUE(check.duplicate_prns.empty());
        } else {
            // The real signals are still there, a few chips away.
            EXPECT_TRUE(check.duplicate_alarm);
            EXPECT_GE(check.duplicate_prns.size(), 3u);
        }

        SPPProcessor spp;
        std::size_t solved = 0;
        for (const auto& ep : rx.observations(channels, kDuration)) {
            const PositionSolution sol = spp.processEpoch(ep, nav);
            if (!sol.isValid()) {
                continue;
            }
            EXPECT_LT((sol.position_ecef - tokyoTowerEcef()).norm(), 30.0) << "tow " << ep.time.tow;
            EXPECT_GT((sol.position_ecef - tokyoEcef()).norm(), 3000.0);
            ++solved;
        }
        EXPECT_GE(solved, 4u);
    }
}

namespace {

SignalSimulatorConfig jammedCapture(JammerKind kind, double js_db, double duration_s) {
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.duration_s = duration_s;
    cfg.receiver_ecef = tokyoEcef();
    cfg.jammer.kind = kind;
    cfg.jammer.jammer_to_signal_db = js_db;
    cfg.jammer.frequency_offset_hz = kind == JammerKind::Cw ? 100e3 : 0.0;
    return cfg;
}

double meanPower(const std::vector<std::complex<float>>& samples) {
    double sum = 0.0;
    for (const auto& s : samples) {
        sum += std::norm(s);
    }
    return sum / static_cast<double>(samples.size());
}

std::size_t detectedCount(const std::vector<std::complex<float>>& samples,
                          const std::vector<int>& prns) {
    const SoftwareReceiver rx{SoftwareReceiverConfig{}};
    std::size_t count = 0;
    for (const auto& a : rx.acquire(samples, prns)) {
        count += a.detected ? 1U : 0U;
    }
    return count;
}

}  // namespace

TEST(JammerTest, AddsTheRequestedPower) {
    const NavigationData nav = loadNav();
    const auto clean = SignalSimulator(jammedCapture(JammerKind::None, 0.0, 0.05), nav).generateAll();
    for (const auto kind : {JammerKind::Noise, JammerKind::Cw, JammerKind::Chirp}) {
        SignalSimulator sim(jammedCapture(kind, 40.0, 0.05), nav);
        // 45 dB-Hz + 40 dB over 2.048 MHz of noise.
        EXPECT_NEAR(sim.jammerToNoiseDb(), 21.89, 0.01);
        auto samples = sim.generateAll();
        ASSERT_EQ(samples.size(), clean.size());
        // The satellites and the thermal noise are the same as without it.
        for (std::size_t i = 0; i < samples.size(); ++i) {
            samples[i] -= clean[i];
        }
        EXPECT_NEAR(10.0 * std::log10(meanPower(samples) / 2.0), 21.89, 0.1);
    }

    SignalSimulatorConfig cfg = jammedCapture(JammerKind::Chirp, 40.0, 0.01);
    cfg.jammer.frequency_offset_hz = 0.8e6;  // half of the sweep above fs / 2
    EXPECT_THROW(SignalSimulator(cfg, nav), std::invalid_argument);
    cfg.jammer.frequency_offset_hz = 0.0;
    cfg.jammer.sweep_period_s = 0.0;
    EXPECT_THROW(SignalSimulator(cfg, nav), std::invalid_argument);
}

TEST(JammerTest, NotchBringsTheSatellitesBack) {
    const NavigationData nav = loadNav();
    SignalSimulator clean_sim(jammedCapture(JammerKind::None, 0.0, 0.03), nav);
    std::vector<int> prns;
    for (const auto& s : clean_sim.satellites()) {
        prns.push_back(s.prn);
    }
    auto clean = clean_sim.generateAll();
    const std::size_t in_view = detectedCount(clean, prns);
    ASSERT_GE(in_view, 9u);
    EXPECT_FALSE(filterInterference(clean, 2.048e6).detected);
    EXPECT_EQ(detectedCount(clean, prns), in_view);

    for (const auto kind : {JammerKind::Cw, JammerKind::Chirp}) {
        auto samples = SignalSimulator(jammedCapture(kind, 40.0, 0.03), nav).generateAll();
        EXPECT_LE(detectedCount(samples, prns), 1u);
        const auto report = filterInterference(samples, 2.048e6);
        EXPECT_TRUE(report.detected);
        EXPECT_NEAR(report.excess_power_db, 21.5, 1.5);
        if (kind == JammerKind::Cw) {
            EXPECT_EQ(report.block_size, 1024u);
            EXPECT_NEAR(report.peak_frequency_hz, 100e3, 2000.0);
        } else {
            EXPECT_LE(report.block_size, 64u);
        }
        EXPECT_GE(detectedCount(samples, prns) + 1, in_view);
    }

    // Noise over the whole band has no spectral line to remove.
    auto noise = SignalSimulator(jammedCapture(JammerKind::Noise, 40.0, 0.03), nav).generateAll();
    EXPECT_FALSE(filterInterference(noise, 2.048e6).detected);
    EXPECT_LE(detectedCount(noise, prns), 1u);
}

TEST(JammerTest, NotchedCaptureGivesThePosition) {
    const NavigationData nav = loadNav();
    for (const auto kind : {JammerKind::Cw, JammerKind::Chirp}) {
        auto samples = SignalSimulator(jammedCapture(kind, 40.0, kDuration), nav).generateAll();
        filterInterference(samples, 2.048e6);
        SoftwareReceiverConfig rcfg;
        rcfg.gps_week = 2324;
        const SoftwareReceiver rx(rcfg);
        const auto channels = rx.process(samples);
        SPPProcessor spp;
        std::size_t solved = 0;
        for (const auto& ep : rx.observations(channels, kDuration)) {
            const PositionSolution sol = spp.processEpoch(ep, nav);
            if (sol.isValid()) {
                EXPECT_LT((sol.position_ecef - tokyoEcef()).norm(), 25.0) << "tow " << ep.time.tow;
                ++solved;
            }
        }
        EXPECT_GE(solved, 4u);
    }
}

TEST(InterferenceFilterTest, KeepsPlainNoiseAndChecksItsSettings) {
    std::mt19937 rng(3);
    std::normal_distribution<float> gauss(0.0f, 1.0f);
    std::vector<std::complex<float>> noise(10000);
    for (auto& s : noise) {
        const float re = gauss(rng);
        s = {re, gauss(rng)};
    }
    for (const std::size_t n : {std::size_t{16}, std::size_t{1024}}) {
        InterferenceFilterConfig cfg;
        cfg.block_size = n;
        cfg.threshold = 1e6;  // nothing is zeroed: the blocks add back up
        auto out = noise;
        EXPECT_FALSE(filterInterference(out, 2.048e6, cfg).detected);
        for (std::size_t i = 0; i < noise.size(); ++i) {
            ASSERT_NEAR(std::abs(out[i] - noise[i]), 0.0, 1e-4) << "sample " << i;
        }
    }
    // White noise: its power (2) in every bin.
    for (const double p : powerSpectrum(noise, 16)) {
        EXPECT_NEAR(p, 2.0, 0.4);
    }
    EXPECT_TRUE(powerSpectrum(std::vector<std::complex<float>>(10)).empty());
    std::vector<std::complex<float>> tone(4096);
    for (std::size_t i = 0; i < tone.size(); ++i) {
        const double phase = 2.0 * kPi * 0.25 * static_cast<double>(i);
        tone[i] = {static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase))};
    }
    const auto line = powerSpectrum(tone, 256);
    EXPECT_EQ(std::max_element(line.begin(), line.end()) - line.begin(), 192);  // -1/2 + 192/256

    InterferenceFilterConfig bad;
    bad.block_size = 100;
    EXPECT_THROW(filterInterference(noise, 2.048e6, bad), std::invalid_argument);
    bad.block_size = 0;
    bad.threshold = 1.0;
    EXPECT_THROW(filterInterference(noise, 2.048e6, bad), std::invalid_argument);
    // Shorter than one block.
    std::vector<std::complex<float>> few(5, {1.0f, 0.0f});
    EXPECT_NO_THROW(filterInterference(few, 2.048e6));
    std::vector<std::complex<float>> none;
    EXPECT_NO_THROW(filterInterference(none, 2.048e6));
}

TEST(AutomaticGainControlTest, HoldsTheRms) {
    std::mt19937 rng(4);
    std::normal_distribution<float> gauss(0.0f, 50.0f);
    AutomaticGainControl agc(16.0, 2.048e6);
    std::vector<std::complex<float>> block(2048);
    for (int ms = 0; ms < 60; ++ms) {
        for (auto& s : block) {
            const float re = gauss(rng) * (ms < 5 ? 0.1f : 1.0f);  // a step of 20 dB
            s = {re, gauss(rng) * (ms < 5 ? 0.1f : 1.0f)};
        }
        agc.apply(block.data(), block.size());
        if (ms == 0 || ms == 59) {
            EXPECT_NEAR(std::sqrt(meanPower(block) / 2.0), 16.0, 0.5) << "ms " << ms;
        }
    }
    EXPECT_NEAR(agc.gain(), 16.0 / 50.0, 0.01);
}

namespace {

std::filesystem::path writeTrackCsv(const std::string& text) {
    const auto path = std::filesystem::temp_directory_path() /
                      ("libgnss_track_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + "_" +
                       ::testing::UnitTest::GetInstance()->current_test_info()->name() + ".csv");
    std::ofstream(path) << text;
    return path;
}

}  // namespace

TEST(ReceiverTrackTest, TimedTrackPassesItsPointsWithAContinuousVelocity) {
    const auto path = writeTrackCsv(
        "time,lat,lon,h\n# a comment\n100,35.68,139.76,40\n101,35.6801,139.76,40\n"
        "103,35.6802,139.7602,41\n104,35.6802,139.7604,41\n");
    const auto track = ReceiverTrack::loadCsv(path.string(), 0.0, 0.0);
    std::filesystem::remove(path);
    EXPECT_DOUBLE_EQ(track.duration(), 4.0);
    const double deg = M_PI / 180.0;
    EXPECT_LT((track.position(1.0) - geodetic2ecef(35.6801 * deg, 139.76 * deg, 40.0)).norm(), 1e-6);
    EXPECT_LT((track.position(9.0) - geodetic2ecef(35.6802 * deg, 139.7604 * deg, 41.0)).norm(), 1e-6);
    for (double t = 0.05; t < 3.95; t += 0.05) {
        const Vector3d numeric = (track.position(t + 1e-4) - track.position(t - 1e-4)) / 2e-4;
        EXPECT_LT((numeric - track.velocity(t)).norm(), 5e-3) << t;
        EXPECT_LT((track.velocity(t + 1e-6) - track.velocity(t - 1e-6)).norm(), 1e-3) << t;
    }
}

TEST(ReceiverTrackTest, RouteIsDrivenAtTheSpeedWithRoundedCorners) {
    // 100 m north, then 100 m east, at 10 m/s.
    const double deg = M_PI / 180.0;
    const Vector3d corner = geodetic2ecef(35.68 * deg, 139.76 * deg, 40.0);
    const auto at = [&](double e, double n) {
        return Vector3d(corner + enu2ecef(Vector3d(e, n, 0.0), 35.68 * deg, 139.76 * deg));
    };
    const auto track = ReceiverTrack::alongRoute({at(0, -100), at(0, 0), at(0, 0), at(100, 0)}, 10.0);
    EXPECT_NEAR(track.duration(), 20.0, 0.11);
    EXPECT_LT((track.position(0.0) - at(0, -100)).norm(), 1e-3);
    EXPECT_LT((track.position(20.0) - at(100, 0)).norm(), 1.1);
    EXPECT_NEAR(track.velocity(0.0).norm(), 10.0, 0.01);
    EXPECT_NEAR(track.velocity(5.0).norm(), 10.0, 0.01);
    EXPECT_NEAR((track.position(10.0) - at(0, 0)).norm(), 2.5, 1.5);
    for (double t = 0.0; t < 19.8; t += 0.05) {
        EXPECT_LT((track.velocity(t + 0.1) - track.velocity(t)).norm() / 0.1, 16.0) << t;
    }
}

TEST(ReceiverTrackTest, RejectsBadInput) {
    for (const char* text : {"", "0,35,139,40\n", "0,35,139,40\n0,35,139,40\n", "0,35,139,40\n1,95,139,40\n",
                             "0,35,139,40\n1,35,139\n", "0,35,139,40\nx,35,139,40\n"}) {
        const auto path = writeTrackCsv(text);
        EXPECT_THROW(ReceiverTrack::loadCsv(path.string(), 0.0, 0.0), std::invalid_argument) << text;
        std::filesystem::remove(path);
    }
    EXPECT_THROW(ReceiverTrack::loadCsv("/nonexistent.csv", 0.0, 0.0), std::runtime_error);
    EXPECT_THROW(ReceiverTrack::alongRoute({tokyoEcef(), tokyoEcef()}, 10.0), std::invalid_argument);

    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.duration_s = 3.0;
    cfg.track = ReceiverTrack({{0.0, tokyoEcef()}, {2.0, tokyoEcef() + Vector3d(10, 0, 0)}});
    EXPECT_THROW(SignalSimulator(cfg, nav), std::invalid_argument);  // shorter than the capture
    cfg.duration_s = 2.0;
    EXPECT_NO_THROW(SignalSimulator(cfg, nav));
    cfg.canyon.enabled = true;
    EXPECT_THROW(SignalSimulator(cfg, nav), std::invalid_argument);
    cfg.canyon.enabled = false;
    cfg.receiver_motion = [track = cfg.track](double t) { return track.position(t); };
    EXPECT_THROW(SignalSimulator(cfg, nav), std::invalid_argument);  // a track and a motion
    const SignalSimulator tracked([&] { auto c = cfg; c.receiver_motion = {}; return c; }(), nav);
    cfg.receiver_ecef = cfg.track.position(0.0);
    cfg.track = ReceiverTrack();
    const SignalSimulator moved(cfg, nav);
    EXPECT_EQ((moved.receiverPosition(1.3) - tracked.receiverPosition(1.3)).norm(), 0.0);
    const int prn = moved.satellites().front().prn;
    EXPECT_EQ(moved.truePseudorange(prn, cfg.start + 1.3), tracked.truePseudorange(prn, cfg.start + 1.3));
}

TEST(SignalSimulatorTest, MovingReceiverIsTrackedAndPositioned) {
    // 15 m/s with a right-angle turn half way.
    const NavigationData nav = loadNav();
    double lat = 0.0;
    double lon = 0.0;
    double h = 0.0;
    ecef2geodetic(tokyoEcef(), lat, lon, h);
    const auto at = [&](double e, double n) {
        return Vector3d(tokyoEcef() + enu2ecef(Vector3d(e, n, 0.0), lat, lon));
    };
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.track = ReceiverTrack::alongRoute({at(0, 0), at(0, 30), at(40, 30)}, 15.0);
    cfg.duration_s = 4.0;
    SignalSimulator sim(cfg, nav);
    SoftwareReceiverConfig rcfg;
    rcfg.gps_week = 2324;
    rcfg.capture_start_tow = kStartTow;
    const SoftwareReceiver rx(rcfg);
    const auto epochs = rx.observations(rx.process(sim.generateAll()), cfg.duration_s);
    ASSERT_GT(epochs.size(), 25u);
    SPPProcessor spp;
    double range2 = 0.0;
    double doppler2 = 0.0;
    double position2 = 0.0;
    std::size_t ranges = 0;
    std::size_t solved = 0;
    for (const auto& ep : epochs) {
        for (const auto& o : ep.observations) {
            const double err = o.pseudorange - sim.truePseudorange(o.satellite.prn, ep.time);
            const double rate = (sim.truePseudorange(o.satellite.prn, ep.time + 5e-4) -
                                 sim.truePseudorange(o.satellite.prn, ep.time - 5e-4)) / 1e-3;
            range2 += err * err;
            doppler2 += std::pow(o.doppler + rate / constants::GPS_L1_WAVELENGTH, 2.0);
            ++ranges;
        }
        const auto sol = spp.processEpoch(ep, nav);
        if (sol.isValid()) {
            position2 += (sol.position_ecef - sim.receiverPosition(ep.time - cfg.start)).squaredNorm();
            ++solved;
        }
    }
    EXPECT_GT(ranges, 8u * 25u);
    EXPECT_LT(std::sqrt(range2 / static_cast<double>(ranges)), 4.0);
    EXPECT_LT(std::sqrt(doppler2 / static_cast<double>(ranges)), 6.0);
    ASSERT_GT(solved, 25u);
    EXPECT_LT(std::sqrt(position2 / static_cast<double>(solved)), 7.0);
}

TEST(SignalSimulatorTest, ReacquiringReceiverBridgesASignalGap) {
    // G05 is gone from 3 s to 4.6 s, and no subframe starts after that.
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.duration_s = 6.4;
    cfg.receiver_ecef = tokyoEcef();
    cfg.prns = {5, 13, 20};
    SignalSimulator sim(cfg, nav);
    auto samples = sim.generateAll();
    cfg.los_blocked = {5};
    const auto blocked = SignalSimulator(cfg, nav).generateAll();
    const auto at = [&](double s) { return static_cast<std::ptrdiff_t>(std::llround(s * cfg.sample_rate_hz)); };
    std::copy(blocked.begin() + at(3.0), blocked.begin() + at(4.6), samples.begin() + at(3.0));

    SoftwareReceiverConfig rcfg;
    rcfg.gps_week = 2324;
    rcfg.capture_start_tow = kStartTow;
    rcfg.prns = cfg.prns;
    rcfg.reacquire = true;
    const SoftwareReceiver rx(rcfg);
    const auto channels = rx.process(samples);
    ASSERT_EQ(channels.size(), 4u);  // G05 twice
    EXPECT_EQ(std::count_if(channels.begin(), channels.end(),
                            [](const ChannelResult& c) { return c.tow_propagated; }), 1);
    std::size_t before = 0;
    std::size_t after = 0;
    std::size_t flagged = 0;
    for (const auto& ep : rx.observations(channels, cfg.duration_s)) {
        const double t = ep.time - cfg.start;
        for (const auto& o : ep.observations) {
            EXPECT_LT(std::abs(o.pseudorange - sim.truePseudorange(o.satellite.prn, ep.time)), 15.0)
                << "G" << int(o.satellite.prn) << " at " << t;
            EXPECT_NEAR(o.snr, 45.0, 4.0);
            if (o.satellite.prn != 5) {
                EXPECT_TRUE(o.has_carrier_phase);
                continue;
            }
            EXPECT_TRUE(t < 3.15 || t > 4.9) << t;
            (t < 4.0 ? before : after) += 1;
            EXPECT_EQ(o.has_carrier_phase, t < 4.0);
            flagged += o.loss_of_lock ? 1 : 0;
        }
    }
    EXPECT_GT(before, 20u);
    EXPECT_GE(after, 8u);
    EXPECT_EQ(flagged, 1u);
}

namespace {

SignalSimulatorConfig modelScene(double duration_s) {
    SignalSimulatorConfig cfg;
    cfg.start = GNSSTime(2324, kStartTow);
    cfg.duration_s = duration_s;
    cfg.receiver_ecef = tokyoEcef();
    cfg.galileo = true;
    return cfg;
}

const Observation* find(const ObservationData& epoch, int prn, SignalType signal) {
    for (const auto& o : epoch.observations) {
        if (o.satellite.system == GNSSSystem::GPS && o.satellite.prn == prn && o.signal == signal) {
            return &o;
        }
    }
    return nullptr;
}

}  // namespace

TEST(ReceiverModel, SignalsByBand) {
    const SatelliteId iir(GNSSSystem::GPS, 13);
    const SatelliteId iirm(GNSSSystem::GPS, 5);
    const SatelliteId iii(GNSSSystem::GPS, 11);
    EXPECT_EQ(bandSignal(iir, ReceiverBand::L1), SignalType::GPS_L1CA);
    EXPECT_FALSE(bandSignal(iir, ReceiverBand::L2));
    EXPECT_FALSE(bandSignal(iir, ReceiverBand::L5));
    EXPECT_EQ(bandSignal(iirm, ReceiverBand::L2), SignalType::GPS_L2C);
    EXPECT_FALSE(bandSignal(iirm, ReceiverBand::L5));
    EXPECT_EQ(bandSignal(iii, ReceiverBand::L5), SignalType::GPS_L5);
    EXPECT_EQ(bandSignal(SatelliteId(GNSSSystem::BeiDou, 30), ReceiverBand::L2), SignalType::BDS_B3I);
}

TEST(ReceiverModel, NoiseFreeObservationsMatchTheSimulatedDelays) {
    NavigationData nav;
    io::RINEXReader reader;
    ASSERT_TRUE(reader.open(std::string(GNSSPP_SOURCE_DIR) + "/tests/fixtures/sky_forecast/brdc_2024205_thin.nav"));
    ASSERT_TRUE(reader.readNavigationData(nav));
    SignalSimulatorConfig cfg = modelScene(5.0);
    cfg.add_noise = false;
    cfg.qzss = true;
    cfg.beidou = true;
    const SignalSimulator sim(cfg, nav);
    ReceiverModelConfig rc;
    rc.bands = {ReceiverBand::L1, ReceiverBand::L2, ReceiverBand::L5};
    const auto epochs = modelReceiver(sim, rc);
    ASSERT_GE(epochs.size(), 8u);
    const auto& last = epochs.back();
    const auto truth = sim.measure(last.time - cfg.start);
    std::size_t l1 = 0;
    std::size_t others = 0;
    for (const auto& o : last.observations) {
        const auto m = std::find_if(truth.begin(), truth.end(), [&](const SignalMeasurement& t) {
            return l1Satellite(t.prn) == o.satellite;
        });
        ASSERT_NE(m, truth.end());
        std::size_t channel = 0;
        while (sim.propagation(channel, 0.0).prn != m->prn) {
            ++channel;
        }
        const auto p = sim.propagation(channel, last.time - cfg.start);
        const double f = signalFrequencyHz(o.signal);
        const double scale = std::pow(constants::GPS_L1_FREQ / f, 2.0);
        const double c = constants::SPEED_OF_LIGHT;
        // Later code and earlier carrier, by the same ionosphere.
        EXPECT_NEAR(o.pseudorange, c * (p.delay_s + scale * (p.iono_s + p.group_delay_s)), 0.05);
        EXPECT_NEAR(o.doppler, m->doppler_hz * f / constants::GPS_L1_FREQ, 0.05);
        if (o.has_carrier_phase) {
            const double cycles = o.carrier_phase - f * (p.delay_s + scale * (p.group_delay_s - p.iono_s));
            EXPECT_NEAR(cycles, std::round(cycles), 0.01);
        }
        if (f == constants::GPS_L1_FREQ) {
            EXPECT_NEAR(o.pseudorange, m->pseudorange_m, 0.05);
            ++l1;
        } else {
            ++others;
        }
    }
    EXPECT_EQ(l1, sim.satellites().size());
    EXPECT_GT(l1, 25u);
    EXPECT_GT(others, l1);
}

TEST(ReceiverModel, MatchesTheSoftwareReceiver) {
    // The same drive-less capture through the samples and through the model.
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg = modelScene(5.0);
    cfg.galileo = false;
    cfg.prns = {5, 11, 13, 20};
    cfg.echoes = {{13, 80.0, -6.0, 180.0}};  // code error by multipath
    SignalSimulator sim(cfg, nav);
    SoftwareReceiverConfig rcfg;
    rcfg.gps_week = 2324;
    rcfg.capture_start_tow = kStartTow;
    rcfg.prns = cfg.prns;
    rcfg.observation_interval_s = 0.5;
    const SoftwareReceiver rx(rcfg);
    const auto received = rx.observations(rx.process(sim.generateAll()), cfg.duration_s);
    const auto modelled = modelReceiver(sim, {});
    std::size_t pairs = 0;
    std::map<int, double> code;
    for (const auto& a : received) {
        for (const auto& b : modelled) {
            if (std::abs(a.time - b.time) > 1e-6) {
                continue;
            }
            for (int prn : cfg.prns) {
                const auto* x = find(a, prn, SignalType::GPS_L1CA);
                const auto* y = find(b, prn, SignalType::GPS_L1CA);
                if (x == nullptr || y == nullptr) {
                    continue;
                }
                ++pairs;
                code[prn] += x->pseudorange - y->pseudorange;
                EXPECT_NEAR(x->pseudorange, y->pseudorange, 15.0) << prn;
                EXPECT_NEAR(x->snr, y->snr, 3.0) << prn;
                const double phase = x->carrier_phase - y->carrier_phase;
                EXPECT_NEAR(phase, std::round(phase), 0.1) << prn;
            }
        }
    }
    EXPECT_GE(pairs, 24u);
    // The echo pulls both by several metres, and by the same.
    const double n = static_cast<double>(pairs) / 4.0;
    EXPECT_NEAR(code[13] / n, 0.0, 6.0);
}

TEST(ReceiverModel, ALongEchoLeavesTheWideSignalsAlone) {
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg = modelScene(5.0);
    cfg.add_noise = false;
    cfg.echoes = {{11, 80.0, -3.0, 0.0}};
    ReceiverModelConfig rc;
    rc.bands = {ReceiverBand::L1, ReceiverBand::L5};
    const auto with = modelReceiver(SignalSimulator(cfg, nav), rc);
    cfg.echoes.clear();
    const auto without = modelReceiver(SignalSimulator(cfg, nav), rc);
    const auto error = [&](SignalType signal) {
        return std::abs(find(with.back(), 11, signal)->pseudorange - find(without.back(), 11, signal)->pseudorange);
    };
    EXPECT_GT(error(SignalType::GPS_L1CA), 5.0);
    EXPECT_LT(error(SignalType::GPS_L5), 0.1);
}

TEST(ReceiverModel, LosesAndFindsASatelliteAgain) {
    // The antenna turns upside down from 4 s to 6 s.
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg = modelScene(10.0);
    const Vector3d up = cfg.receiver_ecef.normalized();
    cfg.antenna_boresight = [up](double t) { return t > 4.0 && t < 6.0 ? Vector3d(-up) : up; };
    const SignalSimulator sim(cfg, nav);
    ReceiverModelConfig rc;
    rc.bands = {ReceiverBand::L1, ReceiverBand::L5};
    std::size_t flagged = 0;
    std::size_t after = 0;
    for (const auto& ep : modelReceiver(sim, rc)) {
        const double t = ep.time - cfg.start;
        EXPECT_TRUE(t < 4.4 || t > 6.3) << t;
        after += t > 9.0 ? ep.observations.size() : 0;
        for (const auto& o : ep.observations) {
            flagged += o.loss_of_lock ? 1 : 0;
        }
    }
    EXPECT_GT(after, sim.satellites().size());
    EXPECT_GE(flagged, sim.satellites().size() / 2);
}

TEST(ReceiverModel, RunsDifferInTheirNoise) {
    const NavigationData nav = loadNav();
    SignalSimulatorConfig cfg = modelScene(3.0);
    const auto runs = modelReceiverRuns(SignalSimulator(cfg, nav), {}, 2);
    ASSERT_EQ(runs.size(), 2u);
    cfg.noise_seed = 2;
    const auto second = modelReceiver(SignalSimulator(cfg, nav), {});
    ASSERT_EQ(second.size(), runs[1].size());
    EXPECT_EQ(second.back().observations.front().pseudorange, runs[1].back().observations.front().pseudorange);
    EXPECT_NE(second.back().observations.front().pseudorange, runs[0].back().observations.front().pseudorange);
    cfg.jammer.kind = JammerKind::Noise;
    EXPECT_THROW(modelReceiver(SignalSimulator(cfg, nav), {}), std::invalid_argument);
}
