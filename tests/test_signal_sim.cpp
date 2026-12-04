#include <gtest/gtest.h>

#include <libgnss++/algorithms/spp.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/signal/gps_l1ca.hpp>
#include <libgnss++/signal/signal_simulator.hpp>
#include <libgnss++/signal/software_receiver.hpp>

#include <cmath>
#include <complex>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <random>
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
