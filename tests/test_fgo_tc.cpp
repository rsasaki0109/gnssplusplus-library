// Sequential IMU/GNSS tightly-coupled pipeline: front end and LAMBDA, checked
// against values from upstream's cssrlib / gnss_fgo implementation.

#include <gtest/gtest.h>

#include <libgnss++/algorithms/fgo_tc.hpp>

#include <cstdio>
#include <filesystem>
#include <fstream>

namespace tc = libgnss::fgo_tc;

TEST(FgoTcNumbering, MatchesCssrlib) {
    EXPECT_EQ(tc::satFromRinex('G', 5), 5);
    EXPECT_EQ(tc::satFromRinex('E', 4), 36);
    EXPECT_EQ(tc::satFromRinex('J', 3), 71);
    EXPECT_EQ(tc::satFromRinex('C', 1), 86);
    EXPECT_EQ(tc::satFromRinex('R', 21), 169);
    EXPECT_EQ(tc::satSys(71), tc::QZS);
    EXPECT_EQ(tc::satPrn(71), 195);
    EXPECT_EQ(tc::satId(71), "J03");
    EXPECT_EQ(tc::satId(169), "R21");
    EXPECT_TRUE(tc::isBdsGeo(tc::satFromRinex('C', 4)));
    EXPECT_TRUE(tc::isBdsGeo(tc::satFromRinex('C', 60)));
    EXPECT_FALSE(tc::isBdsGeo(tc::satFromRinex('C', 14)));
}

TEST(FgoTcLambda, ReproducesCssrlibMlambda) {
    Eigen::Matrix3d Q;
    Q << 6.2900, 5.9780, 0.5440, 5.9780, 6.2920, 2.3400, 0.5440, 2.3400, 6.2880;
    const Eigen::Vector3d a(5.45, 3.10, 2.97);
    Eigen::MatrixXd afix;
    Eigen::VectorXd sq;
    EXPECT_EQ(tc::lambda::mlambda(a, Q, 2, afix, sq), 3);
    EXPECT_EQ(afix.col(0), Eigen::Vector3d(5, 3, 4));
    EXPECT_EQ(afix.col(1), Eigen::Vector3d(6, 4, 4));
    EXPECT_NEAR(sq(0), 0.21833109533693817, 1e-12);
    EXPECT_NEAR(sq(1), 0.3072725757902666, 1e-12);
}

TEST(FgoTcLambda, RejectsANonPositiveDefiniteCovariance) {
    Eigen::Matrix2d Q;
    Q << 1.0, 1.0, 1.0, 1.0;
    Eigen::MatrixXd L;
    Eigen::VectorXd d;
    EXPECT_THROW(tc::lambda::ldlDecompose(Q, L, d), tc::LambdaError);
}

TEST(FgoTcLambda, FfrtThresholdMatchesUpstream) {
    EXPECT_DOUBLE_EQ(tc::ffrtRatioThreshold(1), 3.0);
    EXPECT_DOUBLE_EQ(tc::ffrtRatioThreshold(5), 3.0);
    EXPECT_NEAR(tc::ffrtRatioThreshold(12), 1.9300454766031327, 1e-12);
    EXPECT_DOUBLE_EQ(tc::ffrtRatioThreshold(37), 1.5);
}

TEST(FgoTcResolver, FixesNearIntegerDoubleDifferences) {
    // Seven GPS L1 and seven Galileo E1 arcs: twelve DD pairs in two groups.
    std::vector<tc::SatFreq> keys;
    std::map<tc::SatFreq, double> values;
    std::map<int, double> el;
    for (int i = 0; i < 7; ++i) {
        for (int sat : {1 + i, 33 + i}) {
            keys.push_back({sat, 0});
            values[{sat, 0}] = 10.0 * sat + 0.03 * ((sat % 3) - 1);
            el[sat] = (30.0 + 5.0 * i) * M_PI / 180.0;
        }
    }
    const int n = static_cast<int>(keys.size());
    const Eigen::MatrixXd cov = 0.0004 * Eigen::MatrixXd::Identity(n, n);
    tc::AmbiguityResolver resolver(0.001, 20.0 * M_PI / 180.0, 1.5, 3.0);
    const auto res = resolver.resolve(values, cov, keys, el, true, {}, {});
    ASSERT_EQ(res.nb, 12);
    ASSERT_TRUE(res.dd_fixed.has_value());
    for (int r = 0; r < res.nb; ++r) {
        const auto& [ref, tgt] = res.pairs[r];
        EXPECT_DOUBLE_EQ((*res.dd_fixed)(r), 10.0 * (ref.first - tgt.first));
    }
    // Below the AR elevation mask nothing is paired.
    tc::AmbiguityResolver masked(0.001, 80.0 * M_PI / 180.0, 1.5, 3.0);
    EXPECT_EQ(masked.resolve(values, cov, keys, el, true, {}, {}).nb, 0);
}

namespace {

std::string writeTemp(const std::string& name, const std::string& text) {
    const auto path = std::filesystem::temp_directory_path() / name;
    std::ofstream(path) << text;
    return path.string();
}

std::string obsHeader(const std::string& gps_types, const std::string& extra = "") {
    char buf[128];
    std::string h;
    h += "     3.04           OBSERVATION DATA    M                   RINEX VERSION / TYPE\n";
    std::snprintf(buf, sizeof(buf), "%14.4f%14.4f%14.4f                  APPROX POSITION XYZ \n",
                  -3961905.0, 3348993.0, 3698211.0);
    h += buf;
    h += gps_types;
    h += extra;
    h += "                                                            END OF HEADER\n";
    return h;
}

std::string field(double v, int lli = -1) {
    char buf[32];
    if (v == 0.0) return std::string(16, ' ');
    std::snprintf(buf, sizeof(buf), "%14.3f%c ", v, lli >= 0 ? '0' + lli : ' ');
    return buf;
}

}  // namespace

TEST(FgoTcFrontEnd, AutoDetectsSignalsAndDecodesLikeRnxdec) {
    const std::string rover_types =
        "G   12 C1C L1C D1C S1C C2W L2W D2W S2W C2L L2L D2L S2L      SYS / # / OBS TYPES \n";
    const std::string base_types =
        "G    8 C1C C2W L1C L2W S1C S2W D1C D2W                      SYS / # / OBS TYPES \n";
    std::string rover = obsHeader(rover_types);
    rover += "> 2024 07 23 04 04 30.0000000  0  1\n";
    rover += "G07" + field(23389597.579) + field(122913167.576, 1) + field(1117.594) +
             field(34.25) + field(23389600.475) + field(95776504.284) + field(870.852) +
             field(21.563) + field(23389598.05) + field(95776499.333) + field(870.406) +
             field(28.813) + "\n";
    std::string base = obsHeader(base_types);
    const auto rp = writeTemp("fgo_tc_rover.obs", rover);
    const auto bp = writeTemp("fgo_tc_base.obs", base);

    tc::RinexObsReader r, b;
    ASSERT_TRUE(r.open(rp));
    ASSERT_TRUE(b.open(bp));
    auto [rs, bs] = tc::autoDetectSignals(r.header(), b.header(), 3, {tc::GPS});
    ASSERT_EQ(rs[tc::GPS].bands, (std::vector<int>{1, 2}));
    // First column per band for C/L/S, but the last Doppler of a band.
    EXPECT_EQ(rs[tc::GPS].code, (std::vector<int>{0, 4}));
    EXPECT_EQ(rs[tc::GPS].phase, (std::vector<int>{1, 5}));
    EXPECT_EQ(rs[tc::GPS].doppler, (std::vector<int>{2, 10}));
    EXPECT_EQ(rs[tc::GPS].snr_type, (std::vector<std::string>{"S1C", "S2W"}));
    EXPECT_EQ(bs[tc::GPS].code, (std::vector<int>{0, 1}));

    r.setSignals(rs);
    tc::ObsEpoch e;
    ASSERT_TRUE(r.next(e));
    ASSERT_EQ(e.sats.size(), 1u);
    EXPECT_EQ(e.sats[0].sat, 7);
    EXPECT_DOUBLE_EQ(e.sats[0].P[1], 23389600.475);
    EXPECT_DOUBLE_EQ(e.sats[0].D[1], 870.406);
    EXPECT_EQ(e.sats[0].lli[0], 1);
    EXPECT_DOUBLE_EQ(e.time.tow, 2 * 86400.0 + 4 * 3600.0 + 4 * 60.0 + 30.0);
    EXPECT_FALSE(r.next(e));

    // GPS P(Y) is judged against the 15 dB-Hz threshold, so S2W = 21.6 keeps G07.
    tc::SatStates st;
    st.pos = {Eigen::Vector3d(-22503152.0, -7410174.7, 12981399.0)};
    st.vel = {Eigen::Vector3d::Zero()};
    st.clk = {0.0};
    st.svh = {0};
    st.valid = {true};
    tc::ReceiverQc qc;
    const Eigen::Vector3d rr(-3961767.55, 3349008.62, 3698309.75);
    EXPECT_EQ(tc::qcEdit(e, st, rr, rs, tc::QcConfig{}, qc), (std::vector<int>{7}));
    tc::QcConfig strict;
    strict.cnr_min_gpy = 25.0;
    tc::ReceiverQc qc2;
    EXPECT_TRUE(tc::qcEdit(e, st, rr, rs, strict, qc2).empty());
    std::filesystem::remove(rp);
    std::filesystem::remove(bp);
}

TEST(FgoTcFrontEnd, CalendarToGpsTime) {
    const auto t = tc::gpsTimeFromCalendar(2024, 7, 23, 4, 4, 30.0);
    EXPECT_EQ(t.week, 2324);
    EXPECT_DOUBLE_EQ(t.tow, 187470.0);
}
