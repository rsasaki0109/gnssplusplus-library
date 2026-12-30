#include <gtest/gtest.h>
#include <libgnss++/algorithms/dual_frequency_code.hpp>
#include <libgnss++/algorithms/spp.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/plain_decimal.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/models/ionosphere.hpp>
#include <libgnss++/models/troposphere.hpp>

#include <algorithm>
#include <array>
#include <iostream>
#include <memory>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <thread>
#include <vector>
#include <set>

using namespace libgnss;

namespace {

std::string sourcePath(const std::string& relative_path) {
    return std::string(GNSSPP_SOURCE_DIR) + "/" + relative_path;
}

bool sourcePathExists(const std::string& relative_path) {
    return std::filesystem::exists(sourcePath(relative_path));
}

std::filesystem::path tempFilePath(const std::string& name) {
    return std::filesystem::temp_directory_path() / name;
}

void writeTextFile(const std::filesystem::path& path, const std::string& contents) {
    std::ofstream output(path);
    output << contents;
}

double solveKeplerForTest(double mean_anomaly, double eccentricity) {
    double eccentric_anomaly = mean_anomaly;
    for (int i = 0; i < 30; ++i) {
        const double previous = eccentric_anomaly;
        eccentric_anomaly -=
            (eccentric_anomaly - eccentricity * std::sin(eccentric_anomaly) -
             mean_anomaly) /
            (1.0 - eccentricity * std::cos(eccentric_anomaly));
        if (std::abs(eccentric_anomaly - previous) < 1e-14) {
            break;
        }
    }
    return eccentric_anomaly;
}

Vector3d expectedBeiDouGeoPosition(const Ephemeris& eph,
                                   const GNSSTime& time,
                                   bool use_geo_omega) {
    constexpr double kBeiDouEarthMu = 3.986004418e14;
    constexpr double kBeiDouEarthRotationRate = 7.292115e-5;
    constexpr double kSinMinus5Deg = -0.0871557427476582;
    constexpr double kCosMinus5Deg = 0.9961946980917456;

    const double semi_major_axis = eph.sqrt_a * eph.sqrt_a;
    const double tk = time - eph.toe;
    const double n0 = std::sqrt(kBeiDouEarthMu /
                                (semi_major_axis * semi_major_axis *
                                 semi_major_axis));
    const double mean_anomaly = eph.m0 + (n0 + eph.delta_n) * tk;
    const double eccentric_anomaly = solveKeplerForTest(mean_anomaly, eph.e);
    const double sin_e = std::sin(eccentric_anomaly);
    const double cos_e = std::cos(eccentric_anomaly);
    const double true_anomaly =
        std::atan2(std::sqrt(1.0 - eph.e * eph.e) * sin_e, cos_e - eph.e);
    const double phi = true_anomaly + eph.omega;
    const double two_phi = 2.0 * phi;
    const double u = phi + eph.cus * std::sin(two_phi) +
                     eph.cuc * std::cos(two_phi);
    const double r = semi_major_axis * (1.0 - eph.e * cos_e) +
                     eph.crs * std::sin(two_phi) +
                     eph.crc * std::cos(two_phi);
    const double inclination =
        eph.i0 + eph.idot * tk +
        eph.cis * std::sin(two_phi) + eph.cic * std::cos(two_phi);
    const double toe_seconds = eph.toes != 0.0 ? eph.toes : eph.toe.tow;
    const double omega =
        use_geo_omega
            ? eph.omega0 + eph.omega_dot * tk -
                  kBeiDouEarthRotationRate * toe_seconds
            : eph.omega0 + (eph.omega_dot - kBeiDouEarthRotationRate) * tk -
                  kBeiDouEarthRotationRate * toe_seconds;

    const double x_orb = r * std::cos(u);
    const double y_orb = r * std::sin(u);
    const double xg = x_orb * std::cos(omega) -
                      y_orb * std::cos(inclination) * std::sin(omega);
    const double yg = x_orb * std::sin(omega) +
                      y_orb * std::cos(inclination) * std::cos(omega);
    const double zg = y_orb * std::sin(inclination);
    const double sin_rot = std::sin(kBeiDouEarthRotationRate * tk);
    const double cos_rot = std::cos(kBeiDouEarthRotationRate * tk);

    Vector3d position;
    position(0) = xg * cos_rot + yg * sin_rot * kCosMinus5Deg +
                  zg * sin_rot * kSinMinus5Deg;
    position(1) = -xg * sin_rot + yg * cos_rot * kCosMinus5Deg +
                  zg * cos_rot * kSinMinus5Deg;
    position(2) = -yg * kSinMinus5Deg + zg * kCosMinus5Deg;
    return position;
}

// Synthetic 24-satellite GPS-like constellation (6 planes x 4 slots) used to
// exercise the SPP cold start without any repo test data.
struct SyntheticColdStartScene {
    Vector3d truth = Vector3d(-3959000.0, 3354000.0, 3697000.0);  // near Tokyo
    double clock_bias_m = 150000.0;
    NavigationData nav;

    SyntheticColdStartScene() {
        const GNSSTime toe(2300, 100000.0);
        for (int plane = 0; plane < 6; ++plane) {
            for (int slot = 0; slot < 4; ++slot) {
                Ephemeris eph;
                eph.valid = true;
                eph.satellite = SatelliteId(GNSSSystem::GPS, plane * 4 + slot + 1);
                eph.toe = eph.toc = toe;
                eph.toes = toe.tow;
                eph.week = 2300;
                eph.sqrt_a = std::sqrt(26560000.0);
                eph.e = 0.005;
                eph.i0 = 55.0 * M_PI / 180.0;
                eph.omega0 = plane * (M_PI / 3.0);
                eph.omega = 0.0;
                eph.m0 = slot * (M_PI / 2.0) + plane * (M_PI / 12.0);
                eph.omega_dot = -8.0e-9;
                nav.addEphemeris(eph);
            }
        }
    }

    ObservationData observe(const GNSSTime& time, double min_elevation_deg = 5.0,
                            double max_elevation_deg = 90.0) const {
        ObservationData epoch;
        epoch.time = time;
        epoch.receiver_position = Vector3d::Zero();  // online/PVA replay: no header position
        const Vector3d up = truth.normalized();
        for (const auto& [sat, ephs] : nav.ephemeris_data) {
            const Ephemeris& eph = ephs.front();
            double tau = 0.075;
            Vector3d rotated = Vector3d::Zero();
            bool ok = true;
            for (int i = 0; i < 5; ++i) {
                Vector3d pos, vel;
                double clk, drift;
                if (!eph.calculateSatelliteState(time - tau, pos, vel, clk, drift)) {
                    ok = false;
                    break;
                }
                const double angle = constants::OMEGA_E * tau;
                Eigen::Matrix3d rot;
                rot << std::cos(angle), std::sin(angle), 0.0,
                      -std::sin(angle), std::cos(angle), 0.0,
                       0.0, 0.0, 1.0;
                rotated = rot * pos;
                tau = (rotated - truth).norm() / constants::SPEED_OF_LIGHT;
            }
            if (!ok) continue;
            const Vector3d los = (rotated - truth).normalized();
            const double elevation_deg = std::asin(los.dot(up)) * 180.0 / M_PI;
            if (elevation_deg < min_elevation_deg || elevation_deg > max_elevation_deg) {
                continue;
            }
            Observation obs;
            obs.satellite = sat;
            obs.signal = SignalType::GPS_L1CA;
            obs.pseudorange = (rotated - truth).norm() + clock_bias_m;
            obs.snr = 45.0;
            obs.valid = true;
            obs.has_pseudorange = true;
            epoch.addObservation(obs);
        }
        return epoch;
    }
};

ProcessorConfig syntheticColdStartConfig() {
    ProcessorConfig config;
    config.elevation_mask = 15.0;
    config.snr_mask = 0.0;
    config.mode = PositioningMode::SPP;
    config.use_ionosphere_model = false;
    config.use_troposphere_model = false;
    return config;
}

}  // namespace

TEST(NavigationTest, BeiDouGeoBroadcastStateUsesGeoRotationFrame) {
    Ephemeris eph;
    eph.satellite = SatelliteId(GNSSSystem::BeiDou, 1);
    eph.valid = true;
    eph.week = 2323;
    eph.toe = GNSSTime(2323, 553800.0);
    eph.toc = eph.toe;
    eph.toes = 553800.0;
    eph.sqrt_a = std::sqrt(42164000.0);
    eph.e = 0.0012;
    eph.i0 = 0.08;
    eph.omega0 = 1.25;
    eph.omega = 0.61;
    eph.m0 = 0.42;
    eph.delta_n = 1.0e-9;
    eph.idot = -2.0e-10;
    eph.omega_dot = -2.6e-9;
    eph.cuc = 1.0e-6;
    eph.cus = -2.0e-6;
    eph.crc = 120.0;
    eph.crs = -30.0;
    eph.cic = 2.0e-7;
    eph.cis = -3.0e-7;

    const GNSSTime eval_time = eph.toe + 120.0;
    Vector3d position;
    Vector3d velocity;
    double clock_bias = 0.0;
    double clock_drift = 0.0;
    ASSERT_TRUE(eph.calculateSatelliteState(
        eval_time, position, velocity, clock_bias, clock_drift));

    const Vector3d expected =
        expectedBeiDouGeoPosition(eph, eval_time, true);
    const Vector3d non_geo_omega =
        expectedBeiDouGeoPosition(eph, eval_time, false);
    EXPECT_LT((position - expected).norm(), 1e-3);
    EXPECT_GT((position - non_geo_omega).norm(), 100000.0);
}

TEST(NavigationTest, GalileoBroadcastStateUsesGalileoGravitationalConstantByDefault) {
    Ephemeris eph;
    eph.satellite = SatelliteId(GNSSSystem::Galileo, 27);
    eph.valid = true;
    eph.toe = GNSSTime(2068, 223200.0);
    eph.toc = eph.toe;
    eph.toes = eph.toe.tow;
    eph.sqrt_a = std::sqrt(29600000.0);
    eph.e = 0.002;
    eph.i0 = 0.98;
    eph.omega0 = 1.2;
    eph.omega = 0.4;
    eph.m0 = 0.7;
    eph.delta_n = 1.0e-9;
    eph.omega_dot = -5.0e-9;

    const GNSSTime eval_time(2068, 230445.0);
    Vector3d default_position, galileo_position, gps_mu_position;
    Vector3d velocity;
    double clock_bias = 0.0, clock_drift = 0.0;
    ASSERT_TRUE(eph.calculateSatelliteState(
        eval_time, default_position, velocity, clock_bias, clock_drift));
    ASSERT_TRUE(eph.calculateSatelliteState(
        eval_time, galileo_position, velocity, clock_bias, clock_drift, true));
    ASSERT_TRUE(eph.calculateSatelliteState(
        eval_time, gps_mu_position, velocity, clock_bias, clock_drift, false));

    EXPECT_LT((default_position - galileo_position).norm(), 1e-9);
    EXPECT_GT((default_position - gps_mu_position).norm(), 0.1);
}

TEST(NavigationTest, SatelliteStateMemoStaysBoundedWhenALimitIsSet) {
    Ephemeris eph;
    eph.satellite = SatelliteId(GNSSSystem::GPS, 5);
    eph.valid = true;
    eph.week = 2324;
    eph.toe = GNSSTime(2324, 187200.0);
    eph.toc = eph.toe;
    eph.toes = eph.toe.tow;
    eph.sqrt_a = std::sqrt(26560000.0);
    eph.e = 0.01;
    eph.i0 = 0.96;
    eph.omega0 = 1.1;
    eph.omega = 0.5;
    eph.m0 = 0.3;
    eph.delta_n = 4.0e-9;
    eph.omega_dot = -8.0e-9;

    auto sweep = [&](NavigationData& nav, size_t epochs) {
        Vector3d position, velocity;
        double clock_bias = 0.0, clock_drift = 0.0;
        for (size_t i = 0; i < epochs; ++i) {
            ASSERT_TRUE(nav.calculateSatelliteState(eph.satellite, GNSSTime(2324, 187400.0 + 0.2 * i),
                                                    position, velocity, clock_bias, clock_drift));
        }
    };

    NavigationData unbounded;
    unbounded.addEphemeris(eph);
    sweep(unbounded, 2000);
    EXPECT_EQ(unbounded.satelliteStateCacheSize(), 2000U);  // default behaviour: the memo keeps every epoch

    NavigationData bounded;
    bounded.addEphemeris(eph);
    bounded.setSatelliteStateCacheLimit(100);
    sweep(bounded, 2000);
    EXPECT_LE(bounded.satelliteStateCacheSize(), 100U);
    EXPECT_GT(bounded.satelliteStateCacheSize(), 0U);

    // The memo is only an optimisation: a bounded one returns identical states.
    Vector3d a, b, va, vb;
    double ca = 0, cb = 0, da = 0, db = 0;
    const GNSSTime t(2324, 187500.2);
    ASSERT_TRUE(unbounded.calculateSatelliteState(eph.satellite, t, a, va, ca, da));
    ASSERT_TRUE(bounded.calculateSatelliteState(eph.satellite, t, b, vb, cb, db));
    EXPECT_EQ((a - b).norm(), 0.0);
    EXPECT_EQ(ca, cb);
}

TEST(ReceiverGeometryTest, DoesNotDependOnThePositionsAskedForBefore) {
    // Geometry and troposphere keep the terms of the last receiver positions.
    const NavigationData nav;
    const Vector3d satellite(-1.2e7, 1.9e7, 1.4e7);
    const std::vector<Vector3d> receivers{Vector3d(-3957240.0, 3310370.0, 3737530.0),
                                          Vector3d(-3957239.9999, 3310370.0, 3737530.0),
                                          Vector3d(-3961905.0, 3348993.0, 3698211.0)};
    std::vector<NavigationData::SatelliteGeometry> geometry;
    std::vector<double> delay;
    for (const auto& receiver : receivers) {
        // A new thread starts with nothing kept.
        std::thread([&] {
            geometry.push_back(nav.calculateGeometry(receiver, satellite));
            delay.push_back(models::tropDelaySaastamoinen(receiver, 0.6));
        }).join();
    }
    EXPECT_NE(geometry[0].elevation, geometry[1].elevation);
    for (const std::size_t i : {0, 1, 0, 0, 2, 1, 2, 0, 1, 1, 2}) {
        SCOPED_TRACE(i);
        const auto again = nav.calculateGeometry(receivers[i], satellite);
        EXPECT_EQ(again.elevation, geometry[i].elevation);
        EXPECT_EQ(again.azimuth, geometry[i].azimuth);
        EXPECT_EQ(models::tropDelaySaastamoinen(receivers[i], 0.6), delay[i]);
    }
}

TEST(IonosphereModelTest, KlobucharUsesElevationInSemicircles) {
    const double latitude = 35.0 * M_PI / 180.0;
    const double longitude = 139.0 * M_PI / 180.0;
    const double azimuth = 120.0 * M_PI / 180.0;
    const double elevation = 30.0 * M_PI / 180.0;
    const double tow = 16000.0;

    const double delay_m = models::ionoDelayKlobuchar(
        latitude, longitude, azimuth, elevation, tow, nullptr, nullptr);

    // Standard Klobuchar broadcast-model calculation with elevation expressed
    // in semicircles. A previous rad/pi/pi conversion inflated this case to
    // about 12.04 m.
    EXPECT_NEAR(delay_m, 7.691021650363509, 1e-9);
}

TEST(SPPUtilsTest, ResidualInlierMaskRejectsLargeSingleOutlier) {
    const auto mask = spp_utils::calculateResidualInlierMask(
        {0.2, -0.1, 0.0, 0.3, -0.2, 35.0}, 3.0, 1.0);

    ASSERT_EQ(mask.size(), 6U);
    EXPECT_TRUE(mask[0]);
    EXPECT_TRUE(mask[1]);
    EXPECT_TRUE(mask[2]);
    EXPECT_TRUE(mask[3]);
    EXPECT_TRUE(mask[4]);
    EXPECT_FALSE(mask[5]);
}

TEST(SPPUtilsTest, ResidualInlierMaskDropsNonFiniteResidualWhenRedundant) {
    const auto mask = spp_utils::calculateResidualInlierMask(
        {0.0, 0.2, -0.1, 0.1, -0.2, std::numeric_limits<double>::quiet_NaN()},
        3.0,
        1.0);

    ASSERT_EQ(mask.size(), 6U);
    EXPECT_TRUE(mask[0]);
    EXPECT_TRUE(mask[1]);
    EXPECT_TRUE(mask[2]);
    EXPECT_TRUE(mask[3]);
    EXPECT_TRUE(mask[4]);
    EXPECT_FALSE(mask[5]);
}

TEST(SPPUtilsTest, FindFaultyRowsFindsSeveralAtOnce) {
    // [azimuth, elevation] in degrees; 1 m noise, one clock per system.
    const std::vector<std::array<double, 2>> sky = {{20, 70}, {80, 35}, {140, 50}, {200, 25}, {250, 60},
                                                    {310, 40}, {350, 20}, {110, 15}, {170, 80}, {280, 30}};
    const std::vector<double> noise = {0.4, -0.7, 0.2, 0.9, -0.3, 0.6, -0.8, 0.1, -0.5, 0.3};
    const auto rowsWith = [&](const std::map<int, double>& faults, std::size_t count) {
        // Residuals around the least-squares solution, faults included.
        MatrixXd design = MatrixXd::Zero(static_cast<int>(count), 5);
        VectorXd y(static_cast<int>(count));
        std::vector<spp_utils::FaultTestRow> rows(count);
        for (std::size_t i = 0; i < count; ++i) {
            const double az = sky[i][0] * M_PI / 180.0;
            const double el = sky[i][1] * M_PI / 180.0;
            const int r = static_cast<int>(i);
            rows[i].los = Vector3d(std::cos(el) * std::sin(az), std::cos(el) * std::cos(az), std::sin(el));
            rows[i].variance_m2 = 1.0;
            rows[i].clock_group = i < 7 ? GNSSSystem::GPS : GNSSSystem::Galileo;
            design.block<1, 3>(r, 0) = -rows[i].los.transpose();
            design(r, i < 7 ? 3 : 4) = 1.0;
            y(r) = noise[i] + (faults.count(r) ? faults.at(r) : 0.0);
        }
        const VectorXd residual = y - design * design.colPivHouseholderQr().solve(y);
        for (std::size_t i = 0; i < count; ++i) {
            rows[i].residual_m = residual(static_cast<int>(i));
        }
        return rows;
    };
    spp_utils::FaultSearch search;
    search.max_exclusions = 4;
    EXPECT_TRUE(spp_utils::findFaultyRows(rowsWith({}, 10), search).empty());
    EXPECT_EQ(spp_utils::findFaultyRows(rowsWith({{3, 60.0}}, 10), search), (std::vector<int>{3}));
    EXPECT_EQ(spp_utils::findFaultyRows(rowsWith({{1, 95.0}, {3, 110.0}}, 10), search),
              (std::vector<int>{1, 3}));
    EXPECT_EQ(spp_utils::findFaultyRows(rowsWith({{1, 95.0}, {3, 110.0}, {7, 40.0}}, 10), search),
              (std::vector<int>{1, 3, 7}));
    // Not within the limits: too few exclusions allowed, or no redundancy.
    search.max_exclusions = 1;
    EXPECT_TRUE(spp_utils::findFaultyRows(rowsWith({{1, 95.0}, {3, 110.0}}, 10), search).empty());
    search.max_exclusions = 4;
    EXPECT_TRUE(spp_utils::findFaultyRows(rowsWith({{1, 95.0}}, 5), search).empty());
    EXPECT_TRUE(spp_utils::findFaultyRows({}, search).empty());
    auto broken = rowsWith({{1, 95.0}}, 10);
    broken[4].residual_m = std::nan("");
    EXPECT_TRUE(spp_utils::findFaultyRows(broken, search).empty());
}

TEST(SPPUtilsTest, SelectRaimFdeCandidateRequiresMeaningfulImprovement) {
    EXPECT_EQ(spp_utils::selectRaimFdeCandidate(
                  12.0, {11.5, 11.0, 3.0, 10.0}, 0.25, 1.0),
              2);
    EXPECT_EQ(spp_utils::selectRaimFdeCandidate(
                  12.0, {11.5, 11.0, 10.5}, 0.25, 1.0),
              -1);
    EXPECT_EQ(spp_utils::selectRaimFdeCandidate(
                  0.0, {1.0, 2.0}, 0.25, 1.0),
              -1);
}

namespace {

// Unweighted least-squares residual RMS of the rows other than `excluded`.
double fitRmsWithout(const std::vector<spp_utils::FaultTestRow>& rows, std::size_t excluded) {
    std::map<GNSSSystem, int> columns;
    for (const auto& row : rows) {
        columns.emplace(row.clock_group, 3 + static_cast<int>(columns.size()));
    }
    const int n = static_cast<int>(rows.size()) - 1;
    MatrixXd design = MatrixXd::Zero(n, 3 + static_cast<int>(columns.size()));
    VectorXd residuals(n);
    int out = 0;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        if (i == excluded) continue;
        design.row(out).head<3>() = -rows[i].los.transpose();
        design(out, columns[rows[i].clock_group]) = 1.0;
        residuals(out++) = rows[i].residual_m;
    }
    const VectorXd fit = design * design.colPivHouseholderQr().solve(residuals);
    return std::sqrt((residuals - fit).squaredNorm() / n);
}

}  // namespace

TEST(SPPUtilsTest, RaimFdeSkipsOnlyCandidatesThatCannotBeAccepted) {
    std::mt19937 generator(7);
    std::normal_distribution<double> normal;
    std::uniform_int_distribution<int> pick(0, 11);
    int solved = 0;
    int skipped = 0;
    for (int trial = 0; trial < 300; ++trial) {
        std::vector<spp_utils::FaultTestRow> rows(12);
        for (std::size_t i = 0; i < rows.size(); ++i) {
            rows[i].los = Vector3d(normal(generator), normal(generator),
                                   0.2 + std::abs(normal(generator))).normalized();
            rows[i].residual_m = 2.0 * normal(generator);
            rows[i].variance_m2 = 1.0;
            rows[i].clock_group = i % 2 ? GNSSSystem::GPS : GNSSSystem::Galileo;
        }
        if (trial % 2 == 0) rows[static_cast<std::size_t>(pick(generator))].residual_m = 40.0;
        double sum_sq = 0.0;
        for (const auto& row : rows) sum_sq += row.residual_m * row.residual_m;
        const double baseline = std::sqrt(sum_sq / static_cast<double>(rows.size()));
        const auto solve = spp_utils::raimFdeCandidatesToSolve(baseline, rows, 0.25, 1.0);
        ASSERT_EQ(solve.size(), rows.size());
        for (std::size_t i = 0; i < rows.size(); ++i) {
            solve[i] ? ++solved : ++skipped;
            if (!solve[i]) {
                EXPECT_EQ(spp_utils::selectRaimFdeCandidate(
                              baseline, {fitRmsWithout(rows, i)}, 0.25, 1.0), -1);
            }
        }
    }
    EXPECT_GT(solved, 0);
    EXPECT_GT(skipped, 0);

    std::vector<spp_utils::FaultTestRow> rows(8);
    // No candidate can improve an RMS of 0.9 m by the required 1 m.
    EXPECT_EQ(spp_utils::raimFdeCandidatesToSolve(0.9, rows, 0.25, 1.0, false),
              std::vector<bool>(8, false));
    // Without the fit bound, and with unusable rows, every candidate is solved.
    EXPECT_EQ(spp_utils::raimFdeCandidatesToSolve(5.0, rows, 0.25, 1.0, false),
              std::vector<bool>(8, true));
    rows[3].residual_m = std::nan("");
    EXPECT_EQ(spp_utils::raimFdeCandidatesToSolve(5.0, rows, 0.25, 1.0),
              std::vector<bool>(8, true));
}

TEST(PlainDecimalTest, GivesTheValueOfStrtodOrDeclines) {
    const auto parse = [](const std::string& text, double& value) {
        return parsePlainDecimal(text.data(), text.data() + text.size(), value);
    };
    std::mt19937_64 generator(3);
    double value = 0.0;
    for (int i = 0; i < 200000; ++i) {
        std::string text = std::to_string(generator() % 1000000000000000ULL);
        text.insert(generator() % (text.size() + 1U), ".");
        if (generator() % 2U) text.insert(0, "-");
        ASSERT_TRUE(parse(text, value)) << text;
        ASSERT_EQ(value, std::strtod(text.c_str(), nullptr)) << text;
    }
    for (const char* text : {"0", "-0.000", "+5", "007.50", "0.000000000000001", "7."}) {
        ASSERT_TRUE(parse(text, value)) << text;
        EXPECT_EQ(value, std::strtod(text, nullptr)) << text;
        EXPECT_EQ(std::signbit(value), text[0] == '-') << text;
    }
    for (const char* text : {"", "-", ".", "1e5", "1 2", " 1", "1.2.3", "nan", "2197abc4.560",
                             "1234567890.1234567", "0x10"}) {
        EXPECT_FALSE(parse(text, value)) << text;
    }
}

TEST(SPPUtilsTest, PseudorangeVariancePenalizesLowElevationAndWeakSnr) {
    spp_utils::MeasurementVarianceInputs strong_high;
    strong_high.elevation_rad = 60.0 * M_PI / 180.0;
    strong_high.snr_dbhz = 45.0;
    strong_high.pseudorange_sigma_m = 3.0;
    strong_high.ionosphere_delay_m = 3.0;
    strong_high.troposphere_delay_m = 2.3;
    strong_high.ionosphere_corrected = true;
    strong_high.troposphere_corrected = true;

    auto weak_low = strong_high;
    weak_low.elevation_rad = 10.0 * M_PI / 180.0;
    weak_low.snr_dbhz = 30.0;

    const double high_variance = spp_utils::calculatePseudorangeVariance(strong_high);
    const double low_variance = spp_utils::calculatePseudorangeVariance(weak_low);

    EXPECT_TRUE(std::isfinite(high_variance));
    EXPECT_TRUE(std::isfinite(low_variance));
    EXPECT_GT(low_variance, high_variance);
}

TEST(SPPUtilsTest, MrtklibClasSnrMaskInterpolatesElevationBins) {
    EXPECT_DOUBLE_EQ(spp_utils::mrtklibClasSnrThresholdDbHz(30.0 * M_PI / 180.0),
                     10.0);
    EXPECT_DOUBLE_EQ(spp_utils::mrtklibClasSnrThresholdDbHz(35.0 * M_PI / 180.0),
                     10.0);
    EXPECT_DOUBLE_EQ(spp_utils::mrtklibClasSnrThresholdDbHz(40.0 * M_PI / 180.0),
                     20.0);
    EXPECT_DOUBLE_EQ(spp_utils::mrtklibClasSnrThresholdDbHz(45.0 * M_PI / 180.0),
                     30.0);
    EXPECT_DOUBLE_EQ(spp_utils::mrtklibClasSnrThresholdDbHz(90.0 * M_PI / 180.0),
                     30.0);
}

TEST(SPPUtilsTest, PseudorangeVariancePenalizesUnmodeledAtmosphere) {
    spp_utils::MeasurementVarianceInputs corrected;
    corrected.elevation_rad = 45.0 * M_PI / 180.0;
    corrected.snr_dbhz = 45.0;
    corrected.pseudorange_sigma_m = 3.0;
    corrected.ionosphere_delay_m = 2.0;
    corrected.troposphere_delay_m = 2.3;
    corrected.ionosphere_corrected = true;
    corrected.troposphere_corrected = true;

    auto unmodeled = corrected;
    unmodeled.ionosphere_corrected = false;
    unmodeled.troposphere_corrected = false;

    EXPECT_GT(spp_utils::calculatePseudorangeVariance(unmodeled),
              spp_utils::calculatePseudorangeVariance(corrected));
}

TEST(SPPUtilsTest, IonosphereFreeCoefficientsMatchGpsL1L2) {
    const auto coefficients = spp_utils::ionosphereFreeCoefficients(
        constants::GPS_L1_FREQ, constants::GPS_L2_FREQ);

    EXPECT_NEAR(coefficients.first, 2.54572778016316, 1e-12);
    EXPECT_NEAR(coefficients.second, -1.5457277801631601, 1e-12);
    EXPECT_NEAR(coefficients.first + coefficients.second, 1.0, 1e-12);
}

TEST(SPPUtilsTest, IonosphereFreePseudorangeCancelsFirstOrderIonosphere) {
    const double true_range = 20200000.0;
    const double ionosphere_l1 = 5.0;
    const double f1 = constants::GPS_L1_FREQ;
    const double f2 = constants::GPS_L2_FREQ;
    const double ionosphere_l2 = ionosphere_l1 * (f1 / f2) * (f1 / f2);

    const double p1 = true_range + ionosphere_l1;
    const double p2 = true_range + ionosphere_l2;
    const double iflc = spp_utils::calculateIonosphereFreePseudorange(p1, p2, f1, f2);

    EXPECT_NEAR(iflc, true_range, 1e-8);
}

TEST(DualFrequencyCodeContractTest, CancelsFirstOrderIonosphere) {
    constexpr double range_m = 20'200'000.0;
    constexpr double ionosphere_l1_m = 5.0;
    const double f1 = constants::GPS_L1_FREQ;
    const double f2 = constants::GPS_L5_FREQ;
    const double ionosphere_l5_m = ionosphere_l1_m * (f1 / f2) * (f1 / f2);
    const auto result = dual_frequency::combine(
        range_m + ionosphere_l1_m, 2.0, f1,
        range_m + ionosphere_l5_m, 3.0, f2);
    ASSERT_TRUE(result.has_value());
    EXPECT_NEAR(result->value_m, range_m, 1e-8);
    EXPECT_GT(result->alpha, 1.0);
    EXPECT_LT(result->beta, 0.0);
}

TEST(DualFrequencyCodeContractTest, PropagatesNoiseAndRejectsMissingOrInvalidPairs) {
    const double f1 = constants::GAL_E1_FREQ;
    const double f2 = constants::GAL_E5A_FREQ;
    const auto result = dual_frequency::combine(100.0, 2.0, f1, 101.0, 3.0, f2);
    ASSERT_TRUE(result.has_value());
    EXPECT_NEAR(result->alpha + result->beta, 1.0, 1e-12);
    EXPECT_NEAR(result->sigma_m,
                std::sqrt(result->alpha * result->alpha * 4.0 +
                          result->beta * result->beta * 9.0),
                1e-12);
    EXPECT_FALSE(dual_frequency::combine(100.0, 2.0, f1, 101.0, 3.0, f1));
    EXPECT_FALSE(dual_frequency::combine(100.0, 0.0, f1, 101.0, 3.0, f2));
    EXPECT_FALSE(dual_frequency::combine(
        std::numeric_limits<double>::quiet_NaN(), 2.0, f1, 101.0, 3.0, f2));
}

TEST(DualFrequencyCodeContractTest, MapsOnlyDeclaredGpsAndGalileoPairs) {
    EXPECT_EQ(dual_frequency::pairKind(
                  GNSSSystem::GPS, SignalType::GPS_L1CA, SignalType::GPS_L5),
              dual_frequency::PairKind::GpsL1L5);
    EXPECT_EQ(dual_frequency::pairKind(
                  GNSSSystem::Galileo, SignalType::GAL_E1, SignalType::GAL_E5A),
              dual_frequency::PairKind::GalileoE1E5a);
    EXPECT_EQ(dual_frequency::pairKind(
                  GNSSSystem::GPS, SignalType::GPS_L5, SignalType::GPS_L1CA),
              dual_frequency::PairKind::Unsupported);
    EXPECT_EQ(dual_frequency::pairKind(
                  GNSSSystem::Galileo, SignalType::GAL_E1, SignalType::GAL_E5B),
              dual_frequency::PairKind::Unsupported);
}

TEST(SPPProductTest, ProcessorLoadsIonexAndDcbProducts) {
    const auto ionex_path = tempFilePath("libgnss_spp_ionex_test.ionex");
    const auto dcb_path = tempFilePath("libgnss_spp_dcb_test.bsx");
    std::filesystem::remove(ionex_path);
    std::filesystem::remove(dcb_path);

    const std::string ionex_text =
        "     1.0           I                   G                   IONEX VERSION / TYPE\n"
        "  3600                                                      INTERVAL\n"
        "    -1                                                      EXPONENT\n"
        "    0.0    0.0    0.0                                       LAT1 / LAT2 / DLAT\n"
        "    0.0   10.0   10.0                                       LON1 / LON2 / DLON\n"
        "  450.0  450.0    0.0                                       HGT1 / HGT2 / DHGT\n"
        "                                                            END OF HEADER\n"
        "    1                                                      START OF TEC MAP\n"
        " 2026     3    26     0     0     0                        EPOCH OF CURRENT MAP\n"
        "    0.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "  100 200\n"
        "                                                            END OF TEC MAP\n";
    writeTextFile(ionex_path, ionex_text);

    const std::string dcb_text =
        "%=BIA 1.00 TEST TEST 2024:002:00000 TEST\n"
        "+BIAS/SOLUTION\n"
        "*BIAS SVN PRN STATION OBS1 OBS2 BEGIN END UNIT EST STDDEV\n"
        " OSB G01 C1C C2W 2024:002:00000 2024:003:00000 ns 0.250 0.050\n"
        " OSB G01 C2W C1C 2024:002:00000 2024:003:00000 m 0.125 0.020\n"
        "-BIAS/SOLUTION\n";
    writeTextFile(dcb_path, dcb_text);

    SPPProcessor processor;
    EXPECT_FALSE(processor.hasLoadedIONEXProducts());
    EXPECT_FALSE(processor.hasLoadedDCBProducts());

    ASSERT_TRUE(processor.loadIONEXProducts(ionex_path.string()));
    ASSERT_TRUE(processor.loadDCBProducts(dcb_path.string()));
    EXPECT_TRUE(processor.hasLoadedIONEXProducts());
    EXPECT_TRUE(processor.hasLoadedDCBProducts());
    EXPECT_EQ(processor.getLoadedIONEXMapCount(), 1U);
    EXPECT_EQ(processor.getLoadedDCBEntryCount(), 2U);
    EXPECT_EQ(processor.getLastAppliedIonexCorrections(), 0);
    EXPECT_EQ(processor.getLastAppliedDcbCorrections(), 0);

    std::filesystem::remove(ionex_path);
    std::filesystem::remove(dcb_path);
}

TEST(SPPProductTest, ProcessorLoadsPreciseProducts) {
    const auto sp3_path = tempFilePath("libgnss_spp_precise_test.sp3");
    const auto clk_path = tempFilePath("libgnss_spp_precise_test.clk");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);

    const std::string sp3_text =
        "*  2026 03 26 00 00 00.00000000\n"
        "PG01   20200.000000   14000.000000   21700.000000       123.000000\n"
        "*  2026 03 26 00 15 00.00000000\n"
        "PG01   20201.500000   14001.500000   21701.500000       223.000000\n";
    const std::string clk_text =
        "     3.00           C                   RINEX VERSION / TYPE\n"
        "END OF HEADER\n"
        "AS G01 2026 03 26 00 00 00.00000000  2  1.230000000000E-04  1.000000000000E-12\n"
        "AS G01 2026 03 26 00 15 00.00000000  2  2.230000000000E-04  1.000000000000E-12\n";
    writeTextFile(sp3_path, sp3_text);
    writeTextFile(clk_path, clk_text);

    SPPProcessor processor;
    EXPECT_FALSE(processor.hasLoadedPreciseProducts());

    ASSERT_TRUE(processor.loadPreciseProducts(sp3_path.string(), clk_path.string()));
    EXPECT_TRUE(processor.hasLoadedPreciseProducts());
    EXPECT_EQ(processor.getLoadedPreciseSatelliteCount(), 1U);
    EXPECT_EQ(processor.getLastAppliedPreciseOrbitClockMeasurements(), 0);

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
}

TEST(SPPProductTest, ProcessorLoadsSSRProducts) {
    const auto ssr_path = tempFilePath("libgnss_spp_ssr_test.csv");
    std::filesystem::remove(ssr_path);

    const std::string ssr_text =
        "# week,tow,sat,dx,dy,dz,dclock_m\n"
        "2414,345600.0,G01,0.10,-0.20,0.30,0.40,cbias:2=-0.12\n"
        "2414,345660.0,G01,0.20,-0.30,0.40,0.50,cbias:2=-0.13\n";
    writeTextFile(ssr_path, ssr_text);

    SPPProcessor processor;
    EXPECT_FALSE(processor.hasLoadedSSRProducts());

    ASSERT_TRUE(processor.loadSSRProducts(ssr_path.string()));
    EXPECT_TRUE(processor.hasLoadedSSRProducts());
    EXPECT_EQ(processor.getLoadedSSRSatelliteCount(), 1U);
    EXPECT_EQ(processor.getLastAppliedSSROrbitClockCorrections(), 0);
    EXPECT_EQ(processor.getLastAppliedSSRCodeBiasCorrections(), 0);

    std::filesystem::remove(ssr_path);
}

class SPPTest : public ::testing::Test {
protected:
    void SetUp() override {
        if (!sourcePathExists("data/navigation_static.nav") ||
            !sourcePathExists("data/rover_static.obs")) {
            GTEST_SKIP() << "repo static test data is not available";
        }
        processor_config_.elevation_mask = 15.0;
        processor_config_.snr_mask = 0.0;  // RINEX 2 sample data does not carry SNR.
        processor_config_.mode = PositioningMode::SPP;

        spp_processor_ = std::make_unique<SPPProcessor>();
        ASSERT_TRUE(spp_processor_->initialize(processor_config_));
        ASSERT_TRUE(loadNavigationData());
        ASSERT_TRUE(loadFirstEpoch());
    }

    bool loadNavigationData() {
        io::RINEXReader nav_reader;
        if (!nav_reader.open(sourcePath("data/navigation_static.nav"))) {
            return false;
        }
        return nav_reader.readNavigationData(nav_data_);
    }

    bool loadFirstEpoch() {
        io::RINEXReader obs_reader;
        if (!obs_reader.open(sourcePath("data/rover_static.obs"))) {
            return false;
        }
        if (!obs_reader.readHeader(obs_header_)) {
            return false;
        }
        if (!obs_reader.readObservationEpoch(obs_data_)) {
            return false;
        }
        if (obs_header_.approximate_position.norm() > 0.0) {
            obs_data_.receiver_position = obs_header_.approximate_position;
        }
        return true;
    }

    bool loadOdaibaMixedNavigation(NavigationData& nav_data) const {
        io::RINEXReader nav_reader;
        if (!nav_reader.open(sourcePath("data/driving/Tokyo_Data/Odaiba/base.nav"))) {
            return false;
        }
        return nav_reader.readNavigationData(nav_data);
    }

    bool loadOdaibaFirstEpoch(ObservationData& obs_data,
                              io::RINEXReader::RINEXHeader& header) const {
        io::RINEXReader obs_reader;
        if (!obs_reader.open(sourcePath("data/driving/Tokyo_Data/Odaiba/rover_trimble.obs"))) {
            return false;
        }
        if (!obs_reader.readHeader(header)) {
            return false;
        }
        if (!obs_reader.readObservationEpoch(obs_data)) {
            return false;
        }
        if (header.approximate_position.norm() > 0.0) {
            obs_data.receiver_position = header.approximate_position;
        }
        return true;
    }

    std::vector<ObservationData> loadEpochs(int max_epochs) const {
        io::RINEXReader obs_reader;
        if (!obs_reader.open(sourcePath("data/rover_static.obs"))) {
            return {};
        }

        io::RINEXReader::RINEXHeader header;
        if (!obs_reader.readHeader(header)) {
            return {};
        }

        std::vector<ObservationData> epochs;
        ObservationData epoch;
        while (static_cast<int>(epochs.size()) < max_epochs &&
               obs_reader.readObservationEpoch(epoch)) {
            if (header.approximate_position.norm() > 0.0) {
                epoch.receiver_position = header.approximate_position;
            }
            epochs.push_back(epoch);
        }
        return epochs;
    }

    ObservationData makeInsufficientObservationSet() const {
        ObservationData trimmed;
        trimmed.time = obs_data_.time;
        trimmed.receiver_position = obs_data_.receiver_position;

        for (const auto& obs : obs_data_.observations) {
            if (obs.signal != SignalType::GPS_L1CA ||
                !obs.valid ||
                !obs.has_pseudorange ||
                obs.pseudorange <= 0.0) {
                continue;
            }
            trimmed.addObservation(obs);
            if (trimmed.observations.size() == 3) {
                break;
            }
        }
        return trimmed;
    }

    std::unique_ptr<SPPProcessor> spp_processor_;
    ProcessorConfig processor_config_;
    io::RINEXReader::RINEXHeader obs_header_;
    ObservationData obs_data_;
    NavigationData nav_data_;
};

// Regression for the SPP cold-start lockout.  With no receiver position
// (online/PVA replay never sets obs.receiver_position) the solver seeds
// estimated_position_ at 0.9 * (first satellite ECEF).  At that bogus seed
// few satellites pass the elevation mask, so the epoch used to fail and the
// very same seed was kept for every later epoch (permanent lockout).  RTKLIB
// rescode() bypasses the mask while the receiver position is uninitialised;
// the solver must do the same and must not keep a failed cold-start seed.
TEST(SPPColdStartTest, SolvesEveryEpochWithoutReceiverPosition) {
    SyntheticColdStartScene scene;
    SPPProcessor processor;
    ASSERT_TRUE(processor.initialize(syntheticColdStartConfig()));
    int solved = 0;
    for (int k = 0; k < 20; ++k) {
        const GNSSTime time(2300, 100000.0 + 30.0 * k);
        const auto epoch = scene.observe(time);
        ASSERT_GE(epoch.observations.size(), 8u) << k;
        const auto solution = processor.processEpoch(epoch, scene.nav);
        ASSERT_TRUE(solution.isValid()) << "epoch " << k << " locked out";
        EXPECT_LT((solution.position_ecef - scene.truth).norm(), 5.0) << k;
        EXPECT_NEAR(solution.receiver_clock_bias, scene.clock_bias_m, 5.0) << k;
        ++solved;
    }
    EXPECT_EQ(solved, 20);
}

// An epoch whose satellites all lie below the 15 degree mask passes the
// unmasked cold-start iterations but fails the masked solution.  It must not
// leave its crude linearization point behind as the "known" position: the next
// epoch (full sky) has to cold-start again and be solved.
TEST(SPPColdStartTest, FailedColdStartEpochDoesNotLeaveBogusSeed) {
    SyntheticColdStartScene scene;
    const GNSSTime time(2300, 100000.0);
    const ObservationData low_only = scene.observe(time, 0.0, 14.0);
    ASSERT_GE(low_only.observations.size(), 4u);
    SPPProcessor processor;
    ASSERT_TRUE(processor.initialize(syntheticColdStartConfig()));
    EXPECT_FALSE(processor.processEpoch(low_only, scene.nav).isValid());
    const auto solution = processor.processEpoch(scene.observe(time), scene.nav);
    ASSERT_TRUE(solution.isValid());
    EXPECT_LT((solution.position_ecef - scene.truth).norm(), 5.0);
}

TEST(SPPColdStartTest, HeaderSeededPathStillMaskedAndUnchanged) {
    SyntheticColdStartScene scene;
    SPPProcessor processor;
    ASSERT_TRUE(processor.initialize(syntheticColdStartConfig()));
    ObservationData epoch = scene.observe(GNSSTime(2300, 100000.0));
    epoch.receiver_position = scene.truth + Vector3d(50.0, -30.0, 20.0);
    const auto solution = processor.processEpoch(epoch, scene.nav);
    ASSERT_TRUE(solution.isValid());
    EXPECT_LT((solution.position_ecef - scene.truth).norm(), 5.0);
    // The 15 degree mask still applies once a position is known.
    for (const double elevation : solution.satellite_elevations) {
        EXPECT_GE(elevation, 15.0 * M_PI / 180.0 - 1e-6);
    }
}

// ---------------------------------------------------------------------------
// claslib / MRTKLIB exclsat() large-residual exclusion (default OFF).
// ---------------------------------------------------------------------------
namespace {

// A 5 degree mask keeps the nine scene satellites, enough redundancy for a
// single outlier to stand out.
ProcessorConfig exclusionSceneConfig() {
    ProcessorConfig config = syntheticColdStartConfig();
    config.elevation_mask = 5.0;
    return config;
}

// Adds bias_m to one satellite that the clean solution uses.
ObservationData seededEpochWithBias(const SyntheticColdStartScene& scene,
                                    double bias_m, SatelliteId* biased) {
    ObservationData epoch = scene.observe(GNSSTime(2300, 100000.0));
    epoch.receiver_position = scene.truth + Vector3d(50.0, -30.0, 20.0);
    SPPProcessor clean;
    clean.initialize(exclusionSceneConfig());
    const auto clean_solution = clean.processEpoch(epoch, scene.nav);
    if (!clean_solution.isValid() || clean_solution.satellites_used.size() < 8) {
        return {};
    }
    *biased = clean_solution.satellites_used.front();
    for (auto& observation : epoch.observations) {
        if (observation.satellite == *biased) {
            observation.pseudorange += bias_m;
        }
    }
    return epoch;
}

bool usesSatellite(const PositionSolution& solution, const SatelliteId& satellite) {
    return std::find(solution.satellites_used.begin(), solution.satellites_used.end(),
                     satellite) != solution.satellites_used.end();
}

}  // namespace

TEST(SPPLargeResidualExclusionTest, DropsSingleOutlierWhenRmsIsWithinThreshold) {
    SyntheticColdStartScene scene;
    SatelliteId biased;
    const ObservationData epoch = seededEpochWithBias(scene, 60.0, &biased);
    ASSERT_FALSE(epoch.observations.empty());

    // RAIM FDE and the outlier screen would otherwise remove the outlier on
    // their own; the CLAS seed turns both off as well.
    SPPProcessor::SPPConfig off_config;
    off_config.enable_raim_fde = false;
    off_config.enable_outlier_detection = false;
    SPPProcessor::SPPConfig on_config = off_config;
    on_config.large_residual_exclusion_m = 20.0;
    SPPProcessor off(off_config);
    SPPProcessor on(on_config);
    ASSERT_TRUE(off.initialize(exclusionSceneConfig()));
    ASSERT_TRUE(on.initialize(exclusionSceneConfig()));

    const auto off_solution = off.processEpoch(epoch, scene.nav);
    const auto on_solution = on.processEpoch(epoch, scene.nav);
    ASSERT_TRUE(off_solution.isValid());
    ASSERT_TRUE(on_solution.isValid());
    EXPECT_TRUE(usesSatellite(off_solution, biased));
    EXPECT_FALSE(usesSatellite(on_solution, biased));

    // The exclusion converges to the solve without that satellite.
    ObservationData without = epoch;
    without.observations.erase(
        std::remove_if(without.observations.begin(), without.observations.end(),
                       [&](const Observation& observation) {
                           return observation.satellite == biased;
                       }),
        without.observations.end());
    SPPProcessor reference(off_config);
    ASSERT_TRUE(reference.initialize(exclusionSceneConfig()));
    const auto reference_solution = reference.processEpoch(without, scene.nav);
    ASSERT_TRUE(reference_solution.isValid());
    EXPECT_LT((on_solution.position_ecef - reference_solution.position_ecef).norm(), 1e-2);
    EXPECT_GT((off_solution.position_ecef - reference_solution.position_ecef).norm(), 3.0);
}

TEST(SPPLargeResidualExclusionTest, KeepsEverySatelliteWhenRmsExceedsThreshold) {
    // exclsat() returns early when the whole solution is worse than the
    // threshold; only a mostly consistent solution sheds its outliers.
    SyntheticColdStartScene scene;
    SatelliteId biased;
    const ObservationData epoch = seededEpochWithBias(scene, 400.0, &biased);
    ASSERT_FALSE(epoch.observations.empty());

    SPPProcessor::SPPConfig off_config;
    off_config.enable_raim_fde = false;
    off_config.enable_outlier_detection = false;
    SPPProcessor::SPPConfig on_config = off_config;
    on_config.large_residual_exclusion_m = 20.0;
    SPPProcessor off(off_config);
    SPPProcessor on(on_config);
    ASSERT_TRUE(off.initialize(exclusionSceneConfig()));
    ASSERT_TRUE(on.initialize(exclusionSceneConfig()));

    const auto off_solution = off.processEpoch(epoch, scene.nav);
    const auto on_solution = on.processEpoch(epoch, scene.nav);
    ASSERT_EQ(off_solution.isValid(), on_solution.isValid());
    EXPECT_EQ(off_solution.satellites_used, on_solution.satellites_used);
    EXPECT_EQ(off_solution.position_ecef, on_solution.position_ecef);
}

// ---------------------------------------------------------------------------
// Barometer-aided height (default OFF).
// ---------------------------------------------------------------------------
namespace {

double ellipsoidalHeight(const Vector3d& ecef) {
    double lat = 0.0, lon = 0.0, h = 0.0;
    ecef2geodetic(ecef, lat, lon, h);
    return h;
}

SPPProcessor::SPPConfig baroSppConfig() {
    SPPProcessor::SPPConfig config;
    config.baro.enabled = true;
    config.baro.baro_sigma_m = 0.5;
    config.baro.init_min_satellites = 6;
    config.baro.sample_window_s = 2.0;
    return config;
}

}  // namespace

TEST(SPPBarometerTest, DisabledIsBitIdenticalEvenWithSamplesAndNoSamples) {
    SyntheticColdStartScene scene;
    SPPProcessor plain;
    SPPProcessor::SPPConfig off_config;  // baro.enabled == false
    SPPProcessor with_samples(off_config);
    ASSERT_TRUE(plain.initialize(syntheticColdStartConfig()));
    ASSERT_TRUE(with_samples.initialize(syntheticColdStartConfig()));
    for (int k = 0; k < 6; ++k) {
        const GNSSTime time(2300, 100000.0 + k);
        const auto epoch = scene.observe(time);
        // Samples are inert while disabled.
        with_samples.addBarometerSample(time, 1000.0 - k);
        const auto a = plain.processEpoch(epoch, scene.nav);
        const auto b = with_samples.processEpoch(epoch, scene.nav);
        ASSERT_TRUE(a.isValid());
        ASSERT_TRUE(b.isValid());
        EXPECT_EQ(a.position_ecef(0), b.position_ecef(0));
        EXPECT_EQ(a.position_ecef(1), b.position_ecef(1));
        EXPECT_EQ(a.position_ecef(2), b.position_ecef(2));
        EXPECT_EQ(a.receiver_clock_bias, b.receiver_clock_bias);
        EXPECT_FALSE(with_samples.lastBaroDiagnostics().baro_available);
    }
}

TEST(SPPBarometerTest, EnabledWithoutSamplesEqualsOffPath) {
    SyntheticColdStartScene scene;
    SPPProcessor off;
    SPPProcessor on(baroSppConfig());
    ASSERT_TRUE(off.initialize(syntheticColdStartConfig()));
    ASSERT_TRUE(on.initialize(syntheticColdStartConfig()));
    for (int k = 0; k < 4; ++k) {
        const auto epoch = scene.observe(GNSSTime(2300, 100000.0 + k));
        const auto a = off.processEpoch(epoch, scene.nav);
        const auto b = on.processEpoch(epoch, scene.nav);
        ASSERT_TRUE(a.isValid());
        ASSERT_TRUE(b.isValid());
        EXPECT_EQ(a.position_ecef(0), b.position_ecef(0));
        EXPECT_EQ(a.position_ecef(2), b.position_ecef(2));
        EXPECT_FALSE(on.lastBaroDiagnostics().baro_available);
        EXPECT_FALSE(on.lastBaroDiagnostics().constraint_applied);
    }
}

TEST(SPPBarometerTest, FutureSampleIsNeverUsed) {
    SyntheticColdStartScene scene;
    SPPProcessor on(baroSppConfig());
    ASSERT_TRUE(on.initialize(syntheticColdStartConfig()));
    const GNSSTime time(2300, 100000.0);
    on.addBarometerSample(time + 5.0, 1000.0);  // stamped after the epoch
    ASSERT_TRUE(on.processEpoch(scene.observe(time), scene.nav).isValid());
    EXPECT_FALSE(on.lastBaroDiagnostics().baro_available);
}

// 300 clean epochs let the filter learn the unknown barometer offset (the
// first epoch fixes b only to the GNSS height accuracy, ~14 m here, so a bias
// appearing early is legitimately followed).  Then every pseudorange carries
// the exact geometric effect of a +20 m vertical displacement (a consistent,
// RAIM-invisible vertical error as from urban multipath).  The unconstrained
// height moves by ~20 m while the barometer prior - which does not contain the
// epoch's own GNSS height - keeps the constrained height close to the truth.
TEST(SPPBarometerTest, ConstraintLimitsVerticalErrorFromConsistentVerticalBias) {
    SyntheticColdStartScene scene;
    SPPProcessor::SPPConfig config = baroSppConfig();
    config.baro.init_min_satellites = 4;
    config.baro.gnss_sigma_floor_m = 3.0;
    SPPProcessor on(config);
    ASSERT_TRUE(on.initialize(syntheticColdStartConfig()));
    const double true_height = ellipsoidalHeight(scene.truth);
    const Vector3d up = scene.truth.normalized();
    const double baro_offset = 4.2;  // unknown weather/HVAC offset
    int constrained_epochs = 0;
    double worst_unconstrained = 0.0;
    double worst_final = 0.0;
    constexpr int kCleanEpochs = 300;
    for (int k = 0; k < kCleanEpochs + 40; ++k) {
        const GNSSTime time(2300, 100000.0 + k);
        auto epoch = scene.observe(time);
        if (k >= kCleanEpochs) {
            for (auto& observation : epoch.observations) {
                const auto& sat_eph =
                    scene.nav.ephemeris_data.at(observation.satellite).front();
                Vector3d pos, vel;
                double clk, drift;
                ASSERT_TRUE(sat_eph.calculateSatelliteState(time - 0.075, pos, vel, clk, drift));
                const double sin_el = (pos - scene.truth).normalized().dot(up);
                observation.pseudorange += -20.0 * sin_el;
            }
        }
        on.addBarometerSample(
            time, barometer::standardAtmosphereHeightToPressureHpa(true_height + baro_offset));
        const auto solution = on.processEpoch(epoch, scene.nav);
        ASSERT_TRUE(solution.isValid()) << k;
        const auto& diag = on.lastBaroDiagnostics();
        ASSERT_TRUE(diag.baro_available) << k;
        if (k == 0) {
            EXPECT_TRUE(diag.initialized_this_epoch);
            EXPECT_FALSE(diag.constraint_applied);
            EXPECT_NEAR(diag.bias_m, baro_offset + (true_height - diag.unconstrained_height_m), 0.6);
        }
        if (k < kCleanEpochs) {
            continue;
        }
        if (diag.constraint_applied) {
            ++constrained_epochs;
        }
        worst_unconstrained = std::max(
            worst_unconstrained,
            std::abs(diag.unconstrained_height_m - ellipsoidalHeight(scene.truth)));
        worst_final = std::max(
            worst_final, std::abs(ellipsoidalHeight(solution.position_ecef) - true_height));
    }
    EXPECT_GE(constrained_epochs, 38);
    EXPECT_GT(worst_unconstrained, 12.0);  // the vertical bias really moves the fix
    EXPECT_LT(worst_final, 0.25 * worst_unconstrained);
}

TEST(SPPBarometerTest, ConstraintLeavesConsistentScenesUnharmed) {
    SyntheticColdStartScene scene;
    SPPProcessor::SPPConfig config = baroSppConfig();
    config.baro.init_min_satellites = 4;
    SPPProcessor off;
    SPPProcessor on(config);
    ASSERT_TRUE(off.initialize(syntheticColdStartConfig()));
    ASSERT_TRUE(on.initialize(syntheticColdStartConfig()));
    const double true_height = ellipsoidalHeight(scene.truth);
    int constrained_epochs = 0;
    for (int k = 0; k < 20; ++k) {
        const GNSSTime time(2300, 100000.0 + k);
        on.addBarometerSample(
            time, barometer::standardAtmosphereHeightToPressureHpa(true_height - 2.0));
        const auto epoch = scene.observe(time);
        const auto a = off.processEpoch(epoch, scene.nav);
        const auto b = on.processEpoch(epoch, scene.nav);
        ASSERT_TRUE(a.isValid());
        ASSERT_TRUE(b.isValid());
        // The synthetic scene has a small modelling error; the barometer-aided
        // fix must not be worse than the unaided fix by more than a metre.
        EXPECT_LT((b.position_ecef - scene.truth).norm(),
                  (a.position_ecef - scene.truth).norm() + 1.0) << k;
        EXPECT_LT((b.position_ecef - scene.truth).norm(), 5.0) << k;
        if (on.lastBaroDiagnostics().constraint_applied) {
            ++constrained_epochs;
        }
    }
    EXPECT_GE(constrained_epochs, 10);
}

TEST_F(SPPTest, ProcessorInitialization) {
    ASSERT_NE(spp_processor_, nullptr);

    const auto config = spp_processor_->getSPPConfig();
    EXPECT_GT(config.max_iterations, 0);
    EXPECT_GT(config.pseudorange_sigma, 0.0);
}

TEST_F(SPPTest, BasicPositioning) {
    const auto solution = spp_processor_->processEpoch(obs_data_, nav_data_);

    EXPECT_TRUE(solution.isValid());
    EXPECT_EQ(solution.status, SolutionStatus::SPP);
    EXPECT_GE(solution.num_satellites, 4);
    EXPECT_GT(solution.pdop, 0.0);
    EXPECT_LT(solution.pdop, 20.0);
}

TEST_F(SPPTest, PositionCovarianceIsFinitePsdAndDeterministic) {
    SPPProcessor first;
    SPPProcessor second;
    ASSERT_TRUE(first.initialize(processor_config_));
    ASSERT_TRUE(second.initialize(processor_config_));

    const auto first_solution = first.processEpoch(obs_data_, nav_data_);
    const auto second_solution = second.processEpoch(obs_data_, nav_data_);

    ASSERT_TRUE(first_solution.isValid());
    ASSERT_TRUE(second_solution.isValid());
    ASSERT_TRUE(first_solution.position_covariance.allFinite());
    ASSERT_TRUE(second_solution.position_covariance.allFinite());
    EXPECT_TRUE(first_solution.position_covariance.isApprox(
        second_solution.position_covariance, 1e-12));

    const Eigen::Matrix3d first_covariance =
        0.5 * (first_solution.position_covariance +
               first_solution.position_covariance.transpose());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(
        first_covariance);
    ASSERT_EQ(eigen_solver.info(), Eigen::Success);
    EXPECT_GE(eigen_solver.eigenvalues().minCoeff(), -1e-10);
}

TEST_F(SPPTest, InsufficientSatellites) {
    const ObservationData trimmed = makeInsufficientObservationSet();
    ASSERT_EQ(trimmed.observations.size(), 3u);

    const auto solution = spp_processor_->processEpoch(trimmed, nav_data_);

    EXPECT_FALSE(solution.isValid());
    EXPECT_LT(solution.num_satellites, 4);
}

TEST_F(SPPTest, QualityControl) {
    ObservationData degraded = obs_data_;
    SatelliteId downgraded_sat;
    bool changed = false;

    for (auto& obs : degraded.observations) {
        if (obs.signal != SignalType::GPS_L1CA || !obs.valid || !obs.has_pseudorange) {
            continue;
        }
        downgraded_sat = obs.satellite;
        obs.snr = -1.0;
        changed = true;
        break;
    }

    ASSERT_TRUE(changed);

    const auto solution = spp_processor_->processEpoch(degraded, nav_data_);

    EXPECT_TRUE(solution.isValid());

    bool found_downgraded = false;
    for (const auto& sat : solution.satellites_used) {
        if (sat == downgraded_sat) {
            found_downgraded = true;
            break;
        }
    }
    EXPECT_FALSE(found_downgraded);
}

TEST_F(SPPTest, DOPCalculation) {
    const auto solution = spp_processor_->processEpoch(obs_data_, nav_data_);

    ASSERT_TRUE(solution.isValid());
    EXPECT_GT(solution.gdop, 0.0);
    EXPECT_GT(solution.pdop, 0.0);
    EXPECT_GT(solution.hdop, 0.0);
    EXPECT_GT(solution.vdop, 0.0);
    EXPECT_GE(solution.gdop, solution.pdop);
}

TEST_F(SPPTest, ProcessingStatistics) {
    const auto solution = spp_processor_->processEpoch(obs_data_, nav_data_);
    const auto stats = spp_processor_->getStats();

    ASSERT_TRUE(solution.isValid());
    EXPECT_GE(solution.processing_time_ms, 0.0);
    EXPECT_GE(solution.iterations, 1);
    EXPECT_GE(solution.residual_rms, 0.0);
    EXPECT_EQ(stats.total_epochs, 1u);
    EXPECT_EQ(stats.valid_solutions, 1u);
    EXPECT_GE(stats.average_processing_time_ms, 0.0);
}

TEST_F(SPPTest, MultipleEpochs) {
    auto epochs = loadEpochs(10);
    ASSERT_EQ(epochs.size(), 10u);

    spp_processor_->reset();
    ASSERT_TRUE(spp_processor_->initialize(processor_config_));

    int valid_solutions = 0;
    for (const auto& epoch : epochs) {
        const auto solution = spp_processor_->processEpoch(epoch, nav_data_);
        if (solution.isValid()) {
            valid_solutions++;
        }
    }

    EXPECT_GE(valid_solutions, 8);
}

TEST_F(SPPTest, UtilityFunctions) {
    const Vector3d receiver_pos(4000000.0, 3000000.0, 2000000.0);
    const Vector3d satellite_pos(20000000.0, 15000000.0, 10000000.0);

    const double elevation = spp_utils::calculateElevation(receiver_pos, satellite_pos);
    EXPECT_GE(elevation, 0.0);
    EXPECT_LE(elevation, M_PI / 2);

    const double azimuth = spp_utils::calculateAzimuth(receiver_pos, satellite_pos);
    EXPECT_GE(azimuth, -M_PI);
    EXPECT_LE(azimuth, M_PI);

    const auto geodetic = spp_utils::ecefToGeodetic(receiver_pos);
    EXPECT_GE(geodetic.latitude, -M_PI / 2);
    EXPECT_LE(geodetic.latitude, M_PI / 2);
    EXPECT_GE(geodetic.longitude, -M_PI);
    EXPECT_LE(geodetic.longitude, M_PI);

    const auto ecef_back = spp_utils::geodeticToEcef(geodetic);
    EXPECT_NEAR(ecef_back(0), receiver_pos(0), 1.0);
    EXPECT_NEAR(ecef_back(1), receiver_pos(1), 1.0);
    EXPECT_NEAR(ecef_back(2), receiver_pos(2), 1.0);
}

TEST_F(SPPTest, ReadsMixedConstellationObservationEpochsFromOdaiba) {
    ObservationData odaiba_epoch;
    io::RINEXReader::RINEXHeader odaiba_header;
    ASSERT_TRUE(loadOdaibaFirstEpoch(odaiba_epoch, odaiba_header));

    std::set<GNSSSystem> systems;
    for (const auto& obs : odaiba_epoch.observations) {
        systems.insert(obs.satellite.system);
    }

    EXPECT_TRUE(systems.count(GNSSSystem::GPS));
    EXPECT_TRUE(systems.count(GNSSSystem::BeiDou));
    EXPECT_TRUE(systems.count(GNSSSystem::Galileo));
    EXPECT_TRUE(systems.count(GNSSSystem::QZSS));
}

TEST_F(SPPTest, ReadsNonGpsBroadcastEphemerisFromMixedNavigationFile) {
    NavigationData mixed_nav;
    ASSERT_TRUE(loadOdaibaMixedNavigation(mixed_nav));

    bool has_beidou = false;
    bool has_galileo = false;
    bool has_glonass = false;
    bool has_qzss = false;
    bool has_beidou_secondary_delay = false;
    for (const auto& [sat, ephs] : mixed_nav.ephemeris_data) {
        has_beidou = has_beidou || sat.system == GNSSSystem::BeiDou;
        has_galileo = has_galileo || sat.system == GNSSSystem::Galileo;
        has_glonass = has_glonass || sat.system == GNSSSystem::GLONASS;
        has_qzss = has_qzss || sat.system == GNSSSystem::QZSS;
        if (sat.system == GNSSSystem::BeiDou) {
            for (const auto& eph : ephs) {
                if (std::abs(eph.tgd_secondary) > 0.0) {
                    has_beidou_secondary_delay = true;
                    break;
                }
            }
        }
    }

    EXPECT_TRUE(has_beidou);
    EXPECT_TRUE(has_galileo);
    EXPECT_TRUE(has_glonass);
    EXPECT_TRUE(has_qzss);
    EXPECT_TRUE(has_beidou_secondary_delay);
}

TEST_F(SPPTest, ComputesGlonassBroadcastStateFromMixedNavigationFile) {
    NavigationData mixed_nav;
    ASSERT_TRUE(loadOdaibaMixedNavigation(mixed_nav));

    ObservationData odaiba_epoch;
    io::RINEXReader::RINEXHeader odaiba_header;
    ASSERT_TRUE(loadOdaibaFirstEpoch(odaiba_epoch, odaiba_header));

    bool solved_glonass = false;
    for (const auto& obs : odaiba_epoch.observations) {
        if (obs.satellite.system != GNSSSystem::GLONASS) {
            continue;
        }
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        if (mixed_nav.calculateSatelliteState(obs.satellite, odaiba_epoch.time, pos, vel, clk, drift)) {
            EXPECT_TRUE(pos.allFinite());
            EXPECT_GT(pos.norm(), 1.5e7);
            solved_glonass = true;
            break;
        }
    }

    EXPECT_TRUE(solved_glonass);
}

TEST_F(SPPTest, ComputesBeiDouBroadcastStateFromMixedNavigationFile) {
    NavigationData mixed_nav;
    ASSERT_TRUE(loadOdaibaMixedNavigation(mixed_nav));

    ObservationData odaiba_epoch;
    io::RINEXReader::RINEXHeader odaiba_header;
    ASSERT_TRUE(loadOdaibaFirstEpoch(odaiba_epoch, odaiba_header));

    bool solved_beidou = false;
    for (const auto& obs : odaiba_epoch.observations) {
        if (obs.satellite.system != GNSSSystem::BeiDou) {
            continue;
        }
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        if (mixed_nav.calculateSatelliteState(obs.satellite, odaiba_epoch.time, pos, vel, clk, drift)) {
            EXPECT_TRUE(pos.allFinite());
            EXPECT_GT(pos.norm(), 2.0e7);
            solved_beidou = true;
            break;
        }
    }

    EXPECT_TRUE(solved_beidou);
}

TEST_F(SPPTest, ComputesGalileoBroadcastStateFromMixedNavigationFile) {
    NavigationData mixed_nav;
    ASSERT_TRUE(loadOdaibaMixedNavigation(mixed_nav));

    ObservationData odaiba_epoch;
    io::RINEXReader::RINEXHeader odaiba_header;
    ASSERT_TRUE(loadOdaibaFirstEpoch(odaiba_epoch, odaiba_header));

    bool solved_galileo = false;
    for (const auto& obs : odaiba_epoch.observations) {
        if (obs.satellite.system != GNSSSystem::Galileo) {
            continue;
        }
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        if (mixed_nav.calculateSatelliteState(obs.satellite, odaiba_epoch.time, pos, vel, clk, drift)) {
            EXPECT_TRUE(pos.allFinite());
            EXPECT_GT(pos.norm(), 2.0e7);
            solved_galileo = true;
            break;
        }
    }

    EXPECT_TRUE(solved_galileo);
}

TEST_F(SPPTest, UsesMultipleConstellationsOnOdaibaEpoch) {
    ObservationData odaiba_epoch;
    io::RINEXReader::RINEXHeader odaiba_header;
    NavigationData mixed_nav;
    ASSERT_TRUE(loadOdaibaFirstEpoch(odaiba_epoch, odaiba_header));
    ASSERT_TRUE(loadOdaibaMixedNavigation(mixed_nav));

    spp_processor_->reset();
    ASSERT_TRUE(spp_processor_->initialize(processor_config_));
    const auto solution = spp_processor_->processEpoch(odaiba_epoch, mixed_nav);

    ASSERT_TRUE(solution.isValid());
    std::set<GNSSSystem> used_systems;
    for (const auto& sat : solution.satellites_used) {
        used_systems.insert(sat.system);
    }
    EXPECT_TRUE(used_systems.count(GNSSSystem::GPS));
    EXPECT_TRUE(used_systems.count(GNSSSystem::GLONASS));
    EXPECT_TRUE(used_systems.count(GNSSSystem::BeiDou));
    EXPECT_TRUE(used_systems.count(GNSSSystem::QZSS));
    EXPECT_GE(used_systems.size(), 4U);
    const auto& system_biases = spp_processor_->getSystemBiases();
    ASSERT_TRUE(system_biases.count(GNSSSystem::GLONASS));
    ASSERT_TRUE(system_biases.count(GNSSSystem::BeiDou));
    EXPECT_TRUE(std::isfinite(system_biases.at(GNSSSystem::GLONASS)));
    EXPECT_TRUE(std::isfinite(system_biases.at(GNSSSystem::BeiDou)));
}

TEST_F(SPPTest, BeiDouEnabledSPPStaysCloseOnOdaibaSequence) {
    if (!sourcePathExists("data/driving/Tokyo_Data/Odaiba/base.nav") ||
        !sourcePathExists("data/driving/Tokyo_Data/Odaiba/rover_trimble.obs")) {
        GTEST_SKIP() << "repo Odaiba test data is not available";
    }
    NavigationData mixed_nav;
    ASSERT_TRUE(loadOdaibaMixedNavigation(mixed_nav));

    io::RINEXReader obs_reader;
    ASSERT_TRUE(obs_reader.open(sourcePath("data/driving/Tokyo_Data/Odaiba/rover_trimble.obs")));
    io::RINEXReader::RINEXHeader header;
    ASSERT_TRUE(obs_reader.readHeader(header));

    SPPProcessor::SPPConfig baseline_config;
    baseline_config.enable_beidou = false;
    SPPProcessor baseline_processor(baseline_config);
    ASSERT_TRUE(baseline_processor.initialize(processor_config_));

    SPPProcessor beidou_processor;
    ASSERT_TRUE(beidou_processor.initialize(processor_config_));

    ObservationData epoch;
    int count = 0;
    int beidou_improves_sat_count = 0;
    while (count < 20 && obs_reader.readObservationEpoch(epoch)) {
        if (header.approximate_position.norm() > 0.0) {
            epoch.receiver_position = header.approximate_position;
        }

        const auto baseline = baseline_processor.processEpoch(epoch, mixed_nav);
        const auto beidou = beidou_processor.processEpoch(epoch, mixed_nav);
        ASSERT_TRUE(baseline.isValid()) << count;
        ASSERT_TRUE(beidou.isValid()) << count;

        const double position_delta = (baseline.position_ecef - beidou.position_ecef).norm();
        EXPECT_LT(position_delta, 3.0) << count;
        EXPECT_GE(beidou.num_satellites, baseline.num_satellites) << count;
        if (beidou.num_satellites > baseline.num_satellites) {
            beidou_improves_sat_count++;
        }
        count++;
    }

    EXPECT_EQ(count, 20);
    EXPECT_GT(beidou_improves_sat_count, 0);
}

// ---------------------------------------------------------------------------
// IFLC broadcast group delay (GPS/QZSS: IS-GPS-200 gamma_1k * TGD).
// ---------------------------------------------------------------------------
namespace {

// Same 24-slot Kepler geometry as SyntheticColdStartScene, parameterised by
// constellation and by the broadcast TGD.  Observations are physical: every
// signal carries the satellite group delay it would see in the ICD model.
struct IflcGroupDelayScene {
    Vector3d truth = Vector3d(-3959000.0, 3354000.0, 3697000.0);
    double clock_bias_m = 0.0;  // receiver clock folded into truth: isolates group delay
    GNSSSystem system;
    NavigationData nav;
    std::map<int, double> tgd_s;  // by PRN (broadcast TGD, seconds)

    // tgd_by_prn(prn) -> TGD [s]; tgd_secondary_s -> Ephemeris::tgd_secondary.
    template <typename TgdFn>
    IflcGroupDelayScene(GNSSSystem sys, TgdFn tgd_by_prn, double tgd_secondary_s = 0.0)
        : system(sys) {
        const GNSSTime toe(2300, 100000.0);
        for (int plane = 0; plane < 6; ++plane) {
            for (int slot = 0; slot < 4; ++slot) {
                Ephemeris eph;
                const int prn = 6 + plane * 4 + slot;  // keeps clear of BDS GEO PRNs
                eph.valid = true;
                eph.satellite = SatelliteId(sys, prn);
                eph.toe = eph.toc = toe;
                eph.toes = toe.tow;
                eph.week = 2300;
                eph.sqrt_a = std::sqrt(26560000.0);
                eph.e = 0.005;
                eph.i0 = 55.0 * M_PI / 180.0;
                eph.omega0 = plane * (M_PI / 3.0);
                eph.omega = 0.0;
                eph.m0 = slot * (M_PI / 2.0) + plane * (M_PI / 12.0);
                eph.omega_dot = -8.0e-9;
                eph.tgd = tgd_by_prn(prn);
                eph.tgd_secondary = tgd_secondary_s;
                tgd_s[prn] = eph.tgd;
                nav.addEphemeris(eph);
            }
        }
    }

    // obs_delay_m(prn, signal) -> group delay [m] present in that code.
    template <typename DelayFn>
    ObservationData observe(const GNSSTime& time,
                            const std::vector<SignalType>& signals,
                            DelayFn obs_delay_m) const {
        ObservationData epoch;
        epoch.time = time;
        epoch.receiver_position = Vector3d::Zero();
        const Vector3d up = truth.normalized();
        for (const auto& [sat, ephs] : nav.ephemeris_data) {
            (void)ephs;
            double tau = 0.075;
            Vector3d rotated = Vector3d::Zero();
            double sat_clock_s = 0.0;
            bool ok = true;
            for (int i = 0; i < 5; ++i) {
                Vector3d pos, vel;
                double clk, drift;
                // Same navigation-level state the solver uses (per-system
                // constants, relativistic clock term).
                if (!nav.calculateSatelliteState(sat, time - tau, pos, vel, clk, drift)) {
                    ok = false;
                    break;
                }
                sat_clock_s = clk;
                const double angle = constants::OMEGA_E * tau;
                Eigen::Matrix3d rot;
                rot << std::cos(angle), std::sin(angle), 0.0,
                      -std::sin(angle), std::cos(angle), 0.0,
                       0.0, 0.0, 1.0;
                rotated = rot * pos;
                tau = (rotated - truth).norm() / constants::SPEED_OF_LIGHT;
            }
            if (!ok) continue;
            const Vector3d los = (rotated - truth).normalized();
            if (std::asin(los.dot(up)) * 180.0 / M_PI < 5.0) continue;
            for (const SignalType signal : signals) {
                Observation obs;
                obs.satellite = sat;
                obs.signal = signal;
                obs.pseudorange = (rotated - truth).norm() + clock_bias_m -
                                  sat_clock_s * constants::SPEED_OF_LIGHT +
                                  obs_delay_m(sat.prn, signal);
                obs.pseudorange_observation_type =
                    (signal == SignalType::GPS_L2C || signal == SignalType::GPS_L2P) ? "C2W" : "";
                obs.snr = 45.0;
                obs.valid = true;
                obs.has_pseudorange = true;
                epoch.addObservation(obs);
            }
        }
        return epoch;
    }
};

ProcessorConfig iflcProcessorConfig() {
    ProcessorConfig config = syntheticColdStartConfig();
    config.elevation_mask = 10.0;
    return config;
}

SPPProcessor::SPPConfig iflcSppConfig() {
    SPPProcessor::SPPConfig config;
    config.use_ionosphere_free_combination = true;
    config.enable_raim_fde = false;
    config.enable_outlier_detection = false;
    return config;
}

// IFLC coefficients straight from the definition (independent of spp_utils).
std::pair<double, double> iflcCoefficients(double f1, double f2) {
    const double d = f1 * f1 - f2 * f2;
    return {f1 * f1 / d, -f2 * f2 / d};
}

// Group delay [m] that preprocessEpoch() removed from each IFLC/single row:
// corrected_pr(TGD = 0) - corrected_pr(TGD = T) for identical observations.
std::map<int, double> removedGroupDelayByPrn(GNSSSystem system,
                                             const std::vector<SignalType>& signals,
                                             double tgd_s,
                                             const SPPProcessor::SPPConfig& spp_config,
                                             double tgd_secondary_s = 0.0,
                                             bool expect_ionosphere_free = true) {
    const GNSSTime time(2300, 100000.0);
    const auto zero = [](int) { return 0.0; };
    const auto with_tgd = [tgd_s](int) { return tgd_s; };
    const auto no_delay = [](int, SignalType) { return 0.0; };
    IflcGroupDelayScene scene_zero(system, zero, 0.0);
    IflcGroupDelayScene scene_tgd(system, with_tgd, tgd_secondary_s);
    const ObservationData epoch = scene_zero.observe(time, signals, no_delay);

    std::map<int, double> corrected[2];
    for (int arm = 0; arm < 2; ++arm) {
        SPPProcessor processor;
        EXPECT_TRUE(processor.initialize(iflcProcessorConfig()));
        processor.setSPPConfig(spp_config);
        const auto result = processor.preprocessEpoch(
            epoch, arm == 0 ? scene_zero.nav : scene_tgd.nav);
        for (const auto& m : result.second) {
            EXPECT_EQ(m.ionosphere_free, expect_ionosphere_free);
            corrected[arm][m.identity.satellite.prn] = m.corrected_pseudorange;
        }
    }
    std::map<int, double> removed;
    for (const auto& [prn, value] : corrected[0]) {
        const auto it = corrected[1].find(prn);
        if (it != corrected[1].end()) {
            removed[prn] = value - it->second;
        }
    }
    return removed;
}

constexpr double kTestTgdSeconds = 12.0e-9;  // 3.6 m: far above any tolerance

}  // namespace

TEST(SPPIflcGroupDelayTest, GpsL1L2RemovesGammaScaledTgd) {
    const double f1 = constants::GPS_L1_FREQ;
    const double f2 = constants::GPS_L2_FREQ;
    const auto [c1, c2] = iflcCoefficients(f1, f2);
    const double gamma = (f1 / f2) * (f1 / f2);
    const double expected = (c1 + c2 * gamma) * constants::SPEED_OF_LIGHT * kTestTgdSeconds;
    // The legacy value (c1 + c2) * c * TGD would be the whole c * TGD.
    ASSERT_GT(constants::SPEED_OF_LIGHT * kTestTgdSeconds, 3.0);
    const auto removed = removedGroupDelayByPrn(
        GNSSSystem::GPS, {SignalType::GPS_L1CA, SignalType::GPS_L2C}, kTestTgdSeconds,
        iflcSppConfig());
    ASSERT_GE(removed.size(), 6u);
    for (const auto& [prn, value] : removed) {
        EXPECT_NEAR(value, expected, 1e-6) << "G" << prn;
    }
}

TEST(SPPIflcGroupDelayTest, GpsL1L5RemovesGammaScaledTgd) {
    const double f1 = constants::GPS_L1_FREQ;
    const double f5 = constants::GPS_L5_FREQ;
    const auto [c1, c5] = iflcCoefficients(f1, f5);
    const double gamma = (f1 / f5) * (f1 / f5);
    const double expected = (c1 + c5 * gamma) * constants::SPEED_OF_LIGHT * kTestTgdSeconds;
    const auto removed = removedGroupDelayByPrn(
        GNSSSystem::GPS, {SignalType::GPS_L1CA, SignalType::GPS_L5}, kTestTgdSeconds,
        iflcSppConfig());
    ASSERT_GE(removed.size(), 6u);
    for (const auto& [prn, value] : removed) {
        EXPECT_NEAR(value, expected, 1e-6) << "G" << prn;
    }
}

TEST(SPPIflcGroupDelayTest, QzssL1L2AndL1L5RemoveGammaScaledTgd) {
    for (const SignalType secondary : {SignalType::QZS_L2C, SignalType::QZS_L5}) {
        const double f1 = constants::GPS_L1_FREQ;
        const double fk = secondary == SignalType::QZS_L2C ? constants::GPS_L2_FREQ
                                                           : constants::GPS_L5_FREQ;
        const auto [c1, ck] = iflcCoefficients(f1, fk);
        const double gamma = (f1 / fk) * (f1 / fk);
        const double expected = (c1 + ck * gamma) * constants::SPEED_OF_LIGHT * kTestTgdSeconds;
        const auto removed = removedGroupDelayByPrn(
            GNSSSystem::QZSS, {SignalType::QZS_L1CA, secondary}, kTestTgdSeconds,
            iflcSppConfig());
        ASSERT_GE(removed.size(), 6u);
        for (const auto& [prn, value] : removed) {
            EXPECT_NEAR(value, expected, 1e-6) << "J" << prn;
        }
    }
}

TEST(SPPIflcGroupDelayTest, SingleFrequencyRowsKeepFullTgd) {
    // An L1-only GPS row (no IFLC possible) still removes c * TGD, both with
    // and without the IFLC option enabled.
    for (const bool iflc : {false, true}) {
        SPPProcessor::SPPConfig config = iflcSppConfig();
        config.use_ionosphere_free_combination = iflc;
        const auto removed = removedGroupDelayByPrn(
            GNSSSystem::GPS, {SignalType::GPS_L1CA}, kTestTgdSeconds, config, 0.0,
            /*expect_ionosphere_free=*/false);
        ASSERT_GE(removed.size(), 6u);
        for (const auto& [prn, value] : removed) {
            EXPECT_NEAR(value, constants::SPEED_OF_LIGHT * kTestTgdSeconds, 1e-6)
                << "G" << prn << " iflc=" << iflc;
        }
    }
}

TEST(SPPIflcGroupDelayTest, GpsDualFrequencyWithoutIflcOptionUsesPrimaryOnly) {
    // Default (non-IFLC) config never forms the combination: unchanged.
    SPPProcessor::SPPConfig config = iflcSppConfig();
    config.use_ionosphere_free_combination = false;
    const auto removed = removedGroupDelayByPrn(
        GNSSSystem::GPS, {SignalType::GPS_L1CA, SignalType::GPS_L2C}, kTestTgdSeconds, config,
        0.0, /*expect_ionosphere_free=*/false);
    ASSERT_GE(removed.size(), 6u);
    for (const auto& [prn, value] : removed) {
        EXPECT_NEAR(value, constants::SPEED_OF_LIGHT * kTestTgdSeconds, 1e-6) << "G" << prn;
    }
}

TEST(SPPIflcGroupDelayTest, GalileoAndBeiDouIflcRowsAreUnchanged) {
    // Galileo: every signal returns the same BGD, so IFLC removes
    // (c1 + c2) * c * BGD = c * BGD (legacy behaviour, not gamma-scaled).
    {
        const auto removed = removedGroupDelayByPrn(
            GNSSSystem::Galileo, {SignalType::GAL_E1, SignalType::GAL_E5A}, kTestTgdSeconds,
            iflcSppConfig());
        ASSERT_GE(removed.size(), 6u);
        for (const auto& [prn, value] : removed) {
            EXPECT_NEAR(value, constants::SPEED_OF_LIGHT * kTestTgdSeconds, 1e-6) << "E" << prn;
        }
    }
    // BeiDou B1I/B3I: B1I carries TGD1, B3I carries none: c1 * c * TGD1.
    {
        const auto [c1, c3] = iflcCoefficients(constants::BDS_B1I_FREQ, constants::BDS_B3I_FREQ);
        (void)c3;
        const auto removed = removedGroupDelayByPrn(
            GNSSSystem::BeiDou, {SignalType::BDS_B1I, SignalType::BDS_B3I}, kTestTgdSeconds,
            iflcSppConfig());
        ASSERT_GE(removed.size(), 6u);
        for (const auto& [prn, value] : removed) {
            EXPECT_NEAR(value, c1 * constants::SPEED_OF_LIGHT * kTestTgdSeconds, 1e-6)
                << "C" << prn;
        }
    }
}

TEST(SPPIflcGroupDelayTest, OptOutPathsKeepLegacyHandling) {
    // use_official_no_explicit_code_bias: no group delay at all.
    {
        SPPProcessor::SPPConfig config = iflcSppConfig();
        config.use_official_no_explicit_code_bias = true;
        const auto removed = removedGroupDelayByPrn(
            GNSSSystem::GPS, {SignalType::GPS_L1CA, SignalType::GPS_L2C}, kTestTgdSeconds,
            config);
        ASSERT_GE(removed.size(), 6u);
        for (const auto& [prn, value] : removed) {
            EXPECT_NEAR(value, 0.0, 1e-6) << "G" << prn;
        }
    }
    // mrtklib_iflc_code_bias (literal MRTKLIB IFLC): the preprocess view keeps
    // the unscaled (c1 + c2) * c * TGD = c * TGD it always had.
    {
        SPPProcessor::SPPConfig config = iflcSppConfig();
        config.mrtklib_iflc_code_bias = true;
        const auto removed = removedGroupDelayByPrn(
            GNSSSystem::GPS, {SignalType::GPS_L1CA, SignalType::GPS_L2C}, kTestTgdSeconds,
            config);
        ASSERT_GE(removed.size(), 6u);
        for (const auto& [prn, value] : removed) {
            EXPECT_NEAR(value, constants::SPEED_OF_LIGHT * kTestTgdSeconds, 1e-6) << "G" << prn;
        }
    }
}

// End-to-end through solvePositionLS(): per-satellite TGDs of several metres
// must not leak into an IFLC fix once the L2 leg carries gamma * TGD.
TEST(SPPIflcGroupDelayTest, GpsIflcFixIsFreeOfTgdLeakage) {
    const auto tgd = [](int prn) { return (4.0 + 3.0 * (prn % 5)) * 1.0e-9; };  // 4..16 ns
    IflcGroupDelayScene scene(GNSSSystem::GPS, tgd);
    const double f1 = constants::GPS_L1_FREQ;
    const double f2 = constants::GPS_L2_FREQ;
    const double gamma = (f1 / f2) * (f1 / f2);
    const auto delay = [&](int prn, SignalType signal) {
        const double c_tgd = constants::SPEED_OF_LIGHT * scene.tgd_s.at(prn);
        return signal == SignalType::GPS_L2C ? gamma * c_tgd : c_tgd;
    };
    SPPProcessor processor;
    ASSERT_TRUE(processor.initialize(iflcProcessorConfig()));
    processor.setSPPConfig(iflcSppConfig());
    const auto epoch = scene.observe(GNSSTime(2300, 100000.0),
                                     {SignalType::GPS_L1CA, SignalType::GPS_L2C}, delay);
    ASSERT_GE(epoch.observations.size(), 16u);
    const auto solution = processor.processEpoch(epoch, scene.nav);
    ASSERT_TRUE(solution.isValid());
    EXPECT_LT((solution.position_ecef - scene.truth).norm(), 0.05);
    EXPECT_NEAR(solution.receiver_clock_bias, scene.clock_bias_m, 0.05);
}

TEST(SPPIflcGroupDelayTest, GalileoIflcFixKeepsLegacyBgdRemoval) {
    // Galileo is outside the gamma change: each IFLC row still subtracts
    // (c1 + c2) * c * BGD.  Both E1 and E5a carry c * BGD here, so the fix is
    // exact only when the legacy removal is kept.
    const auto tgd = [](int prn) { return (4.0 + 3.0 * (prn % 5)) * 1.0e-9; };
    IflcGroupDelayScene scene(GNSSSystem::Galileo, tgd);
    const auto delay = [&](int prn, SignalType) {
        return constants::SPEED_OF_LIGHT * scene.tgd_s.at(prn);
    };
    SPPProcessor processor;
    ASSERT_TRUE(processor.initialize(iflcProcessorConfig()));
    processor.setSPPConfig(iflcSppConfig());
    const auto epoch = scene.observe(GNSSTime(2300, 100000.0),
                                     {SignalType::GAL_E1, SignalType::GAL_E5A}, delay);
    ASSERT_GE(epoch.observations.size(), 16u);
    const auto solution = processor.processEpoch(epoch, scene.nav);
    ASSERT_TRUE(solution.isValid());
    EXPECT_LT((solution.position_ecef - scene.truth).norm(), 0.05);
    EXPECT_NEAR(solution.receiver_clock_bias, scene.clock_bias_m, 0.05);
}
