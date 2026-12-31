#include <gtest/gtest.h>

#include <libgnss++/fusion/antenna_phase_map.hpp>
#include <libgnss++/fusion/attitude.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>
#include <sstream>

using namespace libgnss;
using namespace libgnss::attitude;

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;

Eigen::Matrix3Xd square() {
    Eigen::Matrix3Xd body(3, 4);
    body << 0.2, 0.2, -0.2, -0.2, 0.2, -0.2, -0.2, 0.2, 0.0, 0.0, 0.0, 0.0;
    return body;
}

using Pattern = std::function<double(int, const Eigen::Vector3d&)>;

/// A reflection off a leaning plane below every antenna, 5 mm.
double reflection(int antenna, const Eigen::Vector3d& u) {
    const Eigen::Vector3d normal = Eigen::Vector3d(0.3 * std::cos(2.0 * antenna), 0.3 * std::sin(2.0 * antenna), 1.0).normalized();
    return 0.005 * std::sin(2.0 * 3.14159265 * (0.4 + 0.12 * antenna) * 2.0 * u.dot(normal));
}

MultiAntennaEpoch makeEpoch(const Eigen::Quaterniond& q, std::mt19937& rng, const Pattern& pattern, double noise_m = 0.001) {
    const double az[] = {10, 80, 130, 200, 250, 310, 340, 60, 170};
    const double el[] = {75, 40, 55, 35, 50, 30, 45, 22, 18};
    std::normal_distribution<double> gauss(0.0, 1.0);
    std::uniform_int_distribution<int> integer(-50, 50);
    const Eigen::Matrix3Xd body = square();
    MultiAntennaEpoch e;
    e.wavelength_m = 0.19029367;
    e.direction.resize(3, 9);
    e.carrier_m.resize(4, 9);
    e.range_rate_mps = Eigen::MatrixXd::Zero(4, 9);
    e.sigma_m = Eigen::MatrixXd::Constant(4, 9, 0.004);
    for (int j = 0; j < 9; ++j) {
        e.satellites.emplace_back(GNSSSystem::GPS, static_cast<uint8_t>(j + 1));
        e.direction.col(j) << std::sin(az[j] * kDeg) * std::cos(el[j] * kDeg), std::cos(az[j] * kDeg) * std::cos(el[j] * kDeg),
            std::sin(el[j] * kDeg);
    }
    for (int i = 0; i < 4; ++i) {
        const double clock = 30.0 * gauss(rng);
        for (int j = 0; j < 9; ++j) {
            const Eigen::Vector3d u = e.direction.col(j);
            e.carrier_m(i, j) = clock + 7.0 * j - u.dot(q * body.col(i)) + e.wavelength_m * integer(rng) + noise_m * gauss(rng) +
                                pattern(i, q.conjugate() * u);
        }
    }
    return e;
}

Eigen::Quaterniond pose(int k) {
    const double towards = 2.4 * k;
    const double tilt = (3.0 + (7 * k) % 25) * kDeg;
    return smallAngleQuaternion(tilt * Eigen::Vector3d(std::cos(towards), std::sin(towards), 0.0)) *
           smallAngleQuaternion(Eigen::Vector3d(0.0, 0.0, 0.05 * k));
}

/// 95th percentile, degrees.
double error(const AntennaPhaseMap& map, const Pattern& pattern) {
    std::mt19937 rng(9);
    std::vector<double> angle;
    for (int k = 0; k < 60; ++k) {
        const Eigen::Quaterniond truth = pose(7 * k + 3);
        const auto fix = solveMultiAntennaAttitude(makeEpoch(truth, rng, pattern), square(), {}, {}, map);
        EXPECT_TRUE(fix.fixed) << k;
        angle.push_back(fix.q.angularDistance(truth) / kDeg);
    }
    std::sort(angle.begin(), angle.end());
    return angle[56];
}

TEST(AntennaPhaseMapTest, FindsWhatTheVehicleAdds) {
    std::mt19937 rng(1);
    std::normal_distribution<double> gauss(0.0, 0.003);
    AntennaPhaseCalibrator calibrator(square());
    for (int k = 0; k < 400; ++k) {
        const Eigen::Quaterniond truth = pose(k);
        const Eigen::Quaterniond about = truth * smallAngleQuaternion(Eigen::Vector3d(gauss(rng), gauss(rng), gauss(rng)));
        auto epoch = makeEpoch(truth, rng, reflection);
        if (k % 5 == 0) {
            epoch.carrier_m(k % 4, k % 9) = std::nan("");
        }
        calibrator.add(epoch, about, 0.005);
    }
    const AntennaPhaseMap map = calibrator.solve();
    ASSERT_GT(map.degree, 1);
    const double before = error({}, reflection);
    const double after = error(map, reflection);
    const double clean = error({}, [](int, const Eigen::Vector3d&) { return 0.0; });
    EXPECT_GT(before, 0.8);
    EXPECT_LT(after, 0.6 * before);
    EXPECT_LT(after, 1.5 * clean);

    std::stringstream file;
    writeAntennaPhaseMap(file, map);
    AntennaPhaseMap read;
    ASSERT_TRUE(readAntennaPhaseMap(file, &read));
    EXPECT_NEAR(read.at(2, Eigen::Vector3d(0.6, 0.0, 0.8)), map.at(2, Eigen::Vector3d(0.6, 0.0, 0.8)), 1e-6);
    for (const char* text : {"", "tow,roll\n1,2\n", "# antenna phase map\n1,2\n0,0\n0,0\n", "# antenna phase map\n1,2\n0,nan\n0,0\n0,0\n",
                             "# antenna phase map\n99,2\n"}) {
        std::istringstream wrong(text);
        EXPECT_FALSE(readAntennaPhaseMap(wrong, &read)) << text;
    }
}

TEST(AntennaPhaseMapTest, IsReadAgainWhereItMovesTheAttitudeFar) {
    // Two antennas on one side seem to be 25 mm higher, which leans the answer by some 3.5 degrees; signals from low down are 2 mm off.
    AntennaPhaseMap map;
    map.degree = 2;
    map.metres = Eigen::MatrixXd::Zero(8, 4);
    AntennaPhaseMap one = map;
    for (Eigen::Index k = 0; k < 8; ++k) {
        one.metres.setZero();
        one.metres(k, 0) = 1.0;
        const double up = one.at(0, Eigen::Vector3d::UnitZ()), ahead = one.at(0, Eigen::Vector3d::UnitX());
        if (k < 3 && std::abs(up) > 1e-6) {
            map.metres(k, 0) = map.metres(k, 1) = -0.025 / up;
        } else if (k >= 3 && std::abs(ahead) > 1e-6) {
            map.metres(k, 1) = map.metres(k, 2) = 0.002 / ahead;
        }
    }
    const Pattern same = [&](int antenna, const Eigen::Vector3d& u) { return map.at(antenna, u); };
    const double clean = error({}, [](int, const Eigen::Vector3d&) { return 0.0; });
    EXPECT_GT(error({}, same), 3.0);
    EXPECT_LT(error(map, same), 1.1 * clean) << clean;
}

TEST(AntennaPhaseMapTest, CoverageHasTheCellsOfTheSignals) {
    EXPECT_EQ(AntennaCoverage::cell({0.0, 0.0, -0.1}), -1);
    EXPECT_EQ(AntennaCoverage::cell({1.0, 0.01, 0.01}), 0);           // ahead, a little to the left
    EXPECT_EQ(AntennaCoverage::cell({1.0, -0.01, 0.01}), 23);         // a little to the right
    EXPECT_EQ(AntennaCoverage::cell({1.0, 0.01, 1.01}), 24 + 22 + 19);  // above 45 degrees
    EXPECT_GE(AntennaCoverage::cell({0.0, 0.0, 1.0}), 24 + 22 + 19 + 15 + 9);
    EXPECT_LT(AntennaCoverage::cell({0.0, 0.0, 1.0}), 92);

    std::mt19937 rng(3);
    auto epoch = makeEpoch(Eigen::Quaterniond::Identity(), rng, [](int, const Eigen::Vector3d&) { return 0.0; });
    epoch.carrier_m(1, 0) = std::nan("");
    AntennaCoverage coverage(4);
    const Eigen::Quaterniond q = pose(5);
    coverage.add(epoch, q);
    const int cell = AntennaCoverage::cell(q.conjugate() * epoch.direction.col(0));
    ASSERT_GE(cell, 0);
    EXPECT_TRUE(coverage.seen()[0][static_cast<std::size_t>(cell)]);
    const auto count = [&](std::size_t a) { return std::count(coverage.seen()[a].begin(), coverage.seen()[a].end(), true); };
    EXPECT_LE(count(1), count(0));
    EXPECT_LE(count(0), epoch.direction.cols());
}

TEST(AntennaPhaseMapTest, NoiseAloneMakesNoMapThatHurts) {
    const Pattern none = [](int, const Eigen::Vector3d&) { return 0.0; };
    std::mt19937 rng(2);
    AntennaPhaseCalibrator calibrator(square());
    EXPECT_EQ(calibrator.solve().degree, 0);
    for (int k = 0; k < 300; ++k) {
        calibrator.add(makeEpoch(pose(k), rng, none), pose(k), 0.005);
    }
    EXPECT_LT(error(calibrator.solve(), none), 1.1 * error({}, none));
}

}  // namespace
