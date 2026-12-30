#include <gtest/gtest.h>

#include <libgnss++/fusion/multi_antenna_diagnosis.hpp>

#include <cmath>
#include <optional>
#include <random>
#include <vector>

using namespace libgnss;
using namespace libgnss::attitude;

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;
using Orders = std::vector<std::vector<std::size_t>>;

Eigen::Matrix3Xd places(const std::vector<Eigen::Vector3d>& columns) {
    Eigen::Matrix3Xd body(3, static_cast<Eigen::Index>(columns.size()));
    for (std::size_t i = 0; i < columns.size(); ++i) {
        body.col(static_cast<Eigen::Index>(i)) = columns[i];
    }
    return body;
}

Eigen::Matrix3Xd square() { return places({{0.2, 0.2, 0}, {0.2, -0.2, 0}, {-0.2, -0.2, 0}, {-0.2, 0.2, 0}}); }

/// What antennas really at `body` measure, at some heading and a small tilt or as asked.
MultiAntennaEpoch measure(const Eigen::Matrix3Xd& body, std::mt19937& rng, double noise_m = 0.002,
                          std::optional<double> level_heading_deg = {}) {
    const std::vector<double> az = {10, 80, 130, 200, 250, 310, 340, 60};
    const std::vector<double> el = {75, 40, 55, 35, 50, 30, 45, 22};
    std::normal_distribution<double> gauss(0.0, 1.0);
    std::uniform_int_distribution<int> integer(-50, 50);
    Eigen::Quaterniond q = Eigen::AngleAxisd(0.1 * gauss(rng), Eigen::Vector3d::UnitX()) *
                           Eigen::AngleAxisd(3.0 * gauss(rng), Eigen::Vector3d::UnitZ());
    if (level_heading_deg) {
        q = Eigen::AngleAxisd(-*level_heading_deg * kDeg, Eigen::Vector3d::UnitZ());
    }
    const auto m = static_cast<Eigen::Index>(az.size());
    MultiAntennaEpoch e;
    e.wavelength_m = 0.19029367;
    e.direction.resize(3, m);
    e.carrier_m.resize(body.cols(), m);
    e.range_rate_mps = Eigen::MatrixXd::Zero(body.cols(), m);
    e.sigma_m = Eigen::MatrixXd::Constant(body.cols(), m, 0.004);
    for (Eigen::Index j = 0; j < m; ++j) {
        const double a = az[static_cast<std::size_t>(j)] * kDeg;
        const double h = el[static_cast<std::size_t>(j)] * kDeg;
        e.satellites.emplace_back(GNSSSystem::GPS, static_cast<uint8_t>(j + 1));
        e.direction.col(j) << std::sin(a) * std::cos(h), std::cos(a) * std::cos(h), std::sin(h);
    }
    for (Eigen::Index i = 0; i < body.cols(); ++i) {
        const double clock = 30.0 * gauss(rng);
        for (Eigen::Index j = 0; j < m; ++j) {
            e.carrier_m(i, j) = clock + 7.0 * static_cast<double>(j) - e.direction.col(j).dot(q * body.col(i)) +
                                e.wavelength_m * integer(rng) + noise_m * gauss(rng);
        }
    }
    return e;
}

MultiAntennaDiagnosis::Result diagnose(const Eigen::Matrix3Xd& real, const Eigen::Matrix3Xd& given,
                                       double noise_m = 0.002, std::optional<double> heading = {}) {
    std::mt19937 rng(3);
    MultiAntennaDiagnosis diagnosis(given, {});
    for (std::size_t k = 0; k < MultiAntennaDiagnosis::kEnough; ++k) {
        EXPECT_TRUE(diagnosis.result().orders.empty()) << "too early";
        EXPECT_TRUE(diagnosis.add(measure(real, rng, noise_m, heading)));
    }
    return diagnosis.result();
}

}  // namespace

TEST(MultiAntennaDiagnosisTest, RightPlacesAreNotBlamed) {
    const auto result = diagnose(square(), square());
    EXPECT_TRUE(result.orders.empty());
    EXPECT_EQ(result.without, -1);
}

TEST(MultiAntennaDiagnosisTest, SwappedNeighboursOnASquareHaveOneAnswer) {
    Eigen::Matrix3Xd real = square();
    real.col(0).swap(real.col(1));
    const auto result = diagnose(real, square());
    EXPECT_EQ(result.orders, (Orders{{1, 0, 2, 3}}));
    EXPECT_EQ(result.without, -1);
}

TEST(MultiAntennaDiagnosisTest, OppositeCornersOfASquareHaveTwo) {
    // 1 and 3 swapped is 2 and 4 swapped with the square turned by 180 degrees.
    Eigen::Matrix3Xd real = square();
    real.col(0).swap(real.col(2));
    EXPECT_EQ(diagnose(real, square()).orders, (Orders{{0, 3, 2, 1}, {2, 1, 0, 3}}));
}

TEST(MultiAntennaDiagnosisTest, AWrongAttitudeThatFitsIsNotBelieved) {
    // At rest at these headings the swapped corners nearly always give an attitude, tilted by 13 to 60 degrees.
    Eigen::Matrix3Xd real = square();
    real.col(0).swap(real.col(2));
    std::mt19937 rng(5);
    for (const double heading : {0.0, 15.0, 105.0}) {
        int fixed = 0;
        for (int k = 0; k < 8; ++k) {
            fixed += solveMultiAntennaAttitude(measure(real, rng, 0.002, heading), square(), {}, {}).fixed ? 1 : 0;
        }
        EXPECT_GE(fixed, 6) << heading;
        EXPECT_EQ(diagnose(real, square(), 0.002, heading).orders, (Orders{{0, 3, 2, 1}, {2, 1, 0, 3}})) << heading;
        EXPECT_TRUE(diagnose(square(), square(), 0.002, heading).orders.empty()) << heading;
    }
}

TEST(MultiAntennaDiagnosisTest, AnyOrderIsFoundOnAnUnevenFrame) {
    const auto given = places({{0.45, 0, 0.02}, {0.1, -0.3, 0}, {-0.4, -0.1, 0}, {0, 0.25, 0.05}});
    const auto real = places({given.col(2), given.col(0), given.col(1), given.col(3)});
    const auto result = diagnose(real, given);
    EXPECT_EQ(result.orders, (Orders{{2, 0, 1, 3}}));
}

TEST(MultiAntennaDiagnosisTest, FiveAntennasWithTwoSwapped) {
    const auto given = places({{0, 0, 0}, {0.87, 0, 0}, {0.87, -0.32, 0}, {0, -0.32, 0}, {0.29, -0.16, 0.1}});
    const auto real = places({given.col(0), given.col(1), given.col(2), given.col(4), given.col(3)});
    EXPECT_EQ(diagnose(real, given).orders, (Orders{{0, 1, 2, 4, 3}}));
}

TEST(MultiAntennaDiagnosisTest, TheAntennaThatIsElsewhereIsNamed) {
    Eigen::Matrix3Xd real = square();
    real.col(2) += Eigen::Vector3d(-0.08, 0.05, 0.0);
    const auto result = diagnose(real, square());
    EXPECT_TRUE(result.orders.empty());
    EXPECT_EQ(result.without, 2);
}

TEST(MultiAntennaDiagnosisTest, NoiseBlamesNobody) {
    const auto result = diagnose(square(), square(), 0.05);
    EXPECT_TRUE(result.orders.empty());
    EXPECT_EQ(result.without, -1);
}

TEST(MultiAntennaDiagnosisTest, OncePutRightNobodyIsBlamed) {
    Eigen::Matrix3Xd wrong = square();
    wrong.col(0).swap(wrong.col(1));
    std::mt19937 rng(6);
    MultiAntennaDiagnosis diagnosis(square(), {});
    for (int k = 0; k < 12; ++k) {
        diagnosis.add(measure(wrong, rng, 0.002, 90.0));
    }
    EXPECT_FALSE(diagnosis.result().orders.empty());
    for (int k = 1; k <= 12; ++k) {
        diagnosis.add(measure(square(), rng, 0.002, 90.0));
        EXPECT_EQ(diagnosis.result().without, -1) << k;
        if (k >= 3) {
            EXPECT_TRUE(diagnosis.result().orders.empty()) << k;
        }
    }
    EXPECT_TRUE(diagnosis.settled());
}

TEST(MultiAntennaDiagnosisTest, TooFewSatellitesSayNothing) {
    std::mt19937 rng(4);
    MultiAntennaDiagnosis diagnosis(square(), {});
    auto epoch = measure(square(), rng);
    epoch.carrier_m.row(1).head(4).setConstant(std::nan(""));
    EXPECT_FALSE(diagnosis.add(epoch));
}
