#include <gtest/gtest.h>

#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/fusion/attitude.hpp>
#include <libgnss++/fusion/multi_antenna_attitude.hpp>
#include <libgnss++/fusion/multi_antenna_inertial.hpp>
#include <libgnss++/fusion/multi_antenna_predictor.hpp>
#include <libgnss++/fusion/velocity_alignment.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/signal/signal_simulator.hpp>
#include <libgnss++/signal/software_receiver.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

using namespace libgnss;
using namespace libgnss::attitude;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kStartTow = 187199.5;

Eigen::Matrix3Xd square() {
    Eigen::Matrix3Xd body(3, 4);
    body << 0.2, 0.2, -0.2, -0.2, 0.2, -0.2, -0.2, 0.2, 0.0, 0.0, 0.0, 0.0;
    return body;
}

NavigationData loadNav() {
    NavigationData nav;
    io::RINEXReader reader;
    EXPECT_TRUE(reader.open(std::string(GNSSPP_SOURCE_DIR) + "/tests/fixtures/signal_sim/base.nav"));
    EXPECT_TRUE(reader.readNavigationData(nav));
    return nav;
}

/// An epoch made from an attitude: integers, a clock per antenna, noise.
MultiAntennaEpoch makeEpoch(const Eigen::Quaterniond& q, const Eigen::Matrix3Xd& body, int satellites,
                            std::mt19937& rng, double noise_m = 0.002) {
    const double az[] = {10, 80, 130, 200, 250, 310, 340, 60, 170};
    const double el[] = {75, 40, 55, 35, 50, 30, 45, 22, 18};
    std::normal_distribution<double> gauss(0.0, 1.0);
    std::uniform_int_distribution<int> integer(-50, 50);
    MultiAntennaEpoch e;
    e.wavelength_m = 0.19029367;
    e.direction.resize(3, satellites);
    e.carrier_m.resize(body.cols(), satellites);
    e.range_rate_mps = Eigen::MatrixXd::Zero(body.cols(), satellites);
    e.sigma_m = Eigen::MatrixXd::Constant(body.cols(), satellites, 0.004);
    for (int j = 0; j < satellites; ++j) {
        e.satellites.emplace_back(GNSSSystem::GPS, static_cast<uint8_t>(j + 1));
        e.direction.col(j) << std::sin(az[j] * kDeg) * std::cos(el[j] * kDeg),
            std::cos(az[j] * kDeg) * std::cos(el[j] * kDeg), std::sin(el[j] * kDeg);
    }
    for (int i = 0; i < body.cols(); ++i) {
        const double clock = 30.0 * gauss(rng);
        for (int j = 0; j < satellites; ++j) {
            e.carrier_m(i, j) = clock + 7.0 * j - e.direction.col(j).dot(q * body.col(i)) +
                                e.wavelength_m * integer(rng) + noise_m * gauss(rng);
        }
    }
    return e;
}

Eigen::Quaterniond pose(double yaw_deg, double tilt_deg, double towards_deg) {
    const Eigen::Vector3d axis(std::cos(towards_deg * kDeg), std::sin(towards_deg * kDeg), 0.0);
    return smallAngleQuaternion(tilt_deg * kDeg * axis) *
           smallAngleQuaternion(Eigen::Vector3d(0.0, 0.0, yaw_deg * kDeg));
}

TEST(MultiAntennaAttitudeTest, OneEpochGivesTheAttitudeWithoutAPrior) {
    std::mt19937 rng(1);
    for (int k = 0; k < 12; ++k) {
        const Eigen::Quaterniond truth = pose(30.0 * k, 4.0 * k, 77.0 * k);
        const auto fix = solveMultiAntennaAttitude(makeEpoch(truth, square(), 8, rng), square(), {}, {});
        EXPECT_TRUE(fix.fixed) << k;
        EXPECT_LT(fix.q.angularDistance(truth) / kDeg, 1.5) << k;
        EXPECT_GT(fix.margin, 25.0);
        const auto pairs = solveBaselineWiseAttitude(makeEpoch(truth, square(), 8, rng), square(), {});
        EXPECT_TRUE(pairs.fixed) << k;
        EXPECT_LT(pairs.q.angularDistance(truth) / kDeg, 1.5) << k;
    }
}

TEST(MultiAntennaAttitudeTest, ReceiversMayCountCyclesFromAnywhere) {
    // Whole cycles between the antennas beyond what 32 bits hold, on a platform of 1.4 m.
    std::mt19937 rng(7);
    const Eigen::Matrix3Xd body = 2.5 * square();
    const Eigen::Quaterniond truth = pose(140.0, 12.0, 60.0);
    auto epoch = makeEpoch(truth, body, 8, rng);
    const auto near = solveMultiAntennaAttitude(epoch, body, {}, {});
    EXPECT_TRUE(near.fixed);
    EXPECT_LT(near.q.angularDistance(truth) / kDeg, 0.6);
    std::uniform_int_distribution<std::int64_t> integer(-5000000000LL, 5000000000LL);
    for (int i = 0; i < body.cols(); ++i) {
        for (Eigen::Index j = 0; j < epoch.carrier_m.cols(); ++j) {
            epoch.carrier_m(i, j) += epoch.wavelength_m * static_cast<double>(integer(rng));
        }
    }
    const auto far = solveMultiAntennaAttitude(epoch, body, {}, {});
    EXPECT_TRUE(far.fixed);
    EXPECT_LT(far.q.angularDistance(near.q) / kDeg, 0.001);
    EXPECT_NEAR(far.margin, near.margin, 0.01);
}

TEST(MultiAntennaAttitudeTest, LargePlatformsAreSearchedInFull) {
    // Large enough for the search to leave out what cannot fit: the truth must stay in at any attitude, and with
    // measurements that fit nothing nothing is found.
    std::mt19937 rng(11);
    const Eigen::Matrix3Xd body = 5.0 * square();
    for (int k = 0; k < 10; ++k) {
        const Eigen::Quaterniond truth = pose(36.0 * k + 3.0, 6.0 * k, 50.0 * k);
        const auto epoch = makeEpoch(truth, body, 9, rng, 0.004);
        const auto fix = solveMultiAntennaAttitude(epoch, body, {}, {});
        EXPECT_TRUE(fix.fixed) << k;
        EXPECT_LT(fix.q.angularDistance(truth) / kDeg, 0.6) << k;
        // From a prediction the same integers are found without that search.
        AttitudePrior prior;
        prior.q = truth;
        prior.covariance = std::pow(2.0 * kDeg, 2) * Eigen::Matrix3d::Identity();
        const auto near = solveMultiAntennaAttitude(epoch, body, prior, {});
        EXPECT_TRUE(near.fixed) << k;
        EXPECT_NEAR(near.chi2, fix.chi2, 1e-3) << k;
    }
    Eigen::Matrix3Xd wrong = body;
    wrong.col(0).swap(wrong.col(1));
    EXPECT_FALSE(solveMultiAntennaAttitude(makeEpoch(pose(20.0, 5.0, 0.0), body, 9, rng), wrong, {}, {}).fixed);
}

TEST(MultiAntennaAttitudeTest, ABadSatelliteIsDroppedAndGapsAreAllowed) {
    std::mt19937 rng(2);
    const Eigen::Quaterniond truth = pose(200.0, 15.0, 40.0);
    auto epoch = makeEpoch(truth, square(), 8, rng);
    epoch.carrier_m(1, 3) += 0.07;  // a reflection
    epoch.carrier_m(2, 5) = std::nan("");
    const auto fix = solveMultiAntennaAttitude(epoch, square(), {}, {});
    EXPECT_TRUE(fix.fixed);
    EXPECT_EQ(fix.satellites, 7);
    EXPECT_LT(fix.q.angularDistance(truth) / kDeg, 1.5);
}

TEST(MultiAntennaAttitudeTest, AntennasOnALineAreRefusedWithoutAPrediction) {
    std::mt19937 rng(5);
    const Eigen::Quaterniond truth = pose(100.0, 10.0, 30.0);
    auto epoch = makeEpoch(truth, square(), 8, rng);
    epoch.carrier_m.row(3).setConstant(std::nan(""));
    EXPECT_TRUE(solveMultiAntennaAttitude(epoch, square(), {}, {}).fixed);
    epoch.carrier_m.row(2).setConstant(std::nan(""));  // two left: the turn about the line is unknown
    EXPECT_FALSE(solveMultiAntennaAttitude(epoch, square(), {}, {}).fixed);
    AttitudePrior prior;
    prior.q = truth;
    prior.covariance = 0.0009 * Eigen::Matrix3d::Identity();
    EXPECT_TRUE(solveMultiAntennaAttitude(epoch, square(), prior, {}).fixed);
}

TEST(MultiAntennaAttitudeTest, TooFewSatellitesAreRefusedWithoutAndUsedWithAPrediction) {
    std::mt19937 rng(3);
    const Eigen::Quaterniond truth = pose(100.0, 10.0, 0.0);
    const auto epoch = makeEpoch(truth, square(), 3, rng);
    EXPECT_FALSE(solveMultiAntennaAttitude(epoch, square(), {}, {}).fixed);
    AttitudePrior prior;
    prior.q = truth * smallAngleQuaternion(Eigen::Vector3d(0.02, -0.02, 0.03));
    prior.covariance = 0.0009 * Eigen::Matrix3d::Identity();
    MultiAntennaConfig config;
    config.min_dof = 1;
    const auto fix = solveMultiAntennaAttitude(epoch, square(), prior, config);
    EXPECT_TRUE(fix.fixed);
    EXPECT_LT(fix.q.angularDistance(truth), prior.q->angularDistance(truth));
}

TEST(MultiAntennaAttitudeTest, ReportedInformationMatchesTheScatter) {
    std::mt19937 rng(4);
    const Eigen::Quaterniond truth = pose(45.0, 5.0, 10.0);
    double sum = 0.0;
    const int runs = 150;
    AttitudePrior prior;
    prior.q = truth;
    prior.covariance = 0.01 * Eigen::Matrix3d::Identity();
    for (int k = 0; k < runs; ++k) {
        const auto fix = solveMultiAntennaAttitude(makeEpoch(truth, square(), 8, rng, 0.004), square(), prior, {});
        ASSERT_TRUE(fix.fixed);
        const Eigen::Matrix3d h = fix.information + prior.covariance.inverse();
        const Eigen::Vector3d d = quaternionToRotationVector(truth.conjugate() * fix.q);
        sum += d.dot(h * d);
    }
    EXPECT_NEAR(sum / runs, 3.0, 0.7);
}

/// Four simulated receivers on a vehicle that tilts and turns.
struct Flight {
    NavigationData nav = loadNav();
    GNSSTime start{2324, kStartTow};
    Vector3d origin = geodetic2ecef(35.6812 * kDeg, 139.7671 * kDeg, 60.0);
    double lat = 0.0, lon = 0.0, height = 0.0;

    Flight() { ecef2geodetic(origin, lat, lon, height); }
    static Eigen::Quaterniond attitude(double t) {
        return pose(100.0 + 20.0 * t, 20.0 * std::sin(1.5 * t), 30.0 * t);
    }
    signal::SignalSimulatorConfig config(int antenna) const {
        signal::SignalSimulatorConfig c;
        c.start = start;
        c.receiver_ecef = origin;
        const Eigen::Vector3d place = square().col(antenna);
        c.receiver_motion = [this, place](double t) {
            const Vector3d enu = attitude(t) * place + Vector3d(3.0 * t, 1.0 * t, 0.0);
            return Vector3d(origin + enu2ecef(enu, lat, lon));
        };
        c.antenna_boresight = [this](double t) {
            return enu2ecef(attitude(t) * Vector3d::UnitZ(), lat, lon);
        };
        c.noise_seed = static_cast<uint32_t>(antenna + 1);
        return c;
    }
};

ObservationData toObservations(const Flight& flight, const signal::SignalSimulator& sim, double t, int salt) {
    ObservationData out(flight.start + t);
    for (const auto& m : sim.measure(t)) {
        Observation obs(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(m.prn)), SignalType::GPS_L1CA);
        obs.pseudorange = m.pseudorange_m;
        obs.has_pseudorange = true;
        obs.carrier_phase = m.carrier_cycles + 13 * salt * m.prn;
        obs.has_carrier_phase = true;
        obs.doppler = m.doppler_hz;
        obs.has_doppler = true;
        obs.snr = m.cn0_dbhz;
        obs.valid = true;
        out.addObservation(obs);
    }
    return out;
}

TEST(MultiAntennaAttitudeTest, SimulatedReceiversGiveAttitudeAndVelocity) {
    const Flight flight;
    std::vector<signal::SignalSimulator> sims;
    for (int a = 0; a < 4; ++a) {
        sims.emplace_back(flight.config(a), flight.nav);
    }
    for (const double t : {0.5, 1.7, 3.1}) {
        std::vector<ObservationData> antennas;
        for (int a = 0; a < 4; ++a) {
            antennas.push_back(toObservations(flight, sims[static_cast<std::size_t>(a)], t, a));
        }
        Vector3d position;
        ASSERT_TRUE(approximatePosition(antennas[0], flight.nav, &position));
        EXPECT_LT((position - flight.origin).norm(), 100.0);
        const auto epoch = prepareMultiAntennaEpoch(antennas, flight.nav, position, {});
        const auto fix = solveMultiAntennaAttitude(epoch, square(), {}, {});
        ASSERT_TRUE(fix.fixed) << t;
        EXPECT_LT(fix.q.angularDistance(Flight::attitude(t)) / kDeg, 0.02) << t;
        const Eigen::Vector3d rate = quaternionToRotationVector(Flight::attitude(t - 5e-4).conjugate() *
                                                                Flight::attitude(t + 5e-4)) / 1e-3;
        Eigen::Vector3d velocity;
        Eigen::Matrix3d covariance;
        ASSERT_TRUE(solveMultiAntennaVelocity(epoch, square(), fix.q, rate, 0.1, &velocity, &covariance));
        EXPECT_LT((velocity - Eigen::Vector3d(3.0, 1.0, 0.0)).norm(), 0.02) << t;
    }
}

TEST(MultiAntennaAttitudeTest, FilterFollowsWithoutARestart) {
    const Flight flight;
    std::vector<signal::SignalSimulator> sims;
    for (int a = 0; a < 4; ++a) {
        sims.emplace_back(flight.config(a), flight.nav);
    }
    MultiAntennaInertialConfig config;
    config.rest_s = 0.1;
    MultiAntennaInertial filter(square(), {}, config);
    std::mt19937 rng(5);
    std::normal_distribution<double> gauss(0.0, 1.0);
    // At rest in the attitude of t = 0, then the flight; constant velocity.
    const auto when = [](double t) { return std::max(0.0, t - 0.3); };
    double worst = 0.0;
    for (int k = 0; k <= 860; ++k) {
        const double t = 0.005 * k;
        const Eigen::Quaterniond q = Flight::attitude(when(t));
        ImuSample s;
        s.time = flight.start + t;
        const Eigen::Vector3d noise(gauss(rng), gauss(rng), gauss(rng));
        s.gyro_raw_radps = quaternionToRotationVector(Flight::attitude(when(t - 5e-4)).conjugate() *
                                                      Flight::attitude(when(t + 5e-4))) / 1e-3 +
                           Eigen::Vector3d(0.01, -0.02, 0.005) + 0.002 * noise;
        s.accel_raw = q.conjugate() * Eigen::Vector3d(0.0, 0.0, 9.80665);
        filter.processImu(s);
        if (k % 20 != 0 || t < 0.3) {
            continue;
        }
        std::vector<ObservationData> antennas;
        for (int a = 0; a < 4; ++a) {
            antennas.push_back(toObservations(flight, sims[static_cast<std::size_t>(a)], when(t), a));
            antennas.back().time = flight.start + when(t);
        }
        Vector3d position;
        ASSERT_TRUE(approximatePosition(antennas[0], flight.nav, &position));
        auto epoch = prepareMultiAntennaEpoch(antennas, flight.nav, position, {});
        epoch.time = flight.start + t;
        const auto fix = filter.processEpoch(epoch);
        EXPECT_TRUE(fix.fixed) << t;
        ASSERT_TRUE(filter.initialized());
        worst = std::max(worst, filter.attitude().angularDistance(q) / kDeg);
    }
    EXPECT_LT(worst, 1.0);
    EXPECT_EQ(filter.restarts(), 0);
    EXPECT_NEAR(filter.gyroBias().x(), 0.01, 0.004);
}

/// Turning at 0.5 rad/s after a rest of 3 s, not moving, IMU at 100 Hz.
Eigen::Quaterniond turning(double t) { return pose(30.0 + std::max(t - 3.0, 0.0) * 0.5 / kDeg, 0.0, 0.0); }

ImuSample turningImu(double t) {
    ImuSample sample;
    sample.time = GNSSTime(2300, 1000.0 + t);
    sample.accel_raw = Eigen::Vector3d(0.0, 0.0, 9.80665);
    sample.gyro_raw_radps = Eigen::Vector3d(0.0, 0.0, t > 3.0 ? 0.5 : 0.0);
    return sample;
}

MultiAntennaEpoch turningEpoch(double t, std::mt19937& rng) {
    auto epoch = makeEpoch(turning(t), square(), 8, rng);
    epoch.time = GNSSTime(2300, 1000.0 + t);
    return epoch;
}

TEST(MultiAntennaPredictorTest, LateEpochsGiveWhatTheyGiveInTime) {
    std::mt19937 rng(11);
    MultiAntennaInertial in_time(square(), {}, {});
    MultiAntennaPredictor predictor(square(), {}, {});
    std::vector<MultiAntennaEpoch> on_the_way;
    for (int k = 0; k <= 800; ++k) {
        const double t = 0.01 * k;
        in_time.processImu(turningImu(t));
        EXPECT_TRUE(predictor.addImu(turningImu(t)));
        if (k % 20 == 0) {
            on_the_way.push_back(turningEpoch(t, rng));
            in_time.processEpoch(on_the_way.back());
        }
        if (k >= 30 && (k - 30) % 20 == 0) {  // 0.3 s later
            const auto epoch = on_the_way[static_cast<std::size_t>((k - 30) / 20)];
            EXPECT_TRUE(predictor.covers(epoch.time));
            EXPECT_TRUE(predictor.processEpoch(epoch));
            EXPECT_FALSE(predictor.processEpoch(epoch));  // twice
        }
        if (t > 4.0) {
            ASSERT_TRUE(predictor.valid());
            EXPECT_LT(predictor.atImu().attitude().angularDistance(turning(t)) / kDeg, 1.5) << t;
        }
    }
    for (const auto& epoch : on_the_way) {
        predictor.processEpoch(epoch);
    }
    EXPECT_EQ(predictor.atEpoch().attitude().coeffs(), in_time.attitude().coeffs());
    EXPECT_FALSE(predictor.addImu(turningImu(7.99)));
    EXPECT_EQ(predictor.dropped(), 1u);
}

TEST(MultiAntennaAttitudeTest, ReflectionsAreLeftOutWhenAsked) {
    // From 5 s on three of eight satellites come off a wall: another Doppler, another phase at every antenna.
    MultiAntennaInertialConfig config;
    config.drop_reflections = true;
    MultiAntennaInertial filter(square(), {}, config);
    std::mt19937 rng(9);
    std::normal_distribution<double> gauss(0.0, 1.0);
    Eigen::MatrixXd phase(4, 3);
    double worst = 0.0;
    int used = 0;
    int left_out = 0;
    for (int k = 0; k <= 1200; ++k) {
        const double t = 0.01 * k;
        filter.processImu(turningImu(t));
        if (k % 10 != 0) {
            continue;
        }
        auto epoch = turningEpoch(t, rng);
        if (t > 5.0) {
            for (int j = 0; j < 3; ++j) {
                for (int i = 0; i < 4; ++i) {
                    phase(i, j) = k % 100 == 0 || t < 5.2 ? 0.04 * gauss(rng) : phase(i, j);
                    epoch.carrier_m(i, j) += phase(i, j);
                    epoch.range_rate_mps(i, j) += 3.0 + j;
                }
            }
        }
        const auto fix = filter.processEpoch(epoch);
        if (t > 5.0) {
            ASSERT_TRUE(filter.initialized());
            worst = std::max(worst, filter.attitude().angularDistance(turning(t)) / kDeg);
            used += fix.fixed ? 1 : 0;
            left_out += filter.leftOut().size() == 3 ? 1 : 0;
        }
    }
    EXPECT_LT(worst, 1.0);
    EXPECT_GT(used, 60);
    EXPECT_GT(left_out, 60);
    EXPECT_LT(filter.velocity().norm(), 0.2);
}

TEST(MultiAntennaAttitudeTest, AnImuThatContradictsTheAntennasCountsForLess) {
    // From 5 s on the gyroscope tells of slow turns that are not there, as from vibration that its samples are too few for.
    double misfit = 0.0;
    const auto farthest = [&misfit](bool check, double wrong_dps, int* doubted) {
        MultiAntennaInertialConfig config;
        config.check_imu = check;
        MultiAntennaInertial filter(square(), {}, config);
        std::mt19937 rng(5);
        double worst = 0.0;
        for (int k = 0; k <= 2500; ++k) {
            const double t = 0.01 * k;
            auto sample = turningImu(t);
            if (t > 5.0) {
                sample.gyro_raw_radps.x() += wrong_dps * kDeg * std::sin(1.5 * (t - 5.0));
            }
            filter.processImu(sample);
            if (k % 10 == 0) {
                filter.processEpoch(turningEpoch(t, rng));
                worst = t > 5.0 ? std::max(worst, filter.attitude().angularDistance(turning(t)) / kDeg) : 0.0;
            }
        }
        *doubted = filter.doubted();
        misfit = filter.imuMisfit();
        return worst;
    };
    int doubted = 0;
    const double believed = farthest(false, 8.0, &doubted);
    EXPECT_EQ(doubted, 0);
    EXPECT_GT(misfit, MultiAntennaInertial::kMisfitS);  // it is told of, believed or not
    const double checked = farthest(true, 8.0, &doubted);
    EXPECT_GT(doubted, 100);
    EXPECT_GT(believed, 8.0);
    EXPECT_LT(checked, 0.3 * believed);  // it takes a moment to show
    // Nothing changes while they agree.
    const double calm = farthest(true, 0.0, &doubted);
    EXPECT_EQ(doubted, 0);
    int none = 0;
    EXPECT_EQ(calm, farthest(false, 0.0, &none));
    EXPECT_EQ(misfit, 0.0);
}

TEST(MultiAntennaAttitudeTest, VibrationBetweenSamplesAndEpochsAveragesOut) {
    // 80 Hz, which 200 samples a second do see. They come 1 ms after the epochs, as those of an IMU that runs on its own.
    const auto sampleAt = [](int k) {
        const double t = 0.005 * k + 0.001;
        auto sample = turningImu(t);
        sample.accel_raw.x() += t > 3.0 ? 20.0 * std::sin(2.0 * M_PI * 80.0 * t + 1.0) : 0.0;
        return sample;
    };
    const auto worst = [&](bool reach, MultiAntennaPredictor* predictor) {
        MultiAntennaInertial filter(square(), {}, {});
        std::mt19937 rng(12);
        double largest = 0.0;
        for (int k = 0; k <= 4000; ++k) {
            if (k % 20 == 0) {
                const double t = 0.005 * k;
                const auto epoch = turningEpoch(t, rng);
                const auto next = sampleAt(k);
                if (reach) {
                    filter.reach(epoch.time, next);
                }
                filter.processEpoch(epoch);
                if (predictor) {
                    // Live the next sample is here already, from a file it is only known.
                    const bool live = k % 40 == 0;
                    if (live) {
                        predictor->addImu(next);
                    }
                    predictor->processEpoch(epoch, live ? nullptr : &next);
                }
                largest = t > 5.0 ? std::max(largest, filter.attitude().angularDistance(turning(t)) / kDeg) : 0.0;
            }
            filter.processImu(sampleAt(k));
            if (predictor) {
                predictor->addImu(sampleAt(k));
            }
        }
        if (predictor) {
            EXPECT_EQ(predictor->atImu().attitude().coeffs(), filter.attitude().coeffs());
        }
        return largest;
    };
    MultiAntennaPredictor predictor(square(), {}, {});
    const double with = worst(true, &predictor);
    const double without = worst(false, nullptr);
    EXPECT_GT(without, 2.0);
    EXPECT_LT(with, 1.0);
}

TEST(MultiAntennaAttitudeTest, AGyroscopeThatShiftsIsMeasuredAgain) {
    // Long after its bias was settled it changes for good.
    const Eigen::Vector3d shift = Eigen::Vector3d(3.0, -2.0, 1.0) * kDeg;
    const auto run = [&shift](bool check) {
        MultiAntennaInertialConfig config;
        config.check_imu = check;
        MultiAntennaInertial filter(square(), {}, config);
        std::mt19937 rng(6);
        for (int k = 0; k <= 4500; ++k) {
            const double t = 0.01 * k;
            auto sample = turningImu(t);
            if (t > 20.0) {
                sample.gyro_raw_radps += shift;
            }
            filter.processImu(sample);
            if (k % 10 == 0) {
                filter.processEpoch(turningEpoch(t, rng));
            }
        }
        return filter;
    };
    EXPECT_LT((run(true).gyroBias() - shift).norm(), 0.3 * kDeg);
    const int doubted = run(true).doubted();
    EXPECT_GT(doubted, 0);
    EXPECT_LT(doubted, 150);  // and believed again
}

TEST(MultiAntennaAttitudeTest, WhileEverySatelliteIsReflectedTheInertialAttitudeIsKept) {
    // From 6 to 11 s the phases are those of other attitudes, none of which lasts.
    MultiAntennaInertialConfig config;
    config.drop_reflections = true;
    MultiAntennaInertial filter(square(), {}, config);
    std::mt19937 rng(10);
    double worst = 0.0;
    double before = 0.0;
    double meanwhile = 0.0;
    double after = 0.0;
    for (int k = 0; k <= 1400; ++k) {
        const double t = 0.01 * k;
        filter.processImu(turningImu(t));
        if (k % 10 != 0) {
            continue;
        }
        auto epoch = turningEpoch(t, rng);
        if (t > 6.0 && t < 11.0) {
            const auto away = makeEpoch(pose(77.0 * k, 9.0, 40.0 * k), square(), 8, rng);
            epoch.carrier_m = away.carrier_m;
            for (Eigen::Index j = 0; j < 8; ++j) {
                epoch.range_rate_mps.col(j).setConstant(j % 2 == 0 ? 2.0 + j : -3.0 - j);
            }
        }
        filter.processEpoch(epoch);
        if (t > 5.0) {
            ASSERT_TRUE(filter.initialized());
            worst = std::max(worst, filter.attitude().angularDistance(turning(t)) / kDeg);
            const double sigma = std::sqrt(filter.attitudeCovariance().trace()) / kDeg;
            before = k == 590 ? sigma : before;
            meanwhile = k == 1090 ? sigma : meanwhile;
            after = sigma;
        }
    }
    EXPECT_LT(worst, 1.5);
    EXPECT_EQ(filter.restarts(), 0);
    EXPECT_GT(meanwhile, before + 3.0);  // it says that something is wrong
    EXPECT_LT(after, 0.7 * meanwhile);   // fades over seconds
}

TEST(MultiAntennaAttitudeTest, WithoutReflectionsTwoAntennasStartToo) {
    MultiAntennaInertialConfig config;
    config.drop_reflections = true;
    const Eigen::Matrix3Xd two = square().leftCols(2);
    MultiAntennaInertial filter(two, {}, config);
    std::mt19937 rng(12);
    double margin = 0.0;
    for (int k = 0; k <= 600; ++k) {
        const double t = 0.01 * k;
        filter.processImu(turningImu(t));
        if (k % 10 == 0) {
            auto epoch = makeEpoch(turning(t), two, 5, rng);
            epoch.time = GNSSTime(2300, 1000.0 + t);
            const bool before = filter.initialized();
            const auto fix = filter.processEpoch(epoch);
            margin = !before && filter.initialized() ? fix.margin : margin;
        }
    }
    ASSERT_TRUE(filter.initialized());
    EXPECT_LT(margin, 150.0);  // more would be asked of three
    EXPECT_LT(filter.attitude().angularDistance(turning(6.0)) / kDeg, 3.0);
}

TEST(MultiAntennaAttitudeTest, ARestCutShortCountsOnlyUntilTheVehicleMoves) {
    // The vehicle turns from 1 s on, in the middle of the 2 s of rest.
    MultiAntennaInertialConfig config;
    config.drop_reflections = true;
    MultiAntennaInertial filter(square(), {}, config);
    std::mt19937 rng(11);
    const Eigen::Vector3d bias(0.01, -0.005, 0.008);
    double worst = 0.0;
    for (int k = 0; k <= 800; ++k) {
        const double t = 0.01 * k;
        auto sample = turningImu(t + 2.0);
        sample.gyro_raw_radps += bias;
        sample.time = GNSSTime(2300, 1000.0 + t);
        filter.processImu(sample);
        if (k == 200) {
            EXPECT_LT((filter.gyroBias() - bias).norm(), 0.003);
        }
        if (k % 10 != 0) {
            continue;
        }
        auto epoch = turningEpoch(t + 2.0, rng);
        epoch.time = GNSSTime(2300, 1000.0 + t);
        filter.processEpoch(epoch);
        if (t > 4.0) {
            ASSERT_TRUE(filter.initialized());
            worst = std::max(worst, filter.attitude().angularDistance(turning(t + 2.0)) / kDeg);
        }
    }
    EXPECT_LT(worst, 1.0);
}

TEST(MultiAntennaPredictorTest, AfterAGapInTheImuTheAttitudeIsFoundAgain) {
    std::mt19937 rng(12);
    MultiAntennaPredictor predictor(square(), {}, {});
    bool lost = false;
    for (int k = 0; k <= 900; ++k) {
        const double t = 0.01 * k;
        const bool gap = t > 5.005 && t < 5.995;  // half a radian unseen
        if (!gap) {
            predictor.addImu(turningImu(t));
        }
        if (k == 600) {  // the first sample again, its epoch not yet
            lost = !predictor.valid();
        }
        const GNSSTime time(2300, 1000.0 + t);
        if (k % 20 == 0) {
            EXPECT_EQ(predictor.alive(time), !gap || t < 5.1) << t;
            if (predictor.alive(time)) {
                predictor.processEpoch(turningEpoch(t, rng));
            }
        }
        if (!gap && t > 6.0) {
            ASSERT_TRUE(predictor.valid()) << t;  // three antennas or more give it at once
            EXPECT_LT(predictor.atImu().attitude().angularDistance(turning(t)) / kDeg, 4.0) << t;
        }
    }
    EXPECT_TRUE(lost);
    EXPECT_TRUE(predictor.valid());
    EXPECT_LT(predictor.atImu().attitude().angularDistance(turning(9.0)) / kDeg, 1.5);
}

TEST(MultiAntennaPredictorTest, AfterALongGapThreeAntennasGiveTheAttitudeAtOnce) {
    std::mt19937 rng(14);
    MultiAntennaPredictor predictor(square(), {}, {});
    int rows = 0;
    for (int k = 0; k <= 1200; ++k) {
        const double t = 0.01 * k;
        const bool gap = t > 5.005 && t < 9.995;  // 2.5 rad unseen, farther than the filter searches
        if (!gap) {
            predictor.addImu(turningImu(t));
        }
        if (k % 20 == 0 && predictor.alive(GNSSTime(2300, 1000.0 + t))) {
            predictor.processEpoch(turningEpoch(t, rng));
        }
        if (t > 10.005) {
            ASSERT_TRUE(predictor.valid()) << t;
            EXPECT_LT(predictor.atImu().attitude().angularDistance(turning(t)) / kDeg, 4.0) << t;
            ++rows;
        }
    }
    EXPECT_GT(rows, 190);
}

TEST(MultiAntennaPredictorTest, AfterALongGapTwoAntennasDoNotGuess) {
    // Nothing but the phases of one baseline: they cannot tell how far it has turned.
    const Eigen::Matrix3Xd pair = square().leftCols(2);
    MultiAntennaInertialConfig config;
    config.initial_yaw_rad = 0.0;
    std::mt19937 rng(15);
    MultiAntennaPredictor predictor(pair, {}, config);
    for (int k = 0; k <= 1200; ++k) {
        const double t = 0.01 * k;
        const bool gap = t > 5.005 && t < 9.995;
        if (!gap) {
            predictor.addImu(turningImu(t));
        }
        if (k % 20 == 0 && predictor.alive(GNSSTime(2300, 1000.0 + t))) {
            auto epoch = makeEpoch(turning(t), pair, 8, rng);
            epoch.time = GNSSTime(2300, 1000.0 + t);
            predictor.processEpoch(epoch);
        }
        if (t > 4.5 && t < 5.0) {
            ASSERT_TRUE(predictor.valid()) << t;
        }
        if (t > 10.0) {
            ASSERT_FALSE(predictor.valid()) << t;
        }
    }
}

/// A flight that turns and weaves; `sideways` scales its horizontal acceleration. Epochs at 10 Hz, IMU at 200 Hz.
/// Returns whether an attitude was found, with its error in units of its standard deviation.
bool alignInFlight(int seed, double sideways, VelocityAlignment::Result* found, double* error_rad, double* sigmas) {
    std::mt19937 rng(static_cast<unsigned>(seed));
    std::normal_distribution<double> gauss(0.0, 1.0);
    const Eigen::Vector3d gyro_bias(0.01, -0.02, 0.005);
    const Eigen::Vector3d accel_bias(0.1, 0.05, -0.1);
    const auto noise = [&]() { return Eigen::Vector3d(gauss(rng), gauss(rng), gauss(rng)); };
    const Eigen::Matrix3Xd body = Eigen::Vector3d(0.2, 0.2, 0.0);
    const auto attitude = [&](double t) {
        return pose(47.0 * seed + 40.0 * std::sin(t), 25.0 * std::sin(1.3 * t + seed), 60.0 * seed);
    };
    const auto acceleration = [&](double t) {
        return Eigen::Vector3d(3.0 * sideways * std::sin(1.5 * t), 3.0 * sideways * std::cos(1.1 * t), std::sin(2.0 * t));
    };
    // The accelerometer bias is known to 0.05 m/s^2, the gyro's to 0.001 rad/s.
    VelocityAlignment alignment(body, gyro_bias, 1e-6 * Eigen::Matrix3d::Identity(), accel_bias + 0.03 * noise(),
                                0.0025 * Eigen::Matrix3d::Identity(), 0.003, 0.03);
    Eigen::Vector3d velocity(4.0, -2.0, 0.5);
    const double dt = 0.005;
    for (int k = 0; k < 600; ++k) {
        const double t = dt * k;
        const Eigen::Vector3d rate =
            quaternionToRotationVector(attitude(t).conjugate() * attitude(t + dt)) / dt;
        const Eigen::Vector3d gyro = rate + gyro_bias + 0.003 / std::sqrt(dt) * noise();
        const Eigen::Vector3d force = attitude(t + 0.5 * dt).conjugate() *
                                          (acceleration(t + 0.5 * dt) + Eigen::Vector3d(0.0, 0.0, 9.80665)) +
                                      accel_bias + 0.03 / std::sqrt(dt) * noise();
        alignment.propagate(gyro, force, dt);
        velocity += dt * acceleration(t + 0.5 * dt);
        if ((k + 1) % 20 == 0) {
            const Eigen::Quaterniond q = attitude(t + dt);
            auto epoch = makeEpoch(q, body, 8, rng);
            const Eigen::Vector3d antenna = velocity + q * rate.cross(body.col(0));
            for (Eigen::Index j = 0; j < 8; ++j) {
                epoch.range_rate_mps(0, j) = 3.0 - epoch.direction.col(j).dot(antenna) +
                                             0.1 / std::sqrt(epoch.direction(2, j)) * gauss(rng);
            }
            alignment.add(epoch, gyro);
        }
    }
    if (!alignment.solve(0.1, 10.0, found)) {
        return false;
    }
    const Eigen::Vector3d error = quaternionToRotationVector(found->q.conjugate() * attitude(3.0));
    *error_rad = error.norm();
    *sigmas = std::sqrt(error.dot(found->covariance.topLeftCorner<3, 3>().inverse() * error));
    if (found->sigmaRad() < 0.05) {  // else the turning of the antenna about the vehicle is not known either
        const Eigen::Vector3d off = found->velocity - velocity;
        EXPECT_LT(std::sqrt(off.dot(found->covariance.block<3, 3>(3, 3).inverse() * off)), 4.0) << seed;
    }
    return true;
}

TEST(VelocityAlignmentTest, FindsAnyAttitudeAndKnowsHowWell) {
    double squares = 0.0;
    const int flights = 24;
    for (int seed = 1; seed <= flights; ++seed) {
        VelocityAlignment::Result found;
        double error = 0.0;
        double sigmas = 0.0;
        ASSERT_TRUE(alignInFlight(seed, 1.0, &found, &error, &sigmas)) << seed;
        EXPECT_LT(error / kDeg, 5.0) << seed;
        EXPECT_LT(found.sigmaRad(), 0.05) << seed;
        EXPECT_LT(found.chi2_per_dof, 2.0) << seed;
        squares += sigmas * sigmas / 3.0;
    }
    EXPECT_GT(squares / flights, 0.4);  // 1 if the covariance is right
    EXPECT_LT(squares / flights, 1.8);
}

TEST(VelocityAlignmentTest, WithoutSidewaysAccelerationItSaysThatItDoesNotKnow) {
    VelocityAlignment::Result found;
    double error = 0.0;
    double sigmas = 0.0;
    if (alignInFlight(3, 0.0, &found, &error, &sigmas)) {
        EXPECT_GT(found.sigmaRad(), 0.2);
    }
}

TEST(VelocityAlignmentTest, TooFewEpochsGiveNothing) {
    VelocityAlignment alignment(square(), Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                                Eigen::Matrix3d::Identity(), 0.003, 0.03);
    VelocityAlignment::Result found;
    EXPECT_FALSE(alignment.solve(0.1, 10.0, &found));
}

TEST(MultiAntennaPredictorTest, WithoutEpochsOnlyRecentSamplesAreKept) {
    std::mt19937 rng(13);
    MultiAntennaPredictor predictor(square(), {}, {});
    for (int k = 0; k <= 500; ++k) {
        predictor.addImu(turningImu(0.01 * k));
        predictor.trim(2.0);
    }
    EXPECT_FALSE(predictor.processEpoch(turningEpoch(2.5, rng)));
    EXPECT_TRUE(predictor.processEpoch(turningEpoch(4.0, rng)));
}

/// What a receiver writes that measures `late_s` after `t` and whose time tag is `ahead_s` ahead of GPS time.
ObservationData withClock(const Flight& flight, const signal::SignalSimulator& sim, double t, int salt, double late_s,
                          double ahead_s) {
    ObservationData out = toObservations(flight, sim, t + late_s, salt);
    out.time = out.time + ahead_s;
    for (auto& obs : out.observations) {
        obs.pseudorange += ahead_s * constants::SPEED_OF_LIGHT;
        obs.carrier_phase += ahead_s * constants::GPS_L1_FREQ;
    }
    return out;
}

TEST(MultiAntennaAttitudeTest, ReceiverClocksOffByMillisecondsDoNotMatter) {
    const Flight flight;
    // A fast vehicle: 1 ms is 3 cm.
    const auto fast = [&flight](int a) {
        auto config = flight.config(a);
        const auto slow = config.receiver_motion;
        const Vector3d north = enu2ecef(Vector3d(0.0, 30.0, 0.0), flight.lat, flight.lon);
        config.receiver_motion = [slow, north](double t) { return Vector3d(slow(t) + t * north); };
        return config;
    };
    const double late[] = {0.0, 0.5e-3, -0.5e-3, 0.3e-3};
    const double ahead[] = {0.0, 2.5e-3, -1.5e-3, 5.7e-3};
    std::vector<ObservationData> antennas;
    for (int a = 0; a < 4; ++a) {
        const signal::SignalSimulator sim(fast(a), flight.nav);
        antennas.push_back(withClock(flight, sim, 1.7, a, late[a], ahead[a]));
    }
    Vector3d position;
    ASSERT_TRUE(approximatePosition(antennas[1], flight.nav, &position));
    alignReceiverClocks(antennas, flight.nav, position);
    for (const auto& antenna : antennas) {
        EXPECT_FALSE(antenna.observations.empty());
        EXPECT_LT(std::abs(antenna.time - (flight.start + 1.7)), 1.01e-3);
    }
    const auto fix = solveMultiAntennaAttitude(prepareMultiAntennaEpoch(antennas, flight.nav, position, {}), square(), {}, {});
    ASSERT_TRUE(fix.fixed);
    EXPECT_LT(fix.q.angularDistance(Flight::attitude(1.7)) / kDeg, 0.05);
}

TEST(MultiAntennaAttitudeTest, AReceiverThatMeasuresAtAnotherTimeIsLeftOut) {
    const Flight flight;
    std::vector<ObservationData> antennas;
    for (int a = 0; a < 3; ++a) {
        const signal::SignalSimulator sim(flight.config(a), flight.nav);
        antennas.push_back(withClock(flight, sim, 1.0, a, a == 2 ? 5e-3 : 0.0, 0.0));
    }
    const ObservationData first = antennas[0];
    Vector3d position;
    ASSERT_TRUE(approximatePosition(antennas[0], flight.nav, &position));
    alignReceiverClocks(antennas, flight.nav, position);
    EXPECT_FALSE(antennas[1].observations.empty());
    EXPECT_TRUE(antennas[2].observations.empty());
    // A clock that is right stays as it is.
    EXPECT_EQ(antennas[0].time.tow, first.time.tow);
    EXPECT_EQ(antennas[0].observations[0].carrier_phase, first.observations[0].carrier_phase);
    antennas[1].observations[0].lli = 0x02U;  // half a wave open
    const auto epoch = prepareMultiAntennaEpoch(antennas, flight.nav, position, {});
    const auto column = std::find(epoch.satellites.begin(), epoch.satellites.end(), antennas[1].observations[0].satellite);
    ASSERT_NE(column, epoch.satellites.end());
    EXPECT_TRUE(std::isnan(epoch.carrier_m(1, column - epoch.satellites.begin())));
}

TEST(MultiAntennaSignalTest, ReceiverTracksAMovingAntennaToTheCarrierPhase) {
    const Flight flight;
    auto config = flight.config(1);
    config.duration_s = 2.0;
    config.prns = {5, 20};
    const signal::SignalSimulator truth(config, flight.nav);
    signal::SignalSimulator sim(config, flight.nav);
    signal::SoftwareReceiverConfig rx;
    rx.capture_start_tow = kStartTow;
    rx.gps_week = 2324;
    const signal::SoftwareReceiver receiver(rx);
    const auto channels = receiver.process(sim.generateAll());
    const auto epochs = receiver.observations(channels, 2.0);
    ASSERT_GT(epochs.size(), 8u);
    const double lambda = 0.19029367;
    double first = 0.0;
    int count = 0;
    for (const auto& epoch : epochs) {
        double value[2] = {0.0, 0.0};
        int found = 0;
        for (const auto& m : truth.measure(epoch.time - flight.start)) {
            const auto* obs = epoch.getObservation(SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(m.prn)),
                                                   SignalType::GPS_L1CA);
            if (obs != nullptr) {
                EXPECT_NEAR(obs->pseudorange, m.pseudorange_m, 20.0);
                value[m.prn == 5 ? 0 : 1] = obs->carrier_phase - m.carrier_cycles;
                ++found;
            }
        }
        if (found == 2) {
            const double between = value[0] - value[1];
            if (count++ == 0) {
                first = std::round(between);
            }
            EXPECT_LT(std::abs(between - first) * lambda, 0.012);
        }
    }
    EXPECT_GT(count, 8);
}

TEST(MultiAntennaSignalTest, ASatelliteBelowTheTiltedAntennaIsNotReceived) {
    const Flight flight;
    auto config = flight.config(0);
    const signal::SignalSimulator level(config, flight.nav);
    const std::size_t all = level.measure(0.0).size();
    // Point the antenna at the horizon: about half of the sky goes.
    config.antenna_boresight = [&flight](double) {
        return enu2ecef(Vector3d::UnitX(), flight.lat, flight.lon);
    };
    const signal::SignalSimulator tilted(config, flight.nav);
    EXPECT_LT(tilted.measure(0.0).size(), all);
    EXPECT_GT(tilted.measure(0.0).size(), 0u);
}

}  // namespace
