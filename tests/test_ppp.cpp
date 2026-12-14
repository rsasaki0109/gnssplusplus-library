#include <gtest/gtest.h>

#include <libgnss++/algorithms/ppp.hpp>
#include <libgnss++/algorithms/madoca_core.hpp>
#include <libgnss++/algorithms/ppp_ar.hpp>
#include <libgnss++/algorithms/ppp_bias_identity.hpp>
#include <libgnss++/algorithms/ppp_env_overrides.hpp>
#include <libgnss++/algorithms/ppp_multifrequency.hpp>
#include <libgnss++/algorithms/ppp_utils.hpp>
#include <libgnss++/io/bds_ppp_b2b.hpp>
#include <libgnss++/io/galileo_has.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/models/troposphere.hpp>

#include "../src/algorithms/ppp_clas_epoch_internal.hpp"
#include "../src/algorithms/ppp_internal.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

using namespace libgnss;

namespace {

class ScopedEnvironmentVariable {
public:
    explicit ScopedEnvironmentVariable(const char* name) : name_(name) {
        if (const char* value = std::getenv(name_.c_str())) {
            had_original_ = true;
            original_ = value;
        }
    }

    ~ScopedEnvironmentVariable() {
        if (had_original_) {
            set(original_.c_str());
        } else {
            clear();
        }
    }

    void set(const char* value) const {
#ifdef _WIN32
        ASSERT_EQ(_putenv_s(name_.c_str(), value), 0);
#else
        ASSERT_EQ(setenv(name_.c_str(), value, 1), 0);
#endif
    }

    void clear() const {
#ifdef _WIN32
        ASSERT_EQ(_putenv_s(name_.c_str(), ""), 0);
#else
        ASSERT_EQ(unsetenv(name_.c_str()), 0);
#endif
    }

private:
    std::string name_;
    std::string original_;
    bool had_original_ = false;
};

TEST(PPPClasSeedFde, RetriesOnlyRejectedOrMaxdiffInconsistentSeeds) {
    EXPECT_FALSE(ppp_shared::shouldRetryClasSeedWithFde(
        false, true, true, 20.0, 10.0));
    EXPECT_TRUE(ppp_shared::shouldRetryClasSeedWithFde(
        true, true, false, 0.0, 10.0));
    EXPECT_FALSE(ppp_shared::shouldRetryClasSeedWithFde(
        true, false, true, 10.0, 10.0));
    EXPECT_TRUE(ppp_shared::shouldRetryClasSeedWithFde(
        true, false, true, 10.001, 10.0));
    EXPECT_FALSE(ppp_shared::shouldRetryClasSeedWithFde(
        true, false, false, 20.0, 10.0));
}

TEST(PPPClasSeedFde, RejectedOutputRequiresCausalContinuity) {
    EXPECT_TRUE(ppp_shared::clasRejectedSeedOutputIsContinuous(
        true, true, true, 80.0, 0.2, 100.0, 100.0, 120.0, 150.0));
    EXPECT_FALSE(ppp_shared::clasRejectedSeedOutputIsContinuous(
        true, true, true, 101.0, 0.2, 100.0, 100.0, 120.0, 150.0));
    EXPECT_TRUE(ppp_shared::clasRejectedSeedOutputIsContinuous(
        true, true, true, 150.0, 2.0, 100.0, 100.0, 120.0, 150.0));
    EXPECT_FALSE(ppp_shared::clasRejectedSeedOutputIsContinuous(
        true, false, true, 1.0, 0.2, 100.0, 100.0, 1.0, 150.0));
    EXPECT_FALSE(ppp_shared::clasRejectedSeedOutputIsContinuous(
        true, true, false, 1.0, 0.2, 100.0, 100.0, 1.0, 150.0));
    EXPECT_FALSE(ppp_shared::clasRejectedSeedOutputIsContinuous(
        true, true, true, 1.0, 0.2, 100.0, 100.0, 151.0, 150.0));
}

TEST(PPPClasSeedFde, RejectedMaxdiffRequiresParityAndCatastrophicDistance) {
    EXPECT_TRUE(ppp_shared::clasMaxdiffCanUseValidationRejectedCandidate(
        true, true, true, 101.0, 100.0));
    EXPECT_FALSE(ppp_shared::clasMaxdiffCanUseValidationRejectedCandidate(
        false, true, true, 101.0, 100.0));
    EXPECT_FALSE(ppp_shared::clasMaxdiffCanUseValidationRejectedCandidate(
        true, false, true, 101.0, 100.0));
    EXPECT_FALSE(ppp_shared::clasMaxdiffCanUseValidationRejectedCandidate(
        true, true, false, 101.0, 100.0));
    EXPECT_FALSE(ppp_shared::clasMaxdiffCanUseValidationRejectedCandidate(
        true, true, true, 100.0, 100.0));
    EXPECT_FALSE(ppp_shared::clasMaxdiffCanUseValidationRejectedCandidate(
        true, true, true, std::numeric_limits<double>::quiet_NaN(), 100.0));
}

TEST(PPPClasSeedFde, RecoveryMarkerCountsDownAfterMaxdiffClears) {
    int remaining = 0;
    EXPECT_TRUE(ppp_shared::updateClasSeedArQuarantine(true, 3, remaining));
    EXPECT_EQ(remaining, 3);
    EXPECT_TRUE(ppp_shared::updateClasSeedArQuarantine(true, 3, remaining));
    EXPECT_EQ(remaining, 3);
    EXPECT_TRUE(ppp_shared::updateClasSeedArQuarantine(false, 3, remaining));
    EXPECT_EQ(remaining, 2);
    EXPECT_TRUE(ppp_shared::updateClasSeedArQuarantine(false, 3, remaining));
    EXPECT_FALSE(ppp_shared::updateClasSeedArQuarantine(false, 3, remaining));
    EXPECT_EQ(remaining, 0);
}

TEST(PPPClasSeedFde, RecoveryFixRequiresRowsAndKinematicRatioFloor) {
    EXPECT_TRUE(ppp_shared::clasRecoveryFixIsSupported(false, 6, 2.0, 3.0));
    EXPECT_FALSE(ppp_shared::clasRecoveryFixIsSupported(true, 6, 4.0, 3.0));
    EXPECT_FALSE(ppp_shared::clasRecoveryFixIsSupported(true, 7, 2.9, 3.0));
    EXPECT_TRUE(ppp_shared::clasRecoveryFixIsSupported(true, 7, 3.0, 3.0));
}

TEST(PPPClasSeedFde, MaskedAdmissionFailureCoastsWithTooFewSatellites) {
    EXPECT_TRUE(ppp_shared::shouldCoastClasSeed(true, true, 0));
    EXPECT_TRUE(ppp_shared::shouldCoastClasSeed(true, false, 0));
    EXPECT_TRUE(ppp_shared::shouldCoastClasSeed(false, false, 4));
    EXPECT_FALSE(ppp_shared::shouldCoastClasSeed(false, true, 4));
    EXPECT_FALSE(ppp_shared::shouldCoastClasSeed(false, false, 3));
}

TEST(PPPFilterIterations, CommitsOneUpdatePerEpoch) {
    // Static, --low-dynamics and kinematic motion on broadcast, SP3/CLK, HAS /
    // legacy RTCM SSR and MADOCA (uncombined and ionosphere-free, including
    // the coherent MADOCA static ionosphere-free release profile).
    EXPECT_EQ(ppp_internal::kMeasurementUpdatesPerEpoch, 1);
}

TEST(PPPCycleSlipDetection, CombinationDetectorsCoverStaticIonosphereFree) {
    // Static ionosphere-free (broadcast, SP3/CLK, SSR) and kinematic motion.
    EXPECT_TRUE(ppp_internal::useCombinationSlipDetection(false, false, true));
    EXPECT_TRUE(ppp_internal::useCombinationSlipDetection(true, false, true));
    EXPECT_TRUE(ppp_internal::useCombinationSlipDetection(true, false, false));
    // CLAS kinematic OSR has its own detector unless it is ionosphere-free.
    EXPECT_FALSE(ppp_internal::useCombinationSlipDetection(true, true, false));
    EXPECT_TRUE(ppp_internal::useCombinationSlipDetection(true, true, true));
    // Static uncombined (per-frequency) PPP keeps LLI-only detection here.
    EXPECT_FALSE(ppp_internal::useCombinationSlipDetection(false, false, false));
}

TEST(PPPSingleFrequency, PreciseProductIonosphereFreeDropsSingleFrequencySatellites) {
    EXPECT_TRUE(ppp_internal::dropSingleFrequencyPreciseProductSatellite(true, false));
    // The broadcast-only path keeps its single-frequency rows.
    EXPECT_FALSE(ppp_internal::dropSingleFrequencyPreciseProductSatellite(false, false));
    // SSR corrections give no ionospheric delay for such a row either.
    EXPECT_TRUE(ppp_internal::dropSingleFrequencyPreciseProductSatellite(false, true));
    EXPECT_TRUE(ppp_internal::dropSingleFrequencyPreciseProductSatellite(true, true));
    // Unless the delay is estimated or taken from IONEX.
    EXPECT_FALSE(ppp_internal::dropSingleFrequencyPreciseProductSatellite(false, true, true));
    EXPECT_FALSE(ppp_internal::dropSingleFrequencyPreciseProductSatellite(true, true, true));
}

TEST(PPPAmbiguitySeed, IonosphereFreeSeedIsPhaseMinusCode) {
    // The predicted range is 13 m off (error of the predicted receiver
    // clock); the seed must not carry it.
    const double code_m = 22000000.0;
    const double phase_m = code_m - 7.25;
    const double predicted_m = code_m + 13.0;
    EXPECT_DOUBLE_EQ(
        ppp_internal::ionosphereFreeAmbiguitySeedMeters(phase_m, code_m, predicted_m), -7.25);
    // With that seed the phase residual equals the code residual, so the
    // pre-fit gate sees no difference between them.
    const double seed = ppp_internal::ionosphereFreeAmbiguitySeedMeters(phase_m, code_m, predicted_m);
    const double code_residual = code_m - predicted_m;
    const double phase_residual = phase_m - (predicted_m + seed);
    EXPECT_NEAR(
        ppp_internal::phaseResidualForInnovationGate(phase_residual, code_residual, false),
        0.0, 1e-6);
    // No usable code: the predicted range is the only reference.
    EXPECT_DOUBLE_EQ(
        ppp_internal::ionosphereFreeAmbiguitySeedMeters(phase_m, 0.0, predicted_m),
        phase_m - predicted_m);
    EXPECT_DOUBLE_EQ(
        ppp_internal::ionosphereFreeAmbiguitySeedMeters(
            phase_m, std::numeric_limits<double>::quiet_NaN(), predicted_m),
        phase_m - predicted_m);
}

TEST(PPPAntennaPcv, NoaziGridIsInterpolatedAndHeldAtBothEnds) {
    ReceiverPcvGrid grid;
    grid.zen1_deg = 0.0;
    grid.zen2_deg = 20.0;
    grid.dzen_deg = 5.0;
    grid.noazi_m = {0.000, 0.002, 0.006, 0.004, -0.010};
    EXPECT_DOUBLE_EQ(ppp_internal::antexNoaziPcvMeters(grid, 0.0), 0.000);
    EXPECT_NEAR(ppp_internal::antexNoaziPcvMeters(grid, 7.5), 0.004, 1e-12);
    EXPECT_DOUBLE_EQ(ppp_internal::antexNoaziPcvMeters(grid, 20.0), -0.010);
    EXPECT_DOUBLE_EQ(ppp_internal::antexNoaziPcvMeters(grid, -3.0), 0.000);
    EXPECT_DOUBLE_EQ(ppp_internal::antexNoaziPcvMeters(grid, 45.0), -0.010);
    EXPECT_DOUBLE_EQ(ppp_internal::antexNoaziPcvMeters(ReceiverPcvGrid{}, 10.0), 0.0);
}

TEST(PPPTest, CarrierArcEndsAtADataGap) {
    using libgnss::ppp_internal::carrierArcBrokenByGap;
    EXPECT_FALSE(carrierArcBrokenByGap(false, 43200.0));  // first epoch of the satellite
    EXPECT_FALSE(carrierArcBrokenByGap(true, 30.0));
    EXPECT_FALSE(carrierArcBrokenByGap(true, 45.0));      // a 1 Hz outage of 45 s
    EXPECT_TRUE(carrierArcBrokenByGap(true, 60.0));       // one missing 30 s epoch
    EXPECT_TRUE(carrierArcBrokenByGap(true, 150.0));
    EXPECT_TRUE(carrierArcBrokenByGap(true, 43200.0));    // the next pass
    EXPECT_TRUE(carrierArcBrokenByGap(true, -150.0));     // backward pass
    // The coherent MADOCA profile keeps MADOCALIB's two minutes.
    constexpr double kMadoca = libgnss::ppp_internal::kMaxCarrierGapSecondsMadocalib;
    EXPECT_FALSE(carrierArcBrokenByGap(true, 60.0, kMadoca));
    EXPECT_FALSE(carrierArcBrokenByGap(true, 120.0, kMadoca));
    EXPECT_TRUE(carrierArcBrokenByGap(true, 150.0, kMadoca));
}

TEST(PPPTest, PreciseBeiDouClocksUseTheB1IB3IPair) {
    using libgnss::ppp_internal::beiDouPreciseClockPair;
    const SatelliteId bds2(GNSSSystem::BeiDou, 6);
    const SatelliteId bds3(GNSSSystem::BeiDou, 32);
    EXPECT_TRUE(beiDouPreciseClockPair(bds2, true, false));
    EXPECT_TRUE(beiDouPreciseClockPair(bds3, true, false));
    // SSR corrections bring their own code biases; broadcast clocks have TGD.
    EXPECT_FALSE(beiDouPreciseClockPair(bds2, true, true));
    EXPECT_FALSE(beiDouPreciseClockPair(bds2, false, false));
    EXPECT_FALSE(beiDouPreciseClockPair(SatelliteId(GNSSSystem::GPS, 6), true, false));
}

TEST(PPPTest, PreciseClocksLeaveBeiDou2Out) {
    using libgnss::ppp_internal::beiDou2LeftOutWithPreciseClocks;
    EXPECT_TRUE(beiDou2LeftOutWithPreciseClocks(SatelliteId(GNSSSystem::BeiDou, 6), true, false));
    EXPECT_TRUE(beiDou2LeftOutWithPreciseClocks(SatelliteId(GNSSSystem::BeiDou, 16), true, false));
    EXPECT_FALSE(beiDou2LeftOutWithPreciseClocks(SatelliteId(GNSSSystem::BeiDou, 19), true, false));
    // SSR and broadcast runs keep them.
    EXPECT_FALSE(beiDou2LeftOutWithPreciseClocks(SatelliteId(GNSSSystem::BeiDou, 6), true, true));
    EXPECT_FALSE(beiDou2LeftOutWithPreciseClocks(SatelliteId(GNSSSystem::BeiDou, 6), false, false));
    EXPECT_FALSE(beiDou2LeftOutWithPreciseClocks(SatelliteId(GNSSSystem::GPS, 6), true, false));
}

TEST(PPPTest, ReceiverAntexSignalFallsBackToTheGpsCalibration) {
    using libgnss::ppp_internal::findReceiverAntexSignal;
    // An igs14.atx receiver antenna: GPS and GLONASS only.
    const std::map<SignalType, int> gps_glonass = {
        {SignalType::GPS_L1CA, 1}, {SignalType::GPS_L2C, 2},
        {SignalType::GLO_L1CA, 3}, {SignalType::GLO_L2CA, 4}};
    auto value = [](const std::map<SignalType, int>& map, SignalType signal) {
        const auto it = findReceiverAntexSignal(map, signal);
        return it == map.end() ? 0 : it->second;
    };
    EXPECT_EQ(value(gps_glonass, SignalType::GPS_L2C), 2);
    EXPECT_EQ(value(gps_glonass, SignalType::GLO_L2CA), 4);
    // Same carrier.
    EXPECT_EQ(value(gps_glonass, SignalType::GPS_L1P), 1);
    EXPECT_EQ(value(gps_glonass, SignalType::GPS_L2P), 2);
    EXPECT_EQ(value(gps_glonass, SignalType::GAL_E1), 1);
    EXPECT_EQ(value(gps_glonass, SignalType::BDS_B1C), 1);
    EXPECT_EQ(value(gps_glonass, SignalType::QZS_L2C), 2);
    // No entry on the carrier: GPS L1 in the upper L band, GPS L2 below.
    EXPECT_EQ(value(gps_glonass, SignalType::BDS_B1I), 1);
    EXPECT_EQ(value(gps_glonass, SignalType::GAL_E5A), 2);
    EXPECT_EQ(value(gps_glonass, SignalType::GAL_E5B), 2);
    EXPECT_EQ(value(gps_glonass, SignalType::GAL_E6), 2);
    EXPECT_EQ(value(gps_glonass, SignalType::BDS_B3I), 2);
    EXPECT_EQ(value(gps_glonass, SignalType::GPS_L5), 2);
    EXPECT_EQ(value(gps_glonass, SignalType::SIGNAL_TYPE_COUNT), 0);

    // With an L5 calibration, E5a and B2a take it; its own entry wins.
    const std::map<SignalType, int> with_l5 = {
        {SignalType::GPS_L1CA, 1}, {SignalType::GPS_L2C, 2}, {SignalType::GPS_L5, 5},
        {SignalType::GAL_E5B, 7}};
    EXPECT_EQ(value(with_l5, SignalType::GAL_E5A), 5);
    EXPECT_EQ(value(with_l5, SignalType::BDS_B2A), 5);
    EXPECT_EQ(value(with_l5, SignalType::GAL_E5B), 7);
    EXPECT_EQ(value(with_l5, SignalType::BDS_B2I), 7);

    // Nothing to fall back to.
    const std::map<SignalType, int> glonass_only = {{SignalType::GLO_L1CA, 3}};
    EXPECT_EQ(value(glonass_only, SignalType::GAL_E5A), 0);
}

TEST(PPPAntennaPcv, IonosphereFreeRowTakesTheSameCombinationOfBothFrequencies) {
    // GPS L1 / L2: c1 = 2.546, c2 = -1.546.
    const double c1 = 2.5457277801631593;
    const double c2 = 1.0 - c1;
    EXPECT_NEAR(
        ppp_internal::ionosphereFreeReceiverPcvMeters(0.004, true, -0.003, c1, c2),
        c1 * 0.004 + c2 * -0.003, 1e-15);
    // The same variation on both frequencies is that variation.
    EXPECT_NEAR(
        ppp_internal::ionosphereFreeReceiverPcvMeters(0.005, true, 0.005, c1, c2), 0.005, 1e-15);
    // A single-frequency row has only its own.
    EXPECT_DOUBLE_EQ(
        ppp_internal::ionosphereFreeReceiverPcvMeters(0.004, false, 99.0, 1.0, 0.0), 0.004);
}

TEST(PPPAntennaPcv, SatelliteNadirAngle) {
    const Vector3d satellite(26560000.0, 0.0, 0.0);
    // A receiver under the satellite sees it at the zenith: nadir angle 0.
    EXPECT_NEAR(ppp_internal::satelliteNadirAngleDeg(satellite, Vector3d(6378137.0, 0.0, 0.0)), 0.0, 1e-9);
    // On the Earth's limb the nadir angle of a GPS satellite is about 13.9 deg.
    const double limb = ppp_internal::satelliteNadirAngleDeg(satellite, Vector3d(1531500.0, 6191600.0, 0.0));
    EXPECT_NEAR(limb, std::asin(6378137.0 / 26560000.0) * 180.0 / M_PI, 0.02);
    EXPECT_DOUBLE_EQ(ppp_internal::satelliteNadirAngleDeg(Vector3d::Zero(), Vector3d(1.0, 0.0, 0.0)), 0.0);
}

TEST(PPPInnovationGate, PhaseIsTestedAgainstTheCodeRowOfTheSameSatellite) {
    // A 12 m error of the predicted receiver clock is in both rows: it is
    // not a phase outlier.
    EXPECT_NEAR(ppp_internal::phaseResidualForInnovationGate(-12.03, -12.4, false), 0.37, 1e-12);
    // A 14 m step of the phase alone is.
    EXPECT_NEAR(ppp_internal::phaseResidualForInnovationGate(2.0, -12.0, false), 14.0, 1e-12);
    // The MADOCA per-frequency path tests the residual itself.
    EXPECT_DOUBLE_EQ(ppp_internal::phaseResidualForInnovationGate(-12.03, -12.4, true), -12.03);
}

TEST(PPPPostfitScreening, KinematicNonMadocaNonClasOnly) {
    EXPECT_TRUE(ppp_internal::usePostfitResidualScreening(true, false, false));
    EXPECT_FALSE(ppp_internal::usePostfitResidualScreening(false, false, false));
    EXPECT_FALSE(ppp_internal::usePostfitResidualScreening(true, true, false));
    EXPECT_FALSE(ppp_internal::usePostfitResidualScreening(true, false, true));
}

TEST(PPPPostfitScreening, StandardizedResidualFindsCodeOutlier) {
    // Five code rows observing one clock-like state (prior sigma 10 m, row
    // sigma 1 m); the last row carries a 20 m NLOS excess delay.
    const int n = 5;
    Eigen::MatrixXd H = Eigen::MatrixXd::Ones(n, 1);
    Eigen::MatrixXd P = Eigen::MatrixXd::Identity(1, 1) * 100.0;
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(n, n);
    const Eigen::MatrixXd S_inv = (H * P * H.transpose() + R).inverse();
    Eigen::VectorXd r(n);
    r << 0.3, -0.4, 0.2, -0.1, 20.0;
    EXPECT_EQ(ppp_internal::worstStandardizedResidualRow(
                  r, S_inv, ppp_internal::kPostfitRejectSigma),
              4);
    r(4) = 0.5;
    EXPECT_EQ(ppp_internal::worstStandardizedResidualRow(
                  r, S_inv, ppp_internal::kPostfitRejectSigma),
              -1);
}

TEST(PPPPvaDynamics, NonClasKinematicDynamicsModelOnly) {
    // flag, use_dynamics_model, kinematic, low_dynamics, clas_osr
    EXPECT_TRUE(ppp_internal::usePvaDynamics(true, true, true, false, false));
    EXPECT_FALSE(ppp_internal::usePvaDynamics(false, true, true, false, false));
    EXPECT_FALSE(ppp_internal::usePvaDynamics(true, false, true, false, false));
    EXPECT_FALSE(ppp_internal::usePvaDynamics(true, true, false, false, false));
    EXPECT_FALSE(ppp_internal::usePvaDynamics(true, true, true, true, false));
    // The CLAS OSR filter keeps its MRTKLIB dynamics.
    EXPECT_FALSE(ppp_internal::usePvaDynamics(true, true, true, false, true));
}

TEST(PPPPvaDynamics, AccelerationNoiseIsDefinedInLocalEnu) {
    double lat = 0.0;
    double lon = 0.0;
    double height = 0.0;
    const Eigen::Vector3d position(-3961767.6, 3349008.7, 3698309.8);  // Tokyo
    ecef2geodetic(position, lat, lon, height);
    const Eigen::Matrix3d Q =
        ppp_internal::pvaAccelerationProcessNoiseEcef(position, 1.0, 0.1, 0.2);
    EXPECT_TRUE(Q.isApprox(Q.transpose(), 1e-12));
    const Eigen::Vector3d east = enu2ecef(Eigen::Vector3d::UnitX(), lat, lon);
    const Eigen::Vector3d north = enu2ecef(Eigen::Vector3d::UnitY(), lat, lon);
    const Eigen::Vector3d up = enu2ecef(Eigen::Vector3d::UnitZ(), lat, lon);
    EXPECT_NEAR(east.dot(Q * east), 1.0 * 0.2, 1e-12);
    EXPECT_NEAR(north.dot(Q * north), 1.0 * 0.2, 1e-12);
    EXPECT_NEAR(up.dot(Q * up), 0.01 * 0.2, 1e-12);
    EXPECT_NEAR(east.dot(Q * up), 0.0, 1e-12);
}

TEST(PPPPvaDynamics, SeedDisagreementIsNormalizedByBothCovariances) {
    const Eigen::Vector3d seed(-3961767.6, 3349008.7, 3698309.8);
    const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() * 4.0;
    const Eigen::Matrix3d C = Eigen::Matrix3d::Identity() * 5.0;
    const Eigen::Vector3d offset(6.0, 0.0, 0.0);
    EXPECT_NEAR(ppp_internal::seedPositionDisagreement(seed + offset, P, seed, C),
                36.0 / 9.0, 1e-12);
    const Eigen::Matrix3d nan_covariance =
        Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
    EXPECT_TRUE(std::isinf(
        ppp_internal::seedPositionDisagreement(seed, P, seed, nan_covariance)));
}

TEST(PPPPvaDynamics, DopplerVelocityUpdatesVelocityAndCorrelatedPosition) {
    ppp_shared::PPPState state;
    state.total_states = 9;
    state.state = Eigen::VectorXd::Zero(9);
    state.covariance = Eigen::MatrixXd::Identity(9, 9) * 100.0;
    // Position and velocity correlated as after one 1 s prediction.
    for (int axis = 0; axis < 3; ++axis) {
        state.covariance(axis, 3 + axis) = 50.0;
        state.covariance(3 + axis, axis) = 50.0;
    }
    const Eigen::Vector3d doppler_velocity(10.0, 0.0, 0.0);
    const Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * 0.01;
    ASSERT_TRUE(ppp_internal::applyVelocityMeasurement(state, doppler_velocity, R, 0.0));
    EXPECT_NEAR(state.state(3), 10.0 * 100.0 / 100.01, 1e-9);
    EXPECT_NEAR(state.state(0), 10.0 * 50.0 / 100.01, 1e-9);
    EXPECT_NEAR(state.state(4), 0.0, 1e-12);
    EXPECT_LT(state.covariance(3, 3), 0.01);
    EXPECT_TRUE(state.covariance.isApprox(state.covariance.transpose(), 1e-12));

    // The gate leaves the state untouched for an inconsistent velocity.
    const ppp_shared::PPPState before = state;
    EXPECT_FALSE(ppp_internal::applyVelocityMeasurement(
        state, Eigen::Vector3d(30.0, 0.0, 0.0), R, 16.27));
    EXPECT_EQ(state.state, before.state);
}

TEST(PPPBroadcastGroupDelay, BeiDouClockReferencedToB3I) {
    Ephemeris eph;
    eph.tgd = -45e-9;            // TGD1 of C33 on 2024-07-23
    eph.tgd_secondary = -20e-9;  // TGD2
    EXPECT_NEAR(ppp_internal::broadcastBeiDouGroupDelayMeters(SignalType::BDS_B1I, eph),
                -45e-9 * constants::SPEED_OF_LIGHT, 1e-9);
    EXPECT_NEAR(ppp_internal::broadcastBeiDouGroupDelayMeters(SignalType::BDS_B2I, eph),
                -20e-9 * constants::SPEED_OF_LIGHT, 1e-9);
    EXPECT_EQ(ppp_internal::broadcastBeiDouGroupDelayMeters(SignalType::BDS_B3I, eph), 0.0);
    const auto& secondary =
        ppp_internal::broadcastBeiDouSecondarySignals(SatelliteId(GNSSSystem::BeiDou, 14));
    EXPECT_EQ(std::count(secondary.begin(), secondary.end(), SignalType::BDS_B2A), 0);
    const auto& primary = ppp_internal::broadcastBeiDouPrimarySignals();
    ASSERT_EQ(primary.size(), 1U);
    EXPECT_EQ(primary.front(), SignalType::BDS_B1I);
}

TEST(PPPBroadcastGroupDelay, BeiDou3PairsB1IWithB3IOnly) {
    // BDS-2 transmits B2I and broadcasts its TGD2: B2I first, then B3I.
    const auto& bds2 =
        ppp_internal::broadcastBeiDouSecondarySignals(SatelliteId(GNSSSystem::BeiDou, 14));
    ASSERT_EQ(bds2.size(), 2U);
    EXPECT_EQ(bds2[0], SignalType::BDS_B2I);
    EXPECT_EQ(bds2[1], SignalType::BDS_B3I);
    // BDS-3 does not transmit B2I; its band-7 code is B2b (no D1 group delay).
    for (const int prn : {19, 33, 46, 60}) {
        const SatelliteId sat(GNSSSystem::BeiDou, static_cast<uint8_t>(prn));
        EXPECT_TRUE(ppp_internal::isBeiDou3Satellite(sat));
        const auto& bds3 = ppp_internal::broadcastBeiDouSecondarySignals(sat);
        ASSERT_EQ(bds3.size(), 1U);
        EXPECT_EQ(bds3.front(), SignalType::BDS_B3I);
    }
    EXPECT_FALSE(ppp_internal::isBeiDou3Satellite(SatelliteId(GNSSSystem::BeiDou, 18)));
    EXPECT_FALSE(ppp_internal::isBeiDou3Satellite(SatelliteId(GNSSSystem::GPS, 19)));
}

TEST(PPPBroadcastGroupDelay, BeiDou3SecondaryFallsBackToTrackedB3I) {
    // A BDS-3 satellite logging C2I, C6I and C7D: the reader's selected
    // secondary is B2b (band 7, BDS_B2I slot); B3I is only a tracking-code
    // observation.
    const SatelliteId bds3(GNSSSystem::BeiDou, 38);
    ObservationData obs;
    Observation b1i(bds3, SignalType::BDS_B1I);
    b1i.valid = true;
    b1i.has_pseudorange = true;
    b1i.pseudorange = 2.20e7;
    obs.addObservation(b1i);
    Observation b2b(bds3, SignalType::BDS_B2I);
    b2b.valid = true;
    b2b.has_pseudorange = true;
    b2b.pseudorange = 2.20e7 + 3.0;
    b2b.has_carrier_phase = true;
    b2b.carrier_phase = 1.0e8;
    obs.addObservation(b2b);
    Observation b3i(bds3, SignalType::BDS_B3I);
    b3i.valid = true;
    b3i.has_pseudorange = true;
    b3i.pseudorange = 2.20e7 + 5.0;
    b3i.has_carrier_phase = true;
    b3i.carrier_phase = 1.1e8;
    obs.addRinexTrackingObservation("6I", b3i);

    const Observation* code =
        ppp_internal::findBroadcastBeiDouSecondaryObservation(obs, bds3, false);
    ASSERT_NE(code, nullptr);
    EXPECT_EQ(code->signal, SignalType::BDS_B3I);
    EXPECT_DOUBLE_EQ(code->pseudorange, 2.20e7 + 5.0);
    const Observation* carrier =
        ppp_internal::findBroadcastBeiDouSecondaryObservation(obs, bds3, true);
    ASSERT_NE(carrier, nullptr);
    EXPECT_EQ(carrier->signal, SignalType::BDS_B3I);

    // BDS-2 keeps its selected B2I.
    const SatelliteId bds2(GNSSSystem::BeiDou, 8);
    Observation b2i(bds2, SignalType::BDS_B2I);
    b2i.valid = true;
    b2i.has_pseudorange = true;
    b2i.pseudorange = 3.0e7;
    obs.addObservation(b2i);
    const Observation* bds2_secondary =
        ppp_internal::findBroadcastBeiDouSecondaryObservation(obs, bds2, false);
    ASSERT_NE(bds2_secondary, nullptr);
    EXPECT_EQ(bds2_secondary->signal, SignalType::BDS_B2I);
}

TEST(PPPBroadcastGroupDelay, SingleFrequencyFollowsSppModel) {
    Ephemeris eph;
    eph.tgd = 5e-9;
    eph.tgd_secondary = 1e-9;
    const double c = constants::SPEED_OF_LIGHT;
    EXPECT_NEAR(ppp_internal::broadcastSingleFrequencyGroupDelayMeters(
                    SatelliteId(GNSSSystem::GPS, 5), SignalType::GPS_L1CA, eph),
                5e-9 * c, 1e-9);
    EXPECT_NEAR(ppp_internal::broadcastSingleFrequencyGroupDelayMeters(
                    SatelliteId(GNSSSystem::BeiDou, 33), SignalType::BDS_B1I, eph),
                5e-9 * c, 1e-9);
    EXPECT_EQ(ppp_internal::broadcastSingleFrequencyGroupDelayMeters(
                  SatelliteId(GNSSSystem::GLONASS, 5), SignalType::GLO_L1CA, eph),
              0.0);
}

TEST(PPPBroadcastGroupDelay, OnlyWithoutExternalBiasProducts) {
    EXPECT_TRUE(ppp_internal::broadcastClockIonosphereFree(true, false, false, false));
    EXPECT_FALSE(ppp_internal::broadcastClockIonosphereFree(false, false, false, false));
    EXPECT_FALSE(ppp_internal::broadcastClockIonosphereFree(true, true, false, false));
    EXPECT_FALSE(ppp_internal::broadcastClockIonosphereFree(true, false, true, false));
    EXPECT_FALSE(ppp_internal::broadcastClockIonosphereFree(true, false, false, true));
}

TEST(PPPMadocaL6dConstraints, RemovesIndependentConstellationBiases) {
    const std::vector<ppp_internal::MadocaIonoConstraintInput> inputs = {
        {SatelliteId(GNSSSystem::GPS, 1), 10, 1.0, 3.0, 0.2, 30.0},
        {SatelliteId(GNSSSystem::GPS, 2), 11, 2.0, 5.0, 0.3, 30.0},
        {SatelliteId(GNSSSystem::Galileo, 1), 12, 4.0, 10.0, 0.4, 30.0},
        {SatelliteId(GNSSSystem::BeiDou, 1), 13, 6.0, 8.0, 0.5, 30.0},
    };

    const auto rows =
        ppp_internal::buildMadocaIonoConstraintRows(inputs, 2.0, 3.0);

    ASSERT_EQ(rows.size(), 3U);
    EXPECT_EQ(rows[0].satellite, SatelliteId(GNSSSystem::GPS, 1));
    EXPECT_EQ(rows[0].state_index, 10);
    EXPECT_DOUBLE_EQ(rows[0].system_bias_m, 2.5);
    EXPECT_DOUBLE_EQ(rows[0].target_m, 0.5);
    EXPECT_DOUBLE_EQ(rows[0].residual_m, -0.5);
    EXPECT_DOUBLE_EQ(rows[0].variance_m2, 0.04);
    EXPECT_DOUBLE_EQ(rows[1].system_bias_m, 2.5);
    EXPECT_DOUBLE_EQ(rows[1].target_m, 2.5);
    EXPECT_DOUBLE_EQ(rows[1].residual_m, 0.5);
    EXPECT_DOUBLE_EQ(rows[1].variance_m2, 0.09);
    EXPECT_DOUBLE_EQ(rows[2].system_bias_m, 6.0);
    EXPECT_DOUBLE_EQ(rows[2].target_m, 4.0);
    EXPECT_DOUBLE_EQ(rows[2].residual_m, 0.0);
    EXPECT_DOUBLE_EQ(rows[2].variance_m2, 0.16);
}

TEST(PPPMadocaL6dConstraints, MatchesAgeStdAndPositionAdmissionBoundaries) {
    const auto gps = SatelliteId(GNSSSystem::GPS, 1);
    const std::vector<ppp_internal::MadocaIonoConstraintInput> inputs = {
        {gps, 10, 1.0, 3.0, 1.0, 300.0},
        {SatelliteId(GNSSSystem::GPS, 2), 11, 2.0, 5.0, 0.2, 300.001},
        {SatelliteId(GNSSSystem::GPS, 3), 12, 3.0, 6.0, 1.001, 30.0},
        {SatelliteId(GNSSSystem::GPS, 4), -1, 4.0, 7.0, 0.2, 30.0},
        {SatelliteId(GNSSSystem::GPS, 5), 14, 5.0, 8.0, 0.0, 30.0},
    };

    const auto boundary_rows =
        ppp_internal::buildMadocaIonoConstraintRows(inputs, 2.0, 3.0);
    ASSERT_EQ(boundary_rows.size(), 2U);
    EXPECT_EQ(boundary_rows.front().satellite, gps);
    EXPECT_DOUBLE_EQ(boundary_rows.front().system_bias_m, 2.5);
    EXPECT_DOUBLE_EQ(boundary_rows.front().variance_m2, 1.0);
    EXPECT_EQ(
        boundary_rows[1].satellite,
        SatelliteId(GNSSSystem::GPS, 5));
    EXPECT_DOUBLE_EQ(boundary_rows[1].system_bias_m, 2.5);
    EXPECT_DOUBLE_EQ(boundary_rows[1].variance_m2, 0.0);

    EXPECT_TRUE(ppp_internal::buildMadocaIonoConstraintRows(
        inputs, 1.999, 2.999).empty());
    EXPECT_EQ(
        ppp_internal::buildMadocaIonoConstraintRows(
            inputs, 0.0, 2.999).size(),
        2U);
    EXPECT_EQ(
        ppp_internal::buildMadocaIonoConstraintRows(
            inputs, 1.999, 0.0).size(),
        2U);
}

TEST(PPPCycleSlips, MadocaPerFrequencyUsesMadocalibGeometryFreeThreshold) {
    EXPECT_DOUBLE_EQ(
        ppp_internal::geometryFreeSlipThresholdMeters(true, 0.05),
        0.15);
    EXPECT_DOUBLE_EQ(
        ppp_internal::geometryFreeSlipThresholdMeters(true, 0.2),
        0.2);
    EXPECT_DOUBLE_EQ(
        ppp_internal::geometryFreeSlipThresholdMeters(false, 0.05),
        0.5);
}

TEST(PPPCycleSlips, MadocaChecksEveryNonPrimaryFrequency) {
    const std::map<SignalType, double> previous{
        {SignalType::GPS_L2P, 12.840},
        {SignalType::GPS_L5, 7.984},
    };
    const std::map<SignalType, double> current{
        {SignalType::GPS_L2P, 12.984},
        {SignalType::GPS_L5, 8.159},
    };

    EXPECT_EQ(
        ppp_internal::geometryFreeSlippedSignals(previous, current, 0.15),
        std::set<SignalType>{SignalType::GPS_L5});
    EXPECT_TRUE(ppp_internal::geometryFreeSlippedSignals(
        {{SignalType::GPS_L2P, previous.at(SignalType::GPS_L2P)}},
        {{SignalType::GPS_L2P, current.at(SignalType::GPS_L2P)}},
        0.15).empty());
}

TEST(PPPCycleSlips, MadocaResetInvalidatesCarrierIonosphereDeltaHistory) {
    ppp_shared::PPPAmbiguityInfo ambiguity;
    ambiguity.last_carrier_ionosphere_m = 19.7377;
    ambiguity.has_last_carrier_ionosphere = true;

    ppp_internal::clearCarrierIonospherePredictionHistory(ambiguity);

    EXPECT_FALSE(ambiguity.has_last_carrier_ionosphere);
    EXPECT_DOUBLE_EQ(ambiguity.last_carrier_ionosphere_m, 19.7377);
}

TEST(PPPArAdmission, CoherentSsrDoesNotAddALockCountGate) {
    EXPECT_EQ(ppp_internal::perFrequencyArMinLockCount(true, true, 20), 0);
    EXPECT_EQ(ppp_internal::perFrequencyArMinLockCount(false, true, 20), 10);
    EXPECT_EQ(ppp_internal::perFrequencyArMinLockCount(false, false, 20), 20);
}

TEST(PPPMeasurementVariance, MadocaPerFrequencyDoesNotDeweightQzssL5) {
    EXPECT_FALSE(ppp_internal::applyGpsL5MeasurementErrorFactor(
        true, SignalType::QZS_L1CA, SignalType::QZS_L5));
    EXPECT_TRUE(ppp_internal::applyGpsL5MeasurementErrorFactor(
        false, SignalType::QZS_L1CA, SignalType::QZS_L5));
    EXPECT_TRUE(ppp_internal::applyGpsL5MeasurementErrorFactor(
        false, SignalType::GPS_L1CA, SignalType::GPS_L5));
    EXPECT_FALSE(ppp_internal::applyGpsL5MeasurementErrorFactor(
        false, SignalType::GPS_L1CA, SignalType::GPS_L2C));
}

TEST(PPPArAdmission, MatureGalileoMwCanSupportWideLaneAdmission) {
    EXPECT_TRUE(ppp_internal::madocaGalileoMwSupportsWideLaneAdmission(
        GNSSSystem::Galileo, -7.142, 81, 81));
    EXPECT_FALSE(ppp_internal::madocaGalileoMwSupportsWideLaneAdmission(
        GNSSSystem::Galileo, -7.142, 59, 81));
    EXPECT_FALSE(ppp_internal::madocaGalileoMwSupportsWideLaneAdmission(
        GNSSSystem::Galileo, -7.250, 81, 81));
    EXPECT_FALSE(ppp_internal::madocaGalileoMwSupportsWideLaneAdmission(
        GNSSSystem::BeiDou, -161.865, 81, 81));
}

TEST(PPPArAdmission, HighAgreementMadocaRatioHasOnePercentTolerance) {
    EXPECT_TRUE(ppp_internal::madocaHighAgreementRatioAccepted(
        true, 1.19231, 1.2, 0.933));
    EXPECT_FALSE(ppp_internal::madocaHighAgreementRatioAccepted(
        true, 1.187, 1.2, 0.933));
    EXPECT_FALSE(ppp_internal::madocaHighAgreementRatioAccepted(
        true, 1.19231, 1.2, 0.90));
    EXPECT_FALSE(ppp_internal::madocaHighAgreementRatioAccepted(
        false, 1.19231, 1.2, 0.933));
    EXPECT_TRUE(ppp_internal::madocaHighAgreementRatioAccepted(
        false, 1.2, 1.2, 0.0));
}

TEST(PPPArTrialState, PerFrequencyAttemptsAreAlwaysEphemeral) {
    using ARMethod = PPPProcessor::PPPConfig::ARMethod;
    EXPECT_TRUE(ppp_internal::alwaysRestoreArTrialState(ARMethod::DD_PER_FREQ));
    EXPECT_FALSE(ppp_internal::alwaysRestoreArTrialState(ARMethod::DD_IFLC));
    EXPECT_FALSE(ppp_internal::alwaysRestoreArTrialState(ARMethod::DD_WLNL));
}

TEST(PPPPostfitGeometry, RecentersMaterializedReceiverPositionOnAcceptedState) {
    const Vector3d corrected_position(3875000.0, 332500.0, 5029000.0);
    const Vector3d prior_position(3874998.0, 332501.5, 5028996.0);
    const Vector3d updated_position(3875000.5, 332499.0, 5029001.0);

    const Vector3d recentered =
        ppp_internal::recenterPostfitReceiverPosition(
            corrected_position, prior_position, updated_position);

    EXPECT_TRUE(recentered.isApprox(
        corrected_position + updated_position - prior_position, 1e-12));
}

TEST(PPPPostfitGeometry, PreservesUnsetReceiverPosition) {
    const Vector3d unset_position = Vector3d::Zero();
    const Vector3d recentered =
        ppp_internal::recenterPostfitReceiverPosition(
            unset_position,
            Vector3d(1.0, 2.0, 3.0),
            Vector3d(4.0, 5.0, 6.0));

    EXPECT_TRUE(recentered.isZero());
}

TEST(PPPMeasurementVariance, MadocaPerFrequencyAddsGlonassCodeIfb) {
    EXPECT_DOUBLE_EQ(
        ppp_internal::madocaGlonassCodeIfbVariance(
            true, GNSSSystem::GLONASS),
        0.36);
    EXPECT_DOUBLE_EQ(
        ppp_internal::madocaGlonassCodeIfbVariance(
            false, GNSSSystem::GLONASS),
        0.0);
    EXPECT_DOUBLE_EQ(
        ppp_internal::madocaGlonassCodeIfbVariance(
            true, GNSSSystem::GPS),
        0.0);
}

TEST(PPPIonospherePrediction, MatchesMadocalibCarrierDeltaAndElevationNoise) {
    constexpr double f1 = 1575.42e6;
    constexpr double f2 = 1227.60e6;
    const double denominator =
        std::pow(constants::GPS_L1_FREQ / f1, 2) -
        std::pow(constants::GPS_L1_FREQ / f2, 2);
    EXPECT_NEAR(
        ppp_internal::madocaCarrierIonosphereMeters(12.4, 12.1, f1, f2),
        -0.3 / denominator,
        1e-12);
    constexpr double bds_b1i = 1561.098e6;
    constexpr double bds_b3i = 1268.52e6;
    const double bds_primary_scale =
        std::pow(constants::GPS_L1_FREQ / bds_b1i, 2);
    const double bds_secondary_scale =
        std::pow(constants::GPS_L1_FREQ / bds_b3i, 2);
    EXPECT_NEAR(ppp_internal::madocaIonosphereScale(bds_b1i),
                bds_primary_scale, 1e-15);
    EXPECT_NEAR(
        ppp_internal::madocaIonosphereStateFromPrimaryMeters(
            4.25, bds_b1i),
        4.25 / bds_primary_scale,
        1e-12);
    EXPECT_NEAR(
        ppp_internal::madocaCarrierIonosphereMeters(
            12.4, 12.1, bds_b1i, bds_b3i),
        -0.3 / (bds_primary_scale - bds_secondary_scale),
        1e-12);
    EXPECT_NEAR(
        ppp_internal::madocaIonosphereProcessVariance(1e-4, M_PI / 6.0, 30.0),
        0.012,
        1e-12);
    EXPECT_NEAR(
        ppp_internal::madocaIonosphereProcessVariance(1e-4, M_PI / 2.0, 30.0),
        0.003,
        1e-12);
}

TEST(PPPIonospherePrediction, ExcludesPhaseWindupFromCarrierDelta) {
    constexpr double f1 = 1575.42e6;
    constexpr double f2 = 1227.60e6;
    constexpr double windup_cycles = 0.37;
    const double wavelength_l1 = constants::SPEED_OF_LIGHT / f1;
    const double wavelength_l2 = constants::SPEED_OF_LIGHT / f2;
    constexpr double raw_phase_l1 = 12.4;
    constexpr double raw_phase_l2 = 12.1;
    const double corrected_phase_l1 =
        raw_phase_l1 - windup_cycles * wavelength_l1;
    const double corrected_phase_l2 =
        raw_phase_l2 - windup_cycles * wavelength_l2;

    EXPECT_NEAR(
        ppp_internal::madocaCarrierIonosphereMetersExcludingWindup(
            corrected_phase_l1,
            corrected_phase_l2,
            wavelength_l1,
            wavelength_l2,
            windup_cycles,
            f1,
            f2),
        ppp_internal::madocaCarrierIonosphereMeters(
            raw_phase_l1, raw_phase_l2, f1, f2),
        1e-12);
}

TEST(PPPIonospherePrediction, SeedsStateFromCorrectedCodesWithoutChangingRawFallback) {
    constexpr double f1 = 1575.42e6;
    constexpr double f2 = 1227.60e6;
    constexpr double corrected_p1 = 24000000.0;
    constexpr double corrected_p2 = 24000005.0;
    const double expected_primary =
        (corrected_p1 - corrected_p2) / (1.0 - std::pow(f1 / f2, 2));
    EXPECT_NEAR(
        ppp_internal::madocaCorrectedCodeIonosphereStateMeters(
            7.5, corrected_p1, corrected_p2, f1, f2),
        expected_primary,
        1e-12);
    EXPECT_DOUBLE_EQ(
        ppp_internal::madocaCorrectedCodeIonosphereStateMeters(
            7.5, corrected_p1, corrected_p2, f1, 0.0),
        7.5);
}

TEST(PPPStateInitialization, MadocaPerFrequencyUsesMadocalibZtdPrior) {
    EXPECT_DOUBLE_EQ(
        ppp_internal::initialTroposphereVariance(true, true, 0.36),
        0.12 * 0.12);
    EXPECT_DOUBLE_EQ(
        ppp_internal::initialTroposphereVariance(false, true, 0.36),
        0.36);
    EXPECT_DOUBLE_EQ(
        ppp_internal::initialTroposphereVariance(false, false, 0.36),
        25.0);
}

TEST(PPPStateInitialization, MadocaPerFrequencyUsesMadocalibStecPrior) {
    EXPECT_DOUBLE_EQ(
        ppp_internal::initialIonosphereVariance(true, 0.0, 100.0),
        60.0 * 60.0);
    EXPECT_DOUBLE_EQ(
        ppp_internal::initialIonosphereVariance(false, 0.0, 100.0),
        100.0);
    EXPECT_DOUBLE_EQ(
        ppp_internal::initialIonosphereVariance(true, 25.0, 100.0),
        25.0);
}

TEST(PPPEnvOverridesTest, MadocaQzssL5DefaultsToThreeFrequencyParity) {
    EXPECT_TRUE(PPPEnvOverrides::fromEnvironment().madoca_qzss_l5);
}

TEST(PPPEnvOverridesTest, MadocaGlonassPhaseDefaultsToParityRows) {
    EXPECT_TRUE(PPPEnvOverrides::fromEnvironment().madoca_glonass_phase);
}

TEST(PPPEnvOverridesTest, MadocaPromotedPathRetainsReleaseCycleOptOuts) {
    const PPPEnvOverrides overrides = PPPEnvOverrides::fromEnvironment();
    EXPECT_TRUE(overrides.madoca_early_window);
    EXPECT_TRUE(overrides.madoca_postfit_commit);
    EXPECT_TRUE(overrides.madoca_spike_guard);
}

TEST(PPPEnvOverridesTest, ClasArHeldMinimumDdRowsUsesStrictBoundedOverride) {
    ScopedEnvironmentVariable environment("GNSS_PPP_CLAS_AR_HELD_MIN_DD_ROWS");

    environment.clear();
    EXPECT_EQ(
        PPPEnvOverrides::fromEnvironment().clas_ar_held_minimum_dd_rows,
        4);

    environment.set("4");
    EXPECT_EQ(
        PPPEnvOverrides::fromEnvironment().clas_ar_held_minimum_dd_rows,
        4);

    for (const char* invalid :
         {"", "0", "1", "7", "-1", "4trailing", "invalid"}) {
        environment.set(invalid);
        EXPECT_EQ(
            PPPEnvOverrides::fromEnvironment().clas_ar_held_minimum_dd_rows,
            4)
            << "value=" << invalid;
    }
}

TEST(PPPEnvOverridesTest, ClasArHeldPublicationStreakUsesStrictBoundedOverride) {
    ScopedEnvironmentVariable environment(
        "GNSS_PPP_CLAS_AR_HELD_MAX_PUBLICATION_STREAK");

    environment.clear();
    EXPECT_EQ(PPPEnvOverrides::fromEnvironment()
                  .clas_ar_held_maximum_publication_streak,
              5);

    environment.set("5");
    EXPECT_EQ(PPPEnvOverrides::fromEnvironment()
                  .clas_ar_held_maximum_publication_streak,
              5);

    for (const char* invalid :
         {"", "0", "6", "-1", "5trailing", "invalid"}) {
        environment.set(invalid);
        EXPECT_EQ(PPPEnvOverrides::fromEnvironment()
                      .clas_ar_held_maximum_publication_streak,
                  5)
            << "value=" << invalid;
    }
}

TEST(NavigationSsrIodeSelection, DoesNotFallBackWhenGpsIodeIsUnavailable) {
    NavigationData navigation;
    const SatelliteId satellite(GNSSSystem::GPS, 8);
    const GNSSTime query_time(2300, 100000.0);

    Ephemeris available;
    available.satellite = satellite;
    available.toe = query_time - 60.0;
    available.toes = available.toe.tow;
    available.iode = 17;
    available.valid = true;
    navigation.addEphemeris(available);

    ASSERT_NE(navigation.getEphemeris(satellite, query_time), nullptr);
    EXPECT_EQ(navigation.getEphemeris(satellite, query_time, 18), nullptr);
}

TEST(NavigationSsrIodeSelection, SelectsTheExactGpsIodeInsteadOfNearestAge) {
    NavigationData navigation;
    const SatelliteId satellite(GNSSSystem::GPS, 8);
    const GNSSTime query_time(2300, 100000.0);

    Ephemeris nearest;
    nearest.satellite = satellite;
    nearest.toe = query_time - 30.0;
    nearest.toes = nearest.toe.tow;
    nearest.iode = 17;
    nearest.valid = true;
    navigation.addEphemeris(nearest);

    Ephemeris referenced = nearest;
    referenced.toe = query_time - 120.0;
    referenced.toes = referenced.toe.tow;
    referenced.iode = 18;
    navigation.addEphemeris(referenced);

    const Ephemeris* selected =
        navigation.getEphemeris(satellite, query_time, 18);
    ASSERT_NE(selected, nullptr);
    EXPECT_EQ(selected->iode, 18);
}

TEST(NavigationSsrIodeSelection, MatchesBeiDouIodeAgainstToeModuloCycle) {
    NavigationData navigation;
    const SatelliteId satellite(GNSSSystem::BeiDou, 19);
    const GNSSTime query_time(2300, 100000.0);

    Ephemeris referenced;
    referenced.satellite = satellite;
    referenced.toe = query_time - 60.0;
    referenced.toes = 100000.0;
    referenced.iode = 999;  // BeiDou AODE is not the Compact SSR IODE key.
    referenced.valid = true;
    navigation.addEphemeris(referenced);

    constexpr int matching_iode = 212;  // 100000 mod 2048 == (212 * 8) mod 2048
    ASSERT_NE(
        navigation.getEphemeris(satellite, query_time, matching_iode), nullptr);
    EXPECT_EQ(
        navigation.getEphemeris(satellite, query_time, matching_iode + 1), nullptr);
}

GNSSTime makeTime(int year, int month, int day, int hour, int minute, double second) {
    std::tm epoch_tm{};
    epoch_tm.tm_year = year - 1900;
    epoch_tm.tm_mon = month - 1;
    epoch_tm.tm_mday = day;
    epoch_tm.tm_hour = hour;
    epoch_tm.tm_min = minute;
    epoch_tm.tm_sec = static_cast<int>(std::floor(second));
#if defined(_WIN32)
    const time_t unix_seconds = _mkgmtime(&epoch_tm);
#else
    const time_t unix_seconds = timegm(&epoch_tm);
#endif
    const auto tp = std::chrono::system_clock::from_time_t(unix_seconds) +
        std::chrono::microseconds(
            static_cast<long long>(std::llround((second - std::floor(second)) * 1e6)));
    return GNSSTime::fromSystemTime(tp);
}

int dayOfYearFromTime(const GNSSTime& time) {
    const auto tp = time.toSystemTime();
    const std::time_t unix_time = std::chrono::system_clock::to_time_t(tp);
    const std::tm utc_tm = *gmtime(&unix_time);
    return utc_tm.tm_yday + 1;
}

double modeledPppTroposphereDelay(const Vector3d& receiver_position,
                                  double elevation,
                                  const GNSSTime& time) {
    double latitude_rad = 0.0;
    double longitude_rad = 0.0;
    double height_m = 0.0;
    ecef2geodetic(receiver_position, latitude_rad, longitude_rad, height_m);
    return models::modeledTroposphereDelayClimatology(
        latitude_rad,
        height_m,
        elevation,
        dayOfYearFromTime(time));
}

std::filesystem::path tempFilePath(const std::string& name) {
    return std::filesystem::temp_directory_path() / name;
}

void writeTextFile(const std::filesystem::path& path, const std::string& contents) {
    std::ofstream output(path);
    ASSERT_TRUE(output.is_open());
    output << contents;
    output.close();
}

void writeBinaryFile(const std::filesystem::path& path, const std::vector<uint8_t>& contents) {
    std::ofstream output(path, std::ios::binary);
    ASSERT_TRUE(output.is_open());
    output.write(reinterpret_cast<const char*>(contents.data()),
                 static_cast<std::streamsize>(contents.size()));
    output.close();
}

uint32_t crc24q(const uint8_t* data, size_t length) {
    static const uint32_t table[256] = {
        0x000000, 0x864CFB, 0x8AD50D, 0x0C99F6, 0x93E6E1, 0x15AA1A, 0x1933EC, 0x9F7F17,
        0xA18139, 0x27CDC2, 0x2B5434, 0xAD18CF, 0x3267D8, 0xB42B23, 0xB8B2D5, 0x3EFE2E,
        0xC54E89, 0x430272, 0x4F9B84, 0xC9D77F, 0x56A868, 0xD0E493, 0xDC7D65, 0x5A319E,
        0x64CFB0, 0xE2834B, 0xEE1ABD, 0x685646, 0xF72951, 0x7165AA, 0x7DFC5C, 0xFBB0A7,
        0x0CD1E9, 0x8A9D12, 0x8604E4, 0x00481F, 0x9F3708, 0x197BF3, 0x15E205, 0x93AEFE,
        0xAD50D0, 0x2B1C2B, 0x2785DD, 0xA1C926, 0x3EB631, 0xB8FACA, 0xB4633C, 0x322FC7,
        0xC99F60, 0x4FD39B, 0x434A6D, 0xC50696, 0x5A7981, 0xDC357A, 0xD0AC8C, 0x56E077,
        0x681E59, 0xEE52A2, 0xE2CB54, 0x6487AF, 0xFBF8B8, 0x7DB443, 0x712DB5, 0xF7614E,
        0x19A3D2, 0x9FEF29, 0x9376DF, 0x153A24, 0x8A4533, 0x0C09C8, 0x00903E, 0x86DCC5,
        0xB822EB, 0x3E6E10, 0x32F7E6, 0xB4BB1D, 0x2BC40A, 0xAD88F1, 0xA11107, 0x275DFC,
        0xDCED5B, 0x5AA1A0, 0x563856, 0xD074AD, 0x4F0BBA, 0xC94741, 0xC5DEB7, 0x43924C,
        0x7D6C62, 0xFB2099, 0xF7B96F, 0x71F594, 0xEE8A83, 0x68C678, 0x645F8E, 0xE21375,
        0x15723B, 0x933EC0, 0x9FA736, 0x19EBCD, 0x8694DA, 0x00D821, 0x0C41D7, 0x8A0D2C,
        0xB4F302, 0x32BFF9, 0x3E260F, 0xB86AF4, 0x2715E3, 0xA15918, 0xADC0EE, 0x2B8C15,
        0xD03CB2, 0x567049, 0x5AE9BF, 0xDCA544, 0x43DA53, 0xC596A8, 0xC90F5E, 0x4F43A5,
        0x71BD8B, 0xF7F170, 0xFB6886, 0x7D247D, 0xE25B6A, 0x641791, 0x688E67, 0xEEC29C,
        0x3347A4, 0xB50B5F, 0xB992A9, 0x3FDE52, 0xA0A145, 0x26EDBE, 0x2A7448, 0xAC38B3,
        0x92C69D, 0x148A66, 0x181390, 0x9E5F6B, 0x01207C, 0x876C87, 0x8BF571, 0x0DB98A,
        0xF6092D, 0x7045D6, 0x7CDC20, 0xFA90DB, 0x65EFCC, 0xE3A337, 0xEF3AC1, 0x69763A,
        0x578814, 0xD1C4EF, 0xDD5D19, 0x5B11E2, 0xC46EF5, 0x42220E, 0x4EBBF8, 0xC8F703,
        0x3F964D, 0xB9DAB6, 0xB54340, 0x330FBB, 0xAC70AC, 0x2A3C57, 0x26A5A1, 0xA0E95A,
        0x9E1774, 0x185B8F, 0x14C279, 0x928E82, 0x0DF195, 0x8BBD6E, 0x872498, 0x016863,
        0xFAD8C4, 0x7C943F, 0x700DC9, 0xF64132, 0x693E25, 0xEF72DE, 0xE3EB28, 0x65A7D3,
        0x5B59FD, 0xDD1506, 0xD18CF0, 0x57C00B, 0xC8BF1C, 0x4EF3E7, 0x426A11, 0xC426EA,
        0x2AE476, 0xACA88D, 0xA0317B, 0x267D80, 0xB90297, 0x3F4E6C, 0x33D79A, 0xB59B61,
        0x8B654F, 0x0D29B4, 0x01B042, 0x87FCB9, 0x1883AE, 0x9ECF55, 0x9256A3, 0x141A58,
        0xEFAAFF, 0x69E604, 0x657FF2, 0xE33309, 0x7C4C1E, 0xFA00E5, 0xF69913, 0x70D5E8,
        0x4E2BC6, 0xC8673D, 0xC4FECB, 0x42B230, 0xDDCD27, 0x5B81DC, 0x57182A, 0xD154D1,
        0x26359F, 0xA07964, 0xACE092, 0x2AAC69, 0xB5D37E, 0x339F85, 0x3F0673, 0xB94A88,
        0x87B4A6, 0x01F85D, 0x0D61AB, 0x8B2D50, 0x145247, 0x921EBC, 0x9E874A, 0x18CBB1,
        0xE37B16, 0x6537ED, 0x69AE1B, 0xEFE2E0, 0x709DF7, 0xF6D10C, 0xFA48FA, 0x7C0401,
        0x42FA2F, 0xC4B6D4, 0xC82F22, 0x4E63D9, 0xD11CCE, 0x575035, 0x5BC9C3, 0xDD8538
    };
    uint32_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        const uint8_t table_index = static_cast<uint8_t>(((crc >> 16) ^ data[i]) & 0xFFU);
        crc = (crc << 8) ^ table[table_index];
    }
    return crc & 0x00FFFFFFU;
}

void setUnsignedBits(std::vector<uint8_t>& data, int pos, int len, uint64_t value) {
    for (int i = 0; i < len; ++i) {
        const int bit_index = pos + len - 1 - i;
        const int byte_index = bit_index / 8;
        const int bit_in_byte = 7 - (bit_index % 8);
        const uint8_t mask = static_cast<uint8_t>(1U << bit_in_byte);
        if ((value >> i) & 0x01U) {
            data[byte_index] |= mask;
        } else {
            data[byte_index] &= static_cast<uint8_t>(~mask);
        }
    }
}

void setSignedBits(std::vector<uint8_t>& data, int pos, int len, int64_t value) {
    const uint64_t masked = static_cast<uint64_t>(value) & ((1ULL << len) - 1ULL);
    setUnsignedBits(data, pos, len, masked);
}

std::vector<uint8_t> buildRtcmFrame(const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> frame;
    frame.reserve(3 + payload.size() + 3);
    frame.push_back(0xD3);
    frame.push_back(static_cast<uint8_t>((payload.size() >> 8) & 0x03U));
    frame.push_back(static_cast<uint8_t>(payload.size() & 0xFFU));
    frame.insert(frame.end(), payload.begin(), payload.end());
    const uint32_t crc = crc24q(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>((crc >> 16) & 0xFFU));
    frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFU));
    frame.push_back(static_cast<uint8_t>(crc & 0xFFU));
    return frame;
}

Ephemeris makeBroadcastGpsEphemeris(uint8_t prn) {
    Ephemeris eph;
    eph.satellite = SatelliteId(GNSSSystem::GPS, prn);
    eph.week = static_cast<uint16_t>(GNSSTime::fromSystemTime(std::chrono::system_clock::now()).week);
    eph.toe = GNSSTime(eph.week, 345600.0);
    eph.toc = GNSSTime(eph.week, 345616.0);
    eph.toes = eph.toe.tow;
    eph.sqrt_a = 5153.79548931;
    eph.e = 0.0123456789;
    eph.i0 = 0.9599310886;
    eph.omega0 = 1.2345678901;
    eph.omega = -0.9876543210;
    eph.m0 = 0.4567890123;
    eph.delta_n = 4.56789e-09;
    eph.idot = -2.34567e-10;
    eph.i_dot = eph.idot;
    eph.omega_dot = -8.76543e-09;
    eph.cuc = -1.234567e-06;
    eph.cus = 2.345678e-06;
    eph.crc = 245.25;
    eph.crs = -88.75;
    eph.cic = 8.765432e-08;
    eph.cis = -7.654321e-08;
    eph.af0 = 2.345678e-04;
    eph.af1 = -4.567890e-12;
    eph.af2 = 0.0;
    eph.tgd = -1.2345678e-08;
    eph.ura = 2;
    eph.sv_accuracy = 4.85;
    eph.health = 0;
    eph.sv_health = 0.0;
    eph.iode = 77;
    eph.iodc = 301;
    eph.valid = true;
    return eph;
}

std::vector<uint8_t> buildGps1060CombinedFrame(uint8_t prn,
                                               uint32_t tow = 345600,
                                               uint8_t iode = 77,
                                               int32_t clock_c0_units = 1200) {
    constexpr int total_bits = 68 + 205;
    std::vector<uint8_t> payload((total_bits + 7) / 8U, 0);
    int bit = 0;
    setUnsignedBits(payload, bit, 12, 1060); bit += 12;
    setUnsignedBits(payload, bit, 20, tow); bit += 20;
    setUnsignedBits(payload, bit, 4, 2); bit += 4;
    setUnsignedBits(payload, bit, 1, 0); bit += 1;
    setUnsignedBits(payload, bit, 1, 1); bit += 1;
    setUnsignedBits(payload, bit, 4, 7); bit += 4;
    setUnsignedBits(payload, bit, 16, 21); bit += 16;
    setUnsignedBits(payload, bit, 4, 3); bit += 4;
    setUnsignedBits(payload, bit, 6, 1); bit += 6;
    setUnsignedBits(payload, bit, 6, prn); bit += 6;
    setUnsignedBits(payload, bit, 8, iode); bit += 8;
    setSignedBits(payload, bit, 22, 800); bit += 22;
    setSignedBits(payload, bit, 20, -100); bit += 20;
    setSignedBits(payload, bit, 20, 50); bit += 20;
    setSignedBits(payload, bit, 21, 0); bit += 21;
    setSignedBits(payload, bit, 19, 0); bit += 19;
    setSignedBits(payload, bit, 19, 0); bit += 19;
    setSignedBits(payload, bit, 22, clock_c0_units); bit += 22;
    setSignedBits(payload, bit, 21, 0); bit += 21;
    setSignedBits(payload, bit, 27, 0); bit += 27;
    return buildRtcmFrame(payload);
}

std::vector<uint8_t> buildGps1062HighRateClockFrame(uint8_t prn, int32_t high_rate_units) {
    constexpr int total_bits = 67 + 28;
    std::vector<uint8_t> payload((total_bits + 7) / 8U, 0);
    int bit = 0;
    setUnsignedBits(payload, bit, 12, 1062); bit += 12;
    setUnsignedBits(payload, bit, 20, 345600); bit += 20;
    setUnsignedBits(payload, bit, 4, 2); bit += 4;
    setUnsignedBits(payload, bit, 1, 0); bit += 1;
    setUnsignedBits(payload, bit, 4, 7); bit += 4;
    setUnsignedBits(payload, bit, 16, 21); bit += 16;
    setUnsignedBits(payload, bit, 4, 3); bit += 4;
    setUnsignedBits(payload, bit, 6, 1); bit += 6;
    setUnsignedBits(payload, bit, 6, prn); bit += 6;
    setSignedBits(payload, bit, 22, high_rate_units); bit += 22;
    return buildRtcmFrame(payload);
}

std::vector<uint8_t> buildGps1059CodeBiasFrame(
    uint8_t prn,
    const std::vector<std::pair<uint8_t, int32_t>>& biases_centimeters,
    uint32_t tow = 345600) {
    const int total_bits = 67 + 6 + 5 + 19 * static_cast<int>(biases_centimeters.size());
    std::vector<uint8_t> payload((total_bits + 7) / 8U, 0);
    int bit = 0;
    setUnsignedBits(payload, bit, 12, 1059); bit += 12;
    setUnsignedBits(payload, bit, 20, tow); bit += 20;
    setUnsignedBits(payload, bit, 4, 2); bit += 4;
    setUnsignedBits(payload, bit, 1, 0); bit += 1;
    setUnsignedBits(payload, bit, 4, 7); bit += 4;
    setUnsignedBits(payload, bit, 16, 21); bit += 16;
    setUnsignedBits(payload, bit, 4, 3); bit += 4;
    setUnsignedBits(payload, bit, 6, 1); bit += 6;
    setUnsignedBits(payload, bit, 6, prn); bit += 6;
    setUnsignedBits(payload, bit, 5, static_cast<uint32_t>(biases_centimeters.size())); bit += 5;
    for (const auto& [signal_id, bias_centimeters] : biases_centimeters) {
        setUnsignedBits(payload, bit, 5, signal_id); bit += 5;
        setSignedBits(payload, bit, 14, bias_centimeters); bit += 14;
    }
    return buildRtcmFrame(payload);
}

std::vector<uint8_t> buildGps1059CodeBiasFrame(uint8_t prn,
                                               uint8_t signal_id,
                                               int32_t bias_centimeters,
                                               uint32_t tow = 345600) {
    constexpr int total_bits = 67 + 6 + 5 + 19;
    std::vector<uint8_t> payload((total_bits + 7) / 8U, 0);
    int bit = 0;
    setUnsignedBits(payload, bit, 12, 1059); bit += 12;
    setUnsignedBits(payload, bit, 20, tow); bit += 20;
    setUnsignedBits(payload, bit, 4, 2); bit += 4;
    setUnsignedBits(payload, bit, 1, 0); bit += 1;
    setUnsignedBits(payload, bit, 4, 7); bit += 4;
    setUnsignedBits(payload, bit, 16, 21); bit += 16;
    setUnsignedBits(payload, bit, 4, 3); bit += 4;
    setUnsignedBits(payload, bit, 6, 1); bit += 6;
    setUnsignedBits(payload, bit, 6, prn); bit += 6;
    setUnsignedBits(payload, bit, 5, 1); bit += 5;
    setUnsignedBits(payload, bit, 5, signal_id); bit += 5;
    setSignedBits(payload, bit, 14, bias_centimeters); bit += 14;
    return buildRtcmFrame(payload);
}

std::vector<uint8_t> buildGps1061UraFrame(uint8_t prn, uint8_t ura_index) {
    constexpr int total_bits = 67 + 12;
    std::vector<uint8_t> payload((total_bits + 7) / 8U, 0);
    int bit = 0;
    setUnsignedBits(payload, bit, 12, 1061); bit += 12;
    setUnsignedBits(payload, bit, 20, 345600); bit += 20;
    setUnsignedBits(payload, bit, 4, 2); bit += 4;
    setUnsignedBits(payload, bit, 1, 0); bit += 1;
    setUnsignedBits(payload, bit, 4, 7); bit += 4;
    setUnsignedBits(payload, bit, 16, 21); bit += 16;
    setUnsignedBits(payload, bit, 4, 3); bit += 4;
    setUnsignedBits(payload, bit, 6, 1); bit += 6;
    setUnsignedBits(payload, bit, 6, prn); bit += 6;
    setUnsignedBits(payload, bit, 6, ura_index); bit += 6;
    return buildRtcmFrame(payload);
}

double mappingFunction(double elevation) {
    const double sin_elevation = std::max(std::sin(elevation), 0.1);
    return 1.001 / std::sqrt(0.002001 + sin_elevation * sin_elevation);
}

// Epochs (30 s apart, inside the 600 s synthetic SP3/CLK span) the static
// synthetic precise-product tests process before checking the float position.
// The satellites are fixed in ECEF and the observations noise-free, so the
// position information comes from the repeated code rows alone and the error
// falls roughly as 1/n (3.2 m after the first epoch, 1.05 m after 8, 0.57 m
// after 16) with one measurement update per epoch.
constexpr int kSyntheticPreciseEpochs = 16;

struct SyntheticSatellite {
    SatelliteId id;
    Vector3d position;
};

std::vector<SyntheticSatellite> makeSyntheticSatellites(const Vector3d& receiver_position) {
    double lat = 0.0;
    double lon = 0.0;
    double h = 0.0;
    ecef2geodetic(receiver_position, lat, lon, h);

    struct LookAngle {
        double azimuth_deg;
        double elevation_deg;
    };

    const std::vector<LookAngle> look_angles = {
        {0.0, 55.0},
        {60.0, 48.0},
        {120.0, 62.0},
        {180.0, 43.0},
        {240.0, 68.0},
        {300.0, 37.0},
    };

    std::vector<SyntheticSatellite> satellites;
    const double range_m = 26'500'000.0;
    for (size_t i = 0; i < look_angles.size(); ++i) {
        const double az = look_angles[i].azimuth_deg * M_PI / 180.0;
        const double el = look_angles[i].elevation_deg * M_PI / 180.0;
        const double horizontal = range_m * std::cos(el);
        const Vector3d enu(
            horizontal * std::sin(az),
            horizontal * std::cos(az),
            range_m * std::sin(el));
        satellites.push_back({
            SatelliteId(GNSSSystem::GPS, static_cast<uint8_t>(i + 1)),
            receiver_position + enu2ecef(enu, lat, lon),
        });
    }
    return satellites;
}

ObservationData makeSyntheticEpoch(const GNSSTime& time,
                                   const Vector3d& true_receiver_position,
                                   const Vector3d& approximate_receiver_position,
                                   const std::vector<SyntheticSatellite>& satellites) {
    NavigationData nav;
    ObservationData epoch(time);
    epoch.receiver_position = approximate_receiver_position;

    for (const auto& satellite : satellites) {
        const auto geometry = nav.calculateGeometry(true_receiver_position, satellite.position);
        const double pseudorange = geodist(satellite.position, true_receiver_position);
        const double trop_delay = modeledPppTroposphereDelay(
            true_receiver_position,
            geometry.elevation,
            time);

        Observation l1(satellite.id, SignalType::GPS_L1CA);
        l1.valid = true;
        l1.has_pseudorange = true;
        l1.has_carrier_phase = true;
        l1.pseudorange = pseudorange + trop_delay;
        l1.carrier_phase = (pseudorange + trop_delay) / constants::GPS_L1_WAVELENGTH;
        l1.snr = 48.0;
        epoch.addObservation(l1);

        Observation l2(satellite.id, SignalType::GPS_L2C);
        l2.valid = true;
        l2.has_pseudorange = true;
        l2.has_carrier_phase = true;
        l2.pseudorange = pseudorange + trop_delay;
        l2.carrier_phase = (pseudorange + trop_delay) / constants::GPS_L2_WAVELENGTH;
        l2.snr = 45.0;
        epoch.addObservation(l2);
    }

    return epoch;
}

double ionosphereDelayMetersForFrequency(double frequency_hz, double stec_tecu) {
    return 40.3e16 * stec_tecu / (frequency_hz * frequency_hz);
}

ObservationData makeSyntheticEpochWithAtmosphericBiases(
    const GNSSTime& time,
    const Vector3d& true_receiver_position,
    const Vector3d& approximate_receiver_position,
    const std::vector<SyntheticSatellite>& satellites,
    double zenith_trop_delay_m,
    double stec_base_tecu) {
    NavigationData nav;
    ObservationData epoch(time);
    epoch.receiver_position = approximate_receiver_position;

    for (const auto& satellite : satellites) {
        const auto geometry = nav.calculateGeometry(true_receiver_position, satellite.position);
        const double range_m = geodist(satellite.position, true_receiver_position);
        const double trop_delay_m =
            modeledPppTroposphereDelay(true_receiver_position, geometry.elevation, time) +
            zenith_trop_delay_m * mappingFunction(geometry.elevation);
        const double stec_tecu = stec_base_tecu + 0.5 * static_cast<double>(satellite.id.prn);
        const double l1_iono_m =
            ionosphereDelayMetersForFrequency(constants::GPS_L1_FREQ, stec_tecu);
        const double l2_iono_m =
            ionosphereDelayMetersForFrequency(constants::GPS_L2_FREQ, stec_tecu);

        Observation l1(satellite.id, SignalType::GPS_L1CA);
        l1.valid = true;
        l1.has_pseudorange = true;
        l1.has_carrier_phase = true;
        l1.pseudorange = range_m + trop_delay_m + l1_iono_m;
        l1.carrier_phase = (range_m + trop_delay_m - l1_iono_m) / constants::GPS_L1_WAVELENGTH;
        l1.snr = 48.0;
        epoch.addObservation(l1);

        Observation l2(satellite.id, SignalType::GPS_L2C);
        l2.valid = true;
        l2.has_pseudorange = true;
        l2.has_carrier_phase = true;
        l2.pseudorange = range_m + trop_delay_m + l2_iono_m;
        l2.carrier_phase = (range_m + trop_delay_m - l2_iono_m) / constants::GPS_L2_WAVELENGTH;
        l2.snr = 45.0;
        epoch.addObservation(l2);
    }

    return epoch;
}

std::string buildAtmosphericSsrText(const std::vector<SyntheticSatellite>& satellites,
                                    const Vector3d& true_receiver_position,
                                    const GNSSTime& time,
                                    double zenith_trop_delay_m,
                                    double stec_base_tecu) {
    NavigationData nav;
    std::ostringstream text;
    text << "# week,tow,sat,dx,dy,dz,dclock_m[,atmos_<name>=<value>...]\n";
    for (const auto& satellite : satellites) {
        const auto geometry = nav.calculateGeometry(true_receiver_position, satellite.position);
        const double trop_delay_m = zenith_trop_delay_m * mappingFunction(geometry.elevation);
        const double stec_tecu = stec_base_tecu + 0.5 * static_cast<double>(satellite.id.prn);
        text << time.week << "," << time.tow << "," << satellite.id.toString()
             << ",0.0,0.0,0.0,0.0"
             << ",atmos_trop_t00_m=" << std::fixed << std::setprecision(6) << trop_delay_m
             << ",atmos_stec_c00_tecu:" << satellite.id.toString() << "="
             << std::fixed << std::setprecision(6) << stec_tecu << "\n";
    }
    return text.str();
}

std::string buildSp3Text(const std::vector<SyntheticSatellite>& satellites,
                         const GNSSTime& first_time,
                         const GNSSTime& second_time) {
    auto toCalendar = [](const GNSSTime& time) {
        const auto tp = time.toSystemTime();
        const std::time_t unix_time = std::chrono::system_clock::to_time_t(tp);
        std::tm utc_tm = *gmtime(&unix_time);
        const auto micros = std::chrono::duration_cast<std::chrono::microseconds>(
            tp.time_since_epoch()).count() % 1'000'000;
        char buffer[64];
        std::snprintf(
            buffer,
            sizeof(buffer),
            "*  %04d %02d %02d %02d %02d %011.8f\n",
            utc_tm.tm_year + 1900,
            utc_tm.tm_mon + 1,
            utc_tm.tm_mday,
            utc_tm.tm_hour,
            utc_tm.tm_min,
            static_cast<double>(utc_tm.tm_sec) + static_cast<double>(micros) * 1e-6);
        return std::string(buffer);
    };

    std::string text;
    text += toCalendar(first_time);
    for (const auto& satellite : satellites) {
        char line[160];
        std::snprintf(
            line,
            sizeof(line),
            "P%s %14.6f %14.6f %14.6f %14.6f\n",
            satellite.id.toString().c_str(),
            satellite.position.x() / 1000.0,
            satellite.position.y() / 1000.0,
            satellite.position.z() / 1000.0,
            0.0);
        text += line;
    }
    text += toCalendar(second_time);
    for (const auto& satellite : satellites) {
        char line[160];
        std::snprintf(
            line,
            sizeof(line),
            "P%s %14.6f %14.6f %14.6f %14.6f\n",
            satellite.id.toString().c_str(),
            satellite.position.x() / 1000.0,
            satellite.position.y() / 1000.0,
            satellite.position.z() / 1000.0,
            0.0);
        text += line;
    }
    return text;
}

std::string buildClockText(const std::vector<SyntheticSatellite>& satellites,
                           const GNSSTime& first_time,
                           const GNSSTime& second_time) {
    auto toCalendarFields = [](const GNSSTime& time) {
        const auto tp = time.toSystemTime();
        const std::time_t unix_time = std::chrono::system_clock::to_time_t(tp);
        std::tm utc_tm = *gmtime(&unix_time);
        const auto micros = std::chrono::duration_cast<std::chrono::microseconds>(
            tp.time_since_epoch()).count() % 1'000'000;
        char buffer[64];
        std::snprintf(
            buffer,
            sizeof(buffer),
            "%04d %02d %02d %02d %02d %011.8f",
            utc_tm.tm_year + 1900,
            utc_tm.tm_mon + 1,
            utc_tm.tm_mday,
            utc_tm.tm_hour,
            utc_tm.tm_min,
            static_cast<double>(utc_tm.tm_sec) + static_cast<double>(micros) * 1e-6);
        return std::string(buffer);
    };

    std::string text = "     3.00           C                   RINEX VERSION / TYPE\n";
    text += "END OF HEADER\n";
    const std::array<GNSSTime, 2> epochs = {first_time, second_time};
    for (const auto& epoch : epochs) {
        for (const auto& satellite : satellites) {
            text += "AS " + satellite.id.toString() + " " + toCalendarFields(epoch) +
                "  2  0.000000000000E+00  1.000000000000E-12\n";
        }
    }
    return text;
}

std::string buildSimpleReceiverAntexText(const std::string& antenna_type,
                                         double l1_north_mm,
                                         double l1_east_mm,
                                         double l1_up_mm,
                                         double l2_north_mm,
                                         double l2_east_mm,
                                         double l2_up_mm) {
    std::ostringstream text;
    text << std::left << std::setw(60) << "     1.4            M                                       "
         << "ANTEX VERSION / SYST\n";
    text << std::left << std::setw(60) << ""
         << "START OF ANTENNA\n";
    std::ostringstream type_line;
    type_line << std::left << std::setw(20) << antenna_type << std::setw(20) << "NONE";
    text << std::left << std::setw(60) << type_line.str()
         << "TYPE / SERIAL NO\n";
    text << std::left << std::setw(60) << "     2"
         << "# OF FREQUENCIES\n";
    text << std::left << std::setw(60) << "   G01"
         << "START OF FREQUENCY\n";
    {
        std::ostringstream offsets;
        offsets << std::fixed << std::setprecision(1)
                << std::setw(10) << l1_north_mm
                << std::setw(10) << l1_east_mm
                << std::setw(10) << l1_up_mm;
        text << std::left << std::setw(60) << offsets.str()
             << "NORTH / EAST / UP\n";
    }
    text << std::left << std::setw(60) << ""
         << "END OF FREQUENCY\n";
    text << std::left << std::setw(60) << "   G02"
         << "START OF FREQUENCY\n";
    {
        std::ostringstream offsets;
        offsets << std::fixed << std::setprecision(1)
                << std::setw(10) << l2_north_mm
                << std::setw(10) << l2_east_mm
                << std::setw(10) << l2_up_mm;
        text << std::left << std::setw(60) << offsets.str()
             << "NORTH / EAST / UP\n";
    }
    text << std::left << std::setw(60) << ""
         << "END OF FREQUENCY\n";
    text << std::left << std::setw(60) << ""
         << "END OF ANTENNA\n";
    return text.str();
}

std::string buildSimpleBlqText(const std::string& station_name,
                               double up_amplitude_m,
                               double west_amplitude_m,
                               double south_amplitude_m) {
    auto rowText = [](double first_value) {
        std::ostringstream row;
        row << std::fixed << std::setprecision(6) << std::setw(10) << first_value;
        for (int i = 1; i < 11; ++i) {
            row << std::setw(10) << 0.0;
        }
        return row.str();
    };

    std::ostringstream text;
    text << "$$ Synthetic BLQ coefficients\n";
    text << station_name << "\n";
    text << rowText(up_amplitude_m) << "\n";
    text << rowText(west_amplitude_m) << "\n";
    text << rowText(south_amplitude_m) << "\n";
    text << rowText(0.0) << "\n";
    text << rowText(0.0) << "\n";
    text << rowText(0.0) << "\n";
    return text.str();
}

}  // namespace

TEST(PPPTest, NiellHydrostaticMappingTracksHeightAndSeason) {
    constexpr double latitude_rad = 45.0 * M_PI / 180.0;
    constexpr double elevation_rad = 10.0 * M_PI / 180.0;
    const double low_height_mapping =
        models::niellHydrostaticMapping(latitude_rad, 0.0, elevation_rad, 15);
    const double high_height_mapping =
        models::niellHydrostaticMapping(latitude_rad, 2500.0, elevation_rad, 15);
    const double summer_mapping =
        models::niellHydrostaticMapping(latitude_rad, 0.0, elevation_rad, 200);
    const double wet_mapping = models::niellWetMapping(latitude_rad, elevation_rad);
    const double legacy_mapping =
        1.001 / std::sqrt(0.002001 + std::pow(std::sin(elevation_rad), 2));

    EXPECT_GT(low_height_mapping, 1.0);
    EXPECT_GT(wet_mapping, 1.0);
    EXPECT_GT(high_height_mapping, low_height_mapping);
    EXPECT_GT(std::abs(low_height_mapping - summer_mapping), 1e-4);
    EXPECT_LT(low_height_mapping, legacy_mapping);
}

TEST(PPPTest, ZenithTroposphereClimatologyTracksLatitudeSeasonAndHeight) {
    constexpr double tropical_lat_rad = 15.0 * M_PI / 180.0;
    constexpr double mid_lat_rad = 45.0 * M_PI / 180.0;
    constexpr double polar_lat_rad = 75.0 * M_PI / 180.0;

    const auto tropical =
        models::estimateZenithTroposphereClimatology(tropical_lat_rad, 0.0, 30);
    const auto mid_winter =
        models::estimateZenithTroposphereClimatology(mid_lat_rad, 0.0, 20);
    const auto mid_summer =
        models::estimateZenithTroposphereClimatology(mid_lat_rad, 0.0, 200);
    const auto mountain =
        models::estimateZenithTroposphereClimatology(mid_lat_rad, 2500.0, 20);
    const auto polar =
        models::estimateZenithTroposphereClimatology(polar_lat_rad, 0.0, 20);

    EXPECT_GT(tropical.totalDelayMeters(), 2.0);
    EXPECT_GT(tropical.wet_delay_m, polar.wet_delay_m);
    EXPECT_GT(mid_winter.totalDelayMeters(), mountain.totalDelayMeters());
    EXPECT_GT(std::abs(mid_winter.wet_delay_m - mid_summer.wet_delay_m), 0.01);
    EXPECT_GT(mid_winter.hydrostatic_delay_m, 2.0);
    EXPECT_GT(mid_winter.temperature_k, mountain.temperature_k);
}

TEST(PPPTest, ModeledTroposphereDelayClimatologyUsesSeparateHydroAndWetMappings) {
    constexpr double latitude_rad = 35.0 * M_PI / 180.0;
    constexpr double height_m = 420.0;
    constexpr int day_of_year = 84;
    constexpr double low_elevation = 12.0 * M_PI / 180.0;
    constexpr double high_elevation = 68.0 * M_PI / 180.0;

    const auto zenith =
        models::estimateZenithTroposphereClimatology(latitude_rad, height_m, day_of_year);
    const double low_delay = models::modeledTroposphereDelayClimatology(
        latitude_rad, height_m, low_elevation, day_of_year);
    const double high_delay = models::modeledTroposphereDelayClimatology(
        latitude_rad, height_m, high_elevation, day_of_year);

    const double low_hydro_mapping =
        models::niellHydrostaticMapping(latitude_rad, height_m, low_elevation, day_of_year);
    const double low_wet_mapping = models::niellWetMapping(latitude_rad, low_elevation);
    const double blended_low_delay =
        0.5 * (low_hydro_mapping + low_wet_mapping) * zenith.totalDelayMeters();

    EXPECT_GT(low_delay, high_delay);
    EXPECT_GT(low_delay, zenith.totalDelayMeters());
    EXPECT_NEAR(
        low_delay,
        zenith.hydrostatic_delay_m * low_hydro_mapping +
            zenith.wet_delay_m * low_wet_mapping,
        1e-9);
    EXPECT_GT(std::abs(low_delay - blended_low_delay), 1e-3);
}

TEST(PPPTest, SolidEarthTidesChangeSyntheticPrecisePppSolutionWithoutBreakingIt) {
    const auto sp3_path = tempFilePath("libgnss_ppp_tides_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_tides_test.clk");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);

    const Vector3d true_receiver_position =
        geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 45.0);
    const Vector3d approximate_receiver_position =
        true_receiver_position + Vector3d(8.0, -5.0, 3.0);
    const auto satellites = makeSyntheticSatellites(true_receiver_position);

    const GNSSTime first_time = makeTime(2026, 3, 26, 6, 0, 0.0);
    const GNSSTime last_precise_time = first_time + 600.0;
    writeTextFile(sp3_path, buildSp3Text(satellites, first_time, last_precise_time));
    writeTextFile(clk_path, buildClockText(satellites, first_time, last_precise_time));

    PPPProcessor::PPPConfig base_config;
    base_config.use_precise_orbits = true;
    base_config.use_precise_clocks = true;
    base_config.orbit_file_path = sp3_path.string();
    base_config.clock_file_path = clk_path.string();
    base_config.convergence_min_epochs = 5;
    base_config.convergence_threshold_horizontal = 0.2;
    base_config.estimate_troposphere = false;
    base_config.enable_ambiguity_resolution = false;
    base_config.kinematic_mode = false;
    base_config.apply_ocean_loading = false;

    PPPProcessor::PPPConfig tides_on_config = base_config;
    tides_on_config.apply_solid_earth_tides = true;
    PPPProcessor::PPPConfig tides_off_config = base_config;
    tides_off_config.apply_solid_earth_tides = false;

    PPPProcessor tides_on_processor(tides_on_config);
    PPPProcessor tides_off_processor(tides_off_config);

    ProcessorConfig processor_config;
    processor_config.mode = PositioningMode::PPP;
    processor_config.min_satellites = 4;
    processor_config.use_precise_orbits = true;
    processor_config.use_precise_clocks = true;
    processor_config.orbit_file_path = sp3_path.string();
    processor_config.clock_file_path = clk_path.string();
    ASSERT_TRUE(tides_on_processor.initialize(processor_config));
    ASSERT_TRUE(tides_off_processor.initialize(processor_config));

    NavigationData nav_data;
    PositionSolution tides_on_solution;
    PositionSolution tides_off_solution;
    for (int i = 0; i < kSyntheticPreciseEpochs; ++i) {
        const ObservationData epoch = makeSyntheticEpoch(
            first_time + 30.0 * static_cast<double>(i),
            true_receiver_position,
            approximate_receiver_position,
            satellites);
        tides_on_solution = tides_on_processor.processEpoch(epoch, nav_data);
        tides_off_solution = tides_off_processor.processEpoch(epoch, nav_data);
    }

    ASSERT_TRUE(tides_on_solution.isValid());
    ASSERT_TRUE(tides_off_solution.isValid());
    EXPECT_LT((tides_on_solution.position_ecef - true_receiver_position).norm(), 1.0);
    EXPECT_LT((tides_off_solution.position_ecef - true_receiver_position).norm(), 1.0);

    const double position_delta_m =
        (tides_on_solution.position_ecef - tides_off_solution.position_ecef).norm();
    EXPECT_GT(position_delta_m, 1e-4);
    EXPECT_LT(position_delta_m, 0.5);

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
}

TEST(PPPTest, IersSolidTideOptInDispatchProducesDistinctSolution) {
    // Phase C-1 dispatch test: with `apply_solid_earth_tides = true`,
    // toggling `use_iers_solid_tide` between false (legacy Step-1
    // body-tide approximation) and true (IERS Conventions 2010
    // Step-1+Step-2 Dehant via libgnss::iers::solidEarthTideDisplacement)
    // must produce two distinct converged solutions, both close to
    // the true receiver position. This proves the dispatcher picks
    // different code paths and that neither path is broken.
    const auto sp3_path = tempFilePath("libgnss_ppp_iers_tide_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_iers_tide_test.clk");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);

    const Vector3d true_receiver_position =
        geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 45.0);
    const Vector3d approximate_receiver_position =
        true_receiver_position + Vector3d(8.0, -5.0, 3.0);
    const auto satellites = makeSyntheticSatellites(true_receiver_position);

    const GNSSTime first_time = makeTime(2026, 3, 26, 6, 0, 0.0);
    const GNSSTime last_precise_time = first_time + 600.0;
    writeTextFile(sp3_path, buildSp3Text(satellites, first_time, last_precise_time));
    writeTextFile(clk_path, buildClockText(satellites, first_time, last_precise_time));

    PPPProcessor::PPPConfig base_config;
    base_config.use_precise_orbits = true;
    base_config.use_precise_clocks = true;
    base_config.orbit_file_path = sp3_path.string();
    base_config.clock_file_path = clk_path.string();
    base_config.convergence_min_epochs = 5;
    base_config.convergence_threshold_horizontal = 0.2;
    base_config.estimate_troposphere = false;
    base_config.enable_ambiguity_resolution = false;
    base_config.kinematic_mode = false;
    base_config.apply_ocean_loading = false;
    base_config.apply_solid_earth_tides = true;

    PPPProcessor::PPPConfig legacy_config = base_config;
    legacy_config.use_iers_solid_tide = false;
    PPPProcessor::PPPConfig iers_config = base_config;
    iers_config.use_iers_solid_tide = true;

    PPPProcessor legacy_processor(legacy_config);
    PPPProcessor iers_processor(iers_config);

    ProcessorConfig processor_config;
    processor_config.mode = PositioningMode::PPP;
    processor_config.min_satellites = 4;
    processor_config.use_precise_orbits = true;
    processor_config.use_precise_clocks = true;
    processor_config.orbit_file_path = sp3_path.string();
    processor_config.clock_file_path = clk_path.string();
    ASSERT_TRUE(legacy_processor.initialize(processor_config));
    ASSERT_TRUE(iers_processor.initialize(processor_config));

    NavigationData nav_data;
    PositionSolution legacy_solution;
    PositionSolution iers_solution;
    for (int i = 0; i < kSyntheticPreciseEpochs; ++i) {
        const ObservationData epoch = makeSyntheticEpoch(
            first_time + 30.0 * static_cast<double>(i),
            true_receiver_position,
            approximate_receiver_position,
            satellites);
        legacy_solution = legacy_processor.processEpoch(epoch, nav_data);
        iers_solution   = iers_processor.processEpoch(epoch, nav_data);
    }

    ASSERT_TRUE(legacy_solution.isValid());
    ASSERT_TRUE(iers_solution.isValid());
    // Both paths should converge to within 1 m of truth — neither is
    // catastrophically wrong.
    EXPECT_LT((legacy_solution.position_ecef - true_receiver_position).norm(), 1.0);
    EXPECT_LT((iers_solution.position_ecef - true_receiver_position).norm(), 1.0);

    // The two solutions must differ — if they don't, the dispatch is
    // not actually picking different code paths. The tide model
    // difference at any single epoch is a few mm to a few cm; we
    // require non-zero separation but bound it loosely.
    const double position_delta_m =
        (legacy_solution.position_ecef - iers_solution.position_ecef).norm();
    EXPECT_GT(position_delta_m, 1e-5);
    EXPECT_LT(position_delta_m, 0.5);

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
}

TEST(PPPTest, ReceiverAntexPcoChangesSyntheticPrecisePppSolutionWithoutBreakingIt) {
    const auto sp3_path = tempFilePath("libgnss_ppp_antex_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_antex_test.clk");
    const auto antex_path = tempFilePath("libgnss_ppp_antex_test.atx");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
    std::filesystem::remove(antex_path);

    const Vector3d true_receiver_position =
        geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 45.0);
    const Vector3d approximate_receiver_position =
        true_receiver_position + Vector3d(8.0, -5.0, 3.0);
    const auto satellites = makeSyntheticSatellites(true_receiver_position);

    const GNSSTime first_time = makeTime(2026, 3, 26, 7, 0, 0.0);
    const GNSSTime last_precise_time = first_time + 600.0;
    writeTextFile(sp3_path, buildSp3Text(satellites, first_time, last_precise_time));
    writeTextFile(clk_path, buildClockText(satellites, first_time, last_precise_time));
    writeTextFile(
        antex_path,
        buildSimpleReceiverAntexText("TEST_ANTENNA", 2.0, -1.0, 80.0, 4.0, -2.0, 110.0));

    PPPProcessor::PPPConfig base_config;
    base_config.use_precise_orbits = true;
    base_config.use_precise_clocks = true;
    base_config.orbit_file_path = sp3_path.string();
    base_config.clock_file_path = clk_path.string();
    base_config.convergence_min_epochs = 5;
    base_config.convergence_threshold_horizontal = 0.2;
    base_config.estimate_troposphere = false;
    base_config.enable_ambiguity_resolution = false;
    base_config.kinematic_mode = false;

    PPPProcessor::PPPConfig plain_config = base_config;
    PPPProcessor::PPPConfig antex_config = base_config;
    antex_config.antex_file_path = antex_path.string();
    antex_config.receiver_antenna_type = "TEST_ANTENNA";
    antex_config.receiver_antenna_delta_enu = Vector3d(0.02, -0.01, 0.25);

    PPPProcessor plain_processor(plain_config);
    PPPProcessor antex_processor(antex_config);

    ProcessorConfig processor_config;
    processor_config.mode = PositioningMode::PPP;
    processor_config.min_satellites = 4;
    processor_config.use_precise_orbits = true;
    processor_config.use_precise_clocks = true;
    processor_config.orbit_file_path = sp3_path.string();
    processor_config.clock_file_path = clk_path.string();
    ASSERT_TRUE(plain_processor.initialize(processor_config));
    ASSERT_TRUE(antex_processor.initialize(processor_config));

    NavigationData nav_data;
    PositionSolution plain_solution;
    PositionSolution antex_solution;
    for (int i = 0; i < kSyntheticPreciseEpochs; ++i) {
        const ObservationData epoch = makeSyntheticEpoch(
            first_time + 30.0 * static_cast<double>(i),
            true_receiver_position,
            approximate_receiver_position,
            satellites);
        plain_solution = plain_processor.processEpoch(epoch, nav_data);
        antex_solution = antex_processor.processEpoch(epoch, nav_data);
    }

    ASSERT_TRUE(plain_solution.isValid());
    ASSERT_TRUE(antex_solution.isValid());
    EXPECT_LT((plain_solution.position_ecef - true_receiver_position).norm(), 1.0);
    EXPECT_LT((antex_solution.position_ecef - true_receiver_position).norm(), 1.0);
    const double position_delta_m =
        (plain_solution.position_ecef - antex_solution.position_ecef).norm();
    EXPECT_GT(position_delta_m, 1e-4);
    EXPECT_LT(position_delta_m, 1.0);

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
    std::filesystem::remove(antex_path);
}

TEST(PPPTest, OceanLoadingCoefficientsChangeSyntheticPrecisePppSolutionWithoutBreakingIt) {
    const auto sp3_path = tempFilePath("libgnss_ppp_blq_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_blq_test.clk");
    const auto blq_path = tempFilePath("libgnss_ppp_blq_test.blq");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
    std::filesystem::remove(blq_path);

    const Vector3d true_receiver_position =
        geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 45.0);
    const Vector3d approximate_receiver_position =
        true_receiver_position + Vector3d(8.0, -5.0, 3.0);
    const auto satellites = makeSyntheticSatellites(true_receiver_position);

    const GNSSTime first_time = makeTime(2026, 3, 26, 8, 0, 0.0);
    const GNSSTime last_precise_time = first_time + 600.0;
    writeTextFile(sp3_path, buildSp3Text(satellites, first_time, last_precise_time));
    writeTextFile(clk_path, buildClockText(satellites, first_time, last_precise_time));
    writeTextFile(blq_path, buildSimpleBlqText("TESTMARK", 0.008, 0.003, 0.002));

    PPPProcessor::PPPConfig base_config;
    base_config.use_precise_orbits = true;
    base_config.use_precise_clocks = true;
    base_config.orbit_file_path = sp3_path.string();
    base_config.clock_file_path = clk_path.string();
    base_config.convergence_min_epochs = 5;
    base_config.convergence_threshold_horizontal = 0.2;
    base_config.estimate_troposphere = false;
    base_config.enable_ambiguity_resolution = false;
    base_config.kinematic_mode = false;
    base_config.apply_solid_earth_tides = false;
    base_config.apply_ocean_loading = false;

    PPPProcessor::PPPConfig blq_config = base_config;
    blq_config.apply_ocean_loading = true;
    blq_config.ocean_loading_file_path = blq_path.string();
    blq_config.ocean_loading_station_name = "TESTMARK";

    PPPProcessor base_processor(base_config);
    PPPProcessor blq_processor(blq_config);

    ProcessorConfig processor_config;
    processor_config.mode = PositioningMode::PPP;
    processor_config.min_satellites = 4;
    processor_config.use_precise_orbits = true;
    processor_config.use_precise_clocks = true;
    processor_config.orbit_file_path = sp3_path.string();
    processor_config.clock_file_path = clk_path.string();
    ASSERT_TRUE(base_processor.initialize(processor_config));
    ASSERT_TRUE(blq_processor.initialize(processor_config));

    NavigationData nav_data;
    PositionSolution base_solution;
    PositionSolution blq_solution;
    for (int i = 0; i < kSyntheticPreciseEpochs; ++i) {
        const ObservationData epoch = makeSyntheticEpoch(
            first_time + 30.0 * static_cast<double>(i),
            true_receiver_position,
            approximate_receiver_position,
            satellites);
        base_solution = base_processor.processEpoch(epoch, nav_data);
        blq_solution = blq_processor.processEpoch(epoch, nav_data);
    }

    ASSERT_TRUE(base_solution.isValid());
    ASSERT_TRUE(blq_solution.isValid());
    EXPECT_LT((base_solution.position_ecef - true_receiver_position).norm(), 1.0);
    EXPECT_LT((blq_solution.position_ecef - true_receiver_position).norm(), 1.0);
    const double position_delta_m =
        (base_solution.position_ecef - blq_solution.position_ecef).norm();
    EXPECT_GT(position_delta_m, 1e-5);
    EXPECT_LT(position_delta_m, 0.5);

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
    std::filesystem::remove(blq_path);
}

TEST(PPPTest, PreciseProductsLoadSp3AndClockAndInterpolateMidpoint) {
    const auto sp3_path = tempFilePath("libgnss_ppp_precise_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_precise_test.clk");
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

    PreciseProducts precise_products;
    ASSERT_TRUE(precise_products.loadSP3File(sp3_path.string()));
    ASSERT_TRUE(precise_products.loadClockFile(clk_path.string()));

    Vector3d position = Vector3d::Zero();
    Vector3d velocity = Vector3d::Zero();
    double clock_bias = 0.0;
    double clock_drift = 0.0;
    const GNSSTime midpoint = makeTime(2026, 3, 26, 0, 7, 30.0);
    ASSERT_TRUE(precise_products.interpolateOrbitClock(
        SatelliteId(GNSSSystem::GPS, 1), midpoint, position, velocity, clock_bias, clock_drift));

    EXPECT_NEAR(position.x(), 20'200'750.0, 1e-3);
    EXPECT_NEAR(position.y(), 14'000'750.0, 1e-3);
    EXPECT_NEAR(position.z(), 21'700'750.0, 1e-3);
    EXPECT_NEAR(clock_bias, 1.73e-4, 1e-12);
    EXPECT_NEAR(velocity.norm(), std::sqrt(3.0) * (1500.0 / 900.0), 1e-6);

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
}

TEST(PPPTest, PreciseProductsDoNotExtrapolateTheOrbitBeyondItsSamples) {
    // IGS final orbits end at 23:45: a polynomial through the last samples
    // is metres off within minutes after it, so no orbit is given there.
    const auto sp3_path = tempFilePath("libgnss_ppp_precise_span_test.sp3");
    std::filesystem::remove(sp3_path);
    std::string sp3_text;
    for (int index = 0; index < 4; ++index) {
        char line[128];
        std::snprintf(line, sizeof(line), "*  2026 03 26 23 %02d 00.00000000\n", 15 * index);
        sp3_text += line;
        std::snprintf(line, sizeof(line),
                      "PG01 %14.6f   14000.000000   21700.000000       123.000000\n",
                      20200.0 + 1.5 * index);
        sp3_text += line;
    }
    writeTextFile(sp3_path, sp3_text);

    PreciseProducts precise_products;
    ASSERT_TRUE(precise_products.loadSP3File(sp3_path.string()));

    const SatelliteId satellite(GNSSSystem::GPS, 1);
    Vector3d position = Vector3d::Zero();
    Vector3d velocity = Vector3d::Zero();
    double clock_bias = 0.0;
    double clock_drift = 0.0;
    EXPECT_TRUE(precise_products.interpolateOrbitClock(
        satellite, makeTime(2026, 3, 26, 23, 45, 0.0), position, velocity, clock_bias, clock_drift));
    EXPECT_NEAR(position.x(), 20'204'500.0, 1e-3);
    EXPECT_TRUE(precise_products.interpolateOrbitClock(
        satellite, makeTime(2026, 3, 26, 23, 0, 0.0), position, velocity, clock_bias, clock_drift));
    EXPECT_FALSE(precise_products.interpolateOrbitClock(
        satellite, makeTime(2026, 3, 26, 23, 45, 30.0), position, velocity, clock_bias, clock_drift));
    EXPECT_FALSE(precise_products.interpolateOrbitClock(
        satellite, makeTime(2026, 3, 26, 22, 59, 30.0), position, velocity, clock_bias, clock_drift));

    std::filesystem::remove(sp3_path);
}

TEST(PPPTest, PreciseProductsInterpolateAtClockOnlyTimestampUsesSP3Bracket) {
    // Reproduces the silent SP3+CLK aliasing bug (2026-05-09): when the query
    // time lands exactly on a CLK-only entry (added at 30 s spacing for IGS
    // CLK files) that does not coincide with an SP3 epoch (15 min spacing),
    // the interpolator was short-circuiting to a single-sample lookup whose
    // position_valid was false, returning false. The PPP precise path then
    // silently fell back to broadcast ephemeris for ~99% of receiver epochs.
    const auto sp3_path = tempFilePath("libgnss_ppp_clk_only_query_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_clk_only_query_test.clk");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);

    const std::string sp3_text =
        "*  2026 03 26 00 00 00.00000000\n"
        "PG01   20200.000000   14000.000000   21700.000000       123.000000\n"
        "*  2026 03 26 00 15 00.00000000\n"
        "PG01   20201.500000   14001.500000   21701.500000       223.000000\n";
    // CLK with samples at 00:00, 00:00:30, and 00:15 (typical IGS 30 s grid).
    // Query at 00:00:30 is *exactly* a CLK-only entry — pre-fix this returned
    // false; post-fix it must interpolate the SP3 bracket.
    const std::string clk_text =
        "     3.00           C                   RINEX VERSION / TYPE\n"
        "END OF HEADER\n"
        "AS G01 2026 03 26 00 00 00.00000000  2  1.230000000000E-04  1.000000000000E-12\n"
        "AS G01 2026 03 26 00 00 30.00000000  2  1.250000000000E-04  1.000000000000E-12\n"
        "AS G01 2026 03 26 00 15 00.00000000  2  2.230000000000E-04  1.000000000000E-12\n";

    writeTextFile(sp3_path, sp3_text);
    writeTextFile(clk_path, clk_text);

    PreciseProducts precise_products;
    ASSERT_TRUE(precise_products.loadSP3File(sp3_path.string()));
    ASSERT_TRUE(precise_products.loadClockFile(clk_path.string()));

    Vector3d position = Vector3d::Zero();
    Vector3d velocity = Vector3d::Zero();
    double clock_bias = 0.0;
    double clock_drift = 0.0;
    const GNSSTime clk_only_query = makeTime(2026, 3, 26, 0, 0, 30.0);
    ASSERT_TRUE(precise_products.interpolateOrbitClock(
        SatelliteId(GNSSSystem::GPS, 1), clk_only_query,
        position, velocity, clock_bias, clock_drift));

    // Position interpolated from SP3 bracket at alpha = 30 / 900.
    constexpr double kAlpha = 30.0 / 900.0;
    EXPECT_NEAR(position.x(),
                20'200'000.0 + kAlpha * 1500.0, 1e-3);
    EXPECT_NEAR(position.y(),
                14'000'000.0 + kAlpha * 1500.0, 1e-3);
    EXPECT_NEAR(position.z(),
                21'700'000.0 + kAlpha * 1500.0, 1e-3);
    // Clock bias from the exact CLK sample at 00:00:30.
    EXPECT_NEAR(clock_bias, 1.25e-4, 1e-12);

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
}

TEST(PPPTest, PreciseClockRelativisticCorrectionMatchesBroadcastEccentricityTerm) {
    // IGS SP3 / CLK clocks exclude the periodic relativistic effect, which
    // users add as -2 r.v / c^2. On a Kepler orbit r.v = sqrt(mu a) e sin(E),
    // so the term must equal the broadcast F e sqrt(A) sin(E) with
    // F = -2 sqrt(mu) / c^2 = -4.442807633e-10 s/sqrt(m) (IS-GPS-200).
    constexpr double kMu = 3.986005e14;
    constexpr double kF = -4.442807633e-10;
    const double a = 26'560'000.0;
    const double e = 0.02;
    const double b = a * std::sqrt(1.0 - e * e);
    const double mean_motion = std::sqrt(kMu / (a * a * a));
    // Perifocal -> ECI rotation (argument of perigee, inclination, node).
    const Eigen::Matrix3d rotation =
        (Eigen::AngleAxisd(0.7, Vector3d::UnitZ()) *
         Eigen::AngleAxisd(55.0 * M_PI / 180.0, Vector3d::UnitX()) *
         Eigen::AngleAxisd(1.1, Vector3d::UnitZ()))
            .toRotationMatrix();
    for (const double eccentric_anomaly : {0.0, 0.4, M_PI / 2.0, 2.5, -1.3}) {
        const double sin_e = std::sin(eccentric_anomaly);
        const double cos_e = std::cos(eccentric_anomaly);
        const Vector3d r_pf(a * (cos_e - e), b * sin_e, 0.0);
        const double e_dot = mean_motion / (1.0 - e * cos_e);
        const Vector3d v_pf(-a * sin_e * e_dot, b * cos_e * e_dot, 0.0);
        const Vector3d r_eci = rotation * r_pf;
        const Vector3d v_eci = rotation * v_pf;

        const double expected = kF * e * std::sqrt(a) * sin_e;
        EXPECT_NEAR(preciseClockRelativisticCorrection(r_eci, v_eci), expected, 1e-15)
            << "E=" << eccentric_anomaly;

        // The Earth-rotation part of an ECEF velocity is perpendicular to r,
        // so the ECEF state gives the same correction.
        const Vector3d omega(0.0, 0.0, constants::OMEGA_E);
        const Vector3d v_ecef = v_eci - omega.cross(r_eci);
        EXPECT_NEAR(preciseClockRelativisticCorrection(r_eci, v_ecef), expected, 1e-15);
    }
    // Magnitude check: e = 0.02 at sin(E) = 1 is about -45.8 ns (-13.7 m).
    const Vector3d r_pf(a * (0.0 - e), b, 0.0);
    const double e_dot = mean_motion;
    const Vector3d v_pf(-a * e_dot, 0.0, 0.0);
    EXPECT_NEAR(preciseClockRelativisticCorrection(r_pf, v_pf) * constants::SPEED_OF_LIGHT,
                -13.73, 0.01);
    // Hand-computed state: r.v = 2e10 m^2/s -> -4e10 / c^2 s.
    EXPECT_NEAR(preciseClockRelativisticCorrection(
                    Vector3d(15.0e6, 20.0e6, 5.0e6), Vector3d(1000.0, -500.0, 3000.0)),
                -4.0e10 / (constants::SPEED_OF_LIGHT * constants::SPEED_OF_LIGHT),
                1e-20);
}

TEST(PPPTest, PreciseProductsCentralDifferenceVelocityAndClockAvailability) {
    // Ten 15-min SP3 epochs of a uniformly accelerated track. The central
    // difference derivative of the interpolating polynomial is exact for it;
    // the former forward difference was off by a*h/2. Clocks are present
    // for the first two epochs only (999999.999999 = missing afterwards).
    const auto sp3_path = tempFilePath("libgnss_ppp_precise_velocity_test.sp3");
    std::filesystem::remove(sp3_path);

    const Vector3d p0(15'000'000.0, 20'000'000.0, 5'000'000.0);
    const Vector3d v0(1000.0, -500.0, 3000.0);
    const Vector3d acc(-0.3, -0.4, -0.1);
    std::string sp3_text;
    for (int k = 0; k < 10; ++k) {
        const double t = 900.0 * k;
        const Vector3d p = p0 + v0 * t + 0.5 * acc * t * t;
        const int hour = (15 * k) / 60;
        const int minute = (15 * k) % 60;
        char line[160];
        std::snprintf(line, sizeof(line), "*  2026 03 26 %02d %02d 00.00000000\n", hour, minute);
        sp3_text += line;
        const double clock_us = k < 2 ? 100.0 + k : 999999.999999;
        std::snprintf(line, sizeof(line), "PG01 %14.6f %14.6f %14.6f %14.6f\n",
                      p.x() / 1000.0, p.y() / 1000.0, p.z() / 1000.0, clock_us);
        sp3_text += line;
    }
    writeTextFile(sp3_path, sp3_text);

    PreciseProducts precise_products;
    ASSERT_TRUE(precise_products.loadSP3File(sp3_path.string()));

    Vector3d position = Vector3d::Zero();
    Vector3d velocity = Vector3d::Zero();
    double clock_bias = 0.0;
    double clock_drift = 0.0;
    bool clock_available = false;

    const double t_query = 4.0 * 900.0 + 437.0;
    ASSERT_TRUE(precise_products.interpolateOrbitClock(
        SatelliteId(GNSSSystem::GPS, 1), makeTime(2026, 3, 26, 1, 7, 17.0),
        position, velocity, clock_bias, clock_drift, &clock_available));
    const Vector3d expected_position = p0 + v0 * t_query + 0.5 * acc * t_query * t_query;
    const Vector3d expected_velocity = v0 + acc * t_query;
    EXPECT_LT((position - expected_position).norm(), 1e-3);
    EXPECT_LT((velocity - expected_velocity).norm(), 1e-5);
    // No clock sample within 900 s of the query.
    EXPECT_FALSE(clock_available);
    EXPECT_EQ(clock_bias, 0.0);

    ASSERT_TRUE(precise_products.interpolateOrbitClock(
        SatelliteId(GNSSSystem::GPS, 1), makeTime(2026, 3, 26, 0, 7, 30.0),
        position, velocity, clock_bias, clock_drift, &clock_available));
    EXPECT_TRUE(clock_available);
    EXPECT_NEAR(clock_bias, 100.5e-6, 1e-12);
    // Plain SP3: centre-of-mass orbits.
    EXPECT_FALSE(precise_products.orbits_at_antenna_phase_center);

    // gnss nav-products marks its broadcast (antenna phase centre) orbits.
    writeTextFile(sp3_path,
                  "/* libgnss++ nav-products: broadcast orbits at the ANTENNA PHASE CENTER\n" +
                      sp3_text);
    PreciseProducts marked_products;
    ASSERT_TRUE(marked_products.loadSP3File(sp3_path.string()));
    EXPECT_TRUE(marked_products.orbits_at_antenna_phase_center);
    marked_products.clear();
    EXPECT_FALSE(marked_products.orbits_at_antenna_phase_center);

    std::filesystem::remove(sp3_path);
}

TEST(PPPTest, CalculatePhaseWindupResolvesAmbiguityAgainstPriorAccumulator) {
    using libgnss::ppp_utils::calculatePhaseWindup;
    using libgnss::Vector3d;

    // Static TSKB-like geometry. Only the prior accumulator changes between calls.
    const Vector3d receiver(-3957199.240, 3310199.668, 3737711.708);
    const Vector3d satellite(20'000'000.0, 1'000'000.0, 20'000'000.0);
    const Vector3d sun(1.495978707e11, 0.0, 0.0);

    const double w0 = calculatePhaseWindup(receiver, satellite, sun, 0.0);
    EXPECT_TRUE(std::isfinite(w0));
    EXPECT_LE(std::abs(w0), 0.5);
    // RTKLIB/MADOCALIB model_phw() uses receiver North/West dipoles.
    EXPECT_NEAR(w0, 0.16090686844133648, 1e-12);

    // Same geometry, accumulator advanced by 5 cycles → output must track it
    // within half a cycle (the function rounds to the nearest integer of
    // (previous − dphi)). This guards against the previous "while-loop"
    // implementation, which silently lost cycles when |Δ| > 0.5.
    const double w_after_5 = calculatePhaseWindup(receiver, satellite, sun, 5.0);
    EXPECT_NEAR(w_after_5, 5.0 + w0, 1e-9);

    // Negative direction.
    const double w_after_minus_3 = calculatePhaseWindup(receiver, satellite, sun, -3.0);
    EXPECT_NEAR(w_after_minus_3, -3.0 + w0, 1e-9);
}

TEST(PPPTest, CalculatePhaseWindupFallsBackWhenSunPositionIsZero) {
    using libgnss::ppp_utils::calculatePhaseWindup;
    using libgnss::Vector3d;

    const Vector3d receiver(-3957199.240, 3310199.668, 3737711.708);
    const Vector3d satellite(20'000'000.0, 1'000'000.0, 20'000'000.0);

    // Zero sun position triggers the cross-track fallback. Should not NaN.
    const double w_fallback = calculatePhaseWindup(receiver, satellite, Vector3d::Zero(), 0.0);
    EXPECT_TRUE(std::isfinite(w_fallback));
    EXPECT_LE(std::abs(w_fallback), 0.5);
}

TEST(PPPTest, IONEXProductsLoadAndInterpolateTecAndRms) {
    const auto ionex_path = tempFilePath("libgnss_ppp_ionex_test.ionex");
    std::filesystem::remove(ionex_path);

    const std::string ionex_text =
        "     1.0           I                   G                   IONEX VERSION / TYPE\n"
        "  3600                                                      INTERVAL\n"
        "    -1                                                      EXPONENT\n"
        "    0.0   10.0   10.0                                       LAT1 / LAT2 / DLAT\n"
        "    0.0   10.0   10.0                                       LON1 / LON2 / DLON\n"
        "  450.0  450.0    0.0                                       HGT1 / HGT2 / DHGT\n"
        "                                                            END OF HEADER\n"
        "    1                                                      START OF TEC MAP\n"
        " 2026     3    26     0     0     0                        EPOCH OF CURRENT MAP\n"
        "    0.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "  100 200\n"
        "   10.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "  300 400\n"
        "                                                            END OF TEC MAP\n"
        "    1                                                      START OF RMS MAP\n"
        " 2026     3    26     0     0     0                        EPOCH OF CURRENT MAP\n"
        "    0.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "   10 20\n"
        "   10.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "   30 40\n"
        "                                                            END OF RMS MAP\n"
        "    2                                                      START OF TEC MAP\n"
        " 2026     3    26     1     0     0                        EPOCH OF CURRENT MAP\n"
        "    0.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "  200 300\n"
        "   10.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "  400 500\n"
        "                                                            END OF TEC MAP\n"
        "    2                                                      START OF RMS MAP\n"
        " 2026     3    26     1     0     0                        EPOCH OF CURRENT MAP\n"
        "    0.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "   20 30\n"
        "   10.0    0.0   10.0   10.0  450.0                        LAT/LON1/LON2/DLON/H\n"
        "   40 50\n"
        "                                                            END OF RMS MAP\n";
    writeTextFile(ionex_path, ionex_text);

    IONEXProducts ionex_products;
    ASSERT_TRUE(ionex_products.loadIONEXFile(ionex_path.string()));
    ASSERT_EQ(ionex_products.tec_maps.size(), 2U);
    ASSERT_EQ(ionex_products.rms_maps.size(), 2U);
    EXPECT_EQ(ionex_products.interval_s, 3600);
    EXPECT_EQ(ionex_products.exponent, -1);

    double tecu = 0.0;
    double rms_tecu = 0.0;
    ASSERT_TRUE(ionex_products.interpolateTecu(
        makeTime(2026, 3, 26, 0, 30, 0.0), 5.0, 5.0, tecu, &rms_tecu));
    EXPECT_NEAR(tecu, 30.0, 1e-9);
    EXPECT_NEAR(rms_tecu, 3.0, 1e-9);

    std::filesystem::remove(ionex_path);
}

TEST(PPPTest, DCBProductsLoadBiasSinexAndLookupEntry) {
    const auto dcb_path = tempFilePath("libgnss_ppp_dcb_test.bsx");
    std::filesystem::remove(dcb_path);

    const std::string dcb_text =
        "%=BIA 1.00 TEST TEST 2024:002:00000 TEST\n"
        "+BIAS/SOLUTION\n"
        "*BIAS SVN PRN STATION OBS1 OBS2 BEGIN END UNIT EST STDDEV\n"
        " DSB G01 C1C C2W 2024:002:00000 2024:003:00000 ns 1.234 0.100\n"
        " OSB E11 C1C C5Q 2024:002:00000 2024:003:00000 ns 0.321 0.050\n"
        "-BIAS/SOLUTION\n";
    writeTextFile(dcb_path, dcb_text);

    DCBProducts dcb_products;
    ASSERT_TRUE(dcb_products.loadFile(dcb_path.string()));
    ASSERT_EQ(dcb_products.entries.size(), 2U);

    double bias = 0.0;
    double sigma = 0.0;
    ASSERT_TRUE(dcb_products.getBias(
        SatelliteId(GNSSSystem::GPS, 1), "DSB", "C1C", "C2W", bias, &sigma));
    EXPECT_NEAR(bias, 1.234, 1e-12);
    EXPECT_NEAR(sigma, 0.100, 1e-12);
    EXPECT_FALSE(dcb_products.getBias(
        SatelliteId(GNSSSystem::GPS, 1), "DSB", "C1C", "C5Q", bias, &sigma));

    std::filesystem::remove(dcb_path);
}

TEST(PPPTest, DCBProductsLoadBiasSinexWithSvnAndStationColumns) {
    // GFZ / GBM emit Bias-SINEX rows with SVN before PRN and an
    // empty STATION column collapsed by whitespace tokenization:
    //   DSB G080 G01           C1W  C2W  ...
    // With the old parser this was rejected (PRN expected at
    // fields[1] but the SVN landed there) — silently dropping all
    // GFZ DCB entries and breaking PPP init when --dcb pointed at
    // a real GBM file. The parser now accepts both layouts.
    const auto dcb_path = tempFilePath("libgnss_ppp_dcb_svn_test.bsx");
    std::filesystem::remove(dcb_path);

    const std::string dcb_text =
        "%=BIA 1.00 GFZ 2026:106:56658 IGS 2026:105:00000 2026:105:89999 R 00000020\n"
        "+BIAS/SOLUTION\n"
        "*BIAS SVN_ PRN STATION__ OBS1 OBS2 BEGIN__________ END____________ UNIT VALUE_____ STD_DEV___\n"
        " DSB  G080 G01           C1W  C2W  2026:105:00000 2026:105:89999 ns   1.234 0.100\n"
        " OSB  E215 E11           C1C  C5Q  2026:105:00000 2026:105:89999 ns   0.321 0.050\n"
        "-BIAS/SOLUTION\n";
    writeTextFile(dcb_path, dcb_text);

    DCBProducts dcb_products;
    ASSERT_TRUE(dcb_products.loadFile(dcb_path.string()));
    ASSERT_EQ(dcb_products.entries.size(), 2U);

    double bias = 0.0;
    double sigma = 0.0;
    ASSERT_TRUE(dcb_products.getBias(
        SatelliteId(GNSSSystem::GPS, 1), "DSB", "C1W", "C2W", bias, &sigma));
    EXPECT_NEAR(bias, 1.234, 1e-12);
    EXPECT_NEAR(sigma, 0.100, 1e-12);
    ASSERT_TRUE(dcb_products.getBias(
        SatelliteId(GNSSSystem::Galileo, 11), "OSB", "C1C", "C5Q", bias, &sigma));
    EXPECT_NEAR(bias, 0.321, 1e-12);
    EXPECT_NEAR(sigma, 0.050, 1e-12);

    std::filesystem::remove(dcb_path);
}

TEST(PPPTest, DCBProductsLoadObservableSpecificRowsWithOneObservable) {
    // An OSB row of a real Bias-SINEX file (CODE, CAS, ...) names one
    // observable and leaves OBS2 blank. Those rows were dropped for having
    // too few columns, so a real OSB file loaded nothing.
    const auto dcb_path = tempFilePath("libgnss_ppp_osb_single_obs_test.bia");
    std::filesystem::remove(dcb_path);

    const std::string dcb_text =
        "%=BIA 1.00 COD 2022:331:13573 IGS 2022:328:00000 2022:329:00000 A 00006641\n"
        "+BIAS/SOLUTION\n"
        "*BIAS SVN_ PRN STATION__ OBS1 OBS2 BIAS_START____ BIAS_END______ UNIT __ESTIMATED_VALUE____ _STD_DEV___\n"
        " OSB  G063 G01           C1C       2022:328:00000 2022:329:00000 ns                 -1.5036      0.0067\n"
        " OSB  G063 G01           C1W       2022:328:00000 2022:329:00000 ns                  0.0000      0.0000\n"
        " OSB  G063 G01           C2L       2022:328:00000 2022:329:00000 ns                 -1.3256      0.0186\n"
        " OSB       G02           C1C       2022:328:00000 2022:329:00000 ns                  1.7000      0.0100\n"
        " OSB       G    ABMF      C1C       2022:328:00000 2022:329:00000 ns                 12.3456      0.1000\n"
        " DSB  G063 G01           C1W  C2W  2022:328:00000 2022:329:00000 ns                  7.0000      0.0500\n"
        "-BIAS/SOLUTION\n";
    writeTextFile(dcb_path, dcb_text);

    DCBProducts dcb_products;
    ASSERT_TRUE(dcb_products.loadFile(dcb_path.string()));
    // The receiver row (no PRN) is not a satellite bias.
    ASSERT_EQ(dcb_products.entries.size(), 5U);

    double bias = 0.0;
    double sigma = 0.0;
    const SatelliteId g01(GNSSSystem::GPS, 1);
    ASSERT_TRUE(dcb_products.getBias(g01, "OSB", "C1C", "", bias, &sigma));
    EXPECT_NEAR(bias, -1.5036, 1e-12);
    EXPECT_NEAR(sigma, 0.0067, 1e-12);
    EXPECT_EQ(dcb_products.entries[0].observation_2, "");
    EXPECT_EQ(dcb_products.entries[0].unit, "ns");
    ASSERT_TRUE(dcb_products.getBias(g01, "OSB", "C2L", "", bias, &sigma));
    EXPECT_NEAR(bias, -1.3256, 1e-12);
    ASSERT_TRUE(dcb_products.getBias(
        SatelliteId(GNSSSystem::GPS, 2), "OSB", "C1C", "", bias, &sigma));
    EXPECT_NEAR(bias, 1.7, 1e-12);
    ASSERT_TRUE(dcb_products.getBias(g01, "DSB", "C1W", "C2W", bias, &sigma));
    EXPECT_NEAR(bias, 7.0, 1e-12);

    std::filesystem::remove(dcb_path);
}

TEST(PPPTest, DCBProductsKeepReceiverRowsOutAndPickTheRowOfTheDay) {
    // Rows of a multi-GNSS product: a GLONASS receiver bias names a satellite
    // and a station (not a satellite bias), and a file may hold several days.
    const auto dcb_path = tempFilePath("libgnss_ppp_osb_validity_test.bia");
    std::filesystem::remove(dcb_path);
    const std::string dcb_text =
        "+BIAS/SOLUTION\n"
        "*BIAS SVN_ PRN STATION__ OBS1 OBS2 BIAS_START____ BIAS_END______ UNIT __ESTIMATED_VALUE____ _STD_DEV___\n"
        " OSB  R730 R01 ADIS      C1C       2022:328:00000 2022:329:00000 ns                  5.2519      0.1238\n"
        " OSB  R730 R01           C1C       2022:328:00000 2022:329:00000 ns                 -2.0000      0.0100\n"
        " OSB  G063 G01           C1C       2022:328:00000 2022:329:00000 ns                 -1.5000      0.0067\n"
        " OSB  G063 G01           C1C       2022:329:00000 2022:330:00000 ns                 -1.6000      0.0067\n"
        " OSB  G063 G01           C1W       0000:000:00000 0000:000:00000 ns                  0.2500      0.0000\n"
        "-BIAS/SOLUTION\n";
    writeTextFile(dcb_path, dcb_text);

    DCBProducts dcb_products;
    ASSERT_TRUE(dcb_products.loadFile(dcb_path.string()));
    ASSERT_EQ(dcb_products.entries.size(), 4U);

    // 2022 day 328 00:00:00 is GPS week 2237, day 4 (Thursday).
    const GNSSTime day_328(2237, 4 * 86400.0 + 3600.0);
    const GNSSTime day_329(2237, 5 * 86400.0 + 3600.0);
    const GNSSTime day_335(2238, 4 * 86400.0 + 3600.0);
    const GNSSTime day_320(2236, 3 * 86400.0);
    const SatelliteId g01(GNSSSystem::GPS, 1);
    EXPECT_EQ(dcb_products.entries[1].valid_from.week, 2237);
    EXPECT_DOUBLE_EQ(dcb_products.entries[1].valid_from.tow, 4 * 86400.0);

    const DCBEntry* entry = dcb_products.findObservableBias(g01, "C1C", day_328);
    ASSERT_NE(entry, nullptr);
    EXPECT_DOUBLE_EQ(entry->bias, -1.5);
    entry = dcb_products.findObservableBias(g01, "C1C", day_329);
    ASSERT_NE(entry, nullptr);
    EXPECT_DOUBLE_EQ(entry->bias, -1.6);
    // Outside every interval: the nearest row, so a product of another day
    // still applies.
    entry = dcb_products.findObservableBias(g01, "C1C", day_335);
    ASSERT_NE(entry, nullptr);
    EXPECT_DOUBLE_EQ(entry->bias, -1.6);
    entry = dcb_products.findObservableBias(g01, "C1C", day_320);
    ASSERT_NE(entry, nullptr);
    EXPECT_DOUBLE_EQ(entry->bias, -1.5);
    // An open interval holds any time.
    entry = dcb_products.findObservableBias(g01, "C1W", day_335);
    ASSERT_NE(entry, nullptr);
    EXPECT_DOUBLE_EQ(entry->bias, 0.25);
    EXPECT_EQ(dcb_products.findObservableBias(g01, "C2L", day_328), nullptr);

    // R01 takes its satellite row, never the ADIS receiver row before it.
    entry = dcb_products.findObservableBias(
        SatelliteId(GNSSSystem::GLONASS, 1), "C1C", day_328);
    ASSERT_NE(entry, nullptr);
    EXPECT_DOUBLE_EQ(entry->bias, -2.0);

    std::filesystem::remove(dcb_path);
}

TEST(PPPTest, IONEXProductsLoadFullWidthDataLines) {
    // Real CODE / IGS final IONEX packs 16 TEC values per 80-char
    // line (each value 5 chars wide). The previous parser truncated
    // each line at 60 chars, dropping the trailing 4 values. With a
    // 73-value-per-row map, the row never reached the expected
    // value count and was discarded — silently rejecting every
    // CODE / IGS final IONEX file. This test exercises the
    // multi-line value collation: 16-value lines must reach the
    // 19-value-per-row count for a (-180,180,20)-deg sweep.
    const auto ionex_path = tempFilePath("libgnss_ppp_ionex_wide.inx");
    std::filesystem::remove(ionex_path);

    // 19 values across 16 + 3, exercising the line-spanning path.
    const std::string ionex_text =
        "     1.0           I                   G                   IONEX VERSION / TYPE\n"
        "  3600                                                      INTERVAL\n"
        "    -1                                                      EXPONENT\n"
        "    0.0    0.0   10.0                                       LAT1 / LAT2 / DLAT\n"
        " -180.0  180.0   20.0                                       LON1 / LON2 / DLON\n"
        "  450.0  450.0    0.0                                       HGT1 / HGT2 / DHGT\n"
        "                                                            END OF HEADER\n"
        "    1                                                      START OF TEC MAP\n"
        " 2026     4    15     0     0     0                        EPOCH OF CURRENT MAP\n"
        "    0.0-180.0 180.0  20.0  450.0                            LAT/LON1/LON2/DLON/H\n"
        "  100  101  102  103  104  105  106  107  108  109  110  111  112  113  114  115\n"
        "  116  117  118\n"
        "                                                            END OF TEC MAP\n";
    writeTextFile(ionex_path, ionex_text);

    IONEXProducts ionex_products;
    ASSERT_TRUE(ionex_products.loadIONEXFile(ionex_path.string()));
    ASSERT_EQ(ionex_products.tec_maps.size(), 1U);
    ASSERT_EQ(ionex_products.tec_maps.front().rows.size(), 1U);
    EXPECT_EQ(ionex_products.tec_maps.front().rows.front().values_tecu.size(),
              19U);

    std::filesystem::remove(ionex_path);
}

TEST(PPPTest, SSRProductsLoadCsvAndInterpolateMidpoint) {
    const auto ssr_path = tempFilePath("libgnss_ppp_ssr_test.csv");
    std::filesystem::remove(ssr_path);

    const std::string ssr_text =
        "# week,tow,sat,dx,dy,dz,dclock_m\n"
        "2414,345600.0,G01,1.0,-2.0,3.0,4.0\n"
        "2414,345660.0,G01,3.0,-4.0,5.0,8.0\n";
    writeTextFile(ssr_path, ssr_text);

    SSRProducts ssr_products;
    ASSERT_TRUE(ssr_products.loadCSVFile(ssr_path.string()));

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    ASSERT_TRUE(ssr_products.interpolateCorrection(
        SatelliteId(GNSSSystem::GPS, 1),
        GNSSTime(2414, 345630.0),
        orbit_correction,
        clock_correction_m));

    EXPECT_NEAR(orbit_correction.x(), 2.0, 1e-9);
    EXPECT_NEAR(orbit_correction.y(), -3.0, 1e-9);
    EXPECT_NEAR(orbit_correction.z(), 4.0, 1e-9);
    EXPECT_NEAR(clock_correction_m, 6.0, 1e-9);

    std::filesystem::remove(ssr_path);
}

TEST(PPPTest, SSRProductsQzssParityWithdrawsOrbitMissingFromNewConstellationBank) {
    SSRProducts products;
    const SatelliteId j01(GNSSSystem::QZSS, 1);
    const SatelliteId j02(GNSSSystem::QZSS, 2);
    const GNSSTime old_bank_time(2068, 230580.0);
    const GNSSTime held_clock_time(2068, 230605.0);
    const GNSSTime new_bank_time(2068, 230609.0);

    SSROrbitClockCorrection j01_old_orbit;
    j01_old_orbit.satellite = j01;
    j01_old_orbit.time = old_bank_time;
    j01_old_orbit.orbit_reference_time = old_bank_time;
    j01_old_orbit.orbit_correction_ecef = Vector3d(1.0, 2.0, 3.0);
    j01_old_orbit.orbit_valid = true;
    products.addCorrection(j01_old_orbit);

    // J01 still has a recent clock row, but no row at the query boundary; the
    // new constellation orbit bank (represented by J02) intentionally omits
    // J01. This exercises the non-exact/sample-hold path used by the fixture.
    SSROrbitClockCorrection j01_new_clock;
    j01_new_clock.satellite = j01;
    j01_new_clock.time = held_clock_time;
    j01_new_clock.clock_reference_time = held_clock_time;
    j01_new_clock.clock_correction_m = 0.25;
    j01_new_clock.clock_valid = true;
    j01_new_clock.mrtklib_base_clock_correction_m = 0.25;
    j01_new_clock.mrtklib_base_clock_reference_time = held_clock_time;
    j01_new_clock.mrtklib_base_clock_valid = true;
    products.addCorrection(j01_new_clock);

    SSROrbitClockCorrection j02_new_orbit;
    j02_new_orbit.satellite = j02;
    j02_new_orbit.time = new_bank_time;
    j02_new_orbit.orbit_reference_time = new_bank_time;
    j02_new_orbit.orbit_correction_ecef = Vector3d(4.0, 5.0, 6.0);
    j02_new_orbit.orbit_valid = true;
    products.addCorrection(j02_new_orbit);

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    SSRCorrectionStatus status;
    const bool available = products.interpolateCorrection(
        j01, new_bank_time, orbit_correction, clock_correction_m,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
        0, nullptr, nullptr, &status, false, nullptr, nullptr,
        SSRClockSelectionPolicy::MrtklibLiteralBaseHold);
    EXPECT_TRUE(status.clock_valid);
    EXPECT_DOUBLE_EQ(clock_correction_m, 0.25);
    if (pppEnvOverrides().clas_qzss_s_prn_fix) {
        EXPECT_FALSE(available);
        EXPECT_FALSE(status.orbit_valid);
        EXPECT_TRUE(status.orbit_withdrawn);
        EXPECT_TRUE(orbit_correction.isZero());
    } else {
        EXPECT_TRUE(available);
        EXPECT_TRUE(status.orbit_valid);
        EXPECT_FALSE(status.orbit_withdrawn);
        EXPECT_EQ(orbit_correction, j01_old_orbit.orbit_correction_ecef);
    }
}

TEST(PPPTest, SSRProductsCausalHoldScansCompleteSameEpochVariantGroup) {
    SSRProducts products;
    const SatelliteId j01(GNSSSystem::QZSS, 1);
    const GNSSTime old_time(2068, 230430.0);
    const GNSSTime current_time(2068, 230435.0);

    SSROrbitClockCorrection old_orbit;
    old_orbit.satellite = j01;
    old_orbit.time = old_time;
    old_orbit.orbit_reference_time = old_time;
    old_orbit.orbit_correction_ecef = Vector3d(1.0, 2.0, 3.0);
    old_orbit.orbit_valid = true;
    products.addCorrection(old_orbit);

    SSROrbitClockCorrection current_orbit_clock;
    current_orbit_clock.satellite = j01;
    current_orbit_clock.time = current_time;
    current_orbit_clock.orbit_reference_time = current_time;
    current_orbit_clock.orbit_correction_ecef = Vector3d(4.0, 5.0, 6.0);
    current_orbit_clock.orbit_valid = true;
    current_orbit_clock.clock_correction_m = 0.25;
    current_orbit_clock.clock_valid = true;
    products.addCorrection(current_orbit_clock);

    // Insert a later variant at the same TOW without orbit/clock. The causal
    // selector must inspect the entire 230435 group, not jump to 230430 when
    // starting its backward scan from this final entry.
    SSROrbitClockCorrection bias_variant;
    bias_variant.satellite = j01;
    bias_variant.time = current_time;
    bias_variant.bias_network_id = 1;
    bias_variant.code_bias_m[2] = 0.5;
    bias_variant.code_bias_valid = true;
    products.addCorrection(bias_variant);

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    SSRCorrectionStatus status;
    ASSERT_TRUE(products.interpolateCorrection(
        j01, GNSSTime(2068, 230436.0), orbit_correction, clock_correction_m,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
        0, nullptr, nullptr, &status, false, nullptr, nullptr,
        SSRClockSelectionPolicy::MrtklibLiteralBaseHold));
    EXPECT_EQ(orbit_correction, current_orbit_clock.orbit_correction_ecef);
    EXPECT_DOUBLE_EQ(clock_correction_m, current_orbit_clock.clock_correction_m);
    EXPECT_TRUE(status.orbit_valid);
    EXPECT_FALSE(status.orbit_withdrawn);
    EXPECT_EQ(status.orbit_reference_time, current_time);
}

TEST(PPPTest, SSRProductsGalileoLiteralClockHonorsLatestBankWithdrawal) {
    const auto ssr_path = tempFilePath("libgnss_ppp_gal_clock_withdrawal.csv");
    std::filesystem::remove(ssr_path);

    const std::string ssr_text =
        "# week,tow,sat,dx,dy,dz,dclock_m[,atmos_network_id=<n>]\n"
        "2068,233460.0,E30,1.0,2.0,3.0,0.0\n"
        "2068,233465.0,E30,0.0,0.0,0.0,0.2864,atmos_network_id=2\n"
        "2068,233490.0,E30,4.0,5.0,6.0,0.0\n"
        "2068,233490.0,E30,0.0,0.0,0.0,0.3088,atmos_network_id=1\n"
        "2068,233490.0,E30,0.0,0.0,0.0,nan,atmos_network_id=2\n";
    writeTextFile(ssr_path, ssr_text);

    SSRProducts products;
    ASSERT_TRUE(products.loadCSVFile(ssr_path.string()));
    const SatelliteId e30(GNSSSystem::Galileo, 30);
    const auto entries_it = products.orbit_clock_corrections.find(e30);
    ASSERT_NE(entries_it, products.orbit_clock_corrections.end());
    ASSERT_TRUE(std::any_of(
        entries_it->second.begin(), entries_it->second.end(),
        [](const SSROrbitClockCorrection& entry) {
            return entry.atmos_network_id == 2 && entry.clock_withdrawn;
        }));

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    SSRCorrectionStatus status;
    EXPECT_FALSE(products.interpolateCorrection(
        e30, GNSSTime(2068, 233490.0), orbit_correction, clock_correction_m,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
        2, nullptr, nullptr, &status, false, nullptr, nullptr,
        SSRClockSelectionPolicy::MrtklibLiteralBaseHold));
    EXPECT_FALSE(status.clock_valid);
    EXPECT_TRUE(status.clock_withdrawn);
    EXPECT_DOUBLE_EQ(clock_correction_m, 0.0);

    // Gate-off/ordinary interpolation preserves the historical finite clock;
    // the withdrawal is a typed CLASLIB literal-policy behavior.
    status = SSRCorrectionStatus{};
    ASSERT_TRUE(products.interpolateCorrection(
        e30, GNSSTime(2068, 233490.0), orbit_correction, clock_correction_m,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
        1, nullptr, nullptr, &status, false, nullptr, nullptr,
        SSRClockSelectionPolicy::MergedInterpolate));
    EXPECT_TRUE(status.clock_valid);
    EXPECT_FALSE(status.clock_withdrawn);
    EXPECT_DOUBLE_EQ(clock_correction_m, 0.3088);

    std::filesystem::remove(ssr_path);
}

TEST(PPPTest, SSRProductsLoadCsvParsesOptionalUraCodeBiasPhaseBiasAndAtmosTokens) {
    const auto ssr_path = tempFilePath("libgnss_ppp_ssr_optional_tokens_test.csv");
    std::filesystem::remove(ssr_path);

    const std::string ssr_text =
        "# week,tow,sat,dx,dy,dz,dclock_m[,ura_sigma_m=<m>][,cbias:<id>=<m>...][,pbias:<id>=<m>...][,atmos_<name>=<value>...]\n"
        "2414,345600.0,G01,1.0,-2.0,3.0,4.0,ura_sigma_m=0.002750,cbias:2=-0.120000,cbias:8=0.050000,pbias:2=0.015000,cbias_code:1=-0.120000,pbias_code:17=nan,pbias_code:18=0.025000,atmos_network_id=1,atmos_trop_quality=9\n";
    writeTextFile(ssr_path, ssr_text);

    SSRProducts ssr_products;
    ASSERT_TRUE(ssr_products.loadCSVFile(ssr_path.string()));

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    double ura_sigma_m = 0.0;
    std::map<uint8_t, double> code_bias_m;
    std::map<uint8_t, double> phase_bias_m;
    std::map<uint8_t, double> code_bias_rtklib_m;
    std::map<uint8_t, double> phase_bias_rtklib_m;
    std::map<std::string, std::string> atmos_tokens;
    ASSERT_TRUE(ssr_products.interpolateCorrection(
        SatelliteId(GNSSSystem::GPS, 1),
        GNSSTime(2414, 345600.0),
        orbit_correction,
        clock_correction_m,
        &ura_sigma_m,
        &code_bias_m,
        &phase_bias_m,
        &atmos_tokens,
        nullptr, nullptr, nullptr, 0, nullptr, nullptr, nullptr, true,
        nullptr, nullptr, SSRClockSelectionPolicy::MergedInterpolate,
        &code_bias_rtklib_m, &phase_bias_rtklib_m));

    EXPECT_NEAR(ura_sigma_m, 0.00275, 1e-12);
    ASSERT_EQ(code_bias_m.size(), 2U);
    EXPECT_NEAR(code_bias_m.at(2U), -0.12, 1e-12);
    EXPECT_NEAR(code_bias_m.at(8U), 0.05, 1e-12);
    ASSERT_EQ(phase_bias_m.size(), 1U);
    EXPECT_NEAR(phase_bias_m.at(2U), 0.015, 1e-12);
    ASSERT_EQ(code_bias_rtklib_m.size(), 1U);
    EXPECT_NEAR(code_bias_rtklib_m.at(1U), -0.12, 1e-12);
    ASSERT_EQ(phase_bias_rtklib_m.size(), 2U);
    EXPECT_TRUE(std::isnan(phase_bias_rtklib_m.at(17U)));
    EXPECT_NEAR(phase_bias_rtklib_m.at(18U), 0.025, 1e-12);
    ASSERT_EQ(atmos_tokens.size(), 2U);
    EXPECT_EQ(atmos_tokens.at("atmos_network_id"), "1");
    EXPECT_EQ(atmos_tokens.at("atmos_trop_quality"), "9");

    std::filesystem::remove(ssr_path);
}

TEST(PPPTest, SSRProductsDoesNotUseFutureCodeBiasBetweenClockRows) {
    const auto ssr_path = tempFilePath("libgnss_ppp_ssr_code_bias_no_future_test.csv");
    std::filesystem::remove(ssr_path);

    const std::string ssr_text =
        "# week,tow,sat,dx,dy,dz,dclock_m[,cbias:<id>=<m>...]\n"
        "2414,345570.0,G01,0.0,0.0,0.0,0.5,cbias:2=-0.120000\n"
        "2414,345600.0,G01,1.0,-2.0,3.0,4.0\n"
        "2414,345605.0,G01,1.1,-2.1,3.1,4.5\n"
        "2414,345610.0,G01,1.2,-2.2,3.2,5.0,cbias:2=0.040000\n";
    writeTextFile(ssr_path, ssr_text);

    SSRProducts ssr_products;
    ASSERT_TRUE(ssr_products.loadCSVFile(ssr_path.string()));

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    std::map<uint8_t, double> code_bias_m;
    SSRCorrectionStatus status;
    ASSERT_TRUE(ssr_products.interpolateCorrection(
        SatelliteId(GNSSSystem::GPS, 1),
        GNSSTime(2414, 345607.0),
        orbit_correction,
        clock_correction_m,
        nullptr,
        &code_bias_m,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
        0,
        nullptr,
        nullptr,
        &status));

    ASSERT_EQ(code_bias_m.size(), 1U);
    EXPECT_NEAR(code_bias_m.at(2U), -0.12, 1e-12);
    EXPECT_TRUE(status.code_bias_valid);
    EXPECT_EQ(status.code_bias_reference_time.week, 2414);
    EXPECT_NEAR(status.code_bias_reference_time.tow, 345570.0, 1e-12);

    std::filesystem::remove(ssr_path);
}

TEST(PPPTest, SSRProductsUsesNearestCodeBiasGroupBeforeOlderLargerBank) {
    const auto ssr_path = tempFilePath("libgnss_ppp_ssr_code_bias_nearest_group_test.csv");
    std::filesystem::remove(ssr_path);

    const std::string ssr_text =
        "# week,tow,sat,dx,dy,dz,dclock_m[,cbias:<id>=<m>...][,bias_network_id=<n>][,atmos_<name>=<value>...]\n"
        "2414,345570.0,G01,0.0,0.0,0.0,0.5,cbias:2=-0.120000,cbias:8=0.050000,bias_network_id=7\n"
        "2414,345590.0,G01,0.0,0.0,0.0,0.6,cbias:2=0.040000,bias_network_id=7\n"
        "2414,345590.0,G01,0.0,0.0,0.0,0.6,atmos_network_id=7,atmos_trop_quality=9\n"
        "2414,345595.0,G01,0.0,0.0,0.0,0.7\n";
    writeTextFile(ssr_path, ssr_text);

    SSRProducts ssr_products;
    ASSERT_TRUE(ssr_products.loadCSVFile(ssr_path.string()));

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    std::map<uint8_t, double> code_bias_m;
    SSRCorrectionStatus status;
    ASSERT_TRUE(ssr_products.interpolateCorrection(
        SatelliteId(GNSSSystem::GPS, 1),
        GNSSTime(2414, 345592.0),
        orbit_correction,
        clock_correction_m,
        nullptr,
        &code_bias_m,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
        7,
        nullptr,
        nullptr,
        &status));

    ASSERT_EQ(code_bias_m.size(), 1U);
    EXPECT_NEAR(code_bias_m.at(2U), 0.04, 1e-12);
    EXPECT_TRUE(status.code_bias_valid);
    EXPECT_EQ(status.code_bias_reference_time.week, 2414);
    EXPECT_NEAR(status.code_bias_reference_time.tow, 345590.0, 1e-12);

    std::filesystem::remove(ssr_path);
}

TEST(PPPTest, SSRProductsUsesExactCodeBiasNetworkRefreshAtBoundary) {
    const auto ssr_path = tempFilePath("libgnss_ppp_ssr_code_bias_exact_boundary_test.csv");
    std::filesystem::remove(ssr_path);

    const std::string ssr_text =
        "# week,tow,sat,dx,dy,dz,dclock_m[,cbias:<id>=<m>...][,bias_network_id=<n>][,atmos_<name>=<value>...]\n"
        "2068,230430.000,G14,0.0,0.0,0.0,0.2,cbias:2=0.000000,cbias:9=0.760000,bias_network_id=7\n"
        "2068,230445.000,G14,0.0,0.0,0.0,0.0,cbias:2=0.000000,cbias:9=0.740000\n"
        "2068,230445.000,G14,0.0,0.0,0.0,0.0,cbias:2=0.000000,cbias:9=0.740000,bias_network_id=7\n"
        "2068,230445.000,G14,0.0,0.0,0.0,0.0,atmos_network_id=7,atmos_trop_quality=9\n"
        "2068,230445.000,G14,0.0,0.0,0.0,0.2\n";
    writeTextFile(ssr_path, ssr_text);

    SSRProducts ssr_products;
    ASSERT_TRUE(ssr_products.loadCSVFile(ssr_path.string()));

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    std::map<uint8_t, double> code_bias_m;
    SSRCorrectionStatus status;
    ASSERT_TRUE(ssr_products.interpolateCorrection(
        SatelliteId(GNSSSystem::GPS, 14),
        GNSSTime(2068, 230445.0),
        orbit_correction,
        clock_correction_m,
        nullptr,
        &code_bias_m,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
        7,
        nullptr,
        nullptr,
        &status));

    ASSERT_EQ(code_bias_m.size(), 2U);
    EXPECT_NEAR(code_bias_m.at(9U), 0.74, 1e-12);
    EXPECT_TRUE(status.code_bias_valid);
    EXPECT_EQ(status.code_bias_reference_time.week, 2068);
    EXPECT_NEAR(status.code_bias_reference_time.tow, 230445.0, 1e-12);

    std::filesystem::remove(ssr_path);
}

TEST(PPPTest, SSRProductsHoldsSelectedBiasNetworkPastNewerForeignBank) {
    SSRProducts products;
    const SatelliteId satellite(GNSSSystem::GPS, 6);

    const auto add_phase_bias = [&](double tow, int network_id, double bias_m) {
        SSROrbitClockCorrection correction;
        correction.satellite = satellite;
        correction.time = GNSSTime(2324, tow);
        correction.phase_bias_valid = true;
        correction.phase_bias_m[2] = bias_m;
        correction.bias_network_id = network_id;
        products.addCorrection(correction);
    };
    add_phase_bias(177000.0, 7, -1.837);
    add_phase_bias(177025.0, 1, 1.727);
    // At the query epoch this matching bank is still inside the literal
    // reception-lag window, so network 7 must continue holding its older bank.
    add_phase_bias(177030.0, 7, -1.834);

    const auto add_code_bias = [&](double tow, int network_id, double bias_m) {
        SSROrbitClockCorrection correction;
        correction.satellite = satellite;
        correction.time = GNSSTime(2324, tow);
        correction.code_bias_valid = true;
        correction.code_bias_m[9] = bias_m;
        correction.bias_network_id = network_id;
        products.addCorrection(correction);
    };
    add_code_bias(177000.0, 0, 0.96);
    add_code_bias(177025.0, 1, 0.34);
    add_code_bias(177030.0, 0, 0.96);

    for (double tow : {177040.0, 177040.2, 177040.4}) {
        SSROrbitClockCorrection clock;
        clock.satellite = satellite;
        clock.time = GNSSTime(2324, tow);
        clock.orbit_valid = true;
        clock.orbit_correction_ecef = Vector3d::Zero();
        clock.clock_valid = true;
        clock.clock_correction_m = -1.0208;
        products.addCorrection(clock);
    }

    for (double tow : {177040.0, 177040.2}) {
        SCOPED_TRACE(tow);
        Vector3d orbit_correction = Vector3d::Zero();
        double clock_correction_m = 0.0;
        std::map<uint8_t, double> code_bias_m;
        std::map<uint8_t, double> phase_bias_m;
        GNSSTime phase_bias_reference_time;
        ASSERT_TRUE(products.interpolateCorrection(
            satellite,
            GNSSTime(2324, tow),
            orbit_correction,
            clock_correction_m,
            nullptr,
            &code_bias_m,
            &phase_bias_m,
            nullptr,
            nullptr,
            &phase_bias_reference_time,
            nullptr,
            7,
            nullptr,
            nullptr,
            nullptr,
            false,
            nullptr,
            nullptr,
            SSRClockSelectionPolicy::MrtklibLiteralBaseHold));
        ASSERT_EQ(code_bias_m.size(), 1U);
        EXPECT_DOUBLE_EQ(code_bias_m.at(9), 0.96);
        ASSERT_EQ(phase_bias_m.size(), 1U);
        EXPECT_DOUBLE_EQ(phase_bias_m.at(2), -1.837);
        EXPECT_DOUBLE_EQ(phase_bias_reference_time.tow, 177000.0);
    }
}

TEST(PPPTest, SSRProductsRepicksClasPhaseBiasByServiceNetworkWithReceptionLag) {
    SSRProducts products;
    const SatelliteId satellite(GNSSSystem::GPS, 25);
    const auto add_phase_bias = [&](double tow, int network_id, double bias_m) {
        SSROrbitClockCorrection correction;
        correction.satellite = satellite;
        correction.time = GNSSTime(2068, tow);
        correction.phase_bias_valid = true;
        correction.phase_bias_m[9] = bias_m;
        correction.bias_network_id = network_id;
        products.addCorrection(correction);
    };
    add_phase_bias(230670.0, 7, 11.208);
    add_phase_bias(230695.0, 1, -6.365);

    std::map<uint8_t, double> phase_bias_m;
    GNSSTime reference_time;
    ASSERT_TRUE(products.heldClasPhaseBiasForServiceNetwork(
        satellite, GNSSTime(2068, 230695.0), 7, &phase_bias_m,
        nullptr, &reference_time, true));
    ASSERT_EQ(phase_bias_m.size(), 1U);
    EXPECT_DOUBLE_EQ(phase_bias_m.at(9), 11.208);
    EXPECT_DOUBLE_EQ(reference_time.tow, 230670.0);
}

TEST(PPPTest, SSRProductsExpiresClasPhaseBiasAtNextNetworkBank) {
    SSRProducts products;
    const SatelliteId satellite(GNSSSystem::GPS, 26);
    SSROrbitClockCorrection correction;
    correction.satellite = satellite;
    correction.time = GNSSTime(2068, 230430.0);
    correction.phase_bias_valid = true;
    correction.phase_bias_m[9] = 6.063;
    correction.bias_network_id = 7;
    products.addCorrection(correction);

    std::map<uint8_t, double> phase_bias_m;
    EXPECT_TRUE(products.heldClasPhaseBiasForServiceNetwork(
        satellite, GNSSTime(2068, 230474.0), 7, &phase_bias_m,
        nullptr, nullptr, true, 30.0));
    EXPECT_FALSE(products.heldClasPhaseBiasForServiceNetwork(
        satellite, GNSSTime(2068, 230475.0), 7, &phase_bias_m,
        nullptr, nullptr, true, 30.0));
}

TEST(PPPTest, SSRProductsHoldsCodeBiasAfterFinalClockOnlyRow) {
    SSRProducts products;
    const SatelliteId satellite(GNSSSystem::GPS, 32);

    SSROrbitClockCorrection bias;
    bias.satellite = satellite;
    bias.time = GNSSTime(2068, 233985.0);
    bias.code_bias_valid = true;
    bias.code_bias_m[9] = 1.44;
    products.addCorrection(bias);

    SSROrbitClockCorrection clock;
    clock.satellite = satellite;
    clock.time = GNSSTime(2068, 233995.0);
    clock.clock_valid = true;
    clock.clock_correction_m = 0.25;
    products.addCorrection(clock);

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    std::map<uint8_t, double> code_bias_m;
    SSRCorrectionStatus status;
    ASSERT_TRUE(products.interpolateCorrection(
        satellite, GNSSTime(2068, 233999.0), orbit_correction,
        clock_correction_m, nullptr, &code_bias_m, nullptr, nullptr,
        nullptr, nullptr, nullptr, 0, nullptr, nullptr, &status, true,
        nullptr, nullptr, SSRClockSelectionPolicy::MergedInterpolate));
    ASSERT_EQ(code_bias_m.size(), 1U);
    EXPECT_DOUBLE_EQ(code_bias_m.at(9), 1.44);
    EXPECT_TRUE(status.code_bias_valid);
    EXPECT_DOUBLE_EQ(status.code_bias_reference_time.tow, 233985.0);
}

TEST(PPPTest, ProcessorLoadsRtcmSsrCorrectionsFromFile) {
    const auto rtcm_path = tempFilePath("libgnss_ppp_ssr_rtcm_test.rtcm3");
    std::filesystem::remove(rtcm_path);

    NavigationData nav_data;
    nav_data.addEphemeris(makeBroadcastGpsEphemeris(1));
    writeBinaryFile(rtcm_path, buildGps1060CombinedFrame(1));

    PPPProcessor processor;
    ASSERT_TRUE(processor.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));
    EXPECT_TRUE(processor.hasLoadedSSRProducts());

    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, ProcessorAppliesRtcmSsrHighRateClockFromFile) {
    const auto rtcm_path = tempFilePath("libgnss_ppp_ssr_rtcm_high_rate_test.rtcm3");
    std::filesystem::remove(rtcm_path);

    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);

    std::vector<uint8_t> frames = buildGps1060CombinedFrame(1);
    const auto high_rate_frame = buildGps1062HighRateClockFrame(1, 2500);  // 0.25 m
    frames.insert(frames.end(), high_rate_frame.begin(), high_rate_frame.end());
    writeBinaryFile(rtcm_path, frames);

    PPPProcessor processor;
    ASSERT_TRUE(processor.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));
    EXPECT_TRUE(processor.hasLoadedSSRProducts());

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    double ura_sigma_m = 0.0;
    ASSERT_TRUE(processor.interpolateLoadedSSRCorrection(
        SatelliteId(GNSSSystem::GPS, 1),
        GNSSTime(eph.toe.week, 345600.0),
        orbit_correction,
        clock_correction_m,
        &ura_sigma_m));
    EXPECT_NEAR(clock_correction_m, 0.12 + 0.25, 1e-6);
    EXPECT_DOUBLE_EQ(ura_sigma_m, 0.0);

    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, ProcessorLoadsRtcmSsrUraFromFile) {
    const auto rtcm_path = tempFilePath("libgnss_ppp_ssr_rtcm_ura_test.rtcm3");
    std::filesystem::remove(rtcm_path);

    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);

    std::vector<uint8_t> frames = buildGps1060CombinedFrame(1);
    const auto ura_frame = buildGps1061UraFrame(1, 5);
    frames.insert(frames.end(), ura_frame.begin(), ura_frame.end());
    writeBinaryFile(rtcm_path, frames);

    PPPProcessor processor;
    ASSERT_TRUE(processor.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    double ura_sigma_m = 0.0;
    ASSERT_TRUE(processor.interpolateLoadedSSRCorrection(
        SatelliteId(GNSSSystem::GPS, 1),
        GNSSTime(eph.toe.week, 345600.0),
        orbit_correction,
        clock_correction_m,
        &ura_sigma_m));
    EXPECT_NEAR(clock_correction_m, 0.12, 1e-6);
    EXPECT_NEAR(ura_sigma_m, 0.00125, 1e-9);

    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, ProcessorLoadsRtcmSsrCodeBiasFromFile) {
    const auto rtcm_path = tempFilePath("libgnss_ppp_ssr_rtcm_code_bias_test.rtcm3");
    std::filesystem::remove(rtcm_path);

    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);

    std::vector<uint8_t> frames = buildGps1060CombinedFrame(1);
    const auto code_bias_frame = buildGps1059CodeBiasFrame(1, 2, -12);  // -0.12 m on GPS L1 C/A
    frames.insert(frames.end(), code_bias_frame.begin(), code_bias_frame.end());
    writeBinaryFile(rtcm_path, frames);

    PPPProcessor processor;
    ASSERT_TRUE(processor.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));

    Vector3d orbit_correction = Vector3d::Zero();
    double clock_correction_m = 0.0;
    double ura_sigma_m = 0.0;
    std::map<uint8_t, double> code_bias_m;
    ASSERT_TRUE(processor.interpolateLoadedSSRCorrection(
        SatelliteId(GNSSSystem::GPS, 1),
        GNSSTime(eph.toe.week, 345600.0),
        orbit_correction,
        clock_correction_m,
        &ura_sigma_m,
        &code_bias_m));
    ASSERT_EQ(code_bias_m.size(), 1U);
    ASSERT_TRUE(code_bias_m.find(2U) != code_bias_m.end());
    EXPECT_NEAR(code_bias_m.at(2U), -0.12, 1e-9);
    EXPECT_DOUBLE_EQ(ura_sigma_m, 0.0);

    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, ProcessorHasIddProfileHoldsIodeTaggedUpdatesAndRtcmCodeBiases) {
    const auto rtcm_path = tempFilePath("libgnss_ppp_ssr_rtcm_has_idd_test.rtcm3");
    std::filesystem::remove(rtcm_path);

    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);

    // HAS IDD code-bias messages carry a stale epoch; RTCM SSR signal id 0 is
    // GPS L1 C/A and must be remapped to the libgnss++ bias key.
    std::vector<uint8_t> frames = buildGps1059CodeBiasFrame(1, 0, -12, 300000);
    const auto first = buildGps1060CombinedFrame(1, 345600, 77, 1200);   // 0.12 m
    const auto second = buildGps1060CombinedFrame(1, 345610, 78, 2400);  // 0.24 m, new IODE
    frames.insert(frames.end(), first.begin(), first.end());
    frames.insert(frames.end(), second.begin(), second.end());
    writeBinaryFile(rtcm_path, frames);

    PPPProcessor processor;
    ASSERT_TRUE(processor.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::GalileoHasIdd));

    const SatelliteId sat(GNSSSystem::GPS, 1);
    Vector3d orbit = Vector3d::Zero();
    double clock_m = 0.0;
    std::map<uint8_t, double> code_bias_m;
    int iode = -1;
    const auto query = [&](const PPPProcessor& source, double tow) {
        code_bias_m.clear();
        return source.loadedSSRProducts().interpolateCorrection(
            sat, GNSSTime(eph.toe.week, tow), orbit, clock_m, nullptr, &code_bias_m,
            nullptr, nullptr, nullptr, nullptr, nullptr, 0, &iode);
    };
    // Held (not interpolated toward the next update) with the first IODE.
    ASSERT_TRUE(query(processor, 345609.0));
    EXPECT_NEAR(clock_m, 0.12, 1e-9);
    EXPECT_EQ(iode, 77);
    // RTCM bias -0.12 m (added to the pseudorange) on L1 C/A -> internal key 2
    // in the subtract-from-pseudorange convention: +0.12 m.
    ASSERT_EQ(code_bias_m.size(), 1U);
    ASSERT_EQ(code_bias_m.count(2U), 1U);
    EXPECT_NEAR(code_bias_m.at(2U), 0.12, 1e-9);
    ASSERT_TRUE(query(processor, 345610.0));
    EXPECT_NEAR(clock_m, 0.24, 1e-9);
    EXPECT_EQ(iode, 78);
    // The last update is held for up to kHasIddMaxHoldSeconds.
    ASSERT_TRUE(query(processor, 345699.0));
    EXPECT_NEAR(clock_m, 0.24, 1e-9);
    EXPECT_EQ(iode, 78);
    // and not after it.
    EXPECT_FALSE(query(processor, 345700.0));
    EXPECT_FALSE(query(processor, 346000.0));

    // The legacy profile keeps the historical conversion (no IODE tag).
    PPPProcessor legacy;
    ASSERT_TRUE(legacy.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));
    ASSERT_TRUE(query(legacy, 345600.0));
    EXPECT_EQ(iode, -1);

    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, HasIddCodeBiasMappingUsesRtcmSignalIdsAndDropsUnknownIds) {
    const auto rtcm_path = tempFilePath("libgnss_ppp_ssr_rtcm_has_idd_bias_test.rtcm3");
    std::filesystem::remove(rtcm_path);
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);

    std::vector<uint8_t> frames;
    for (const auto& frame : {buildGps1059CodeBiasFrame(1, 10, 25, 300000),   // L2 P
                              buildGps1060CombinedFrame(1, 345600, 77, 0),
                              buildGps1059CodeBiasFrame(1, 17, 99, 300000),   // L1C (D): unmapped
                              buildGps1060CombinedFrame(1, 345610, 77, 0)}) {
        frames.insert(frames.end(), frame.begin(), frame.end());
    }
    writeBinaryFile(rtcm_path, frames);

    PPPProcessor processor;
    ASSERT_TRUE(processor.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::GalileoHasIdd));
    for (const double tow : {345605.0, 345615.0}) {
        Vector3d orbit = Vector3d::Zero();
        double clock_m = 0.0;
        std::map<uint8_t, double> code_bias_m;
        ASSERT_TRUE(processor.interpolateLoadedSSRCorrection(
            SatelliteId(GNSSSystem::GPS, 1), GNSSTime(eph.toe.week, tow), orbit, clock_m,
            nullptr, &code_bias_m));
        ASSERT_EQ(code_bias_m.size(), 1U) << tow;
        EXPECT_NEAR(code_bias_m.at(9U), -0.25, 1e-9) << tow;  // GPS_L2P key
    }
    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, MadocaL6dShadowSelectsFreshCausalSatelliteCorrections) {
    const GNSSTime epoch(2414, 345600.0);
    io::MadocaIonoSnapshot snapshot;
    snapshot.decode_time = algorithms::madoca_core::madocaGtimeFromGpsTime(epoch);
    snapshot.updated_region_id = 7;
    snapshot.correction.rid = 7;
    snapshot.correction.anum = 3;
    const int gps1 = algorithms::madoca_core::rtklibSatelliteNumber(
        SatelliteId(GNSSSystem::GPS, 1));
    ASSERT_GT(gps1, 0);
    snapshot.correction.t0[gps1 - 1] = snapshot.decode_time;
    snapshot.correction.dly[gps1 - 1] = 1.25;
    snapshot.correction.std[gps1 - 1] = 0.15;

    io::MadocaIonoProducts products;
    ASSERT_TRUE(products.addSnapshot(snapshot));
    PPPProcessor processor;
    processor.setMadocaIonoProductsForShadow(products);

    const auto fresh = processor.inspectMadocaL6dShadow(
        {SatelliteId(GNSSSystem::GPS, 1), SatelliteId(GNSSSystem::GPS, 2)},
        epoch + 5.0, 10.0);
    EXPECT_TRUE(fresh.snapshot_available);
    EXPECT_FALSE(fresh.stale);
    EXPECT_DOUBLE_EQ(fresh.age_s, 5.0);
    EXPECT_EQ(fresh.region_id, 7);
    EXPECT_EQ(fresh.area_number, 3);
    EXPECT_EQ(fresh.matched_satellites, 1);

    const auto stale = processor.inspectMadocaL6dShadow(
        {SatelliteId(GNSSSystem::GPS, 1)}, epoch + 11.0, 10.0);
    EXPECT_FALSE(stale.snapshot_available);
    EXPECT_TRUE(stale.stale);
    const auto before = processor.inspectMadocaL6dShadow(
        {SatelliteId(GNSSSystem::GPS, 1)}, epoch - 1.0, 10.0);
    EXPECT_FALSE(before.snapshot_available);
    EXPECT_FALSE(before.stale);

    // --realtime --ssr-latency 4: the snapshot is in hand 4 s after its
    // decode time, and its age still counts from the decode time, so the
    // 10 s limit ends at the same epoch as without a latency.
    PPPProcessor::PPPConfig config;
    config.causal = true;
    config.ssr_latency_s = 4.0;
    PPPProcessor realtime(config);
    realtime.setMadocaIonoProductsForShadow(products);
    const std::vector<SatelliteId> g01 = {SatelliteId(GNSSSystem::GPS, 1)};
    EXPECT_FALSE(realtime.inspectMadocaL6dShadow(g01, epoch + 3.0, 10.0).snapshot_available);
    const auto in_hand = realtime.inspectMadocaL6dShadow(g01, epoch + 5.0, 10.0);
    EXPECT_TRUE(in_hand.snapshot_available);
    EXPECT_DOUBLE_EQ(in_hand.age_s, 5.0);
    EXPECT_TRUE(realtime.inspectMadocaL6dShadow(g01, epoch + 10.0, 10.0).snapshot_available);
    const auto too_old = realtime.inspectMadocaL6dShadow(g01, epoch + 11.0, 10.0);
    EXPECT_FALSE(too_old.snapshot_available);
    EXPECT_TRUE(too_old.stale);
}

TEST(PPPTest, ProcessorProducesConvergedFloatSolutionWithSyntheticPreciseProducts) {
    const auto sp3_path = tempFilePath("libgnss_ppp_processor_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_processor_test.clk");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);

    const Vector3d true_receiver_position = geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 45.0);
    const Vector3d approximate_receiver_position = true_receiver_position + Vector3d(8.0, -5.0, 3.0);
    const auto satellites = makeSyntheticSatellites(true_receiver_position);

    const GNSSTime first_time = makeTime(2026, 3, 26, 1, 0, 0.0);
    const GNSSTime last_precise_time = first_time + 600.0;
    writeTextFile(sp3_path, buildSp3Text(satellites, first_time, last_precise_time));
    writeTextFile(clk_path, buildClockText(satellites, first_time, last_precise_time));

    PPPProcessor::PPPConfig ppp_config;
    ppp_config.use_precise_orbits = true;
    ppp_config.use_precise_clocks = true;
    ppp_config.orbit_file_path = sp3_path.string();
    ppp_config.clock_file_path = clk_path.string();
    ppp_config.convergence_min_epochs = 5;
    ppp_config.convergence_threshold_horizontal = 0.2;
    ppp_config.estimate_troposphere = false;
    ppp_config.enable_ambiguity_resolution = false;
    ppp_config.kinematic_mode = false;
    // The synthetic observations do not model solid-earth-tide displacement,
    // so disable both tide paths to keep this convergence test independent
    // of which tide model is the default.
    ppp_config.apply_solid_earth_tides = false;

    PPPProcessor processor(ppp_config);
    ProcessorConfig processor_config;
    processor_config.mode = PositioningMode::PPP;
    processor_config.min_satellites = 4;
    processor_config.use_precise_orbits = true;
    processor_config.use_precise_clocks = true;
    processor_config.orbit_file_path = sp3_path.string();
    processor_config.clock_file_path = clk_path.string();
    ASSERT_TRUE(processor.initialize(processor_config));

    NavigationData nav_data;
    PositionSolution last_solution;
    for (int i = 0; i < kSyntheticPreciseEpochs; ++i) {
        const ObservationData epoch = makeSyntheticEpoch(
            first_time + 30.0 * static_cast<double>(i),
            true_receiver_position,
            approximate_receiver_position,
            satellites);
        last_solution = processor.processEpoch(epoch, nav_data);
        ASSERT_TRUE(last_solution.isValid());
        EXPECT_EQ(last_solution.status, SolutionStatus::PPP_FLOAT);
        EXPECT_GE(last_solution.num_satellites, 6);
    }

    EXPECT_LT((last_solution.position_ecef - true_receiver_position).norm(), 1.0);
    EXPECT_LT(last_solution.residual_rms, 0.2);

    const auto stats = processor.getStats();
    EXPECT_EQ(stats.total_epochs, static_cast<unsigned>(kSyntheticPreciseEpochs));
    EXPECT_EQ(stats.valid_solutions, static_cast<unsigned>(kSyntheticPreciseEpochs));

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
}

TEST(PPPTest, ProcessorAppliesAtmosphericCorrectionsFromSampledSSRWithPreciseProducts) {
    const auto sp3_path = tempFilePath("libgnss_ppp_atmos_processor_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_atmos_processor_test.clk");
    const auto ssr_path = tempFilePath("libgnss_ppp_atmos_processor_test.csv");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
    std::filesystem::remove(ssr_path);

    const Vector3d true_receiver_position =
        geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 45.0);
    const Vector3d approximate_receiver_position =
        true_receiver_position + Vector3d(15.0, -10.0, 6.0);
    const auto satellites = makeSyntheticSatellites(true_receiver_position);

    const GNSSTime first_time = makeTime(2026, 3, 26, 3, 0, 0.0);
    const GNSSTime last_precise_time = first_time + 600.0;
    writeTextFile(sp3_path, buildSp3Text(satellites, first_time, last_precise_time));
    writeTextFile(clk_path, buildClockText(satellites, first_time, last_precise_time));
    writeTextFile(
        ssr_path,
        buildAtmosphericSsrText(satellites, true_receiver_position, first_time, 2.3, 12.0));

    PPPProcessor::PPPConfig base_config;
    base_config.use_precise_orbits = true;
    base_config.use_precise_clocks = true;
    base_config.orbit_file_path = sp3_path.string();
    base_config.clock_file_path = clk_path.string();
    base_config.use_ionosphere_free = false;
    base_config.estimate_troposphere = false;
    base_config.enable_ambiguity_resolution = false;
    base_config.convergence_min_epochs = 1;
    base_config.kinematic_mode = false;

    PPPProcessor corrected_processor(base_config);
    PPPProcessor::PPPConfig atmos_config = base_config;
    atmos_config.use_ssr_corrections = true;
    atmos_config.ssr_file_path = ssr_path.string();
    PPPProcessor atmos_processor(atmos_config);

    ProcessorConfig processor_config;
    processor_config.mode = PositioningMode::PPP;
    processor_config.min_satellites = 4;
    processor_config.use_precise_orbits = true;
    processor_config.use_precise_clocks = true;
    processor_config.orbit_file_path = sp3_path.string();
    processor_config.clock_file_path = clk_path.string();
    ASSERT_TRUE(corrected_processor.initialize(processor_config));
    ASSERT_TRUE(atmos_processor.initialize(processor_config));

    NavigationData nav_data;
    PositionSolution baseline_solution;
    PositionSolution corrected_solution;
    for (int i = 0; i < 3; ++i) {
        const ObservationData epoch = makeSyntheticEpochWithAtmosphericBiases(
            first_time + 30.0 * static_cast<double>(i),
            true_receiver_position,
            approximate_receiver_position,
            satellites,
            2.3,
            12.0);
        baseline_solution = corrected_processor.processEpoch(epoch, nav_data);
        corrected_solution = atmos_processor.processEpoch(epoch, nav_data);
    }

    ASSERT_TRUE(baseline_solution.isValid());
    ASSERT_TRUE(corrected_solution.isValid());
    EXPECT_GT(atmos_processor.getLastAppliedAtmosphericTroposphereCorrections(), 0);
    EXPECT_GT(atmos_processor.getLastAppliedAtmosphericIonosphereCorrections(), 0);
    EXPECT_GT(atmos_processor.getLastAppliedAtmosphericTroposphereMeters(), 0.0);
    EXPECT_GT(atmos_processor.getLastAppliedAtmosphericIonosphereMeters(), 0.0);
    EXPECT_LT(corrected_solution.residual_rms, baseline_solution.residual_rms);
    EXPECT_LT(
        (corrected_solution.position_ecef - true_receiver_position).norm(),
        (baseline_solution.position_ecef - true_receiver_position).norm());
    EXPECT_LT(corrected_solution.residual_rms, 3.0);

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
    std::filesystem::remove(ssr_path);
}

TEST(PPPTest, ProcessorUsesModeledTroposphereWhenZenithStateIsDisabled) {
    const auto sp3_path = tempFilePath("libgnss_ppp_modeled_trop_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_modeled_trop_test.clk");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);

    const Vector3d true_receiver_position =
        geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 45.0);
    const Vector3d approximate_receiver_position =
        true_receiver_position + Vector3d(10.0, -7.0, 5.0);
    const auto satellites = makeSyntheticSatellites(true_receiver_position);

    const GNSSTime first_time = makeTime(2026, 3, 26, 4, 0, 0.0);
    const GNSSTime last_precise_time = first_time + 600.0;
    writeTextFile(sp3_path, buildSp3Text(satellites, first_time, last_precise_time));
    writeTextFile(clk_path, buildClockText(satellites, first_time, last_precise_time));

    PPPProcessor::PPPConfig ppp_config;
    ppp_config.use_precise_orbits = true;
    ppp_config.use_precise_clocks = true;
    ppp_config.orbit_file_path = sp3_path.string();
    ppp_config.clock_file_path = clk_path.string();
    ppp_config.use_ionosphere_free = true;
    ppp_config.estimate_troposphere = false;
    ppp_config.enable_ambiguity_resolution = false;
    ppp_config.convergence_min_epochs = 1;
    ppp_config.kinematic_mode = false;

    PPPProcessor processor(ppp_config);
    ProcessorConfig processor_config;
    processor_config.mode = PositioningMode::PPP;
    processor_config.min_satellites = 4;
    processor_config.use_precise_orbits = true;
    processor_config.use_precise_clocks = true;
    processor_config.orbit_file_path = sp3_path.string();
    processor_config.clock_file_path = clk_path.string();
    ASSERT_TRUE(processor.initialize(processor_config));

    NavigationData nav_data;
    PositionSolution solution;
    for (int i = 0; i < 8; ++i) {
        const ObservationData epoch = makeSyntheticEpochWithAtmosphericBiases(
            first_time + 30.0 * static_cast<double>(i),
            true_receiver_position,
            approximate_receiver_position,
            satellites,
            2.3,
            0.0);
        solution = processor.processEpoch(epoch, nav_data);
    }

    ASSERT_TRUE(solution.isValid());
    EXPECT_LT(solution.residual_rms, 1.0);
    EXPECT_LT(
        (solution.position_ecef - true_receiver_position).norm(),
        (approximate_receiver_position - true_receiver_position).norm());

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
}

TEST(PPPTest, ProcessorFixesSyntheticAmbiguitiesWithPreciseProducts) {
    const auto sp3_path = tempFilePath("libgnss_ppp_ar_test.sp3");
    const auto clk_path = tempFilePath("libgnss_ppp_ar_test.clk");
    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);

    const Vector3d true_receiver_position = geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 45.0);
    const Vector3d approximate_receiver_position = true_receiver_position + Vector3d(8.0, -5.0, 3.0);
    const auto satellites = makeSyntheticSatellites(true_receiver_position);

    const GNSSTime first_time = makeTime(2026, 3, 26, 2, 0, 0.0);
    const GNSSTime last_precise_time = first_time + 600.0;
    writeTextFile(sp3_path, buildSp3Text(satellites, first_time, last_precise_time));
    writeTextFile(clk_path, buildClockText(satellites, first_time, last_precise_time));

    PPPProcessor::PPPConfig ppp_config;
    ppp_config.use_precise_orbits = true;
    ppp_config.use_precise_clocks = true;
    ppp_config.orbit_file_path = sp3_path.string();
    ppp_config.clock_file_path = clk_path.string();
    ppp_config.convergence_min_epochs = 4;
    ppp_config.convergence_threshold_horizontal = 0.2;
    ppp_config.estimate_troposphere = false;
    ppp_config.enable_ambiguity_resolution = true;
    ppp_config.ar_ratio_threshold = 2.0;
    ppp_config.kinematic_mode = false;

    PPPProcessor processor(ppp_config);
    ProcessorConfig processor_config;
    processor_config.mode = PositioningMode::PPP;
    processor_config.min_satellites = 4;
    processor_config.use_precise_orbits = true;
    processor_config.use_precise_clocks = true;
    processor_config.orbit_file_path = sp3_path.string();
    processor_config.clock_file_path = clk_path.string();
    ASSERT_TRUE(processor.initialize(processor_config));

    NavigationData nav_data;
    PositionSolution last_solution;
    bool saw_fixed_solution = false;
    int best_fixed_ambiguities = 0;
    double best_ratio = 0.0;
    for (int i = 0; i < kSyntheticPreciseEpochs; ++i) {
        const ObservationData epoch = makeSyntheticEpoch(
            first_time + 30.0 * static_cast<double>(i),
            true_receiver_position,
            approximate_receiver_position,
            satellites);
        last_solution = processor.processEpoch(epoch, nav_data);
        ASSERT_TRUE(last_solution.isValid());
        if (last_solution.status == SolutionStatus::PPP_FIXED) {
            saw_fixed_solution = true;
            best_fixed_ambiguities =
                std::max(best_fixed_ambiguities, last_solution.num_fixed_ambiguities);
            best_ratio = std::max(best_ratio, last_solution.ratio);
        }
    }

    EXPECT_LT((last_solution.position_ecef - true_receiver_position).norm(), 1.0);
    EXPECT_GE(last_solution.ratio, 0.0);
    EXPECT_GE(last_solution.num_fixed_ambiguities, 0);
    const auto& convergence = processor.getConvergenceTelemetry();
    EXPECT_GE(convergence.evaluated_epochs, 4u);
    EXPECT_EQ(convergence.required_window_epochs, 4u);
    EXPECT_EQ(convergence.position_deviation_threshold_m, 0.2);
    EXPECT_EQ(convergence.policy, "legacy-3d");
    EXPECT_NE(convergence.gate_reason, "not_evaluated");
    if (saw_fixed_solution) {
        EXPECT_GE(best_fixed_ambiguities, 1);
        EXPECT_GT(best_ratio, 2.0);
    }

    std::filesystem::remove(sp3_path);
    std::filesystem::remove(clk_path);
}

TEST(PPPTest, ConvergenceWindowReportsEcefHorizontalAndVerticalComponents) {
    const double latitude = 35.0 * M_PI / 180.0;
    const double longitude = 139.0 * M_PI / 180.0;
    const Vector3d center = geodetic2ecef(latitude, longitude, 45.0);
    const Vector3d offset_enu(3.0, 4.0, 2.0);
    const std::vector<Vector3d> positions = {
        center + enu2ecef(offset_enu, latitude, longitude),
        center - enu2ecef(offset_enu, latitude, longitude),
    };

    const PPPConvergenceWindowMetrics metrics =
        evaluatePPPConvergenceWindow(positions);
    EXPECT_NEAR(metrics.max_ecef_3d_m, std::sqrt(29.0), 1e-6);
    EXPECT_NEAR(metrics.max_horizontal_m, 5.0, 1e-6);
    EXPECT_NEAR(metrics.max_vertical_m, 2.0, 1e-6);
}

TEST(PPPMultifrequencyTest, UsesMadocalibFrequencyOrdinalOrder) {
    using algorithms::ppp_multifrequency::signalsForFrequencyOrdinal;

    EXPECT_EQ(signalsForFrequencyOrdinal(SatelliteId(GNSSSystem::GPS, 1), 2),
              std::vector<SignalType>({SignalType::GPS_L5}));
    EXPECT_EQ(signalsForFrequencyOrdinal(SatelliteId(GNSSSystem::Galileo, 1), 2),
              std::vector<SignalType>({SignalType::GAL_E5B}));
    EXPECT_EQ(signalsForFrequencyOrdinal(SatelliteId(GNSSSystem::Galileo, 1), 3),
              std::vector<SignalType>({SignalType::GAL_E6}));
    EXPECT_EQ(signalsForFrequencyOrdinal(SatelliteId(GNSSSystem::QZSS, 1), 2),
              std::vector<SignalType>({SignalType::QZS_L2C}));
    EXPECT_EQ(signalsForFrequencyOrdinal(SatelliteId(GNSSSystem::BeiDou, 18), 2),
              std::vector<SignalType>({SignalType::BDS_B2I}));
    EXPECT_EQ(signalsForFrequencyOrdinal(SatelliteId(GNSSSystem::BeiDou, 19), 2),
              std::vector<SignalType>({SignalType::BDS_B2A}));
    EXPECT_TRUE(signalsForFrequencyOrdinal(
                    SatelliteId(GNSSSystem::BeiDou, 19), 3).empty());
}

TEST(PPPMultifrequencyTest, PreservesMadocalibBeiDouExactBiasIdentity) {
    namespace identity = algorithms::ppp_bias_identity;
    namespace parity = algorithms::madoca_parity;

    EXPECT_EQ(identity::rtklibCodeForObservationType("C2I"), parity::kCodeL2I);
    EXPECT_EQ(identity::rtklibCodeForObservationType("L2I"), parity::kCodeL2I);
    EXPECT_EQ(identity::rtklibCodeForObservationType("C6I"), parity::kCodeL6I);
    EXPECT_EQ(identity::rtklibCodeForObservationType("L6I"), parity::kCodeL6I);
    EXPECT_EQ(identity::rtklibCodeForObservationType("C5P"), parity::kCodeL5P);
    EXPECT_EQ(identity::rtklibCodeForObservationType("L5P"), parity::kCodeL5P);
    EXPECT_EQ(identity::madocaBiasIdentityIdForObservation(
                  GNSSSystem::BeiDou, SignalType::BDS_B1I, "C2I", true),
              static_cast<std::uint8_t>(parity::kCodeL2I));
}

TEST(PPPMultifrequencyTest, FindsClasGalileoBiasOnTheSameFrequencyBand) {
    namespace identity = algorithms::ppp_bias_identity;
    namespace parity = algorithms::madoca_parity;

    EXPECT_EQ(identity::rtklibCodeBand(parity::kCodeL1C), '1');
    EXPECT_EQ(identity::rtklibCodeBand(parity::kCodeL5Q), '5');
    EXPECT_EQ(identity::rtklibCodeBand(parity::kCodeNone), 0);

    // CLAS Galileo code biases on PPC: E1 B+C (L1X) and E5a I+Q (L5X).
    std::map<std::uint8_t, double> biases = {
        {static_cast<std::uint8_t>(parity::kCodeL1X), 0.0},
        {static_cast<std::uint8_t>(parity::kCodeL5X), -0.16},
    };
    EXPECT_EQ(identity::sameBandBiasCode(biases, parity::kCodeL1C), parity::kCodeL1X);
    EXPECT_EQ(identity::sameBandBiasCode(biases, parity::kCodeL5Q), parity::kCodeL5X);
    EXPECT_EQ(identity::sameBandBiasCode(biases, parity::kCodeL7Q), parity::kCodeNone);

    // An explicitly invalid cell does not count as a bias.
    biases[static_cast<std::uint8_t>(parity::kCodeL5X)] =
        std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(identity::sameBandBiasCode(biases, parity::kCodeL5Q), parity::kCodeNone);
}

TEST(PPPMultifrequencyTest, UsesMadocalibHeaderFrequencySlotWithoutFallback) {
    namespace identity = algorithms::ppp_bias_identity;
    ObservationData epoch;
    const SatelliteId satellite(GNSSSystem::GPS, 27);

    Observation fallback;
    fallback.satellite = satellite;
    fallback.signal = SignalType::GPS_L2C;
    fallback.pseudorange_observation_type = "C2L";
    fallback.carrier_phase_observation_type = "L2L";

    Observation exact = fallback;
    exact.pseudorange_observation_type = "C2W";
    exact.carrier_phase_observation_type = "L2W";
    epoch.setRinexFrequencySlot(GNSSSystem::GPS, 1, "2W");
    epoch.addRinexTrackingObservation("2W", exact);

    EXPECT_EQ(
        identity::madocaFrequencySlotObservation(epoch, satellite, 1, &fallback),
        epoch.getRinexTrackingObservation(satellite, "2W"));
    EXPECT_EQ(
        identity::madocaFrequencySlotObservation(
            epoch, SatelliteId(GNSSSystem::GPS, 31), 1, &fallback),
        nullptr);
}

TEST(PPPMultifrequencyTest, TakesGpsC1wRangeForPreciseClocks) {
    namespace identity = algorithms::ppp_bias_identity;
    ObservationData epoch;
    const SatelliteId satellite(GNSSSystem::GPS, 27);

    Observation ca;
    ca.satellite = satellite;
    ca.signal = SignalType::GPS_L1CA;
    ca.pseudorange_observation_type = "C1C";
    ca.carrier_phase_observation_type = "L1C";
    ca.has_pseudorange = true;
    ca.pseudorange = 20200000.0;
    ca.has_carrier_phase = true;
    ca.carrier_phase = 106000000.0;

    // No C1W in the epoch: C1C stays.
    Observation selected;
    EXPECT_FALSE(identity::gpsL1PCodeForPreciseClocks(epoch, ca, selected));

    Observation p = ca;
    p.pseudorange_observation_type = "C1W";
    p.carrier_phase_observation_type = "L1W";
    p.pseudorange = 20200000.45;
    p.carrier_phase = 106000000.25;
    epoch.addRinexTrackingObservation("1W", p);

    ASSERT_TRUE(identity::gpsL1PCodeForPreciseClocks(epoch, ca, selected));
    EXPECT_EQ(selected.pseudorange_observation_type, "C1W");
    EXPECT_DOUBLE_EQ(selected.pseudorange, 20200000.45);
    // The carrier phase stays on L1 C/A.
    EXPECT_EQ(selected.carrier_phase_observation_type, "L1C");
    EXPECT_DOUBLE_EQ(selected.carrier_phase, 106000000.0);

    // A missing C1W range, another primary code, another system: unchanged.
    Observation empty_p = p;
    empty_p.has_pseudorange = false;
    epoch.addRinexTrackingObservation("1W", empty_p);
    EXPECT_FALSE(identity::gpsL1PCodeForPreciseClocks(epoch, ca, selected));
    epoch.addRinexTrackingObservation("1W", p);
    Observation l1c = ca;
    l1c.pseudorange_observation_type = "C1L";
    EXPECT_FALSE(identity::gpsL1PCodeForPreciseClocks(epoch, l1c, selected));
    Observation qzss = ca;
    qzss.satellite = SatelliteId(GNSSSystem::QZSS, 27);
    EXPECT_FALSE(identity::gpsL1PCodeForPreciseClocks(epoch, qzss, selected));
}

TEST(PPPMultifrequencyTest, SeparatesMadocalibBeiDouGenerationsForDoubleDifferences) {
    const auto bds2 = ppp_ar::ambiguityDdGroup(
        SatelliteId(GNSSSystem::BeiDou, 18));
    const auto bds3 = ppp_ar::ambiguityDdGroup(
        SatelliteId(GNSSSystem::BeiDou, 19));

    EXPECT_NE(bds2, bds3);
    EXPECT_EQ(ppp_ar::ambiguityDdGroup(SatelliteId(GNSSSystem::GPS, 19)),
              std::make_pair(GNSSSystem::GPS, 0));
    EXPECT_NE(algorithms::ppp_multifrequency::receiverFrequencyBiasKey(
                  SatelliteId(GNSSSystem::BeiDou, 18), 2),
              algorithms::ppp_multifrequency::receiverFrequencyBiasKey(
                  SatelliteId(GNSSSystem::BeiDou, 19), 2));
}

TEST(PPPMultifrequencyTest, MatchesMadocalibIonosphereAndAmbiguityEquations) {
    using algorithms::ppp_multifrequency::ambiguitySeedMeters;
    using algorithms::ppp_multifrequency::ionosphereScale;

    constexpr double f1 = 1575.42e6;
    constexpr double f3 = 1207.14e6;
    constexpr double ion_l1 = 4.25;
    constexpr double carrier_m = 20200012.5;
    constexpr double code_m = 20200003.0;
    const double expected_scale = (f1 / f3) * (f1 / f3);

    EXPECT_NEAR(ionosphereScale(f1, f3), expected_scale, 1e-15);
    EXPECT_NEAR(ambiguitySeedMeters(carrier_m, code_m, ion_l1, f1, f3),
                carrier_m - code_m + 2.0 * ion_l1 * expected_scale,
                1e-12);
    EXPECT_EQ(ionosphereScale(0.0, f3), 0.0);
}

TEST(PPPMultifrequencyTest, MatchesMadocalibExtraWideLaneDoubleDifference) {
    using algorithms::ppp_multifrequency::extraWideLaneDoubleDifferenceCycles;

    constexpr double lambda2 = 0.2442102134;
    constexpr double lambda3 = 0.2548280488;
    constexpr double ref_n2_cycles = 120.25;
    constexpr double ref_n3_cycles = 80.10;
    constexpr double sat_n2_cycles = 105.05;
    constexpr double sat_n3_cycles = 65.02;
    const double value = extraWideLaneDoubleDifferenceCycles(
        ref_n2_cycles * lambda2, lambda2,
        ref_n3_cycles * lambda3, lambda3,
        sat_n2_cycles * lambda2, lambda2,
        sat_n3_cycles * lambda3, lambda3);

    EXPECT_NEAR(value,
                (ref_n2_cycles - ref_n3_cycles) -
                    (sat_n2_cycles - sat_n3_cycles),
                1e-12);
    EXPECT_NEAR(value, 0.12, 1e-12);
}

using namespace libgnss::ppp_clas_epoch_internal;

TEST(PPPEnvOverridesTest, ClasReceiverTideKnobsAreOffByDefaultAndStrict) {
    ScopedEnvironmentVariable tide("GNSS_PPP_CLAS_RECEIVER_TIDE");
    ScopedEnvironmentVariable permanent("GNSS_PPP_CLAS_TIDE_NO_PERMANENT");
    ScopedEnvironmentVariable blq("GNSS_PPP_CLAS_GRID_BLQ");

    tide.clear();
    permanent.clear();
    blq.clear();
    auto overrides = PPPEnvOverrides::fromEnvironment();
    EXPECT_FALSE(overrides.clas_receiver_tide);
    EXPECT_FALSE(overrides.clas_tide_no_permanent);
    EXPECT_TRUE(overrides.clas_grid_blq_path.empty());

    for (const char* invalid : {"", "0", "2", "true", "1trailing"}) {
        tide.set(invalid);
        permanent.set(invalid);
        overrides = PPPEnvOverrides::fromEnvironment();
        EXPECT_FALSE(overrides.clas_receiver_tide) << "value=" << invalid;
        EXPECT_FALSE(overrides.clas_tide_no_permanent) << "value=" << invalid;
    }

    tide.set("1");
    permanent.set("1");
    blq.set("/tmp/clas_grid.blq");
    overrides = PPPEnvOverrides::fromEnvironment();
    EXPECT_TRUE(overrides.clas_receiver_tide);
    EXPECT_TRUE(overrides.clas_tide_no_permanent);
    EXPECT_EQ(overrides.clas_grid_blq_path, "/tmp/clas_grid.blq");
}

TEST(PPPClasTideTest, PermanentDeformationTermMatchesMrtklibOptBit8) {
    // MRTKLIB tide_solid() adds du=0.1196*(1.5*sin^2(phi)-0.5) up and
    // dn=0.0247*sin(2*phi) north only when tidedisp() opt has bit 8, which
    // clas_osr_zdres() (opt=5) never sets.
    const Vector3d tokyo_ecef(-3961765.5, 3349009.3, 3698311.5);
    const double mjd_utc = 60514.05;
    const Vector3d with_term =
        mrtklibClasSolidTide(tokyo_ecef, mjd_utc, true);
    const Vector3d without_term =
        mrtklibClasSolidTide(tokyo_ecef, mjd_utc, false);
    const double latitude = std::asin(tokyo_ecef.z() / tokyo_ecef.norm());
    const double longitude = std::atan2(tokyo_ecef.y(), tokyo_ecef.x());
    const double up = 0.1196 * (1.5 * std::pow(std::sin(latitude), 2) - 0.5);
    const double north = 0.0247 * std::sin(2.0 * latitude);
    const Vector3d expected =
        enu2ecef(Vector3d(0.0, north, up), latitude, longitude);
    EXPECT_NEAR((with_term - without_term - expected).norm(), 0.0, 1e-12);
    EXPECT_GT((with_term - without_term).norm(), 0.02);
    // The default argument keeps the historical behavior.
    EXPECT_EQ(mrtklibClasSolidTide(tokyo_ecef, mjd_utc), with_term);
    // MRTKLIB's solid tide at this site/epoch is ~(+0.055 E, -0.021 N,
    // +0.122 U) m including pole tide: the permanent-free north term is
    // negative while the legacy term flips it to ~0.
    const Vector3d enu_without =
        ecef2enu(without_term, 35.6676 * M_PI / 180.0, 139.7911 * M_PI / 180.0);
    const Vector3d enu_with =
        ecef2enu(with_term, 35.6676 * M_PI / 180.0, 139.7911 * M_PI / 180.0);
    EXPECT_LT(enu_without.y(), -0.01);
    EXPECT_NEAR(enu_with.y() - enu_without.y(), north, 1e-4);
}

TEST(PPPClasTideTest, ClasGridBlqParserReadsNetworkGridRecords) {
    std::istringstream input(
        "$$ header\n"
        "$$ END HEADER\n"
        "$$\n"
        "  7-17     \n"
        "$$ FES2004_PP ID: 2020-03-23 09:37:09\n"
        "$$ 7-17,   RADI TANG  lon/lat:  140.0300   35.8500    0.000\n"
        "  .00799 .00419 .00123 .00124 .01091 .00848 .00361 .00168 .00034 .00010 .00004\n"
        "  .00259 .00132 .00034 .00037 .00219 .00179 .00073 .00035 .00010 .00003 .00001\n"
        "  .00227 .00078 .00047 .00018 .00194 .00147 .00064 .00029 .00004 .00004 .00004\n"
        "    52.6   72.7   58.9   67.1 -136.5 -154.9 -136.4 -162.6  -13.8  -32.3  -15.2\n"
        "   -14.0   24.6  -26.2   25.2 -170.7  169.5 -170.4  161.7  -34.5  -49.3  -29.8\n"
        "   -79.8  -63.6  -90.5  -68.0   86.0   67.5   86.6   56.0   46.9   33.6    4.8\n"
        "$$\n"
        "  7-18     \n"
        "  .1 .2 .3\n"
        "$$\n"
        "  11-3     \n"
        "  .00100 .00100 .00100 .00100 .00100 .00100 .00100 .00100 .00100 .00100 .00100\n"
        "  .00200 .00200 .00200 .00200 .00200 .00200 .00200 .00200 .00200 .00200 .00200\n"
        "  .00300 .00300 .00300 .00300 .00300 .00300 .00300 .00300 .00300 .00300 .00300\n"
        "     1.0    2.0    3.0    4.0    5.0    6.0    7.0    8.0    9.0   10.0   11.0\n"
        "     1.0    2.0    3.0    4.0    5.0    6.0    7.0    8.0    9.0   10.0   11.0\n"
        "     1.0    2.0    3.0    4.0    5.0    6.0    7.0    8.0    9.0   10.0   11.0\n");
    const auto table = parseClasGridBlq(input);
    // The truncated 7-18 record is dropped, the others are keyed by (net, grid).
    ASSERT_EQ(table.size(), 2u);
    ASSERT_EQ(table.count({7, 17}), 1u);
    ASSERT_EQ(table.count({11, 3}), 1u);
    EXPECT_EQ(table.count({7, 18}), 0u);
    // The runtime table reproduces the embedded tokyo/run2 7-17 record.
    EXPECT_EQ(table.at({7, 17}), kTokyoClasBlq[0]);
    EXPECT_DOUBLE_EQ(table.at({11, 3})[2][5], 0.003);
    EXPECT_DOUBLE_EQ(table.at({11, 3})[5][10], 11.0);
}

TEST(PPPClasTideTest, ReceiverTideStaysDisabledForForeignNetworkByDefault) {
    if (pppEnvOverrides().clas_receiver_tide) {
        GTEST_SKIP() << "GNSS_PPP_CLAS_RECEIVER_TIDE is set in this process";
    }
    const Vector3d nagoya_ecef(-3810226.6, 3567862.1, 3652911.4);
    const GNSSTime time(2323, 556000.0);
    const std::array<double, 4> weights{{0.25, 0.25, 0.25, 0.25}};
    // Legacy behavior: only network 7 receives a tide displacement.
    EXPECT_EQ(mrtklibTokyoClasTideDisplacement(nagoya_ecef, time, 8, weights),
              Vector3d::Zero());
}

// --- MADOCA per-frequency path: 50 m phase prefit floor + post-fit screening ---

namespace libgnss {

// Befriended by PPPProcessor (see ppp.hpp) to drive formMeasurementEquations
// with a hand-built filter state.
struct PPPProcessorTestAccess {
    using Obs = PPPProcessor::IonosphereFreeObs;

    static PPPProcessor::PPPConfig& config(PPPProcessor& p) { return p.ppp_config_; }

    static bool positionResetToSeed(const PPPProcessor& p) {
        return p.position_reset_to_seed_this_epoch_;
    }

    // The updateFilter() post-fit commit decision for a given epoch state.
    static bool postfitScoreRejectsEpoch(PPPProcessor& p,
                                         bool reset_to_seed_this_epoch,
                                         bool kinematic,
                                         bool low_dynamics,
                                         bool reset_position_each_epoch,
                                         double score) {
        p.position_reset_to_seed_this_epoch_ = reset_to_seed_this_epoch;
        p.ppp_config_.kinematic_mode = kinematic;
        p.ppp_config_.low_dynamics_mode = low_dynamics;
        p.ppp_config_.reset_kinematic_position_to_spp_each_epoch = reset_position_each_epoch;
        return p.madocaPostfitScoreRejectsEpoch(true, 8, score);
    }

    // initializeFilter() from a seed position; returns the Galileo receiver
    // clock state index (-1: Galileo shares the GPS clock).
    static int galileoClockIndexAfterInit(PPPProcessor& p,
                                          const ObservationData& obs,
                                          const NavigationData& nav,
                                          const Vector3d& seed_position) {
        PositionSolution seed;
        seed.status = SolutionStatus::SPP;
        seed.num_satellites = 8;
        seed.position_ecef = seed_position;
        if (!p.initializeFilter(obs, nav, &seed)) {
            return -2;
        }
        return p.filter_state_.gal_clock_index;
    }

    // Runs applyPreciseCorrections() for observations seen from `receiver`
    // (a minimal filter state holding only that position).
    static void applyCorrections(PPPProcessor& p,
                                 std::vector<Obs>& observations,
                                 const NavigationData& nav,
                                 const GNSSTime& time,
                                 const Vector3d& receiver) {
        auto& fs = p.filter_state_;
        fs.pos_index = 0;
        fs.clock_index = 6;
        fs.trop_index = 8;
        fs.total_states = 10;
        fs.state = VectorXd::Zero(fs.total_states);
        fs.state.segment(fs.pos_index, 3) = receiver;
        fs.covariance = MatrixXd::Identity(fs.total_states, fs.total_states);
        p.applyPreciseCorrections(observations, nav, time);
    }

    // Runs predictState() on a minimal broadcast-model filter (position, clock,
    // troposphere states only) with a valid SPP seed.
    static void predictFromSeed(PPPProcessor& p,
                                bool kinematic,
                                bool low_dynamics,
                                bool reset_position_each_epoch,
                                bool seed_valid) {
        p.ppp_config_.kinematic_mode = kinematic;
        p.ppp_config_.low_dynamics_mode = low_dynamics;
        p.ppp_config_.reset_kinematic_position_to_spp_each_epoch = reset_position_each_epoch;
        p.precise_products_loaded_ = false;
        p.filter_initialized_ = true;
        auto& fs = p.filter_state_;
        fs.total_states = 10;
        fs.state = VectorXd::Zero(fs.total_states);
        fs.covariance = MatrixXd::Identity(fs.total_states, fs.total_states);
        PositionSolution seed;
        seed.status = seed_valid ? SolutionStatus::SPP : SolutionStatus::NONE;
        seed.num_satellites = 8;
        seed.position_ecef = geodetic2ecef(35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 50.0);
        seed.receiver_clock_bias = 12.0;
        p.predictState(1.0, &seed);
    }

    // One GPS satellite carrying L1/L2/L5 code and phase rows whose code
    // residuals are zero and whose phase residuals are all `phase_offset_m`.
    // Returns the phase row bands that survived the prefit gate.
    static std::vector<std::string> phaseBands(PPPProcessor& p,
                                               bool madoca,
                                               bool converged,
                                               bool kinematic,
                                               double phase_offset_m) {
        p.env_overrides_ = PPPEnvOverrides{};
        p.ppp_config_.use_ionosphere_free = false;
        p.ppp_config_.estimate_ionosphere = true;
        p.ppp_config_.use_clas_osr_filter = false;
        p.ppp_config_.kinematic_mode = kinematic;
        p.ppp_config_.enable_outlier_detection = true;
        p.ssr_products_loaded_ = true;
        p.require_coherent_ssr_ = madoca;
        p.converged_ = converged;

        const SatelliteId sat(GNSSSystem::GPS, 5);
        const Vector3d receiver = geodetic2ecef(
            35.0 * M_PI / 180.0, 139.0 * M_PI / 180.0, 50.0);
        const Vector3d satellite = receiver + Vector3d(8.0e6, 6.0e6, 20.0e6);
        const double range = geodist(satellite, receiver);

        auto& fs = p.filter_state_;
        fs.pos_index = 0;
        fs.clock_index = 6;
        fs.trop_index = 8;
        const int iono_index = 9;
        const int n1_index = 10;
        const int n2_index = 11;
        const int n3_index = 12;
        const int ifb_index = 13;
        fs.total_states = 14;
        fs.state = VectorXd::Zero(fs.total_states);
        fs.covariance = MatrixXd::Identity(fs.total_states, fs.total_states);
        fs.ionosphere_indices[sat] = iono_index;
        fs.ambiguity_indices[sat] = n1_index;
        fs.ambiguity_l2_indices[sat] = n2_index;
        fs.additional_ambiguity_indices[{sat, SignalType::GPS_L5}] = n3_index;
        fs.receiver_frequency_bias_indices
            [algorithms::ppp_multifrequency::receiverFrequencyBiasKey(sat, 2)] =
                ifb_index;

        auto& ambiguity = p.ambiguity_states_[sat];
        ambiguity.needs_reinitialization = false;
        ambiguity.lock_count = 5;
        ambiguity.frequency_lifecycle[SignalType::GPS_L5].lock_count = 5;

        Obs obs;
        obs.satellite = sat;
        obs.valid = true;
        obs.has_carrier_phase = true;
        obs.has_carrier_phase_l2 = true;
        obs.has_l2 = true;
        obs.receiver_position = receiver;
        obs.satellite_position = satellite;
        obs.elevation = 0.8;
        obs.trop_mapping = 1.5;
        obs.freq_l1 = constants::GPS_L1_FREQ;
        obs.freq_l2 = constants::GPS_L2_FREQ;
        obs.pseudorange_if = range;
        obs.carrier_phase_if = range + phase_offset_m;
        obs.pseudorange_l2 = range;
        obs.carrier_phase_l2 = range + phase_offset_m;
        Obs::AdditionalFrequencyObs l5;
        l5.ordinal = 2;
        l5.signal = SignalType::GPS_L5;
        l5.valid = true;
        l5.has_carrier_phase = true;
        l5.frequency = 1176.45e6;
        l5.pseudorange = range;
        l5.carrier_phase = range + phase_offset_m;
        obs.additional_frequencies.push_back(l5);

        NavigationData nav;
        const auto equation = p.formMeasurementEquations(
            {obs}, nav, GNSSTime(2300, 100.0), true, false);
        std::vector<std::string> bands;
        for (size_t i = 0; i < equation.row_is_phase.size(); ++i) {
            if (equation.row_is_phase[i]) {
                bands.push_back(equation.row_signal_bands[i]);
            }
        }
        return bands;
    }
};

}  // namespace libgnss

namespace {

std::vector<std::string> madocaGatePhaseBands(bool madoca,
                                              bool converged,
                                              double phase_offset_m,
                                              bool kinematic = false) {
    PPPProcessor processor;
    return PPPProcessorTestAccess::phaseBands(
        processor, madoca, converged, kinematic, phase_offset_m);
}

const std::vector<std::string> kAllPhaseBands = {"L1", "L2", "L3"};

}  // namespace

TEST(PPPMadocaGateScreen, ConvergedMadocaKeepsPhaseRowsBetween20And40Metres) {
    for (const double offset_m : {20.0, 30.0, 40.0, -35.0}) {
        EXPECT_EQ(madocaGatePhaseBands(true, true, offset_m), kAllPhaseBands)
            << "offset " << offset_m;
        // Kinematic converged floor is 20 m for L1; MADOCA still reaches 50 m.
        EXPECT_EQ(madocaGatePhaseBands(true, true, offset_m, true), kAllPhaseBands)
            << "kinematic offset " << offset_m;
    }
}

TEST(PPPMadocaGateScreen, MadocaStillRejectsPhaseBeyondMaxInnovation) {
    EXPECT_TRUE(madocaGatePhaseBands(true, true, 55.0).empty());
    EXPECT_TRUE(madocaGatePhaseBands(true, false, 55.0).empty());
}

TEST(PPPMadocaGateScreen, NonMadocaConvergedRejectsPhaseAbove10Metres) {
    for (const double offset_m : {20.0, 30.0, 40.0}) {
        EXPECT_TRUE(madocaGatePhaseBands(false, true, offset_m).empty())
            << "offset " << offset_m;
    }
    // Kinematic converged keeps its 20 m L1 floor and the 10 m L2/L3 floors.
    EXPECT_EQ(madocaGatePhaseBands(false, true, 15.0, true),
              std::vector<std::string>{"L1"});
    EXPECT_TRUE(madocaGatePhaseBands(false, true, 30.0, true).empty());
}

TEST(PPPMadocaGateScreen, NonMadocaKeepsExistingFloorBelowConvergence) {
    // Unconverged non-kinematic floor is already 50 m; unchanged.
    EXPECT_EQ(madocaGatePhaseBands(false, false, 30.0), kAllPhaseBands);
    EXPECT_TRUE(madocaGatePhaseBands(false, false, 55.0).empty());
    // Within the converged 10 m floor, both paths agree.
    EXPECT_EQ(madocaGatePhaseBands(false, true, 5.0), kAllPhaseBands);
    EXPECT_EQ(madocaGatePhaseBands(true, true, 5.0), kAllPhaseBands);
}

TEST(PPPMadocaGateScreen, FloorHelperRaisesOnlyOnMadocaPerFrequencyPath) {
    using namespace ppp_internal;
    EXPECT_DOUBLE_EQ(phaseInnovationFloorM(10.0, true), 50.0);
    EXPECT_DOUBLE_EQ(phaseInnovationFloorM(20.0, true), 50.0);
    EXPECT_DOUBLE_EQ(phaseInnovationFloorM(200.0, true), 200.0);
    EXPECT_DOUBLE_EQ(phaseInnovationFloorM(10.0, false), 10.0);
    EXPECT_DOUBLE_EQ(phaseInnovationFloorM(200.0, false), 200.0);

    EXPECT_TRUE(madocaPerFrequencyPath(true, true, false, true, false));
    EXPECT_FALSE(madocaPerFrequencyPath(false, true, false, true, false));
    EXPECT_FALSE(madocaPerFrequencyPath(true, false, false, true, false));
    EXPECT_FALSE(madocaPerFrequencyPath(true, true, true, true, false));
    EXPECT_FALSE(madocaPerFrequencyPath(true, true, false, false, false));
    EXPECT_FALSE(madocaPerFrequencyPath(true, true, false, true, true));
}

TEST(PPPMadocaGateScreen, PostfitScreeningEnabledOnMadocaPerFrequencyPath) {
    using namespace ppp_internal;
    // MADOCA per-frequency path (kinematic): enabled.
    EXPECT_TRUE(usePostfitResidualScreening(true, true, false, true));
    // Coherent MADOCA outside the per-frequency path (e.g. ionosphere-free): still off.
    EXPECT_FALSE(usePostfitResidualScreening(true, true, false, false));
    EXPECT_FALSE(usePostfitResidualScreening(true, true, false));
    // Static / low-dynamics runs stay off.
    EXPECT_FALSE(usePostfitResidualScreening(false, true, false, true));
    // Non-MADOCA kinematic keeps screening; CLAS OSR stays off.
    EXPECT_TRUE(usePostfitResidualScreening(true, false, false));
    EXPECT_TRUE(usePostfitResidualScreening(true, false, false, false));
    EXPECT_FALSE(usePostfitResidualScreening(true, false, true));
    EXPECT_FALSE(usePostfitResidualScreening(true, true, true, true));
    EXPECT_FALSE(usePostfitResidualScreening(false, false, false));
}


// --- MADOCA post-fit commit: no score rejection against the SPP seed reset ---

TEST(PPPMadocaPostfitSeedReference, ReferenceIsSeedResetOnlyForKinematicResetEpochs) {
    using namespace ppp_internal;
    EXPECT_TRUE(postfitReferenceIsSeedReset(true, true, false, true));
    // No position reset in this epoch.
    EXPECT_FALSE(postfitReferenceIsSeedReset(false, true, false, true));
    // Static, low-dynamics and reset-disabled configurations.
    EXPECT_FALSE(postfitReferenceIsSeedReset(true, false, false, true));
    EXPECT_FALSE(postfitReferenceIsSeedReset(true, true, true, true));
    EXPECT_FALSE(postfitReferenceIsSeedReset(true, true, false, false));
}

TEST(PPPMadocaPostfitSeedReference, ScoreRejectionSkippedOnlyWhenReferenceIsSeedReset) {
    using namespace ppp_internal;
    constexpr double kThreshold = 0.90;
    // Seed-reset epoch: a score at or far above the threshold is not rejected.
    EXPECT_FALSE(madocaPostfitScoreRejectsEpoch(true, true, 8, 0.90, kThreshold));
    EXPECT_FALSE(madocaPostfitScoreRejectsEpoch(true, true, 8, 25.0, kThreshold));
    // Same score without a seed reset (static, low-dynamics, reset disabled,
    // or no reset this epoch) is rejected as before.
    EXPECT_TRUE(madocaPostfitScoreRejectsEpoch(false, true, 8, 0.90, kThreshold));
    EXPECT_TRUE(madocaPostfitScoreRejectsEpoch(false, true, 8, 25.0, kThreshold));
    // The score threshold, convergence and finiteness conditions are unchanged.
    EXPECT_FALSE(madocaPostfitScoreRejectsEpoch(false, true, 8, 0.89, kThreshold));
    EXPECT_FALSE(madocaPostfitScoreRejectsEpoch(false, false, 8, 25.0, kThreshold));
    EXPECT_FALSE(madocaPostfitScoreRejectsEpoch(false, true, 0, 25.0, kThreshold));
    EXPECT_FALSE(madocaPostfitScoreRejectsEpoch(
        false, true, 8, std::numeric_limits<double>::infinity(), kThreshold));
}

TEST(PPPMadocaPostfitSeedReference, ResetFlagFollowsPredictStatePositionReset) {
    // Kinematic with the per-epoch seed reset: flag set.
    {
        PPPProcessor processor;
        PPPProcessorTestAccess::predictFromSeed(processor, true, false, true, true);
        EXPECT_TRUE(PPPProcessorTestAccess::positionResetToSeed(processor));
        // The next epoch without a valid seed clears it.
        PPPProcessorTestAccess::predictFromSeed(processor, true, false, true, false);
        EXPECT_FALSE(PPPProcessorTestAccess::positionResetToSeed(processor));
        // And it is set again by the next epoch that resets from the seed.
        PPPProcessorTestAccess::predictFromSeed(processor, true, false, true, true);
        EXPECT_TRUE(PPPProcessorTestAccess::positionResetToSeed(processor));
        // Clearing the flag in reset().
        processor.reset();
        EXPECT_FALSE(PPPProcessorTestAccess::positionResetToSeed(processor));
    }
    // Static, low-dynamics, and kinematic with the reset disabled: never set.
    for (const auto& [kinematic, low_dynamics, reset_enabled] :
         {std::tuple{false, false, true},
          std::tuple{true, true, true},
          std::tuple{true, false, false}}) {
        PPPProcessor processor;
        PPPProcessorTestAccess::predictFromSeed(
            processor, kinematic, low_dynamics, reset_enabled, true);
        EXPECT_FALSE(PPPProcessorTestAccess::positionResetToSeed(processor))
            << "kinematic=" << kinematic << " low_dynamics=" << low_dynamics
            << " reset_enabled=" << reset_enabled;
    }
}

TEST(PPPMadocaPostfitSeedReference, EpochDecisionSkipsScoreRejectionOnlyAfterSeedReset) {
    PPPProcessor processor;
    // Kinematic with the per-epoch seed reset, position reset in this epoch:
    // a score at or above the 0.90 threshold does not reject the epoch.
    for (const double score : {0.90, 3.0, 100.0}) {
        EXPECT_FALSE(PPPProcessorTestAccess::postfitScoreRejectsEpoch(
            processor, true, true, false, true, score))
            << "score " << score;
    }
    // Same scores are rejected as before when the position was not reset in
    // this epoch, in static and low-dynamics runs, and with the reset disabled.
    for (const double score : {0.90, 3.0, 100.0}) {
        EXPECT_TRUE(PPPProcessorTestAccess::postfitScoreRejectsEpoch(
            processor, false, true, false, true, score)) << "no reset, score " << score;
        EXPECT_TRUE(PPPProcessorTestAccess::postfitScoreRejectsEpoch(
            processor, true, false, false, true, score)) << "static, score " << score;
        EXPECT_TRUE(PPPProcessorTestAccess::postfitScoreRejectsEpoch(
            processor, true, true, true, true, score)) << "low-dynamics, score " << score;
        EXPECT_TRUE(PPPProcessorTestAccess::postfitScoreRejectsEpoch(
            processor, true, true, false, false, score)) << "reset disabled, score " << score;
    }
    // Below the threshold nothing is rejected in either case.
    EXPECT_FALSE(PPPProcessorTestAccess::postfitScoreRejectsEpoch(
        processor, false, true, false, true, 0.89));
}

TEST(PPPTest, B2bRacFrameTakesRadialFromThePosition) {
    // A velocity with a radial component separates the two frames: RTCM takes
    // along-track from the velocity, PPP-B2b takes radial from the position.
    const Vector3d position(26.0e6, 0.0, 0.0);
    const Vector3d velocity(300.0, 3800.0, 0.0);
    const Vector3d radial_only(1.0, 0.0, 0.0);
    const Vector3d b2b = ppp_utils::b2bRacToEcef(position, velocity, radial_only);
    EXPECT_NEAR(b2b.x(), -1.0, 1e-12);
    EXPECT_NEAR(b2b.y(), 0.0, 1e-12);
    EXPECT_NEAR(b2b.z(), 0.0, 1e-12);
    const Vector3d rtcm = ppp_utils::ssrRacToEcef(position, velocity, radial_only);
    EXPECT_GT(std::abs(rtcm.y()), 0.05);  // RTCM radial = along x cross: tilted

    const Vector3d along_only(0.0, 2.0, 0.0);
    const Vector3d along = ppp_utils::b2bRacToEcef(position, velocity, along_only);
    EXPECT_NEAR(along.x(), 0.0, 1e-12);
    EXPECT_NEAR(along.y(), -2.0, 1e-12);
    const Vector3d cross_only(0.0, 0.0, 3.0);
    EXPECT_NEAR(ppp_utils::b2bRacToEcef(position, velocity, cross_only).z(), -3.0, 1e-12);
}

TEST(PPPTest, ProcessorLoadsBdsB2bUpdates) {
    NavigationData nav_data;
    const Ephemeris gps = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(gps);
    // A B-CNAV1 record for C25 (IODE 12) and a D1 one the B2b path must not use.
    Ephemeris bds = gps;
    bds.satellite = SatelliteId(GNSSSystem::BeiDou, 25);
    bds.sqrt_a = 5282.63;
    bds.iode = 12;
    bds.iodc = 12;
    bds.navigation_message_type = NavigationMessageType::CNV1;
    bds.cnav_data = CnavNavigationData{};
    nav_data.addCnavEphemeris(bds);
    Ephemeris d1 = bds;
    d1.navigation_message_type = NavigationMessageType::D1;
    d1.cnav_data.reset();
    d1.omega0 += 0.01;
    nav_data.addEphemeris(d1);
    nav_data.setBeiDouEphemerisSource(NavigationData::BeiDouEphemerisSource::BCnav1);

    const GNSSTime t0 = gps.toe;
    std::vector<io::BdsB2bUpdate> updates(4);
    updates[0].satellite = gps.satellite;
    updates[0].time = t0;
    updates[0].iode = 77;
    updates[0].iod_corr = 2;
    updates[0].radial_m = 0.1;
    updates[0].along_m = -0.2;
    updates[0].cross_m = 0.3;
    updates[0].c0_m = 0.5;
    updates[0].ura_m = 0.02;
    updates[1].satellite = bds.satellite;
    updates[1].time = t0;
    updates[1].iode = 12;
    updates[1].radial_m = 0.05;
    updates[1].c0_m = -1.0;
    updates[1].code_bias_m = {{0, 3.8}, {2, 1.0}, {12, 0.0}};  // B1I, B1C (pilot), B3I
    // G01's orbit / clock pair turns invalid 30 s later.
    updates[2].satellite = gps.satellite;
    updates[2].time = t0 + 30.0;
    updates[2].usable = false;
    // A new valid pair 30 s after that.
    updates[3].satellite = gps.satellite;
    updates[3].time = t0 + 60.0;
    updates[3].iode = 77;
    updates[3].iod_corr = 3;
    updates[3].c0_m = 0.7;

    PPPProcessor processor;
    ASSERT_TRUE(processor.loadBdsB2bProducts(updates, nav_data, 1.0));

    const GNSSTime t = t0 + 10.0;
    Vector3d orbit = Vector3d::Zero();
    double clock_m = 0.0;
    double ura_m = 0.0;
    std::map<uint8_t, double> code_bias_m;
    ASSERT_TRUE(processor.interpolateLoadedSSRCorrection(gps.satellite, t, orbit, clock_m, &ura_m,
                                                         &code_bias_m));
    Vector3d position, velocity;
    double clock_bias = 0.0, clock_drift = 0.0;
    ASSERT_TRUE(nav_data.calculateSatelliteState(gps.satellite, t, position, velocity, clock_bias,
                                                 clock_drift, 77));
    const Vector3d expected =
        ppp_utils::b2bRacToEcef(position, velocity, Vector3d(0.1, -0.2, 0.3));
    EXPECT_LT((orbit - expected).norm(), 1e-9);
    EXPECT_NEAR(clock_m, -0.5, 1e-12);  // t = t_brdc - C0 / c
    EXPECT_NEAR(ura_m, 0.02, 1e-12);
    EXPECT_TRUE(code_bias_m.empty());

    // The B-CNAV1 record (not D1) and the B2b code biases of B1I / B3I.
    ASSERT_TRUE(processor.interpolateLoadedSSRCorrection(bds.satellite, t, orbit, clock_m, nullptr,
                                                         &code_bias_m));
    ASSERT_TRUE(nav_data.calculateSatelliteState(bds.satellite, t, position, velocity, clock_bias,
                                                 clock_drift, 12));
    Vector3d bcnav1_position, ignored_velocity;
    ASSERT_TRUE(bds.calculateSatelliteState(t, bcnav1_position, ignored_velocity, clock_bias,
                                            clock_drift));
    EXPECT_LT((position - bcnav1_position).norm(), 1e-6);
    EXPECT_LT((orbit - ppp_utils::b2bRacToEcef(position, velocity, Vector3d(0.05, 0.0, 0.0))).norm(),
              1e-9);
    EXPECT_NEAR(clock_m, 1.0, 1e-12);
    ASSERT_EQ(code_bias_m.size(), 2U);
    EXPECT_NEAR(code_bias_m.at(rtcmSsrSignalId(GNSSSystem::BeiDou, SignalType::BDS_B1I)), 3.8, 1e-12);
    EXPECT_NEAR(code_bias_m.at(rtcmSsrSignalId(GNSSSystem::BeiDou, SignalType::BDS_B3I)), 0.0, 1e-12);

    // After the unusable update G01 has no correction: neither the last pair
    // held on nor the next one used early.
    EXPECT_FALSE(processor.interpolateLoadedSSRCorrection(gps.satellite, t0 + 30.0, orbit, clock_m));
    EXPECT_FALSE(processor.interpolateLoadedSSRCorrection(gps.satellite, t0 + 40.0, orbit, clock_m));
    EXPECT_FALSE(processor.interpolateLoadedSSRCorrection(gps.satellite, t0 + 59.0, orbit, clock_m));
    ASSERT_TRUE(processor.interpolateLoadedSSRCorrection(gps.satellite, t0 + 60.0, orbit, clock_m));
    EXPECT_NEAR(clock_m, -0.7, 1e-12);
    // The new pair holds for 96 s at most.
    ASSERT_TRUE(processor.interpolateLoadedSSRCorrection(gps.satellite, t0 + 155.0, orbit, clock_m));
    EXPECT_NEAR(clock_m, -0.7, 1e-12);
    EXPECT_FALSE(processor.interpolateLoadedSSRCorrection(gps.satellite, t0 + 156.0, orbit, clock_m));
    EXPECT_FALSE(processor.interpolateLoadedSSRCorrection(gps.satellite, t0 + 300.0, orbit, clock_m));
}

TEST(PPPTest, SSRProductsHoldEndStopsTheLastSample) {
    SSRProducts products;
    const SatelliteId g05(GNSSSystem::GPS, 5);
    const GNSSTime t0(2350, 100000.0);
    SSROrbitClockCorrection held;
    held.satellite = g05;
    held.orbit_reference_time = t0;
    held.clock_reference_time = t0;
    held.iode = 40;
    held.orbit_correction_ecef = Vector3d(0.1, 0.2, 0.3);
    held.clock_correction_m = 0.4;
    held.orbit_valid = true;
    held.clock_valid = true;
    for (int second = 0; second < 5; ++second) {
        held.time = t0 + static_cast<double>(second);
        products.addCorrection(held);
    }
    SSROrbitClockCorrection end;
    end.satellite = g05;
    end.time = t0 + 5.0;
    end.iode = -1;
    end.hold_end = true;
    products.addCorrection(end);
    SSROrbitClockCorrection next = held;
    next.time = t0 + 20.0;
    next.orbit_reference_time = next.time;
    next.clock_reference_time = next.time;
    next.clock_correction_m = 0.9;
    products.addCorrection(next);

    Vector3d orbit = Vector3d::Zero();
    double clock_m = 0.0;
    ASSERT_TRUE(products.interpolateCorrection(g05, t0 + 4.0, orbit, clock_m));
    EXPECT_NEAR(clock_m, 0.4, 1e-12);
    // From the end of the hold to the next sample: no correction, with or
    // without future samples allowed.
    for (const double dt : {5.0, 5.5, 12.0, 19.9}) {
        for (const bool allow_future : {true, false}) {
            EXPECT_FALSE(products.interpolateCorrection(
                g05, t0 + dt, orbit, clock_m, nullptr, nullptr, nullptr, nullptr, nullptr,
                nullptr, nullptr, 0, nullptr, nullptr, nullptr, allow_future))
                << "dt " << dt << " allow_future " << allow_future;
        }
    }
    ASSERT_TRUE(products.interpolateCorrection(g05, t0 + 20.0, orbit, clock_m));
    EXPECT_NEAR(clock_m, 0.9, 1e-12);
}

TEST(PPPTest, CausalSsrProductsNeverUseALaterSample) {
    SSRProducts products;
    const SatelliteId g05(GNSSSystem::GPS, 5);
    const GNSSTime t0(2350, 100000.0);
    SSROrbitClockCorrection sample;
    sample.satellite = g05;
    sample.iode = 40;
    sample.orbit_valid = true;
    sample.clock_valid = true;
    for (const auto& [dt, clock] : {std::pair{0.0, 0.2}, std::pair{10.0, 1.2}}) {
        sample.time = t0 + dt;
        sample.orbit_reference_time = sample.time;
        sample.clock_reference_time = sample.time;
        sample.clock_correction_m = clock;
        products.addCorrection(sample);
    }
    const auto clock_at = [&](double dt, bool allow_future, double& clock_m) {
        Vector3d orbit = Vector3d::Zero();
        return products.interpolateCorrection(
            g05, t0 + dt, orbit, clock_m, nullptr, nullptr, nullptr, nullptr, nullptr,
            nullptr, nullptr, 0, nullptr, nullptr, nullptr, allow_future);
    };
    double clock_m = 0.0;
    // Post-processing: interpolated towards the next sample, and the first
    // sample serves the epochs before it.
    ASSERT_TRUE(clock_at(5.0, true, clock_m));
    EXPECT_NEAR(clock_m, 0.7, 1e-12);
    ASSERT_TRUE(clock_at(-5.0, true, clock_m));
    EXPECT_NEAR(clock_m, 0.2, 1e-12);

    products.setCausal(true);
    products.clear();  // a lookup mode: clear() keeps it
    EXPECT_TRUE(products.causal());
    for (const auto& [dt, clock] : {std::pair{0.0, 0.2}, std::pair{10.0, 1.2}}) {
        sample.time = t0 + dt;
        sample.orbit_reference_time = sample.time;
        sample.clock_reference_time = sample.time;
        sample.clock_correction_m = clock;
        products.addCorrection(sample);
    }
    // Causal: the last sample at or before the epoch, whatever the caller asks.
    for (const bool allow_future : {true, false}) {
        ASSERT_TRUE(clock_at(5.0, allow_future, clock_m));
        EXPECT_NEAR(clock_m, 0.2, 1e-12);
        ASSERT_TRUE(clock_at(10.0, allow_future, clock_m));
        EXPECT_NEAR(clock_m, 1.2, 1e-12);
        EXPECT_FALSE(clock_at(-5.0, allow_future, clock_m));
    }
}

TEST(PPPTest, CausalPppRefusesTheLegacyRtcmSsrConversion) {
    // The legacy conversion interpolates its grid samples between updates
    // while loading, so causal processing cannot use it.
    const auto rtcm_path = tempFilePath("libgnss_ppp_causal_legacy.rtcm3");
    NavigationData nav_data;
    nav_data.addEphemeris(makeBroadcastGpsEphemeris(1));
    writeBinaryFile(rtcm_path, buildGps1060CombinedFrame(1));
    PPPProcessor::PPPConfig config;
    config.causal = true;
    PPPProcessor causal(config);
    EXPECT_TRUE(causal.loadedSSRProducts().causal());
    EXPECT_FALSE(causal.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));
    ASSERT_TRUE(causal.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
    EXPECT_TRUE(causal.loadedSSRProducts().causal());
    PPPProcessor post_processing;
    EXPECT_FALSE(post_processing.loadedSSRProducts().causal());
    EXPECT_TRUE(post_processing.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));
    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, RealtimeRtcmSsrUpdatesApplyAfterTheirLatency) {
    // Two GPS 1060 updates, 30 s apart, with different clocks. With
    // --realtime and --ssr-latency 5 each one applies from 5 s after its
    // reference epoch, and the previous one is held until then.
    const auto rtcm_path = tempFilePath("libgnss_ppp_realtime_ssr_latency.rtcm3");
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);
    std::vector<uint8_t> frames = buildGps1060CombinedFrame(1, 345600, 77, 1200);
    const auto second = buildGps1060CombinedFrame(1, 345630, 77, 2400);
    frames.insert(frames.end(), second.begin(), second.end());
    writeBinaryFile(rtcm_path, frames);

    const SatelliteId g01(GNSSSystem::GPS, 1);
    const auto clock_at = [&](const PPPProcessor& processor, double tow, double& clock_m) {
        Vector3d orbit = Vector3d::Zero();
        return processor.interpolateLoadedSSRCorrection(
            g01, GNSSTime(eph.toe.week, tow), orbit, clock_m);
    };
    PPPProcessor post_processing;
    ASSERT_TRUE(post_processing.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
    double first_clock = 0.0;
    double second_clock = 0.0;
    ASSERT_TRUE(clock_at(post_processing, 345600.0, first_clock));
    ASSERT_TRUE(clock_at(post_processing, 345630.0, second_clock));
    ASSERT_GT(std::abs(second_clock - first_clock), 0.05);

    for (const double latency_s : {0.0, 5.0}) {
        SCOPED_TRACE(latency_s);
        PPPProcessor::PPPConfig config;
        config.causal = true;
        config.ssr_latency_s = latency_s;
        PPPProcessor realtime(config);
        ASSERT_TRUE(realtime.loadRTCMSSRProducts(
            rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
        double clock_m = 0.0;
        EXPECT_FALSE(clock_at(realtime, 345600.0 + latency_s - 1.0, clock_m));
        ASSERT_TRUE(clock_at(realtime, 345600.0 + latency_s, clock_m));
        EXPECT_NEAR(clock_m, first_clock, 1e-9);
        ASSERT_TRUE(clock_at(realtime, 345630.0 + latency_s - 1.0, clock_m));
        EXPECT_NEAR(clock_m, first_clock, 1e-9);
        ASSERT_TRUE(clock_at(realtime, 345630.0 + latency_s, clock_m));
        EXPECT_NEAR(clock_m, second_clock, 1e-9);
    }

    // Post-processing ignores the latency.
    PPPProcessor::PPPConfig config;
    config.ssr_latency_s = 5.0;
    PPPProcessor ignored(config);
    ASSERT_TRUE(ignored.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
    double clock_m = 0.0;
    ASSERT_TRUE(clock_at(ignored, 345630.0, clock_m));
    EXPECT_NEAR(clock_m, second_clock, 1e-9);
    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, RealtimeRtcmSsrSatelliteWaitsForItsOwnFirstUpdate) {
    // G01 is corrected from the start of the stream, G02 from 30 s later:
    // with --realtime G02 is not used on its broadcast orbit in between. G03
    // is never corrected and is not held back.
    const auto rtcm_path = tempFilePath("libgnss_ppp_realtime_ssr_first_update.rtcm3");
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);
    nav_data.addEphemeris(makeBroadcastGpsEphemeris(2));
    std::vector<uint8_t> frames = buildGps1060CombinedFrame(1, 345600, 77, 1200);
    const auto later = buildGps1060CombinedFrame(2, 345630, 77, 1200);
    frames.insert(frames.end(), later.begin(), later.end());
    writeBinaryFile(rtcm_path, frames);
    const SatelliteId g01(GNSSSystem::GPS, 1);
    const SatelliteId g02(GNSSSystem::GPS, 2);
    const SatelliteId g03(GNSSSystem::GPS, 3);
    const auto at = [&](double tow) { return GNSSTime(eph.toe.week, tow); };

    PPPProcessor::PPPConfig config;
    config.causal = true;
    config.ssr_latency_s = 5.0;
    PPPProcessor realtime(config);
    ASSERT_TRUE(realtime.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
    EXPECT_TRUE(realtime.waitsForFirstSsrUpdate(g01, at(345604.0)));
    EXPECT_FALSE(realtime.waitsForFirstSsrUpdate(g01, at(345605.0)));
    EXPECT_TRUE(realtime.waitsForFirstSsrUpdate(g02, at(345620.0)));
    EXPECT_TRUE(realtime.waitsForFirstSsrUpdate(g02, at(345634.0)));
    EXPECT_FALSE(realtime.waitsForFirstSsrUpdate(g02, at(345635.0)));
    EXPECT_FALSE(realtime.waitsForFirstSsrUpdate(g03, at(345600.0)));

    // Post-processing holds no satellite back.
    PPPProcessor post_processing;
    ASSERT_TRUE(post_processing.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
    EXPECT_FALSE(post_processing.waitsForFirstSsrUpdate(g02, at(345600.0)));

    // A satellite the stream does not correct is left out, not used on its
    // broadcast orbit and clock (G03 here; a gap in a satellite's corrections
    // on real streams). The legacy conversion keeps its behavior.
    EXPECT_TRUE(post_processing.requiresSsrOrbitCorrection());
    EXPECT_TRUE(realtime.requiresSsrOrbitCorrection());
    PPPProcessor legacy;
    ASSERT_TRUE(legacy.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Legacy));
    EXPECT_FALSE(legacy.requiresSsrOrbitCorrection());
    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, RealtimeHasSisUpdatesApplyFromTheirReception) {
    // HAS SIS updates carry the reception time of their last message: with
    // --realtime an update applies from then on, the previous one until then.
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);
    const int week = eph.toe.week;
    std::vector<io::HasSsrUpdate> updates(2);
    for (size_t index = 0; index < updates.size(); ++index) {
        auto& update = updates[index];
        update.satellite = SatelliteId(GNSSSystem::GPS, 1);
        update.time = GNSSTime(week, 345600.0 + 30.0 * static_cast<double>(index));
        update.valid_until = update.time + 300.0;
        update.iode = static_cast<int>(eph.iode);
        update.clock_m = 0.1 + 0.4 * static_cast<double>(index);
        update.received = update.time + 3.0 + static_cast<double>(index);
    }
    const auto clock_at = [&](const PPPProcessor& processor, double tow, double& clock_m) {
        Vector3d orbit = Vector3d::Zero();
        return processor.interpolateLoadedSSRCorrection(
            updates[0].satellite, GNSSTime(week, tow), orbit, clock_m);
    };
    PPPProcessor post_processing;
    ASSERT_TRUE(post_processing.loadGalileoHasSisProducts(updates, nav_data, 1.0));
    double first_clock = 0.0;
    double second_clock = 0.0;
    ASSERT_TRUE(clock_at(post_processing, 345600.0, first_clock));
    ASSERT_TRUE(clock_at(post_processing, 345630.0, second_clock));
    ASSERT_NEAR(std::abs(second_clock - first_clock), 0.4, 1e-9);

    PPPProcessor::PPPConfig config;
    config.causal = true;
    PPPProcessor realtime(config);
    ASSERT_TRUE(realtime.loadGalileoHasSisProducts(updates, nav_data, 1.0));
    double clock_m = 0.0;
    EXPECT_FALSE(clock_at(realtime, 345602.0, clock_m));
    ASSERT_TRUE(clock_at(realtime, 345603.0, clock_m));
    EXPECT_NEAR(clock_m, first_clock, 1e-9);
    ASSERT_TRUE(clock_at(realtime, 345633.0, clock_m));
    EXPECT_NEAR(clock_m, first_clock, 1e-9);
    ASSERT_TRUE(clock_at(realtime, 345634.0, clock_m));
    EXPECT_NEAR(clock_m, second_clock, 1e-9);
}

TEST(PPPTest, RealtimeB2bUpdatesApplyInReceptionOrder) {
    // B2b reception delays vary: here the update with the later reference
    // epoch arrives first. Post-processing orders the updates by epoch;
    // --realtime uses each one from its reception, the latest received.
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);
    const int week = eph.toe.week;
    const auto make_update = [&](double tow, double received_tow, double c0_m) {
        io::BdsB2bUpdate update;
        update.satellite = SatelliteId(GNSSSystem::GPS, 1);
        update.time = GNSSTime(week, tow);
        update.received = GNSSTime(week, received_tow);
        update.iode = static_cast<int>(eph.iode);
        update.c0_m = c0_m;
        return update;
    };
    // Decoder (reception) order.
    const std::vector<io::BdsB2bUpdate> updates = {
        make_update(345606.0, 345608.0, 0.5),
        make_update(345600.0, 345620.0, 0.1),
    };
    const auto clock_at = [&](const PPPProcessor& processor, double tow, double& clock_m) {
        Vector3d orbit = Vector3d::Zero();
        return processor.interpolateLoadedSSRCorrection(
            updates[0].satellite, GNSSTime(week, tow), orbit, clock_m);
    };
    PPPProcessor post_processing;
    ASSERT_TRUE(post_processing.loadBdsB2bProducts(updates, nav_data, 1.0));
    double early_epoch_clock = 0.0;
    double late_epoch_clock = 0.0;
    ASSERT_TRUE(clock_at(post_processing, 345600.0, early_epoch_clock));
    ASSERT_TRUE(clock_at(post_processing, 345606.0, late_epoch_clock));
    ASSERT_NEAR(std::abs(late_epoch_clock - early_epoch_clock), 0.4, 1e-9);
    double clock_m = 0.0;
    ASSERT_TRUE(clock_at(post_processing, 345620.0, clock_m));
    EXPECT_NEAR(clock_m, late_epoch_clock, 1e-9);

    PPPProcessor::PPPConfig config;
    config.causal = true;
    PPPProcessor realtime(config);
    ASSERT_TRUE(realtime.loadBdsB2bProducts(updates, nav_data, 1.0));
    EXPECT_FALSE(clock_at(realtime, 345607.0, clock_m));
    ASSERT_TRUE(clock_at(realtime, 345608.0, clock_m));
    EXPECT_NEAR(clock_m, late_epoch_clock, 1e-9);
    ASSERT_TRUE(clock_at(realtime, 345619.0, clock_m));
    EXPECT_NEAR(clock_m, late_epoch_clock, 1e-9);
    ASSERT_TRUE(clock_at(realtime, 345620.0, clock_m));
    EXPECT_NEAR(clock_m, early_epoch_clock, 1e-9);
}

TEST(PPPTest, ACopyOfALoadedProcessorKeepsItsOwnProducts) {
    // gnss ppp --combined copies the loaded processor for its backward pass.
    const auto first_path = tempFilePath("libgnss_ppp_copy_first.rtcm3");
    const auto second_path = tempFilePath("libgnss_ppp_copy_second.rtcm3");
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);
    writeBinaryFile(first_path, buildGps1060CombinedFrame(1, 345600, 77, 1200));
    writeBinaryFile(second_path, buildGps1060CombinedFrame(1, 345600, 77, 2400));
    const SatelliteId g01(GNSSSystem::GPS, 1);
    const GNSSTime time(eph.toe.week, 345600.0);
    const auto clock_of = [&](const PPPProcessor& processor) {
        Vector3d orbit = Vector3d::Zero();
        double clock_m = 0.0;
        EXPECT_TRUE(processor.interpolateLoadedSSRCorrection(g01, time, orbit, clock_m));
        return clock_m;
    };

    PPPProcessor original;
    ASSERT_TRUE(original.loadRTCMSSRProducts(
        first_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
    const double first_clock = clock_of(original);
    const PPPProcessor copy(original);
    EXPECT_TRUE(copy.hasLoadedSSRProducts());
    EXPECT_NEAR(clock_of(copy), first_clock, 1e-12);
    // Loading other products into the original leaves the copy as it was.
    ASSERT_TRUE(original.loadRTCMSSRProducts(
        second_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
    EXPECT_GT(std::abs(clock_of(original) - first_clock), 0.05);
    EXPECT_NEAR(clock_of(copy), first_clock, 1e-12);
    std::filesystem::remove(first_path);
    std::filesystem::remove(second_path);
}

TEST(PPPTest, RtcmSsrUraWeightsTheCodeOnly) {
    // The same GPS 1060 correction with and without a 1061 URA of 0.22175 m
    // (class 4, value 7): the URA adds URA^2 to the code variance and leaves
    // the phase variance alone.
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);
    const GNSSTime time(eph.toe.week, 345600.0);
    Vector3d sat_position, sat_velocity;
    double sat_clock = 0.0, sat_drift = 0.0;
    ASSERT_TRUE(nav_data.calculateSatelliteState(eph.satellite, time, sat_position, sat_velocity,
                                                 sat_clock, sat_drift));
    // On the ground right below the satellite.
    const Vector3d receiver = sat_position.normalized() * 6371000.0;

    auto run = [&](bool with_ura, double& variance_pr, double& variance_cp) {
        const auto rtcm_path = tempFilePath(with_ura ? "libgnss_ppp_ura_weight_with.rtcm3"
                                                     : "libgnss_ppp_ura_weight_without.rtcm3");
        std::vector<uint8_t> frames = buildGps1060CombinedFrame(1);
        if (with_ura) {
            const auto ura_frame = buildGps1061UraFrame(1, 39);
            frames.insert(frames.end(), ura_frame.begin(), ura_frame.end());
        }
        writeBinaryFile(rtcm_path, frames);
        PPPProcessor processor;
        ASSERT_TRUE(processor.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));
        std::filesystem::remove(rtcm_path);

        std::vector<PPPProcessorTestAccess::Obs> observations(1);
        auto& obs = observations.front();
        obs.satellite = eph.satellite;
        obs.valid = true;
        obs.has_carrier_phase = true;
        obs.primary_signal = SignalType::GPS_L1CA;
        obs.secondary_signal = SignalType::GPS_L2C;
        obs.primary_frequency_hz = constants::GPS_L1_FREQ;
        obs.secondary_frequency_hz = constants::GPS_L2_FREQ;
        obs.pseudorange_if = (sat_position - receiver).norm();
        obs.carrier_phase_if = obs.pseudorange_if;
        obs.variance_pr = 1.0;
        obs.variance_cp = 1.0e-4;
        PPPProcessorTestAccess::applyCorrections(processor, observations, nav_data, time, receiver);
        ASSERT_TRUE(obs.valid);
        variance_pr = obs.variance_pr;
        variance_cp = obs.variance_cp;
    };
    double pr_without = 0.0, cp_without = 0.0, pr_with = 0.0, cp_with = 0.0;
    run(false, pr_without, cp_without);
    run(true, pr_with, cp_with);
    EXPECT_NEAR(pr_with - pr_without, 0.22175 * 0.22175, 1e-9);
    EXPECT_NEAR(cp_with, cp_without, 1e-15);
}

TEST(PPPTest, RtcmSsrCodeBiasFollowsTheTrackedGpsL2Code) {
    // HAS IDD sends a GPS L2 CL (RTCM signal 8) and an L2 P (10) code bias:
    // the standard conversion gives C2W the L2 P bias and C2L the L2C one;
    // the legacy conversion keeps its wire-ID keys.
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);
    const GNSSTime time(eph.toe.week, 345600.0);
    Vector3d sat_position, sat_velocity;
    double sat_clock = 0.0, sat_drift = 0.0;
    ASSERT_TRUE(nav_data.calculateSatelliteState(eph.satellite, time, sat_position, sat_velocity,
                                                 sat_clock, sat_drift));
    const Vector3d receiver = sat_position.normalized() * 6371000.0;

    const auto rtcm_path = tempFilePath("libgnss_ppp_l2_tracking_bias.rtcm3");
    std::vector<uint8_t> frames = buildGps1059CodeBiasFrame(1, {{8, 40}, {10, 10}});
    const auto orbit_clock = buildGps1060CombinedFrame(1);
    frames.insert(frames.end(), orbit_clock.begin(), orbit_clock.end());
    writeBinaryFile(rtcm_path, frames);

    const double f1 = constants::GPS_L1_FREQ;
    const double f2 = constants::GPS_L2_FREQ;
    const double alpha = f1 * f1 / (f1 * f1 - f2 * f2);
    const double beta = -f2 * f2 / (f1 * f1 - f2 * f2);
    const auto code_bias = [&](PPPProcessor& processor, const char* l2_code) {
        std::vector<PPPProcessorTestAccess::Obs> observations(1);
        auto& obs = observations.front();
        obs.satellite = eph.satellite;
        obs.valid = true;
        obs.primary_signal = SignalType::GPS_L1CA;
        obs.secondary_signal = SignalType::GPS_L2C;
        obs.primary_observation_type = "C1C";
        obs.secondary_observation_type = l2_code;
        obs.primary_frequency_hz = f1;
        obs.secondary_frequency_hz = f2;
        obs.primary_code_bias_coeff = alpha;
        obs.secondary_code_bias_coeff = beta;
        obs.pseudorange_if = (sat_position - receiver).norm();
        obs.carrier_phase_if = obs.pseudorange_if;
        obs.variance_pr = 1.0;
        obs.variance_cp = 1.0e-4;
        PPPProcessorTestAccess::applyCorrections(processor, observations, nav_data, time, receiver);
        EXPECT_TRUE(obs.valid);
        return obs.pseudorange_code_bias_m;
    };

    PPPProcessor standard;
    ASSERT_TRUE(standard.loadRTCMSSRProducts(
        rtcm_path.string(), nav_data, 1.0, PPPProcessor::RTCMSSRProfile::Standard));
    // RTCM biases are added to the pseudorange: -0.10 m (L2 P), -0.40 m (L2C).
    EXPECT_NEAR(code_bias(standard, "C2W"), beta * -0.10, 1e-9);
    EXPECT_NEAR(code_bias(standard, "C2L"), beta * -0.40, 1e-9);

    PPPProcessor legacy;
    ASSERT_TRUE(legacy.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0));
    // Wire ID 8 is the legacy L2 key, whatever the tracked code.
    EXPECT_NEAR(code_bias(legacy, "C2W"), beta * 0.40, 1e-9);
    std::filesystem::remove(rtcm_path);
}

TEST(PPPTest, SsrCorrectionsGiveGalileoItsOwnReceiverClock) {
    // With SSR corrections Galileo gets a receiver clock of its own; without
    // them (broadcast only) it shares the GPS clock unless
    // GNSS_PPP_ESTIMATE_ISB asks for one.
    NavigationData nav_data;
    const Ephemeris eph = makeBroadcastGpsEphemeris(1);
    nav_data.addEphemeris(eph);
    ObservationData obs(GNSSTime(eph.toe.week, 345600.0));
    for (const SatelliteId satellite : {SatelliteId(GNSSSystem::GPS, 1),
                                        SatelliteId(GNSSSystem::Galileo, 11)}) {
        Observation code(satellite, satellite.system == GNSSSystem::GPS
                                        ? SignalType::GPS_L1CA
                                        : SignalType::GAL_E1);
        code.valid = true;
        code.has_pseudorange = true;
        code.pseudorange = 2.2e7;
        obs.addObservation(code);
    }
    const Vector3d seed(-3962108.7, 3381309.6, 3668678.7);

    PPPProcessor broadcast_only;
    EXPECT_EQ(PPPProcessorTestAccess::galileoClockIndexAfterInit(
                  broadcast_only, obs, nav_data, seed),
              -1);

    const auto rtcm_path = tempFilePath("libgnss_ppp_galileo_clock.rtcm3");
    writeBinaryFile(rtcm_path, buildGps1060CombinedFrame(1));
    for (const auto profile : {PPPProcessor::RTCMSSRProfile::Standard,
                               PPPProcessor::RTCMSSRProfile::Legacy}) {
        PPPProcessor ssr;
        ASSERT_TRUE(ssr.loadRTCMSSRProducts(rtcm_path.string(), nav_data, 1.0, profile));
        EXPECT_GE(PPPProcessorTestAccess::galileoClockIndexAfterInit(ssr, obs, nav_data, seed), 0);
    }
    std::filesystem::remove(rtcm_path);
}
