#pragma once

// GTSAM factors the sequential and batch IMU/GNSS pipelines need beyond GTSAM 4.3.0.
//
// The single-difference Doppler factors and the GLONASS inter-frequency-bias
// double-difference factors are ported from inuex35/tightly-coupled-gnss-imu-fgo
// (src/gnss_fgo/cpp, BSD-3-Clause, Copyright (c) 2026, inuex35).
// NhcFactorCalib is GTSAM develop's gtsam/navigation/NhcFactor (BSD,
// Copyright 2010 Georgia Tech Research Corporation), without serialization.
// See THIRD_PARTY_NOTICES.md.

#ifdef GNSSPP_HAS_GTSAM

#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <memory>
#include <vector>

namespace libgnss::fgo_tc {

/// A one-row GNSS factor plus a linear term sum_j coef_j * x_j over extra
/// scalar variables (e.g. a relative zenith troposphere delay and per-satellite
/// ionosphere delays). Keeps the inner factor's noise model.
class LinearTermsFactor : public gtsam::NoiseModelFactor {
    gtsam::NoiseModelFactor::shared_ptr inner_;
    std::vector<double> coef_;

    static gtsam::KeyVector joinKeys(const gtsam::KeyVector& a, const gtsam::KeyVector& b) {
        gtsam::KeyVector k(a);
        k.insert(k.end(), b.begin(), b.end());
        return k;
    }

public:
    LinearTermsFactor(gtsam::NoiseModelFactor::shared_ptr inner, const gtsam::KeyVector& extra,
                      std::vector<double> coef)
        : gtsam::NoiseModelFactor(inner->noiseModel(), joinKeys(inner->keys(), extra)),
          inner_(std::move(inner)),
          coef_(std::move(coef)) {}

    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return std::make_shared<LinearTermsFactor>(*this);
    }

    gtsam::Vector unwhitenedError(const gtsam::Values& x,
                                  gtsam::OptionalMatrixVecType H = nullptr) const override {
        const std::size_t ni = inner_->size();
        gtsam::Vector e;
        if (H) {
            std::vector<gtsam::Matrix> Hi(ni);
            e = inner_->unwhitenedError(x, &Hi);
            H->resize(size());
            for (std::size_t i = 0; i < ni; ++i) (*H)[i] = Hi[i];
        } else {
            e = inner_->unwhitenedError(x);
        }
        for (std::size_t j = 0; j < coef_.size(); ++j) {
            e(0) += coef_[j] * x.at<double>(keys()[ni + j]);
            if (H) (*H)[ni + j] = gtsam::Matrix11::Constant(coef_[j]);
        }
        return e;
    }
};

/// Linearised two-wavelength SD range-rate model shared by the Doppler factors:
/// error = offset + velCoeff . v_receiver (ECEF).
inline void sdDopplerGeometry(double dopplerTarget, double dopplerRef, double wavelengthTarget,
                              double wavelengthRef, const gtsam::Point3& satPosTarget,
                              const gtsam::Point3& satVelTarget, const gtsam::Point3& satPosRef,
                              const gtsam::Point3& satVelRef,
                              const gtsam::Point3& receiverPosition, double satClkDriftTarget,
                              double satClkDriftRef, double& offset, gtsam::Point3& velCoeff) {
    const double measured = -wavelengthTarget * dopplerTarget + wavelengthRef * dopplerRef;
    gtsam::Point3 eTarget, eRef;
    gtsam::gnss::geodist(satPosTarget, receiverPosition, eTarget);
    gtsam::gnss::geodist(satPosRef, receiverPosition, eRef);
    const double k = gtsam::gnss::OMGE / gtsam::gnss::C_LIGHT;
    const double sagT = k * (satVelTarget.x() * receiverPosition.y() -
                             satVelTarget.y() * receiverPosition.x());
    const double sagR =
        k * (satVelRef.x() * receiverPosition.y() - satVelRef.y() * receiverPosition.x());
    const gtsam::Point3 velSagT(-k * satPosTarget.y(), k * satPosTarget.x(), 0.0);
    const gtsam::Point3 velSagR(-k * satPosRef.y(), k * satPosRef.x(), 0.0);
    offset = eTarget.dot(satVelTarget) - eRef.dot(satVelRef) + sagT - sagR -
             gtsam::gnss::C_LIGHT * (satClkDriftTarget - satClkDriftRef) - measured;
    velCoeff = (velSagT - velSagR) - (eTarget - eRef);
}

/// Single-difference Doppler factor on an ECEF receiver velocity.
class SingleDifferenceDopplerFactor : public gtsam::NoiseModelFactorN<gtsam::Vector3> {
    using Base = gtsam::NoiseModelFactorN<gtsam::Vector3>;
    double offset_ = 0.0;
    gtsam::Point3 velCoeff_{0, 0, 0};

public:
    using Base::evaluateError;

    SingleDifferenceDopplerFactor(gtsam::Key velocityKey, double dopplerTarget,
                                  double dopplerRef, double wavelengthTarget,
                                  double wavelengthRef, const gtsam::Point3& satPosTarget,
                                  const gtsam::Point3& satVelTarget,
                                  const gtsam::Point3& satPosRef,
                                  const gtsam::Point3& satVelRef,
                                  const gtsam::Point3& receiverPosition,
                                  const gtsam::SharedNoiseModel& model,
                                  double satClkDriftTarget = 0.0, double satClkDriftRef = 0.0)
        : Base(model, velocityKey) {
        sdDopplerGeometry(dopplerTarget, dopplerRef, wavelengthTarget, wavelengthRef,
                          satPosTarget, satVelTarget, satPosRef, satVelRef, receiverPosition,
                          satClkDriftTarget, satClkDriftRef, offset_, velCoeff_);
    }

    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return std::make_shared<SingleDifferenceDopplerFactor>(*this);
    }

    gtsam::Vector evaluateError(const gtsam::Vector3& velocity,
                                gtsam::OptionalMatrixType Hvelocity) const override {
        if (Hvelocity) *Hvelocity = velCoeff_.transpose();
        return gtsam::Vector1(offset_ + velCoeff_.dot(velocity));
    }
};

/// Two-wavelength DDCP factor on an ECEF Point3 with a linear GLONASS IFB.
class DoubleDifferenceCarrierPhaseIfbFactor
    : public gtsam::NoiseModelFactorN<gtsam::Point3, double, double, double> {
    using Base = gtsam::NoiseModelFactorN<gtsam::Point3, double, double, double>;
    gtsam::gnss::DoubleDifferenceData dd_;
    double lamRef_, lamTarget_, deltaChannel_;

public:
    using Base::evaluateError;

    DoubleDifferenceCarrierPhaseIfbFactor(
        gtsam::Key posKey, gtsam::Key ambRefKey, gtsam::Key ambTargetKey, gtsam::Key ifbKey,
        double cpRovRef, double cpBaseRef, double cpRovTgt, double cpBaseTgt,
        const gtsam::Point3& satRefRov, const gtsam::Point3& satTgtRov,
        const gtsam::Point3& satRefBase, const gtsam::Point3& satTgtBase,
        const gtsam::Point3& basePos, double lamRef, double lamTarget, double deltaChannel,
        const gtsam::SharedNoiseModel& model)
        : Base(model, posKey, ambRefKey, ambTargetKey, ifbKey),
          dd_{cpRovRef, cpBaseRef, cpRovTgt, cpBaseTgt, satRefRov,
              satTgtRov, satRefBase, satTgtBase, basePos},
          lamRef_(lamRef), lamTarget_(lamTarget), deltaChannel_(deltaChannel) {}

    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return std::make_shared<DoubleDifferenceCarrierPhaseIfbFactor>(*this);
    }

    gtsam::Vector evaluateError(const gtsam::Point3& pos, const double& ambRef,
                                const double& ambTarget, const double& ifb,
                                gtsam::OptionalMatrixType Hpos,
                                gtsam::OptionalMatrixType HambRef,
                                gtsam::OptionalMatrixType HambTarget,
                                gtsam::OptionalMatrixType Hifb) const override {
        gtsam::Matrix13 H_pos;
        const double m = dd_.model(pos, Hpos ? &H_pos : nullptr);
        if (Hpos) *Hpos = H_pos;
        if (HambRef) *HambRef = gtsam::Matrix11::Constant(lamRef_);
        if (HambTarget) *HambTarget = gtsam::Matrix11::Constant(-lamTarget_);
        if (Hifb) *Hifb = gtsam::Matrix11::Constant(deltaChannel_);
        return gtsam::Vector1(m + lamRef_ * ambRef - lamTarget_ * ambTarget +
                              deltaChannel_ * ifb - dd_.observed());
    }
};

/// DDPR factor on an ECEF Point3 with a linear GLONASS code IFB.
class DoubleDifferencePseudorangeIfbFactor
    : public gtsam::NoiseModelFactorN<gtsam::Point3, double> {
    using Base = gtsam::NoiseModelFactorN<gtsam::Point3, double>;
    gtsam::gnss::DoubleDifferenceData dd_;
    double deltaChannel_;

public:
    using Base::evaluateError;

    DoubleDifferencePseudorangeIfbFactor(
        gtsam::Key posKey, gtsam::Key ifbKey, double prRovRef, double prBaseRef,
        double prRovTgt, double prBaseTgt, const gtsam::Point3& satRefRov,
        const gtsam::Point3& satTgtRov, const gtsam::Point3& satRefBase,
        const gtsam::Point3& satTgtBase, const gtsam::Point3& basePos, double deltaChannel,
        const gtsam::SharedNoiseModel& model)
        : Base(model, posKey, ifbKey),
          dd_{prRovRef, prBaseRef, prRovTgt, prBaseTgt, satRefRov,
              satTgtRov, satRefBase, satTgtBase, basePos},
          deltaChannel_(deltaChannel) {}

    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return std::make_shared<DoubleDifferencePseudorangeIfbFactor>(*this);
    }

    gtsam::Vector evaluateError(const gtsam::Point3& pos, const double& ifb,
                                gtsam::OptionalMatrixType Hpos,
                                gtsam::OptionalMatrixType Hifb) const override {
        gtsam::Matrix13 H_pos;
        const double m = dd_.model(pos, Hpos ? &H_pos : nullptr);
        if (Hpos) *Hpos = H_pos;
        if (Hifb) *Hifb = gtsam::Matrix11::Constant(deltaChannel_);
        return gtsam::Vector1(m + deltaChannel_ * ifb - dd_.observed());
    }
};

/// Single-difference Doppler factor with a kinematic lever-arm correction:
///   error = offset + g . (R_ecef_nav (v + R_nav_body (omega x lever)))
class SingleDifferenceDopplerFactorArm
    : public gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Vector3> {
    using Base = gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Vector3>;
    double offset_ = 0.0;
    gtsam::Point3 velCoeff_{0, 0, 0};
    gtsam::Pose3 ecefTnav_;
    gtsam::Point3 leverVel_{0, 0, 0};

public:
    using Base::evaluateError;

    SingleDifferenceDopplerFactorArm(
        gtsam::Key poseKey, gtsam::Key velocityKey, double dopplerTarget, double dopplerRef,
        double wavelengthTarget, double wavelengthRef, const gtsam::Point3& satPosTarget,
        const gtsam::Point3& satVelTarget, const gtsam::Point3& satPosRef,
        const gtsam::Point3& satVelRef, const gtsam::Point3& receiverPosition,
        const gtsam::Point3& leverArm, const gtsam::Pose3& ecef_T_nav,
        const gtsam::Point3& angularVelocity, const gtsam::SharedNoiseModel& model,
        double satClkDriftTarget = 0.0, double satClkDriftRef = 0.0)
        : Base(model, poseKey, velocityKey), ecefTnav_(ecef_T_nav) {
        sdDopplerGeometry(dopplerTarget, dopplerRef, wavelengthTarget, wavelengthRef,
                          satPosTarget, satVelTarget, satPosRef, satVelRef, receiverPosition,
                          satClkDriftTarget, satClkDriftRef, offset_, velCoeff_);
        leverVel_ = angularVelocity.cross(leverArm);
    }

    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return std::make_shared<SingleDifferenceDopplerFactorArm>(*this);
    }

    gtsam::Vector evaluateError(const gtsam::Pose3& pose, const gtsam::Vector3& velocity,
                                gtsam::OptionalMatrixType Hpose,
                                gtsam::OptionalMatrixType Hvelocity) const override {
        gtsam::Matrix3 Hinner;
        const gtsam::Point3 vNav = pose.rotation().rotate(leverVel_, Hinner);
        const gtsam::Matrix3 Rvel = ecefTnav_.rotation().matrix();
        const gtsam::Vector3 leverVelEcef = Rvel * vNav;
        const gtsam::Matrix3 Hrot = Rvel * Hinner;
        const gtsam::Vector3 vAntenna = Rvel * velocity + leverVelEcef;
        const gtsam::Vector3 g(velCoeff_);
        if (Hpose) {
            gtsam::Matrix16 H = gtsam::Matrix16::Zero();
            H.block<1, 3>(0, 0) = g.transpose() * Hrot;
            *Hpose = H;
        }
        if (Hvelocity) *Hvelocity = g.transpose() * Rvel;
        return gtsam::Vector1(offset_ + g.dot(vAntenna));
    }
};

/// Two-wavelength DDCP factor with lever arm and a linear GLONASS IFB.
class DoubleDifferenceCarrierPhaseIfbFactorArm
    : public gtsam::NoiseModelFactorN<gtsam::Pose3, double, double, double> {
    using Base = gtsam::NoiseModelFactorN<gtsam::Pose3, double, double, double>;
    gtsam::gnss::DoubleDifferenceData dd_;
    double lamRef_, lamTarget_, deltaChannel_;
    gtsam::gnss::LeverArm arm_;

public:
    using Base::evaluateError;

    DoubleDifferenceCarrierPhaseIfbFactorArm(
        gtsam::Key poseKey, gtsam::Key ambRefKey, gtsam::Key ambTargetKey, gtsam::Key ifbKey,
        double cpRovRef, double cpBaseRef, double cpRovTgt, double cpBaseTgt,
        const gtsam::Point3& satRefRov, const gtsam::Point3& satTgtRov,
        const gtsam::Point3& satRefBase, const gtsam::Point3& satTgtBase,
        const gtsam::Point3& basePos, double lamRef, double lamTarget, double deltaChannel,
        const gtsam::Point3& leverArm, const gtsam::Pose3& ecef_T_nav,
        const gtsam::SharedNoiseModel& model)
        : Base(model, poseKey, ambRefKey, ambTargetKey, ifbKey),
          dd_{cpRovRef, cpBaseRef, cpRovTgt, cpBaseTgt, satRefRov,
              satTgtRov, satRefBase, satTgtBase, basePos},
          lamRef_(lamRef), lamTarget_(lamTarget), deltaChannel_(deltaChannel),
          arm_(leverArm, ecef_T_nav) {}

    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return std::make_shared<DoubleDifferenceCarrierPhaseIfbFactorArm>(*this);
    }

    gtsam::Vector evaluateError(const gtsam::Pose3& pose, const double& ambRef,
                                const double& ambTarget, const double& ifb,
                                gtsam::OptionalMatrixType Hpose,
                                gtsam::OptionalMatrixType HambRef,
                                gtsam::OptionalMatrixType HambTarget,
                                gtsam::OptionalMatrixType Hifb) const override {
        gtsam::gnss::LeverArm::PoseFrame frame;
        const gtsam::Point3 ant = arm_.antennaPosition(pose, Hpose ? &frame : nullptr);
        gtsam::Matrix13 H_ant;
        const double m = dd_.model(ant, Hpose ? &H_ant : nullptr);
        if (Hpose) *Hpose = arm_.antennaPoseJacobian(H_ant, frame);
        if (HambRef) *HambRef = gtsam::Matrix11::Constant(lamRef_);
        if (HambTarget) *HambTarget = gtsam::Matrix11::Constant(-lamTarget_);
        if (Hifb) *Hifb = gtsam::Matrix11::Constant(deltaChannel_);
        return gtsam::Vector1(m + lamRef_ * ambRef - lamTarget_ * ambTarget +
                              deltaChannel_ * ifb - dd_.observed());
    }
};

/// DDPR factor with lever arm and a linear GLONASS code IFB.
class DoubleDifferencePseudorangeIfbFactorArm
    : public gtsam::NoiseModelFactorN<gtsam::Pose3, double> {
    using Base = gtsam::NoiseModelFactorN<gtsam::Pose3, double>;
    gtsam::gnss::DoubleDifferenceData dd_;
    double deltaChannel_;
    gtsam::gnss::LeverArm arm_;

public:
    using Base::evaluateError;

    DoubleDifferencePseudorangeIfbFactorArm(
        gtsam::Key poseKey, gtsam::Key ifbKey, double prRovRef, double prBaseRef,
        double prRovTgt, double prBaseTgt, const gtsam::Point3& satRefRov,
        const gtsam::Point3& satTgtRov, const gtsam::Point3& satRefBase,
        const gtsam::Point3& satTgtBase, const gtsam::Point3& basePos, double deltaChannel,
        const gtsam::Point3& leverArm, const gtsam::Pose3& ecef_T_nav,
        const gtsam::SharedNoiseModel& model)
        : Base(model, poseKey, ifbKey),
          dd_{prRovRef, prBaseRef, prRovTgt, prBaseTgt, satRefRov,
              satTgtRov, satRefBase, satTgtBase, basePos},
          deltaChannel_(deltaChannel), arm_(leverArm, ecef_T_nav) {}

    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return std::make_shared<DoubleDifferencePseudorangeIfbFactorArm>(*this);
    }

    gtsam::Vector evaluateError(const gtsam::Pose3& pose, const double& ifb,
                                gtsam::OptionalMatrixType Hpose,
                                gtsam::OptionalMatrixType Hifb) const override {
        gtsam::gnss::LeverArm::PoseFrame frame;
        const gtsam::Point3 ant = arm_.antennaPosition(pose, Hpose ? &frame : nullptr);
        gtsam::Matrix13 H_ant;
        const double m = dd_.model(ant, Hpose ? &H_ant : nullptr);
        if (Hpose) *Hpose = arm_.antennaPoseJacobian(H_ant, frame);
        if (Hifb) *Hifb = gtsam::Matrix11::Constant(deltaChannel_);
        return gtsam::Vector1(m + deltaChannel_ * ifb - dd_.observed());
    }
};

/// Non-holonomic constraint with an estimated vehicle-to-body mounting
/// rotation: the lateral and vertical velocity of the vehicle reference point,
///   v_vehicle = bRv^T (wRb^T v_world + omega x leverArm).
class NhcFactorCalib
    : public gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Vector3, gtsam::Rot3> {
    using Base = gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Vector3, gtsam::Rot3>;
    gtsam::Vector3 angularVelocity_;
    gtsam::Vector3 leverArm_;

public:
    using Base::evaluateError;

    NhcFactorCalib(gtsam::Key poseKey, gtsam::Key velocityKey, gtsam::Key mountKey,
                   const gtsam::Vector3& angularVelocity, const gtsam::Vector3& leverArm,
                   const gtsam::SharedNoiseModel& model)
        : Base(model, poseKey, velocityKey, mountKey),
          angularVelocity_(angularVelocity), leverArm_(leverArm) {}

    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return std::make_shared<NhcFactorCalib>(*this);
    }

    gtsam::Vector evaluateError(const gtsam::Pose3& pose, const gtsam::Vector3& velocity,
                                const gtsam::Rot3& mount, gtsam::OptionalMatrixType H_pose,
                                gtsam::OptionalMatrixType H_velocity,
                                gtsam::OptionalMatrixType H_mount) const override {
        const gtsam::Matrix3 bRw = pose.rotation().matrix().transpose();
        const gtsam::Vector3 bodyVelocity = bRw * velocity;
        const gtsam::Vector3 pointVelocity = bodyVelocity + angularVelocity_.cross(leverArm_);
        gtsam::Matrix3 H_unrotate;
        const gtsam::Vector3 vehicleVelocity = mount.unrotate(pointVelocity, H_unrotate);
        const gtsam::Matrix3 vRb = mount.matrix().transpose();
        if (H_pose) {
            gtsam::Matrix26 H;
            H << (vRb * gtsam::skewSymmetric(bodyVelocity)).bottomRows<2>(),
                gtsam::Matrix23::Zero();
            *H_pose = H;
        }
        if (H_velocity) *H_velocity = gtsam::Matrix23((vRb * bRw).bottomRows<2>());
        if (H_mount) *H_mount = gtsam::Matrix23(H_unrotate.bottomRows<2>());
        return vehicleVelocity.tail<2>();
    }
};

/// Not upstream: height of the antenna (pose * leverArm) along ``up`` (unit,
/// nav frame) minus that of ``target`` (nav frame). A road-surface height prior.
class AntennaHeightFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3> {
public:
    AntennaHeightFactor(gtsam::Key pose, const gtsam::Point3& leverArm,
                        const gtsam::Point3& target, const gtsam::Vector3& up,
                        const gtsam::SharedNoiseModel& model)
        : gtsam::NoiseModelFactorN<gtsam::Pose3>(model, pose), lever_(leverArm), target_(target), up_(up) {}

    gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                                gtsam::OptionalMatrixType H = nullptr) const override {
        gtsam::Matrix36 Hp;
        const gtsam::Point3 antenna = pose.transformFrom(lever_, H ? &Hp : nullptr);
        if (H) *H = up_.transpose() * Hp;
        return gtsam::Vector1(up_.dot(antenna - target_));
    }

private:
    gtsam::Point3 lever_;
    gtsam::Point3 target_;
    gtsam::Vector3 up_;
};

}  // namespace libgnss::fgo_tc

#endif  // GNSSPP_HAS_GTSAM
