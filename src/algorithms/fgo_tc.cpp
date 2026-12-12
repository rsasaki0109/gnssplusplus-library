// Sequential IMU/GNSS tightly-coupled factor-graph pipeline: a C++ port of
// gnss_fgo.runner / factors / slip / ar from
// inuex35/tightly-coupled-gnss-imu-fgo (BSD-3-Clause, see
// THIRD_PARTY_NOTICES.md).  Function names follow upstream so the two can be
// read side by side.

#include <libgnss++/algorithms/fgo_tc.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

#ifdef GNSSPP_HAS_GTSAM
#include "fgo_tc_factors.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#endif

namespace libgnss::fgo_tc {

// Tamagawa TAG300N1 / ADIS16505-2 datasheet plus measured vehicle vibration.
double defaultAccelNoise() { return std::hypot(2.84e-4, 2.83e-3); }
double defaultGyroNoise() { return std::hypot(4.01e-5, 4.01e-3); }
double defaultAccelBiasRw() { return 3.14e-4 / std::sqrt(1000.0); }
double defaultGyroBiasRw() { return 9.70e-6; }

#ifndef GNSSPP_HAS_GTSAM

struct ImuGnssTc::Impl {};

ImuGnssTc::ImuGnssTc(const NavigationData&, const Eigen::Vector3d&, const Eigen::Vector3d&,
                     ImuSeries, SignalSelection, SignalSelection, std::map<int, int>,
                     TcConfig) {}
ImuGnssTc::~ImuGnssTc() = default;
TcEpochResult ImuGnssTc::process(const ObsEpoch&, const ObsEpoch*) {
    throw std::runtime_error("ImuGnssTc needs a GTSAM build");
}
void ImuGnssTc::appendImu(double, const Eigen::Vector3d&, const Eigen::Vector3d&) {
    throw std::runtime_error("ImuGnssTc needs a GTSAM build");
}
double ImuGnssTc::lastImuTow() const { return -std::numeric_limits<double>::infinity(); }
NavigationData& ImuGnssTc::navigation() {
    throw std::runtime_error("ImuGnssTc needs a GTSAM build");
}
bool ImuGnssTc::available() { return false; }

#else

namespace {

using gtsam::Key;
using gtsam::Symbol;

constexpr double kClight = 299792458.0;
constexpr double kSclkStab = 5e-12;
constexpr double kCauchyK = 2.385;
constexpr double kHuberK = 1.345;
constexpr double kGloPrEfact = 1.5;
constexpr double kSigmaAmb0Gauge = 30.0;
constexpr double kDopSlipThresCyc = 1.0;
constexpr double kDopSlipMaxDt = 1.0;
constexpr double kPostfitZ = 3.29;
constexpr double kFfrtP0 = 0.001;
constexpr double kFfrtMin = 1.5;
constexpr double kFfrtMax = 3.0;
constexpr double kSigmaHoldCyc = 0.01;
constexpr int kMaxOut = 5;

Key P(int i) { return Symbol('P', i); }
Key V(int i) { return Symbol('v', i); }
Key B(int i) { return Symbol('b', i); }
Key M(int i) { return Symbol('m', i); }
Key N(int s, int f, long gen) {
    return Symbol('n', static_cast<std::uint64_t>(gen) * 1000000ULL + s * 10ULL + f);
}

gtsam::SharedNoiseModel noise1(double sigma) {
    return gtsam::noiseModel::Isotropic::Sigma(1, sigma);
}
gtsam::SharedNoiseModel cauchyNoise(double sigma) {
    return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(kCauchyK),
                                             noise1(sigma));
}
gtsam::SharedNoiseModel huberNoise(double sigma) {
    return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(kHuberK),
                                             noise1(sigma));
}

Eigen::Vector3d ecef2pos(const Eigen::Vector3d& r) {
    constexpr double re = 6378137.0;
    constexpr double fe = 1.0 / 298.257223563;
    const double e2 = fe * (2.0 - fe);
    const double r2 = r.x() * r.x() + r.y() * r.y();
    double z = r.z(), zk = 0.0, v = re;
    while (std::abs(z - zk) >= 1e-4) {
        zk = z;
        const double sinp = z / std::sqrt(r2 + z * z);
        v = re / std::sqrt(1.0 - e2 * sinp * sinp);
        z = r.z() + v * e2 * sinp;
    }
    return {std::atan(z / std::sqrt(r2)), std::atan2(r.y(), r.x()),
            std::sqrt(r2 + z * z) - v};
}

Eigen::Matrix3d eulerToRBody2Enu(double roll, double pitch, double heading) {
    const double cr = std::cos(roll), sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double ch = std::cos(heading), sh = std::sin(heading);
    Eigen::Matrix3d r_ned2body;
    r_ned2body << cp * ch, cp * sh, -sp,
        sr * sp * ch - cr * sh, sr * sp * sh + cr * ch, sr * cp,
        cr * sp * ch + sr * sh, cr * sp * sh - sr * ch, cr * cp;
    Eigen::Matrix3d ned2enu;
    ned2enu << 0, 1, 0, 1, 0, 0, 0, 0, -1;
    const Eigen::Matrix3d flu2frd = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
    return ned2enu * r_ned2body.transpose() * flu2frd;
}

struct SatState {
    int outage_count = 0;
    std::optional<Key> amb_key;
    long amb_gen = 0;
};

struct CpFactor {
    int ref_sat, j_sat, f;
    double lam, sigma;
    gtsam::NoiseModelFactor::shared_ptr factor;
};

int searchRight(const std::vector<double>& t, int from, double value) {
    return static_cast<int>(std::upper_bound(t.begin() + from, t.end(), value) - t.begin());
}

}  // namespace

struct ImuGnssTc::Impl {
    NavigationData nav;
    Eigen::Vector3d base_ecef;
    Eigen::Matrix3d R_enu2ecef;
    gtsam::Pose3 ecef_T_nav;
    gtsam::Point3 base_pt;
    ImuSeries imu;
    SignalSelection rov_sig, base_sig;
    std::map<int, int> glo_ch;
    TcConfig cfg;
    QcConfig qc_cfg;
    ReceiverQc rover_qc, base_qc;
    Eigen::Vector3d nav_x;

    // SatStateMap
    std::map<SatFreq, SatState> track;
    std::map<std::tuple<int, int, int>, double> prev_gf;
    std::map<SatFreq, std::tuple<double, double, double>> prev_dop;
    std::map<SatFreq, int> postfit_jump;
    std::map<int, int> ref_sats;
    std::map<int, std::pair<Key, long>> glo_ifb, glo_code_ifb;

    std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother;
    std::shared_ptr<gtsam::PreintegrationCombinedParams> imu_params;
    gtsam::imuBias::ConstantBias tc_bias;
    bool have_bias = false;
    gtsam::Point3 lever_tc{0, 0, 0};
    int imu_idx = 0;
    int node_idx = 0;
    double tc_time = 0.0;
    double epoch_dt = 0.2;
    std::optional<GNSSTime> last_obs_t;
    gtsam::Values last_estimate;
    /// Hold factors of the last fixed epoch (armode 2), entered with the next
    /// epoch's update instead of a separate one (same factors, half the ISAM2
    /// updates on fixed epochs).
    gtsam::NonlinearFactorGraph pending_hold;
    std::vector<CpFactor> last_cp_factors;

    SatState& state(int s, int f) { return track[{s, f}]; }

    Eigen::Vector3d antennaEcef(const gtsam::Pose3& pose, const Eigen::Vector3d& ecef_body) const {
        if (Eigen::Vector3d(lever_tc).norm() == 0.0) return ecef_body;
        const Eigen::Matrix3d R = ecef_T_nav.compose(pose).rotation().matrix();
        return ecef_body + R * Eigen::Vector3d(lever_tc);
    }

    double ddObsSigma(bool pseudorange, const std::array<double, 4>& snrs) const {
        const double fact = pseudorange ? cfg.err_eratio_pr : 1.0;
        const double a = fact * cfg.err_a;
        const double d = kClight * kSclkStab * epoch_dt;
        double var = 2.0 * d * d;
        for (double s : snrs) var += 2.0 * a * a * snrVarScale(s);
        return std::sqrt(var);
    }

    // ── epoch 0 ──
    gtsam::NavState setupEpoch0(const GNSSTime& t, const Eigen::Vector3d& init_ecef,
                                gtsam::NonlinearFactorGraph& graph, gtsam::Values& values) {
        imu_idx = searchRight(imu.tow, imu_idx, t.tow + 1e-6);
        Eigen::Vector3d bias_acc = Eigen::Vector3d::Zero(), bias_gyro = Eigen::Vector3d::Zero();
        const int n_max = std::min(3000, imu_idx);
        if (n_max > 100) {
            Eigen::Vector3d am = Eigen::Vector3d::Zero(), gm = Eigen::Vector3d::Zero();
            for (int i = 0; i < n_max; ++i) {
                am += imu.acc[i];
                gm += imu.gyro[i];
            }
            am /= n_max;
            gm /= n_max;
            const double g = am.norm();
            if (g > 1.0) bias_acc = am - 9.81 * am / g;
            bias_gyro = gm;
        }
        const gtsam::imuBias::ConstantBias bias0(bias_acc, bias_gyro);
        tc_bias = bias0;
        have_bias = true;

        const int n_static = std::max(1, std::min(500, imu_idx));
        Eigen::Vector3d acc_avg = Eigen::Vector3d::Zero();
        for (int i = 0; i < n_static; ++i) acc_avg += imu.acc[i];
        acc_avg /= n_static;
        const Eigen::Vector3d tilt = acc_avg - bias_acc;
        const double pitch = std::atan2(tilt.x(), std::sqrt(tilt.y() * tilt.y() + tilt.z() * tilt.z()));
        const double roll = std::atan2(tilt.y(), tilt.z());
        const gtsam::Rot3 rot0(eulerToRBody2Enu(roll, pitch, 0.0));
        const Eigen::Vector3d enu0 = R_enu2ecef.transpose() * (init_ecef - base_ecef);
        const Eigen::Vector3d body0 = enu0 - rot0.matrix() * cfg.lever_arm;
        const gtsam::Pose3 pose0(rot0, gtsam::Point3(body0));

        imu_params = gtsam::PreintegrationCombinedParams::MakeSharedU(9.81);
        imu_params->setBodyPSensor(gtsam::Pose3());
        const double an = cfg.acc_noise > 0 ? cfg.acc_noise : defaultAccelNoise();
        const double gn = cfg.gyro_noise > 0 ? cfg.gyro_noise : defaultGyroNoise();
        const double ab = cfg.acc_bias_rw > 0 ? cfg.acc_bias_rw : defaultAccelBiasRw();
        const double gb = cfg.gyro_bias_rw > 0 ? cfg.gyro_bias_rw : defaultGyroBiasRw();
        imu_params->setAccelerometerCovariance(an * an * gtsam::I_3x3);
        imu_params->setGyroscopeCovariance(gn * gn * gtsam::I_3x3);
        imu_params->setIntegrationCovariance(1e-3 * gtsam::I_3x3);
        imu_params->setBiasAccCovariance(ab * ab * gtsam::I_3x3);
        imu_params->setBiasOmegaCovariance(gb * gb * gtsam::I_3x3);
        lever_tc = gtsam::Point3(cfg.lever_arm);

        gtsam::ISAM2Params params;
        params.setFactorization("QR");
        params.setRelinearizeThreshold(0.01);
        params.relinearizeSkip = 1;
        smoother = std::make_unique<gtsam::IncrementalFixedLagSmoother>(cfg.fls_lag, params);
        tc_time = 0.0;
        node_idx = 0;

        values.insert(P(0), pose0);
        values.insert(V(0), gtsam::Vector3(gtsam::Vector3::Zero()));
        values.insert(B(0), bias0);
        const double rot_sigma = 2.0 * M_PI / 180.0;
        graph.addPrior(P(0), pose0,
                       gtsam::noiseModel::Diagonal::Sigmas(
                           (gtsam::Vector6() << rot_sigma, rot_sigma, M_PI, 1e4, 1e4, 1e4).finished()));
        graph.addPrior(V(0), gtsam::Vector3(gtsam::Vector3::Zero()),
                       gtsam::noiseModel::Isotropic::Sigma(3, 1.0));
        const double ba0 = std::hypot(0.02, 9.81 * std::sin(rot_sigma));
        graph.addPrior(B(0), bias0,
                       gtsam::noiseModel::Diagonal::Sigmas(
                           (gtsam::Vector6() << ba0, ba0, ba0, 0.01, 0.01, 0.01).finished()));
        values.insert(M(0), gtsam::Rot3());
        graph.addPrior(M(0), gtsam::Rot3(),
                       gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(0.005, 0.03, 0.03)));
        return gtsam::NavState(pose0, gtsam::Vector3::Zero());
    }

    // ── slip.py ──
    int detectSlips(const ObsEpoch& obs, const DdMeasurements* dd) {
        std::set<SatFreq> reset, current;
        const double tow = obs.time.tow;
        const int ns = dd ? static_cast<int>(dd->sat.size()) : 0;
        for (int i = 0; i < ns; ++i) {
            const int s = dd->sat[i];
            const SatObs& so = obs.sats[dd->iu[i]];
            const auto lams = slotWavelengths(rov_sig, s, glo_ch);
            for (int f = 0; f < kNumFreq; ++f) {
                current.insert({s, f});
                state(s, f).outage_count = 0;
                if (so.lli[f] & 1) reset.insert({s, f});
            }
            if (lams.size() >= 2) {
                const int nfl = std::min<int>(kNumFreq, lams.size());
                bool slipped = false;
                for (int fa = 0; fa < nfl; ++fa) {
                    if (so.L[fa] == 0.0 || lams[fa] <= 0.0) continue;
                    for (int fb = fa + 1; fb < nfl; ++fb) {
                        if (so.L[fb] == 0.0 || lams[fb] <= 0.0) continue;
                        const double gf = so.L[fa] * lams[fa] - so.L[fb] * lams[fb];
                        const auto key = std::make_tuple(s, fa, fb);
                        const auto it = prev_gf.find(key);
                        if (it != prev_gf.end() && it->second != 0.0 &&
                            std::abs(gf - it->second) > cfg.thres_slip) {
                            slipped = true;
                        }
                        prev_gf[key] = gf;
                    }
                }
                if (slipped) {
                    for (int f = 0; f < kNumFreq; ++f) reset.insert({s, f});
                }
            }
            for (int f = 0; f < kNumFreq; ++f) {
                if (so.L[f] == 0.0 || so.D[f] == 0.0) continue;
                const SatFreq key{s, f};
                const auto it = prev_dop.find(key);
                if (it != prev_dop.end()) {
                    const auto [pL, pD, ptow] = it->second;
                    const double dt = tow - ptow;
                    if (dt > 0.0 && dt <= kDopSlipMaxDt &&
                        std::abs((so.L[f] - pL) + 0.5 * (so.D[f] + pD) * dt) > kDopSlipThresCyc) {
                        reset.insert(key);
                    }
                }
                prev_dop[key] = {so.L[f], so.D[f], tow};
            }
        }
        for (auto& [key, st] : track) {
            if (current.count(key)) continue;
            if (++st.outage_count > kMaxOut) reset.insert(key);
        }
        int n_reset = 0;
        for (const auto& key : reset) {
            SatState& st = state(key.first, key.second);
            if (st.amb_key) {
                st.amb_key.reset();
                ++n_reset;
            }
            ++st.amb_gen;
        }
        return n_reset;
    }

    std::pair<std::set<SatFreq>, std::set<SatFreq>> detectPostfitSlips(const gtsam::Values& est) {
        std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> groups;
        std::vector<std::pair<int, int>> group_order;
        for (const auto& cp : last_cp_factors) {
            if (cp.lam <= 0.0) continue;
            double res;
            try {
                res = cp.factor->unwhitenedError(est)(0);
            } catch (const std::exception&) {
                continue;
            }
            int k = static_cast<int>(std::nearbyint(res / cp.lam));
            if (!(k != 0 && std::abs(res - k * cp.lam) <= kPostfitZ * cp.sigma)) k = 0;
            const std::pair<int, int> g{cp.ref_sat, cp.f};
            if (!groups.count(g)) group_order.push_back(g);
            groups[g].push_back({cp.j_sat, k});
        }
        std::vector<std::pair<SatFreq, int>> jumps;
        for (const auto& g : group_order) {
            const auto& items = groups[g];
            bool all = items.size() >= 2;
            std::set<int> ks;
            for (const auto& [j, k] : items) {
                if (k == 0) all = false;
                ks.insert(k);
            }
            if (all) {
                jumps.push_back({g, ks.size() == 1 ? -*ks.begin() : 0});
                continue;
            }
            jumps.push_back({g, 0});
            for (const auto& [j, k] : items) jumps.push_back({{j, g.second}, k});
        }
        std::set<SatFreq> flagged, reset;
        for (const auto& [sf, k] : jumps) {
            if (k == 0) {
                postfit_jump.erase(sf);
                continue;
            }
            flagged.insert(sf);
            const auto it = postfit_jump.find(sf);
            if (it != postfit_jump.end() && it->second == k) {
                reset.insert(sf);
                postfit_jump.erase(it);
            } else {
                postfit_jump[sf] = k;
            }
        }
        for (const auto& sf : reset) {
            SatState& st = state(sf.first, sf.second);
            st.amb_key.reset();
            ++st.amb_gen;
        }
        return {flagged, reset};
    }

    // ── factors.py ──
    struct DdCtx {
        gtsam::NonlinearFactorGraph* graph;
        gtsam::Values* values;
        Key key_pose;
        const gtsam::Values* estimate;
        std::map<SatFreq, Key> new_amb;
        std::set<SatFreq> visible, seeded;
        std::vector<CpFactor> cp_factors;
        std::map<int, Key> ifb_cache, code_ifb_cache;
    };

    Key resolveArcAmbKey(DdCtx& ctx, int sat, int freq) {
        const SatFreq sf{sat, freq};
        const auto it = ctx.new_amb.find(sf);
        if (it != ctx.new_amb.end()) return it->second;
        SatState& st = state(sat, freq);
        if (st.amb_key && ctx.estimate && ctx.estimate->exists(*st.amb_key)) {
            const Key k_old = *st.amb_key;
            ++st.amb_gen;
            const Key k_new = N(sat, freq, st.amb_gen);
            ctx.values->insert(k_new, ctx.estimate->at<double>(k_old));
            ctx.graph->emplace_shared<gtsam::BetweenFactor<double>>(k_old, k_new, 0.0,
                                                                    noise1(cfg.amb_rw_sigma));
            ctx.new_amb[sf] = k_new;
            return k_new;
        }
        if (st.amb_key) {
            st.amb_key.reset();
            ++st.amb_gen;
        }
        return N(sat, freq, st.amb_gen);
    }

    void initAmbiguity(DdCtx& ctx, int sat, int freq, Key key_n, double cpr, double cpb,
                       double prr, double prb, double lam) {
        const SatFreq sf{sat, freq};
        if (ctx.new_amb.count(sf) || ctx.values->exists(key_n)) return;
        if (ctx.estimate && ctx.estimate->exists(key_n)) {
            ctx.new_amb[sf] = key_n;
            return;
        }
        const double n0 = ((cpr - cpb) - (prr - prb)) / lam;
        ctx.values->insert(key_n, n0);
        ctx.graph->addPrior(key_n, n0, noise1(kSigmaAmb0Gauge));
        ctx.seeded.insert(sf);
        ctx.new_amb[sf] = key_n;
    }

    Key resolveIfbKey(DdCtx& ctx, int f, bool code) {
        auto& cache = code ? ctx.code_ifb_cache : ctx.ifb_cache;
        auto& map = code ? glo_code_ifb : glo_ifb;
        const char sym = code ? 'c' : 'g';
        const double prior = code ? 2.0 : 0.5;
        const double rw = code ? 1e-3 : 1e-4;
        if (cache.count(f)) return cache[f];
        std::optional<Key> prev;
        long gen = 0;
        if (map.count(f)) {
            prev = map[f].first;
            gen = map[f].second;
        }
        Key key;
        if (prev && ctx.estimate && ctx.estimate->exists(*prev)) {
            ++gen;
            key = Symbol(sym, (static_cast<std::uint64_t>(f) << 20) | gen);
            ctx.values->insert(key, ctx.estimate->at<double>(*prev));
            ctx.graph->emplace_shared<gtsam::BetweenFactor<double>>(*prev, key, 0.0, noise1(rw));
        } else {
            if (prev) ++gen;
            key = Symbol(sym, (static_cast<std::uint64_t>(f) << 20) | gen);
            ctx.values->insert(key, 0.0);
            ctx.graph->addPrior(key, 0.0, noise1(prior));
        }
        map[f] = {key, gen};
        cache[f] = key;
        return key;
    }

    int buildDdFactors(gtsam::NonlinearFactorGraph& graph, gtsam::Values& values,
                       const ObsEpoch& obs, const ObsEpoch* obsb, const DdMeasurements* dd,
                       int key_idx, const gtsam::Values* estimate,
                       std::set<SatFreq>& visible, std::set<SatFreq>& seeded) {
        last_cp_factors.clear();
        if (!dd || !obsb || dd->sat.empty()) return 0;
        const int ns = static_cast<int>(dd->sat.size());
        DdCtx ctx{&graph, &values, P(key_idx), estimate, {}, {}, {}, {}, {}, {}};
        int n_dd = 0;
        for (const auto& [sys, sigs] : rov_sig) {
            std::vector<int> idx_sys;
            for (int i = 0; i < ns; ++i) {
                if (satSys(dd->sat[i]) == sys) idx_sys.push_back(i);
            }
            if (idx_sys.size() < 2) continue;
            std::vector<double> snr(ns, 0.0);
            for (int i : idx_sys) {
                double best = 0.0;
                bool any = false;
                for (double s : obs.sats[dd->iu[i]].S) {
                    if (s > 0) {
                        best = any ? std::max(best, s) : s;
                        any = true;
                    }
                }
                snr[i] = any ? best : 0.0;
            }
            // _pick_ref_sat_idx
            int ref_idx = -1;
            const auto prev = ref_sats.find(sys);
            if (prev != ref_sats.end() && !(sys == BDS && isBdsGeo(prev->second))) {
                for (int i : idx_sys) {
                    if (dd->sat[i] == prev->second) ref_idx = i;
                }
            }
            if (ref_idx < 0) {
                std::vector<int> pool;
                for (int i : idx_sys) {
                    if (!(sys == BDS && isBdsGeo(dd->sat[i]))) pool.push_back(i);
                }
                if (pool.empty()) pool = idx_sys;
                double best = INFINITY;
                for (int i : pool) {
                    const double se = std::max(std::sin(dd->el[i]), 0.1);
                    const double v = snrVarScale(snr[i]) / (se * se);
                    if (v < best) {
                        best = v;
                        ref_idx = i;
                    }
                }
            }
            const int ref_sat = dd->sat[ref_idx];
            ref_sats[sys] = ref_sat;
            const auto lams = slotWavelengths(rov_sig, ref_sat, glo_ch);
            const SatObs& ru = obs.sats[dd->iu[ref_idx]];
            const SatObs& rb = obsb->sats[dd->ir[ref_idx]];
            const gtsam::Point3 ref_pt = dd->rover.pos[dd->iu[ref_idx]];
            const gtsam::Point3 ref_base_pt = dd->base.pos[dd->ir[ref_idx]];
            for (int j_idx : idx_sys) {
                if (j_idx == ref_idx) continue;
                const int j_sat = dd->sat[j_idx];
                if (sys == BDS && isBdsGeo(j_sat)) continue;
                const SatObs& ju = obs.sats[dd->iu[j_idx]];
                const SatObs& jb = obsb->sats[dd->ir[j_idx]];
                const gtsam::Point3 j_pt = dd->rover.pos[dd->iu[j_idx]];
                const gtsam::Point3 j_base_pt = dd->base.pos[dd->ir[j_idx]];
                for (int f = 0; f < kNumFreq; ++f) {
                    if (dd->sd_P[ref_idx][f] == 0.0 || dd->sd_P[j_idx][f] == 0.0) continue;
                    const double pr[4] = {ru.P[f], rb.P[f], ju.P[f], jb.P[f]};
                    if (pr[0] == 0 || pr[1] == 0 || pr[2] == 0 || pr[3] == 0) continue;
                    const std::array<double, 4> snrs{ru.S[f], rb.S[f], ju.S[f], jb.S[f]};
                    double sigma_pr = ddObsSigma(true, snrs);
                    if (sys == GLO) sigma_pr *= kGloPrEfact;
                    const double sigma_cp = ddObsSigma(false, snrs);
                    const auto chOf = [this](int s) {
                        const auto it = glo_ch.find(s);
                        return it == glo_ch.end() ? 0 : it->second;
                    };
                    if (sys == GLO) {
                        const double delta_ch = chOf(ref_sat) - chOf(j_sat);
                        const Key key_cifb = resolveIfbKey(ctx, f, true);
                        graph.emplace_shared<DoubleDifferencePseudorangeIfbFactorArm>(
                            P(key_idx), key_cifb, pr[0], pr[1], pr[2], pr[3], ref_pt, j_pt,
                            ref_base_pt, j_base_pt, base_pt, delta_ch, lever_tc, ecef_T_nav,
                            cauchyNoise(sigma_pr));
                    } else {
                        graph.emplace_shared<gtsam::DoubleDifferencePseudorangeFactorArm>(
                            P(key_idx), pr[0], pr[1], pr[2], pr[3], ref_pt, j_pt, ref_base_pt,
                            j_base_pt, base_pt, lever_tc, ecef_T_nav, cauchyNoise(sigma_pr));
                    }
                    ++n_dd;
                    if (dd->sd_L[ref_idx][f] == 0.0 || dd->sd_L[j_idx][f] == 0.0) continue;
                    double lam_ref, lam_j;
                    if (sys == GLO) {
                        const auto lams_j = slotWavelengths(rov_sig, j_sat, glo_ch);
                        lam_ref = f < static_cast<int>(lams.size()) ? lams[f] : 0.0;
                        lam_j = f < static_cast<int>(lams_j.size()) ? lams_j[f] : 0.0;
                        if (lam_ref <= 0 || lam_j <= 0) continue;
                    } else {
                        if (f >= static_cast<int>(lams.size()) || lams[f] <= 0) continue;
                        lam_ref = lam_j = lams[f];
                    }
                    const double cp[4] = {ru.L[f] * lam_ref, rb.L[f] * lam_ref, ju.L[f] * lam_j,
                                          jb.L[f] * lam_j};
                    if (cp[0] == 0 || cp[1] == 0 || cp[2] == 0 || cp[3] == 0) continue;
                    ctx.visible.insert({ref_sat, f});
                    ctx.visible.insert({j_sat, f});
                    const Key kr = resolveArcAmbKey(ctx, ref_sat, f);
                    const Key kj = resolveArcAmbKey(ctx, j_sat, f);
                    initAmbiguity(ctx, ref_sat, f, kr, cp[0], cp[1], pr[0], pr[1], lam_ref);
                    initAmbiguity(ctx, j_sat, f, kj, cp[2], cp[3], pr[2], pr[3], lam_j);
                    gtsam::NoiseModelFactor::shared_ptr factor;
                    if (sys == GLO) {
                        const double delta_ch = chOf(ref_sat) - chOf(j_sat);
                        const Key key_ifb = resolveIfbKey(ctx, f, false);
                        factor = std::make_shared<DoubleDifferenceCarrierPhaseIfbFactorArm>(
                            P(key_idx), kr, kj, key_ifb, cp[0], cp[1], cp[2], cp[3], ref_pt, j_pt,
                            ref_base_pt, j_base_pt, base_pt, lam_ref, lam_j, delta_ch, lever_tc,
                            ecef_T_nav, cauchyNoise(sigma_cp));
                        ctx.cp_factors.push_back({ref_sat, j_sat, f, 0.0, sigma_cp, factor});
                    } else {
                        factor = std::make_shared<gtsam::DoubleDifferenceCarrierPhaseFactorArm>(
                            P(key_idx), kr, kj, cp[0], cp[1], cp[2], cp[3], ref_pt, j_pt,
                            ref_base_pt, j_base_pt, base_pt, lam_ref, lever_tc, ecef_T_nav,
                            cauchyNoise(sigma_cp));
                        ctx.cp_factors.push_back({ref_sat, j_sat, f, lam_ref, sigma_cp, factor});
                    }
                    graph.push_back(factor);
                    ++n_dd;
                }
            }
        }
        for (const auto& [sf, k] : ctx.new_amb) state(sf.first, sf.second).amb_key = k;
        last_cp_factors = ctx.cp_factors;
        visible = ctx.visible;
        seeded = ctx.seeded;
        return n_dd;
    }

    int addSdDopplerFactors(gtsam::NonlinearFactorGraph& graph, int key_idx, const ObsEpoch& obs,
                            const DdMeasurements* dd, const Eigen::Vector3d& pred_ecef,
                            const std::optional<Eigen::Vector3d>& gyro_mean) {
        if (!dd) return 0;
        struct Row {
            int sat;
            Eigen::Vector3d pos, vel;
            double doppler, lam, snr;
        };
        std::vector<Row> rows;
        for (std::size_t si = 0; si < dd->sat.size(); ++si) {
            const int s = dd->sat[si];
            const int i_obs = dd->iu[si];
            const SatObs& so = obs.sats[i_obs];
            std::vector<double> lams;
            bool have_lams = false;
            for (int f = 0; f < kNumFreq; ++f) {
                if (so.D[f] == 0.0) continue;
                if (!have_lams) {
                    lams = slotWavelengths(rov_sig, s, glo_ch);
                    have_lams = true;
                }
                if (f < static_cast<int>(lams.size()) && lams[f] > 0) {
                    rows.push_back({s, dd->rover.pos[i_obs], dd->rover.vel[i_obs], so.D[f],
                                    lams[f], so.S[f]});
                    break;
                }
            }
        }
        if (rows.size() < 2) return 0;
        std::vector<double> sig(rows.size());
        std::size_t i_ref = 0;
        for (std::size_t i = 0; i < rows.size(); ++i) {
            sig[i] = cfg.dop_sigma0 * std::sqrt(snrVarScale(rows[i].snr));
            if (sig[i] < sig[i_ref]) i_ref = i;
        }
        Eigen::Vector3d omega = Eigen::Vector3d::Zero();
        if (gyro_mean) omega = *gyro_mean - (have_bias ? tc_bias.gyroscope() : Eigen::Vector3d::Zero());
        const Row& ref = rows[i_ref];
        int n = 0;
        for (std::size_t i = 0; i < rows.size(); ++i) {
            if (i == i_ref) continue;
            const Row& r = rows[i];
            graph.emplace_shared<SingleDifferenceDopplerFactorArm>(
                P(key_idx), V(key_idx), r.doppler, ref.doppler, r.lam, ref.lam, r.pos, r.vel,
                ref.pos, ref.vel, pred_ecef, lever_tc, ecef_T_nav, omega,
                cauchyNoise(std::hypot(sig[i], sig[i_ref])), 0.0, 0.0);
            ++n;
        }
        return n;
    }

    bool addNhcFactor(gtsam::NonlinearFactorGraph& graph, int key_idx,
                      const std::optional<Eigen::Vector3d>& gyro_mean) {
        if (cfg.nhc_sigma_lat <= 0 || cfg.nhc_sigma_vert <= 0) return false;
        Eigen::Vector3d omega = Eigen::Vector3d::Zero();
        if (gyro_mean) omega = *gyro_mean - (have_bias ? tc_bias.gyroscope() : Eigen::Vector3d::Zero());
        graph.emplace_shared<NhcFactorCalib>(
            P(key_idx), V(key_idx), M(key_idx), omega, cfg.nhc_lever,
            gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector2(cfg.nhc_sigma_lat, cfg.nhc_sigma_vert)));
        return true;
    }

    void updateSmoother(const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& values,
                        int key_idx) {
        tc_time += epoch_dt;
        gtsam::FixedLagSmoother::KeyTimestampMap ts;
        ts[P(key_idx)] = tc_time;
        ts[V(key_idx)] = tc_time;
        ts[B(key_idx)] = tc_time;
        if (key_idx > 0) {
            ts[P(key_idx - 1)] = tc_time;
            ts[V(key_idx - 1)] = tc_time;
            ts[B(key_idx - 1)] = tc_time;
            ts[M(key_idx - 1)] = tc_time;
        }
        for (const Key k : values.keys()) ts[k] = tc_time;
        if (pending_hold.empty()) {
            smoother->update(graph, values, ts);
        } else {
            gtsam::NonlinearFactorGraph all(pending_hold);
            all.push_back(graph);
            pending_hold = gtsam::NonlinearFactorGraph();
            smoother->update(all, values, ts);
        }
    }

    // ── ar.py ──
    std::optional<Eigen::Vector3d> runAr(const DdMeasurements* dd,
                                         const std::map<SatFreq, Key>& amb_dict, Key key_pose,
                                         const std::map<int, double>& snr,
                                         const std::set<SatFreq>& visible,
                                         const std::set<SatFreq>& seeded,
                                         const std::map<int, double>& sat_res, int& nb,
                                         std::vector<std::array<long, 4>>& dd_int) {
        nb = 0;
        dd_int.clear();
        if (cfg.armode == 0 || !dd) return std::nullopt;
        try {
            const gtsam::ISAM2& isam2 = smoother->getISAM2();
            const gtsam::Values est = smoother->calculateEstimate();
            if (!est.exists(key_pose)) return std::nullopt;
            const std::set<int> present(dd->sat.begin(), dd->sat.end());
            std::vector<SatFreq> keys;
            std::map<SatFreq, double> values;
            for (const auto& [sf, k] : amb_dict) {
                if (present.count(sf.first) && est.exists(k) && satSys(sf.first) != GLO &&
                    !seeded.count(sf) && (visible.empty() || visible.count(sf))) {
                    keys.push_back(sf);
                    values[sf] = est.at<double>(k);
                }
            }
            if (keys.size() < 2) return std::nullopt;
            gtsam::KeyVector kv{key_pose};
            for (const auto& sf : keys) kv.push_back(amb_dict.at(sf));
            const gtsam::JointMarginal jm = isam2.jointMarginalCovariance(kv);
            const int m = static_cast<int>(keys.size());
            Eigen::MatrixXd cov(m, m), cross(3, m);
            for (int i = 0; i < m; ++i) {
                const Key ka = amb_dict.at(keys[i]);
                for (int j = 0; j < m; ++j) cov(i, j) = jm.at(ka, amb_dict.at(keys[j]))(0, 0);
                cross.col(i) = jm.at(key_pose, ka).block<3, 1>(3, 0);
            }
            cross = est.at<gtsam::Pose3>(key_pose).rotation().matrix() * cross;
            if (!cov.allFinite() || !cross.allFinite()) return std::nullopt;
            std::map<int, double> elev, snr_d;
            for (std::size_t i = 0; i < dd->sat.size(); ++i) elev[dd->sat[i]] = dd->el[i];
            std::map<int, double> elev_keys;
            for (const auto& sf : keys) {
                elev_keys[sf.first] = elev[sf.first];
                if (!snr.empty()) {
                    const auto it = snr.find(sf.first);
                    snr_d[sf.first] = it == snr.end() ? 0.0 : it->second;
                }
            }
            const AmbiguityResolver resolver(kFfrtP0, cfg.elmaskar_deg * M_PI / 180.0, kFfrtMin,
                                             kFfrtMax);
            const ResolverResult res =
                resolver.resolve(values, cov, keys, elev_keys, true, sat_res, snr_d);
            if (res.nb <= 0) return std::nullopt;

            // fixed_state
            Eigen::Vector3d fixed_pos = nav_x;
            std::map<SatFreq, int> idx;
            for (int i = 0; i < m; ++i) idx[keys[i]] = i;
            const int np = static_cast<int>(res.pairs.size());
            Eigen::MatrixXd D = Eigen::MatrixXd::Zero(np, m);
            for (int r = 0; r < np; ++r) {
                D(r, idx[res.pairs[r].first]) = 1.0;
                D(r, idx[res.pairs[r].second]) = -1.0;
            }
            Eigen::VectorXd xv(m);
            for (int i = 0; i < m; ++i) xv(i) = values[keys[i]];
            const Eigen::VectorXd y_float = D * xv;
            const Eigen::MatrixXd Qb = D * cov * D.transpose();
            const Eigen::MatrixXd Qab = cross * D.transpose();
            Eigen::PartialPivLU<Eigen::MatrixXd> lu(Qb.transpose());
            bool singular = false;
            for (Eigen::Index i = 0; i < Qb.rows(); ++i) {
                if (lu.matrixLU()(i, i) == 0.0) singular = true;
            }
            if (!singular) {
                const Eigen::MatrixXd gain = lu.solve(Qab.transpose()).transpose();
                const Eigen::Vector3d d_enu = gain * (y_float - *res.dd_fixed);
                fixed_pos = nav_x - R_enu2ecef * d_enu;
            }
            if (cfg.armode >= 2 && res.dropped == 0) {
                gtsam::NonlinearFactorGraph hold;
                for (int r = 0; r < np; ++r) {
                    const auto kr = amb_dict.find(res.pairs[r].first);
                    const auto kt = amb_dict.find(res.pairs[r].second);
                    if (kr != amb_dict.end() && kt != amb_dict.end() && est.exists(kr->second) &&
                        est.exists(kt->second)) {
                        hold.emplace_shared<gtsam::BetweenFactor<double>>(
                            kt->second, kr->second, std::nearbyint((*res.dd_fixed)(r)),
                            huberNoise(kSigmaHoldCyc));
                    }
                }
                pending_hold = std::move(hold);
            }
            for (int r = 0; r < np; ++r) {
                const double b = (*res.dd_fixed)(r);
                if (std::abs(b - std::nearbyint(b)) > 1e-6) continue;  // partial AR: not fixed
                // restore(): N_tgt = N_ref - b
                dd_int.push_back({res.pairs[r].first.first, res.pairs[r].second.first,
                                  res.pairs[r].first.second, -std::lround(b)});
            }
            nb = res.nb;
            return fixed_pos;
        } catch (const std::exception&) {
            nb = 0;
            return std::nullopt;
        }
    }

    // ── runner.py ──
    TcEpochResult runEpoch(const ObsEpoch& obs, const ObsEpoch* obsb, const DdMeasurements* dd) {
        TcEpochResult out;
        out.ecef = nav_x;
        out.tc_epoch = node_idx;
        const int ns = dd ? static_cast<int>(dd->sat.size()) : 0;
        gtsam::NonlinearFactorGraph graph;
        gtsam::Values values;
        gtsam::NavState pred;
        std::optional<Eigen::Vector3d> gyro_mean;
        std::optional<gtsam::Values> estimate;
        int key_idx;
        if (!smoother) {
            if (ns < 4) return out;
            key_idx = 0;
            out.tc_epoch = 0;
            pred = setupEpoch0(obs.time, nav_x, graph, values);
        } else {
            key_idx = ++node_idx;
            out.tc_epoch = key_idx;
            const double target = obs.time.tow + 1e-6;
            const int end_idx = searchRight(imu.tow, imu_idx, target);
            gtsam::PreintegratedCombinedMeasurements pim(imu_params, tc_bias);
            Eigen::Vector3d gsum = Eigen::Vector3d::Zero();
            for (int i = imu_idx; i < end_idx; ++i) {
                double d = i > 0 ? std::round((imu.tow[i] - imu.tow[i - 1]) * 1e4) / 1e4 : 0.0;
                if (!(d > 0.0 && d <= 0.1)) d = 0.01;
                pim.integrateMeasurement(imu.acc[i], imu.gyro[i], d);
                gsum += imu.gyro[i];
            }
            const int n_imu = std::max(0, end_idx - imu_idx);
            imu_idx = end_idx;
            out.n_imu = n_imu;
            if (n_imu == 0) return out;
            gyro_mean = gsum / n_imu;
            estimate = smoother->calculateEstimate();
            if (!estimate->exists(P(key_idx - 1))) {
                out.error = "prev_pose_missing";
                return out;
            }
            const auto pose_prev = estimate->at<gtsam::Pose3>(P(key_idx - 1));
            const auto vel_prev = estimate->at<gtsam::Vector3>(V(key_idx - 1));
            const auto bias_prev = estimate->at<gtsam::imuBias::ConstantBias>(B(key_idx - 1));
            pred = pim.predict(gtsam::NavState(pose_prev, vel_prev), bias_prev);
            values.insert(P(key_idx), pred.pose());
            values.insert(V(key_idx), gtsam::Vector3(pred.velocity()));
            values.insert(B(key_idx), bias_prev);
            graph.emplace_shared<gtsam::CombinedImuFactor>(P(key_idx - 1), V(key_idx - 1),
                                                           P(key_idx), V(key_idx), B(key_idx - 1),
                                                           B(key_idx), pim);
            values.insert(M(key_idx), estimate->at<gtsam::Rot3>(M(key_idx - 1)));
            const double rw = cfg.nhc_calib_rw;
            graph.emplace_shared<gtsam::BetweenFactor<gtsam::Rot3>>(
                M(key_idx - 1), M(key_idx), gtsam::Rot3(),
                gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(1e-6, rw, rw)));
        }

        out.nsat = ns;
        out.n_slip = detectSlips(obs, dd);
        const Eigen::Vector3d pred_enu = pred.pose().translation();
        const Eigen::Vector3d pred_ecef =
            antennaEcef(pred.pose(), R_enu2ecef * pred_enu + base_ecef);

        std::set<SatFreq> visible, seeded;
        out.n_dd = buildDdFactors(graph, values, obs, obsb, dd, key_idx,
                                  estimate ? &*estimate : nullptr, visible, seeded);
        out.doppler_sd_n = addSdDopplerFactors(graph, key_idx, obs, dd, pred_ecef, gyro_mean);
        out.nhc = addNhcFactor(graph, key_idx, gyro_mean);

        gtsam::Pose3 pose_tc;
        Eigen::Vector3d ecef_tc;
        try {
            updateSmoother(graph, values, key_idx);
            const gtsam::Values est = smoother->calculateEstimate();
            pose_tc = est.at<gtsam::Pose3>(P(key_idx));
            last_estimate = est;
            tc_bias = est.at<gtsam::imuBias::ConstantBias>(B(key_idx));
            ecef_tc = R_enu2ecef * Eigen::Vector3d(pose_tc.translation()) + base_ecef;
            out.vel_enu = est.at<gtsam::Vector3>(V(key_idx));
        } catch (const std::exception& ex) {
            out.error = ex.what();
            out.ecef = nav_x;
            return out;
        }
        out.solved = true;

        const auto [flagged, reset] = detectPostfitSlips(last_estimate);
        out.n_postfit_slip = static_cast<int>(reset.size());
        const Eigen::Vector3d float_antenna = antennaEcef(pose_tc, ecef_tc);
        nav_x = float_antenna;

        std::map<int, double> sat_res;
        for (const auto& cp : last_cp_factors) {
            double err;
            try {
                err = std::abs(cp.factor->unwhitenedError(last_estimate)(0));
            } catch (const std::exception&) {
                continue;
            }
            if (std::isfinite(err)) {
                const auto it = sat_res.find(cp.j_sat);
                sat_res[cp.j_sat] = it == sat_res.end() ? err : std::max(it->second, err);
            }
        }
        std::map<SatFreq, Key> amb_dict;
        for (const auto& [sf, st] : track) {
            if (st.amb_key && !flagged.count(sf)) amb_dict[sf] = *st.amb_key;
        }
        std::map<int, double> snr;
        for (int si = 0; si < ns; ++si) {
            const SatObs& so = obs.sats[dd->iu[si]];
            double best = 0.0;
            bool any = false;
            for (double s : so.S) {
                if (s > 0) {
                    best = any ? std::max(best, s) : s;
                    any = true;
                }
            }
            if (any) snr[dd->sat[si]] = best;
        }
        std::set<SatFreq> vis;
        for (const auto& sf : visible) {
            if (!flagged.count(sf)) vis.insert(sf);
        }
        int nb = 0;
        const auto fixed_pos =
            runAr(dd, amb_dict, P(key_idx), snr, vis, seeded, sat_res, nb, out.dd_int);
        if (nb > 0 && fixed_pos) {
            out.fixed = true;
            out.nb = nb;
            out.lambda_correction = (*fixed_pos - float_antenna).norm();
            out.ecef = *fixed_pos;
        } else {
            out.ecef = float_antenna;
            out.dd_int.clear();
        }
        return out;
    }
};

ImuGnssTc::ImuGnssTc(const NavigationData& nav, const Eigen::Vector3d& pos0,
                     const Eigen::Vector3d& base_ecef, ImuSeries imu,
                     SignalSelection rover_signals, SignalSelection base_signals,
                     std::map<int, int> glonass_channels, TcConfig config)
    : impl_(std::make_unique<Impl>()) {
    Impl& s = *impl_;
    s.nav = nav;
    s.base_ecef = base_ecef;
    const Eigen::Vector3d llh = ecef2pos(base_ecef);
    const double sl = std::sin(llh.x()), cl = std::cos(llh.x());
    const double sn = std::sin(llh.y()), cn = std::cos(llh.y());
    s.R_enu2ecef << -sn, -sl * cn, cl * cn, cn, -sl * sn, cl * sn, 0, cl, sl;
    s.ecef_T_nav = gtsam::Pose3(gtsam::Rot3(s.R_enu2ecef), gtsam::Point3(base_ecef));
    s.base_pt = gtsam::Point3(base_ecef);
    s.imu = std::move(imu);
    s.rov_sig = std::move(rover_signals);
    s.base_sig = std::move(base_signals);
    s.glo_ch = std::move(glonass_channels);
    s.cfg = std::move(config);
    s.qc_cfg.elmin = s.cfg.elmin_deg * M_PI / 180.0;
    s.qc_cfg.cnr_min = s.cfg.cnr_min_dbhz;
    s.nav_x = pos0;
}

ImuGnssTc::~ImuGnssTc() = default;

bool ImuGnssTc::available() { return true; }

void ImuGnssTc::appendImu(double tow, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro) {
    ImuSeries& imu = impl_->imu;
    if (!imu.tow.empty() && tow < imu.tow.back()) {
        throw std::invalid_argument("appendImu: IMU samples must come in time order");
    }
    imu.tow.push_back(tow);
    imu.acc.push_back(acc);
    imu.gyro.push_back(gyro);
}

double ImuGnssTc::lastImuTow() const {
    const ImuSeries& imu = impl_->imu;
    return imu.tow.empty() ? -std::numeric_limits<double>::infinity() : imu.tow.back();
}

NavigationData& ImuGnssTc::navigation() { return impl_->nav; }

TcEpochResult ImuGnssTc::process(const ObsEpoch& rover, const ObsEpoch* base) {
    Impl& s = *impl_;
    if (s.last_obs_t) {
        const double dt = rover.time - *s.last_obs_t;
        if (dt > 0) s.epoch_dt = dt;
    }
    s.last_obs_t = rover.time;
    std::optional<DdMeasurements> dd;
    if (base != nullptr) {
        dd = prepareDoubleDifferences(rover, *base, s.nav, s.nav_x, s.base_ecef, s.rov_sig,
                                      s.base_sig, s.qc_cfg, s.rover_qc, s.base_qc, s.glo_ch);
        if (dd && dd->sat.size() < 4) dd.reset();
    }
    return s.runEpoch(rover, base, dd ? &*dd : nullptr);
}

#endif  // GNSSPP_HAS_GTSAM

}  // namespace libgnss::fgo_tc
