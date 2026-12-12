// Whole-run batch IMU/GNSS pipeline: a C++ port of gnss_fgo.batch,
// batch_graph and batch_ar from inuex35/tightly-coupled-gnss-imu-fgo
// (BSD-3-Clause, see THIRD_PARTY_NOTICES.md).  Function names follow
// upstream.  GNSS-only batch -> TC float (Huber, then Cauchy) -> LAMBDA on
// per-epoch arc covariances (selected inversion along the time chain) ->
// TC fix -> per-epoch FIX validation.

#include <libgnss++/algorithms/fgo_tc.hpp>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>
#include <unordered_map>

#ifdef GNSSPP_HAS_GTSAM
#include "fgo_tc_factors.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/WnoaFactor.h>
#include <gtsam/slam/BetweenFactor.h>

#include <Eigen/Sparse>
#endif

namespace libgnss::fgo_tc {

#ifndef GNSSPP_HAS_GTSAM

BatchResult runBatch(const BatchMeasurements&, const ImuSeries&, const BatchConfig&,
                     const std::function<void(const std::string&)>&) {
    throw std::runtime_error("the batch IMU/GNSS pipeline needs a build with GTSAM");
}

#else

namespace {

using gtsam::Key;
using gtsam::Symbol;
using Clock = std::chrono::steady_clock;

Key X(int k) { return Symbol('x', k); }
Key V(int k) { return Symbol('v', k); }
Key B(int k) { return Symbol('b', k); }
Key N(int a) { return Symbol('n', a); }
Key gloN(int a) { return Symbol('l', a); }
Key gloIfb(int f) { return Symbol('g', f); }
Key gloCodeIfb(int f) { return Symbol('c', f); }
const Key kMount = Symbol('m', 0);
Key Trop(int w) { return Symbol('z', w); }
Key Iono(int sat, int w) { return Symbol('i', static_cast<std::uint64_t>(sat) * 100000 + w); }

double seconds(Clock::time_point t0) {
    return std::chrono::duration<double>(Clock::now() - t0).count();
}

gtsam::SharedNoiseModel robustNoise(double sigma, double k, bool cauchy) {
    auto base = gtsam::noiseModel::Isotropic::Sigma(1, sigma);
    if (k <= 0.0) return base;
    if (cauchy) {
        return gtsam::noiseModel::Robust::Create(
            gtsam::noiseModel::mEstimator::Cauchy::Create(k), base);
    }
    return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(k),
                                             base);
}
gtsam::SharedNoiseModel huberNoise(double s, double k) { return robustNoise(s, k, false); }
gtsam::SharedNoiseModel cauchyNoise(double s, double k) { return robustNoise(s, k, true); }

/// utils.enu_frame: (R_enu2ecef, ecef_T_nav) at the base.
std::pair<Eigen::Matrix3d, gtsam::Pose3> enuFrame(const Eigen::Vector3d& rb) {
    constexpr double re = 6378137.0;
    constexpr double fe = 1.0 / 298.257223563;
    const double e2 = fe * (2.0 - fe);
    const double r2 = rb.x() * rb.x() + rb.y() * rb.y();
    double z = rb.z(), zk = 0.0;
    while (std::abs(z - zk) >= 1e-4) {
        zk = z;
        const double sinp = z / std::sqrt(r2 + z * z);
        const double v = re / std::sqrt(1.0 - e2 * sinp * sinp);
        z = rb.z() + v * e2 * sinp;
    }
    const double lat = std::atan(z / std::sqrt(r2)), lon = std::atan2(rb.y(), rb.x());
    const double sl = std::sin(lat), cl = std::cos(lat), sn = std::sin(lon), cn = std::cos(lon);
    Eigen::Matrix3d R;
    R << -sn, -sl * cn, cl * cn, cn, -sl * sn, cl * sn, 0, cl, sl;
    return {R, gtsam::Pose3(gtsam::Rot3(R), gtsam::Point3(rb))};
}

gtsam::Point3 pt(const Eigen::Vector3d& v) { return gtsam::Point3(v); }

/// _iter_sd_doppler: (epoch, target row, reference row, SD sigma).
template <class Fn>
void iterSdDoppler(const std::vector<BatchDopplerRow>& dop, int n_ep, double sigma0, Fn&& fn) {
    std::size_t lo = 0;
    for (int k = 0; k < n_ep; ++k) {
        std::size_t hi = lo;
        while (hi < dop.size() && dop[hi].epoch == k) ++hi;
        if (hi - lo >= 2) {
            std::vector<double> sig;
            for (std::size_t i = lo; i < hi; ++i) {
                sig.push_back(sigma0 * std::sqrt(snrVarScale(dop[i].snr)));
            }
            const std::size_t ir =
                static_cast<std::size_t>(std::min_element(sig.begin(), sig.end()) - sig.begin());
            for (std::size_t j = 0; j < sig.size(); ++j) {
                if (j != ir) fn(k, dop[lo + j], dop[lo + ir], std::hypot(sig[j], sig[ir]));
            }
        }
        lo = hi;
    }
}

// ── residual atmosphere (BatchConfig::atmo) ──

/// Time windows of the piecewise-constant atmosphere variables.
struct AtmoLayout {
    bool on = false;
    std::vector<int> win;        ///< window of each epoch
    std::vector<int> win_first;  ///< first epoch of each window
    std::map<int, std::pair<int, int>> sat_win;  ///< first / last window per satellite
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    double iono_scale = 1.0;     ///< baseline / 10 km
};

AtmoLayout atmoLayout(const BatchMeasurements& m, const BatchConfig& cfg) {
    AtmoLayout a;
    if (!cfg.atmo || m.tow.empty()) return a;
    a.on = true;
    const int n_ep = static_cast<int>(m.tow.size());
    a.win.resize(n_ep);
    long prev = std::numeric_limits<long>::min();
    for (int k = 0; k < n_ep; ++k) {
        const long b = static_cast<long>(std::floor((m.tow[k] - m.tow[0]) / cfg.atmo_window));
        if (b != prev) {
            a.win_first.push_back(k);
            prev = b;
        }
        a.win[k] = static_cast<int>(a.win_first.size()) - 1;
    }
    auto note = [&](const BatchDdRow& r) {
        const int w = a.win[r.epoch];
        for (int s : {r.sat_ref, r.sat_tgt}) {
            auto it = a.sat_win.find(s);
            if (it == a.sat_win.end()) a.sat_win[s] = {w, w};
            else it->second.second = std::max(it->second.second, w);
        }
    };
    for (const auto& r : m.rows) note(r);
    for (const auto& r : m.pr_rows) note(r);
    for (const auto& r : m.glo_cp_rows) note(r);
    a.origin = m.rb;
    a.up = m.rb.normalized();
    a.iono_scale = std::max((m.pos0 - m.rb).norm(), 1000.0) / 1e4;
    return a;
}

/// Prior on the first window and a random walk between windows.
void addAtmoVariables(gtsam::NonlinearFactorGraph& graph, gtsam::Values& init,
                      const AtmoLayout& a, const BatchConfig& cfg) {
    if (!a.on) return;
    const int nw = static_cast<int>(a.win_first.size());
    auto chain = [&](auto key, int w0, int w1, double sigma, double rw) {
        for (int w = w0; w <= w1; ++w) {
            init.insert(key(w), 0.0);
            if (w == w0) {
                graph.add(gtsam::PriorFactor<double>(
                    key(w), 0.0, gtsam::noiseModel::Isotropic::Sigma(1, sigma)));
            } else {
                graph.add(gtsam::BetweenFactor<double>(
                    key(w - 1), key(w), 0.0,
                    gtsam::noiseModel::Isotropic::Sigma(1, rw * std::sqrt(cfg.atmo_window))));
            }
        }
    };
    chain([](int w) { return Trop(w); }, 0, nw - 1, cfg.trop_sigma, cfg.trop_rw);
    for (const auto& [sat, range] : a.sat_win) {
        chain([sat = sat](int w) { return Iono(sat, w); }, range.first, range.second,
              cfg.iono_sigma * a.iono_scale, cfg.iono_rw * a.iono_scale);
    }
}

/// Adds ``f`` to ``graph``, with the atmosphere terms of row ``r`` when on.
/// Code sees +I, carrier -I; both see the troposphere.
template <class F>
void addGnss(gtsam::NonlinearFactorGraph& graph, const AtmoLayout& a, const BatchDdRow& r,
             bool carrier, F&& f) {
    if (!a.on) {
        graph.add(std::forward<F>(f));
        return;
    }
    constexpr double kLamL1 = 299792458.0 / 1575.42e6;
    auto mapping = [&](const Eigen::Vector3d& sat) {
        const Eigen::Vector3d los = (sat - a.origin).normalized();
        return 1.0 / std::max(los.dot(a.up), 0.1);
    };
    const int w = a.win[r.epoch];
    gtsam::KeyVector keys{Trop(w)};
    std::vector<double> coef{mapping(r.sat[0]) - mapping(r.sat[1])};
    if (r.lam_ref > 0.0 && r.lam_tgt > 0.0) {
        const double qr = std::pow(r.lam_ref / kLamL1, 2), qt = std::pow(r.lam_tgt / kLamL1, 2);
        const double sgn = carrier ? -1.0 : 1.0;
        keys.push_back(Iono(r.sat_ref, w));
        coef.push_back(sgn * qr);
        keys.push_back(Iono(r.sat_tgt, w));
        coef.push_back(-sgn * qt);
    }
    graph.add(LinearTermsFactor(std::make_shared<std::decay_t<F>>(std::forward<F>(f)), keys,
                                std::move(coef)));
}

void addAmbiguities(gtsam::NonlinearFactorGraph& graph, gtsam::Values& init,
                    const std::vector<BatchDdRow>& rows, double sig_amb) {
    std::vector<char> seen;
    const auto prior = gtsam::noiseModel::Isotropic::Sigma(1, sig_amb);
    for (const BatchDdRow& r : rows) {
        const int arcs[2] = {r.arc_ref, r.arc_tgt};
        for (int side = 0; side < 2; ++side) {
            const int a = arcs[side];
            if (a >= static_cast<int>(seen.size())) seen.resize(a + 1, 0);
            if (seen[a]) continue;
            seen[a] = 1;
            const double sd = ((r.cp[2 * side] - r.cp[2 * side + 1]) -
                               (r.pr[2 * side] - r.pr[2 * side + 1])) /
                              r.lam_ref;
            init.insert(N(a), sd);
            graph.add(gtsam::PriorFactor<double>(N(a), sd, prior));
        }
    }
}

void addGloAmbiguities(gtsam::NonlinearFactorGraph& graph, gtsam::Values& init,
                       const std::vector<BatchDdRow>& rows, double sig_amb) {
    std::set<int> seen_amb, seen_ifb;
    const auto prior_amb = gtsam::noiseModel::Isotropic::Sigma(1, sig_amb);
    const auto prior_ifb = gtsam::noiseModel::Isotropic::Sigma(1, 0.5);
    const auto prior_cifb = gtsam::noiseModel::Isotropic::Sigma(1, 2.0);
    for (const BatchDdRow& r : rows) {
        if (seen_ifb.insert(r.freq).second) {
            init.insert(gloIfb(r.freq), 0.0);
            graph.add(gtsam::PriorFactor<double>(gloIfb(r.freq), 0.0, prior_ifb));
            init.insert(gloCodeIfb(r.freq), 0.0);
            graph.add(gtsam::PriorFactor<double>(gloCodeIfb(r.freq), 0.0, prior_cifb));
        }
        const int arcs[2] = {r.arc_ref, r.arc_tgt};
        const double lams[2] = {r.lam_ref, r.lam_tgt};
        for (int side = 0; side < 2; ++side) {
            if (!seen_amb.insert(arcs[side]).second) continue;
            const double sd = ((r.cp[2 * side] - r.cp[2 * side + 1]) -
                               (r.pr[2 * side] - r.pr[2 * side + 1])) /
                              lams[side];
            init.insert(gloN(arcs[side]), sd);
            graph.add(gtsam::PriorFactor<double>(gloN(arcs[side]), sd, prior_amb));
        }
    }
}

// ── GNSS-only graph ──

std::pair<gtsam::NonlinearFactorGraph, gtsam::Values> buildGnssGraph(
    const BatchMeasurements& m, const BatchConfig& cfg) {
    const int n_ep = static_cast<int>(m.tow.size());
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values init;
    const gtsam::Point3 pos0 = pt(m.pos0), base = pt(m.rb);
    const gtsam::Vector3 q_psd = gtsam::Vector3::Constant(10.0);
    for (int k = 0; k < n_ep; ++k) {
        init.insert(X(k), pos0);
        init.insert(V(k), gtsam::Vector3(gtsam::Vector3::Zero()));
        if (k > 0) {
            graph.add(gtsam::WnoaMotionFactor<gtsam::Point3>(
                gtsam::StateData(X(k - 1), V(k - 1), m.tow[k - 1]),
                gtsam::StateData(X(k), V(k), m.tow[k]), q_psd));
        }
    }
    graph.add(gtsam::PriorFactor<gtsam::Point3>(X(0), pos0,
                                                gtsam::noiseModel::Isotropic::Sigma(3, 100.0)));
    graph.add(gtsam::PriorFactor<gtsam::Vector3>(V(0), gtsam::Vector3::Zero(),
                                                 gtsam::noiseModel::Isotropic::Sigma(3, 50.0)));
    addAmbiguities(graph, init, m.rows, cfg.sig_amb);
    const AtmoLayout atmo = atmoLayout(m, cfg);
    addAtmoVariables(graph, init, atmo, cfg);
    auto add_dd = [&](const BatchDdRow& r) {
        const int k = r.epoch;
        addGnss(graph, atmo, r, false,
                gtsam::DoubleDifferencePseudorangeFactor(
                    X(k), r.pr[0], r.pr[1], r.pr[2], r.pr[3], pt(r.sat[0]), pt(r.sat[1]),
                    pt(r.sat[2]), pt(r.sat[3]), base,
                    huberNoise(cfg.sig_pr * r.weight, cfg.huber)));
        if (r.arc_ref >= 0) {
            addGnss(graph, atmo, r, true,
                    gtsam::DoubleDifferenceCarrierPhaseFactor(
                        X(k), N(r.arc_ref), N(r.arc_tgt), r.cp[0], r.cp[1], r.cp[2], r.cp[3],
                        pt(r.sat[0]), pt(r.sat[1]), pt(r.sat[2]), pt(r.sat[3]), base,
                        r.lam_ref, huberNoise(cfg.sig_cp * r.weight, cfg.huber)));
        }
    };
    for (const auto& r : m.rows) add_dd(r);
    for (const auto& r : m.pr_rows) add_dd(r);
    if (!m.glo_cp_rows.empty()) {
        addGloAmbiguities(graph, init, m.glo_cp_rows, cfg.sig_amb);
        for (const auto& r : m.glo_cp_rows) {
            const int k = r.epoch, f = r.freq;
            addGnss(graph, atmo, r, false,
                    DoubleDifferencePseudorangeIfbFactor(
                        X(k), gloCodeIfb(f), r.pr[0], r.pr[1], r.pr[2], r.pr[3],
                        pt(r.sat[0]), pt(r.sat[1]), pt(r.sat[2]), pt(r.sat[3]), base, r.dch,
                        huberNoise(cfg.sig_pr * r.weight, cfg.huber)));
            addGnss(graph, atmo, r, true,
                    DoubleDifferenceCarrierPhaseIfbFactor(
                        X(k), gloN(r.arc_ref), gloN(r.arc_tgt), gloIfb(f), r.cp[0], r.cp[1],
                        r.cp[2], r.cp[3], pt(r.sat[0]), pt(r.sat[1]), pt(r.sat[2]),
                        pt(r.sat[3]), base, r.lam_ref, r.lam_tgt, r.dch,
                        huberNoise(cfg.sig_cp * r.weight, cfg.huber)));
        }
    }
    iterSdDoppler(m.dop, n_ep, cfg.dop_sigma0,
                  [&](int k, const BatchDopplerRow& t, const BatchDopplerRow& ref, double sig) {
                      graph.add(SingleDifferenceDopplerFactor(
                          V(k), t.hz, ref.hz, t.lam, ref.lam, pt(t.pos), pt(t.vel),
                          pt(ref.pos), pt(ref.vel), pos0, huberNoise(sig, cfg.huber_dop)));
                  });
    return {graph, init};
}

gtsam::NonlinearFactorGraph addFix(const gtsam::NonlinearFactorGraph& graph,
                                   const std::vector<std::array<long, 3>>& accepted,
                                   double sig_fix) {
    gtsam::NonlinearFactorGraph fgraph(graph);
    const auto noise = gtsam::noiseModel::Isotropic::Sigma(1, sig_fix);
    for (const auto& [r, t, n] : accepted) {
        fgraph.add(gtsam::BetweenFactor<double>(N(static_cast<int>(r)), N(static_cast<int>(t)),
                                                static_cast<double>(n), noise));
    }
    return fgraph;
}

// ── TC graph ──

struct TcGraph {
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values init;
    std::vector<std::size_t> idx_pr, idx_cp, idx_glo_cp, idx_dop;
};

/// np.gradient along time (second order inside, first order at the ends).
std::vector<Eigen::Vector3d> gradient(const std::vector<Eigen::Vector3d>& f,
                                      const std::vector<double>& x) {
    const std::size_t n = f.size();
    std::vector<Eigen::Vector3d> g(n, Eigen::Vector3d::Zero());
    if (n < 2) return g;
    g[0] = (f[1] - f[0]) / (x[1] - x[0]);
    g[n - 1] = (f[n - 1] - f[n - 2]) / (x[n - 1] - x[n - 2]);
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const double d1 = x[i] - x[i - 1], d2 = x[i + 1] - x[i];
        const double a = -d2 / (d1 * (d1 + d2));
        const double b = (d2 - d1) / (d1 * d2);
        const double c = d1 / (d2 * (d1 + d2));
        g[i] = a * f[i - 1] + b * f[i] + c * f[i + 1];
    }
    return g;
}

TcGraph buildTcGraph(const BatchMeasurements& m, const ImuSeries& imu,
                     const std::vector<Eigen::Vector3d>& ant_ecef, const BatchConfig& cfg,
                     bool use_cauchy, const Eigen::Matrix3d& R_enu2ecef,
                     const gtsam::Pose3& ecef_T_nav) {
    auto gnss_noise = [&](double s) {
        return use_cauchy ? cauchyNoise(s, cfg.cauchy) : huberNoise(s, cfg.huber);
    };
    auto dop_noise = [&](double s) {
        return use_cauchy ? cauchyNoise(s, cfg.cauchy) : huberNoise(s, cfg.huber_dop);
    };
    const int n_ep = static_cast<int>(m.tow.size());

    // initial_trajectory
    std::vector<Eigen::Vector3d> ant(n_ep);
    for (int k = 0; k < n_ep; ++k) ant[k] = R_enu2ecef.transpose() * (ant_ecef[k] - m.rb);
    const auto grad = gradient(ant, m.tow);
    std::vector<Eigen::Vector3d> vel(n_ep, Eigen::Vector3d::Zero());
    for (int k = 0; k < n_ep; ++k) {
        for (int j = k - 2; j <= k + 2; ++j) {
            if (j >= 0 && j < n_ep) vel[k] += grad[j] * 0.2;
        }
    }
    std::vector<double> speed(n_ep);
    std::vector<int> idx(n_ep);
    int first_moving = -1, last = -1;
    for (int k = 0; k < n_ep; ++k) {
        speed[k] = std::hypot(vel[k].x(), vel[k].y());
        if (speed[k] > 1.0) {
            last = k;
            if (first_moving < 0) first_moving = k;
        }
        idx[k] = last;
    }
    if (first_moving < 0) {
        throw std::runtime_error(
            "Cannot initialize heading: no smoothed horizontal GNSS speed exceeds 1 m/s.");
    }
    std::vector<gtsam::Pose3> poses(n_ep);
    for (int k = 0; k < n_ep; ++k) {
        const int j = idx[k] < 0 ? first_moving : idx[k];
        const gtsam::Rot3 Rk = gtsam::Rot3::Ypr(std::atan2(vel[j].y(), vel[j].x()), 0.0, 0.0);
        poses[k] = gtsam::Pose3(Rk, gtsam::Point3(ant[k] - Rk.matrix() * cfg.lever));
    }

    int i03 = 0;
    while (i03 < n_ep && !(speed[i03] > 0.3)) ++i03;
    if (i03 == n_ep) i03 = 0;
    const double t_still = m.tow[i03] - 1.0;
    Eigen::Vector3d bg0 = Eigen::Vector3d::Zero();
    {
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        std::size_t cnt = 0;
        for (std::size_t i = 0; i < imu.tow.size(); ++i) {
            if (imu.tow[i] < t_still) {
                sum += imu.gyro[i];
                ++cnt;
            }
        }
        if (cnt > 100) bg0 = sum / static_cast<double>(cnt);
    }
    const gtsam::imuBias::ConstantBias bias0(Eigen::Vector3d::Zero(), bg0);
    const gtsam::Point3 lever = pt(cfg.lever), base = pt(m.rb);

    auto params = gtsam::PreintegrationCombinedParams::MakeSharedU(cfg.gravity);
    params->setBodyPSensor(gtsam::Pose3());
    const double an = cfg.acc_noise > 0 ? cfg.acc_noise : defaultAccelNoise();
    const double gn = cfg.gyro_noise > 0 ? cfg.gyro_noise : defaultGyroNoise();
    const double ab = cfg.acc_bias_rw > 0 ? cfg.acc_bias_rw : defaultAccelBiasRw();
    const double gb = cfg.gyro_bias_rw > 0 ? cfg.gyro_bias_rw : defaultGyroBiasRw();
    params->setAccelerometerCovariance(an * an * gtsam::I_3x3);
    params->setGyroscopeCovariance(gn * gn * gtsam::I_3x3);
    params->setIntegrationCovariance(cfg.integ_cov * gtsam::I_3x3);
    params->setBiasAccCovariance(ab * ab * gtsam::I_3x3);
    params->setBiasOmegaCovariance(gb * gb * gtsam::I_3x3);

    TcGraph out;
    auto& graph = out.graph;
    auto& init = out.init;
    const auto nhc_noise =
        gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector2(cfg.nhc_sigma_lat, cfg.nhc_sigma_vert));

    std::vector<int> cut(n_ep);
    for (int k = 0; k < n_ep; ++k) {
        cut[k] = static_cast<int>(std::upper_bound(imu.tow.begin(), imu.tow.end(),
                                                   m.tow[k] + 1e-6) -
                                  imu.tow.begin());
    }
    std::vector<Eigen::Vector3d> omega(n_ep, Eigen::Vector3d::Zero());
    for (int k = 0; k < n_ep; ++k) {
        init.insert(X(k), poses[k]);
        init.insert(V(k), gtsam::Vector3(vel[k]));
        init.insert(B(k), bias0);
        const int lo = k > 0 ? cut[k - 1] : std::max(cut[0] - 20, 0);
        if (cut[k] > lo) {
            Eigen::Vector3d s = Eigen::Vector3d::Zero();
            for (int i = lo; i < cut[k]; ++i) s += imu.gyro[i];
            omega[k] = s / static_cast<double>(cut[k] - lo) - bg0;
        }
        if (k == 0) continue;
        gtsam::PreintegratedCombinedMeasurements pim(params, bias0);
        double tcur = m.tow[k - 1];
        for (int i = cut[k - 1]; i < cut[k]; ++i) {
            if (imu.tow[i] > tcur) pim.integrateMeasurement(imu.acc[i], imu.gyro[i], imu.tow[i] - tcur);
            tcur = imu.tow[i];
        }
        if (m.tow[k] > tcur && cut[k] > 0) {
            pim.integrateMeasurement(imu.acc[cut[k] - 1], imu.gyro[cut[k] - 1], m.tow[k] - tcur);
        }
        graph.add(gtsam::CombinedImuFactor(X(k - 1), V(k - 1), X(k), V(k), B(k - 1), B(k), pim));
    }

    init.insert(kMount, gtsam::Rot3());
    graph.add(gtsam::PriorFactor<gtsam::Rot3>(
        kMount, gtsam::Rot3(), gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(0.01, 0.1, 0.1))));
    for (int k = 0; k < n_ep; ++k) {
        graph.add(NhcFactorCalib(X(k), V(k), kMount, omega[k], gtsam::Vector3::Zero(), nhc_noise));
    }
    graph.add(gtsam::PriorFactor<gtsam::Pose3>(
        X(0), poses[0],
        gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector6() << 0.05, 0.05, 0.5, 1.0, 1.0, 1.0).finished())));
    graph.add(gtsam::PriorFactor<gtsam::Vector3>(V(0), gtsam::Vector3(vel[0]),
                                                 gtsam::noiseModel::Isotropic::Sigma(3, 0.5)));
    graph.add(gtsam::PriorFactor<gtsam::imuBias::ConstantBias>(
        B(0), bias0,
        gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector6() << 0.05, 0.05, 0.05, 0.005, 0.005, 0.005).finished())));

    if (!cfg.height_priors.empty()) {
        std::map<long, int> ep;
        for (int k = 0; k < n_ep; ++k) ep[std::lround(m.tow[k] * 10)] = k;
        for (const auto& hp : cfg.height_priors) {
            const auto e = ep.find(std::lround(hp.tow * 10));
            if (e == ep.end()) continue;
            const gtsam::Point3 target = ecef_T_nav.transformTo(gtsam::Point3(hp.ecef));
            // Local vertical at the target, in the nav frame.
            const double lat = std::atan2(hp.ecef.z(), std::hypot(hp.ecef.x(), hp.ecef.y()));
            const double lon = std::atan2(hp.ecef.y(), hp.ecef.x());
            const gtsam::Vector3 up_ecef(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon),
                                         std::sin(lat));
            const gtsam::Vector3 up = ecef_T_nav.rotation().unrotate(up_ecef);
            graph.add(AntennaHeightFactor(X(e->second), gtsam::Point3(cfg.lever), target, up,
                                          huberNoise(hp.sigma, cfg.huber)));
        }
    }

    if (!cfg.zupt_tow.empty()) {
        std::set<long> still;
        for (double t : cfg.zupt_tow) still.insert(std::lround(t * 10));
        const auto v_noise = gtsam::noiseModel::Isotropic::Sigma(3, cfg.zupt_sigma_v);
        const auto p_noise = gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector6() << cfg.zupt_sigma_r, cfg.zupt_sigma_r, cfg.zupt_sigma_r,
             cfg.zupt_sigma_p, cfg.zupt_sigma_p, cfg.zupt_sigma_p)
                .finished());
        bool prev = false;
        for (int k = 0; k < n_ep; ++k) {
            const bool now = still.count(std::lround(m.tow[k] * 10)) > 0;
            if (now) {
                graph.add(gtsam::PriorFactor<gtsam::Vector3>(V(k), gtsam::Vector3::Zero(), v_noise));
                if (prev) {
                    graph.add(gtsam::BetweenFactor<gtsam::Pose3>(X(k - 1), X(k), gtsam::Pose3(),
                                                                 p_noise));
                }
            }
            prev = now;
        }
    }

    addAmbiguities(graph, init, m.rows, cfg.sig_amb);
    const AtmoLayout atmo = atmoLayout(m, cfg);
    addAtmoVariables(graph, init, atmo, cfg);
    auto add_dd = [&](const BatchDdRow& r) {
        const int k = r.epoch;
        out.idx_pr.push_back(graph.size());
        addGnss(graph, atmo, r, false,
                gtsam::DoubleDifferencePseudorangeFactorArm(
                    X(k), r.pr[0], r.pr[1], r.pr[2], r.pr[3], pt(r.sat[0]), pt(r.sat[1]),
                    pt(r.sat[2]), pt(r.sat[3]), base, lever, ecef_T_nav,
                    gnss_noise(cfg.sig_pr * r.weight)));
        if (r.arc_ref >= 0) {
            out.idx_cp.push_back(graph.size());
            addGnss(graph, atmo, r, true,
                    gtsam::DoubleDifferenceCarrierPhaseFactorArm(
                        X(k), N(r.arc_ref), N(r.arc_tgt), r.cp[0], r.cp[1], r.cp[2], r.cp[3],
                        pt(r.sat[0]), pt(r.sat[1]), pt(r.sat[2]), pt(r.sat[3]), base,
                        r.lam_ref, lever, ecef_T_nav, gnss_noise(cfg.sig_cp * r.weight)));
        }
    };
    for (const auto& r : m.rows) add_dd(r);
    for (const auto& r : m.pr_rows) add_dd(r);
    if (!m.glo_cp_rows.empty()) {
        addGloAmbiguities(graph, init, m.glo_cp_rows, cfg.sig_amb);
        for (const auto& r : m.glo_cp_rows) {
            const int k = r.epoch, f = r.freq;
            out.idx_pr.push_back(graph.size());
            addGnss(graph, atmo, r, false,
                    DoubleDifferencePseudorangeIfbFactorArm(
                        X(k), gloCodeIfb(f), r.pr[0], r.pr[1], r.pr[2], r.pr[3],
                        pt(r.sat[0]), pt(r.sat[1]), pt(r.sat[2]), pt(r.sat[3]), base, r.dch,
                        lever, ecef_T_nav, gnss_noise(cfg.sig_pr * r.weight)));
            out.idx_glo_cp.push_back(graph.size());
            addGnss(graph, atmo, r, true,
                    DoubleDifferenceCarrierPhaseIfbFactorArm(
                        X(k), gloN(r.arc_ref), gloN(r.arc_tgt), gloIfb(f), r.cp[0], r.cp[1],
                        r.cp[2], r.cp[3], pt(r.sat[0]), pt(r.sat[1]), pt(r.sat[2]),
                        pt(r.sat[3]), base, r.lam_ref, r.lam_tgt, r.dch, lever, ecef_T_nav,
                        gnss_noise(cfg.sig_cp * r.weight)));
        }
    }
    iterSdDoppler(m.dop, n_ep, cfg.dop_sigma0,
                  [&](int k, const BatchDopplerRow& t, const BatchDopplerRow& ref, double sig) {
                      out.idx_dop.push_back(graph.size());
                      graph.add(SingleDifferenceDopplerFactorArm(
                          X(k), V(k), t.hz, ref.hz, t.lam, ref.lam, pt(t.pos), pt(t.vel),
                          pt(ref.pos), pt(ref.vel), pt(ant_ecef[k]), lever, ecef_T_nav,
                          gtsam::Point3(omega[k]), dop_noise(sig)));
                  });
    return out;
}

std::vector<Eigen::Vector3d> antennaEcef(const gtsam::Values& v, const gtsam::Pose3& ecef_T_nav,
                                         int n_ep, const Eigen::Vector3d& lever) {
    std::vector<Eigen::Vector3d> out(n_ep);
    for (int k = 0; k < n_ep; ++k) {
        out[k] = ecef_T_nav.transformFrom(v.at<gtsam::Pose3>(X(k)).transformFrom(pt(lever)));
    }
    return out;
}

std::vector<double> residuals(const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& v,
                              const std::vector<std::size_t>& ids) {
    std::vector<double> out(ids.size(), NAN);
    for (std::size_t j = 0; j < ids.size(); ++j) {
        const auto f = std::dynamic_pointer_cast<gtsam::NoiseModelFactor>(graph.at(ids[j]));
        if (f) out[j] = f->unwhitenedError(v)(0);
    }
    return out;
}

// ── whole-run LM ──

gtsam::Values solve(const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& init,
                    int max_iters, std::string& info, double& dt) {
    const auto t0 = Clock::now();
    gtsam::LevenbergMarquardtParams p;
    p.setMaxIterations(max_iters);
    p.setRelativeErrorTol(1e-5);
    p.setAbsoluteErrorTol(1e-5);
    p.setOrderingType("METIS");
    p.setDiagonalDamping(true);
    gtsam::Values v;
    std::size_t iters = 0;
    try {
        gtsam::LevenbergMarquardtOptimizer opt(graph, init, p);
        v = opt.optimize();
        iters = opt.iterations();
    } catch (const std::exception&) {
        p.setOrderingType("COLAMD");
        gtsam::LevenbergMarquardtOptimizer opt(graph, init, p);
        v = opt.optimize();
        iters = opt.iterations();
    }
    dt = seconds(t0);
    info = "cpu iters=" + std::to_string(iters);
    return v;
}

// ── selected inversion (Takahashi) along the time chain ──

struct EpochGroup {
    std::vector<std::pair<int, int>> pairs;  ///< unique (ref, tgt), sorted
    std::vector<int> arcs;                   ///< unique arcs, sorted
};

std::map<int, EpochGroup> groupEpochs(const std::vector<BatchDdRow>& rows) {
    std::map<int, EpochGroup> out;
    std::map<int, std::set<std::pair<int, int>>> tmp;
    for (const auto& r : rows) tmp[r.epoch].insert({r.arc_ref, r.arc_tgt});
    for (auto& [k, ps] : tmp) {
        EpochGroup g;
        g.pairs.assign(ps.begin(), ps.end());
        std::set<int> a;
        for (const auto& [r, t] : ps) {
            a.insert(r);
            a.insert(t);
        }
        g.arcs.assign(a.begin(), a.end());
        out[k] = std::move(g);
    }
    return out;
}

struct ChainSetup {
    Eigen::SparseMatrix<double> H;          ///< whitened A^T A
    std::map<Key, int> col;                 ///< first column of each key
    std::vector<int> ent, eli;              ///< epoch a column enters / is eliminated
};

ChainSetup tcChainSetup(const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& values,
                        const std::map<int, EpochGroup>& groups, int n_ep,
                        const std::vector<BatchDdRow>& glo_rows, const AtmoLayout& atmo) {
    ChainSetup cs;
    const auto lin = graph.linearize(values);
    const gtsam::KeySet keys = lin->keys();
    const gtsam::Ordering ordering(keys.begin(), keys.end());
    std::size_t nrows = 0, ncols = 0;
    const auto trip = lin->sparseJacobian(ordering, nrows, ncols);
    const auto dims = lin->getKeyDimMap();
    int c = 0;
    for (Key key : ordering) {
        cs.col[key] = c;
        c += static_cast<int>(dims.at(key));
    }
    std::vector<Eigen::Triplet<double>> tr;
    tr.reserve(trip.size());
    for (const auto& [i, j, s] : trip) {
        if (j < c) tr.emplace_back(i, j, s);
    }
    Eigen::SparseMatrix<double> A(static_cast<int>(nrows), c);
    A.setFromTriplets(tr.begin(), tr.end());
    cs.H = (A.transpose() * A).pruned(0.0);

    std::map<int, int> first, last, gfirst, glast;
    for (const auto& [k, g] : groups) {
        for (int a : g.arcs) {
            first.emplace(a, k);
            last[a] = k;
        }
    }
    // GLONASS float arcs: entered / eliminated over their own span.  Upstream
    // keeps them global; the selected inverse is the same either way.
    for (const auto& r : glo_rows) {
        for (int a : {r.arc_ref, r.arc_tgt}) {
            gfirst.emplace(a, r.epoch);
            glast[a] = r.epoch;
        }
    }
    cs.ent.assign(c, 0);
    cs.eli.assign(c, 0);
    for (const auto& [key, c0] : cs.col) {
        const Symbol sym(key);
        const int d = static_cast<int>(dims.at(key));
        const int id = static_cast<int>(sym.index());
        int e0 = 0, e1 = n_ep - 1;
        switch (sym.chr()) {
            case 'n': {
                const auto f = first.find(id);
                const auto l = last.find(id);
                e0 = f == first.end() ? 0 : f->second;
                e1 = l == last.end() ? 0 : l->second;
                break;
            }
            case 'l': {
                const auto f = gfirst.find(id);
                const auto l = glast.find(id);
                e0 = f == gfirst.end() ? 0 : f->second;
                e1 = l == glast.end() ? n_ep - 1 : l->second;
                break;
            }
            case 'x':
            case 'v':
            case 'b':
                e0 = std::max(id - 1, 0);
                e1 = id;
                break;
            case 'z':
            case 'i': {
                // Window w enters with its first epoch and stays until the
                // next window (joined by the random walk) has entered.
                const int w = static_cast<int>(sym.index() % 100000);
                const int nw = static_cast<int>(atmo.win_first.size());
                e0 = atmo.win_first.at(w);
                e1 = w + 1 < nw ? atmo.win_first[w + 1] : n_ep - 1;
                break;
            }
            default:
                break;
        }
        for (int q = 0; q < d; ++q) {
            cs.ent[c0 + q] = e0;
            cs.eli[c0 + q] = e1;
        }
    }
    return cs;
}

std::map<int, Eigen::MatrixXd> selectedInverse(const ChainSetup& cs, int n_ep,
                                               const std::map<int, std::vector<int>>& epoch_cols) {
    const int ncol = static_cast<int>(cs.ent.size());
    struct Entry {
        int r, c;
        double v;
    };
    std::vector<std::vector<Entry>> bucket(n_ep);
    for (int c = 0; c < cs.H.outerSize(); ++c) {
        for (Eigen::SparseMatrix<double>::InnerIterator it(cs.H, c); it; ++it) {
            const int r = static_cast<int>(it.row());
            const int t = std::max(cs.ent[r], cs.ent[c]);
            bucket[t].push_back({r, c, it.value()});
        }
    }
    std::vector<std::vector<int>> enter_at(n_ep);
    for (int c = 0; c < ncol; ++c) enter_at[std::min(std::max(cs.ent[c], 0), n_ep - 1)].push_back(c);

    struct Step {
        std::vector<int> E, R;
        Eigen::LLT<Eigen::MatrixXd> A;
        Eigen::MatrixXd B;  ///< F[R, E]
    };
    std::vector<Step> steps(n_ep);
    std::vector<int> front;
    std::vector<int> pos(ncol, -1);
    Eigen::MatrixXd F(0, 0);
    for (int k = 0; k < n_ep; ++k) {
        const auto& add = enter_at[k];
        if (!add.empty()) {
            const int m0 = static_cast<int>(front.size());
            for (int c : add) {
                pos[c] = static_cast<int>(front.size());
                front.push_back(c);
            }
            Eigen::MatrixXd G = Eigen::MatrixXd::Zero(front.size(), front.size());
            G.topLeftCorner(m0, m0) = F;
            F.swap(G);
        }
        for (const Entry& e : bucket[k]) F(pos[e.r], pos[e.c]) += e.v;
        std::vector<int> ei, ri;
        for (int q = 0; q < static_cast<int>(front.size()); ++q) {
            (cs.eli[front[q]] == k ? ei : ri).push_back(q);
        }
        Step& st = steps[k];
        Eigen::MatrixXd Fee(ei.size(), ei.size()), Fre(ri.size(), ei.size()),
            Frr(ri.size(), ri.size());
        for (std::size_t a = 0; a < ei.size(); ++a) {
            for (std::size_t b = 0; b < ei.size(); ++b) Fee(a, b) = F(ei[a], ei[b]);
        }
        for (std::size_t a = 0; a < ri.size(); ++a) {
            for (std::size_t b = 0; b < ei.size(); ++b) Fre(a, b) = F(ri[a], ei[b]);
            for (std::size_t b = 0; b < ri.size(); ++b) Frr(a, b) = F(ri[a], ri[b]);
        }
        st.A.compute(Fee);
        if (st.A.info() != Eigen::Success) {
            throw std::runtime_error("selected inverse: information block not positive definite");
        }
        for (int q : ei) st.E.push_back(front[q]);
        for (int q : ri) st.R.push_back(front[q]);
        st.B = Fre;
        if (!ri.empty()) F = Frr - Fre * st.A.solve(Fre.transpose());
        else F.resize(0, 0);
        for (int c : st.E) pos[c] = -1;
        front = st.R;
        for (std::size_t q = 0; q < front.size(); ++q) pos[front[q]] = static_cast<int>(q);
    }

    std::map<int, Eigen::MatrixXd> out;
    std::vector<int> sig_cols;
    std::vector<int> spos(ncol, -1);
    Eigen::MatrixXd Sig;
    for (int k = n_ep - 1; k >= 0; --k) {
        Step& st = steps[k];
        const int ne = static_cast<int>(st.E.size()), nr = static_cast<int>(st.R.size());
        const Eigen::MatrixXd Ainv = st.A.solve(Eigen::MatrixXd::Identity(ne, ne));
        Eigen::MatrixXd S(ne + nr, ne + nr);
        if (nr > 0) {
            Eigen::MatrixXd S_RR(nr, nr);
            std::vector<int> id(nr);
            for (int a = 0; a < nr; ++a) id[a] = spos[st.R[a]];
            for (int a = 0; a < nr; ++a) {
                for (int b = 0; b < nr; ++b) S_RR(a, b) = Sig(id[a], id[b]);
            }
            const Eigen::MatrixXd W = st.A.solve(st.B.transpose());  // E x R
            const Eigen::MatrixXd S_ER = -W * S_RR;
            S.topLeftCorner(ne, ne) = Ainv - S_ER * W.transpose();
            S.topRightCorner(ne, nr) = S_ER;
            S.bottomLeftCorner(nr, ne) = S_ER.transpose();
            S.bottomRightCorner(nr, nr) = S_RR;
        } else {
            S = Ainv;
        }
        for (int c : sig_cols) spos[c] = -1;
        sig_cols = st.E;
        sig_cols.insert(sig_cols.end(), st.R.begin(), st.R.end());
        for (std::size_t q = 0; q < sig_cols.size(); ++q) spos[sig_cols[q]] = static_cast<int>(q);
        Sig.swap(S);
        // free memory of the step
        st.B.resize(0, 0);
        const auto it = epoch_cols.find(k);
        if (it != epoch_cols.end()) {
            const auto& cols = it->second;
            Eigen::MatrixXd C(cols.size(), cols.size());
            for (std::size_t a = 0; a < cols.size(); ++a) {
                for (std::size_t b = 0; b < cols.size(); ++b) {
                    C(a, b) = Sig(spos[cols[a]], spos[cols[b]]);
                }
            }
            out[k] = std::move(C);
        }
    }
    return out;
}

std::map<int, Eigen::MatrixXd> arcCovariances(const gtsam::NonlinearFactorGraph& graph,
                                              const gtsam::Values& values,
                                              const std::map<int, EpochGroup>& groups, int n_ep,
                                              const std::vector<BatchDdRow>& glo_rows,
                                              const AtmoLayout& atmo) {
    const ChainSetup cs = tcChainSetup(graph, values, groups, n_ep, glo_rows, atmo);
    std::map<int, std::vector<int>> epoch_cols;
    for (const auto& [k, g] : groups) {
        std::vector<int> cols;
        for (int a : g.arcs) cols.push_back(cs.col.at(N(a)));
        epoch_cols[k] = std::move(cols);
    }
    return selectedInverse(cs, n_ep, epoch_cols);
}

// ── ArcUnion & per-epoch LAMBDA ──

class ArcUnion {
public:
    std::pair<long, long> find(long a) {
        auto it = parent_.find(a);
        if (it == parent_.end()) {
            parent_[a] = a;
            off_[a] = 0;
            return {a, 0};
        }
        if (it->second == a) return {a, 0};
        const auto [root, o] = find(it->second);
        parent_[a] = root;
        off_[a] += o;
        return {root, off_[a]};
    }
    /// Relation N[t] - N[r] = n: 0 new, 1 same, 2 conflict.
    int add(long r, long t, long n) {
        const auto [rr, orr] = find(r);
        const auto [rt, ort] = find(t);
        if (rr == rt) return ort - orr == n ? 1 : 2;
        parent_[rt] = rr;
        off_[rt] = orr + n - ort;
        return 0;
    }
    bool resolved(long r, long t) { return find(r).first == find(t).first; }

private:
    std::unordered_map<long, long> parent_, off_;
};

struct LambdaOut {
    Eigen::VectorXi best;
    double s0 = 0.0, s1 = 0.0;
    int info = -1;
};

LambdaOut solveOne(const Eigen::VectorXd& a, const Eigen::MatrixXd& Q) {
    LambdaOut out;
    try {
        Eigen::MatrixXd afix;
        Eigen::VectorXd s;
        lambda::mlambda(a, Q, 2, afix, s);
        out.best.resize(a.size());
        for (int i = 0; i < a.size(); ++i) out.best(i) = static_cast<int>(std::nearbyint(afix(i, 0)));
        out.s0 = s(0);
        out.s1 = s(1);
        out.info = 0;
    } catch (const std::exception&) {
        out.best = Eigen::VectorXi::Zero(a.size());
        out.info = -1;
    }
    return out;
}

Eigen::MatrixXd subMatrix(const Eigen::MatrixXd& Q, const std::vector<int>& keep) {
    Eigen::MatrixXd S(keep.size(), keep.size());
    for (std::size_t a = 0; a < keep.size(); ++a) {
        for (std::size_t b = 0; b < keep.size(); ++b) S(a, b) = Q(keep[a], keep[b]);
    }
    return S;
}

/// _next_drop: positions within ``keep`` to drop.
std::vector<int> nextDrop(const std::vector<int>& keep, const Eigen::MatrixXd& Q,
                          const std::vector<double>* res, const std::vector<int>* sats,
                          int min_pairs) {
    const int n = static_cast<int>(keep.size());
    std::vector<double> q(n);
    for (int i = 0; i < n; ++i) q[i] = Q(keep[i], keep[i]);
    if (!res) {
        return {static_cast<int>(std::max_element(q.begin(), q.end()) - q.begin())};
    }
    std::vector<double> r(n);
    for (int i = 0; i < n; ++i) r[i] = (*res)[keep[i]];
    // np.lexsort((q, r))[-1]: max by (r, q), last among ties.
    auto lex_last = [&](const std::vector<int>& cand) {
        int best = cand[0];
        for (int c : cand) {
            if (r[c] > r[best] || (r[c] == r[best] && q[c] >= q[best])) best = c;
        }
        return best;
    };
    std::vector<int> all(n);
    std::iota(all.begin(), all.end(), 0);
    if (!sats) return {lex_last(all)};
    std::vector<int> s(n);
    for (int i = 0; i < n; ++i) s[i] = (*sats)[keep[i]];
    std::set<int> uniq(s.begin(), s.end());
    int worst = *uniq.begin();
    std::pair<double, double> wkey{-INFINITY, -INFINITY};
    bool first = true;
    for (int sv : uniq) {
        double mr = -INFINITY, mq = -INFINITY;
        for (int i = 0; i < n; ++i) {
            if (s[i] == sv) {
                mr = std::max(mr, r[i]);
                mq = std::max(mq, q[i]);
            }
        }
        const std::pair<double, double> key{mr, mq};
        if (first || key > wkey) {
            wkey = key;
            worst = sv;
            first = false;
        }
    }
    std::vector<int> mask;
    for (int i = 0; i < n; ++i) {
        if (s[i] == worst) mask.push_back(i);
    }
    if (n - static_cast<int>(mask.size()) >= min_pairs) return mask;
    return {lex_last(mask)};
}

struct PartialOut {
    std::vector<int> keep;
    Eigen::VectorXi best;
    double ratio = 0.0;
    bool ok = false;
};

PartialOut solvePartialOne(const Eigen::VectorXd& a, const Eigen::MatrixXd& Q, int min_pairs,
                           const std::vector<double>* res, const std::vector<int>* sats) {
    std::vector<int> keep(a.size());
    std::iota(keep.begin(), keep.end(), 0);
    while (static_cast<int>(keep.size()) >= min_pairs) {
        Eigen::VectorXd ak(keep.size());
        for (std::size_t i = 0; i < keep.size(); ++i) ak(i) = a(keep[i]);
        const LambdaOut lo = solveOne(ak, subMatrix(Q, keep));
        if (lo.info == 0) {
            const double ratio = lo.s1 / std::max(lo.s0, 1e-12);
            if (ratio >= ffrtRatioThreshold(static_cast<int>(keep.size()))) {
                return {keep, lo.best, ratio, true};
            }
        }
        if (static_cast<int>(keep.size()) == min_pairs) break;
        const auto drop = nextDrop(keep, Q, res, sats, min_pairs);
        std::vector<char> rm(keep.size(), 0);
        for (int d : drop) rm[d] = 1;
        std::vector<int> nk;
        for (std::size_t i = 0; i < keep.size(); ++i) {
            if (!rm[i]) nk.push_back(keep[i]);
        }
        keep.swap(nk);
    }
    return {};
}

struct ResolveOut {
    std::vector<std::array<long, 3>> accepted;
    std::vector<std::pair<int, double>> sources;  ///< (epoch, ratio) per relation
    std::set<int> passed;
    std::map<std::string, double> stats;
};

using PairKey = std::tuple<int, int, int>;

/// Seed relations of one epoch: (arc_ref, arc_tgt, n).
struct SeedGroup {
    int k = 0;
    std::vector<std::array<long, 3>> rel;
};

/// Map BatchSeed (tow, satellites, frequency) to this front end's arcs.
std::vector<SeedGroup> mapSeeds(const BatchMeasurements& meas,
                                const std::vector<BatchSeed>& seeds, long& unmapped) {
    std::map<long, int> ep;
    for (std::size_t k = 0; k < meas.tow.size(); ++k) ep[std::lround(meas.tow[k] * 10)] = int(k);
    std::map<std::array<int, 3>, int> arc;  // (epoch, sat, freq) -> arc
    for (const BatchDdRow& r : meas.rows) {
        arc[{r.epoch, r.sat_ref, r.freq}] = r.arc_ref;
        arc[{r.epoch, r.sat_tgt, r.freq}] = r.arc_tgt;
    }
    std::vector<SeedGroup> out;
    unmapped = 0;
    for (const BatchSeed& s : seeds) {
        const auto e = ep.find(std::lround(s.tow * 10));
        if (e == ep.end()) {
            ++unmapped;
            continue;
        }
        const auto a = arc.find({e->second, s.sat_ref, s.freq});
        const auto b = arc.find({e->second, s.sat_tgt, s.freq});
        if (a == arc.end() || b == arc.end() || a->second == b->second) {
            ++unmapped;
            continue;
        }
        if (out.empty() || out.back().k != e->second) out.push_back({e->second, {}});
        out.back().rel.push_back({a->second, b->second, s.n});
    }
    return out;
}

ResolveOut resolve(const std::map<int, EpochGroup>& groups, const gtsam::Values& values,
                   const std::map<int, Eigen::MatrixXd>& cov, double ratio_min,
                   const std::map<PairKey, double>* pair_res,
                   const std::map<PairKey, int>* pair_sats, int min_pairs = 4,
                   const std::vector<SeedGroup>* seeds = nullptr) {
    ResolveOut out;
    out.stats = {{"problems", 0}, {"new", 0}, {"same", 0}, {"conflict", 0}, {"ratio_pass", 0}};
    struct Prob {
        int k;
        std::vector<std::pair<int, int>> pairs;
        Eigen::VectorXd ahat;
        Eigen::MatrixXd Qa;
    };
    std::vector<Prob> probs;
    for (const auto& [k, g] : groups) {
        if (g.pairs.size() < 4) continue;
        const auto& Q = cov.at(k);
        const int n = static_cast<int>(g.pairs.size());
        std::vector<int> ir(n), it(n);
        for (int i = 0; i < n; ++i) {
            ir[i] = static_cast<int>(std::lower_bound(g.arcs.begin(), g.arcs.end(), g.pairs[i].first) - g.arcs.begin());
            it[i] = static_cast<int>(std::lower_bound(g.arcs.begin(), g.arcs.end(), g.pairs[i].second) - g.arcs.begin());
        }
        Prob p{k, g.pairs, Eigen::VectorXd(n), Eigen::MatrixXd(n, n)};
        for (int i = 0; i < n; ++i) {
            auto sd = [&](int a) {
                return values.exists(N(a)) ? values.at<double>(N(a)) : NAN;
            };
            p.ahat(i) = sd(g.pairs[i].second) - sd(g.pairs[i].first);
            for (int j = 0; j < n; ++j) {
                p.Qa(i, j) = Q(it[i], it[j]) - Q(it[i], ir[j]) - Q(ir[i], it[j]) + Q(ir[i], ir[j]);
            }
        }
        probs.push_back(std::move(p));
    }
    out.stats["problems"] = static_cast<double>(probs.size());
    if (probs.empty()) return out;

    struct Cand {
        double ratio;
        int k;
        std::vector<std::pair<int, int>> pairs;
        Eigen::VectorXi ints;
    };
    std::vector<Cand> cand;
    struct Retry {
        std::size_t i;
        std::vector<double> res;
        std::vector<int> sats;
    };
    std::vector<Retry> retry;
    for (std::size_t i = 0; i < probs.size(); ++i) {
        const Prob& p = probs[i];
        const LambdaOut lo = solveOne(p.ahat, p.Qa);
        const double ratio = lo.info == 0 ? lo.s1 / std::max(lo.s0, 1e-12) : 0.0;
        const int nb = static_cast<int>(p.pairs.size());
        const double thresh = ratio_min > 0 ? ratio_min : ffrtRatioThreshold(nb);
        if (ratio >= thresh) {
            cand.push_back({ratio, p.k, p.pairs, lo.best});
        } else if (nb > min_pairs) {
            Retry r{i, {}, {}};
            if (pair_res) {
                for (const auto& [a, b] : p.pairs) {
                    const auto f = pair_res->find({p.k, a, b});
                    r.res.push_back(f == pair_res->end() ? 0.0 : f->second);
                }
                if (pair_sats) {
                    for (const auto& [a, b] : p.pairs) {
                        const auto f = pair_sats->find({p.k, a, b});
                        r.sats.push_back(f == pair_sats->end() ? -1 : f->second);
                    }
                }
            }
            retry.push_back(std::move(r));
        }
    }
    for (const Retry& r : retry) {
        const Prob& p = probs[r.i];
        const PartialOut po =
            solvePartialOne(p.ahat, p.Qa, min_pairs, pair_res ? &r.res : nullptr,
                            (pair_res && pair_sats) ? &r.sats : nullptr);
        if (po.ok) {
            std::vector<std::pair<int, int>> pairs;
            for (int q : po.keep) pairs.push_back(p.pairs[q]);
            cand.push_back({po.ratio, p.k, pairs, po.best});
        }
    }
    std::stable_sort(cand.begin(), cand.end(),
                     [](const Cand& a, const Cand& b) { return a.ratio > b.ratio; });
    ArcUnion uf;
    if (seeds) {
        for (const SeedGroup& g : *seeds) {
            ArcUnion trial = uf;
            std::vector<int> res;
            for (const auto& [r, t, n] : g.rel) res.push_back(trial.add(r, t, n));
            if (std::count(res.begin(), res.end(), 2) > 0) {
                out.stats["seed_conflict"] += 1;
                continue;
            }
            uf = std::move(trial);
            for (std::size_t i = 0; i < g.rel.size(); ++i) {
                if (res[i] == 0) {
                    out.accepted.push_back(g.rel[i]);
                    out.sources.push_back({g.k, std::numeric_limits<double>::infinity()});
                    out.stats["seed_new"] += 1;
                }
            }
        }
    }
    for (const Cand& c : cand) {
        ArcUnion trial = uf;
        std::vector<int> res;
        for (std::size_t i = 0; i < c.pairs.size(); ++i) {
            res.push_back(trial.add(c.pairs[i].first, c.pairs[i].second, c.ints(i)));
        }
        const long nconf = std::count(res.begin(), res.end(), 2);
        if (nconf > 0) {
            out.stats["conflict"] += static_cast<double>(nconf);
            continue;
        }
        uf = std::move(trial);
        for (std::size_t i = 0; i < c.pairs.size(); ++i) {
            if (res[i] == 0) {
                out.stats["new"] += 1;
                out.accepted.push_back({c.pairs[i].first, c.pairs[i].second, c.ints(i)});
                out.sources.push_back({c.k, c.ratio});
            } else {
                out.stats["same"] += 1;
            }
        }
        out.passed.insert(c.k);
    }
    out.stats["ratio_pass"] = static_cast<double>(cand.size());
    return out;
}

void validateFix(const std::vector<BatchDdRow>& rows,
                 const std::vector<std::array<long, 3>>& accepted,
                 const std::vector<double>& cp_res, int n_ep, const BatchConfig& cfg,
                 std::vector<bool>& fix, std::vector<bool>& rejected) {
    ArcUnion uf;
    for (const auto& [r, t, n] : accepted) uf.add(r, t, n);
    std::vector<int> n_res(n_ep, 0);
    std::vector<double> worst(n_ep, 0.0);
    std::vector<std::set<int>> sats(n_ep);
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& r = rows[i];
        if (!uf.resolved(r.arc_ref, r.arc_tgt)) continue;
        const int k = r.epoch;
        ++n_res[k];
        const double v = std::isfinite(cp_res[i]) ? std::abs(cp_res[i]) : INFINITY;
        worst[k] = std::max(worst[k], v);
        sats[k].insert(r.sat_ref);
        sats[k].insert(r.sat_tgt);
    }
    fix.assign(n_ep, false);
    rejected.assign(n_ep, false);
    for (int k = 0; k < n_ep; ++k) {
        const bool enough = n_res[k] >= cfg.fix_min_pairs &&
                            static_cast<int>(sats[k].size()) >= cfg.fix_min_sats;
        fix[k] = enough && worst[k] <= cfg.fix_res;
        rejected[k] = enough && !fix[k];
    }
}

std::string fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char* f, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}

}  // namespace

BatchResult runBatch(const BatchMeasurements& meas, const ImuSeries& imu,
                     const BatchConfig& cfg,
                     const std::function<void(const std::string&)>& log_fn) {
    auto log = [&](const std::string& s) {
        if (log_fn) log_fn(s);
    };
    const int n_ep = static_cast<int>(meas.tow.size());
    BatchResult out;
    out.tow = meas.tow;
    const auto t_all = Clock::now();
    if (n_ep < 2) throw std::runtime_error("batch needs at least two epochs");

    // --- GNSS-only batch (PR + CP + SD Doppler + WNOA): initial trajectory.
    auto t0 = Clock::now();
    std::string info;
    double dt = 0.0;
    const auto groups = groupEpochs(meas.rows);
    const AtmoLayout atmo = atmoLayout(meas, cfg);
    std::vector<SeedGroup> gnss_seeds;
    {
        auto [g_graph, g_init] = buildGnssGraph(meas, cfg);
        const gtsam::Values g_flt = solve(g_graph, g_init, cfg.max_iters, info, dt);
        const auto cov = arcCovariances(g_graph, g_flt, groups, n_ep, meas.glo_cp_rows, atmo);
        const ResolveOut ar = resolve(groups, g_flt, cov, cfg.ratio, nullptr, nullptr);
        const gtsam::Values g_fix =
            solve(addFix(g_graph, ar.accepted, cfg.sig_fix), g_flt, cfg.max_iters, info, dt);
        out.gnss_fix.resize(n_ep);
        for (int k = 0; k < n_ep; ++k) out.gnss_fix[k] = g_fix.at<gtsam::Point3>(X(k));
        log(fmt("GNSS-only batch: %zu integer relations, %.1fs", ar.accepted.size(), seconds(t0)));
        if (cfg.gnss_seed) {
            // ar.accepted is in candidate order; group consecutive entries by
            // the epoch that resolved them.
            for (std::size_t i = 0; i < ar.accepted.size(); ++i) {
                const int k = ar.sources[i].first;
                if (gnss_seeds.empty() || gnss_seeds.back().k != k) gnss_seeds.push_back({k, {}});
                gnss_seeds.back().rel.push_back(ar.accepted[i]);
            }
        }
    }

    // --- tightly coupled float: Huber initial convergence -> Cauchy polish.
    t0 = Clock::now();
    const auto [R_enu2ecef, ecef_T_nav] = enuFrame(meas.rb);
    gtsam::Values flt;
    {
        TcGraph h = buildTcGraph(meas, imu, out.gnss_fix, cfg, false, R_enu2ecef, ecef_T_nav);
        log(fmt("TC graph: %d keyframes, %zu factors, %zu variables (%.1fs)", n_ep,
                h.graph.size(), h.init.size(), seconds(t0)));
        flt = solve(h.graph, h.init, cfg.max_iters, info, dt);
        log(fmt("TC float (Huber): %.2fs %s", dt, info.c_str()));
    }
    const auto huber_ant = antennaEcef(flt, ecef_T_nav, n_ep, cfg.lever);
    TcGraph c = buildTcGraph(meas, imu, huber_ant, cfg, true, R_enu2ecef, ecef_T_nav);
    flt = solve(c.graph, flt, cfg.max_iters, info, dt);
    log(fmt("TC float (Cauchy): %.2fs %s", dt, info.c_str()));
    out.tc_float = antennaEcef(flt, ecef_T_nav, n_ep, cfg.lever);

    // --- ambiguity resolution on carrier rows.
    t0 = Clock::now();
    auto cov = arcCovariances(c.graph, flt, groups, n_ep, meas.glo_cp_rows, atmo);
    const auto flt_cp_res = residuals(c.graph, flt, c.idx_cp);
    std::map<PairKey, double> pair_res;
    std::map<PairKey, int> pair_sats;
    for (std::size_t i = 0; i < meas.rows.size(); ++i) {
        const auto& r = meas.rows[i];
        const PairKey key{r.epoch, r.arc_ref, r.arc_tgt};
        const double v = std::isfinite(flt_cp_res[i]) ? std::abs(flt_cp_res[i]) : INFINITY;
        const auto it = pair_res.find(key);
        if (it == pair_res.end() || v > it->second) pair_res[key] = v;
        pair_sats[key] = r.sat_tgt;
    }
    long unmapped = 0;
    std::vector<SeedGroup> seeds = mapSeeds(meas, cfg.seeds, unmapped);
    if (!cfg.seeds.empty()) {
        log(fmt("seeds: %zu relations over %zu epochs, %ld unmapped", cfg.seeds.size() - unmapped,
                seeds.size(), unmapped));
    }
    if (cfg.gnss_seed) {
        log(fmt("seeds: %zu GNSS-only epoch groups", gnss_seeds.size()));
        seeds.insert(seeds.end(), gnss_seeds.begin(), gnss_seeds.end());
    }
    const ResolveOut ar = resolve(groups, flt, cov, cfg.ratio, &pair_res, &pair_sats, 4,
                                  seeds.empty() ? nullptr : &seeds);
    if (!seeds.empty()) {
        log(fmt("seeds: %d new relations, %d epochs conflicting",
                static_cast<int>(ar.stats.count("seed_new") ? ar.stats.at("seed_new") : 0),
                static_cast<int>(ar.stats.count("seed_conflict") ? ar.stats.at("seed_conflict") : 0)));
    }
    cov.clear();
    log(fmt("AR: %d/%d epochs pass %s, %zu integer relations, %d conflicts (%.1fs)",
            static_cast<int>(ar.stats.at("ratio_pass")), n_ep,
            cfg.ratio > 0 ? fmt("ratio >= %g", cfg.ratio).c_str() : "FFRT", ar.accepted.size(),
            static_cast<int>(ar.stats.at("conflict")), seconds(t0)));

    // --- tightly coupled fixed solve and per-epoch FIX validation.
    std::vector<std::array<long, 3>> accepted = ar.accepted;
    gtsam::NonlinearFactorGraph fgraph = addFix(c.graph, accepted, cfg.sig_fix);
    gtsam::Values fix = solve(fgraph, flt, cfg.max_iters, info, dt);
    log(fmt("TC fix: %.2fs %s", dt, info.c_str()));
    auto cp_res = residuals(fgraph, fix, c.idx_cp);
    validateFix(meas.rows, accepted, cp_res, n_ep, cfg, out.fix, out.fix_rejected);

    // Not upstream (opt-in): source-epoch screening.  Each relation was
    // fixed by LAMBDA at one epoch; drop it when the fixed DD carrier
    // residual of that very row exceeds screen_cyc cycles, then re-solve.
    if (cfg.screen_cyc > 0.0) {
        std::map<PairKey, std::size_t> row_of;
        for (std::size_t i = 0; i < meas.rows.size(); ++i) {
            const auto& r = meas.rows[i];
            row_of[{r.epoch, r.arc_ref, r.arc_tgt}] = i;
        }
        std::vector<std::pair<int, double>> sources = ar.sources;
        for (int it = 0; it < cfg.screen_iters; ++it) {
            std::vector<std::array<long, 3>> kept;
            std::vector<std::pair<int, double>> kept_src;
            for (std::size_t j = 0; j < accepted.size(); ++j) {
                const auto f = row_of.find({sources[j].first, static_cast<int>(accepted[j][0]),
                                            static_cast<int>(accepted[j][1])});
                bool ok = true;
                if (f != row_of.end()) {
                    const double v = std::abs(cp_res[f->second]);
                    ok = v <= cfg.screen_cyc * meas.rows[f->second].lam_ref;
                }
                if (ok) {
                    kept.push_back(accepted[j]);
                    kept_src.push_back(sources[j]);
                }
            }
            if (kept.size() == accepted.size()) break;
            log(fmt("screen %d: %zu -> %zu integer relations", it + 1, accepted.size(),
                    kept.size()));
            accepted.swap(kept);
            sources.swap(kept_src);
            fgraph = addFix(c.graph, accepted, cfg.sig_fix);
            fix = solve(fgraph, flt, cfg.max_iters, info, dt);
            log(fmt("TC fix: %.2fs %s", dt, info.c_str()));
            cp_res = residuals(fgraph, fix, c.idx_cp);
            validateFix(meas.rows, accepted, cp_res, n_ep, cfg, out.fix, out.fix_rejected);
        }
    }

    out.tc_fix = antennaEcef(fix, ecef_T_nav, n_ep, cfg.lever);
    out.accepted = accepted;
    out.cp_res = cp_res;
    out.ratio_pass.assign(n_ep, false);
    for (int k : ar.passed) out.ratio_pass[k] = true;
    out.mount_rpy_deg = fix.at<gtsam::Rot3>(kMount).rpy() * 180.0 / M_PI;
    out.stats = ar.stats;
    const double nfix = static_cast<double>(std::count(out.fix.begin(), out.fix.end(), true));
    const double nrej =
        static_cast<double>(std::count(out.fix_rejected.begin(), out.fix_rejected.end(), true));
    out.stats["fix_rate"] = nfix / n_ep;
    out.stats["seconds"] = seconds(t_all);
    log(fmt("FIX %.1f%% (rejected by residual %.1f%%), total %.1fs", 100.0 * nfix / n_ep,
            100.0 * nrej / n_ep, out.stats["seconds"]));
    return out;
}

#endif  // GNSSPP_HAS_GTSAM

}  // namespace libgnss::fgo_tc
