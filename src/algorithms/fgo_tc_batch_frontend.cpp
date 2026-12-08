// Batch front end: a C++ port of gnss_fgo.batch_preparation.prepare from
// inuex35/tightly-coupled-gnss-imu-fgo (BSD-3-Clause, see
// THIRD_PARTY_NOTICES.md).  It reuses the cssrlib front end of the sequential
// port (fgo_tc_frontend.cpp) and emits the same row arrays, in the same
// order, as the upstream NumPy arrays.

#include <libgnss++/algorithms/fgo_tc.hpp>

#include <cmath>
#include <algorithm>
#include <limits>
#include <set>

namespace libgnss::fgo_tc {

namespace {

constexpr double kGloPrEfact = 1.5;
constexpr double kDopSlipThresCyc = 1.0;
constexpr double kDopSlipMaxDt = 1.0;

Eigen::Vector3d upVector(const Eigen::Vector3d& r) {
    constexpr double re = 6378137.0;
    constexpr double fe = 1.0 / 298.257223563;
    const double e2 = fe * (2.0 - fe);
    const double r2 = r.x() * r.x() + r.y() * r.y();
    double z = r.z(), zk = 0.0;
    while (std::abs(z - zk) >= 1e-4) {
        zk = z;
        const double sinp = z / std::sqrt(r2 + z * z);
        const double v = re / std::sqrt(1.0 - e2 * sinp * sinp);
        z = r.z() + v * e2 * sinp;
    }
    const double lat = std::atan(z / std::sqrt(r2));
    const double lon = std::atan2(r.y(), r.x());
    return {std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
}

double ddSnrWeight(const std::array<double, 4>& snrs) {
    double s = 0.0;
    for (double v : snrs) s += 2.0 * snrVarScale(v);
    return std::sqrt(s);
}

bool inSystems(int sys) {
    return sys == GPS || sys == GAL || sys == QZS || sys == BDS || sys == GLO;
}

}  // namespace

BatchMeasurements prepareBatch(RinexObsReader& rover, RinexObsReader& base,
                               const NavigationData& nav, const SignalSelection& rov_sig,
                               const SignalSelection& base_sig,
                               std::map<int, int> glo_ch, const Eigen::Vector3d& base_ecef,
                               const Eigen::Vector3d& pos0, long max_epochs, double elmin_deg,
                               double gf_jump, double maxage) {
    BatchMeasurements out;
    out.rb = base_ecef;
    out.pos0 = pos0;
    const double elmin = elmin_deg * M_PI / 180.0;
    const Eigen::Vector3d up = upVector(pos0);

    QcConfig qc_cfg;
    qc_cfg.elmin = elmin;
    ReceiverQc rover_qc, base_qc;

    std::map<SatFreq, int> arc_of, last_used;
    std::map<std::tuple<int, int, int>, std::pair<int, double>> last_gf;
    std::map<SatFreq, std::tuple<double, double, double>> last_dop;
    std::optional<double> last_tb;
    int n_arc = 0;

    SyncObsHold sync(rover, base, maxage, 0.2);
    ObsEpoch obs;
    const ObsEpoch* obsb = nullptr;
    for (long ne = 0; sync.next(obs, obsb); ++ne) {
        if (max_epochs > 0 && ne >= max_epochs) break;
        const int k = static_cast<int>(out.tow.size());
        out.tow.push_back(obs.time.tow);

        std::optional<DdMeasurements> dd;
        if (obsb != nullptr && !obs.sats.empty() && !obsb->sats.empty()) {
            dd = prepareDoubleDifferences(obs, *obsb, nav, pos0, base_ecef, rov_sig, base_sig,
                                          qc_cfg, rover_qc, base_qc, glo_ch);
        }
        SatStates rs_own;
        const SatStates* rs = nullptr;
        if (dd) {
            rs = &dd->rover;
        } else if (!obs.sats.empty()) {
            rs_own = satPositions(obs, nav, glo_ch);
            rs = &rs_own;
        } else {
            continue;
        }

        // _doppler_rows: first frequency with a Doppler, per satellite.
        for (std::size_t i = 0; i < obs.sats.size(); ++i) {
            const SatObs& so = obs.sats[i];
            const int s = so.sat;
            if (!inSystems(satSys(s)) || (rs->pos[i].array() == 0.0).all()) continue;
            const Eigen::Vector3d los = rs->pos[i] - pos0;
            const double el = std::asin(los.dot(up) / los.norm());
            if (el < elmin) continue;
            const auto lams = slotWavelengths(rov_sig, s, glo_ch);
            for (int f = 0; f < kNumFreq; ++f) {
                if (so.D[f] == 0.0) continue;
                const double lam = f < static_cast<int>(lams.size()) ? lams[f] : 0.0;
                if (lam <= 0.0) continue;
                BatchDopplerRow d;
                d.epoch = k;
                d.sat = s;
                d.hz = so.D[f];
                d.lam = lam;
                d.el = el;
                d.pos = rs->pos[i];
                d.vel = rs->vel[i];
                d.snr = so.S[f];
                out.dop.push_back(d);
                break;
            }
        }
        if (!dd) continue;

        const double tb = obsb->time.tow;
        const bool fresh_base = !last_tb || tb != *last_tb;
        last_tb = tb;

        std::set<int> slip_gf;
        std::set<SatFreq> slip_dop;
        const double tow_k = obs.time.tow;
        for (std::size_t kk = 0; kk < dd->sat.size(); ++kk) {
            const int s = dd->sat[kk];
            if (!inSystems(satSys(s))) continue;
            const SatObs& so = obs.sats[dd->iu[kk]];
            const auto lams = slotWavelengths(rov_sig, s, glo_ch);
            // detect_gf_slip (epoch-indexed variant)
            const int n_f = std::min<int>(kNumFreq, lams.size());
            bool slipped = false;
            for (int fa = 0; fa < n_f; ++fa) {
                if (so.L[fa] == 0.0 || lams[fa] <= 0.0) continue;
                for (int fb = fa + 1; fb < n_f; ++fb) {
                    if (so.L[fb] == 0.0 || lams[fb] <= 0.0) continue;
                    const double gf = so.L[fa] * lams[fa] - so.L[fb] * lams[fb];
                    const auto key = std::make_tuple(s, fa, fb);
                    const auto it = last_gf.find(key);
                    if (it != last_gf.end() && it->second.first == k - 1 &&
                        std::abs(gf - it->second.second) > gf_jump) {
                        slipped = true;
                    }
                    last_gf[key] = {k, gf};
                }
            }
            if (slipped) slip_gf.insert(s);
            // detect_dop_slip
            for (int f = 0; f < kNumFreq; ++f) {
                if (so.L[f] == 0.0 || so.D[f] == 0.0) continue;
                const SatFreq key{s, f};
                const auto it = last_dop.find(key);
                if (it != last_dop.end()) {
                    const auto [pL, pD, ptow] = it->second;
                    const double dt = tow_k - ptow;
                    if (dt > 0.0 && dt <= kDopSlipMaxDt &&
                        std::abs((so.L[f] - pL) + 0.5 * (so.D[f] + pD) * dt) > kDopSlipThresCyc) {
                        slip_dop.insert(key);
                    }
                }
                last_dop[key] = {so.L[f], so.D[f], tow_k};
            }
        }

        auto arc = [&](int s, int f, int iu, int ir) {
            const SatFreq key{s, f};
            const auto lu = last_used.find(key);
            const bool slip = lu == last_used.end() || lu->second != k - 1 ||
                              (obs.sats[iu].lli[f] & 1) ||
                              (fresh_base && (obsb->sats[ir].lli[f] & 1)) ||
                              slip_gf.count(s) || slip_dop.count(key);
            const auto it = arc_of.find(key);
            if (it == arc_of.end() || slip) {
                arc_of[key] = n_arc++;
            }
            return arc_of[key];
        };

        // by_sys in order of first appearance (dd.sat is ascending).
        std::vector<std::pair<int, std::vector<int>>> by_sys;
        for (std::size_t kk = 0; kk < dd->sat.size(); ++kk) {
            const int sys = satSys(dd->sat[kk]);
            if (!inSystems(sys) || dd->el[kk] < elmin) continue;
            auto it = std::find_if(by_sys.begin(), by_sys.end(),
                                   [sys](const auto& e) { return e.first == sys; });
            if (it == by_sys.end()) {
                by_sys.push_back({sys, {}});
                it = by_sys.end() - 1;
            }
            it->second.push_back(static_cast<int>(kk));
        }
        std::vector<SatFreq> used_now;
        for (const auto& [sys, ks] : by_sys) {
            for (int f = 0; f < kNumFreq; ++f) {
                std::vector<int> ok;
                for (int kk : ks) {
                    const SatObs& u = obs.sats[dd->iu[kk]];
                    const SatObs& b = obsb->sats[dd->ir[kk]];
                    if (u.P[f] == 0.0 || b.P[f] == 0.0) continue;
                    if (sys != GLO && (u.L[f] == 0.0 || b.L[f] == 0.0)) continue;
                    ok.push_back(kk);
                }
                if (ok.size() < 2) continue;
                std::vector<int> pool;
                for (int kk : ok) {
                    if (!(sys == BDS && isBdsGeo(dd->sat[kk]))) pool.push_back(kk);
                }
                if (pool.empty()) pool = ok;
                auto ref_var = [&](int kk) {
                    const double sin_el = std::max(std::sin(dd->el[kk]), 0.1);
                    const double s_r = obs.sats[dd->iu[kk]].S[f];
                    const double s_b = obsb->sats[dd->ir[kk]].S[f];
                    const double s_eff =
                        (s_r > 0 && s_b > 0) ? std::min(s_r, s_b) : std::max(s_r, s_b);
                    return ddSnrWeight({s_eff, 0.0, 0.0, 0.0}) / (sin_el * sin_el);
                };
                int ridx = pool[0];
                double best = ref_var(ridx);
                for (std::size_t q = 1; q < pool.size(); ++q) {
                    const double v = ref_var(pool[q]);
                    if (v < best) {
                        best = v;
                        ridx = pool[q];
                    }
                }
                const int sr = dd->sat[ridx], iur = dd->iu[ridx], irr = dd->ir[ridx];
                const auto lams_r = slotWavelengths(rov_sig, sr, glo_ch);
                const double lam_r = f < static_cast<int>(lams_r.size()) ? lams_r[f] : 0.0;
                const SatObs& ur = obs.sats[iur];
                const SatObs& br = obsb->sats[irr];
                const bool has_cp_r = ur.L[f] != 0.0 && br.L[f] != 0.0 && lam_r > 0.0;
                const int a_ref = has_cp_r ? arc(sr, f, iur, irr) : -1;
                if (has_cp_r) used_now.push_back({sr, f});
                for (int kk : ok) {
                    if (kk == ridx) continue;
                    const int st = dd->sat[kk], iut = dd->iu[kk], irt = dd->ir[kk];
                    const SatObs& ut = obs.sats[iut];
                    const SatObs& bt = obsb->sats[irt];
                    double w = ddSnrWeight({ur.S[f], br.S[f], ut.S[f], bt.S[f]});
                    if (sys == GLO) w *= kGloPrEfact;
                    double lam_t = lam_r;
                    if (sys == GLO) {
                        const auto lt = slotWavelengths(rov_sig, st, glo_ch);
                        lam_t = f < static_cast<int>(lt.size()) ? lt[f] : 0.0;
                    }
                    const bool has_cp_t = ut.L[f] != 0.0 && bt.L[f] != 0.0 && lam_t > 0.0;
                    BatchDdRow r;
                    r.epoch = k;
                    r.freq = f;
                    r.weight = w;
                    r.pr = {ur.P[f], br.P[f], ut.P[f], bt.P[f]};
                    r.sat = {dd->rover.pos[iur], dd->rover.pos[iut], dd->base.pos[irr],
                             dd->base.pos[irt]};
                    r.sat_ref = sr;
                    r.sat_tgt = st;
                    if (sys == GLO && has_cp_r && has_cp_t) {
                        r.arc_ref = a_ref;
                        r.arc_tgt = arc(st, f, iut, irt);
                        used_now.push_back({st, f});
                        const auto chr = glo_ch.find(sr), cht = glo_ch.find(st);
                        r.dch = static_cast<double>((chr == glo_ch.end() ? 0 : chr->second) -
                                                    (cht == glo_ch.end() ? 0 : cht->second));
                        r.lam_ref = lam_r;
                        r.lam_tgt = lam_t;
                        r.cp = {ur.L[f] * lam_r, br.L[f] * lam_r, ut.L[f] * lam_t,
                                bt.L[f] * lam_t};
                        out.glo_cp_rows.push_back(r);
                    } else if (sys != GLO && lam_r > 0.0 && has_cp_r && has_cp_t) {
                        r.arc_ref = a_ref;
                        r.arc_tgt = arc(st, f, iut, irt);
                        used_now.push_back({st, f});
                        r.lam_ref = r.lam_tgt = lam_r;
                        r.cp = {ur.L[f] * lam_r, br.L[f] * lam_r, ut.L[f] * lam_r,
                                bt.L[f] * lam_r};
                        out.rows.push_back(r);
                    } else {
                        r.lam_ref = r.lam_tgt = 0.0;
                        out.pr_rows.push_back(r);
                    }
                }
            }
        }
        for (const auto& key : used_now) last_used[key] = k;
    }
    out.n_arc = n_arc;
    return out;
}

}  // namespace libgnss::fgo_tc
