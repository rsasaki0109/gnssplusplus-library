// LAMBDA (cssrlib.core.mlambda) and the ambiguity resolver of the sequential
// IMU/GNSS tightly-coupled pipeline (gnss_fgo.ar.AmbiguityResolver), ported
// line for line so the C++ pipeline fixes the same epochs.

#include <libgnss++/algorithms/fgo_tc.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>

namespace libgnss::fgo_tc {

namespace {

constexpr int kLoopMax = 10000;

int signedStep(double v) {
    if (v > 0.0) return 1;
    if (v < 0.0) return -1;
    return 0;
}

// np.rint: round half to even.
double rint(double v) { return std::nearbyint(v); }

// np.linalg.solve(A, B) raising on an exactly singular A, as LAPACK does.
bool solve(const Eigen::MatrixXd& A, const Eigen::MatrixXd& B, Eigen::MatrixXd& X) {
    Eigen::PartialPivLU<Eigen::MatrixXd> lu(A);
    const Eigen::MatrixXd& LU = lu.matrixLU();
    for (Eigen::Index i = 0; i < LU.rows(); ++i) {
        if (LU(i, i) == 0.0) return false;
    }
    X = lu.solve(B);
    return X.allFinite();
}

Eigen::MatrixXd roundedInverseTranspose(const Eigen::MatrixXd& Z) {
    Eigen::MatrixXd inv;
    if (!solve(Z.transpose(), Eigen::MatrixXd::Identity(Z.rows(), Z.cols()), inv)) {
        throw LambdaError("singular Z");
    }
    return inv.unaryExpr([](double v) { return rint(v); });
}

}  // namespace

namespace lambda {

void ldlDecompose(const Eigen::MatrixXd& Q, Eigen::MatrixXd& L, Eigen::VectorXd& d) {
    const int n = static_cast<int>(Q.rows());
    L = Eigen::MatrixXd::Zero(n, n);
    d = Eigen::VectorXd::Zero(n);
    Eigen::MatrixXd A = Q;
    for (int i = n - 1; i >= 0; --i) {
        d(i) = A(i, i);
        if (d(i) <= 0.0) continue;
        const double s = std::sqrt(d(i));
        for (int c = 0; c <= i; ++c) L(i, c) = A(i, c) / s;
        for (int j = 0; j < i; ++j) {
            for (int c = 0; c <= j; ++c) A(j, c) -= L(i, c) * L(i, j);
        }
        const double lii = L(i, i);
        for (int c = 0; c <= i; ++c) L(i, c) /= lii;
    }
    for (int i = 0; i < n; ++i) {
        if (d(i) < 1e-10 || std::isnan(d(i))) {
            throw LambdaError("Qah should be positive definite.");
        }
    }
}

void reduction(Eigen::MatrixXd& L, Eigen::VectorXd& d, Eigen::MatrixXd& Z) {
    const int n = static_cast<int>(d.size());
    Z = Eigen::MatrixXd::Identity(n, n);
    int j = n - 2, k = n - 2, loops = 0;
    while (j >= 0 && loops < kLoopMax) {
        ++loops;
        if (j <= k) {
            for (int i = j + 1; i < n; ++i) {
                const double mu = rint(L(i, j));
                if (mu != 0.0) {
                    for (int r = i; r < n; ++r) L(r, j) -= mu * L(r, i);
                    Z.col(j) -= mu * Z.col(i);
                }
            }
        }
        const double delta = d(j) + L(j + 1, j) * L(j + 1, j) * d(j + 1);
        if (delta + 1e-6 < d(j + 1)) {
            const double eta = d(j) / delta;
            const double lam = d(j + 1) * L(j + 1, j) / delta;
            d(j) = eta * d(j + 1);
            d(j + 1) = delta;
            const double lj1j = L(j + 1, j);
            for (int col = 0; col < j; ++col) {
                const double a = L(j, col), b = L(j + 1, col);
                L(j, col) = -lj1j * a + b;
                L(j + 1, col) = eta * a + lam * b;
            }
            L(j + 1, j) = lam;
            for (int row = j + 2; row < n; ++row) std::swap(L(row, j), L(row, j + 1));
            for (int row = 0; row < n; ++row) std::swap(Z(row, j), Z(row, j + 1));
            k = j;
            j = n - 2;
        } else {
            --j;
        }
    }
}

double successRateBootstrap(const Eigen::VectorXd& d) {
    double prod = 1.0;
    for (Eigen::Index i = 0; i < d.size(); ++i) {
        const double val = 0.5 / std::sqrt(d(i));
        const double cdf = 0.5 * (1.0 + std::erf(val / std::sqrt(2.0)));
        prod *= 2.0 * cdf - 1.0;
    }
    return prod;
}

void estimIls(const Eigen::MatrixXd& L, const Eigen::VectorXd& d,
              const Eigen::VectorXd& ahat, int ncands, Eigen::MatrixXd& afixed_out,
              Eigen::VectorXd& sqnorm_out) {
    const int n = static_cast<int>(d.size());
    double chi2 = 1e18;
    int loop_count = 0;
    bool aborted = false;
    const int k0 = (ncands == 1 && n > 1) ? 1 : 0;

    Eigen::MatrixXd afixed = Eigen::MatrixXd::Zero(n, ncands);
    Eigen::VectorXd sqnorm = Eigen::VectorXd::Constant(ncands, 1e18);
    std::vector<double> acond(n, 0.0), left(n, 0.0), dist(n, 0.0);
    std::vector<int> zcond(n, 0), step(n, 0), path(n, n - 1);
    Eigen::MatrixXd S = Eigen::MatrixXd::Zero(n, n);

    acond[n - 1] = ahat(n - 1);
    zcond[n - 1] = static_cast<int>(rint(acond[n - 1]));
    left[n - 1] = acond[n - 1] - zcond[n - 1];
    step[n - 1] = signedStep(left[n - 1]);
    if (step[n - 1] == 0) step[n - 1] = 1;

    int count = -1;
    int imax = ncands - 1;
    bool end_search = false;
    int k = n - 1;

    while (!end_search) {
        double newdist = dist[k] + left[k] * left[k] / d(k);
        while (newdist < chi2) {
            if (++loop_count > kLoopMax) {
                aborted = true;
                end_search = true;
                break;
            }
            if (k != 0) {
                --k;
                dist[k] = newdist;
                for (int j = path[k]; j > k; --j) S(j - 1, k) = S(j, k) - left[j] * L(j, k);
                acond[k] = ahat(k) + S(k, k);
                zcond[k] = static_cast<int>(rint(acond[k]));
                left[k] = acond[k] - zcond[k];
                step[k] = signedStep(left[k]);
                if (step[k] == 0) step[k] = 1;
            } else {
                if (count < ncands - 2) {
                    ++count;
                    for (int r = 0; r < n; ++r) afixed(r, count) = zcond[r];
                    sqnorm(count) = newdist;
                } else {
                    for (int r = 0; r < n; ++r) afixed(r, imax) = zcond[r];
                    sqnorm(imax) = newdist;
                    sqnorm.maxCoeff(&imax);
                    chi2 = sqnorm(imax);
                }
                k = k0;
                zcond[k] += step[k];
                left[k] = acond[k] - zcond[k];
                step[k] = -step[k] - signedStep(step[k]);
            }
            newdist = dist[k] + left[k] * left[k] / d(k);
        }
        if (aborted) break;
        const int ilevel = k;
        while (newdist >= chi2) {
            if (++loop_count > kLoopMax) {
                aborted = true;
                end_search = true;
                break;
            }
            if (k == n - 1) {
                end_search = true;
                break;
            }
            ++k;
            zcond[k] += step[k];
            left[k] = acond[k] - zcond[k];
            step[k] = -step[k] - signedStep(step[k]);
            newdist = dist[k] + left[k] * left[k] / d(k);
        }
        if (aborted) break;
        for (int j = ilevel; j < k; ++j) path[j] = k;
        for (int j = ilevel - 1; j >= 0; --j) {
            if (path[j] < k) {
                path[j] = k;
            } else {
                break;
            }
        }
    }

    std::vector<int> order(ncands);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(),
                     [&sqnorm](int a, int b) { return sqnorm(a) < sqnorm(b); });
    afixed_out.resize(n, ncands);
    sqnorm_out.resize(ncands);
    for (int i = 0; i < ncands; ++i) {
        sqnorm_out(i) = sqnorm(order[i]);
        afixed_out.col(i) = afixed.col(order[i]);
    }
}

int mlambda(const Eigen::VectorXd& ahat, const Eigen::MatrixXd& Q, int ncands,
            Eigen::MatrixXd& afixed, Eigen::VectorXd& sqnorm) {
    Eigen::MatrixXd L, Z;
    Eigen::VectorXd d;
    ldlDecompose(Q, L, d);
    reduction(L, d, Z);
    const Eigen::MatrixXd iZt = roundedInverseTranspose(Z);
    const Eigen::VectorXd zhat = Z.transpose() * ahat;
    Eigen::MatrixXd zfix;
    estimIls(L, d, zhat, ncands, zfix, sqnorm);
    afixed = iZt * zfix;
    return static_cast<int>(zhat.size());
}

}  // namespace lambda

double ffrtRatioThreshold(int nb, double p0, double thresar_min, double thresar_max) {
    static const double kCoeffs[3][5] = {
        {-1.94058448e-01, -7.79023476e+00, 1.24231120e+02, -4.03126050e+02, 3.50413202e+02},
        {6.42237302e-01, -8.39813962e+00, 2.92107285e+01, -2.37577308e+01, -1.14307128e+00},
        {-2.22600390e-02, 3.23169103e-01, -1.39837429e+00, 2.19282996e+00, -5.34583971e-02},
    };
    double coeff[3];
    for (int r = 0; r < 3; ++r) {
        double v = 0.0;
        for (int c = 0; c < 5; ++c) v = v * p0 + kCoeffs[r][c];
        coeff[r] = v;
    }
    const double x = 1.0 / (std::min(nb, 50) + 1);
    const double th = (coeff[0] * x + coeff[1]) * x + coeff[2];
    return std::clamp(th, thresar_min, thresar_max);
}

double snrVarScale(double snr) {
    if (snr <= 0.0 || !std::isfinite(snr)) return 1.0;
    const double delta = std::max(45.0 - std::max(snr, 20.0), 0.0);
    return std::pow(10.0, delta / 10.0);
}

AmbiguityResolver::AmbiguityResolver(double thresar, double el_mask, double thresar_min,
                                     double thresar_max)
    : thresar_(thresar), el_mask_(el_mask), thresar_min_(thresar_min),
      thresar_max_(thresar_max) {}

double AmbiguityResolver::ratioThreshold(int nb) const {
    if (thresar_min_ == thresar_max_) return thresar_;
    return ffrtRatioThreshold(nb, thresar_, thresar_min_, thresar_max_);
}

std::vector<std::pair<SatFreq, SatFreq>> AmbiguityResolver::doubleDifference(
    const std::vector<SatFreq>& keys, const std::map<int, double>& elevations,
    const std::map<int, double>& snr) const {
    std::map<std::pair<int, int>, std::vector<SatFreq>> groups;
    for (const auto& key : keys) {
        const auto el = elevations.find(key.first);
        const double e = el == elevations.end() ? -INFINITY : el->second;
        if (e < el_mask_) continue;
        groups[{satSys(key.first), key.second}].push_back(key);
    }
    std::vector<std::pair<SatFreq, SatFreq>> pairs;
    for (auto& [group, members] : groups) {
        std::sort(members.begin(), members.end());
        if (members.size() < 2) continue;
        auto proxy = [&](const SatFreq& k) {
            const auto el = elevations.find(k.first);
            const double sin_el = std::max(std::sin(el == elevations.end() ? 0.0 : el->second), 0.1);
            const auto s = snr.find(k.first);
            return snrVarScale(s == snr.end() ? 0.0 : s->second) / (sin_el * sin_el);
        };
        SatFreq ref = members.front();
        double best = proxy(ref);
        for (const auto& m : members) {
            const double v = proxy(m);
            if (v < best) {
                best = v;
                ref = m;
            }
        }
        for (const auto& m : members) {
            if (m != ref) pairs.emplace_back(ref, m);
        }
    }
    return pairs;
}

ResolverResult AmbiguityResolver::resolve(const std::map<SatFreq, double>& float_values,
                                          const Eigen::MatrixXd& covariance,
                                          const std::vector<SatFreq>& keys,
                                          const std::map<int, double>& elevations,
                                          bool allow_partial,
                                          const std::map<int, double>& residuals,
                                          const std::map<int, double>& snr) const {
    ResolverResult result;
    result.pairs = doubleDifference(keys, elevations, snr);
    const auto& pairs = result.pairs;
    std::set<int> full_sats;
    for (const auto& [ref, tgt] : pairs) {
        full_sats.insert(ref.first);
        full_sats.insert(tgt.first);
    }
    if (static_cast<int>(pairs.size()) < min_fix ||
        static_cast<int>(full_sats.size()) < min_sats) {
        return result;
    }
    std::map<SatFreq, int> index;
    for (std::size_t i = 0; i < keys.size(); ++i) index[keys[i]] = static_cast<int>(i);
    const int m = static_cast<int>(pairs.size());
    Eigen::MatrixXd D = Eigen::MatrixXd::Zero(m, static_cast<int>(keys.size()));
    for (int row = 0; row < m; ++row) {
        D(row, index[pairs[row].first]) = 1.0;
        D(row, index[pairs[row].second]) = -1.0;
    }
    Eigen::VectorXd x(static_cast<int>(keys.size()));
    for (std::size_t i = 0; i < keys.size(); ++i) x(i) = float_values.at(keys[i]);
    const Eigen::VectorXd y = D * x;
    const Eigen::MatrixXd Q = D * covariance * D.transpose();

    Eigen::MatrixXd candidates;
    Eigen::VectorXd sq;
    const int nfix = lambda::mlambda(y, Q, 2, candidates, sq);
    double s0 = sq.size() > 0 ? sq(0) : 0.0;
    const double s1 = sq.size() > 1 ? sq(1) : 0.0;
    if (s0 <= 1e-12 * std::max(s1, 1.0)) s0 = 0.0;
    const double thres = ratioThreshold(m);
    result.s0 = s0;
    result.s1 = s1;
    result.thres_used = thres;
    if (nfix <= 0) return result;
    auto restore = [&](const Eigen::VectorXd& b) {
        std::map<SatFreq, double> fixed;
        for (int row = 0; row < m; ++row) {
            const auto& [ref, tgt] = pairs[row];
            fixed.emplace(ref, float_values.at(ref));
            fixed[tgt] = fixed[ref] - b(row);
        }
        return fixed;
    };
    if (s0 > 0.0 && s1 / s0 < thres) {
        std::optional<Partial> par;
        if (allow_partial) {
            if (!residuals.empty()) par = partialByResidual(y, Q, pairs, residuals);
            if (!par) par = partial(y, Q, pairs);
        }
        if (!par) return result;
        result.s0 = par->s0;
        result.s1 = par->s1;
        result.thres_used = par->thres;
        result.dropped = par->dropped;
        result.nb = par->nb;
        result.dd_fixed = par->dd_fixed;
        result.fixed = restore(par->dd_fixed);
        return result;
    }
    result.nb = m;
    result.dd_fixed = candidates.col(0);
    result.fixed = restore(candidates.col(0));
    return result;
}

std::optional<AmbiguityResolver::Partial> AmbiguityResolver::partialByResidual(
    const Eigen::VectorXd& y, const Eigen::MatrixXd& Q,
    const std::vector<std::pair<SatFreq, SatFreq>>& pairs,
    const std::map<int, double>& residuals) const {
    std::set<int> tgt_set;
    for (const auto& p : pairs) tgt_set.insert(p.second.first);
    std::vector<int> tgt_sats(tgt_set.begin(), tgt_set.end());
    auto res = [&residuals](int s) {
        const auto it = residuals.find(s);
        return it == residuals.end() ? 0.0 : it->second;
    };
    if (std::none_of(tgt_sats.begin(), tgt_sats.end(), [&](int s) { return res(s) > 0.0; })) {
        return std::nullopt;
    }
    const int m = static_cast<int>(pairs.size());
    auto qmax = [&](int s) {
        double v = -INFINITY;
        for (int i = 0; i < m; ++i) {
            if (pairs[i].second.first == s) v = std::max(v, Q(i, i));
        }
        return v;
    };
    std::vector<int> order = tgt_sats;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        const auto ka = std::make_pair(res(a), qmax(a));
        const auto kb = std::make_pair(res(b), qmax(b));
        return ka > kb;
    });
    std::set<int> dropped;
    for (int sat : order) {
        dropped.insert(sat);
        std::vector<int> keep;
        std::set<int> sats;
        for (int i = 0; i < m; ++i) {
            if (dropped.count(pairs[i].second.first)) continue;
            keep.push_back(i);
            sats.insert(pairs[i].first.first);
            sats.insert(pairs[i].second.first);
        }
        if (static_cast<int>(keep.size()) < min_fix ||
            static_cast<int>(sats.size()) < min_sats) {
            return std::nullopt;
        }
        const int nk = static_cast<int>(keep.size());
        Eigen::VectorXd y_sub(nk);
        Eigen::MatrixXd Q_sub(nk, nk);
        for (int a = 0; a < nk; ++a) {
            y_sub(a) = y(keep[a]);
            for (int b = 0; b < nk; ++b) Q_sub(a, b) = Q(keep[a], keep[b]);
        }
        Eigen::MatrixXd Ls, Zs;
        Eigen::VectorXd ds;
        lambda::ldlDecompose(Q_sub, Ls, ds);
        lambda::reduction(Ls, ds, Zs);
        if (lambda::successRateBootstrap(ds) < par_p0) continue;
        Eigen::MatrixXd cand;
        Eigen::VectorXd sq;
        const int nfix = lambda::mlambda(y_sub, Q_sub, 2, cand, sq);
        if (nfix <= 0 || sq.size() < 2) continue;
        const double s0 = sq(0) <= 1e-12 * std::max(sq(1), 1.0) ? 0.0 : sq(0);
        const double s1 = sq(1);
        const double thres = ratioThreshold(nk);
        if (s0 == 0.0 || s1 / s0 >= thres) {
            Eigen::VectorXd dd = y;
            for (int a = 0; a < nk; ++a) dd(keep[a]) = cand(a, 0);
            std::vector<int> drop;
            const std::set<int> keep_set(keep.begin(), keep.end());
            for (int i = 0; i < m; ++i) {
                if (!keep_set.count(i)) drop.push_back(i);
            }
            if (!drop.empty()) {
                Eigen::MatrixXd Qdk(drop.size(), nk);
                for (std::size_t a = 0; a < drop.size(); ++a) {
                    for (int b = 0; b < nk; ++b) Qdk(a, b) = Q(drop[a], keep[b]);
                }
                Eigen::MatrixXd gainT;
                if (solve(Q_sub.transpose(), Qdk.transpose(), gainT)) {
                    const Eigen::VectorXd corr = gainT.transpose() * (y_sub - cand.col(0));
                    for (std::size_t a = 0; a < drop.size(); ++a) dd(drop[a]) = y(drop[a]) - corr(a);
                }
            }
            return Partial{dd, nk, s0, s1, thres, static_cast<int>(drop.size())};
        }
    }
    return std::nullopt;
}

std::optional<AmbiguityResolver::Partial> AmbiguityResolver::partial(
    const Eigen::VectorXd& y, const Eigen::MatrixXd& Q,
    const std::vector<std::pair<SatFreq, SatFreq>>& pairs) const {
    const int n = static_cast<int>(y.size());
    if (n <= min_fix) return std::nullopt;
    Eigen::MatrixXd L, Z;
    Eigen::VectorXd d;
    lambda::ldlDecompose(Q, L, d);
    lambda::reduction(L, d, Z);
    const Eigen::MatrixXd iZt = roundedInverseTranspose(Z);
    const Eigen::VectorXd z = Z.transpose() * y;
    const Eigen::MatrixXd Qz = L.transpose() * d.asDiagonal() * L;

    const int kmax = n - min_fix;
    int k = 1;
    while (k < kmax && lambda::successRateBootstrap(d.tail(n - k)) < par_p0) ++k;
    if (lambda::successRateBootstrap(d.tail(n - k)) < par_p0) return std::nullopt;
    for (int trial = 0; trial < par_trials; ++trial) {
        if (k > kmax) return std::nullopt;
        std::set<int> fixed_sats;
        for (int row = 0; row < n; ++row) {
            bool int_row = true;
            for (int c = 0; c < k; ++c) {
                if (iZt(row, c) != 0.0) {
                    int_row = false;
                    break;
                }
            }
            if (int_row) {
                fixed_sats.insert(pairs[row].first.first);
                fixed_sats.insert(pairs[row].second.first);
            }
        }
        if (static_cast<int>(fixed_sats.size()) < min_sats) return std::nullopt;
        const int nb = n - k;
        Eigen::MatrixXd zpar;
        Eigen::VectorXd sq;
        lambda::estimIls(L.bottomRightCorner(nb, nb), d.tail(nb), z.tail(nb), 2, zpar, sq);
        const double s0 = sq(0), s1 = sq(1);
        const double thres = ratioThreshold(nb);
        if (s0 > 0.0 && s1 / s0 >= thres) {
            Eigen::MatrixXd QPt;
            if (!solve(Qz.bottomRightCorner(nb, nb).transpose(),
                       Qz.topRightCorner(k, nb).transpose(), QPt)) {
                throw LambdaError("singular Qz");
            }
            const Eigen::VectorXd zc = z.head(k) - QPt.transpose() * (z.tail(nb) - zpar.col(0));
            Eigen::VectorXd zall(n);
            zall << zc, zpar.col(0);
            return Partial{iZt * zall, nb, s0, s1, thres, k};
        }
        k += std::max(1, (kmax - k) / 4);
    }
    return std::nullopt;
}

}  // namespace libgnss::fgo_tc
