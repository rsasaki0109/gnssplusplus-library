#include <libgnss++/fusion/antenna_phase_map.hpp>

#include <libgnss++/fusion/attitude.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <istream>
#include <limits>
#include <numeric>
#include <ostream>
#include <string>
#include <vector>

namespace libgnss {
namespace attitude {

namespace {

constexpr int kMostDegree = 12;
constexpr double kSigmaM = 0.003;     // of the map, per degree up to kSmooth, less above
constexpr double kSmooth = 3.0;
constexpr double kNearRad = 0.05;     // the map moves the attitude by less
constexpr double kFarRad = 0.0175;  // a map changes by some 0.1 mm over a degree
constexpr int kMostPasses = 4;
constexpr std::size_t kMostParts = 32;
constexpr int kFolds = 8;
constexpr double kOutlierM = 0.04;    // a difference this far off says nothing sure about its integer

int coefficients(int degree) { return (degree + 1) * (degree + 1) - 1; }

/// Real spherical harmonics of degree 1 up, each with a mean square of 1 over the sphere.
void basis(int degree, const Eigen::Vector3d& v, double* out) {
    const double z = v.z();
    // P[l][m] without the factor sin^m, which goes with the powers of (x, y).
    double p[kMostDegree + 1][kMostDegree + 1] = {};
    p[0][0] = 1.0;
    for (int m = 1; m <= degree; ++m) {
        p[m][m] = p[m - 1][m - 1] * (2 * m - 1);
    }
    for (int m = 0; m < degree; ++m) {
        p[m + 1][m] = z * (2 * m + 1) * p[m][m];
        for (int l = m + 2; l <= degree; ++l) {
            p[l][m] = (z * (2 * l - 1) * p[l - 1][m] - (l + m - 1) * p[l - 2][m]) / (l - m);
        }
    }
    double c[kMostDegree + 1] = {1.0};
    double s[kMostDegree + 1] = {0.0};
    for (int m = 1; m <= degree; ++m) {
        c[m] = c[m - 1] * v.x() - s[m - 1] * v.y();
        s[m] = c[m - 1] * v.y() + s[m - 1] * v.x();
    }
    for (int l = 1; l <= degree; ++l) {
        double factorials = 1.0;  // (l - m)! / (l + m)!
        *out++ = std::sqrt(2.0 * l + 1.0) * p[l][0];
        for (int m = 1; m <= l; ++m) {
            factorials /= static_cast<double>((l + m) * (l - m + 1));
            const double scale = std::sqrt(2.0 * (2 * l + 1) * factorials) * p[l][m];
            *out++ = scale * c[m];
            *out++ = scale * s[m];
        }
    }
}

}  // namespace

double AntennaPhaseMap::at(int antenna, const Eigen::Vector3d& direction_body) const {
    if (degree < 1 || antenna >= metres.cols()) {
        return 0.0;
    }
    Eigen::VectorXd y(coefficients(degree));
    basis(degree, direction_body, y.data());
    return y.dot(metres.col(antenna));
}

MultiAntennaEpoch withoutAntennaPhase(const MultiAntennaEpoch& epoch, const AntennaPhaseMap& map,
                                      const Eigen::Quaterniond& q) {
    MultiAntennaEpoch out = epoch;
    if (map.degree < 1 || map.metres.cols() != epoch.carrier_m.rows()) {
        return out;
    }
    const Eigen::Matrix3d to_body = q.toRotationMatrix().transpose();
    Eigen::VectorXd y(coefficients(map.degree));
    for (Eigen::Index j = 0; j < epoch.carrier_m.cols(); ++j) {
        basis(map.degree, to_body * epoch.direction.col(j), y.data());
        out.carrier_m.col(j) -= map.metres.transpose() * y;
    }
    return out;
}

MultiAntennaFix solveMultiAntennaAttitude(const MultiAntennaEpoch& epoch, const Eigen::Matrix3Xd& antennas_body,
                                          const AttitudePrior& prior, const MultiAntennaConfig& config,
                                          const AntennaPhaseMap& map) {
    MultiAntennaFix fix = solveMultiAntennaAttitude(epoch, antennas_body, prior, config);
    if (map.degree < 1 || !fix.fixed) {
        return fix;
    }
    if (prior.q || prior.up_body) {
        return solveMultiAntennaAttitude(withoutAntennaPhase(epoch, map, fix.q), antennas_body, prior, config);
    }
    // Near the first answer only: a search over all attitudes again would take as long as the first.
    // Where the map moves the attitude far, it was read at the wrong directions: read it again there.
    MultiAntennaFix again = fix;
    for (int pass = 0; pass < kMostPasses; ++pass) {
        const Eigen::Quaterniond before = again.q;
        AttitudePrior near;
        near.q = before;
        near.covariance = Eigen::Matrix3d::Identity() * kNearRad * kNearRad;
        again = solveMultiAntennaAttitude(withoutAntennaPhase(epoch, map, before), antennas_body, near, config);
        if (!again.fixed) {
            return again;
        }
        // That prior is no knowledge: the best attitude of the carrier phase alone.
        const Eigen::Vector3d step = again.information.ldlt().solve(again.gradient);
        again.q = (again.q * smallAngleQuaternion(step)).normalized();
        again.gradient.setZero();
        again.margin = std::min(fix.margin, again.margin);
        if (before.angularDistance(again.q) < kFarRad) {
            break;
        }
    }
    return again;
}

AntennaCoverage::AntennaCoverage(std::size_t antennas)
    : seen_(antennas, std::vector<bool>(static_cast<std::size_t>(std::accumulate(kCells.begin(), kCells.end(), 0)))) {}

int AntennaCoverage::cell(const Eigen::Vector3d& direction_body) {
    const Eigen::Vector3d u = direction_body.normalized();
    if (!(u.z() >= 0.0)) {
        return -1;
    }
    const double elevation_deg = std::asin(std::min(u.z(), 1.0)) * 180.0 / M_PI;
    const std::size_t ring = std::min(static_cast<std::size_t>(elevation_deg / kRingDeg), kCells.size() - 1);
    const double turn = std::atan2(u.y(), u.x()) / (2.0 * M_PI);  // from the front to the left
    const int along = static_cast<int>((turn < 0.0 ? turn + 1.0 : turn) * kCells[ring]);
    return std::accumulate(kCells.begin(), kCells.begin() + static_cast<std::ptrdiff_t>(ring), 0) +
           std::min(along, kCells[ring] - 1);
}

void AntennaCoverage::add(const MultiAntennaEpoch& epoch, const Eigen::Quaterniond& q) {
    if (epoch.carrier_m.rows() != static_cast<Eigen::Index>(seen_.size())) {
        return;
    }
    for (Eigen::Index j = 0; j < epoch.carrier_m.cols(); ++j) {
        const int at = cell(q.conjugate() * epoch.direction.col(j));
        for (std::size_t a = 0; at >= 0 && a < seen_.size(); ++a) {
            if (std::isfinite(epoch.carrier_m(static_cast<Eigen::Index>(a), j))) {
                seen_[a][static_cast<std::size_t>(at)] = true;
            }
        }
    }
}

AntennaPhaseCalibrator::AntennaPhaseCalibrator(const Eigen::Matrix3Xd& antennas_body, int degree)
    : antennas_body_(antennas_body), degree_(std::min(std::max(degree, 1), kMostDegree)) {
}

void AntennaPhaseCalibrator::add(const MultiAntennaEpoch& epoch, const Eigen::Quaterniond& q, double sigma_rad) {
    const Eigen::Index n = epoch.carrier_m.rows();
    const Eigen::Index m = epoch.carrier_m.cols();
    if (n != antennas_body_.cols() || m < 2) {
        return;
    }
    const auto has = [&](Eigen::Index i, Eigen::Index j) { return !std::isnan(epoch.carrier_m(i, j)); };
    Eigen::Index reference = 0;
    Eigen::Index most = 0;
    for (Eigen::Index i = 0; i < n; ++i) {
        const Eigen::Index count = m - epoch.carrier_m.row(i).array().isNaN().count();
        if (count > most) {
            most = count;
            reference = i;
        }
    }
    const Eigen::Matrix3d rotation = q.toRotationMatrix();
    // Carrier less the prediction, with the integers of the differences taken out.
    struct Row {
        Eigen::Index antenna, satellite;
        double value;
    };
    std::vector<Row> rows;
    std::vector<int> partners(static_cast<std::size_t>(m), 0);
    for (Eigen::Index i = 0; i < n; ++i) {
        if (i == reference) {
            continue;
        }
        Eigen::Index high = -1;
        for (Eigen::Index j = 0; j < m; ++j) {
            if (has(i, j) && has(reference, j) && (high < 0 || epoch.direction(2, j) > epoch.direction(2, high))) {
                high = j;
            }
        }
        const Eigen::Vector3d b = rotation * (antennas_body_.col(i) - antennas_body_.col(reference));
        const auto single = [&](Eigen::Index j) {
            return epoch.carrier_m(i, j) - epoch.carrier_m(reference, j) + epoch.direction.col(j).dot(b);
        };
        for (Eigen::Index j = 0; j < m; ++j) {
            if (!has(i, j) || !has(reference, j)) {
                continue;
            }
            const double x = single(j) - single(high);
            const double value = x - epoch.wavelength_m * std::round(x / epoch.wavelength_m);
            if (std::abs(value) < kOutlierM) {
                rows.push_back({i, j, value});
                ++partners[static_cast<std::size_t>(j)];
            }
        }
    }
    for (Eigen::Index j = 0; j < m; ++j) {
        if (partners[static_cast<std::size_t>(j)] > 0) {
            rows.push_back({reference, j, 0.0});
        }
    }
    if (rows.empty()) {
        return;
    }
    // Unknowns of the epoch alone: attitude, a clock per antenna, a common part per satellite.
    const Eigen::Index count = static_cast<Eigen::Index>(rows.size());
    const Eigen::Index terms = coefficients(degree_);
    Eigen::MatrixXd nuisance = Eigen::MatrixXd::Zero(count, 3 + n + m);
    Eigen::MatrixXd map = Eigen::MatrixXd::Zero(count, terms * n);
    Eigen::VectorXd value(count);
    Eigen::VectorXd y(terms);
    for (Eigen::Index k = 0; k < count; ++k) {
        const Row& row = rows[static_cast<std::size_t>(k)];
        const double w = 1.0 / epoch.sigma_m(row.antenna, row.satellite);
        const Eigen::Vector3d u = rotation.transpose() * epoch.direction.col(row.satellite);
        basis(degree_, u, y.data());
        map.block(k, terms * row.antenna, 1, terms) = w * y.transpose();
        // carrier = -u' (B + d x B) + ...
        nuisance.block<1, 3>(k, 0) = -w * antennas_body_.col(row.antenna).cross(u).transpose();
        nuisance(k, 3 + row.antenna) = w;
        nuisance(k, 3 + n + row.satellite) = w;
        value(k) = w * row.value;
    }
    Eigen::MatrixXd own = nuisance.transpose() * nuisance;
    own.topLeftCorner<3, 3>().diagonal().array() += 1.0 / (sigma_rad * sigma_rad);
    own.diagonal().array() += 1e-6;  // clocks and common parts share a constant
    const Eigen::LDLT<Eigen::MatrixXd> solver(own);
    const Eigen::MatrixXd cross = nuisance.transpose() * map;
    const Eigen::VectorXd own_right = nuisance.transpose() * value;
    if (parts_.empty() || in_last_ == epochs_in_part_) {
        if (parts_.size() == kMostParts) {  // twice as long from now on
            for (std::size_t k = 0; k < kMostParts / 2; ++k) {
                parts_[k] = {parts_[2 * k].normal + parts_[2 * k + 1].normal, parts_[2 * k].right + parts_[2 * k + 1].right};
            }
            parts_.resize(kMostParts / 2);
            epochs_in_part_ *= 2;
        }
        const Eigen::Index size = terms * n;
        parts_.push_back({Eigen::MatrixXd::Zero(size, size), Eigen::VectorXd::Zero(size)});
        in_last_ = 0;
    }
    ++in_last_;
    Part& part = parts_.back();
    part.normal.noalias() += map.transpose() * map;
    part.normal.noalias() -= cross.transpose() * solver.solve(cross);
    part.right.noalias() += map.transpose() * value - cross.transpose() * solver.solve(own_right);
    ++epochs_;
}

/// `inflation`: epochs that count as one, because errors last over many.
Eigen::VectorXd AntennaPhaseCalibrator::solve(const Part& sum, int degree, double inflation) const {
    const Eigen::Index n = antennas_body_.cols();
    const Eigen::Index all = coefficients(degree_);
    const Eigen::Index terms = coefficients(degree);
    Eigen::MatrixXd normal(terms * n, terms * n);
    Eigen::VectorXd right(terms * n);
    for (Eigen::Index a = 0; a < n; ++a) {
        right.segment(terms * a, terms) = sum.right.segment(all * a, terms) / inflation;
        for (Eigen::Index b = 0; b < n; ++b) {
            normal.block(terms * a, terms * b, terms, terms) = sum.normal.block(all * a, all * b, terms, terms) / inflation;
        }
        Eigen::Index k = terms * a;
        for (int l = 1; l <= degree; ++l) {
            const double sigma = kSigmaM * std::min(1.0, kSmooth / l);
            for (int order = 0; order < 2 * l + 1; ++order, ++k) {
                normal(k, k) += (2 * l + 1) / (sigma * sigma);
            }
        }
    }
    const Eigen::VectorXd x = normal.ldlt().solve(right);
    Eigen::VectorXd out = Eigen::VectorXd::Zero(all * n);
    for (Eigen::Index a = 0; a < n; ++a) {
        out.segment(all * a, terms) = x.segment(terms * a, terms);
    }
    return out;
}

AntennaPhaseMap AntennaPhaseCalibrator::solve() const {
    AntennaPhaseMap out;
    if (epochs_ < kFewestEpochs) {
        return out;
    }
    Part all{Eigen::MatrixXd::Zero(parts_[0].normal.rows(), parts_[0].normal.cols()), Eigen::VectorXd::Zero(parts_[0].right.size())};
    std::vector<Part> folds(kFolds, all);
    for (std::size_t k = 0; k < parts_.size(); ++k) {
        Part& fold = folds[k * kFolds / parts_.size()];
        fold.normal += parts_[k].normal;
        fold.right += parts_[k].right;
        all.normal += parts_[k].normal;
        all.right += parts_[k].right;
    }
    double best = 0.0;  // of no map
    double trusted = 1.0;
    for (const double inflation : {1.0, 10.0, 100.0, 1000.0}) {
        for (int degree = 1; degree <= degree_; ++degree) {
            double cost = 0.0;
            for (const Part& fold : folds) {
                const Eigen::VectorXd x = solve({all.normal - fold.normal, all.right - fold.right}, degree, inflation);
                cost += x.dot(fold.normal * x) - 2.0 * x.dot(fold.right);
            }
            if (cost < best) {
                best = cost;
                out.degree = degree;
                trusted = inflation;
            }
        }
    }
    if (out.degree > 0) {
        const Eigen::VectorXd x = solve(all, out.degree, trusted);
        out.metres = Eigen::Map<const Eigen::MatrixXd>(x.data(), coefficients(degree_), antennas_body_.cols())
                         .topRows(coefficients(out.degree));
    }
    return out;
}

void writeAntennaPhaseMap(std::ostream& out, const AntennaPhaseMap& map) {
    out << "# antenna phase map: degree, antennas; then metres, one spherical harmonic per line\n"
        << map.degree << "," << map.metres.cols() << "\n" << std::fixed << std::setprecision(7);
    for (Eigen::Index k = 0; k < map.metres.rows(); ++k) {
        for (Eigen::Index i = 0; i < map.metres.cols(); ++i) {
            out << (i ? "," : "") << map.metres(k, i);
        }
        out << "\n";
    }
}

bool readAntennaPhaseMap(std::istream& in, AntennaPhaseMap* map) {
    std::string line;
    if (!std::getline(in, line) || line.rfind("# antenna phase map", 0) != 0) {
        return false;
    }
    int degree = 0;
    int antennas = 0;
    char comma = 0;
    if (!(in >> degree >> comma >> antennas) || comma != ',' || degree < 1 || degree > kMostDegree || antennas < 2 ||
        antennas > 64) {
        return false;
    }
    map->degree = degree;
    map->metres.resize(coefficients(degree), antennas);
    for (Eigen::Index k = 0; k < map->metres.rows(); ++k) {
        for (Eigen::Index i = 0; i < antennas; ++i) {
            if ((i > 0 && !(in >> comma && comma == ',')) || !(in >> map->metres(k, i)) ||
                !std::isfinite(map->metres(k, i))) {
                return false;
            }
        }
    }
    return true;
}

}  // namespace attitude
}  // namespace libgnss
