#include <libgnss++/fusion/multi_antenna_attitude.hpp>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/fusion/attitude.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>

namespace libgnss {
namespace attitude {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr std::size_t kKept = 40;   // grid attitudes refined
constexpr double kBlindAxisSigmaRad = 10.0 * kDeg;
constexpr double kGridShiftM = 0.045;  // largest move of an antenna from one grid attitude to the next

/// Differences against one antenna, and per antenna against one satellite.
struct Differences {
    int reference = 0;
    struct Row {
        int antenna = 0;
        std::vector<int> satellite;  // the first is the reference
        std::vector<double> cycles;  // antenna less reference antenna
        std::vector<double> weight;
    };
    std::vector<Row> rows;
};

/// False when the antennas with measurements lie on a line, e.g. because only
/// two are left: the turn about it is unknown, whatever the integers.
bool seesEveryAxis(const Eigen::Matrix3d& information) {
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(information, Eigen::EigenvaluesOnly);
    return solver.eigenvalues()(0) > 1.0 / (kBlindAxisSigmaRad * kBlindAxisSigmaRad);
}

bool has(const MultiAntennaEpoch& e, int i, int j) { return !std::isnan(e.carrier_m(i, j)); }

Differences difference(const MultiAntennaEpoch& e, const std::vector<bool>& dropped) {
    Differences d;
    const int n = static_cast<int>(e.carrier_m.rows());
    const int m = static_cast<int>(e.carrier_m.cols());
    int most = -1;
    for (int i = 0; i < n; ++i) {
        int count = 0;
        for (int j = 0; j < m; ++j) {
            count += !dropped[static_cast<std::size_t>(j)] && has(e, i, j) ? 1 : 0;
        }
        if (count > most) {
            most = count;
            d.reference = i;
        }
    }
    for (int i = 0; i < n; ++i) {
        if (i == d.reference) {
            continue;
        }
        Differences::Row row;
        row.antenna = i;
        for (int j = 0; j < m; ++j) {
            if (!dropped[static_cast<std::size_t>(j)] && has(e, i, j) && has(e, d.reference, j)) {
                row.satellite.push_back(j);
            }
        }
        if (row.satellite.size() < 2) {
            continue;
        }
        std::sort(row.satellite.begin(), row.satellite.end(),
                  [&e](int a, int b) { return e.direction(2, a) > e.direction(2, b); });
        for (int j : row.satellite) {
            row.cycles.push_back((e.carrier_m(i, j) - e.carrier_m(d.reference, j)) / e.wavelength_m);
            row.weight.push_back(std::pow(e.wavelength_m, 2) /
                                 (std::pow(e.sigma_m(i, j), 2) + std::pow(e.sigma_m(d.reference, j), 2)));
        }
        d.rows.push_back(std::move(row));
    }
    return d;
}

/// Cost of an attitude with the integers rounded to it, clocks free. Correlation
/// through the reference antenna is left out: this only ranks grid points.
double quickCost(const MultiAntennaEpoch& e, const Differences& d, const Eigen::Matrix3Xd& world,
                 std::uint64_t* integers) {
    double cost = 0.0;
    std::uint64_t hash = 14695981039346656037ULL;
    for (const auto& row : d.rows) {
        const Eigen::Vector3d b = (world.col(row.antenna) - world.col(d.reference)) / e.wavelength_m;
        double first = 0.0;
        double sw = 0.0;
        double sx = 0.0;
        double sxx = 0.0;
        for (std::size_t k = 0; k < row.satellite.size(); ++k) {
            const double x = row.cycles[k] + e.direction.col(row.satellite[k]).dot(b);
            if (k == 0) {
                first = x;
            }
            const double integer = std::round(x - first);
            const double r = x - first - integer;
            hash = (hash ^ static_cast<std::uint64_t>(static_cast<std::int64_t>(integer) + 1024)) * 1099511628211ULL;
            sw += row.weight[k];
            sx += row.weight[k] * r;
            sxx += row.weight[k] * r * r;
        }
        cost += sxx - sx * sx / sw;
    }
    *integers = hash;
    return cost;
}

/// The best grid attitudes with different integers: the neighbours of the
/// best one must not crowd out its rivals.
class Shortlist {
public:
    struct Entry {
        double cost;
        std::uint64_t integers;
        Eigen::Quaterniond q;
    };

    explicit Shortlist(std::size_t size) : size_(size) { entries_.reserve(size + 1); }

    void add(double cost, std::uint64_t integers, const Eigen::Quaterniond& q) {
        if (entries_.size() == size_ && cost >= entries_.back().cost) {
            return;
        }
        const auto same = std::find_if(entries_.begin(), entries_.end(),
                                       [&](const Entry& e) { return e.integers == integers; });
        if (same != entries_.end()) {
            if (cost >= same->cost) {
                return;
            }
            entries_.erase(same);
        }
        const auto at = std::upper_bound(entries_.begin(), entries_.end(), cost,
                                         [](double c, const Entry& e) { return c < e.cost; });
        entries_.insert(at, {cost, integers, q});
        if (entries_.size() > size_) {
            entries_.pop_back();
        }
    }

    const std::vector<Entry>& entries() const { return entries_; }

private:
    std::size_t size_;
    std::vector<Entry> entries_;
};

struct Candidate {
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    double cost = std::numeric_limits<double>::infinity();  // with the prior
    double chi2 = 0.0;                                      // carrier phase alone, at its own best
    int dof = 0;
    std::vector<int> integers;
    Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
    Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
    std::vector<double> satellite_cost;
};

double priorCost(const AttitudePrior& prior, const Eigen::Matrix3d& prior_information,
                 const Eigen::Quaterniond& q, Eigen::Matrix3d* h, Eigen::Vector3d* b) {
    h->setZero();
    b->setZero();
    if (prior.q) {
        const Eigen::Vector3d r = quaternionToRotationVector(prior.q->conjugate() * q);
        *h = prior_information;
        *b = -prior_information * r;
        return r.dot(prior_information * r);
    }
    if (prior.up_body) {
        const double w = 1.0 / (prior.up_sigma_rad * prior.up_sigma_rad);
        const Eigen::Vector3d up = q.conjugate() * Eigen::Vector3d::UnitZ();
        const Eigen::Vector3d r = up - *prior.up_body;
        const Eigen::Matrix3d j = skew(up);
        *h = w * j.transpose() * j;
        *b = -w * j.transpose() * r;
        return w * r.squaredNorm();
    }
    return 0.0;
}

/// Integers and attitude from a start attitude: round, solve, repeat.
Candidate refine(const MultiAntennaEpoch& e, const Differences& d, const Eigen::Matrix3Xd& body,
                 const AttitudePrior& prior, const Eigen::Matrix3d& prior_information,
                 Eigen::Quaterniond q) {
    const int n = static_cast<int>(body.cols());
    const int m = static_cast<int>(e.carrier_m.cols());
    Candidate c;
    std::vector<int> previous;
    for (int iteration = 0; iteration < 12; ++iteration) {
        const Eigen::Matrix3d rotation = q.toRotationMatrix();
        const Eigen::Matrix3Xd world = rotation * body;
        // Residuals with the integers of this attitude; NaN: not used.
        Eigen::MatrixXd residual =
            Eigen::MatrixXd::Constant(n, m, std::numeric_limits<double>::quiet_NaN());
        std::vector<int> integers;
        std::vector<bool> used(static_cast<std::size_t>(m), false);
        for (const auto& row : d.rows) {
            const Eigen::Vector3d b = (world.col(row.antenna) - world.col(d.reference)) / e.wavelength_m;
            const double first = row.cycles[0] + e.direction.col(row.satellite[0]).dot(b);
            for (std::size_t k = 0; k < row.satellite.size(); ++k) {
                const int j = row.satellite[k];
                const double x = row.cycles[k] + e.direction.col(j).dot(b) - first;
                const double integer = std::round(x);
                integers.push_back(static_cast<int>(integer));
                // Metres, relative to the reference antenna, whose own residual is zero.
                residual(row.antenna, j) = (x - integer) * e.wavelength_m;
                residual(d.reference, j) = 0.0;
                used[static_cast<std::size_t>(j)] = true;
            }
        }
        // Unknowns: rotation (3) and a clock per antenna; the satellite's
        // common part is eliminated satellite by satellite.
        const int size = 3 + n;
        Eigen::MatrixXd normal = Eigen::MatrixXd::Zero(size, size);
        Eigen::VectorXd right = Eigen::VectorXd::Zero(size);
        double sum = 0.0;
        int measurements = 0;
        int satellites = 0;
        for (int j = 0; j < m; ++j) {
            if (!used[static_cast<std::size_t>(j)]) {
                continue;
            }
            ++satellites;
            double sw = 0.0;
            double sy = 0.0;
            Eigen::VectorXd sa = Eigen::VectorXd::Zero(size);
            for (int i = 0; i < n; ++i) {
                if (std::isnan(residual(i, j))) {
                    continue;
                }
                const double w = 1.0 / (e.sigma_m(i, j) * e.sigma_m(i, j));
                // residual(q exp(d)) = residual + u' R (d x B) = residual - (u' R [B]x) d.
                Eigen::VectorXd a = Eigen::VectorXd::Zero(size);
                a.head<3>() = (e.direction.col(j).transpose() * rotation * skew(body.col(i))).transpose();
                a(3 + i) = 1.0;
                const double y = residual(i, j);
                normal.selfadjointView<Eigen::Lower>().rankUpdate(a, w);
                right += w * y * a;
                sum += w * y * y;
                sw += w;
                sy += w * y;
                sa += w * a;
                ++measurements;
            }
            normal.selfadjointView<Eigen::Lower>().rankUpdate(sa, -1.0 / sw);
            right -= sa * sy / sw;
            sum -= sy * sy / sw;
        }
        normal = normal.selfadjointView<Eigen::Lower>();
        // Eliminate the clocks (the reference antenna's is not observable).
        int clocks = 0;
        for (int i = 0; i < n; ++i) {
            const int k = 3 + i;
            const double pivot = normal(k, k);
            if (i == d.reference || pivot < 1e-6) {
                continue;
            }
            ++clocks;
            const Eigen::VectorXd column = normal.col(k);
            const double value = right(k);
            normal -= column * column.transpose() / pivot;
            right -= column * value / pivot;
            sum -= value * value / pivot;
        }
        c.information = normal.topLeftCorner<3, 3>();
        c.gradient = right.head<3>();
        const double with_prior = std::max(sum, 0.0);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(c.information);
        const double largest = eigen.eigenvalues()(2);
        int rank = 0;
        for (int k = 0; k < 3; ++k) {
            rank += eigen.eigenvalues()(k) > 1e-4 * largest ? 1 : 0;
        }
        c.dof = measurements - satellites - clocks - rank;
        // A prior holds the attitude off the best of the carrier phase; the
        // quality of the fit is judged without that.
        for (int k = 0; k < 3; ++k) {
            if (eigen.eigenvalues()(k) > 1e-4 * largest) {
                sum -= std::pow(eigen.eigenvectors().col(k).dot(c.gradient), 2) / eigen.eigenvalues()(k);
            }
        }
        c.chi2 = std::max(sum, 0.0);
        c.q = q;
        c.integers = integers;

        Eigen::Matrix3d prior_h;
        Eigen::Vector3d prior_b;
        c.cost = with_prior + priorCost(prior, prior_information, q, &prior_h, &prior_b);
        const Eigen::Matrix3d h = c.information + prior_h + 1e-3 * Eigen::Matrix3d::Identity();
        const Eigen::Vector3d step = h.ldlt().solve(c.gradient + prior_b);
        if (step.norm() < 1e-6 && integers == previous) {
            c.satellite_cost.assign(static_cast<std::size_t>(m), 0.0);
            for (int j = 0; j < m; ++j) {
                for (int i = 0; i < n; ++i) {
                    if (!std::isnan(residual(i, j))) {
                        c.satellite_cost[static_cast<std::size_t>(j)] +=
                            std::pow(residual(i, j) / e.sigma_m(i, j), 2);
                    }
                }
            }
            break;
        }
        previous = std::move(integers);
        q = (q * smallAngleQuaternion(step.norm() > 0.2 ? Eigen::Vector3d(step * (0.2 / step.norm())) : step))
                .normalized();
    }
    return c;
}

double shapeSize(const Eigen::Matrix3Xd& body) {
    double size = 0.0;
    for (Eigen::Index a = 0; a < body.cols(); ++a) {
        for (Eigen::Index b = 0; b < a; ++b) {
            size = std::max(size, (body.col(a) - body.col(b)).norm());
        }
    }
    return size;
}

template <class Visit>
void visitGrid(const AttitudePrior& prior, double step, double max_tilt, Visit&& visit) {
    if (prior.q) {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(prior.covariance);
        int count[3];
        double width[3];
        for (int k = 0; k < 3; ++k) {
            const double reach = std::min(4.0 * std::sqrt(std::max(eigen.eigenvalues()(k), 0.0)), kPi);
            count[k] = static_cast<int>(std::ceil(reach / step - 0.5));
            count[k] = std::max(count[k], 0);
            width[k] = count[k] > 0 ? reach / count[k] : 0.0;
        }
        for (int c = -count[2]; c <= count[2]; ++c) {
            const Eigen::Quaterniond qc = *prior.q * smallAngleQuaternion(eigen.eigenvectors().col(2) * (c * width[2]));
            for (int b = -count[1]; b <= count[1]; ++b) {
                const Eigen::Quaterniond qb = qc * smallAngleQuaternion(eigen.eigenvectors().col(1) * (b * width[1]));
                for (int a = -count[0]; a <= count[0]; ++a) {
                    visit(qb * smallAngleQuaternion(eigen.eigenvectors().col(0) * (a * width[0])));
                }
            }
        }
        return;
    }
    // Every heading, about each tilt of the cap.
    const Eigen::Vector3d up = prior.up_body ? prior.up_body->normalized() : Eigen::Vector3d::UnitZ();
    const Eigen::Quaterniond level = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitZ());
    const double cap = prior.up_body ? std::min(4.0 * prior.up_sigma_rad, kPi) : max_tilt;
    const int rings = static_cast<int>(std::ceil(std::max(cap / step - 0.5, 0.0)));
    const int headings = static_cast<int>(std::ceil(2.0 * kPi / step));
    for (int r = 0; r <= rings; ++r) {
        const double tilt = rings > 0 ? cap * r / rings : 0.0;
        const int around = r == 0 ? 1 : static_cast<int>(std::ceil(2.0 * kPi * std::sin(tilt) / step));
        for (int a = 0; a < around; ++a) {
            const double azimuth = 2.0 * kPi * a / around;
            const Eigen::Quaterniond tilted =
                smallAngleQuaternion(tilt * Eigen::Vector3d(std::cos(azimuth), std::sin(azimuth), 0.0)) * level;
            for (int h = 0; h < headings; ++h) {
                visit(smallAngleQuaternion(Eigen::Vector3d(0.0, 0.0, 2.0 * kPi * h / headings)) * tilted);
            }
        }
    }
}

}  // namespace

bool approximatePosition(const ObservationData& observations, const NavigationData& nav,
                         Vector3d* position_ecef) {
    const double c = constants::SPEED_OF_LIGHT;
    std::map<SatelliteId, std::pair<Vector3d, double>> ranges;
    for (const auto& obs : observations.observations) {
        const Ephemeris* eph = obs.valid && obs.has_pseudorange && obs.pseudorange > 1e6
                                   ? nav.getEphemeris(obs.satellite, observations.time)
                                   : nullptr;
        if (eph == nullptr || obs.satellite.system != GNSSSystem::GPS) {
            continue;
        }
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        const GNSSTime sent = observations.time - obs.pseudorange / c;
        if (eph->calculateSatelliteState(sent, pos, vel, clk, drift) &&
            eph->calculateSatelliteState(sent - clk, pos, vel, clk, drift)) {
            ranges[obs.satellite] = {pos, obs.pseudorange + c * clk};
        }
    }
    if (ranges.size() < 4) {
        return false;
    }
    Eigen::Vector4d x = Eigen::Vector4d::Zero();
    for (int iteration = 0; iteration < 12; ++iteration) {
        Eigen::Matrix4d normal = Eigen::Matrix4d::Zero();
        Eigen::Vector4d right = Eigen::Vector4d::Zero();
        for (const auto& [sat, value] : ranges) {
            const double a = constants::OMEGA_E * (value.first - x.head<3>()).norm() / c;
            const Vector3d pos(std::cos(a) * value.first.x() + std::sin(a) * value.first.y(),
                               -std::sin(a) * value.first.x() + std::cos(a) * value.first.y(), value.first.z());
            const Vector3d away = x.head<3>() - pos;
            Eigen::Vector4d row;
            row << away.normalized(), 1.0;
            normal += row * row.transpose();
            right += row * (value.second - away.norm() - x(3));
        }
        const Eigen::FullPivLU<Eigen::Matrix4d> solver(normal);
        if (!solver.isInvertible()) {
            return false;
        }
        const Eigen::Vector4d step = solver.solve(right);
        x += step;
        if (step.norm() < 1e-3) {
            const double radius = x.head<3>().norm();
            if (radius < 6.3e6 || radius > 6.5e6) {
                return false;
            }
            *position_ecef = x.head<3>();
            return true;
        }
    }
    return false;
}

MultiAntennaEpoch prepareMultiAntennaEpoch(const std::vector<ObservationData>& antennas,
                                           const NavigationData& nav, const Vector3d& position_ecef,
                                           const MultiAntennaConfig& config) {
    const double c = constants::SPEED_OF_LIGHT;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    MultiAntennaEpoch out;
    out.wavelength_m = c / constants::GPS_L1_FREQ;
    if (antennas.empty()) {
        return out;
    }
    out.time = antennas.front().time;
    double lat = 0.0;
    double lon = 0.0;
    double height = 0.0;
    ecef2geodetic(position_ecef, lat, lon, height);

    std::map<SatelliteId, std::vector<const Observation*>> seen;
    for (std::size_t i = 0; i < antennas.size(); ++i) {
        for (const auto& obs : antennas[i].observations) {
            const bool l1 = obs.signal == SignalType::GPS_L1CA || obs.signal == SignalType::GAL_E1 ||
                            obs.signal == SignalType::QZS_L1CA;
            if (!l1 || !obs.valid || !obs.has_carrier_phase || !obs.has_pseudorange ||
                obs.carrier_phase == 0.0 || obs.pseudorange < 1e6 ||
                (obs.snr > 0.0 && obs.snr < config.min_cn0_dbhz)) {
                continue;
            }
            auto& row = seen[obs.satellite];
            row.resize(antennas.size(), nullptr);
            row[i] = &obs;
        }
    }
    // Range less satellite clock, metres, at a system time of transmission.
    const auto range = [&](const Ephemeris& eph, const GNSSTime& t_tx, Vector3d* direction) {
        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        if (!eph.calculateSatelliteState(t_tx, pos, vel, clk, drift)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        double tau = 0.075;
        Vector3d rotated = pos;
        for (int k = 0; k < 4; ++k) {
            const double a = constants::OMEGA_E * tau;
            rotated = Vector3d(std::cos(a) * pos.x() + std::sin(a) * pos.y(),
                               -std::sin(a) * pos.x() + std::cos(a) * pos.y(), pos.z());
            tau = (rotated - position_ecef).norm() / c;
        }
        if (direction != nullptr) {
            *direction = (rotated - position_ecef).normalized();
        }
        return tau * c - c * clk;
    };

    struct Column {
        SatelliteId sat;
        Vector3d direction;
        std::vector<double> carrier, rate, sigma;
    };
    std::vector<Column> columns;
    for (const auto& [sat, row] : seen) {
        const Ephemeris* eph = nav.getEphemeris(sat, out.time);
        if (eph == nullptr) {
            continue;
        }
        Column column;
        column.sat = sat;
        bool usable = true;
        for (std::size_t i = 0; i < row.size() && usable; ++i) {
            if (row[i] == nullptr) {
                column.carrier.push_back(nan);
                column.rate.push_back(nan);
                column.sigma.push_back(nan);
                continue;
            }
            Vector3d pos;
            Vector3d vel;
            double clk = 0.0;
            double drift = 0.0;
            GNSSTime t_tx = antennas[i].time - row[i]->pseudorange / c;
            usable = eph->calculateSatelliteState(t_tx, pos, vel, clk, drift);
            t_tx = t_tx - clk;
            Vector3d ecef;
            const double r = range(*eph, t_tx, &ecef);
            const double after = range(*eph, t_tx + 0.05, nullptr);
            const double before = range(*eph, t_tx - 0.05, nullptr);
            usable = usable && std::isfinite(r + after + before);
            if (!usable) {
                break;
            }
            column.direction = ecef2enu(ecef, lat, lon);
            usable = column.direction.z() > std::sin(config.elevation_mask_deg * kDeg);
            column.carrier.push_back(row[i]->carrier_phase * out.wavelength_m - r);
            column.rate.push_back(row[i]->has_doppler
                                      ? -row[i]->doppler * out.wavelength_m - (after - before) / 0.1
                                      : nan);
            column.sigma.push_back(config.carrier_sigma_m / std::sqrt(std::max(column.direction.z(), 0.05)));
        }
        if (usable) {
            columns.push_back(std::move(column));
        }
    }
    const Eigen::Index n = static_cast<Eigen::Index>(antennas.size());
    const Eigen::Index m = static_cast<Eigen::Index>(columns.size());
    out.direction.resize(3, m);
    out.carrier_m.resize(n, m);
    out.range_rate_mps.resize(n, m);
    out.sigma_m.resize(n, m);
    for (Eigen::Index j = 0; j < m; ++j) {
        const Column& column = columns[static_cast<std::size_t>(j)];
        out.satellites.push_back(column.sat);
        out.direction.col(j) = column.direction;
        for (Eigen::Index i = 0; i < n; ++i) {
            out.carrier_m(i, j) = column.carrier[static_cast<std::size_t>(i)];
            out.range_rate_mps(i, j) = column.rate[static_cast<std::size_t>(i)];
            out.sigma_m(i, j) = column.sigma[static_cast<std::size_t>(i)];
        }
    }
    return out;
}

MultiAntennaFix solveMultiAntennaAttitude(const MultiAntennaEpoch& epoch,
                                          const Eigen::Matrix3Xd& antennas_body,
                                          const AttitudePrior& prior, const MultiAntennaConfig& config) {
    MultiAntennaFix fix;
    const Eigen::Index m = epoch.carrier_m.cols();
    if (antennas_body.cols() != epoch.carrier_m.rows() || antennas_body.cols() < 2 || m < 3) {
        return fix;
    }
    const double size = shapeSize(antennas_body);
    if (size < 1e-3) {
        return fix;
    }
    const Eigen::Matrix3d prior_information =
        prior.q ? Eigen::Matrix3d(prior.covariance.inverse()) : Eigen::Matrix3d::Zero();
    const double step = std::min(kGridShiftM / size, 15.0 * kDeg);
    std::vector<bool> dropped(static_cast<std::size_t>(m), false);
    // Without a prediction five satellites have to agree once one was dropped.
    const int drops = prior.q ? config.max_dropped_satellites
                              : std::min(config.max_dropped_satellites, std::max(static_cast<int>(m) - 5, 0));
    for (int attempt = 0; attempt <= drops; ++attempt) {
        const Differences d = difference(epoch, dropped);
        if (d.rows.empty()) {
            return fix;
        }
        Shortlist best(kKept);
        visitGrid(prior, step, config.max_tilt_deg * kDeg, [&](const Eigen::Quaterniond& q) {
            std::uint64_t integers = 0;
            const double cost = quickCost(epoch, d, q.toRotationMatrix() * antennas_body, &integers);
            best.add(cost, integers, q);
        });
        Candidate first;
        double second = std::numeric_limits<double>::infinity();
        for (const auto& entry : best.entries()) {
            Candidate c = refine(epoch, d, antennas_body, prior, prior_information, entry.q);
            if (c.satellite_cost.empty()) {
                continue;  // did not settle
            }
            if (c.cost < first.cost) {
                if (c.integers != first.integers) {
                    second = first.cost;
                }
                first = std::move(c);
            } else if (c.integers != first.integers) {
                second = std::min(second, c.cost);
            }
        }
        if (!std::isfinite(first.cost)) {
            return fix;
        }
        fix.q = first.q;
        fix.information = first.information;
        fix.gradient = first.gradient;
        fix.chi2 = first.chi2;
        fix.dof = first.dof;
        fix.satellites = static_cast<int>(m) - static_cast<int>(std::count(dropped.begin(), dropped.end(), true));
        const double scale = std::max(1.0, first.chi2 / std::max(first.dof, 1));
        fix.margin = (second - first.cost) / scale;
        if (first.dof < config.min_dof) {
            return fix;
        }
        if (first.chi2 <= config.max_chi2_per_dof * first.dof) {
            fix.fixed = fix.margin >= config.min_margin && (prior.q || prior.up_body || seesEveryAxis(fix.information));
            return fix;
        }
        const auto worst = std::max_element(first.satellite_cost.begin(), first.satellite_cost.end());
        dropped[static_cast<std::size_t>(worst - first.satellite_cost.begin())] = true;
    }
    return fix;
}

MultiAntennaFix solveBaselineWiseAttitude(const MultiAntennaEpoch& epoch,
                                          const Eigen::Matrix3Xd& body, const MultiAntennaConfig& config,
                                          const BaselineWiseConfig& baseline) {
    MultiAntennaFix fix;
    struct Vector {
        Eigen::Vector3d body;
        Eigen::Vector3d world;
        double weight = 0.0;
    };
    std::vector<Vector> vectors;
    int pairs = 0;
    const std::vector<bool> none(static_cast<std::size_t>(epoch.carrier_m.cols()), false);
    for (Eigen::Index a = 0; a < body.cols(); ++a) {
        for (Eigen::Index b = a + 1; b < body.cols(); ++b) {
            ++pairs;
            const double length = (body.col(b) - body.col(a)).norm();
            MultiAntennaEpoch two = epoch;
            two.carrier_m.resize(2, epoch.carrier_m.cols());
            two.carrier_m << epoch.carrier_m.row(a), epoch.carrier_m.row(b);
            two.sigma_m.resize(2, epoch.sigma_m.cols());
            two.sigma_m << epoch.sigma_m.row(a), epoch.sigma_m.row(b);
            const Differences d = difference(two, none);
            if (d.rows.empty() || d.rows[0].satellite.size() < 4) {
                continue;
            }
            // Directions the baseline can have within the tilt limit.
            const double tilt = config.max_tilt_deg * kDeg +
                                std::abs(std::asin(std::clamp((body.col(b) - body.col(a)).z() / length, -1.0, 1.0)));
            Eigen::Matrix3Xd shape(3, 2);
            shape << Eigen::Vector3d::Zero(), Eigen::Vector3d(length, 0.0, 0.0);
            const double step = std::min(kGridShiftM / length, 15.0 * kDeg);
            const int count = static_cast<int>(std::ceil(4.0 * kPi / (step * step)));
            Shortlist grid(20);
            for (int k = 0; k < count; ++k) {  // Fibonacci lattice
                const double z = 1.0 - (2.0 * k + 1.0) / count;
                if (tilt < 0.5 * kPi && std::abs(z) > std::sin(tilt)) {
                    continue;
                }
                const double azimuth = kPi * (3.0 - std::sqrt(5.0)) * k;
                const double r = std::sqrt(1.0 - z * z);
                const Eigen::Quaterniond q = Eigen::Quaterniond::FromTwoVectors(
                    Eigen::Vector3d::UnitX(), Eigen::Vector3d(r * std::cos(azimuth), r * std::sin(azimuth), z));
                std::uint64_t integers = 0;
                const double cost = quickCost(two, d, q.toRotationMatrix() * shape, &integers);
                grid.add(cost, integers, q);
            }
            Candidate first;
            double second = std::numeric_limits<double>::infinity();
            for (const auto& entry : grid.entries()) {
                Candidate c = refine(two, d, shape, {}, Eigen::Matrix3d::Zero(), entry.q);
                if (c.satellite_cost.empty()) {
                    continue;
                }
                if (c.cost < first.cost) {
                    if (c.integers != first.integers) {
                        second = first.cost;
                    }
                    first = std::move(c);
                } else if (c.integers != first.integers) {
                    second = std::min(second, c.cost);
                }
            }
            if (!std::isfinite(first.cost) || first.chi2 > config.max_chi2_per_dof * first.dof ||
                second < baseline.min_ratio * first.cost) {
                continue;
            }
            vectors.push_back({body.col(b) - body.col(a), first.q * shape.col(1), 1.0});
        }
    }
    const auto wahba = [](const std::vector<const Vector*>& set) {
        Eigen::Matrix3d sum = Eigen::Matrix3d::Zero();
        for (const Vector* v : set) {
            sum += v->weight * v->world * v->body.transpose();
        }
        Eigen::JacobiSVD<Eigen::Matrix3d> svd(sum, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const double sign = svd.matrixU().determinant() * svd.matrixV().determinant();
        return Eigen::Matrix3d(svd.matrixU() * Eigen::Vector3d(1.0, 1.0, sign).asDiagonal() *
                               svd.matrixV().transpose());
    };
    const auto independent = [](const Vector& a, const Vector& b) {
        return a.body.cross(b.body).norm() > 0.3 * a.body.norm() * b.body.norm();
    };
    std::vector<const Vector*> best;
    for (std::size_t a = 0; a < vectors.size(); ++a) {
        for (std::size_t b = a + 1; b < vectors.size(); ++b) {
            if (!independent(vectors[a], vectors[b])) {
                continue;
            }
            const Eigen::Matrix3d r = wahba({&vectors[a], &vectors[b]});
            std::vector<const Vector*> set;
            for (const auto& v : vectors) {
                if ((v.world - r * v.body).norm() <= baseline.inlier_m) {
                    set.push_back(&v);
                }
            }
            if (set.size() > best.size()) {
                best = std::move(set);
            }
        }
    }
    fix.satellites = static_cast<int>(epoch.carrier_m.cols());
    if (best.size() < 2) {
        return fix;
    }
    const Eigen::Matrix3d r = wahba(best);
    fix.q = Eigen::Quaterniond(r).normalized();
    for (const Vector* v : best) {
        fix.chi2 += (v->world - r * v->body).squaredNorm();
    }
    fix.dof = static_cast<int>(best.size());
    fix.margin = static_cast<double>(best.size()) / pairs;
    fix.fixed = best.size() >= 3 && fix.margin >= baseline.min_inlier_share &&
                std::acos(std::clamp(r(2, 2), -1.0, 1.0)) <= config.max_tilt_deg * kDeg;
    return fix;
}

bool solveMultiAntennaVelocity(const MultiAntennaEpoch& epoch, const Eigen::Matrix3Xd& antennas_body,
                               const Eigen::Quaterniond& q, const Eigen::Vector3d& rate_body,
                               double range_rate_sigma_mps, Eigen::Vector3d* velocity,
                               Eigen::Matrix3d* covariance) {
    const Eigen::Index n = epoch.range_rate_mps.rows();
    const Eigen::Index m = epoch.range_rate_mps.cols();
    Eigen::VectorXd x = Eigen::VectorXd::Zero(3 + n);
    Eigen::MatrixXd inverse;
    for (int iteration = 0; iteration < 4; ++iteration) {
        Eigen::MatrixXd normal = Eigen::MatrixXd::Zero(3 + n, 3 + n);
        Eigen::VectorXd right = Eigen::VectorXd::Zero(3 + n);
        int count = 0;
        for (Eigen::Index i = 0; i < n; ++i) {
            const Eigen::Vector3d turning = q * rate_body.cross(antennas_body.col(i));
            for (Eigen::Index j = 0; j < m; ++j) {
                if (std::isnan(epoch.range_rate_mps(i, j))) {
                    continue;
                }
                Eigen::VectorXd a = Eigen::VectorXd::Zero(3 + n);
                a.head<3>() = -epoch.direction.col(j);
                a(3 + i) = 1.0;
                const double y = epoch.range_rate_mps(i, j) + epoch.direction.col(j).dot(turning);
                double w = epoch.direction(2, j) / (range_rate_sigma_mps * range_rate_sigma_mps);
                if (iteration > 0) {
                    const double r = std::abs(y - a.dot(x)) * std::sqrt(w);
                    w *= r > 2.0 ? 2.0 / r : 1.0;
                }
                normal += w * a * a.transpose();
                right += w * y * a;
                ++count;
            }
            if (normal(3 + i, 3 + i) == 0.0) {
                normal(3 + i, 3 + i) = 1.0;
                ++count;
            }
        }
        if (count < 3 + n + 1) {
            return false;
        }
        const Eigen::LDLT<Eigen::MatrixXd> solver(normal);
        if (solver.info() != Eigen::Success || solver.vectorD().minCoeff() <= 1e-9 * solver.vectorD().maxCoeff()) {
            return false;
        }
        x = solver.solve(right);
        inverse = solver.solve(Eigen::MatrixXd::Identity(3 + n, 3 + n));
    }
    *velocity = x.head<3>();
    *covariance = inverse.topLeftCorner<3, 3>();
    return true;
}

}  // namespace attitude
}  // namespace libgnss
