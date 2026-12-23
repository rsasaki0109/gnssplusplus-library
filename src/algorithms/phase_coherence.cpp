#include <libgnss++/algorithms/phase_coherence.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <map>
#include <utility>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/signals.hpp>

namespace libgnss {
namespace {

constexpr double kTwoPi = 6.283185307179586;
constexpr std::size_t kMinSatellites = 3;
constexpr double kPhaseAgreesCycles = 0.15;
constexpr double kCodeAgreesM = 3.0;
constexpr double kGridStepM = 0.03;

/// Satellite position at transmission; false without an ephemeris.
bool transmitPosition(const NavigationData& nav, const Observation& obs, const GNSSTime& time,
                      Vector3d& position) {
    Vector3d velocity;
    double bias = 0.0;
    double drift = 0.0;
    GNSSTime sent = time - obs.pseudorange / constants::SPEED_OF_LIGHT;
    if (!nav.calculateSatelliteState(obs.satellite, sent, position, velocity, bias, drift)) {
        return false;
    }
    sent = sent - bias;
    return nav.calculateSatelliteState(obs.satellite, sent, position, velocity, bias, drift);
}

double rangeWithSagnac(const Vector3d& satellite, const Vector3d& receiver) {
    return (satellite - receiver).norm() +
           constants::OMEGA_E * (satellite.x() * receiver.y() - satellite.y() * receiver.x()) /
               constants::SPEED_OF_LIGHT;
}

/// Rover - base differences of one signal of one satellite, less the ranges.
struct Difference {
    SatelliteId satellite;
    double cycles = 0.0;
    double code_m = 0.0;
    double wavelength_m = 0.0;
    Vector3d los = Vector3d::Zero();
};

/// By signal, only those with at least kMinSatellites.
std::vector<std::vector<Difference>> differences(const ObservationData& rover,
                                                 const ObservationData& base,
                                                 const NavigationData& nav,
                                                 const Vector3d& base_ecef, const Vector3d& at,
                                                 double elevation_mask_deg) {
    const Vector3d up = at.normalized();
    const double min_sin = std::sin(elevation_mask_deg * kTwoPi / 360.0);
    const auto usable = [](const Observation& o) {
        return o.has_carrier_phase && o.has_pseudorange &&
               o.satellite.system != GNSSSystem::GLONASS;
    };
    std::map<std::pair<GNSSSystem, SignalType>, std::vector<Difference>> by_signal;
    for (const auto& r : rover.observations) {
        if (!usable(r)) {
            continue;
        }
        const auto b = std::find_if(
            base.observations.begin(), base.observations.end(), [&](const Observation& o) {
                return o.satellite == r.satellite && o.signal == r.signal && usable(o);
            });
        Difference d;
        d.satellite = r.satellite;
        d.wavelength_m = signalWavelengthMeters(r);
        Vector3d sat_rover;
        Vector3d sat_base;
        if (b == base.observations.end() || !(d.wavelength_m > 0.0) ||
            !transmitPosition(nav, r, rover.time, sat_rover) ||
            !transmitPosition(nav, *b, base.time, sat_base)) {
            continue;
        }
        d.los = (sat_rover - at).normalized();
        if (d.los.dot(up) < min_sin) {
            continue;
        }
        const double range = rangeWithSagnac(sat_rover, at) - rangeWithSagnac(sat_base, base_ecef);
        d.cycles = (r.carrier_phase - b->carrier_phase) - range / d.wavelength_m;
        d.code_m = (r.pseudorange - b->pseudorange) - range;
        by_signal[{r.satellite.system, r.signal}].push_back(d);
    }
    std::vector<std::vector<Difference>> out;
    for (auto& [signal, group] : by_signal) {
        if (group.size() >= kMinSatellites) {
            out.push_back(std::move(group));
        }
    }
    return out;
}

}  // namespace

PhaseCoherence::PhaseCoherence(const ObservationData& rover, const ObservationData& base,
                               const NavigationData& nav, const Vector3d& base_ecef,
                               const Vector3d& near, double elevation_mask_deg)
    : near_(near) {
    for (const auto& group : differences(rover, base, nav, base_ecef, near, elevation_mask_deg)) {
        for (const auto& d : group) {
            Row row;
            row.signal = signals_;
            row.cycles = d.cycles;
            row.slope = d.los / d.wavelength_m;
            rows_.push_back(row);
        }
        ++signals_;
    }
}

double PhaseCoherence::at(const Vector3d& ecef) const {
    if (rows_.empty()) {
        return 0.0;
    }
    std::vector<std::complex<double>> sums(signals_);
    for (const auto& row : rows_) {
        sums[row.signal] +=
            std::polar(1.0, kTwoPi * (row.cycles + row.slope.dot(ecef - near_)));
    }
    double total = 0.0;
    for (const auto& sum : sums) {
        total += std::abs(sum);
    }
    return total / static_cast<double>(rows_.size());
}

PhaseCoherence::Peak PhaseCoherence::searchGrid(const Vector3d& center, int half_steps,
                                                double step_m) const {
    // Along z each row only turns by a constant angle: tabulate that and
    // multiply by the angle at the start of the column.
    const int n = 2 * half_steps + 1;
    const std::size_t count = rows_.size();
    std::vector<float> turn_re(count * n);
    std::vector<float> turn_im(count * n);
    for (std::size_t k = 0; k < count; ++k) {
        for (int z = 0; z < n; ++z) {
            const double angle = kTwoPi * rows_[k].slope.z() * (z - half_steps) * step_m;
            turn_re[k * n + z] = static_cast<float>(std::cos(angle));
            turn_im[k * n + z] = static_cast<float>(std::sin(angle));
        }
    }
    std::vector<float> re(n);
    std::vector<float> im(n);
    std::vector<float> total(n);
    Peak best;
    float best_total = -1.0F;
    for (int x = -half_steps; x <= half_steps; ++x) {
        for (int y = -half_steps; y <= half_steps; ++y) {
            const Vector3d column = center + Vector3d(x * step_m, y * step_m, 0.0);
            std::fill(total.begin(), total.end(), 0.0F);
            for (std::size_t k = 0; k < count;) {
                const int signal = rows_[k].signal;
                std::fill(re.begin(), re.end(), 0.0F);
                std::fill(im.begin(), im.end(), 0.0F);
                for (; k < count && rows_[k].signal == signal; ++k) {
                    double cycles = rows_[k].cycles + rows_[k].slope.dot(column - near_);
                    cycles -= std::floor(cycles);
                    const auto c = static_cast<float>(std::cos(kTwoPi * cycles));
                    const auto s = static_cast<float>(std::sin(kTwoPi * cycles));
                    const float* tr = &turn_re[k * n];
                    const float* ti = &turn_im[k * n];
                    for (int z = 0; z < n; ++z) {
                        re[z] += c * tr[z] - s * ti[z];
                        im[z] += c * ti[z] + s * tr[z];
                    }
                }
                for (int z = 0; z < n; ++z) {
                    total[z] += std::sqrt(re[z] * re[z] + im[z] * im[z]);
                }
            }
            for (int z = 0; z < n; ++z) {
                if (total[z] > best_total) {
                    best_total = total[z];
                    best.ecef = column + Vector3d(0.0, 0.0, (z - half_steps) * step_m);
                }
            }
        }
    }
    best.value = at(best.ecef);
    return best;
}

PhaseCoherence::Peak PhaseCoherence::search(const Vector3d& center, double radius_m) const {
    if (rows_.empty()) {
        return {};
    }
    const Peak coarse =
        searchGrid(center, static_cast<int>(std::lround(radius_m / kGridStepM)), kGridStepM);
    return searchGrid(coarse.ecef, 2, 0.01);
}

double satelliteAgreement(const ObservationData& rover, const ObservationData& base,
                          const NavigationData& nav, const Vector3d& base_ecef,
                          const Vector3d& position, double elevation_mask_deg) {
    struct Votes {
        int signals = 0;
        int phase = 0;
        int code = 0;
    };
    std::map<SatelliteId, Votes> satellites;
    for (const auto& group :
         differences(rover, base, nav, base_ecef, position, elevation_mask_deg)) {
        std::complex<double> sum;
        std::vector<double> codes;
        for (const auto& d : group) {
            sum += std::polar(1.0, kTwoPi * d.cycles);
            codes.push_back(d.code_m);
        }
        const auto middle = codes.begin() + static_cast<std::ptrdiff_t>(codes.size() / 2);
        std::nth_element(codes.begin(), middle, codes.end());
        for (const auto& d : group) {
            const double cycles = d.cycles - std::arg(sum) / kTwoPi;
            Votes& votes = satellites[d.satellite];
            ++votes.signals;
            votes.phase += std::abs(cycles - std::round(cycles)) < kPhaseAgreesCycles ? 1 : 0;
            votes.code += std::abs(d.code_m - *middle) < kCodeAgreesM ? 1 : 0;
        }
    }
    if (satellites.empty()) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const auto agreeing =
        std::count_if(satellites.begin(), satellites.end(), [](const auto& entry) {
            const Votes& v = entry.second;
            return 2 * v.phase > v.signals && 2 * v.code > v.signals;
        });
    return static_cast<double>(agreeing) / static_cast<double>(satellites.size());
}

}  // namespace libgnss
