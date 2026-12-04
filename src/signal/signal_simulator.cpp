#include <libgnss++/signal/signal_simulator.hpp>

#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/models/ionosphere.hpp>
#include <libgnss++/models/troposphere.hpp>
#include <libgnss++/signal/gps_l1ca.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <ostream>
#include <random>
#include <stdexcept>

namespace libgnss {
namespace signal {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

}  // namespace

SignalSimulator::SignalSimulator(const SignalSimulatorConfig& config, const NavigationData& nav)
    : config_(config), nav_(nav) {
    if (config_.sample_rate_hz < 2.0 * kCaChipRateHz) {
        throw std::invalid_argument("signal simulator: sample rate must be at least 2.046 MHz");
    }
    if (config_.duration_s <= 0.0) {
        throw std::invalid_argument("signal simulator: duration must be positive");
    }
    ecef2geodetic(config_.receiver_ecef, lat_, lon_, height_);

    const double amplitude =
        std::sqrt(std::pow(10.0, config_.cn0_dbhz / 10.0) * 2.0 / config_.sample_rate_hz);
    for (int prn = 1; prn <= 32; ++prn) {
        if (!config_.prns.empty() &&
            std::find(config_.prns.begin(), config_.prns.end(), prn) == config_.prns.end()) {
            continue;
        }
        const SatelliteId sat(GNSSSystem::GPS, static_cast<uint8_t>(prn));
        const Ephemeris* eph = nav_.getEphemeris(sat, config_.start);
        if (eph == nullptr) {
            continue;
        }
        Channel ch;
        ch.prn = prn;
        ch.amplitude = amplitude;
        ch.eph = eph;

        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        if (!eph->calculateSatelliteState(config_.start, pos, vel, clk, drift)) {
            continue;
        }
        const auto geom = nav_.calculateGeometry(config_.receiver_ecef, pos);
        if (geom.elevation < config_.elevation_mask_deg * kDeg) {
            continue;
        }
        const Delays d0 = delays(ch, config_.start);
        const Delays d1 = delays(ch, config_.start + 1e-3);

        SimulatedSatellite info;
        info.prn = prn;
        info.elevation_deg = geom.elevation / kDeg;
        info.azimuth_deg = geom.azimuth / kDeg;
        info.doppler_hz = -constants::GPS_L1_FREQ * (d1.phase_s - d0.phase_s) / 1e-3;
        const double t_sv = config_.start.tow - d0.code_s;
        info.code_phase_chips = std::fmod(t_sv, kCaCodePeriodS) / kCaCodePeriodS * kCaCodeLength;
        if (info.code_phase_chips < 0.0) {
            info.code_phase_chips += kCaCodeLength;
        }
        info.pseudorange_m = d0.code_s * constants::SPEED_OF_LIGHT;
        channels_.push_back(ch);
        satellites_.push_back(info);
    }
}

std::size_t SignalSimulator::totalSamples() const {
    return static_cast<std::size_t>(std::llround(config_.duration_s * config_.sample_rate_hz));
}

SignalSimulator::Delays SignalSimulator::delays(const Channel& ch, const GNSSTime& t_rx) const {
    const double c = constants::SPEED_OF_LIGHT;
    double tau = 0.075;
    Vector3d pos = Vector3d::Zero();
    double clk = 0.0;
    for (int iter = 0; iter < 4; ++iter) {
        Vector3d vel;
        double drift = 0.0;
        ch.eph->calculateSatelliteState(t_rx - tau, pos, vel, clk, drift);
        const double theta = constants::OMEGA_E * tau;
        const Vector3d rotated(std::cos(theta) * pos.x() + std::sin(theta) * pos.y(),
                               -std::sin(theta) * pos.x() + std::cos(theta) * pos.y(), pos.z());
        pos = rotated;
        tau = (pos - config_.receiver_ecef).norm() / c;
    }
    const double range = tau * c;

    double iono = 0.0;
    double tropo = 0.0;
    if (config_.apply_ionosphere || config_.apply_troposphere) {
        const auto geom = nav_.calculateGeometry(config_.receiver_ecef, pos);
        if (config_.apply_ionosphere && nav_.ionosphere_model.valid) {
            iono = models::ionoDelayKlobuchar(lat_, lon_, geom.azimuth, geom.elevation, t_rx.tow,
                                              nav_.ionosphere_model.alpha,
                                              nav_.ionosphere_model.beta);
        }
        if (config_.apply_troposphere) {
            tropo = models::tropDelaySaastamoinen(config_.receiver_ecef, geom.elevation);
        }
    }
    // An L1-only receiver sees the broadcast clock minus TGD.
    const double sat_clock = clk - ch.eph->tgd;
    Delays d;
    d.code_s = (range + iono + tropo) / c - sat_clock;
    d.phase_s = (range - iono + tropo) / c - sat_clock;
    return d;
}

double SignalSimulator::truePseudorange(int prn, const GNSSTime& t_rx) const {
    for (const auto& ch : channels_) {
        if (ch.prn == prn) {
            return delays(ch, t_rx).code_s * constants::SPEED_OF_LIGHT;
        }
    }
    return 0.0;
}

void SignalSimulator::generate(
    const std::function<void(const std::complex<float>*, std::size_t)>& sink) {
    const double fs = config_.sample_rate_hz;
    const std::size_t total = totalSamples();
    const std::size_t block = static_cast<std::size_t>(std::llround(fs * 1e-3));
    std::vector<std::complex<float>> buffer(block);
    std::mt19937 rng(config_.noise_seed);
    std::normal_distribution<float> gauss(0.0f, 1.0f);

    struct State {
        long long subframe = -1;
        std::array<uint8_t, kLnavBitsPerSubframe> bits{};
        Delays prev;
    };
    std::vector<State> states(channels_.size());
    for (std::size_t i = 0; i < channels_.size(); ++i) {
        states[i].prev = delays(channels_[i], config_.start);
    }

    for (std::size_t first = 0; first < total; first += block) {
        const std::size_t n = std::min(block, total - first);
        if (config_.add_noise) {
            for (std::size_t k = 0; k < n; ++k) {
                const float re = gauss(rng);
                buffer[k] = {re, gauss(rng)};
            }
        } else {
            std::fill(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(n),
                      std::complex<float>(0.0f, 0.0f));
        }
        const double t0 = static_cast<double>(first) / fs;
        const double t1 = static_cast<double>(first + n) / fs;
        const GNSSTime rx0 = config_.start + t0;
        const GNSSTime rx1 = config_.start + t1;

        for (std::size_t c = 0; c < channels_.size(); ++c) {
            const Channel& ch = channels_[c];
            State& st = states[c];
            const Delays d0 = st.prev;
            const Delays d1 = delays(ch, rx1);
            st.prev = d1;
            const auto& code = caCode(ch.prn);

            // Satellite code time (tow) at the block edges, linear in between.
            const double sv0 = rx0.tow - d0.code_s;
            const double sv1 = rx1.tow - d1.code_s;
            const double dsv = (sv1 - sv0) / static_cast<double>(n);
            // Carrier phase (cycles) at the block edges.
            const double ph0 = config_.if_hz * t0 - constants::GPS_L1_FREQ * d0.phase_s;
            const double ph1 = config_.if_hz * t1 - constants::GPS_L1_FREQ * d1.phase_s;
            const double dph = (ph1 - ph0) / static_cast<double>(n);
            std::complex<double> rot(std::cos(2.0 * kPi * (ph0 - std::floor(ph0))),
                                     std::sin(2.0 * kPi * (ph0 - std::floor(ph0))));
            const std::complex<double> step(std::cos(2.0 * kPi * dph), std::sin(2.0 * kPi * dph));

            // Work relative to the subframe containing sv0 to keep precision.
            const long long subframe = static_cast<long long>(std::floor(sv0 / kLnavSubframePeriodS));
            double rel = sv0 - static_cast<double>(subframe) * kLnavSubframePeriodS;
            long long current = subframe;
            for (std::size_t k = 0; k < n; ++k) {
                if (rel >= kLnavSubframePeriodS) {
                    rel -= kLnavSubframePeriodS;
                    ++current;
                }
                if (current != st.subframe) {
                    st.subframe = current;
                    st.bits = lnavSubframeBits(static_cast<double>(current) * kLnavSubframePeriodS);
                }
                const int bit_index = std::min(static_cast<int>(rel / kLnavBitPeriodS),
                                               kLnavBitsPerSubframe - 1);
                const double chips = std::fmod(rel, kCaCodePeriodS) * kCaChipRateHz;
                const int chip = std::min(static_cast<int>(chips), kCaCodeLength - 1);
                const double sign =
                    static_cast<double>(code[static_cast<std::size_t>(chip)]) *
                    (st.bits[static_cast<std::size_t>(bit_index)] ? -1.0 : 1.0);
                const std::complex<double> s = rot * (ch.amplitude * sign);
                buffer[k] += std::complex<float>(static_cast<float>(s.real()),
                                                 static_cast<float>(s.imag()));
                rot *= step;
                rel += dsv;
            }
        }
        sink(buffer.data(), n);
    }
}

std::vector<std::complex<float>> SignalSimulator::generateAll() {
    std::vector<std::complex<float>> out;
    out.reserve(totalSamples());
    generate([&out](const std::complex<float>* s, std::size_t n) { out.insert(out.end(), s, s + n); });
    return out;
}

void writeIqSamples(std::ostream& out, const std::complex<float>* samples, std::size_t count,
                    int bits, float scale) {
    if (bits == 8) {
        std::vector<int8_t> raw(2 * count);
        for (std::size_t i = 0; i < count; ++i) {
            raw[2 * i] = static_cast<int8_t>(
                std::clamp(std::lround(samples[i].real() * scale), -127L, 127L));
            raw[2 * i + 1] = static_cast<int8_t>(
                std::clamp(std::lround(samples[i].imag() * scale), -127L, 127L));
        }
        out.write(reinterpret_cast<const char*>(raw.data()),
                  static_cast<std::streamsize>(raw.size()));
    } else if (bits == 16) {
        std::vector<int16_t> raw(2 * count);
        for (std::size_t i = 0; i < count; ++i) {
            raw[2 * i] = static_cast<int16_t>(
                std::clamp(std::lround(samples[i].real() * scale), -32767L, 32767L));
            raw[2 * i + 1] = static_cast<int16_t>(
                std::clamp(std::lround(samples[i].imag() * scale), -32767L, 32767L));
        }
        out.write(reinterpret_cast<const char*>(raw.data()),
                  static_cast<std::streamsize>(raw.size() * sizeof(int16_t)));
    } else {
        throw std::invalid_argument("writeIqSamples: bits must be 8 or 16");
    }
}

}  // namespace signal
}  // namespace libgnss
