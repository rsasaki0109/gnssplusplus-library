#include <libgnss++/signal/signal_simulator.hpp>

#include <libgnss++/algorithms/galileo_group_delay.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/models/ionosphere.hpp>
#include <libgnss++/models/troposphere.hpp>
#include <libgnss++/models/urban_canyon.hpp>
#include <libgnss++/signal/beidou_b1c.hpp>
#include <libgnss++/signal/galileo_e1.hpp>
#include <libgnss++/signal/gps_l1ca.hpp>
#include <libgnss++/signal/l1_satellites.hpp>
#include <libgnss++/signal/nav_message.hpp>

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

const char* propagationKindName(PropagationKind kind) {
    switch (kind) {
        case PropagationKind::Los:
            return "LOS";
        case PropagationKind::LosMultipath:
            return "LOS+multipath";
        case PropagationKind::Nlos:
            return "NLOS";
        case PropagationKind::Blocked:
            return "blocked";
    }
    return "?";
}

SignalSimulator::SignalSimulator(const SignalSimulatorConfig& config, const NavigationData& nav)
    : config_(config), nav_(nav) {
    if (config_.sample_rate_hz < 2.0 * kCaChipRateHz) {
        throw std::invalid_argument("signal simulator: sample rate must be at least 2.046 MHz");
    }
    if (config_.duration_s <= 0.0) {
        throw std::invalid_argument("signal simulator: duration must be positive");
    }
    if (config_.spoofer.enabled && config_.spoofer.fake_receiver_ecef.norm() < 1.0) {
        throw std::invalid_argument("signal simulator: the spoofer needs a fake receiver position");
    }
    const Jammer& jam = config_.jammer;
    if (jam.kind == JammerKind::Cw || jam.kind == JammerKind::Chirp) {
        const bool chirp = jam.kind == JammerKind::Chirp;
        if (chirp && !(jam.bandwidth_hz > 0.0 && jam.sweep_period_s > 0.0)) {
            throw std::invalid_argument(
                "signal simulator: the jammer's sweep needs a positive bandwidth and period");
        }
        if (std::abs(config_.if_hz + jam.frequency_offset_hz) +
                (chirp ? jam.bandwidth_hz / 2.0 : 0.0) >
            config_.sample_rate_hz / 2.0) {
            throw std::invalid_argument("signal simulator: the jammer is outside the sampled band");
        }
    }
    if (!config_.track.empty()) {
        if (config_.receiver_motion) {
            throw std::invalid_argument("signal simulator: a track and a receiver motion exclude each other");
        }
        if (config_.canyon.enabled) {
            throw std::invalid_argument(
                "signal simulator: the urban canyon is for a static receiver; use a city model");
        }
        if (config_.duration_s > config_.track.duration() + 1e-6) {
            throw std::invalid_argument("signal simulator: the track is shorter than the capture");
        }
        config_.receiver_ecef = config_.track.position(0.0);
    }
    ecef2geodetic(config_.receiver_ecef, lat_, lon_, height_);
    addChannels(false);
    if (config_.spoofer.enabled) {
        addChannels(true);
    }
}

void SignalSimulator::addChannels(bool spoofed) {
    const Spoofer& sp = config_.spoofer;
    const Vector3d rx = spoofed ? sp.fake_receiver_ecef : config_.receiver_ecef;
    double lat = lat_;
    double lon = lon_;
    double h = height_;
    if (spoofed) {
        ecef2geodetic(rx, lat, lon, h);
    }
    const auto amplitudeFor = [this](double cn0_dbhz) {
        return std::sqrt(std::pow(10.0, cn0_dbhz / 10.0) * 2.0 / config_.sample_rate_hz);
    };
    for (int prn : l1Prns(config_.qzss || !config_.prns.empty(),
                          config_.galileo || !config_.prns.empty(),
                          config_.beidou || !config_.prns.empty())) {
        if (!config_.prns.empty() &&
            std::find(config_.prns.begin(), config_.prns.end(), prn) == config_.prns.end()) {
            continue;
        }
        const SatelliteId sat = l1Satellite(prn);
        const Ephemeris* eph = nav_.getEphemeris(sat, config_.start);
        if (eph == nullptr) {
            continue;
        }
        Channel ch;
        ch.prn = prn;
        ch.eph = eph;
        ch.spoofed = spoofed;
        ch.receiver_ecef = rx;
        ch.lat = lat;
        ch.lon = lon;
        ch.extra_delay_s = spoofed ? sp.delay_m / constants::SPEED_OF_LIGHT : 0.0;

        Vector3d pos;
        Vector3d vel;
        double clk = 0.0;
        double drift = 0.0;
        if (!eph->calculateSatelliteState(config_.start, pos, vel, clk, drift)) {
            continue;
        }
        const auto geom = nav_.calculateGeometry(rx, pos);
        if (geom.elevation < config_.elevation_mask_deg * kDeg) {
            continue;
        }
        const double cn0 = spoofed ? sp.cn0_dbhz
                                   : config_.cn0_dbhz - config_.cn0_elevation_loss_db *
                                                            (1.0 - std::sin(geom.elevation));
        ch.amplitude = amplitudeFor(cn0);
        const Delays d0 = delays(ch, config_.start);
        const Delays d1 = delays(ch, config_.start + 1e-3);

        SimulatedSatellite info;
        info.prn = prn;
        info.cn0_dbhz = cn0;
        info.elevation_deg = geom.elevation / kDeg;
        info.azimuth_deg = geom.azimuth / kDeg;
        info.doppler_hz = -constants::GPS_L1_FREQ * (d1.phase_s - d0.phase_s) / 1e-3;
        const double t_sv = config_.start.tow - d0.code_s;
        const double period = isGalileoPrn(prn)  ? kE1CodePeriodS
                              : isBeidouPrn(prn) ? kB1cCodePeriodS
                                                 : kCaCodePeriodS;
        const int length = isGalileoPrn(prn)  ? kE1CodeLength
                           : isBeidouPrn(prn) ? kB1cCodeLength
                                              : kCaCodeLength;
        info.code_phase_chips = std::fmod(t_sv, period) / period * length;
        if (info.code_phase_chips < 0.0) {
            info.code_phase_chips += length;
        }
        info.pseudorange_m = d0.code_s * constants::SPEED_OF_LIGHT;
        const auto ps = paths(ch, geom.azimuth, geom.elevation, 0.0);
        bool los = false;
        const Path* strongest_echo = nullptr;
        for (const auto& path : ps) {
            if (path.excess_m == 0.0) {
                los = true;
            } else if (strongest_echo == nullptr || path.gain > strongest_echo->gain) {
                strongest_echo = &path;
            }
        }
        if (strongest_echo != nullptr) {
            info.echo_excess_m = strongest_echo->excess_m;
            info.echo_relative_db = 20.0 * std::log10(strongest_echo->gain);
        }
        info.kind = los ? (strongest_echo ? PropagationKind::LosMultipath : PropagationKind::Los)
                        : (strongest_echo ? PropagationKind::Nlos : PropagationKind::Blocked);
        if (spoofed) {
            spoofed_.push_back(info);
        } else if (sp.enabled && sp.suppress_authentic) {
            info.kind = PropagationKind::Blocked;
            info.echo_excess_m = 0.0;
            info.echo_relative_db = 0.0;
            satellites_.push_back(info);
            continue;
        } else {
            satellites_.push_back(info);
        }
        channels_.push_back(ch);
    }
}

Vector3d SignalSimulator::receiverPosition(double t_s) const {
    if (config_.receiver_motion) {
        return config_.receiver_motion(t_s);
    }
    return config_.track.empty() ? config_.receiver_ecef : config_.track.position(t_s);
}

std::size_t SignalSimulator::totalSamples() const {
    return static_cast<std::size_t>(std::llround(config_.duration_s * config_.sample_rate_hz));
}

double SignalSimulator::jammerToNoiseDb() const {
    if (config_.jammer.kind == JammerKind::None) {
        return 0.0;
    }
    return config_.cn0_dbhz + config_.jammer.jammer_to_signal_db -
           10.0 * std::log10(config_.sample_rate_hz);
}

SignalSimulator::Delays SignalSimulator::delays(const Channel& ch, const GNSSTime& t_rx) const {
    const double c = constants::SPEED_OF_LIGHT;
    // A spoofer keeps making its signal for the one fake position.
    const Vector3d rx = ch.spoofed ? ch.receiver_ecef : receiverPosition(t_rx - config_.start);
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
        tau = (pos - rx).norm() / c;
    }
    const double range = tau * c;

    double iono = 0.0;
    double tropo = 0.0;
    const auto geom = nav_.calculateGeometry(rx, pos);
    if (config_.apply_ionosphere && nav_.ionosphere_model.valid) {
        iono = models::ionoDelayKlobuchar(ch.lat, ch.lon, geom.azimuth, geom.elevation, t_rx.tow,
                                          nav_.ionosphere_model.alpha, nav_.ionosphere_model.beta);
    }
    if (config_.apply_troposphere) {
        tropo = models::tropDelaySaastamoinen(rx, geom.elevation);
    }
    // An L1-only receiver sees the broadcast clock minus TGD (Galileo: the BGD
    // of the message the clock is from; BeiDou: the TGD of B1I, as `gnss spp`,
    // since the nav file has none for B1C).
    double tgd = ch.eph->tgd;
    if (isGalileoPrn(ch.prn)) {
        const Observation e1(l1Satellite(ch.prn), SignalType::GAL_E1);
        tgd = galileo_group_delay::select(e1, *ch.eph, true).delay_seconds;
    }
    const double sat_clock = clk - tgd;
    Delays d;
    d.code_s = (range + iono + tropo) / c - sat_clock + ch.extra_delay_s;
    d.phase_s = (range - iono + tropo) / c - sat_clock + ch.extra_delay_s;
    d.tgd_s = tgd;
    d.azimuth = geom.azimuth;
    d.elevation = geom.elevation;
    return d;
}

std::vector<SignalSimulator::Path> SignalSimulator::paths(const Channel& ch, double azimuth,
                                                          double elevation, double t_s) const {
    std::vector<Path> out;
    if (ch.spoofed) {
        // One antenna in line of sight of the victim: no street, no echoes.
        out.push_back(Path{});
        return out;
    }
    const int prn = ch.prn;
    bool los = std::find(config_.los_blocked.begin(), config_.los_blocked.end(), prn) ==
               config_.los_blocked.end();
    const auto& cy = config_.canyon;
    if (cy.enabled) {
        models::UrbanCanyonGeometry g;
        g.street_azimuth_rad = cy.street_azimuth_deg * kDeg;
        g.half_width_m = cy.half_width_m;
        g.building_height_m = cy.building_height_m;
        g.cross_offset_m = cy.cross_offset_m;
        const auto canyon = models::urbanCanyonPaths(g, azimuth, elevation);
        los = los && canyon.los;
        if (canyon.reflected) {
            Path echo;
            echo.excess_m = canyon.excess_m;
            echo.gain = std::pow(10.0, -cy.reflection_loss_db / 20.0);
            echo.phase_cycles = 0.5;
            out.push_back(echo);
        }
    }
    if (config_.city) {
        const auto city = config_.city->paths(config_.city->toEnu(receiverPosition(t_s)), azimuth,
                                              elevation, config_.city_max_reflections);
        los = los && city.los;
        for (const auto& r : city.reflections) {
            Path echo;
            echo.excess_m = r.excess_m;
            echo.gain = std::pow(10.0, -cy.reflection_loss_db / 20.0);
            echo.phase_cycles = 0.5;
            out.push_back(echo);
        }
    }
    for (const auto& e : config_.echoes) {
        if (e.prn == prn && e.excess_delay_m > 0.0) {
            Path echo;
            echo.excess_m = e.excess_delay_m;
            echo.gain = std::pow(10.0, e.relative_power_db / 20.0);
            echo.phase_cycles = e.phase_deg / 360.0;
            out.push_back(echo);
        }
    }
    if (los) {
        out.insert(out.begin(), Path{});
    }
    if (config_.antenna_boresight) {
        const Vector3d enu(std::sin(azimuth) * std::cos(elevation),
                           std::cos(azimuth) * std::cos(elevation), std::sin(elevation));
        double lat = 0.0;
        double lon = 0.0;
        double h = 0.0;
        ecef2geodetic(receiverPosition(t_s), lat, lon, h);
        const double cos_angle = enu2ecef(enu, lat, lon)
                                     .dot(config_.antenna_boresight(t_s).normalized());
        if (cos_angle <= 0.0) {
            out.clear();
            return out;
        }
        if (los && config_.body_reflector_m > 0.0) {
            Path echo;
            echo.excess_m = 2.0 * config_.body_reflector_m * cos_angle;
            echo.gain = std::pow(10.0, -config_.body_reflection_loss_db / 20.0);
            echo.phase_cycles = 0.5;
            out.push_back(echo);
        }
        for (auto& path : out) {
            path.gain *= std::pow(10.0, -config_.antenna_edge_loss_db * (1.0 - cos_angle) / 20.0);
        }
    }
    return out;
}

SignalSimulator::Propagation SignalSimulator::propagation(std::size_t channel, double t) const {
    const Channel& ch = channels_.at(channel);
    const Delays d = delays(ch, config_.start + t);
    Propagation out;
    out.prn = ch.prn;
    out.cn0_dbhz = 10.0 * std::log10(ch.amplitude * ch.amplitude * config_.sample_rate_hz / 2.0);
    out.delay_s = 0.5 * (d.code_s + d.phase_s) - d.tgd_s;
    out.iono_s = 0.5 * (d.code_s - d.phase_s);
    out.group_delay_s = d.tgd_s;
    out.paths = paths(ch, d.azimuth, d.elevation, t);
    return out;
}

std::vector<SignalMeasurement> SignalSimulator::measure(double t) const {
    std::vector<SignalMeasurement> out;
    const GNSSTime t_rx = config_.start + t;
    for (const auto& ch : channels_) {
        if (ch.spoofed) {
            continue;
        }
        std::complex<double> lagged(0.0, 0.0);
        const auto added = [&](const GNSSTime& at, const Delays& delay, std::complex<double>* lag) {
            std::complex<double> total(0.0, 0.0);
            for (const auto& path : paths(ch, delay.azimuth, delay.elevation, at - config_.start)) {
                const double cycles = path.phase_cycles -
                                      constants::GPS_L1_FREQ * path.excess_m / constants::SPEED_OF_LIGHT;
                const auto w = std::polar(path.gain, 2.0 * kPi * (cycles - std::floor(cycles)));
                total += w;
                if (lag != nullptr) {
                    *lag += w * path.excess_m;
                }
            }
            return total;
        };
        const Delays d = delays(ch, t_rx);
        const std::complex<double> sum = added(t_rx, d, &lagged);
        if (std::abs(sum) < 1e-6) {
            continue;
        }
        const GNSSTime later = t_rx + 1e-3;
        const GNSSTime earlier = t_rx + -1e-3;
        const Delays after = delays(ch, later);
        const Delays before = delays(ch, earlier);
        // The echoes turn against the direct signal while the vehicle does.
        const double turned = std::arg(added(later, after, nullptr) * std::conj(added(earlier, before, nullptr))) /
                              (2.0 * kPi);
        SignalMeasurement m;
        m.prn = ch.prn;
        m.pseudorange_m = d.code_s * constants::SPEED_OF_LIGHT + (lagged / sum).real();
        m.carrier_cycles = constants::GPS_L1_FREQ * d.phase_s - std::arg(sum) / (2.0 * kPi);
        m.doppler_hz = (turned - constants::GPS_L1_FREQ * (after.phase_s - before.phase_s)) / 2e-3;
        const double amplitude = ch.amplitude * std::abs(sum);
        m.cn0_dbhz = 10.0 * std::log10(amplitude * amplitude * config_.sample_rate_hz / 2.0);
        out.push_back(m);
    }
    return out;
}

double SignalSimulator::truePseudorange(int prn, const GNSSTime& t_rx) const {
    for (const auto& ch : channels_) {
        if (ch.prn == prn && !ch.spoofed) {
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
    // The jammer has its own noise, so the rest of the capture is the same
    // with and without it. The thermal noise power is 2 (1 per component).
    const Jammer& jam = config_.jammer;
    std::mt19937 jam_rng(config_.noise_seed ^ 0x9e3779b9U);
    std::normal_distribution<float> jam_gauss(0.0f, 1.0f);
    const double jam_power =
        jam.kind == JammerKind::None ? 0.0 : 2.0 * std::pow(10.0, jammerToNoiseDb() / 10.0);
    double jam_cycles = 0.0;

    struct State {
        // The two most recent subframes (echoes can lag across a boundary).
        long long subframe[2] = {-1000, -1000};
        std::array<uint8_t, kLnavBitsPerSubframe> bits[2]{};
        std::array<uint8_t, kInavSymbolsPerPage> symbols[2]{};  // Galileo, by page
        B1cFrame frames[2]{};                                   // BeiDou
        Delays prev;
        std::vector<Path> paths;
    };
    std::vector<State> states(channels_.size());
    for (std::size_t i = 0; i < channels_.size(); ++i) {
        states[i].prev = delays(channels_[i], config_.start);
    }
    const int week = config_.start.week;
    const auto subframe_bits = [this, week](const Channel& ch, State& st, long long sf) -> const std::array<uint8_t, kLnavBitsPerSubframe>& {
        for (int i = 0; i < 2; ++i) {
            if (st.subframe[i] == sf) {
                return st.bits[i];
            }
        }
        const int slot = st.subframe[0] < st.subframe[1] ? 0 : 1;
        st.subframe[slot] = sf;
        const double tow = static_cast<double>(sf) * kLnavSubframePeriodS;
        if (config_.send_ephemeris) {
            const LnavData data = lnavData(week, tow, *ch.eph, nav_.ionosphere_model);
            st.bits[slot] = lnavSubframeBits(tow, &data);
        } else {
            st.bits[slot] = lnavSubframeBits(tow);
        }
        return st.bits[slot];
    };

    // The I/NAV page that starts at `page` * 2 s + 1 s of the week.
    const auto page_symbols = [this, week](const Channel& ch, State& st, long long page) -> const std::array<uint8_t, kInavSymbolsPerPage>& {
        for (int i = 0; i < 2; ++i) {
            if (st.subframe[i] == page) {
                return st.symbols[i];
            }
        }
        const int slot = st.subframe[0] < st.subframe[1] ? 0 : 1;
        st.subframe[slot] = page;
        const double tow = static_cast<double>(page) * kInavPagePeriodS + kInavPageOffsetS;
        if (config_.send_ephemeris) {
            const InavWord word = inavWord(week, tow, *ch.eph);
            st.symbols[slot] = inavPageSymbols(week, tow, &word);
        } else {
            st.symbols[slot] = inavPageSymbols(week, tow);
        }
        return st.symbols[slot];
    };

    // The B-CNAV1 frame that starts at `frame` * 18 s of BeiDou time.
    const auto frame_symbols = [week](const Channel& ch, State& st, long long frame) -> const B1cFrame& {
        for (int i = 0; i < 2; ++i) {
            if (st.subframe[i] == frame) {
                return st.frames[i];
            }
        }
        const int slot = st.subframe[0] < st.subframe[1] ? 0 : 1;
        st.subframe[slot] = frame;
        st.frames[slot] = b1cFrameSymbols(l1Satellite(ch.prn).prn, week,
                                          static_cast<double>(frame) * kB1cFramePeriodS + kGpsMinusBdtS);
        return st.frames[slot];
    };

    struct PathState {
        double lag_s;
        std::complex<double> weight;
    };
    std::vector<PathState> path_states;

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
        if (jam.kind == JammerKind::Noise) {
            const float sigma = static_cast<float>(std::sqrt(jam_power / 2.0));
            for (std::size_t k = 0; k < n; ++k) {
                const float re = jam_gauss(jam_rng);
                buffer[k] += std::complex<float>(sigma * re, sigma * jam_gauss(jam_rng));
            }
        } else if (jam.kind != JammerKind::None) {
            const double amplitude = std::sqrt(jam_power);
            for (std::size_t k = 0; k < n; ++k) {
                buffer[k] += std::complex<float>(
                    static_cast<float>(amplitude * std::cos(2.0 * kPi * jam_cycles)),
                    static_cast<float>(amplitude * std::sin(2.0 * kPi * jam_cycles)));
                double f = config_.if_hz + jam.frequency_offset_hz;
                if (jam.kind == JammerKind::Chirp) {
                    const double sweeps = static_cast<double>(first + k) / fs / jam.sweep_period_s;
                    f += jam.bandwidth_hz * (sweeps - std::floor(sweeps) - 0.5);
                }
                jam_cycles += f / fs;
                jam_cycles -= std::floor(jam_cycles);
            }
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

            // Past walls a moving receiver's echoes change by up to a sixth of a
            // wavelength per millisecond at car speeds.
            if (!config_.track.empty() || config_.receiver_motion || config_.antenna_boresight ||
                first % (20 * block) == 0) {
                st.paths = paths(ch, d0.azimuth, d0.elevation, t0);
            }
            path_states.clear();
            for (const auto& path : st.paths) {
                const double cycles = path.phase_cycles -
                                      constants::GPS_L1_FREQ * path.excess_m / constants::SPEED_OF_LIGHT;
                const double frac = cycles - std::floor(cycles);
                path_states.push_back({path.excess_m / constants::SPEED_OF_LIGHT,
                                       ch.amplitude * path.gain *
                                           std::complex<double>(std::cos(2.0 * kPi * frac),
                                                                std::sin(2.0 * kPi * frac))});
            }
            if (path_states.empty()) {
                continue;
            }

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

            // Codes on a BOC(1,1) sub-carrier, relative to the message frame
            // containing sv0: `value` gives the two components, before the
            // sub-carrier, at a symbol (one code period) and chip of a frame.
            const auto addBoc = [&](double frame_s, double offset_s, int frame_symbols, int code_length, auto value) {
                const double symbol_s = frame_s / frame_symbols;
                long long frame = static_cast<long long>(std::floor((sv0 - offset_s) / frame_s));
                double rel = sv0 - offset_s - static_cast<double>(frame) * frame_s;
                for (std::size_t k = 0; k < n; ++k) {
                    if (rel >= frame_s) {
                        rel -= frame_s;
                        ++frame;
                    }
                    std::complex<double> sum(0.0, 0.0);
                    for (const auto& ps : path_states) {
                        double r = rel - ps.lag_s;
                        long long at = frame;
                        if (r < 0.0) {
                            r += frame_s;
                            --at;
                        }
                        const int symbol = std::min(static_cast<int>(r / symbol_s), frame_symbols - 1);
                        const double phase = std::clamp((r - symbol * symbol_s) * kCaChipRateHz, 0.0,
                                                        code_length - 1e-6);
                        sum += ps.weight * (value(at, static_cast<std::size_t>(symbol),
                                                  static_cast<std::size_t>(phase)) *
                                            e1Subcarrier(phase));
                    }
                    const std::complex<double> s = rot * sum;
                    buffer[k] += std::complex<float>(static_cast<float>(s.real()),
                                                     static_cast<float>(s.imag()));
                    rot *= step;
                    rel += dsv;
                }
            };
            if (isGalileoPrn(ch.prn)) {
                const int svid = l1Satellite(ch.prn).prn;
                const auto& data_code = e1bCode(svid);
                const auto& pilot_code = e1cCode(svid);
                const auto& secondary = e1SecondaryCode();
                addBoc(kInavPagePeriodS, kInavPageOffsetS, kInavSymbolsPerPage, kE1CodeLength,
                       [&](long long page, std::size_t symbol, std::size_t chip) {
                           const auto& symbols = page_symbols(ch, st, page);
                           const double data = data_code[chip] * (symbols[symbol] ? -1.0 : 1.0);
                           const double pilot =
                               pilot_code[chip] * secondary[symbol % secondary.size()];
                           return (data - pilot) * std::sqrt(0.5);
                       });
                continue;
            }
            if (isBeidouPrn(ch.prn)) {
                const int prn = l1Satellite(ch.prn).prn;
                const auto& data_code = b1cDataCode(prn);
                const auto& pilot_code = b1cPilotCode(prn);
                const auto& secondary = b1cSecondaryCode(prn);
                const double data_gain = std::sqrt(11.0 / 40.0);
                const double pilot_gain = std::sqrt(29.0 / 40.0);
                addBoc(kB1cFramePeriodS, kGpsMinusBdtS, kB1cFrameSymbols, kB1cCodeLength,
                       [&](long long frame, std::size_t symbol, std::size_t chip) {
                           const auto& symbols = frame_symbols(ch, st, frame);
                           return std::complex<double>(
                               data_gain * data_code[chip] * (symbols[symbol] ? -1.0 : 1.0),
                               pilot_gain * pilot_code[chip] * secondary[symbol]);
                       });
                continue;
            }

            // Work relative to the subframe containing sv0 to keep precision.
            const auto& code = caCode(ch.prn);
            const long long subframe = static_cast<long long>(std::floor(sv0 / kLnavSubframePeriodS));
            double rel = sv0 - static_cast<double>(subframe) * kLnavSubframePeriodS;
            long long current = subframe;
            for (std::size_t k = 0; k < n; ++k) {
                if (rel >= kLnavSubframePeriodS) {
                    rel -= kLnavSubframePeriodS;
                    ++current;
                }
                std::complex<double> sum(0.0, 0.0);
                for (const auto& ps : path_states) {
                    double r = rel - ps.lag_s;
                    long long sf = current;
                    if (r < 0.0) {
                        r += kLnavSubframePeriodS;
                        --sf;
                    }
                    const auto& bits = subframe_bits(ch, st, sf);
                    const int bit_index =
                        std::min(static_cast<int>(r / kLnavBitPeriodS), kLnavBitsPerSubframe - 1);
                    const int chip = std::min(
                        static_cast<int>(std::fmod(r, kCaCodePeriodS) * kCaChipRateHz),
                        kCaCodeLength - 1);
                    const double sign = static_cast<double>(code[static_cast<std::size_t>(chip)]) *
                                        (bits[static_cast<std::size_t>(bit_index)] ? -1.0 : 1.0);
                    sum += ps.weight * sign;
                }
                const std::complex<double> s = rot * sum;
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

AutomaticGainControl::AutomaticGainControl(double target_rms, double sample_rate_hz,
                                           double time_constant_s)
    : target_rms_(target_rms), sample_rate_hz_(sample_rate_hz), time_constant_s_(time_constant_s) {}

void AutomaticGainControl::apply(std::complex<float>* samples, std::size_t count) {
    if (count == 0) {
        return;
    }
    double sum = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        sum += std::norm(samples[i]);
    }
    const double power = sum / (2.0 * static_cast<double>(count));
    if (power_ < 0.0) {
        power_ = power;
    } else {
        const double dt = static_cast<double>(count) / sample_rate_hz_;
        power_ += (1.0 - std::exp(-dt / time_constant_s_)) * (power - power_);
    }
    gain_ = power_ > 0.0 ? target_rms_ / std::sqrt(power_) : target_rms_;
    const float g = static_cast<float>(gain_);
    for (std::size_t i = 0; i < count; ++i) {
        samples[i] *= g;
    }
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
