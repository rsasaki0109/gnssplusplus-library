// Front end of the sequential IMU/GNSS tightly-coupled pipeline: the cssrlib
// pieces upstream's run_imu_gnss_tc.py drives (rnxdec decoding,
// auto_detect_signals, sync_obs_hold, satposs, qcedit and the rover-base
// single differences), ported so the C++ pipeline sees the same measurements.

#include <libgnss++/algorithms/fgo_tc.hpp>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace libgnss::fgo_tc {

namespace {

constexpr double kClight = 299792458.0;
constexpr double kOmge = 7.2921151467e-5;

struct SysInfo {
    int sys;
    char ch;
    int sat_min;
    int prn_off;
};

// cssrlib _SAT_SYSTEMS, highest sat_min first.
constexpr SysInfo kSystems[] = {
    {IRN, 'I', 32 + 36 + 17 + 63 + 32 + 39, 0},
    {SBS, 'S', 32 + 36 + 17 + 63 + 32, 119},
    {GLO, 'R', 32 + 36 + 17 + 63, 0},
    {BDS, 'C', 32 + 36 + 17, 0},
    {QZS, 'J', 32 + 36, 192},
    {GAL, 'E', 32, 0},
    {GPS, 'G', 0, 0},
};

const SysInfo* infoOf(int sys) {
    for (const auto& s : kSystems) {
        if (s.sys == sys) return &s;
    }
    return nullptr;
}

int sysFromChar(char c) {
    for (const auto& s : kSystems) {
        if (s.ch == c) return s.sys;
    }
    return -1;
}

std::string trim(const std::string& s) {
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return {};
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

// Python-style slice line[a:b].
std::string slice(const std::string& line, std::size_t a, std::size_t b) {
    if (a >= line.size()) return {};
    return line.substr(a, std::min(b, line.size()) - a);
}

double toDouble(const std::string& s) {
    const std::string t = trim(s);
    return t.empty() ? 0.0 : std::strtod(t.c_str(), nullptr);
}

int toInt(const std::string& s) {
    const std::string t = trim(s);
    return t.empty() ? 0 : std::atoi(t.c_str());
}

GNSSTime addSeconds(const GNSSTime& t, double s) {
    GNSSTime out = t;
    out.tow += s;
    while (out.tow < 0.0) {
        out.tow += 604800.0;
        --out.week;
    }
    while (out.tow >= 604800.0) {
        out.tow -= 604800.0;
        ++out.week;
    }
    return out;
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
    Eigen::Vector3d pos;
    pos.x() = r2 > 1e-12 ? std::atan(z / std::sqrt(r2))
                         : (r.z() > 0.0 ? M_PI / 2.0 : -M_PI / 2.0);
    pos.y() = r2 > 1e-12 ? std::atan2(r.y(), r.x()) : 0.0;
    pos.z() = std::sqrt(r2 + z * z) - v;
    return pos;
}

// cssrlib geodist (Sagnac-corrected range, line-of-sight unit vector).
double geodist(const Eigen::Vector3d& rs, const Eigen::Vector3d& rr, Eigen::Vector3d& e) {
    e = rs - rr;
    const double r = e.norm();
    e /= r;
    return r + kOmge * (rs.x() * rr.y() - rs.y() * rr.x()) / kClight;
}

double elevation(const Eigen::Vector3d& pos, const Eigen::Vector3d& e) {
    const double sinp = std::sin(pos.x()), cosp = std::cos(pos.x());
    const double sinl = std::sin(pos.y()), cosl = std::cos(pos.y());
    const Eigen::Vector3d up(cosp * cosl, cosp * sinl, sinp);
    return std::asin(std::clamp(e.dot(up), -1.0, 1.0));
}

struct Column {
    char type;
    int band;
    int index;
};

std::vector<Column> columnsOf(const std::vector<std::string>& types) {
    std::vector<Column> out;
    for (int i = 0; i < static_cast<int>(types.size()); ++i) {
        const auto& t = types[i];
        if (t.size() < 2 || !std::isdigit(static_cast<unsigned char>(t[1]))) continue;
        out.push_back({t[0], t[1] - '0', i});
    }
    return out;
}

// First column of a type per band (cssrlib _group_by_band).
std::map<int, int> groupByBand(const std::vector<std::string>& types, char type) {
    std::map<int, int> out;
    for (const auto& c : columnsOf(types)) {
        if (c.type == type) out.emplace(c.band, c.index);
    }
    return out;
}

constexpr int kBandPriority[] = {1, 2, 5, 7, 6, 8, 3, 4, 9};

}  // namespace

// ── Numbering ─────────────────────────────────────────────────────────

int satFromRinex(char sys_char, int prn) {
    const int sys = sysFromChar(sys_char);
    const SysInfo* info = infoOf(sys);
    if (info == nullptr) return 0;
    if (sys == QZS) prn += 192;
    if (sys == SBS) prn += 100;
    return prn - info->prn_off + info->sat_min;
}

int satSys(int sat) {
    for (const auto& s : kSystems) {
        if (sat > s.sat_min) return s.sys;
    }
    return -1;
}

int satPrn(int sat) {
    for (const auto& s : kSystems) {
        if (sat > s.sat_min) return sat + s.prn_off - s.sat_min;
    }
    return 0;
}

std::string satId(int sat) {
    const int sys = satSys(sat);
    const SysInfo* info = infoOf(sys);
    if (info == nullptr) return "???";
    int prn = satPrn(sat);
    if (sys == QZS) prn -= 192;
    if (sys == SBS) prn -= 100;
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%c%02d", info->ch, prn);
    return buf;
}

SatelliteId toSatelliteId(int sat) {
    const int sys = satSys(sat);
    int prn = satPrn(sat);
    switch (sys) {
        case GPS: return SatelliteId(GNSSSystem::GPS, prn);
        case GAL: return SatelliteId(GNSSSystem::Galileo, prn);
        case QZS: return SatelliteId(GNSSSystem::QZSS, prn - 192);
        case BDS: return SatelliteId(GNSSSystem::BeiDou, prn);
        case GLO: return SatelliteId(GNSSSystem::GLONASS, prn);
        case SBS: return SatelliteId(GNSSSystem::SBAS, prn);
        case IRN: return SatelliteId(GNSSSystem::NavIC, prn);
        default: return SatelliteId();
    }
}

bool isBdsGeo(int sat) {
    const int prn = satPrn(sat);
    return prn <= 5 || (59 <= prn && prn <= 63);
}

double bandFrequency(int sys, int band, int k) {
    switch (sys) {
        case GPS:
        case QZS:
            if (band == 1) return 1575.42e6;
            if (band == 2) return 1227.60e6;
            if (band == 5) return 1176.45e6;
            if (sys == QZS && band == 6) return 1278.75e6;
            return 0.0;
        case GLO:
            if (band == 1) return 1602.0e6 + k * 562.5e3;
            if (band == 2) return 1246.0e6 + k * 437.5e3;
            if (band == 3) return 1202.025e6;
            if (band == 4) return 1600.995e6;
            if (band == 5) return 1248.06e6;
            return 0.0;
        case GAL:
            if (band == 1) return 1575.42e6;
            if (band == 5) return 1176.45e6;
            if (band == 6) return 1278.75e6;
            if (band == 7) return 1207.14e6;
            if (band == 8) return 1191.795e6;
            return 0.0;
        case BDS:
            if (band == 1) return 1575.42e6;
            if (band == 2) return 1561.098e6;
            if (band == 5) return 1176.45e6;
            if (band == 6) return 1268.52e6;
            if (band == 7) return 1207.14e6;
            if (band == 8) return 1191.795e6;
            return 0.0;
        default:
            return 0.0;
    }
}

GNSSTime gpsTimeFromCalendar(int year, int month, int day, int hour, int minute,
                             double second) {
    // days_from_civil (proleptic Gregorian)
    auto days = [](int y, int m, int d) {
        y -= m <= 2;
        const int era = (y >= 0 ? y : y - 399) / 400;
        const int yoe = y - era * 400;
        const int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
        const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        return era * 146097 + doe - 719468;
    };
    const long dd = days(year, month, day) - days(1980, 1, 6);
    const int week = static_cast<int>(dd / 7);
    const double tow = static_cast<double>(dd % 7) * 86400.0 + hour * 3600.0 +
                       minute * 60.0 + second;
    return GNSSTime(week, tow);
}

// ── RINEX observations ────────────────────────────────────────────────

const SatObs* ObsEpoch::find(int sat) const {
    for (const auto& s : sats) {
        if (s.sat == sat) return &s;
    }
    return nullptr;
}

bool RinexObsReader::open(const std::string& path) {
    in_.open(path);
    if (!in_) return false;
    header_ = ObsHeader{};
    std::string line;
    while (std::getline(in_, line)) {
        const std::string label = slice(line, 60, 80);
        if (slice(line, 60, 73) == "END OF HEADER") break;
        if (label.rfind("RINEX VERSION / TYPE", 0) == 0) {
            header_.version = toDouble(slice(line, 4, 10));
            if (header_.version < 3.02) return false;
        } else if (label.rfind("APPROX POSITION XYZ", 0) == 0) {
            header_.approx_position = Eigen::Vector3d(toDouble(slice(line, 0, 14)),
                                                      toDouble(slice(line, 14, 28)),
                                                      toDouble(slice(line, 28, 42)));
        } else if (label.rfind("SYS / # / OBS TYPES", 0) == 0) {
            const int sys = sysFromChar(line.empty() ? ' ' : line[0]);
            const int nsig = toInt(slice(line, 3, 6));
            std::vector<std::string> sigs;
            auto split = [&sigs](const std::string& s) {
                std::istringstream ss(s);
                std::string tok;
                while (ss >> tok) sigs.push_back(tok);
            };
            split(slice(line, 7, 60));
            while (static_cast<int>(sigs.size()) < nsig && std::getline(in_, line)) {
                split(slice(line, 7, 60));
            }
            if (sys >= 0) header_.obs_types[sys] = sigs;
        } else if (label.find("GLONASS SLOT / FRQ #") != std::string::npos) {
            const int nsat = toInt(slice(line, 0, 3));
            for (int i = 0; i < nsat; ++i) {
                if (i > 0 && i % 8 == 0 && !std::getline(in_, line)) break;
                const int j = i % 8;
                const std::string id = slice(line, 4 + 7 * j, 7 + 7 * j);
                if (id.size() < 3) continue;
                const int sat = satFromRinex(id[0], toInt(id.substr(1)));
                header_.glonass_channels[sat] = toInt(slice(line, 8 + 7 * j, 10 + 7 * j));
            }
        }
    }
    return true;
}

bool RinexObsReader::next(ObsEpoch& epoch) {
    std::string line;
    while (std::getline(in_, line)) {
        if (line.empty() || line[0] != '>') continue;
        const int nsat = toInt(slice(line, 32, 35));
        const int flag = line.size() > 31 && std::isdigit(static_cast<unsigned char>(line[31]))
                             ? line[31] - '0'
                             : 0;
        if (flag >= 2) {
            for (int i = 0; i < nsat && std::getline(in_, line); ++i) {
            }
            continue;
        }
        epoch.time = gpsTimeFromCalendar(toInt(slice(line, 2, 6)), toInt(slice(line, 7, 9)),
                                         toInt(slice(line, 10, 12)), toInt(slice(line, 13, 15)),
                                         toInt(slice(line, 16, 18)), toDouble(slice(line, 19, 29)));
        epoch.sats.clear();
        for (int n = 0; n < nsat && std::getline(in_, line); ++n) {
            if (line.size() < 3) continue;
            const int sys = sysFromChar(line[0]);
            const auto types = header_.obs_types.find(sys);
            const auto sel = selection_.find(sys);
            if (types == header_.obs_types.end() || sel == selection_.end()) continue;
            SatObs so;
            so.sat = satFromRinex(line[0], toInt(slice(line, 1, 3)));
            const auto& sigs = sel->second;
            auto field = [&line](int i, int* lli) {
                const double v = toDouble(slice(line, 16 * i + 3, 16 * i + 17));
                if (lli != nullptr) {
                    const std::size_t p = 16 * static_cast<std::size_t>(i) + 17;
                    *lli = (p < line.size() && std::isdigit(static_cast<unsigned char>(line[p])))
                               ? ((line[p] - '0') & 3)
                               : 0;
                }
                return v;
            };
            for (int f = 0; f < kNumFreq; ++f) {
                if (f < static_cast<int>(sigs.code.size()) && sigs.code[f] >= 0) {
                    so.P[f] = field(sigs.code[f], nullptr);
                }
                if (f < static_cast<int>(sigs.phase.size()) && sigs.phase[f] >= 0) {
                    so.L[f] = field(sigs.phase[f], &so.lli[f]);
                }
                if (f < static_cast<int>(sigs.snr.size()) && sigs.snr[f] >= 0) {
                    so.S[f] = field(sigs.snr[f], nullptr);
                }
                if (f < static_cast<int>(sigs.doppler.size()) && sigs.doppler[f] >= 0) {
                    so.D[f] = field(sigs.doppler[f], nullptr);
                }
            }
            epoch.sats.push_back(so);
        }
        return true;
    }
    return false;
}

std::pair<SignalSelection, SignalSelection> autoDetectSignals(
    const ObsHeader& rover, const ObsHeader& base, int max_freq,
    const std::vector<int>& systems) {
    std::set<int> wanted(systems.begin(), systems.end());
    SignalSelection rov_sel, base_sel;
    for (int sys : wanted) {  // std::set iterates sorted
        const auto rt = rover.obs_types.find(sys);
        const auto bt = base.obs_types.find(sys);
        if (rt == rover.obs_types.end() || bt == base.obs_types.end()) continue;
        constexpr char kRequired[] = {'C', 'L', 'S'};
        std::map<char, std::map<int, int>> rov_by, base_by;
        for (char t : kRequired) {
            rov_by[t] = groupByBand(rt->second, t);
            base_by[t] = groupByBand(bt->second, t);
        }
        std::set<int> common;
        for (const auto& [band, _] : rov_by['C']) common.insert(band);
        for (char t : kRequired) {
            for (auto* by : {&rov_by, &base_by}) {
                std::set<int> keep;
                for (int b : common) {
                    if ((*by)[t].count(b)) keep.insert(b);
                }
                common = keep;
            }
        }
        if (common.empty()) continue;
        std::vector<int> ordered;
        for (int b : kBandPriority) {
            if (common.count(b)) ordered.push_back(b);
        }
        for (int b : common) {
            if (std::find(ordered.begin(), ordered.end(), b) == ordered.end()) {
                ordered.push_back(b);
            }
        }
        if (static_cast<int>(ordered.size()) > max_freq) ordered.resize(max_freq);
        SystemSignals rs, bs;
        for (int band : ordered) {
            rs.bands.push_back(band);
            bs.bands.push_back(band);
            rs.code.push_back(rov_by['C'][band]);
            rs.phase.push_back(rov_by['L'][band]);
            rs.snr.push_back(rov_by['S'][band]);
            rs.snr_type.push_back(rt->second[rov_by['S'][band]]);
            bs.snr_type.push_back(bt->second[base_by['S'][band]]);
            bs.code.push_back(base_by['C'][band]);
            bs.phase.push_back(base_by['L'][band]);
            bs.snr.push_back(base_by['S'][band]);
        }
        // Rover Doppler on the picked bands; the dict comprehension upstream
        // keeps the last Doppler column of a band.
        std::map<int, int> rov_d;
        for (const auto& c : columnsOf(rt->second)) {
            if (c.type == 'D') rov_d[c.band] = c.index;
        }
        for (int band : ordered) {
            const auto it = rov_d.find(band);
            if (it != rov_d.end()) rs.doppler.push_back(it->second);
        }
        rov_sel[sys] = rs;
        base_sel[sys] = bs;
    }
    return {rov_sel, base_sel};
}

std::vector<double> slotWavelengths(const SignalSelection& signals, int sat,
                                    const std::map<int, int>& glonass_channels) {
    const int sys = satSys(sat);
    const auto it = signals.find(sys);
    if (it == signals.end()) return {};
    int k = 0;
    if (sys == GLO) {
        const auto ch = glonass_channels.find(sat);
        k = ch == glonass_channels.end() ? 0 : ch->second;
    }
    std::vector<double> lams;
    for (int band : it->second.bands) {
        const double f = bandFrequency(sys, band, k);
        lams.push_back(f > 0.0 ? kClight / f : 0.0);
    }
    return lams;
}

// ── sync_obs_hold ─────────────────────────────────────────────────────

SyncObsHold::SyncObsHold(ObsReader& rover, ObsReader& base, double maxage, double dt_fill,
                         Pairing pairing, double base_wait_s)
    : pairing_(pairing),
      base_wait_s_(base_wait_s),
      rover_(rover),
      base_(base),
      maxage_(maxage),
      dt_fill_(dt_fill) {
    if (pairing_ == Pairing::Causal) return;
    ObsEpoch e;
    if (base_.next(e)) {
        base_curr_ = e;
        if (base_.next(e)) base_next_ = e;
    }
}

bool SyncObsHold::next(ObsEpoch& rover, const ObsEpoch*& base) {
    if (!have_pending_) {
        const long dropped_before = rover_.dropped();
        if (!rover_.next(pending_)) return false;
        have_pending_ = true;
        // Epochs a live source skipped to catch up are not filled: filling
        // would spend the updates the skip saved.
        if (rover_.dropped() != dropped_before) prev_t_.reset();
        if (dt_fill_ > 0.0 && prev_t_) {
            fill_t_ = addSeconds(*prev_t_, dt_fill_);
        } else {
            fill_t_.reset();
        }
    }
    if (fill_t_ && (pending_.time - *fill_t_) > 0.5 * dt_fill_) {
        rover = ObsEpoch{};
        rover.time = *fill_t_;
        base = nullptr;
        fill_t_ = addSeconds(*fill_t_, dt_fill_);
        return true;
    }
    have_pending_ = false;
    prev_t_ = pending_.time;
    rover = pending_;
    last_base_wait_ = 0.0;

    if (pairing_ == Pairing::Causal) {
        absorbCausal(rover.time);
    }
    while (pairing_ == Pairing::Nearest && base_next_) {
        if (!base_curr_) {
            base_curr_ = base_next_;
            ObsEpoch e;
            if (base_.next(e)) base_next_ = e; else base_next_.reset();
            continue;
        }
        const double dt_curr = std::abs(rover.time - base_curr_->time);
        const double dt_next = std::abs(rover.time - base_next_->time);
        if (dt_next < dt_curr) {
            base_curr_ = base_next_;
            ObsEpoch e;
            if (base_.next(e)) base_next_ = e; else base_next_.reset();
        } else {
            break;
        }
    }
    if (!base_curr_) {
        base = nullptr;
        return true;
    }
    const double dt = rover.time - base_curr_->time;
    base = std::abs(dt) <= maxage_ ? &*base_curr_ : nullptr;
    return true;
}

void SyncObsHold::absorbCausal(const GNSSTime& t) {
    constexpr double kEps = 1e-3;
    const auto t0 = std::chrono::steady_clock::now();
    std::optional<std::chrono::steady_clock::time_point> deadline;
    while (true) {
        // base_next_ holds the one base epoch read past the rover epoch.
        if (base_next_) {
            if (base_next_->time - t > kEps) break;
            if (base_curr_) {
                const double dt = base_next_->time - base_curr_->time;
                if (dt > kEps) base_dt_ = base_dt_ > 0.0 ? std::min(base_dt_, dt) : dt;
            }
            base_curr_ = std::move(base_next_);
            base_next_.reset();
            continue;
        }
        if (base_ended_) break;
        // Wait only for a base epoch due by `t` (or while its interval is unknown).
        const bool due = !base_curr_ || base_dt_ <= 0.0 ||
                         (t - base_curr_->time) >= base_dt_ - kEps;
        double timeout = 0.0;
        if (due) {
            if (!deadline) {
                deadline = t0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    std::chrono::duration<double>(base_wait_s_));
            }
            timeout = std::max(0.0, std::chrono::duration<double>(
                                        *deadline - std::chrono::steady_clock::now())
                                        .count());
        }
        ObsEpoch e;
        const ObsReader::Poll r = base_.poll(e, timeout);
        if (r == ObsReader::Poll::Epoch) {
            base_next_ = std::move(e);
        } else if (r == ObsReader::Poll::End) {
            base_ended_ = true;
        } else {
            break;
        }
    }
    last_base_wait_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

// ── IMU ───────────────────────────────────────────────────────────────

bool loadImuCsv(const std::string& path, ImuSeries& imu) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    std::getline(in, line);  // header
    imu = ImuSeries{};
    constexpr double kDeg = M_PI / 180.0;
    while (std::getline(in, line)) {
        if (trim(line).empty()) continue;
        std::vector<double> v;
        std::stringstream ss(line);
        std::string tok;
        while (std::getline(ss, tok, ',')) v.push_back(std::strtod(tok.c_str(), nullptr));
        if (v.size() < 8) continue;
        imu.tow.push_back(v[0]);
        imu.acc.emplace_back(v[2], v[3], v[4]);
        imu.gyro.emplace_back(v[5] * kDeg, v[6] * kDeg, v[7] * kDeg);
    }
    return !imu.tow.empty();
}

// ── satposs / qcedit / single differences ─────────────────────────────

SatStates satPositions(const ObsEpoch& epoch, const NavigationData& nav,
                       std::map<int, int>& glonass_channels) {
    const std::size_t n = epoch.sats.size();
    SatStates st;
    st.pos.assign(n, Eigen::Vector3d::Zero());
    st.vel.assign(n, Eigen::Vector3d::Zero());
    st.clk.assign(n, 0.0);
    st.svh.assign(n, 0);
    st.valid.assign(n, false);
    for (std::size_t i = 0; i < n; ++i) {
        const SatObs& so = epoch.sats[i];
        double pr = 0.0;
        for (double p : so.P) {
            if (p != 0.0) {
                pr = p;
                break;
            }
        }
        if (pr == 0.0) continue;
        const GNSSTime t = addSeconds(epoch.time, -pr / kClight);
        const SatelliteId id = toSatelliteId(so.sat);
        const Ephemeris* eph = nav.getEphemeris(id, t);
        if (eph == nullptr) {
            st.svh[i] = 1;
            continue;
        }
        st.svh[i] = eph->health;
        if (satSys(so.sat) == QZS) st.svh[i] &= 0xEE;  // L1C/A, L1C/B health bits
        if (satSys(so.sat) == GLO && !glonass_channels.count(so.sat)) {
            glonass_channels[so.sat] = eph->glonass_frequency_channel;
        }
        Eigen::Vector3d p, v;
        double clk = 0.0, drift = 0.0;
        if (!eph->calculateSatelliteState(t, p, v, clk, drift)) continue;
        const GNSSTime tt = addSeconds(t, -clk);
        if (!eph->calculateSatelliteState(tt, p, v, clk, drift)) continue;
        st.pos[i] = p;
        st.vel[i] = v;
        st.clk[i] = clk;
        st.valid[i] = true;
        ++st.nsat;
    }
    return st;
}

std::vector<int> qcEdit(const ObsEpoch& epoch, const SatStates& states,
                        const Eigen::Vector3d& receiver, const SignalSelection& signals,
                        const QcConfig& config, ReceiverQc& qc) {
    for (auto& row : qc.edt) row.fill(0);
    const Eigen::Vector3d pos = ecef2pos(receiver);
    std::vector<std::pair<int, std::size_t>> order;
    for (std::size_t j = 0; j < epoch.sats.size(); ++j) order.emplace_back(epoch.sats[j].sat, j);
    std::sort(order.begin(), order.end());
    std::vector<bool> seen_sat(kMaxSat + 1, false);
    std::vector<int> admitted;
    for (const auto& [sat, j] : order) {
        if (sat < 1 || sat > kMaxSat || seen_sat[sat]) continue;
        seen_sat[sat] = true;
        auto& edt = qc.edt[sat - 1];
        if (!states.valid[j] || states.svh[j] > 0) {
            edt.fill(1);
            continue;
        }
        Eigen::Vector3d e;
        geodist(states.pos[j], receiver, e);
        const double el = elevation(pos, e);
        qc.el[sat - 1] = el;
        if (el < config.elmin) {
            edt.fill(1);
            continue;
        }
        const auto sig = signals.find(satSys(sat));
        const int n_cp = sig == signals.end() ? 0 : static_cast<int>(sig->second.phase.size());
        const int n_pr = sig == signals.end() ? 0 : static_cast<int>(sig->second.code.size());
        const SatObs& so = epoch.sats[j];
        for (int f = 0; f < kNumFreq; ++f) {
            if (so.L[f] != 0.0 && so.P[f] != 0.0) qc.band_seen[sat - 1][f] = true;
        }
        for (int f = 0; f < kNumFreq; ++f) {
            if (f >= n_cp) {
                edt[f] = 1;
                continue;
            }
            if (so.P[f] == 0.0 || so.L[f] == 0.0) {
                edt[f] = 1;
                continue;
            }
            const bool gps_py = satSys(sat) == GPS && f < static_cast<int>(sig->second.snr_type.size()) &&
                                (sig->second.snr_type[f] == "S1W" || sig->second.snr_type[f] == "S2W");
            if (so.S[f] < (gps_py ? config.cnr_min_gpy : config.cnr_min)) edt[f] = 1;
        }
        const int nf_sys = std::min({kNumFreq, n_cp, n_pr});
        if (nf_sys <= 0) {
            edt.fill(1);
            continue;
        }
        bool any_judged = false, judged_bad = false;
        for (int f = 0; f < nf_sys; ++f) {
            if (!qc.band_seen[sat - 1][f]) {
                edt[f] = 1;
                continue;
            }
            any_judged = true;
            if (edt[f] > 0) judged_bad = true;
        }
        if (!any_judged || judged_bad) {
            edt.fill(1);
            continue;
        }
        admitted.push_back(sat);
    }
    return admitted;
}

std::optional<DdMeasurements> prepareDoubleDifferences(
    const ObsEpoch& rover, const ObsEpoch& base, const NavigationData& nav,
    const Eigen::Vector3d& rover_position, const Eigen::Vector3d& base_position,
    const SignalSelection& rover_signals, const SignalSelection& base_signals,
    const QcConfig& config, ReceiverQc& rover_qc, ReceiverQc& base_qc,
    std::map<int, int>& glonass_channels) {
    if (rover.sats.empty() || base.sats.empty()) return std::nullopt;
    DdMeasurements m;
    m.rover = satPositions(rover, nav, glonass_channels);
    if (m.rover.nsat < 4) return std::nullopt;
    m.base = satPositions(base, nav, glonass_channels);

    const auto ed_r = qcEdit(base, m.base, base_position, base_signals, config, base_qc);
    const auto ed_u = qcEdit(rover, m.rover, rover_position, rover_signals, config, rover_qc);
    std::vector<int> common;
    std::set_intersection(ed_u.begin(), ed_u.end(), ed_r.begin(), ed_r.end(),
                          std::back_inserter(common));
    if (common.size() < 4) return std::nullopt;

    auto rowOf = [](const ObsEpoch& e, int sat) {
        for (std::size_t j = 0; j < e.sats.size(); ++j) {
            if (e.sats[j].sat == sat) return static_cast<int>(j);
        }
        return -1;
    };
    for (int sat : common) {
        const int iu = rowOf(rover, sat), ir = rowOf(base, sat);
        const SatObs& u = rover.sats[iu];
        const SatObs& b = base.sats[ir];
        std::array<double, kNumFreq> sdP{}, sdL{};
        for (int f = 0; f < kNumFreq; ++f) {
            const bool ru = rover_qc.edt[sat - 1][f] > 0;
            const bool rb = base_qc.edt[sat - 1][f] > 0;
            const double Lu = ru ? 0.0 : u.L[f], Pu = ru ? 0.0 : u.P[f];
            const double Lb = rb ? 0.0 : b.L[f], Pb = rb ? 0.0 : b.P[f];
            sdL[f] = (Lu != 0.0 && Lb != 0.0) ? Lu - Lb : 0.0;
            sdP[f] = (Pu != 0.0 && Pb != 0.0) ? Pu - Pb : 0.0;
        }
        m.sat.push_back(sat);
        m.iu.push_back(iu);
        m.ir.push_back(ir);
        m.el.push_back(rover_qc.el[sat - 1]);
        m.sd_P.push_back(sdP);
        m.sd_L.push_back(sdL);
    }
    return m;
}

}  // namespace libgnss::fgo_tc
