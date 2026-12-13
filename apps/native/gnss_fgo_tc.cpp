// gnss_fgo_tc: sequential IMU/GNSS tightly-coupled factor-graph positioning.
//
// The C++ counterpart of inuex35/tightly-coupled-gnss-imu-fgo's
// examples/run_imu_gnss_tc.py: the same inputs, the same signal choice and
// rover/base synchronisation, the same per-epoch log line and summary metrics
// (3D error over all epochs).  See libgnss++/algorithms/fgo_tc.hpp.

#include <libgnss++/algorithms/fgo_tc.hpp>
#include <libgnss++/io/rinex.hpp>
#include <libgnss++/models/city_model.hpp>
#include <libgnss++/algorithms/road_height_map.hpp>
#include <libgnss++/core/coordinates.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace tc = libgnss::fgo_tc;

namespace {

std::atomic<bool> g_stop{false};
tc::RtcmObsReader* g_live_readers[2] = {nullptr, nullptr};

extern "C" void onInterrupt(int) {
    g_stop.store(true);
    for (auto* r : g_live_readers) {
        if (r) r->requestStop();
    }
}

void usage() {
    std::cerr
        << "usage: gnss_fgo_tc <rover.obs> <base.obs> <nav> <imu.csv> [reference.csv]\n"
           "                   [--lever x,y,z] [--max-epochs N] [--base-maxage S]\n"
           "                   [--armode 0|1|2] [--elmin DEG] [--cnr-min DBHZ]\n"
           "                   [--out epochs.csv] [--dump-fixed fixed.csv] [--quiet]\n"
           "                   [--batch | --hybrid] [--batch-screen CYC] [--batch-seed fixed.csv]\n"
           "                   [--batch-gnss-seed]\n"
           "                   [--dump-frontend prefix] [--city-model gml lat lon h]\n"
           "                   [--city-nlos-scale S] [--geoid-height M] [--zupt]\n"
           "                   [--road-height-map csv [--road-height-offset-m H]\n"
           "                    [--road-height-sigma-m S]]\n"
           "                   [--rtcm [--gps-week W] [--warmup-epochs N]]\n"
           "                   [--start-tow T] [--no-recover] [--monitor-dist M]\n"
           "                   [--max-imu-gap S] [--moving-init-speed V] [--timing]\n"
           "                   [--base-sync nearest|causal] [--base-wait S] [--reconnect]\n"
           "                   [--max-lag S]\n"
           "Sequential IMU/GNSS tightly-coupled FGO (CombinedImuFactor + DD pseudorange/\n"
           "carrier phase with lever arm + SD Doppler + NHC, fixed-lag smoother, LAMBDA).\n"
           "The IMU CSV is tow, -, acc xyz [m/s^2], gyro xyz [deg/s] in body FLU.\n"
           "The reference CSV (PPC format) is optional and only used for the error log.\n"
           "--batch runs the whole-run batch pipeline instead (GNSS-only batch, TC float,\n"
           "LAMBDA on per-epoch arc covariances, TC fix, per-epoch FIX validation).\n"
           "--batch-seed enters the fixed DD integers a sequential run wrote with\n"
           "--dump-fixed before the batch LAMBDA candidates; --hybrid runs both in one\n"
           "call (sequential pass, then the seeded batch; --out gets the batch CSV).\n"
           "--batch-gnss-seed also enters the GNSS-only stage's integer relations\n"
           "(after the sequential seeds, before the TC LAMBDA candidates).\n"
           "--city-model <gml> <lat> <lon> <h> (with --hybrid) scales the sigma of DD rows\n"
           "whose target satellite has no line of sight from the sequential position\n"
           "through PLATEAU LOD1 walls by --city-nlos-scale (default 10); the origin is\n"
           "ellipsoidal, --geoid-height (default 36.7 m) converts the model heights.\n"
           "--zupt (with --hybrid) adds zero-velocity and zero-motion factors to the batch\n"
           "at epochs where the sequential speed stays below 0.05 m/s for +-1 s.\n"
           "--road-height-map (with --hybrid) adds an antenna height prior at the road\n"
           "height (lat_deg,lon_deg,height_m CSV, ellipsoidal) under each sequential\n"
           "position; offset and sigma default to the median and max(1.4826 MAD, 0.1 m)\n"
           "of (height - road) over the sequential FIX epochs.\n"
           "--rtcm takes the rover and base as RTCM 3 sources (file, tcp://host:port,\n"
           "serial://dev:baud or ntrip://user:pass@host:port/mount) and solves epoch by\n"
           "epoch as they arrive (sequential pass only). <nav> is a RINEX navigation file\n"
           "or the word rtcm for the ephemerides in the streams; the IMU CSV is read as it\n"
           "is needed (\"-\" reads standard input). --gps-week dates the MSM epochs (by\n"
           "default the week of the first GPS ephemeris in the streams); the observation\n"
           "types come from the first --warmup-epochs epochs of each stream (default 10).\n"
           "On the same data the solution matches the RINEX input from gnss_convert.\n"
           "The sequential pass restarts itself when it fails (not upstream): an update\n"
           "that throws, an IMU gap over --max-imu-gap (default 0.5 s), an implausible\n"
           "state, 5 non-fixed epochs over 5 m/s from the Doppler velocity, or 25 non-\n"
           "fixed epochs farther than max(--monitor-dist (default 100 m), 5 sigma) from a\n"
           "robust DD code position; when the DD rows return after over 5 s of IMU-only\n"
           "dead reckoning it restarts from the dead-reckoned state. A start while\n"
           "moving faster than --moving-init-speed (default 2 m/s; 0 = off) takes the\n"
           "Doppler velocity and heading. --no-recover runs upstream's behaviour\n"
           "(no monitor, no restart, upstream initialisation). --start-tow skips the\n"
           "rover epochs before T. --out adds status (FIX, FLOAT, DR = IMU only, WAIT,\n"
           "SKIP, FAIL), code_dist, vel_dist (from the Doppler velocity) and reinit (the\n"
           "reason of a restart) columns.\n"
           "--base-sync picks the base epoch for each rover epoch: nearest (cssrlib, the\n"
           "default for files; may be a later base epoch, which a live run has to wait\n"
           "for) or causal (the latest base epoch at or before the rover epoch, the\n"
           "default when the base is a tcp/ntrip/serial stream). Causal pairing waits at\n"
           "most --base-wait seconds (default 0.3) for a base epoch that is due.\n"
           "Live streams are decoded on background threads; --reconnect re-opens a\n"
           "dropped or silent (5 s) tcp/ntrip connection and runs until interrupted\n"
           "(Ctrl-C ends a live run and prints the summary). A live rover that falls\n"
           "more than --max-lag seconds behind (default 1; 0 = never) skips to the\n"
           "newest epochs; the skipped ones are filled as IMU-only epochs.\n"
           "--timing adds proc_ms (wall time of the epoch's solver update) and\n"
           "base_wait_ms (wall time spent waiting for the base epoch) columns to --out\n"
           "and prints their percentiles against the epoch interval.\n";
}

bool parseVec3(const std::string& s, Eigen::Vector3d& v) {
    std::stringstream ss(s);
    std::string tok;
    std::vector<double> vals;
    while (std::getline(ss, tok, ',')) vals.push_back(std::strtod(tok.c_str(), nullptr));
    if (vals.size() == 1) vals = {vals[0], vals[0], vals[0]};
    if (vals.size() != 3) return false;
    v = Eigen::Vector3d(vals[0], vals[1], vals[2]);
    return true;
}

struct RefRow {
    double tow;
    Eigen::Vector3d ecef;
    Eigen::Vector3d vel;
};

std::vector<RefRow> loadReference(const std::string& path) {
    std::vector<RefRow> rows;
    std::ifstream in(path);
    std::string line;
    if (!std::getline(in, line)) return rows;
    std::vector<std::string> head;
    {
        std::stringstream ss(line);
        std::string tok;
        while (std::getline(ss, tok, ',')) head.push_back(tok);
    }
    auto col = [&head](const std::string& name) {
        const auto it = std::find(head.begin(), head.end(), name);
        return it == head.end() ? -1 : static_cast<int>(it - head.begin());
    };
    const int ct = col("GPS TOW (s)"), cx = col("ECEF X (m)"), cy = col("ECEF Y (m)"),
              cz = col("ECEF Z (m)"), ce = col("East Velocity (m/s)"),
              cn = col("North Velocity (m/s)"), cu = col("Up Velocity (m/s)");
    if (ct < 0 || cx < 0 || cy < 0 || cz < 0) return rows;
    while (std::getline(in, line)) {
        std::vector<double> v;
        std::stringstream ss(line);
        std::string tok;
        while (std::getline(ss, tok, ',')) v.push_back(std::strtod(tok.c_str(), nullptr));
        if (static_cast<int>(v.size()) <= std::max({ct, cx, cy, cz})) continue;
        RefRow r{v[ct], {v[cx], v[cy], v[cz]}, Eigen::Vector3d::Zero()};
        if (ce >= 0 && cn >= 0 && cu >= 0 && static_cast<int>(v.size()) > std::max({ce, cn, cu})) {
            r.vel = {v[ce], v[cn], v[cu]};
        }
        rows.push_back(r);
    }
    return rows;
}

Eigen::Vector3d ecefToEnu(const Eigen::Vector3d& ref, const Eigen::Vector3d& d) {
    const double a = 6378137.0, f = 1.0 / 298.257223563, e2 = f * (2 - f);
    const double p = std::hypot(ref.x(), ref.y());
    double lat = std::atan2(ref.z(), p * (1 - e2));
    for (int i = 0; i < 5; ++i) {
        const double n = a / std::sqrt(1 - e2 * std::sin(lat) * std::sin(lat));
        const double h = p / std::cos(lat) - n;
        lat = std::atan2(ref.z(), p * (1 - e2 * n / (n + h)));
    }
    const double lon = std::atan2(ref.y(), ref.x());
    const double sl = std::sin(lat), cl = std::cos(lat), sn = std::sin(lon), cn = std::cos(lon);
    return {-sn * d.x() + cn * d.y(), -sl * cn * d.x() - sl * sn * d.y() + cl * d.z(),
            cl * cn * d.x() + cl * sn * d.y() + sl * d.z()};
}

void printBatchSummary(const char* name, const std::vector<Eigen::Vector3d>& est,
                       const std::vector<Eigen::Vector3d>& truth, const std::vector<int>* mask,
                       int want) {
    std::vector<double> e;
    for (std::size_t k = 0; k < est.size(); ++k) {
        if (mask && (*mask)[k] != want) continue;
        const double v = (est[k] - truth[k]).norm();
        if (std::isfinite(v)) e.push_back(v);
    }
    if (e.empty()) {
        std::printf("%-10s: no epochs\n", name);
        return;
    }
    double ss = 0, mx = 0;
    std::size_t n50 = 0, n3 = 0;
    for (double v : e) {
        ss += v * v;
        mx = std::max(mx, v);
        n50 += v < 0.5;
        n3 += v < 3.0;
    }
    std::vector<double> s = e;
    std::sort(s.begin(), s.end());
    const std::size_t n = s.size();
    const double med = n % 2 ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
    std::printf("%-10s: n=%6zu RMS %7.3f m  median %6.3f m  <0.5 m %5.1f%%  <3 m %5.1f%%  max %7.2f m\n",
                name, n, std::sqrt(ss / n), med, 100.0 * n50 / n, 100.0 * n3 / n, mx);
}

void dumpFrontend(const std::string& prefix, const tc::BatchMeasurements& m) {
    auto rows = [](const std::string& path, const std::vector<tc::BatchDdRow>& v) {
        std::ofstream o(path);
        o.precision(17);
        o << "epoch,freq,lam_ref,lam_tgt,dch,weight,arc_ref,arc_tgt,pr_rr,pr_br,pr_rt,pr_bt,"
             "cp_rr,cp_br,cp_rt,cp_bt,sat_rr_x,sat_rt_x,sat_br_x,sat_bt_x,sat_ref,sat_tgt\n";
        for (const auto& r : v) {
            o << r.epoch << ',' << r.freq << ',' << r.lam_ref << ',' << r.lam_tgt << ',' << r.dch
              << ',' << r.weight << ',' << r.arc_ref << ',' << r.arc_tgt;
            for (double x : r.pr) o << ',' << x;
            for (double x : r.cp) o << ',' << x;
            for (const auto& p : r.sat) o << ',' << p.x();
            o << ',' << r.sat_ref << ',' << r.sat_tgt << '\n';
        }
    };
    rows(prefix + "_rows.csv", m.rows);
    rows(prefix + "_pr_rows.csv", m.pr_rows);
    rows(prefix + "_glo_cp_rows.csv", m.glo_cp_rows);
    std::ofstream o(prefix + "_dop.csv");
    o.precision(17);
    o << "epoch,sat,hz,lam,el,px,py,pz,vx,vy,vz,snr\n";
    for (const auto& d : m.dop) {
        o << d.epoch << ',' << d.sat << ',' << d.hz << ',' << d.lam << ',' << d.el << ','
          << d.pos.x() << ',' << d.pos.y() << ',' << d.pos.z() << ',' << d.vel.x() << ','
          << d.vel.y() << ',' << d.vel.z() << ',' << d.snr << '\n';
    }
    std::ofstream t(prefix + "_tow.csv");
    t.precision(17);
    for (double x : m.tow) t << x << '\n';
}

/// --city-model: PLATEAU LOD1 walls for the --hybrid NLOS down-weighting.
struct CityOptions {
    std::string path;
    double lat = 0.0, lon = 0.0, h = 0.0;
    double geoid = 36.7;
    double scale = 10.0;  ///< sigma multiplier of a DD row with an NLOS satellite
};

/// Scale the sigma of every DD row whose target satellite has no line of
/// sight through the city model from the position `pos_of`
/// gives for its epoch (epochs without a position are left alone).
void applyCityNlos(tc::BatchMeasurements& meas, const libgnss::models::CityModel& city,
                   const std::map<long, Eigen::Vector3d>& pos_of, double scale,
                   const std::string& dump_path) {
    std::vector<const Eigen::Vector3d*> pos(meas.tow.size(), nullptr);
    for (std::size_t k = 0; k < meas.tow.size(); ++k) {
        const auto it = pos_of.find(std::lround(meas.tow[k] * 10));
        if (it != pos_of.end()) pos[k] = &it->second;
    }
    std::map<std::pair<int, int>, bool> los;  // (epoch, sat)
    auto visible = [&](int k, int sat, const Eigen::Vector3d& sat_ecef) {
        const auto key = std::make_pair(k, sat);
        const auto it = los.find(key);
        if (it != los.end()) return it->second;
        const Eigen::Vector3d p = city.toEnu(*pos[k]);
        const Eigen::Vector3d d = (city.toEnu(sat_ecef) - p).normalized();
        const bool v = city.lineOfSight(p, d);
        los.emplace(key, v);
        return v;
    };
    long n_rows = 0, n_nlos = 0;
    for (auto* rows : {&meas.rows, &meas.pr_rows, &meas.glo_cp_rows}) {
        for (tc::BatchDdRow& r : *rows) {
            if (r.epoch < 0 || r.epoch >= static_cast<int>(pos.size()) || !pos[r.epoch]) continue;
            ++n_rows;
            // Only the target: the reference satellite's error is common to every
            // row of its group, and the reference is the strongest satellite,
            // whose NLOS flag rarely shows in its residuals.
            if (!visible(r.epoch, r.sat_tgt, r.sat[1])) {
                r.weight *= scale;
                ++n_nlos;
            }
        }
    }
    long sats_nlos = 0;
    for (const auto& [k, v] : los) sats_nlos += !v;
    if (!dump_path.empty()) {
        std::ofstream out(dump_path);
        out << "epoch,sat,los\n";
        for (const auto& [k, v] : los) out << k.first << ',' << k.second << ',' << int(v) << '\n';
    }
    std::printf("city model: %ld of %zu satellite-epochs without line of sight, %ld of %ld DD "
                "rows scaled by %g\n",
                sats_nlos, los.size(), n_nlos, n_rows, scale);
    std::fflush(stdout);
}

/// --road-height-map: antenna height priors at the sequential positions.
struct RoadOptions {
    std::string path;
    double offset = NAN;  ///< antenna height above the road; NaN = from sequential FIX
    double sigma = NAN;   ///< NaN = max(1.4826 MAD, 0.10) from sequential FIX
    double radius = 1.5;
    double horiz_sigma = 0.5;  ///< horizontal uncertainty folded in through the slope
};

std::vector<tc::BatchConfig::HeightPrior> roadHeightPriors(
    const RoadOptions& opt, const std::map<long, Eigen::Vector3d>& pos_of,
    const std::set<long>& fixed) {
    const auto map = libgnss::road_height::loadRoadHeightCsv(opt.path);
    struct Hit {
        long key;
        double lat, lon, h, road;
        Eigen::Vector2d grad;
    };
    std::vector<Hit> hits;
    for (const auto& [key, ecef] : pos_of) {
        const auto surf = libgnss::road_height::lookupRoadSurface(map, ecef, opt.radius);
        if (!surf) continue;
        Hit h{key, 0, 0, 0, surf->height_m, surf->gradient};
        libgnss::ecef2geodetic(ecef, h.lat, h.lon, h.h);
        hits.push_back(h);
    }
    double offset = opt.offset, sigma = opt.sigma;
    std::vector<double> res;
    for (const Hit& h : hits) {
        if (fixed.count(h.key)) res.push_back(h.h - h.road);
    }
    if (!std::isfinite(offset) || !std::isfinite(sigma)) {
        if (res.empty()) {
            std::printf("road height: no sequential FIX epoch on the map, prior off\n");
            return {};
        }
        auto median = [](std::vector<double> v) {
            std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
            return v[v.size() / 2];
        };
        const double med = median(res);
        std::vector<double> dev;
        for (double r : res) dev.push_back(std::abs(r - med));
        if (!std::isfinite(offset)) offset = med;
        if (!std::isfinite(sigma)) sigma = std::max(1.4826 * median(dev), 0.10);
    }
    std::vector<tc::BatchConfig::HeightPrior> out;
    for (const Hit& h : hits) {
        const double s = std::hypot(sigma, h.grad.norm() * opt.horiz_sigma);
        out.push_back({h.key / 10.0, libgnss::geodetic2ecef(h.lat, h.lon, h.road + offset), s});
    }
    std::printf("road height: %zu of %zu epochs on the map, offset %.3f m, sigma %.3f m "
                "(%zu sequential FIX epochs)\n",
                out.size(), pos_of.size(), offset, sigma, res.size());
    std::fflush(stdout);
    return out;
}

/// --zupt: epochs whose sequential speed, and that of every solved epoch
/// within kZuptHalfWindowS of it, is below kZuptSpeed.
constexpr double kZuptSpeed = 0.05;
constexpr double kZuptHalfWindowS = 1.0;
std::vector<double> stillEpochs(const std::vector<std::pair<double, double>>& speed) {
    std::vector<double> out;
    const std::size_t n = speed.size();
    for (std::size_t i = 0; i < n; ++i) {
        bool still = true;
        bool left = false, right = false;
        for (std::size_t j = i; j-- > 0 && speed[i].first - speed[j].first <= kZuptHalfWindowS;) {
            still = still && speed[j].second < kZuptSpeed;
            left = true;
        }
        for (std::size_t j = i; j < n && speed[j].first - speed[i].first <= kZuptHalfWindowS; ++j) {
            still = still && speed[j].second < kZuptSpeed;
            if (j > i) right = true;
        }
        if (still && left && right) out.push_back(speed[i].first);
    }
    return out;
}

int runBatchMode(tc::RinexObsReader& rover, tc::RinexObsReader& base,
                 const libgnss::NavigationData& nav, const tc::SignalSelection& rov_sig,
                 const tc::SignalSelection& base_sig, const tc::ImuSeries& imu,
                 const std::vector<RefRow>& ref, const Eigen::Vector3d& base_ecef,
                 const Eigen::Vector3d& pos0, const tc::TcConfig& tcfg, long max_epochs,
                 double base_maxage, const std::string& out_path,
                 const std::string& dump_prefix, double screen_cyc,
                 std::vector<tc::BatchSeed> seeds, const CityOptions* city_opt = nullptr,
                 const std::map<long, Eigen::Vector3d>* pos_of = nullptr,
                 std::vector<double> zupt_tow = {},
                 std::vector<tc::BatchConfig::HeightPrior> height_priors = {},
                 bool gnss_seed = false) {
    tc::BatchConfig cfg;
    cfg.lever = tcfg.lever_arm;
    cfg.screen_cyc = screen_cyc;
    cfg.seeds = std::move(seeds);
    cfg.zupt_tow = std::move(zupt_tow);
    cfg.height_priors = std::move(height_priors);
    cfg.gnss_seed = gnss_seed;
    if (!cfg.zupt_tow.empty()) {
        std::printf("zero-velocity epochs: %zu\n", cfg.zupt_tow.size());
        if (!dump_prefix.empty()) {
            std::ofstream z(dump_prefix + "_zupt.csv");
            z << "tow\n";
            z.precision(12);
            for (double t : cfg.zupt_tow) z << t << '\n';
        }
    }
    std::printf("lever arm (FLU) %g %g %g, solver cpu\n", cfg.lever.x(), cfg.lever.y(),
                cfg.lever.z());
    std::fflush(stdout);
    tc::BatchMeasurements meas =
        tc::prepareBatch(rover, base, nav, rov_sig, base_sig, rover.header().glonass_channels,
                         base_ecef, pos0, max_epochs, tcfg.elmin_deg, tcfg.thres_slip,
                         base_maxage);
    std::printf("front end: %zu epochs, %zu DD rows, %zu GLO CP rows, %zu PR-only rows, %zu "
                "Doppler rows, %d arcs\n",
                meas.tow.size(), meas.rows.size(), meas.glo_cp_rows.size(), meas.pr_rows.size(),
                meas.dop.size(), meas.n_arc);
    if (city_opt && pos_of) {
        const libgnss::models::CityModel city = libgnss::models::CityModel::loadCityGml(
            city_opt->path, city_opt->lat, city_opt->lon, city_opt->h, city_opt->geoid);
        std::printf("city model: %zu buildings, %zu wall triangles\n", city.buildingCount(),
                    city.wallTriangleCount());
        applyCityNlos(meas, city, *pos_of, city_opt->scale,
                      dump_prefix.empty() ? std::string() : dump_prefix + "_los.csv");
    }
    std::fflush(stdout);
    if (!dump_prefix.empty()) dumpFrontend(dump_prefix, meas);
    const tc::BatchResult res = tc::runBatch(meas, imu, cfg, [](const std::string& s) {
        std::printf("%s\n", s.c_str());
        std::fflush(stdout);
    });
    if (!dump_prefix.empty()) {
        std::ofstream o(dump_prefix + "_accepted.csv");
        o << "arc_ref,arc_tgt,n\n";
        for (const auto& a : res.accepted) o << a[0] << ',' << a[1] << ',' << a[2] << '\n';
        std::ofstream rr(dump_prefix + "_cp_res.csv");
        rr.precision(9);
        for (double v : res.cp_res) rr << v << '\n';
    }
    const std::size_t n = res.tow.size();
    std::vector<Eigen::Vector3d> truth(n, Eigen::Vector3d::Constant(NAN));
    if (!ref.empty()) {
        std::map<long, std::size_t> idx;
        for (std::size_t i = 0; i < ref.size(); ++i) idx[std::lround(ref[i].tow * 10.0)] = i;
        for (std::size_t k = 0; k < n; ++k) {
            const auto it = idx.find(std::lround(res.tow[k] * 10.0));
            if (it != idx.end()) truth[k] = ref[it->second].ecef;
        }
        std::vector<int> fixmask(n);
        for (std::size_t k = 0; k < n; ++k) fixmask[k] = res.fix[k] ? 1 : 0;
        printBatchSummary("GNSS-only", res.gnss_fix, truth, nullptr, 0);
        printBatchSummary("TC float", res.tc_float, truth, nullptr, 0);
        printBatchSummary("TC fix", res.tc_fix, truth, nullptr, 0);
        printBatchSummary("  FIX", res.tc_fix, truth, &fixmask, 1);
        printBatchSummary("  not FIX", res.tc_fix, truth, &fixmask, 0);
    }
    if (!out_path.empty()) {
        std::ofstream out(out_path);
        out.precision(12);
        out << "ep,tow,fix,fix_rejected,ratio_pass,x,y,z,err3d,e,n,u,gnss_x,gnss_y,gnss_z,"
               "float_x,float_y,float_z\n";
        for (std::size_t k = 0; k < n; ++k) {
            const Eigen::Vector3d d = res.tc_fix[k] - truth[k];
            const Eigen::Vector3d enu = std::isfinite(d.x()) ? ecefToEnu(truth[k], d)
                                                             : Eigen::Vector3d::Constant(NAN);
            out << k << ',' << res.tow[k] << ',' << res.fix[k] << ',' << res.fix_rejected[k] << ','
                << res.ratio_pass[k] << ',' << res.tc_fix[k].x() << ',' << res.tc_fix[k].y()
                << ',' << res.tc_fix[k].z() << ',' << d.norm() << ',' << enu.x() << ','
                << enu.y() << ',' << enu.z() << ',' << res.gnss_fix[k].x() << ','
                << res.gnss_fix[k].y() << ',' << res.gnss_fix[k].z() << ','
                << res.tc_float[k].x() << ',' << res.tc_float[k].y() << ','
                << res.tc_float[k].z() << '\n';
        }
    }
    return 0;
}

}  // namespace

void printSummary(const std::vector<double>& err_all, const std::vector<double>& err_fix,
                  const std::vector<Eigen::Vector3d>& enu_all);

int main(int argc, char** argv) {
    std::vector<std::string> pos;
    tc::TcConfig cfg;
    long max_epochs = 0;
    double base_maxage = 30.0;
    std::string out_path;
    bool quiet = false;
    bool batch = false;
    double batch_screen = 0.0;
    bool batch_gnss_seed = false;
    std::string fixed_path;
    std::string seed_path;
    bool hybrid = false;
    CityOptions city;
    bool zupt = false;
    RoadOptions road;
    std::string dump_prefix;
    bool rtcm = false;
    int gps_week = -1;
    int warmup_epochs = 10;
    double start_tow = -1.0;
    bool timing = false;
    std::string base_sync;
    double base_wait = 0.3;
    bool reconnect = false;
    double max_lag = 1.0;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto need = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "missing value for " << name << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "-h" || a == "--help") {
            usage();
            return 0;
        } else if (a == "--lever") {
            if (!parseVec3(need("--lever"), cfg.lever_arm)) {
                std::cerr << "bad --lever\n";
                return 2;
            }
        } else if (a == "--max-epochs") {
            max_epochs = std::atol(need("--max-epochs").c_str());
        } else if (a == "--base-maxage") {
            base_maxage = std::atof(need("--base-maxage").c_str());
        } else if (a == "--armode") {
            cfg.armode = std::atoi(need("--armode").c_str());
        } else if (a == "--elmin") {
            cfg.elmin_deg = std::atof(need("--elmin").c_str());
        } else if (a == "--cnr-min") {
            cfg.cnr_min_dbhz = std::atof(need("--cnr-min").c_str());
        } else if (a == "--out") {
            out_path = need("--out");
        } else if (a == "--quiet") {
            quiet = true;
        } else if (a == "--batch") {
            batch = true;
        } else if (a == "--hybrid") {
            hybrid = true;
        } else if (a == "--city-model") {
            city.path = need("--city-model");
            city.lat = std::atof(need("--city-model").c_str());
            city.lon = std::atof(need("--city-model").c_str());
            city.h = std::atof(need("--city-model").c_str());
        } else if (a == "--geoid-height") {
            city.geoid = std::atof(need("--geoid-height").c_str());
        } else if (a == "--road-height-map") {
            road.path = need("--road-height-map");
        } else if (a == "--road-height-offset-m") {
            road.offset = std::atof(need("--road-height-offset-m").c_str());
        } else if (a == "--road-height-sigma-m") {
            road.sigma = std::atof(need("--road-height-sigma-m").c_str());
        } else if (a == "--batch-gnss-seed") {
            batch_gnss_seed = true;
        } else if (a == "--zupt") {
            zupt = true;
        } else if (a == "--city-nlos-scale") {
            city.scale = std::atof(need("--city-nlos-scale").c_str());
        } else if (a == "--batch-screen") {
            batch_screen = std::atof(need("--batch-screen").c_str());

        } else if (a == "--batch-seed") {
            seed_path = need("--batch-seed");
        } else if (a == "--dump-fixed") {
            fixed_path = need("--dump-fixed");
        } else if (a == "--dump-frontend") {
            dump_prefix = need("--dump-frontend");
        } else if (a == "--start-tow") {
            start_tow = std::atof(need("--start-tow").c_str());
        } else if (a == "--timing") {
            timing = true;
        } else if (a == "--base-sync") {
            base_sync = need("--base-sync");
        } else if (a == "--base-wait") {
            base_wait = std::atof(need("--base-wait").c_str());
        } else if (a == "--reconnect") {
            reconnect = true;
        } else if (a == "--max-lag") {
            max_lag = std::atof(need("--max-lag").c_str());
        } else if (a == "--no-recover") {
            cfg.recover = false;
        } else if (a == "--monitor-dist") {
            cfg.monitor_dist_m = std::atof(need("--monitor-dist").c_str());
        } else if (a == "--max-imu-gap") {
            cfg.max_imu_gap_s = std::atof(need("--max-imu-gap").c_str());
        } else if (a == "--moving-init-speed") {
            cfg.moving_init_speed_mps = std::atof(need("--moving-init-speed").c_str());
        } else if (a == "--rtcm") {
            rtcm = true;
        } else if (a == "--gps-week") {
            gps_week = std::atoi(need("--gps-week").c_str());
        } else if (a == "--warmup-epochs") {
            warmup_epochs = std::atoi(need("--warmup-epochs").c_str());
        } else if (a.size() > 1 && a[0] == '-') {
            std::cerr << "unknown option " << a << "\n";
            usage();
            return 2;
        } else {
            pos.push_back(a);
        }
    }
    if (pos.size() < 4) {
        usage();
        return 2;
    }
    if (!tc::ImuGnssTc::available()) {
        std::cerr << "gnss_fgo_tc needs a build with GTSAM\n";
        return 1;
    }

    if (rtcm && (batch || hybrid)) {
        std::cerr << "--rtcm runs the sequential pass only (no --batch or --hybrid)\n";
        return 2;
    }
    if (start_tow >= 0 && (batch || hybrid)) {
        std::cerr << "--start-tow applies to the sequential pass only\n";
        return 2;
    }
    if (!rtcm && (gps_week >= 0 || warmup_epochs != 10)) {
        std::cerr << "--gps-week and --warmup-epochs need --rtcm\n";
        return 2;
    }
    if (!base_sync.empty() && base_sync != "nearest" && base_sync != "causal") {
        std::cerr << "--base-sync takes nearest or causal\n";
        return 2;
    }
    if (!base_sync.empty() && (batch || hybrid)) {
        std::cerr << "--base-sync applies to the sequential pass only\n";
        return 2;
    }
    if (base_wait < 0) {
        std::cerr << "--base-wait must not be negative\n";
        return 2;
    }
    if (max_lag < 0) {
        std::cerr << "--max-lag must not be negative\n";
        return 2;
    }
    if (reconnect && !rtcm) {
        std::cerr << "--reconnect needs --rtcm\n";
        return 2;
    }
    if (rtcm && warmup_epochs < 1) {
        std::cerr << "--warmup-epochs must be at least 1\n";
        return 2;
    }

    tc::RinexObsReader rover, base;
    tc::RtcmObsReader rover_rtcm, base_rtcm;
    tc::ObsReader& rover_in = rtcm ? static_cast<tc::ObsReader&>(rover_rtcm) : rover;
    tc::ObsReader& base_in = rtcm ? static_cast<tc::ObsReader&>(base_rtcm) : base;
    if (rtcm) {
        std::optional<libgnss::GNSSTime> week_ref;
        if (gps_week >= 0) week_ref = libgnss::GNSSTime(gps_week, 302400.0);
        if (!base_rtcm.open(pos[1], week_ref, warmup_epochs)) {
            std::cerr << "cannot read RTCM observations from " << pos[1] << "\n";
            return 1;
        }
        // A rover stream without ephemerides is dated with the base's week.
        if (!week_ref) week_ref = base_rtcm.weekReference();
        if (!rover_rtcm.open(pos[0], week_ref, warmup_epochs)) {
            std::cerr << "cannot read RTCM observations from " << pos[0] << "\n";
            return 1;
        }
    } else if (!rover.open(pos[0]) || !base.open(pos[1])) {
        std::cerr << "cannot open the RINEX 3.02+ observation files\n";
        return 1;
    }
    const std::vector<int> systems{tc::GPS, tc::GAL, tc::QZS, tc::BDS, tc::GLO};
    auto [rov_sig, base_sig] =
        tc::autoDetectSignals(rover_in.header(), base_in.header(), tc::kNumFreq, systems);
    rover_in.setSignals(rov_sig);
    base_in.setSignals(base_sig);
    const bool live_base = rtcm && base_rtcm.isLive();
    if (rtcm) {
        // Live sources decode on their own threads, so a quiet base never
        // holds up the rover and a slow update never stalls the sockets.
        int k = 0;
        for (auto* r : {&rover_rtcm, &base_rtcm}) {
            if (r->isLive()) {
                // Catch-up applies to the rover; causal pairing already
                // takes the newest base epoch.
                r->startBackground(reconnect, 5.0, r == &rover_rtcm ? max_lag : 0.0);
                g_live_readers[k++] = r;
            }
        }
        if (k > 0) {
#ifndef _WIN32
            struct sigaction sa {};
            sa.sa_handler = onInterrupt;
            sigemptyset(&sa.sa_mask);
            sa.sa_flags = 0;  // no SA_RESTART: a blocked IMU read on stdin ends too
            sigaction(SIGINT, &sa, nullptr);
            sigaction(SIGTERM, &sa, nullptr);
#else
            std::signal(SIGINT, onInterrupt);
            std::signal(SIGTERM, onInterrupt);
#endif
        } else if (reconnect) {
            std::cerr << "--reconnect: no tcp/ntrip/serial source, ignored\n";
        }
    }
    const bool causal = base_sync.empty() ? live_base : base_sync == "causal";

    libgnss::NavigationData nav;
    const bool stream_nav = rtcm && pos[2] == "rtcm";
    if (stream_nav) {
        base_rtcm.takeNavigation(nav);
        rover_rtcm.takeNavigation(nav);
    } else {
        libgnss::io::RINEXReader nav_reader;
        if (!nav_reader.open(pos[2]) || !nav_reader.readNavigationData(nav)) {
            std::cerr << "cannot read navigation file " << pos[2] << "\n";
            return 1;
        }
    }
    tc::ImuSeries imu;
    tc::ImuCsvStream imu_stream;
    if (rtcm) {
        if (!imu_stream.open(pos[3])) {
            std::cerr << "cannot read IMU CSV " << pos[3] << "\n";
            return 1;
        }
    } else if (!tc::loadImuCsv(pos[3], imu)) {
        std::cerr << "cannot read IMU CSV " << pos[3] << "\n";
        return 1;
    }
    std::vector<RefRow> ref;
    if (pos.size() >= 5) ref = loadReference(pos[4]);
    if (rtcm) {
        std::cout << "Streaming RTCM observations and IMU samples, " << ref.size()
                  << " reference points\n";
    } else {
        std::cout << "Loaded " << imu.tow.size() << " IMU samples, " << ref.size()
                  << " reference points\n";
    }

    const Eigen::Vector3d base_ecef = base_in.header().approx_position;
    if (base_ecef.norm() == 0.0) {
        std::cerr << (rtcm ? "Error: no base position (RTCM 1005/1006) in the base stream\n"
                           : "Error: base position not found in RINEX header\n");
        return 1;
    }
    const Eigen::Vector3d pos0 = rover_in.header().approx_position.norm() > 0
                                     ? rover_in.header().approx_position
                                     : base_ecef;

    if (!road.path.empty() && !hybrid) {
        std::cerr << "--road-height-map needs --hybrid (it uses the sequential positions)\n";
        return 2;
    }
    if (batch_gnss_seed && !hybrid && !batch) {
        std::cerr << "--batch-gnss-seed needs --batch or --hybrid\n";
        return 2;
    }
    if (zupt && !hybrid) {
        std::cerr << "--zupt needs --hybrid (it uses the sequential velocity)\n";
        return 2;
    }
    if (!city.path.empty() && !hybrid) {
        std::cerr << "--city-model needs --hybrid (it uses the sequential positions)\n";
        return 2;
    }
    if (batch && hybrid) {
        std::cerr << "--batch and --hybrid are exclusive\n";
        return 2;
    }
    if (batch) {
        std::vector<tc::BatchSeed> seeds;
        if (!seed_path.empty()) {
            std::ifstream in(seed_path);
            if (!in) {
                std::cerr << "cannot read " << seed_path << "\n";
                return 1;
            }
            std::string line;
            std::getline(in, line);  // header
            while (std::getline(in, line)) {
                tc::BatchSeed sd;
                if (std::sscanf(line.c_str(), "%lf,%d,%d,%d,%ld", &sd.tow, &sd.sat_ref,
                                &sd.sat_tgt, &sd.freq, &sd.n) == 5) {
                    seeds.push_back(sd);
                }
            }
        }
        return runBatchMode(rover, base, nav, rov_sig, base_sig, imu, ref, base_ecef, pos0, cfg,
                            max_epochs, base_maxage, out_path, dump_prefix, batch_screen,
                            std::move(seeds), nullptr, nullptr, {}, {}, batch_gnss_seed);
    }
    std::vector<tc::BatchSeed> hybrid_seeds;
    std::map<long, Eigen::Vector3d> hybrid_pos;
    std::vector<std::pair<double, double>> hybrid_speed;  // (tow, |v|), solved epochs
    std::set<long> hybrid_fixed;

    tc::ImuGnssTc proc(nav, pos0, base_ecef, imu, rov_sig, base_sig,
                       rover_in.header().glonass_channels, cfg);
    bool imu_more = rtcm;

    std::ofstream out;
    if (!out_path.empty() && !hybrid) {
        out.open(out_path);
        out << "ep,tow,tag,nb,x,y,z,err3d,e,n,u,nsat,n_dd,n_slip,n_postfit_slip,doppler_sd_n,"
               "lambda_correction,status,code_dist,vel_dist,reinit"
            << (timing ? ",proc_ms,base_wait_ms" : "") << "\n";
        out.precision(12);
    }

    std::ofstream fixed_out;
    if (!fixed_path.empty()) {
        fixed_out.open(fixed_path);
        fixed_out << "tow,sat_ref,sat_tgt,freq,n\n";
        fixed_out.precision(12);
    }

    tc::SyncObsHold sync(rover_in, base_in, base_maxage, 0.2,
                         causal ? tc::SyncObsHold::Pairing::Causal
                                : tc::SyncObsHold::Pairing::Nearest,
                         base_wait);
    if (rtcm) {
        std::printf("Base pairing: %s%s\n", causal ? "causal" : "nearest",
                    live_base ? " (live base)" : "");
    }
    tc::ObsEpoch obs;
    const tc::ObsEpoch* obsb = nullptr;
    std::vector<double> err_all, err_fix;
    std::vector<Eigen::Vector3d> enu_all;
    long ne = 0;
    long n_reinit = 0, n_fail = 0;
    std::vector<double> proc_times, wait_times;
    double epoch_interval = 0.0;
    std::optional<double> prev_tow;
    while ((max_epochs <= 0 || ne < max_epochs) && !g_stop.load() && sync.next(obs, obsb)) {
        if (g_stop.load()) break;
        if (start_tow >= 0 && obs.time.tow < start_tow - 1e-6) continue;
        if (prev_tow && obs.time.tow > *prev_tow) {
            const double dt = obs.time.tow - *prev_tow;
            epoch_interval = epoch_interval > 0 ? std::min(epoch_interval, dt) : dt;
        }
        prev_tow = obs.time.tow;
        if (rtcm) {
            // IMU up to the first sample past the epoch, ephemerides received so far.
            while (imu_more && proc.lastImuTow() <= obs.time.tow) {
                double tow;
                Eigen::Vector3d acc, gyro;
                if (imu_stream.next(tow, acc, gyro)) {
                    proc.appendImu(tow, acc, gyro);
                } else {
                    imu_more = false;
                }
            }
            if (stream_nav) {
                base_rtcm.takeNavigation(proc.navigation());
                rover_rtcm.takeNavigation(proc.navigation());
            }
        }
        const auto t_start = std::chrono::steady_clock::now();
        const tc::TcEpochResult r = proc.process(obs, obsb);
        const double proc_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start)
                .count();
        const double wait_ms = 1000.0 * sync.lastBaseWait();
        if (timing) {
            proc_times.push_back(proc_ms);
            wait_times.push_back(wait_ms);
        }
        const char* tag = r.fixed ? "FIX" : "FLT";
        double err = NAN;
        Eigen::Vector3d enu = Eigen::Vector3d::Constant(NAN);
        double vel = NAN;
        if (!ref.empty()) {
            std::size_t best = 0;
            double bd = INFINITY;
            const auto it = std::lower_bound(ref.begin(), ref.end(), obs.time.tow,
                                             [](const RefRow& a, double t) { return a.tow < t; });
            for (auto j = it == ref.begin() ? it : it - 1; j != ref.end() && j <= it; ++j) {
                const double d = std::abs(j->tow - obs.time.tow);
                if (d < bd) {
                    bd = d;
                    best = static_cast<std::size_t>(j - ref.begin());
                }
            }
            const RefRow& rr = ref[best];
            enu = ecefToEnu(rr.ecef, r.ecef - rr.ecef);
            err = (r.ecef - rr.ecef).norm();
            vel = std::hypot(rr.vel.x(), rr.vel.y());
            err_all.push_back(err);
            enu_all.push_back(enu);
            if (r.fixed) err_fix.push_back(err);
        }
        if (!quiet) {
            std::printf("Ep %3ld: %s E=%+.4f N=%+.4f U=%+.4f 3D=%.4fm nb=%d vel=%.2f", ne, tag,
                        enu.x(), enu.y(), enu.z(), err, r.nb, vel);
            if (r.n_slip > 0) std::printf(" slip=%d", r.n_slip);
            if (r.solved && r.n_dd == 0) std::printf(" SKIP(ns=%d)", r.nsat);
            if (r.nhc) std::printf(" NHC");
            if (r.fixed) std::printf(" λcorr=%.3f", r.lambda_correction);
            if (!r.error.empty()) std::printf(" ERR[%s]", r.error.substr(0, 200).c_str());
            if (r.init) std::printf(" INIT");
            if (!r.reinit.empty()) std::printf(" REINIT[%s]", r.reinit.c_str());
            std::printf("\n");
        }
        if (out) {
            out << ne << ',' << obs.time.tow << ',' << tag << ',' << r.nb << ',' << r.ecef.x() << ','
                << r.ecef.y() << ',' << r.ecef.z() << ',' << err << ',' << enu.x() << ',' << enu.y()
                << ',' << enu.z() << ',' << r.nsat << ',' << r.n_dd << ',' << r.n_slip << ','
                << r.n_postfit_slip << ',' << r.doppler_sd_n << ',' << r.lambda_correction << ','
                << r.status << ',' << r.code_dist << ',' << r.vel_dist << ',' << r.reinit;
            if (timing) out << ',' << proc_ms << ',' << wait_ms;
            out << '\n';
        }
        if (hybrid) {
            if (r.solved || r.fixed) {
                hybrid_pos[std::lround(obs.time.tow * 10)] = r.ecef;
                hybrid_speed.push_back({obs.time.tow, r.vel_enu.norm()});
                if (r.fixed) hybrid_fixed.insert(std::lround(obs.time.tow * 10));
            }
            for (const auto& d : r.dd_int) {
                hybrid_seeds.push_back({obs.time.tow, static_cast<int>(d[0]),
                                        static_cast<int>(d[1]), static_cast<int>(d[2]), d[3]});
            }
        }
        if (fixed_out) {
            for (const auto& d : r.dd_int) {
                fixed_out << obs.time.tow << ',' << d[0] << ',' << d[1] << ',' << d[2] << ',' << d[3]
                          << '\n';
            }
        }
        if (!r.reinit.empty()) ++n_reinit;
        if (r.status == "FAIL") ++n_fail;
        if (rtcm) {
            if (out) out.flush();
            if (fixed_out) fixed_out.flush();
            std::fflush(stdout);
        }
        ++ne;
    }

    std::printf("\n============================================================\n");
    std::printf("IMU/GNSS TC Results: %ld epochs\n", ne);
    if (cfg.recover) std::printf("restarts: %ld, failed epochs: %ld\n", n_reinit, n_fail);
    if (timing && !proc_times.empty()) {
        const double budget = epoch_interval * 1000.0;
        auto stats = [budget](const char* what, std::vector<double> t) {
            std::sort(t.begin(), t.end());
            auto pct = [&t](double q) {
                return t[std::min(t.size() - 1, static_cast<std::size_t>(q * t.size()))];
            };
            double sum = 0.0;
            for (double v : t) sum += v;
            const long over =
                budget > 0 ? std::count_if(t.begin(), t.end(), [budget](double v) { return v > budget; })
                           : 0;
            std::printf("%s [ms]: mean %.1f p50 %.1f p90 %.1f p99 %.1f p99.9 %.1f max %.1f; "
                        "%ld of %zu over the %.0f ms epoch interval\n",
                        what, sum / t.size(), pct(0.5), pct(0.9), pct(0.99), pct(0.999), t.back(),
                        over, t.size(), budget);
        };
        stats("solver update", proc_times);
        if (rtcm) stats("base wait", wait_times);
    }
    if (rtcm && (g_live_readers[0] || g_live_readers[1])) {
        int rc = 0, st = 0;
        long dropped = 0;
        for (auto* r : g_live_readers) {
            if (r) {
                rc += r->reconnects();
                st += r->stalls();
                dropped += r->dropped();
            }
        }
        std::printf("live input: %d reconnects, %d stalls, %ld rover epochs skipped to catch up%s\n",
                    rc, st, dropped,
                    g_stop.load() ? ", stopped by signal" : "");
        std::signal(SIGINT, SIG_DFL);
        std::signal(SIGTERM, SIG_DFL);
        g_live_readers[0] = g_live_readers[1] = nullptr;
    }
    std::printf("============================================================\n");
    if (!err_all.empty()) printSummary(err_all, err_fix, enu_all);
    if (!hybrid) return 0;

    // --hybrid: the batch smoother seeded with the integers fixed above.
    std::printf("\nBatch seeded with %zu fixed DD integers\n", hybrid_seeds.size());
    tc::RinexObsReader rover2, base2;
    if (!rover2.open(pos[0]) || !base2.open(pos[1])) {
        std::cerr << "cannot reopen the RINEX observation files\n";
        return 1;
    }
    rover2.setSignals(rov_sig);
    base2.setSignals(base_sig);
    return runBatchMode(rover2, base2, nav, rov_sig, base_sig, imu, ref, base_ecef, pos0, cfg,
                        max_epochs, base_maxage, out_path, dump_prefix, batch_screen,
                        std::move(hybrid_seeds), city.path.empty() ? nullptr : &city,
                        &hybrid_pos, zupt ? stillEpochs(hybrid_speed) : std::vector<double>{},
                        road.path.empty() ? std::vector<tc::BatchConfig::HeightPrior>{}
                                          : roadHeightPriors(road, hybrid_pos, hybrid_fixed),
                        batch_gnss_seed);
}

void printSummary(const std::vector<double>& err_all, const std::vector<double>& err_fix,
                  const std::vector<Eigen::Vector3d>& enu_all) {
    auto rms = [](const std::vector<double>& v) {
        double s = 0;
        for (double x : v) s += x * x;
        return std::sqrt(s / v.size());
    };
    std::vector<double> sorted = err_all;
    std::sort(sorted.begin(), sorted.end());
    const std::size_t n = sorted.size();
    const double median = n % 2 ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
    const double lt50 = 100.0 * std::count_if(err_all.begin(), err_all.end(),
                                              [](double e) { return e < 0.5; }) / n;
    std::printf("\nAll (%zu ep, %zu fix (%.1f%%), %zu flt):\n", n, err_fix.size(),
                100.0 * err_fix.size() / n, n - err_fix.size());
    std::printf("  3D RMS: %.4fm, median: %.4fm, <50cm: %.1f%%\n", rms(err_all), median, lt50);
    for (int k = 0; k < 3; ++k) {
        std::vector<double> c;
        for (const auto& e : enu_all) c.push_back(e(k));
        std::printf("  %c RMS:  %.4fm\n", "ENU"[k], rms(c));
    }
    if (!err_fix.empty()) std::printf("  Fix 3D RMS: %.4fm\n", rms(err_fix));
}
