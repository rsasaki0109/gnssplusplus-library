// gnss_fgo_tc: sequential IMU/GNSS tightly-coupled factor-graph positioning.
//
// The C++ counterpart of inuex35/tightly-coupled-gnss-imu-fgo's
// examples/run_imu_gnss_tc.py: the same inputs, the same signal choice and
// rover/base synchronisation, the same per-epoch log line and summary metrics
// (3D error over all epochs).  See libgnss++/algorithms/fgo_tc.hpp.

#include <libgnss++/algorithms/fgo_tc.hpp>
#include <libgnss++/io/rinex.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace tc = libgnss::fgo_tc;

namespace {

void usage() {
    std::cerr
        << "usage: gnss_fgo_tc <rover.obs> <base.obs> <nav> <imu.csv> [reference.csv]\n"
           "                   [--lever x,y,z] [--max-epochs N] [--base-maxage S]\n"
           "                   [--armode 0|1|2] [--elmin DEG] [--cnr-min DBHZ]\n"
           "                   [--out epochs.csv] [--quiet]\n"
           "Sequential IMU/GNSS tightly-coupled FGO (CombinedImuFactor + DD pseudorange/\n"
           "carrier phase with lever arm + SD Doppler + NHC, fixed-lag smoother, LAMBDA).\n"
           "The IMU CSV is tow, -, acc xyz [m/s^2], gyro xyz [deg/s] in body FLU.\n"
           "The reference CSV (PPC format) is optional and only used for the error log.\n";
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

}  // namespace

int main(int argc, char** argv) {
    std::vector<std::string> pos;
    tc::TcConfig cfg;
    long max_epochs = 0;
    double base_maxage = 30.0;
    std::string out_path;
    bool quiet = false;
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
        } else if (!a.empty() && a[0] == '-') {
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

    tc::RinexObsReader rover, base;
    if (!rover.open(pos[0]) || !base.open(pos[1])) {
        std::cerr << "cannot open the RINEX 3.02+ observation files\n";
        return 1;
    }
    const std::vector<int> systems{tc::GPS, tc::GAL, tc::QZS, tc::BDS, tc::GLO};
    auto [rov_sig, base_sig] =
        tc::autoDetectSignals(rover.header(), base.header(), tc::kNumFreq, systems);
    rover.setSignals(rov_sig);
    base.setSignals(base_sig);

    libgnss::NavigationData nav;
    libgnss::io::RINEXReader nav_reader;
    if (!nav_reader.open(pos[2]) || !nav_reader.readNavigationData(nav)) {
        std::cerr << "cannot read navigation file " << pos[2] << "\n";
        return 1;
    }
    tc::ImuSeries imu;
    if (!tc::loadImuCsv(pos[3], imu)) {
        std::cerr << "cannot read IMU CSV " << pos[3] << "\n";
        return 1;
    }
    std::vector<RefRow> ref;
    if (pos.size() >= 5) ref = loadReference(pos[4]);
    std::cout << "Loaded " << imu.tow.size() << " IMU samples, " << ref.size()
              << " reference points\n";

    const Eigen::Vector3d base_ecef = base.header().approx_position;
    if (base_ecef.norm() == 0.0) {
        std::cerr << "Error: base position not found in RINEX header\n";
        return 1;
    }
    const Eigen::Vector3d pos0 =
        rover.header().approx_position.norm() > 0 ? rover.header().approx_position : base_ecef;

    tc::ImuGnssTc proc(nav, pos0, base_ecef, imu, rov_sig, base_sig,
                       rover.header().glonass_channels, cfg);

    std::ofstream out;
    if (!out_path.empty()) {
        out.open(out_path);
        out << "ep,tow,tag,nb,x,y,z,err3d,e,n,u,nsat,n_dd,n_slip,n_postfit_slip,doppler_sd_n,"
               "lambda_correction\n";
        out.precision(12);
    }

    tc::SyncObsHold sync(rover, base, base_maxage, 0.2);
    tc::ObsEpoch obs;
    const tc::ObsEpoch* obsb = nullptr;
    std::vector<double> err_all, err_fix;
    std::vector<Eigen::Vector3d> enu_all;
    long ne = 0;
    while ((max_epochs <= 0 || ne < max_epochs) && sync.next(obs, obsb)) {
        const tc::TcEpochResult r = proc.process(obs, obsb);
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
            std::printf("\n");
        }
        if (out) {
            out << ne << ',' << obs.time.tow << ',' << tag << ',' << r.nb << ',' << r.ecef.x() << ','
                << r.ecef.y() << ',' << r.ecef.z() << ',' << err << ',' << enu.x() << ',' << enu.y()
                << ',' << enu.z() << ',' << r.nsat << ',' << r.n_dd << ',' << r.n_slip << ','
                << r.n_postfit_slip << ',' << r.doppler_sd_n << ',' << r.lambda_correction << '\n';
        }
        ++ne;
    }

    std::printf("\n============================================================\n");
    std::printf("IMU/GNSS TC Results: %ld epochs\n", ne);
    std::printf("============================================================\n");
    if (err_all.empty()) return 0;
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
    return 0;
}
