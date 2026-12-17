#pragma once

#include <libgnss++/core/types.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <utility>

namespace libgnss::rtk_cn0_mask {

/// Elevation-dependent rover C/N0 rejection mask, after the `check_cn` step of
/// N. Kubo's RTK core (TUMSAT, BSD-2-Clause; https://github.com/GNSStutor/rtkcore).
///
/// The expected open-sky L1 C/N0 rises linearly with elevation up to 45 deg and
/// is flat above it:
///
///   el <= 45 deg : 39.7 + 0.2286 * el_deg   dB-Hz   (~50 dB-Hz at 45 deg)
///   el  > 45 deg : 50.0                     dB-Hz
///
/// BeiDou is offset by -3.5 dB-Hz and GLONASS by -5 dB-Hz (lower transmitted
/// power / different receiver tracking). A rover satellite whose L1 C/N0 is at
/// or below `expected - margin` is excluded from the epoch (Kubo uses an 8 dB-Hz
/// margin). The curve was tuned for u-blox ZED-F9P class receivers in Japan; it
/// is a hard gate, unlike the variance inflation of `snr_elevation_aware`.
constexpr double kHighElevationDeg = 45.0;
constexpr double kLowElevationInterceptDbHz = 39.7;
constexpr double kLowElevationSlopeDbHzPerDeg = 0.2286;
constexpr double kHighElevationDbHz = 50.0;
constexpr double kBeiDouOffsetDbHz = -3.5;
constexpr double kGlonassOffsetDbHz = -5.0;

inline double systemOffsetDbHz(GNSSSystem system) {
    switch (system) {
        case GNSSSystem::BeiDou:
            return kBeiDouOffsetDbHz;
        case GNSSSystem::GLONASS:
            return kGlonassOffsetDbHz;
        default:
            return 0.0;
    }
}

/// Expected open-sky L1 C/N0 [dB-Hz] for `elevation_rad`.
inline double expectedCn0DbHz(GNSSSystem system, double elevation_rad) {
    const double elevation_deg = elevation_rad * 180.0 / M_PI;
    const double base = elevation_deg <= kHighElevationDeg
        ? kLowElevationInterceptDbHz + kLowElevationSlopeDbHzPerDeg * elevation_deg
        : kHighElevationDbHz;
    return base + systemOffsetDbHz(system);
}

/// True when the rover C/N0 is reported (> 0) and at or below the expected
/// C/N0 minus `margin_dbhz`. `margin_dbhz <= 0` disables the mask.
inline bool rejects(GNSSSystem system, double elevation_rad, double cn0_dbhz,
                    double margin_dbhz) {
    if (!(margin_dbhz > 0.0) || !std::isfinite(cn0_dbhz) || cn0_dbhz <= 0.0) {
        return false;
    }
    return cn0_dbhz <= expectedCn0DbHz(system, elevation_rad) - margin_dbhz;
}

/// True when `cn0_dbhz` is reported (> 0) and at or below `expected_dbhz`
/// minus `margin_dbhz` (> 0).
inline bool rejectsAgainst(double expected_dbhz, double cn0_dbhz, double margin_dbhz) {
    if (!(margin_dbhz > 0.0) || !std::isfinite(cn0_dbhz) || cn0_dbhz <= 0.0 ||
        !std::isfinite(expected_dbhz)) {
        return false;
    }
    return cn0_dbhz <= expected_dbhz - margin_dbhz;
}

/// Receiver-calibrated expected C/N0: a causal per-(constellation,
/// 10-deg elevation band) histogram of the rover C/N0, whose upper percentile
/// stands in for the open-sky level (line-of-sight signals form the upper
/// envelope even in a canyon). Samples of an epoch are held as pending, one
/// per satellite, and enter the histogram only when a later epoch arrives, so
/// a decision uses past epochs only and repeated collection within an epoch
/// does not double count.
class AdaptiveCn0Reference {
public:
    static constexpr int kElevationBands = 9;        // 0-10, ..., 80-90 deg
    static constexpr double kBinDbHz = 0.5;
    static constexpr int kBins = 160;                // 0 .. 80 dB-Hz
    static constexpr long kMinSamples = 200;         // per band before use
    static constexpr long kHalveAbove = 20000;       // keep slowly adapting

    void clear() {
        histograms_.clear();
        pending_.clear();
        has_pending_tow_ = false;
    }

    /// Record the rover C/N0 of `satellite` at epoch `tow`.
    void observe(double tow, const SatelliteId& satellite, double elevation_rad, double cn0_dbhz) {
        if (!std::isfinite(cn0_dbhz) || cn0_dbhz <= 0.0 || !std::isfinite(elevation_rad)) {
            return;
        }
        if (!has_pending_tow_ || tow != pending_tow_) {
            commit();
            pending_tow_ = tow;
            has_pending_tow_ = true;
        }
        int bin = static_cast<int>(cn0_dbhz / kBinDbHz);
        bin = bin < 0 ? 0 : (bin >= kBins ? kBins - 1 : bin);
        pending_[satellite] = {key(satellite.system, elevation_rad), bin};
    }

    /// Upper `percentile` (0-100) C/N0 of the band, from committed epochs.
    /// False until the band holds kMinSamples samples.
    bool expected(GNSSSystem system, double elevation_rad, double percentile,
                  double& expected_dbhz) const {
        const auto it = histograms_.find(key(system, elevation_rad));
        if (it == histograms_.end() || it->second.total < kMinSamples) {
            return false;
        }
        const double target = std::min(std::max(percentile, 0.0), 100.0) / 100.0 *
                              static_cast<double>(it->second.total);
        long cumulative = 0;
        for (int bin = 0; bin < kBins; ++bin) {
            cumulative += it->second.counts[static_cast<size_t>(bin)];
            if (static_cast<double>(cumulative) >= target) {
                expected_dbhz = (bin + 0.5) * kBinDbHz;
                return true;
            }
        }
        expected_dbhz = (kBins - 0.5) * kBinDbHz;
        return true;
    }

private:
    struct Histogram {
        std::array<long, kBins> counts{};
        long total = 0;
    };

    static std::pair<int, int> key(GNSSSystem system, double elevation_rad) {
        int band = static_cast<int>(elevation_rad * 180.0 / M_PI / 10.0);
        band = band < 0 ? 0 : (band >= kElevationBands ? kElevationBands - 1 : band);
        return {static_cast<int>(system), band};
    }

    void commit() {
        for (const auto& [satellite, sample] : pending_) {
            (void)satellite;
            Histogram& histogram = histograms_[sample.first];
            ++histogram.counts[static_cast<size_t>(sample.second)];
            if (++histogram.total > kHalveAbove) {
                histogram.total = 0;
                for (auto& count : histogram.counts) {
                    count /= 2;
                    histogram.total += count;
                }
            }
        }
        pending_.clear();
    }

    std::map<std::pair<int, int>, Histogram> histograms_;
    std::map<SatelliteId, std::pair<std::pair<int, int>, int>> pending_;
    double pending_tow_ = 0.0;
    bool has_pending_tow_ = false;
};

}  // namespace libgnss::rtk_cn0_mask
