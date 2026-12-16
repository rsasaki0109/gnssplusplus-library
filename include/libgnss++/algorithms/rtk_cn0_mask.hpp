#pragma once

#include <libgnss++/core/types.hpp>

#include <cmath>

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

}  // namespace libgnss::rtk_cn0_mask
