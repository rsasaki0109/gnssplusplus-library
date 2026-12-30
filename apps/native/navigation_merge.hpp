#pragma once

// Broadcast-navigation merge shared by gnss_replay and gnss_live, and the upkeep of the merged
// records in the programs that run for days (gnss_live, gnss_multi_antenna_live).

#include <libgnss++/core/navigation.hpp>

#include <cmath>
#include <cstddef>
#include <optional>

namespace libgnss_apps {

inline void mergeNavigationData(libgnss::NavigationData& dst, const libgnss::NavigationData& src) {
    for (const auto& [satellite, ephemerides] : src.ephemeris_data) {
        (void)satellite;
        for (const auto& eph : ephemerides) {
            dst.addEphemeris(eph);
        }
    }
    if (src.ionosphere_model.valid) {
        dst.ionosphere_model = src.ionosphere_model;
    }
}

// Merge navigation that arrived on a live stream (RTCM 1019/1020/...). Casters rebroadcast every
// ephemeris every 30-60 s, so the plain merge above grows the database and the per-satellite
// lookup cost without bound; here a record already held (same IODE/toe/toc) is skipped.
// Returns the number of ephemerides actually added.
inline size_t mergeNavigationDataIfNew(libgnss::NavigationData& dst, const libgnss::NavigationData& src) {
    size_t added = 0;
    for (const auto& [satellite, ephemerides] : src.ephemeris_data) {
        (void)satellite;
        for (const auto& eph : ephemerides) {
            if (dst.addEphemerisIfNew(eph)) {
                ++added;
            }
        }
    }
    if (src.ionosphere_model.valid) {
        dst.ionosphere_model = src.ionosphere_model;
    }
    return added;
}

// Says when a long run should drop its stale ephemerides: at the first epoch and then once per 10 min
// of data time (also after a jump back), so the scan costs nothing per epoch.
class StaleEphemerisSchedule {
public:
    // The toe limit for discardEphemeridesBefore() when a cleanup is due at `epoch`, else empty.
    std::optional<libgnss::GNSSTime> due(const libgnss::GNSSTime& epoch) {
        if (epoch.week <= 0 || (last_ && std::abs(epoch - *last_) < kIntervalSeconds)) {
            return std::nullopt;
        }
        last_ = epoch;
        return epoch - libgnss::NavigationData::kStaleEphemerisAge;
    }

private:
    static constexpr double kIntervalSeconds = 600.0;
    std::optional<libgnss::GNSSTime> last_;
};

}  // namespace libgnss_apps
