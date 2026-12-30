#pragma once

#include <libgnss++/fusion/multi_antenna_attitude.hpp>
#include <libgnss++/core/observation.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace libgnss {
namespace attitude {

/// Puts the epochs of several receivers side by side as they arrive.
///
/// An epoch is complete once every open antenna has sent it or a later one.
/// Otherwise it goes out without the missing antennas `max_wait_s` after its
/// first part came, so that a silent receiver delays the others by that much
/// and no more. Parts that come after their epoch went out are dropped. Epochs
/// come out in the order of time.
///
/// The clock is the caller's (seconds, any origin, never backwards).
class MultiAntennaSynchronizer {
public:
    struct Epoch {
        GNSSTime time;
        /// One per antenna, without satellites where it is missing.
        std::vector<ObservationData> antennas;
        std::size_t present = 0;
        double first_arrival_s = 0.0;
        double last_arrival_s = 0.0;
    };

    explicit MultiAntennaSynchronizer(std::size_t antennas,
                                      double max_wait_s = std::numeric_limits<double>::infinity(),
                                      double tolerance_s = kSameEpochS)
        : max_wait_s_(max_wait_s), tolerance_s_(tolerance_s), sources_(antennas) {}

    void push(std::size_t antenna, ObservationData epoch, double now_s) {
        Source& source = sources_[antenna];
        if ((last_out_ && epoch.time - *last_out_ < tolerance_s_) ||
            (source.newest && epoch.time - *source.newest < 1e-3)) {
            ++late_;
            return;
        }
        source.newest = epoch.time;
        source.waiting.push_back({std::move(epoch), now_s});
    }

    /// The antenna sends nothing any more.
    void close(std::size_t antenna) { sources_[antenna].open = false; }

    /// The next epoch that is complete or has waited long enough.
    std::optional<Epoch> pop(double now_s) {
        const Part* earliest = earliestPart();
        if (earliest == nullptr) {
            return std::nullopt;
        }
        const GNSSTime time = earliest->epoch.time;
        bool complete = true;
        double first = std::numeric_limits<double>::infinity();
        for (const Source& source : sources_) {
            if (source.waiting.empty()) {
                complete = complete && !source.open;
            } else if (matches(source.waiting.front(), time)) {
                first = std::min(first, source.waiting.front().arrival_s);
            }
        }
        if (!complete && now_s < first + max_wait_s_) {
            return std::nullopt;
        }
        Epoch out;
        out.time = time;
        out.first_arrival_s = first;
        out.last_arrival_s = first;
        for (Source& source : sources_) {
            if (!source.waiting.empty() && matches(source.waiting.front(), time)) {
                out.last_arrival_s = std::max(out.last_arrival_s, source.waiting.front().arrival_s);
                out.antennas.push_back(std::move(source.waiting.front().epoch));
                source.waiting.pop_front();
                ++out.present;
            } else {
                out.antennas.emplace_back(time);
            }
        }
        last_out_ = time;
        return out;
    }

    /// When pop() will give an epoch although nothing arrives; none: never.
    std::optional<double> deadline() const {
        const Part* earliest = earliestPart();
        if (earliest == nullptr || !std::isfinite(max_wait_s_)) {
            return std::nullopt;
        }
        double first = std::numeric_limits<double>::infinity();
        for (const Source& source : sources_) {
            if (!source.waiting.empty() && matches(source.waiting.front(), earliest->epoch.time)) {
                first = std::min(first, source.waiting.front().arrival_s);
            }
        }
        return first + max_wait_s_;
    }

    /// Parts dropped: after their epoch went out, or not newer than the one before.
    std::size_t late() const { return late_; }

private:
    struct Part {
        ObservationData epoch;
        double arrival_s;
    };
    struct Source {
        std::deque<Part> waiting;
        std::optional<GNSSTime> newest;
        bool open = true;
    };

    bool matches(const Part& part, const GNSSTime& time) const {
        return std::abs(part.epoch.time - time) < tolerance_s_;
    }

    const Part* earliestPart() const {
        const Part* earliest = nullptr;
        for (const Source& source : sources_) {
            if (!source.waiting.empty() &&
                (earliest == nullptr || source.waiting.front().epoch.time < earliest->epoch.time)) {
                earliest = &source.waiting.front();
            }
        }
        return earliest;
    }

    double max_wait_s_;
    double tolerance_s_;
    std::vector<Source> sources_;
    std::optional<GNSSTime> last_out_;
    std::size_t late_ = 0;
};

}  // namespace attitude
}  // namespace libgnss
