#pragma once

#include <libgnss++/fusion/multi_antenna_inertial.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <optional>

namespace libgnss {
namespace attitude {

/// MultiAntennaInertial for data that arrive: the epochs of the antennas come
/// later than IMU samples of the same time.
///
/// The filter itself stays at the last epoch, with the newer samples kept. A
/// copy carried on over those samples is the attitude now. So an epoch gets
/// exactly what it gets from recordings, however late it is.
class MultiAntennaPredictor {
public:
    /// After a longer gap between samples the attitude counts as lost until the antennas have brought its
    /// standard deviation down again: to kFoundRad, or near what it was before.
    static constexpr double kLongestGapS = 0.1;
    static constexpr double kFoundRad = MultiAntennaInertial::kFoundRad;
    /// Where the antennas alone cannot confirm it (fewer than three with data), the standard
    /// deviation has to stay down this long.
    static constexpr double kUnconfirmedS = 1.0;

    MultiAntennaPredictor(const Eigen::Matrix3Xd& antennas_body, const MultiAntennaConfig& antennas,
                          const MultiAntennaInertialConfig& config, const AntennaPhaseMap& map = {})
        : filter_{{antennas_body, antennas, config, map}, {}}, now_(filter_) {}

    /// False: dropped, not newer than the last sample or than the last epoch.
    bool addImu(const ImuSample& sample) {
        if ((newest_ && sample.time <= *newest_) || (epoch_ && sample.time <= *epoch_)) {
            ++dropped_;
            return false;
        }
        if (newest_ && sample.time - *newest_ >= kLongestGapS) {
            if (!gap_end_) {
                enough_rad_ = std::max(kFoundRad, 1.5 * largestSigma(now_.state));
            }
            gap_end_ = sample.time;
        }
        newest_ = sample.time;
        waiting_.push_back(sample);
        now_.add(sample);
        return true;
    }

    /// Whether every sample up to this time is here.
    bool covers(const GNSSTime& time) const { return newest_ && *newest_ >= time; }

    /// Whether there is a sample just before this time, so that the filter gets there.
    bool alive(const GNSSTime& time) const {
        const auto latest = std::find_if(waiting_.rbegin(), waiting_.rend(),
                                        [&](const ImuSample& sample) { return sample.time <= time; });
        const std::optional<GNSSTime> before = latest != waiting_.rend() ? std::optional<GNSSTime>(latest->time) : used_;
        return before && time - *before < kLongestGapS;
    }

    /// None: the filter is past this time already.
    /// `next`: the first sample after the epoch, if it is known but was not added yet.
    std::optional<MultiAntennaFix> processEpoch(const MultiAntennaEpoch& epoch, const ImuSample* next = nullptr) {
        if ((epoch_ && epoch.time <= *epoch_) || (used_ && epoch.time < *used_)) {
            return std::nullopt;
        }
        use(epoch.time);
        if (!waiting_.empty()) {
            next = &waiting_.front();
        }
        if (next) {
            filter_.state.reach(epoch.time, *next);
        }
        const MultiAntennaFix fix = filter_.state.processEpoch(epoch);
        epoch_ = epoch.time;
        if (gap_end_ && epoch.time >= *gap_end_) {
            if (largestSigma(filter_.state) > enough_rad_) {
                found_.reset();
            } else if (!found_) {
                found_ = epoch.time;
            }
            if (found_ && (filter_.state.confirmed() ||
                           (!filter_.state.aligning() && epoch.time - *found_ >= kUnconfirmedS))) {
                gap_end_.reset();
                found_.reset();
            }
        }
        now_ = filter_;
        for (const ImuSample& sample : waiting_) {
            now_.add(sample);
        }
        return fix;
    }

    /// Keeps the samples of the last `horizon_s` only, for want of epochs.
    /// Older epochs are refused from then on.
    void trim(double horizon_s) {
        if (newest_) {
            use(*newest_ - horizon_s);
        }
    }

    /// At the last epoch.
    const MultiAntennaInertial& atEpoch() const { return filter_.state; }
    /// At the last sample.
    const MultiAntennaInertial& atImu() const { return now_.state; }

    /// Initialized, and the attitude found again since the last gap in the IMU.
    bool valid() const { return filter_.state.initialized() && !gap_end_; }
    const std::optional<GNSSTime>& newest() const { return newest_; }
    std::size_t dropped() const { return dropped_; }

private:
    struct Filter {
        MultiAntennaInertial state;
        std::optional<GNSSTime> last;

        void add(const ImuSample& sample) {
            if (last && sample.time - *last >= kLongestGapS) {
                state.bridgeGap(sample.time - *last);
            }
            state.processImu(sample);
            last = sample.time;
        }
    };

    static double largestSigma(const MultiAntennaInertial& state) {
        return std::sqrt(state.attitudeCovariance().diagonal().maxCoeff());
    }

    void use(const GNSSTime& until) {
        while (!waiting_.empty() && waiting_.front().time <= until) {
            filter_.add(waiting_.front());
            used_ = waiting_.front().time;
            waiting_.pop_front();
        }
    }

    Filter filter_;
    Filter now_;
    std::deque<ImuSample> waiting_;
    std::optional<GNSSTime> newest_;
    std::optional<GNSSTime> used_;
    std::optional<GNSSTime> epoch_;
    std::size_t dropped_ = 0;
    std::optional<GNSSTime> gap_end_;
    std::optional<GNSSTime> found_;  // since then the standard deviation is small enough
    double enough_rad_ = 0.0;
};

}  // namespace attitude
}  // namespace libgnss
