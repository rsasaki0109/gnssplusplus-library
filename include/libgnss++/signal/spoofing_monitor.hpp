#pragma once

#include <libgnss++/signal/software_receiver.hpp>

#include <string>
#include <vector>

namespace libgnss {
namespace signal {

/// Thresholds of the receiver-side spoofing checks (assessSpoofing()).
struct SpoofingMonitorConfig {
    /// A channel has a second copy of its signal when the strongest other
    /// acquisition peak (AcquisitionResult::second_peak_to_noise) is above
    /// both this and the main peak over `sidelobe_margin`.
    double second_peak_threshold = 5.0;
    double sidelobe_margin = 60.0;
    /// Channels with a second copy that raise the alarm.
    int min_duplicate_prns = 2;
    /// Tracked channels needed for the C/N0 check.
    int min_channels = 5;
    /// Every channel within this spread (standard deviation) and on average
    /// at least `strong_cn0_dbhz`: real satellites arrive at different
    /// strengths (elevation, gain pattern), one transmitter sends them alike.
    double flat_cn0_std_db = 1.0;
    double strong_cn0_dbhz = 45.0;
};

/// What the checks found in one capture.
struct SpoofingAssessment {
    int channels = 0;
    /// PRNs whose acquisition shows two copies of the signal.
    std::vector<int> duplicate_prns;
    bool duplicate_alarm = false;
    double cn0_mean_dbhz = 0.0;
    double cn0_std_db = 0.0;
    bool power_alarm = false;
    bool alarm() const { return duplicate_alarm || power_alarm; }
};

/// Run the checks on the channels of SoftwareReceiver::process().
SpoofingAssessment assessSpoofing(const std::vector<ChannelResult>& channels,
                                  const SpoofingMonitorConfig& config = {});

/// True when one acquisition shows a second copy of the signal.
bool hasSecondPeak(const AcquisitionResult& acquisition, const SpoofingMonitorConfig& config = {});

}  // namespace signal
}  // namespace libgnss
