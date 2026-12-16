#include <libgnss++/signal/spoofing_monitor.hpp>

#include <algorithm>
#include <cmath>

namespace libgnss {
namespace signal {

bool hasSecondPeak(const AcquisitionResult& acq, const SpoofingMonitorConfig& config) {
    return acq.detected && acq.second_peak_to_noise >= config.second_peak_threshold &&
           acq.second_peak_to_noise * config.sidelobe_margin >= acq.peak_to_noise;
}

SpoofingAssessment assessSpoofing(const std::vector<ChannelResult>& channels,
                                  const SpoofingMonitorConfig& config) {
    SpoofingAssessment out;
    std::vector<double> cn0;
    for (const auto& ch : channels) {
        if (!ch.acquisition.detected) {
            continue;
        }
        ++out.channels;
        if (hasSecondPeak(ch.acquisition, config)) {
            out.duplicate_prns.push_back(ch.prn);
        }
        if (ch.cn0_dbhz > 0.0) {
            cn0.push_back(ch.cn0_dbhz);
        }
    }
    std::sort(out.duplicate_prns.begin(), out.duplicate_prns.end());
    out.duplicate_alarm = static_cast<int>(out.duplicate_prns.size()) >= config.min_duplicate_prns;
    if (!cn0.empty()) {
        double sum = 0.0;
        for (double v : cn0) {
            sum += v;
        }
        out.cn0_mean_dbhz = sum / cn0.size();
        double var = 0.0;
        for (double v : cn0) {
            var += (v - out.cn0_mean_dbhz) * (v - out.cn0_mean_dbhz);
        }
        out.cn0_std_db = std::sqrt(var / cn0.size());
    }
    out.power_alarm = static_cast<int>(cn0.size()) >= config.min_channels &&
                      out.cn0_std_db <= config.flat_cn0_std_db &&
                      out.cn0_mean_dbhz >= config.strong_cn0_dbhz;
    return out;
}

}  // namespace signal
}  // namespace libgnss
