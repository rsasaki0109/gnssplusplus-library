#pragma once
// Shared by gnss_multi_antenna (files) and gnss_multi_antenna_live (streams).

#include "cli_numbers.hpp"

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <libgnss++/fusion/antenna_phase_map.hpp>
#include <libgnss++/fusion/attitude.hpp>
#include <libgnss++/fusion/multi_antenna_attitude.hpp>
#include <libgnss++/fusion/multi_antenna_inertial.hpp>

namespace libgnss_apps {

/// "x,y,z"; none if it is not three values.
inline std::optional<libgnss::Vector3d> parseAntennaPlace(const std::string& option, const std::string& value) {
    std::stringstream ss(value);
    std::string item;
    std::vector<double> v;
    while (std::getline(ss, item, ',')) {
        v.push_back(optionDouble(option, item));
    }
    if (v.size() != 3) {
        return std::nullopt;
    }
    return libgnss::Vector3d(v[0], v[1], v[2]);
}

/// The map of --antenna-map; none (degree 0) without a path.
inline libgnss::attitude::AntennaPhaseMap loadAntennaMap(const std::string& path, std::size_t antennas) {
    libgnss::attitude::AntennaPhaseMap map;
    if (!path.empty()) {
        std::ifstream in(path);
        if (!libgnss::attitude::readAntennaPhaseMap(in, &map) || map.metres.cols() != static_cast<Eigen::Index>(antennas)) {
            throw std::runtime_error("no antenna map of " + std::to_string(antennas) + " antennas: " + path);
        }
    }
    return map;
}

/// --antenna-map-out: from the epochs whose carrier phase was fixed.
class AntennaCalibration {
public:
    explicit AntennaCalibration(const Eigen::Matrix3Xd& body) : calibrator_(body) {}

    void add(const libgnss::attitude::MultiAntennaEpoch& epoch, const Eigen::Quaterniond& q, bool with_imu) {
        if (calibrator_.epochs() == 0 || epoch.time - last_ > kIntervalS) {
            calibrator_.add(epoch, q, with_imu ? kInertialSigmaRad : kAloneSigmaRad);
            last_ = epoch.time;
        }
    }

    /// What went wrong, or nothing.
    std::string save(const std::string& path) const {
        const auto found = calibrator_.solve();
        if (found.degree == 0) {
            return "no antenna map from this recording: none foretells the parts of it that were left out. "
                   "Turn and tilt the vehicle more, or for longer";
        }
        std::ofstream out(path);
        libgnss::attitude::writeAntennaPhaseMap(out, found);
        return out.flush() ? "" : "cannot write " + path;
    }

private:
    // For --antenna-map-out: the errors of the attitude that the map must not take for its own.
    static constexpr double kAloneSigmaRad = 0.1;
    static constexpr double kInertialSigmaRad = 0.005;
    static constexpr double kIntervalS = 0.09;
    libgnss::attitude::AntennaPhaseCalibrator calibrator_;
    libgnss::GNSSTime last_;
};

inline Eigen::Matrix3Xd antennaShape(const std::vector<libgnss::Vector3d>& antennas) {
    Eigen::Matrix3Xd body(3, static_cast<Eigen::Index>(antennas.size()));
    for (std::size_t a = 0; a < antennas.size(); ++a) {
        body.col(static_cast<Eigen::Index>(a)) = antennas[a];
    }
    return body;
}

/// The options of the antennas-only solution; false if `option` is none of them.
inline bool parseMultiAntennaOption(const std::string& option, const std::string& value,
                                    libgnss::attitude::MultiAntennaConfig* config) {
    double* target = option == "--carrier-sigma"        ? &config->carrier_sigma_m
                     : option == "--min-margin"         ? &config->min_margin
                     : option == "--max-tilt"           ? &config->max_tilt_deg
                     : option == "--elevation-mask-deg" ? &config->elevation_mask_deg
                     : option == "--min-cn0"            ? &config->min_cn0_dbhz
                                                        : nullptr;
    if (target == nullptr) {
        return false;
    }
    *target = optionDouble(option, value);
    return true;
}

/// The options of the filter with an IMU; false if `option` is none of them.
inline bool parseMultiAntennaInertialOption(const std::string& option, const std::string& value,
                                            libgnss::attitude::MultiAntennaInertialConfig* config) {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    const auto number = [&] { return optionDouble(option, value); };
    if (option == "--initial-heading") {
        config->initial_yaw_rad = (90.0 - number()) * kDeg;
    } else if (option == "--initial-heading-sigma") {
        config->initial_yaw_sigma_rad = number() * kDeg;
    } else if (option == "--rest") {
        config->rest_s = number();
    } else if (option == "--range-rate-sigma") {
        config->range_rate_sigma_mps = number();
    } else if (option == "--gyro-noise") {
        config->gyro_noise = number();
    } else if (option == "--accel-noise") {
        config->accel_noise = number();
    } else if (option == "--multipath-time") {
        config->multipath_time_s = number();
    } else if (option == "--reflections") {
        if (value != "keep" && value != "drop") {
            throw std::invalid_argument("--reflections is keep or drop");
        }
        config->drop_reflections = value == "drop";
    } else if (option == "--imu-check") {
        if (value != "off" && value != "on") {
            throw std::invalid_argument("--imu-check is off or on");
        }
        config->check_imu = value == "on";
    } else {
        return false;
    }
    return true;
}

/// Once, when the IMU has not fitted the antennas for a while. `checked`: with --imu-check on.
inline void warnOfImu(const libgnss::attitude::MultiAntennaInertial& filter, const libgnss::GNSSTime& time, bool checked,
                      bool* warned) {
    if (*warned || filter.imuMisfit() < libgnss::attitude::MultiAntennaInertial::kMisfitS) {
        return;
    }
    *warned = true;
    std::ostringstream text;
    text << std::fixed << std::setprecision(1) << "Warning: the IMU does not fit the antennas, seen at TOW " << time.tow
         << ": vibration that its samples take for turns, a gyro that is off, or axes that are not those of the antennas. "
         << "gnss imu-check tells more" << (checked ? "" : "; --imu-check on trusts the IMU less") << ".\n";
    std::cerr << text.str();
}

inline Eigen::Matrix3d multiAntennaCovariance(const libgnss::attitude::MultiAntennaFix& fix) {
    return fix.information.inverse() * std::max(1.0, fix.chi2 / fix.dof);
}

constexpr const char* kAttitudeColumns =
    "tow,roll_deg,pitch_deg,heading_deg,roll_sigma_deg,pitch_sigma_deg,heading_sigma_deg,"
    "fixed,satellites,margin";

/// One row without the line end. The stream has to be std::fixed.
inline void writeAttitude(std::ostream& out, const libgnss::GNSSTime& time, const Eigen::Quaterniond& q,
                          const Eigen::Matrix3d& covariance, const libgnss::attitude::MultiAntennaFix& fix,
                          std::size_t satellites) {
    const Eigen::Vector3d rpy = libgnss::attitude::fluEnuToFrdNedRpyDegrees(q);
    const Eigen::Vector3d sigma =
        libgnss::attitude::fluEnuToFrdNedRpyCovarianceDeg2(q, covariance).diagonal().cwiseSqrt();
    out << std::setprecision(3) << time.tow << std::setprecision(4);
    for (int k = 0; k < 3; ++k) {
        out << "," << rpy(k);
    }
    for (int k = 0; k < 3; ++k) {
        out << "," << sigma(k);
    }
    out << "," << (fix.fixed ? 1 : 0) << "," << satellites << "," << std::setprecision(1)
        << std::min(fix.margin, 9999.0);
}

}  // namespace libgnss_apps
