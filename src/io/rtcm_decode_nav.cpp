#include "../../include/libgnss++/io/rtcm.hpp"
#include "../../include/libgnss++/io/ntrip.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>

#ifndef _WIN32
#include <netdb.h>
#include <sys/socket.h>
#include <cerrno>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

#include "rtcm_internal.hpp"


namespace libgnss {
namespace io {
using namespace rtcm_internal;

bool RTCMProcessor::decodeEphemerisMessage(const RTCMMessage& message, NavigationData& nav_data) {
    int bit_pos = 0;
    const uint64_t message_number = readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 12);
    bit_pos += 12;

    if (message.type == RTCMMessageType::RTCM_1019) {
        if (message.data.size() * 8U < 488U || message_number != 1019U) {
            return false;
        }

        const uint8_t prn = static_cast<uint8_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 6));
        bit_pos += 6;
        if (prn == 0 || prn > 32) {
            return false;
        }

        Ephemeris eph;
        eph.satellite = SatelliteId(GNSSSystem::GPS, prn);
        const auto week_mod = static_cast<uint16_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 10));
        eph.week = static_cast<uint16_t>(reference_time_ ? adjustGpsWeek(week_mod, reference_time_->week) :
                                                      adjustGpsWeek(week_mod));
        bit_pos += 10;
        eph.ura = static_cast<uint8_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 4));
        eph.sv_accuracy = uraMetersFromIndex(eph.ura);
        bit_pos += 4;
        bit_pos += 2;  // code on L2
        eph.idot = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 14)) *
                   kPow2Neg43 * kSemiCircleToRadians;
        eph.i_dot = eph.idot;
        bit_pos += 14;
        eph.iode = static_cast<uint16_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 8));
        bit_pos += 8;
        const double toc = static_cast<double>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * 16.0;
        bit_pos += 16;
        eph.af2 = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 8)) * kPow2Neg55;
        bit_pos += 8;
        eph.af1 = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * kPow2Neg43;
        bit_pos += 16;
        eph.af0 = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 22)) * kPow2Neg31;
        bit_pos += 22;
        eph.iodc = static_cast<uint16_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 10));
        bit_pos += 10;
        eph.crs = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * kPow2Neg5;
        bit_pos += 16;
        eph.delta_n = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 16)) *
                      kPow2Neg43 * kSemiCircleToRadians;
        bit_pos += 16;
        eph.m0 = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 32)) *
                 kPow2Neg31 * kSemiCircleToRadians;
        bit_pos += 32;
        eph.cuc = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * kPow2Neg29;
        bit_pos += 16;
        eph.e = static_cast<double>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 32)) * kPow2Neg33;
        bit_pos += 32;
        eph.cus = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * kPow2Neg29;
        bit_pos += 16;
        eph.sqrt_a = static_cast<double>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 32)) * kPow2Neg19;
        bit_pos += 32;
        eph.toes = static_cast<double>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * 16.0;
        bit_pos += 16;
        eph.cic = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * kPow2Neg29;
        bit_pos += 16;
        eph.omega0 = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 32)) *
                     kPow2Neg31 * kSemiCircleToRadians;
        bit_pos += 32;
        eph.cis = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * kPow2Neg29;
        bit_pos += 16;
        eph.i0 = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 32)) *
                 kPow2Neg31 * kSemiCircleToRadians;
        bit_pos += 32;
        eph.crc = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 16)) * kPow2Neg5;
        bit_pos += 16;
        eph.omega = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 32)) *
                    kPow2Neg31 * kSemiCircleToRadians;
        bit_pos += 32;
        eph.omega_dot = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 24)) *
                        kPow2Neg43 * kSemiCircleToRadians;
        bit_pos += 24;
        eph.tgd = static_cast<double>(
            readSignedBits(message.data.data(), message.data.size(), bit_pos, 8)) * kPow2Neg31;
        bit_pos += 8;
        eph.health = static_cast<uint16_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 6));
        eph.sv_health = static_cast<double>(eph.health);
        bit_pos += 6;
        bit_pos += 1;
        bit_pos += 1;

        eph.toe = GNSSTime(eph.week, eph.toes);
        eph.toc = GNSSTime(eph.week, toc);
        eph.valid = true;
        nav_data.addEphemeris(eph);
        return true;
    }

    if (message.type == RTCMMessageType::RTCM_1020) {
        if (message.data.size() * 8U < 360U || message_number != 1020U) {
            return false;
        }

        const uint8_t prn = static_cast<uint8_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 6));
        bit_pos += 6;
        if (prn == 0 || prn > 32) {
            return false;
        }

        Ephemeris eph;
        eph.satellite = SatelliteId(GNSSSystem::GLONASS, prn);
        eph.glonass_frequency_channel = static_cast<int>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 5)) - 7;
        eph.glonass_frequency_channel_present = true;
        bit_pos += 5;
        bit_pos += 4;
        const double tk_h = static_cast<double>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 5));
        bit_pos += 5;
        const double tk_m = static_cast<double>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 6));
        bit_pos += 6;
        const double tk_s = static_cast<double>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 1)) * 30.0;
        bit_pos += 1;
        const uint8_t bn = static_cast<uint8_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 1));
        bit_pos += 1;
        bit_pos += 1;
        const uint8_t tb = static_cast<uint8_t>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 7));
        bit_pos += 7;
        eph.glonass_velocity.x() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 24)) * kPow2Neg20 * 1e3;
        bit_pos += 24;
        eph.glonass_position.x() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 27)) * kPow2Neg11 * 1e3;
        bit_pos += 27;
        eph.glonass_acceleration.x() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 5)) * kPow2Neg30 * 1e3;
        bit_pos += 5;
        eph.glonass_velocity.y() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 24)) * kPow2Neg20 * 1e3;
        bit_pos += 24;
        eph.glonass_position.y() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 27)) * kPow2Neg11 * 1e3;
        bit_pos += 27;
        eph.glonass_acceleration.y() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 5)) * kPow2Neg30 * 1e3;
        bit_pos += 5;
        eph.glonass_velocity.z() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 24)) * kPow2Neg20 * 1e3;
        bit_pos += 24;
        eph.glonass_position.z() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 27)) * kPow2Neg11 * 1e3;
        bit_pos += 27;
        eph.glonass_acceleration.z() = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 5)) * kPow2Neg30 * 1e3;
        bit_pos += 5;
        bit_pos += 1;
        eph.glonass_gamn = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 11)) * kPow2Neg40;
        bit_pos += 11;
        bit_pos += 3;
        eph.glonass_taun = static_cast<double>(
            readSignMagnitudeBits(message.data.data(), message.data.size(), bit_pos, 22)) * kPow2Neg30;
        bit_pos += 22;
        bit_pos += 5;
        eph.glonass_age = static_cast<int>(
            readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 5));
        bit_pos += 5;
        bit_pos += 1;
        bit_pos += 4;
        bit_pos += 11;
        bit_pos += 2;
        bit_pos += 1;
        bit_pos += 11;
        bit_pos += 32;
        bit_pos += 5;
        bit_pos += 22;
        bit_pos += 1;
        bit_pos += 7;

        eph.health = bn;
        eph.sv_health = static_cast<double>(bn);
        eph.iode = tb & 0x7FU;
        const GNSSTime current_utc = gpstToUtcApprox(reference_time_ ? *reference_time_ : currentGpstApprox());
        const GNSSTime tof_utc = alignUtcTimeOfDay(tk_h * 3600.0 + tk_m * 60.0 + tk_s - 10800.0, current_utc);
        const GNSSTime toe_utc = alignUtcTimeOfDay(static_cast<double>(tb) * 900.0 - 10800.0, current_utc);
        eph.tof = utcToGpstApprox(tof_utc);
        eph.toe = utcToGpstApprox(toe_utc);
        eph.week = static_cast<uint16_t>(eph.toe.week);
        eph.valid = true;
        glonass_frequency_channels_[eph.satellite] = eph.glonass_frequency_channel;
        nav_data.addEphemeris(eph);
        return true;
    }

    if (message.type == RTCMMessageType::RTCM_1045 ||
        message.type == RTCMMessageType::RTCM_1046) {
        // RTCM 10403.3 3.5.13: Galileo F/NAV (1045) and I/NAV (1046)
        // ephemerides. Field layout and scaling follow RTKLIB
        // decode_type1045/1046.
        const bool inav = message.type == RTCMMessageType::RTCM_1046;
        const size_t required_bits = inav ? 502U : 496U;
        if (message.data.size() * 8U < required_bits ||
            message_number != static_cast<uint64_t>(message.type)) {
            return false;
        }
        const uint8_t* data = message.data.data();
        const size_t size = message.data.size();
        const auto u = [&](int bits) {
            const uint64_t value = readUnsignedBits(data, size, bit_pos, bits);
            bit_pos += bits;
            return value;
        };
        const auto s = [&](int bits) {
            const int64_t value = readSignedBits(data, size, bit_pos, bits);
            bit_pos += bits;
            return static_cast<double>(value);
        };

        const uint8_t prn = static_cast<uint8_t>(u(6));
        if (prn == 0 || prn > 36) {
            return false;
        }
        Ephemeris eph;
        eph.satellite = SatelliteId(GNSSSystem::Galileo, prn);
        const int gst_week = static_cast<int>(u(12));
        eph.iode = static_cast<uint16_t>(u(10));
        eph.iodc = eph.iode;
        const uint8_t sisa = static_cast<uint8_t>(u(8));
        eph.ura = sisa;
        eph.sv_accuracy = galileoSisaMeters(sisa);
        eph.idot = s(14) * kPow2Neg43 * kSemiCircleToRadians;
        eph.i_dot = eph.idot;
        const double toc = static_cast<double>(u(14)) * 60.0;
        eph.af2 = s(6) * kPow2Neg59;
        eph.af1 = s(21) * kPow2Neg46;
        eph.af0 = s(31) * kPow2Neg34;
        eph.crs = s(16) * kPow2Neg5;
        eph.delta_n = s(16) * kPow2Neg43 * kSemiCircleToRadians;
        eph.m0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.cuc = s(16) * kPow2Neg29;
        eph.e = static_cast<double>(u(32)) * kPow2Neg33;
        eph.cus = s(16) * kPow2Neg29;
        eph.sqrt_a = static_cast<double>(u(32)) * kPow2Neg19;
        eph.toes = static_cast<double>(u(14)) * 60.0;
        eph.cic = s(16) * kPow2Neg29;
        eph.omega0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.cis = s(16) * kPow2Neg29;
        eph.i0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.crc = s(16) * kPow2Neg5;
        eph.omega = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.omega_dot = s(24) * kPow2Neg43 * kSemiCircleToRadians;
        eph.tgd = s(10) * kPow2Neg32;  // BGD E5a/E1
        int svh = 0;
        if (inav) {
            eph.tgd_secondary = s(10) * kPow2Neg32;  // BGD E5b/E1
            const int e5b_hs = static_cast<int>(u(2));
            const int e5b_dvs = static_cast<int>(u(1));
            const int e1_hs = static_cast<int>(u(2));
            const int e1_dvs = static_cast<int>(u(1));
            svh = (e5b_hs << 7) | (e5b_dvs << 6) | (e1_hs << 1) | e1_dvs;
            // RINEX data-source word: I/NAV E1-B, clock referenced to E5b/E1.
            eph.data_source_code =
                galileo_data_source::kInavE1B | galileo_data_source::kClockE5bE1;
            eph.navigation_message_type = NavigationMessageType::INAV;
        } else {
            const int e5a_hs = static_cast<int>(u(2));
            const int e5a_dvs = static_cast<int>(u(1));
            svh = (e5a_hs << 4) | (e5a_dvs << 3);
            // RINEX data-source word: F/NAV E5a-I, clock referenced to E5a/E1.
            eph.data_source_code =
                galileo_data_source::kFnavE5aI | galileo_data_source::kClockE5aE1;
            eph.navigation_message_type = NavigationMessageType::FNAV;
        }
        // Keep the full Galileo health word: E5b HS occupies bits 7-8, so an
        // 8-bit store would wrap HS=2 (word 256) to "healthy".
        eph.health = static_cast<uint16_t>(svh);
        eph.sv_health = static_cast<double>(svh);
        // Galileo week in the libgnss++/RINEX convention is aligned with the
        // GPS week: GST week + 1024.
        const int week = gst_week + 1024;
        eph.week = static_cast<uint16_t>(week);
        eph.toe = GNSSTime(week, eph.toes);
        eph.toc = GNSSTime(week, toc);
        eph.valid = true;
        nav_data.addEphemeris(eph);
        return true;
    }

    if (message.type == RTCMMessageType::RTCM_1042) {
        // RTCM 10403.3 BeiDou ephemeris. Layout and scaling follow RTKLIB
        // decode_type1042. toe/toc are BDT in the message; the library keeps
        // them in GPST exactly as the RINEX reader does (BDT week + 1356,
        // + 14 s), with the raw BDT toe seconds in `toes` and the BDT week in
        // `week`. GEO handling lives in the satellite position code and is
        // keyed on the PRN, so nothing GEO specific is needed here.
        if (message.data.size() * 8U < 511U || message_number != 1042U) {
            return false;
        }
        const uint8_t* data = message.data.data();
        const size_t size = message.data.size();
        const auto u = [&](int bits) {
            const uint64_t value = readUnsignedBits(data, size, bit_pos, bits);
            bit_pos += bits;
            return value;
        };
        const auto s = [&](int bits) {
            const int64_t value = readSignedBits(data, size, bit_pos, bits);
            bit_pos += bits;
            return static_cast<double>(value);
        };

        const uint8_t prn = static_cast<uint8_t>(u(6));
        if (prn == 0 || prn > 63) {
            return false;
        }
        Ephemeris eph;
        eph.satellite = SatelliteId(GNSSSystem::BeiDou, prn);
        int bdt_week = static_cast<int>(u(13));
        const uint8_t sva = static_cast<uint8_t>(u(4));
        eph.ura = sva;
        eph.sv_accuracy = uraMetersFromIndex(sva);
        eph.idot = s(14) * kPow2Neg43 * kSemiCircleToRadians;
        eph.i_dot = eph.idot;
        eph.iode = static_cast<uint16_t>(u(5));  // AODE
        double toc = static_cast<double>(u(17)) * 8.0;
        eph.af2 = s(11) * kPow2Neg66;
        eph.af1 = s(22) * kPow2Neg50;
        eph.af0 = s(24) * kPow2Neg33;
        eph.iodc = static_cast<uint16_t>(u(5));  // AODC
        eph.crs = s(18) * kPow2Neg6;
        eph.delta_n = s(16) * kPow2Neg43 * kSemiCircleToRadians;
        eph.m0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.cuc = s(18) * kPow2Neg31;
        eph.e = static_cast<double>(u(32)) * kPow2Neg33;
        eph.cus = s(18) * kPow2Neg31;
        eph.sqrt_a = static_cast<double>(u(32)) * kPow2Neg19;
        eph.toes = static_cast<double>(u(17)) * 8.0;
        // Some casters count the toe of a Sunday morning on from the week before
        // (up to 1048568 s fit in the field). The orbit model takes toes as
        // seconds of the week: left as sent, the satellite is 6.9 degrees off.
        if (eph.toes >= 604800.0) {
            eph.toes -= 604800.0;
            ++bdt_week;
            toc -= 604800.0;
        }
        eph.cic = s(18) * kPow2Neg31;
        eph.omega0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.cis = s(18) * kPow2Neg31;
        eph.i0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.crc = s(18) * kPow2Neg6;
        eph.omega = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.omega_dot = s(24) * kPow2Neg43 * kSemiCircleToRadians;
        eph.tgd = s(10) * 1e-10;            // TGD1 (B1/B3)
        eph.tgd_secondary = s(10) * 1e-10;  // TGD2 (B2/B3)
        const int svh = static_cast<int>(u(1));
        eph.health = static_cast<uint16_t>(svh);
        eph.sv_health = static_cast<double>(svh);

        // Some casters count toe on from the week before (week 906, 626400 s).
        // The orbit model takes the seconds of the toe's own week.
        while (eph.toes >= 604800.0) {
            eph.toes -= 604800.0;
            ++bdt_week;
        }
        eph.week = static_cast<uint16_t>(bdt_week);
        eph.toe = GNSSTime(bdt_week + kBdtWeekOffset, eph.toes) + kBdtToGpstSeconds;
        eph.toc = GNSSTime(bdt_week + kBdtWeekOffset, toc) + kBdtToGpstSeconds;
        // toc is the epoch nearest toe, as a RINEX record's calendar date is.
        if (eph.toc - eph.toe > 302400.0) {
            eph.toc = eph.toc - 604800.0;
        } else if (eph.toc - eph.toe < -302400.0) {
            eph.toc = eph.toc + 604800.0;
        }
        eph.valid = true;
        nav_data.addEphemeris(eph);
        return true;
    }

    if (message.type == RTCMMessageType::RTCM_1044) {
        // RTCM 10403.3 QZSS ephemeris. Layout and scaling follow RTKLIB
        // decode_type1044. The 4-bit satellite field is the PRN within the QZSS
        // range (1 -> PRN 193, "J01"); the library stores QZSS PRNs as printed
        // in RINEX (J01 -> 1), like its MSM decoder.
        if (message.data.size() * 8U < 485U || message_number != 1044U) {
            return false;
        }
        const uint8_t* data = message.data.data();
        const size_t size = message.data.size();
        const auto u = [&](int bits) {
            const uint64_t value = readUnsignedBits(data, size, bit_pos, bits);
            bit_pos += bits;
            return value;
        };
        const auto s = [&](int bits) {
            const int64_t value = readSignedBits(data, size, bit_pos, bits);
            bit_pos += bits;
            return static_cast<double>(value);
        };

        const uint8_t prn = static_cast<uint8_t>(u(4));
        if (prn == 0 || prn > 10) {
            return false;
        }
        Ephemeris eph;
        eph.satellite = SatelliteId(GNSSSystem::QZSS, prn);
        const double toc = static_cast<double>(u(16)) * 16.0;
        eph.af2 = s(8) * kPow2Neg55;
        eph.af1 = s(16) * kPow2Neg43;
        eph.af0 = s(22) * kPow2Neg31;
        eph.iode = static_cast<uint16_t>(u(8));
        eph.crs = s(16) * kPow2Neg5;
        eph.delta_n = s(16) * kPow2Neg43 * kSemiCircleToRadians;
        eph.m0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.cuc = s(16) * kPow2Neg29;
        eph.e = static_cast<double>(u(32)) * kPow2Neg33;
        eph.cus = s(16) * kPow2Neg29;
        eph.sqrt_a = static_cast<double>(u(32)) * kPow2Neg19;
        eph.toes = static_cast<double>(u(16)) * 16.0;
        eph.cic = s(16) * kPow2Neg29;
        eph.omega0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.cis = s(16) * kPow2Neg29;
        eph.i0 = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.crc = s(16) * kPow2Neg5;
        eph.omega = s(32) * kPow2Neg31 * kSemiCircleToRadians;
        eph.omega_dot = s(24) * kPow2Neg43 * kSemiCircleToRadians;
        eph.idot = s(14) * kPow2Neg43 * kSemiCircleToRadians;
        eph.i_dot = eph.idot;
        (void)u(2);  // L2 code indicator
        const auto week_mod = static_cast<uint16_t>(u(10));
        eph.week = static_cast<uint16_t>(reference_time_ ? adjustGpsWeek(week_mod, reference_time_->week) :
                                                      adjustGpsWeek(week_mod));
        const uint8_t sva = static_cast<uint8_t>(u(4));
        eph.ura = sva;
        eph.sv_accuracy = uraMetersFromIndex(sva);
        eph.health = static_cast<uint16_t>(u(6));
        eph.sv_health = static_cast<double>(eph.health);
        eph.tgd = s(8) * kPow2Neg31;
        eph.iodc = static_cast<uint16_t>(u(10));
        // The trailing fit-interval flag has no field in Ephemeris.

        eph.toe = GNSSTime(eph.week, eph.toes);
        eph.toc = GNSSTime(eph.week, toc);
        if (eph.toc - eph.toe > 302400.0) {
            eph.toc = eph.toc - 604800.0;
        } else if (eph.toc - eph.toe < -302400.0) {
            eph.toc = eph.toc + 604800.0;
        }
        eph.valid = true;
        nav_data.addEphemeris(eph);
        return true;
    }

    return false;
}


bool RTCMProcessor::decodeSSRCorrections(const RTCMMessage& message,
                                         std::vector<RTCMSSRCorrection>& corrections) {
    corrections.clear();
    if (!message.valid || message.data.empty() || !isSupportedSsrMessageType(message.type)) {
        return false;
    }

    const uint64_t message_number =
        readUnsignedBits(message.data.data(), message.data.size(), 0, 12);
    if (message_number != static_cast<uint16_t>(message.type)) {
        return false;
    }

    const auto descriptor = ssrDescriptorForMessageType(message.type);
    if (descriptor.system == GNSSSystem::UNKNOWN) {
        return false;
    }

    SsrHeader header;
    const bool orbit_message =
        isSsrOrbitMessageType(message.type) || isSsrCombinedMessageType(message.type);
    const bool clock_message =
        isSsrClockMessageType(message.type) || isSsrCombinedMessageType(message.type);
    const bool code_bias_message = isSsrCodeBiasMessageType(message.type);
    const bool ura_message = isSsrUraMessageType(message.type);
    const bool high_rate_clock_message = isSsrHighRateClockMessageType(message.type);
    const bool header_ok = orbit_message
        ? decodeSsrOrbitHeader(message, descriptor, header)
        : decodeSsrClockHeader(message, descriptor, header);
    if (!header_ok) {
        return false;
    }

    int bit_pos = header.bit_pos;
    const size_t data_bits = message.data.size() * 8U;
    corrections.reserve(static_cast<size_t>(header.satellite_count));

    for (int index = 0; index < header.satellite_count; ++index) {
        RTCMSSRCorrection correction;
        correction.time = header.time;
        correction.update_interval_seconds = header.update_interval_seconds;
        correction.issue_of_data = static_cast<uint8_t>(header.issue_of_data);
        correction.provider_id = header.provider_id;
        correction.solution_id = header.solution_id;
        correction.reference_datum = header.refd != 0;

        if (orbit_message) {
            const int required_bits =
                descriptor.prn_bits + descriptor.iode_bits + descriptor.iodcrc_bits + 121;
            if (static_cast<size_t>(bit_pos + required_bits) > data_bits) {
                return false;
            }

            const uint64_t raw_prn = readUnsignedBits(
                message.data.data(), message.data.size(), bit_pos, descriptor.prn_bits);
            bit_pos += descriptor.prn_bits;
            const uint8_t prn = decodeSsrPrn(descriptor, raw_prn);
            if (prn == 0) {
                return false;
            }
            correction.satellite = SatelliteId(descriptor.system, prn);
            correction.iode = static_cast<int>(
                readUnsignedBits(message.data.data(), message.data.size(), bit_pos, descriptor.iode_bits));
            bit_pos += descriptor.iode_bits;
            if (descriptor.iodcrc_bits > 0) {
                correction.iodcrc = static_cast<int>(
                    readUnsignedBits(message.data.data(), message.data.size(), bit_pos, descriptor.iodcrc_bits));
                bit_pos += descriptor.iodcrc_bits;
            }
            correction.orbit_delta_rac_m.x() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 22)) * 1e-4;
            bit_pos += 22;
            correction.orbit_delta_rac_m.y() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 20)) * 4e-4;
            bit_pos += 20;
            correction.orbit_delta_rac_m.z() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 20)) * 4e-4;
            bit_pos += 20;
            correction.orbit_rate_rac_mps.x() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 21)) * 1e-6;
            bit_pos += 21;
            correction.orbit_rate_rac_mps.y() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 19)) * 4e-6;
            bit_pos += 19;
            correction.orbit_rate_rac_mps.z() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 19)) * 4e-6;
            bit_pos += 19;
            correction.has_orbit = true;
        }

        if (clock_message) {
            const int required_bits = orbit_message ? 70 : (descriptor.prn_bits + 70);
            if (static_cast<size_t>(bit_pos + required_bits) > data_bits) {
                return false;
            }

            if (!orbit_message) {
                const uint64_t raw_prn = readUnsignedBits(
                    message.data.data(), message.data.size(), bit_pos, descriptor.prn_bits);
                bit_pos += descriptor.prn_bits;
                const uint8_t prn = decodeSsrPrn(descriptor, raw_prn);
                if (prn == 0) {
                    return false;
                }
                correction.satellite = SatelliteId(descriptor.system, prn);
            }
            correction.clock_delta_poly.x() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 22)) * 1e-4;
            bit_pos += 22;
            correction.clock_delta_poly.y() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 21)) * 1e-6;
            bit_pos += 21;
            correction.clock_delta_poly.z() = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 27)) * 2e-8;
            bit_pos += 27;
            correction.has_clock = true;
        }

        if (code_bias_message) {
            const int required_bits = descriptor.prn_bits + 5;
            if (static_cast<size_t>(bit_pos + required_bits) > data_bits) {
                return false;
            }
            const uint64_t raw_prn = readUnsignedBits(
                message.data.data(), message.data.size(), bit_pos, descriptor.prn_bits);
            bit_pos += descriptor.prn_bits;
            const uint8_t prn = decodeSsrPrn(descriptor, raw_prn);
            if (prn == 0) {
                return false;
            }
            correction.satellite = SatelliteId(descriptor.system, prn);

            const uint8_t num_biases = static_cast<uint8_t>(
                readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 5));
            bit_pos += 5;
            for (uint8_t bias_index = 0; bias_index < num_biases; ++bias_index) {
                if (static_cast<size_t>(bit_pos + 19) > data_bits) {
                    return false;
                }
                const uint8_t signal_id = static_cast<uint8_t>(
                    readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 5));
                bit_pos += 5;
                const double bias_m = static_cast<double>(
                    readSignedBits(message.data.data(), message.data.size(), bit_pos, 14)) * 0.01;
                bit_pos += 14;
                correction.code_bias_m[signal_id] = bias_m;
            }
            correction.has_code_bias = !correction.code_bias_m.empty();
        }

        if (ura_message) {
            const int required_bits = descriptor.prn_bits + 6;
            if (static_cast<size_t>(bit_pos + required_bits) > data_bits) {
                return false;
            }
            const uint64_t raw_prn = readUnsignedBits(
                message.data.data(), message.data.size(), bit_pos, descriptor.prn_bits);
            bit_pos += descriptor.prn_bits;
            const uint8_t prn = decodeSsrPrn(descriptor, raw_prn);
            if (prn == 0) {
                return false;
            }
            correction.satellite = SatelliteId(descriptor.system, prn);
            correction.ura_index = static_cast<uint8_t>(
                readUnsignedBits(message.data.data(), message.data.size(), bit_pos, 6));
            bit_pos += 6;
            correction.ura_sigma_m = uraMetersFromSsrIndex(correction.ura_index);
            correction.has_ura = true;
        }

        if (high_rate_clock_message) {
            const int required_bits = descriptor.prn_bits + 22;
            if (static_cast<size_t>(bit_pos + required_bits) > data_bits) {
                return false;
            }
            const uint64_t raw_prn = readUnsignedBits(
                message.data.data(), message.data.size(), bit_pos, descriptor.prn_bits);
            bit_pos += descriptor.prn_bits;
            const uint8_t prn = decodeSsrPrn(descriptor, raw_prn);
            if (prn == 0) {
                return false;
            }
            correction.satellite = SatelliteId(descriptor.system, prn);
            correction.high_rate_clock_m = static_cast<double>(
                readSignedBits(message.data.data(), message.data.size(), bit_pos, 22)) * 1e-4;
            bit_pos += 22;
            correction.has_high_rate_clock = true;
        }

        corrections.push_back(correction);
    }

    return !corrections.empty();
}


uint32_t RTCMProcessor::calculateCRC24(const uint8_t* data, size_t length) {
    uint32_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        const uint8_t table_index = static_cast<uint8_t>(((crc >> 16) ^ data[i]) & 0xFFU);
        crc = (crc << 8) ^ crc24q_table[table_index];
    }
    return crc & 0x00FFFFFF;
}


int64_t RTCMProcessor::getBits(const uint8_t* data, size_t data_size, int bit_pos, int num_bits) {
    return static_cast<int64_t>(readUnsignedBits(data, data_size, bit_pos, num_bits));
}

} // namespace io
} // namespace libgnss
