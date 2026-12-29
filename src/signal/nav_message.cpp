#include <libgnss++/signal/nav_message.hpp>

#include <libgnss++/io/ubx_nav_decode.hpp>
#include <libgnss++/signal/galileo_e1.hpp>
#include <libgnss++/signal/gps_l1ca.hpp>
#include <libgnss++/signal/l1_satellites.hpp>

#include <algorithm>
#include <cmath>

namespace libgnss {
namespace signal {
namespace {

constexpr double kPi = 3.14159265358979323846;  // of the ICDs: semicircles
constexpr long long kWeekSeconds = 604800;

/// Fills a message from its start, field after field, most significant bit first.
template <std::size_t N>
class BitWriter {
public:
    explicit BitWriter(std::array<uint8_t, N>& bits, std::size_t at) : bits_(bits), at_(at) {}

    BitWriter& u(int count, long long value) {
        for (int i = count - 1; i >= 0; --i) {
            bits_[at_++] = static_cast<uint8_t>((value >> i) & 1);
        }
        return *this;
    }
    /// `value` in units of 2^exponent, held in the range of the field.
    BitWriter& scaled(int count, double value, int exponent, bool with_sign = true) {
        const double top = std::ldexp(1.0, with_sign ? count - 1 : count) - 1.0;
        const double bottom = with_sign ? -top - 1.0 : 0.0;
        const double raw = std::isfinite(value) ? std::round(std::ldexp(value, -exponent)) : 0.0;
        return u(count, static_cast<long long>(std::clamp(raw, bottom, top)));
    }
    BitWriter& semicircles(int count, double radians, int exponent) {
        return scaled(count, std::remainder(radians, 2.0 * kPi) / kPi, exponent);
    }

private:
    std::array<uint8_t, N>& bits_;
    std::size_t at_;
};

/// Week and time of week with the time inside the week.
struct WeekTime {
    long long week;
    long long tow;
};

WeekTime normalised(int week, double tow) {
    const long long t = std::llround(tow);
    const long long weeks = t >= 0 ? t / kWeekSeconds : -((-t + kWeekSeconds - 1) / kWeekSeconds);
    return {week + weeks, t - weeks * kWeekSeconds};
}

/// The last leap second at or before `week`: GPS - UTC after it, and the week
/// and day (1 = Sunday) at whose end it came.
struct LeapSecond {
    int after;
    int week;
    int day;
};

LeapSecond leapSecond(long long week) {
    constexpr LeapSecond kTable[] = {{18, 1929, 7}, {17, 1851, 3}, {16, 1694, 7},
                                     {15, 1512, 4}, {14, 1355, 7}, {13, 990, 5}};
    for (const LeapSecond& leap : kTable) {
        if (week > leap.week) {
            return leap;
        }
    }
    return kTable[std::size(kTable) - 1];
}

/// IS-GPS-200 section 20.3.3.3.1.3: the upper end of each index.
int uraIndex(double metres) {
    constexpr double kUpper[] = {2.4,  3.4,   4.85,  6.85,  9.65,   13.65,  24.0,  48.0,
                                 96.0, 192.0, 384.0, 768.0, 1536.0, 3072.0, 6144.0};
    int index = 0;
    while (index < 15 && !(metres <= kUpper[index])) {
        ++index;
    }
    return index;
}

/// OS SIS ICD Table 92; 255: no accuracy prediction.
int sisaIndex(double metres) {
    if (!(metres >= 0.0) || metres > 6.0) {
        return 255;
    }
    const double index = metres < 0.5   ? metres / 0.01
                         : metres < 1.0 ? 50.0 + (metres - 0.5) / 0.02
                         : metres < 2.0 ? 75.0 + (metres - 1.0) / 0.04
                                        : 100.0 + (metres - 2.0) / 0.16;
    return static_cast<int>(std::lround(index));
}

double secondsOfWeek(const GNSSTime& t) { return std::fmod(t.tow + 604800.0, 604800.0); }

void feedLnav(const ChannelResult& ch, const SatelliteId& sat, io::UBXNavDecoder& decoder,
              std::vector<Ephemeris>& out) {
    const auto raw = [&ch](std::size_t i) -> uint8_t { return ch.bits[i] < 0 ? 1U : 0U; };
    const std::size_t first =
        static_cast<std::size_t>((ch.subframe_start_ms - ch.bit_edge_ms) / 20);
    for (std::size_t j = first; j + kLnavBitsPerSubframe <= ch.bits.size();
         j += kLnavBitsPerSubframe) {
        io::UBXSfrbx message;
        message.system = sat.system;
        message.sv_id = sat.prn;
        for (std::size_t w = 0; w < 10; ++w) {
            LnavWord word{};
            for (std::size_t i = 0; i < word.size(); ++i) {
                word[i] = raw(j + 30 * w + i);
            }
            std::array<uint8_t, 24> data{};
            const std::size_t at = j + 30 * w;
            if (!checkLnavWord(word, raw(at - 2), raw(at - 1), &data)) {
                break;
            }
            uint32_t value = 0;
            for (uint8_t bit : data) {
                value = (value << 1) | bit;
            }
            message.words.push_back(value << 6);
        }
        if (message.words.size() == 10) {
            decoder.pushSfrbx(message, out);
        }
    }
}

void feedInav(const ChannelResult& ch, const SatelliteId& sat, io::UBXNavDecoder& decoder,
              std::vector<Ephemeris>& out) {
    const std::vector<float> soft(ch.bits.begin(), ch.bits.end());
    const std::size_t first = static_cast<std::size_t>((ch.subframe_start_ms - ch.bit_edge_ms) / 4) %
                              static_cast<std::size_t>(kInavSymbolsPerPage);
    for (std::size_t j = first; j + kInavSymbolsPerPage <= soft.size(); j += kInavSymbolsPerPage) {
        const auto page = decodeInavPage(&soft[j]);
        if (!page) {
            continue;
        }
        io::UBXSfrbx message;
        message.system = sat.system;
        message.sv_id = sat.prn;
        message.signal_id = 1;  // E1-B
        message.words.assign(8, 0);
        for (const auto& [part, at] : {std::pair{&page->even, 0U}, std::pair{&page->odd, 128U}}) {
            for (std::size_t i = 0; i < part->size(); ++i) {
                message.words[(at + i) / 32] |= static_cast<uint32_t>((*part)[i]) << (31 - (at + i) % 32);
            }
        }
        decoder.pushSfrbx(message, out);
    }
}

}  // namespace

LnavData lnavData(int week, double tow, const Ephemeris& eph, const IonosphereModel& ionosphere) {
    const WeekTime t = normalised(week, tow);
    LnavData bits{};
    BitWriter<240> out(bits, 48);  // after TLM and HOW
    const int subframe = static_cast<int>(t.tow / 6 % 5) + 1;
    if (subframe == 1) {
        const int iodc = (eph.iodc & 0x300) | (eph.iode & 0xFF);
        out.u(10, t.week % 1024).u(2, eph.data_source_code & 3).u(4, uraIndex(eph.sv_accuracy));
        out.u(6, eph.health & 0x3F).u(2, iodc >> 8).u(1, 0).u(87, 0);
        out.scaled(8, eph.tgd, -31).u(8, iodc).scaled(16, secondsOfWeek(eph.toc), 4, false);
        out.scaled(8, eph.af2, -55).scaled(16, eph.af1, -43).scaled(22, eph.af0, -31);
    } else if (subframe == 2) {
        out.u(8, eph.iode).scaled(16, eph.crs, -5).semicircles(16, eph.delta_n, -43);
        out.semicircles(32, eph.m0, -31).scaled(16, eph.cuc, -29).scaled(32, eph.e, -33, false);
        out.scaled(16, eph.cus, -29).scaled(32, eph.sqrt_a, -19, false);
        out.scaled(16, secondsOfWeek(eph.toe), 4, false);  // fit interval, AODO: zero
    } else if (subframe == 3) {
        out.scaled(16, eph.cic, -29).semicircles(32, eph.omega0, -31).scaled(16, eph.cis, -29);
        out.semicircles(32, eph.i0, -31).scaled(16, eph.crc, -5).semicircles(32, eph.omega, -31);
        out.semicircles(24, eph.omega_dot, -43).u(8, eph.iode).semicircles(14, eph.idot, -43);
    } else if (subframe == 4 && eph.satellite.system == GNSSSystem::GPS && ionosphere.valid) {
        out.u(2, 1).u(6, 56);
        const int alpha_scale[] = {-30, -27, -24, -24};
        const int beta_scale[] = {11, 14, 16, 16};
        for (int i = 0; i < 4; ++i) {
            out.scaled(8, ionosphere.alpha[i], alpha_scale[i]);
        }
        for (int i = 0; i < 4; ++i) {
            out.scaled(8, ionosphere.beta[i], beta_scale[i]);
        }
        const LeapSecond leap = leapSecond(t.week);
        out.u(24, 0).u(32, 0);  // A1, A0: GPS time is UTC but for the leap seconds
        out.u(8, t.tow >> 12).u(8, t.week);
        out.u(8, leap.after).u(8, leap.week).u(8, leap.day).u(8, leap.after);
    } else {
        // A dummy page: SV id 0 and alternating ones and zeros.
        out.u(2, eph.satellite.system == GNSSSystem::QZSS ? 3 : 1).u(6, 0);
        for (int i = 0; i < 176; ++i) {
            out.u(1, 1 - i % 2);
        }
    }
    return bits;
}

InavWord inavWord(int week, double tow, const Ephemeris& eph) {
    const WeekTime t = normalised(week, tow);
    const long long gst_week = ((t.week - 1024) % 4096 + 4096) % 4096;
    InavWord bits{};
    BitWriter<128> out(bits, 0);
    switch (t.tow % 30) {
        case 21:
            out.u(6, 1).u(10, eph.iode).u(14, std::llround(secondsOfWeek(eph.toe) / 60.0));
            out.semicircles(32, eph.m0, -31).scaled(32, eph.e, -33, false);
            out.scaled(32, eph.sqrt_a, -19, false);
            break;
        case 1:
            out.u(6, 2).u(10, eph.iode).semicircles(32, eph.omega0, -31);
            out.semicircles(32, eph.i0, -31).semicircles(32, eph.omega, -31);
            out.semicircles(14, eph.idot, -43);
            break;
        case 23:
            out.u(6, 3).u(10, eph.iode).semicircles(24, eph.omega_dot, -43);
            out.semicircles(16, eph.delta_n, -43).scaled(16, eph.cuc, -29).scaled(16, eph.cus, -29);
            out.scaled(16, eph.crc, -5).scaled(16, eph.crs, -5).u(8, sisaIndex(eph.sv_accuracy));
            break;
        case 3:
            out.u(6, 4).u(10, eph.iode).u(6, eph.satellite.prn).scaled(16, eph.cic, -29);
            out.scaled(16, eph.cis, -29).u(14, std::llround(secondsOfWeek(eph.toc) / 60.0));
            out.scaled(31, eph.af0, -34).scaled(21, eph.af1, -46).scaled(6, eph.af2, -59);
            break;
        case 25:
            out.u(6, 5).u(41, 0);  // ionosphere: coefficients and disturbance flags
            out.scaled(10, eph.tgd, -32).scaled(10, eph.tgd_secondary, -32);
            out.u(2, eph.health >> 7).u(2, eph.health >> 1).u(1, eph.health >> 6).u(1, eph.health);
            out.u(12, gst_week).u(20, t.tow);
            break;
        case 5: {
            const LeapSecond leap = leapSecond(t.week);
            out.u(6, 6).u(32, 0).u(24, 0).u(8, leap.after).u(8, t.tow / 3600).u(8, gst_week);
            out.u(8, leap.week - 1024).u(3, leap.day).u(8, leap.after).u(20, t.tow);
            break;
        }
        default:
            out.u(6, 0).u(2, 2).u(88, 0).u(12, gst_week).u(20, t.tow);
            break;
    }
    return bits;
}

DecodedNavigation decodeNavigation(const std::vector<ChannelResult>& channels, int gps_week) {
    io::UBXNavDecoder decoder;
    DecodedNavigation result;
    for (const ChannelResult& ch : channels) {
        if (!ch.frame_synced || ch.tow_propagated || isBeidouPrn(ch.prn)) {
            continue;
        }
        decoder.setReferenceTime(GNSSTime(gps_week, ch.subframe_start_tow));
        const SatelliteId sat = l1Satellite(ch.prn);
        // Twice: the decoder wants the frames of a set in their order, and the
        // capture can start in the middle of one.
        for (int pass = 0; pass < 2; ++pass) {
            if (sat.system == GNSSSystem::Galileo) {
                feedInav(ch, sat, decoder, result.ephemerides);
            } else {
                feedLnav(ch, sat, decoder, result.ephemerides);
            }
        }
    }
    result.ionosphere = decoder.klobuchar();
    return result;
}

}  // namespace signal
}  // namespace libgnss
