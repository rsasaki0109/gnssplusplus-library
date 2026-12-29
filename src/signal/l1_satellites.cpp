#include <libgnss++/signal/l1_satellites.hpp>

#include <algorithm>
#include <cstdint>

namespace libgnss {
namespace signal {
namespace {

struct Range {
    GNSSSystem system;
    char letter;
    int offset;  // number of satellite 0
    int first;
    int last;
};

constexpr Range kRanges[] = {{GNSSSystem::GPS, 'G', 0, 1, 32},
                             {GNSSSystem::QZSS, 'J', 192, 1, 9},
                             {GNSSSystem::Galileo, 'E', 300, 1, 36},
                             {GNSSSystem::BeiDou, 'C', 400, 19, 50}};
constexpr int kNonStandardQzssPrn = 198;

const Range* rangeOf(int prn) {
    for (const Range& r : kRanges) {
        if (prn >= r.offset + r.first && prn <= r.offset + r.last && prn != kNonStandardQzssPrn) {
            return &r;
        }
    }
    return nullptr;
}

}  // namespace

std::vector<int> l1Prns(bool qzss, bool galileo, bool beidou) {
    std::vector<int> prns;
    for (const Range& r : kRanges) {
        if ((r.system == GNSSSystem::QZSS && !qzss) || (r.system == GNSSSystem::Galileo && !galileo) ||
            (r.system == GNSSSystem::BeiDou && !beidou)) {
            continue;
        }
        for (int prn = r.offset + r.first; prn <= r.offset + r.last; ++prn) {
            if (rangeOf(prn) != nullptr) {
                prns.push_back(prn);
            }
        }
    }
    return prns;
}

bool isGalileoPrn(int prn) {
    const Range* r = rangeOf(prn);
    return r != nullptr && r->system == GNSSSystem::Galileo;
}

bool isBeidouPrn(int prn) {
    const Range* r = rangeOf(prn);
    return r != nullptr && r->system == GNSSSystem::BeiDou;
}

SatelliteId l1Satellite(int prn) {
    const Range* r = rangeOf(prn);
    return r == nullptr ? SatelliteId() : SatelliteId(r->system, static_cast<uint8_t>(prn - r->offset));
}

SignalType l1SignalType(int prn) {
    switch (l1Satellite(prn).system) {
        case GNSSSystem::QZSS:
            return SignalType::QZS_L1CA;
        case GNSSSystem::Galileo:
            return SignalType::GAL_E1;
        case GNSSSystem::BeiDou:
            return SignalType::BDS_B1C;
        default:
            return SignalType::GPS_L1CA;
    }
}

std::string l1SatelliteName(int prn) {
    const Range* r = rangeOf(prn);
    if (r == nullptr) {
        return "?" + std::to_string(prn);
    }
    const int number = prn - r->offset;
    return r->letter + std::string(number < 10 ? "0" : "") + std::to_string(number);
}

int parseL1Prn(const std::string& text) {
    int offset = 0;
    int count = 999;
    std::string digits = text;
    for (const Range& r : kRanges) {
        if (!text.empty() && text[0] == r.letter) {
            offset = r.offset;
            count = r.last;
            digits = text.substr(1);
        }
    }
    if (digits.empty() || digits.size() > 3 ||
        !std::all_of(digits.begin(), digits.end(), [](char c) { return c >= '0' && c <= '9'; })) {
        return 0;
    }
    const int number = std::stoi(digits);
    if (number < 1 || number > count || rangeOf(offset + number) == nullptr) {
        return 0;
    }
    return offset + number;
}

}  // namespace signal
}  // namespace libgnss
