#pragma once

#include <cstdint>

namespace libgnss {

/**
 * Read [first, last) when all of it is a plain decimal: an optional sign,
 * digits and at most one point, up to 15 digits after leading zeros.
 *
 * Such a value is an exact integer divided by an exact power of ten, so the one
 * rounding of the division gives the double that strtod() gives, without its
 * cost. Everything else, including exponents and blanks, returns false and is
 * left to the caller's general parser.
 */
inline bool parsePlainDecimal(const char* first, const char* last, double& value) {
    static constexpr double kPowersOfTen[] = {1e0,  1e1,  1e2,  1e3,  1e4,  1e5,  1e6,  1e7,
                                              1e8,  1e9,  1e10, 1e11, 1e12, 1e13, 1e14, 1e15,
                                              1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22};
    constexpr int kMaxDigits = 15;
    constexpr int kMaxDecimals = 22;
    bool negative = false;
    if (first != last && (*first == '-' || *first == '+')) {
        negative = *first == '-';
        ++first;
    }
    std::int64_t digits = 0;
    int digit_count = 0;
    int decimals = 0;
    bool any_digit = false;
    bool after_point = false;
    for (; first != last; ++first) {
        if (*first == '.' && !after_point) {
            after_point = true;
            continue;
        }
        if (*first < '0' || *first > '9') {
            return false;
        }
        any_digit = true;
        digits = digits * 10 + (*first - '0');
        digit_count += digits != 0 ? 1 : 0;
        decimals += after_point ? 1 : 0;
        if (digit_count > kMaxDigits || decimals > kMaxDecimals) {
            return false;
        }
    }
    if (!any_digit) {
        return false;
    }
    const double magnitude = static_cast<double>(digits) / kPowersOfTen[decimals];
    value = negative ? -magnitude : magnitude;
    return true;
}

}  // namespace libgnss
