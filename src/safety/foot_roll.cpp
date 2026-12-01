#include "robonex/safety/foot_roll.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robonex::safety {

namespace {

double maximum(double a, double b) { return (a >= b || std::isnan(a)) ? a : b; }

double minimum(double a, double b) { return (a <= b || std::isnan(a)) ? a : b; }

double clip(double value, double lower, double upper) { return minimum(maximum(value, lower), upper); }

}  // namespace

double foot_roll(double upper, double lower, const std::array<double, 6>& coeffs) {
    const auto& [c0, c1, c2, c3, c4, c5] = coeffs;
    return c0 + c1 * upper + c2 * lower + c3 * upper * upper + c4 * upper * lower + c5 * lower * lower;
}

std::pair<double, double> clip_foot_roll(double upper, double lower, std::pair<double, double> upper_range,
                                         std::pair<double, double> lower_range, const std::array<double, 6>& coeffs,
                                         double limit, int iterations) {
    const bool finite = std::isfinite(upper) && std::isfinite(lower) && std::isfinite(upper_range.first) &&
                        std::isfinite(upper_range.second) && std::isfinite(lower_range.first) &&
                        std::isfinite(lower_range.second) && std::isfinite(limit) &&
                        std::all_of(coeffs.begin(), coeffs.end(), [](double value) { return std::isfinite(value); });
    if (!finite) {
        throw std::invalid_argument("clip_foot_roll needs finite inputs");
    }
    if (!(limit > 0.0)) {
        throw std::invalid_argument("clip_foot_roll needs a positive limit");
    }
    if (iterations < 1) {
        throw std::invalid_argument("clip_foot_roll needs at least one iteration");
    }
    const auto& [c0, c1, c2, c3, c4, c5] = coeffs;
    (void)c0;
    for (int iteration = 0; iteration < iterations; ++iteration) {
        const double roll = foot_roll(upper, lower, coeffs);
        const double excess = roll - clip(roll, -limit, limit);
        const double d_upper = c1 + 2.0 * c3 * upper + c4 * lower;
        const double d_lower = c2 + c4 * upper + 2.0 * c5 * lower;
        const double step = excess / (d_upper * d_upper + d_lower * d_lower);
        upper = clip(upper - step * d_upper, upper_range.first, upper_range.second);
        lower = clip(lower - step * d_lower, lower_range.first, lower_range.second);
    }
    return {upper, lower};
}

}  // namespace robonex::safety
