#pragma once

#include <array>
#include <utility>

namespace robonex::safety {

inline constexpr int FOOT_ROLL_ITERATIONS = 8;

double foot_roll(double upper, double lower, const std::array<double, 6>& coeffs);

std::pair<double, double> clip_foot_roll(double upper, double lower, std::pair<double, double> upper_range,
                                         std::pair<double, double> lower_range, const std::array<double, 6>& coeffs,
                                         double limit, int iterations = FOOT_ROLL_ITERATIONS);

}  // namespace robonex::safety
