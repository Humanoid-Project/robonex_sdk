#include <gtest/gtest.h>

#include <cmath>

#include "robonex/common/error.hpp"
#include "robonex/safety/foot_roll.hpp"
#include "robonex/safety/limits.hpp"

using namespace robonex;

TEST(Limits, StopLimitContainsCommandLimit) {
    for (int motor_id = 1; motor_id <= 12; ++motor_id) {
        auto command = safety::joint_limit_for(motor_id, 0.0);
        auto stop = safety::stop_limit_for(motor_id);
        EXPECT_LE(stop.first, command.first);
        EXPECT_GE(stop.second, command.second);
    }
}

TEST(FootRoll, ClipBringsRollInsideLimit) {
    const std::array<double, 6> coeffs = {-0.001195, 0.498159, 0.491024, -0.105182, -0.031960, 0.006356};
    const double limit = 12.0 * M_PI / 180.0;
    auto [upper, lower] = safety::clip_foot_roll(0.45, 0.45, {-0.6, 0.5}, {-0.6, 0.5}, coeffs, limit);
    EXPECT_LE(safety::foot_roll(upper, lower, coeffs), limit + 1e-9);
}
