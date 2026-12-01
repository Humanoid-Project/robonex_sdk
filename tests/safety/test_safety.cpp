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

TEST(Limits, NonFinitePositionCountsAsExceeded) {
    for (int motor_id = 1; motor_id <= 12; ++motor_id) {
        EXPECT_TRUE(safety::exceeds_joint_limit(NAN, motor_id));
        EXPECT_TRUE(safety::exceeds_stop_limit(NAN, motor_id));
        EXPECT_TRUE(safety::exceeds_joint_limit(INFINITY, motor_id));
        EXPECT_TRUE(safety::exceeds_stop_limit(-INFINITY, motor_id));
        EXPECT_FALSE(safety::exceeds_stop_limit(0.0, motor_id));
    }
}

TEST(Limits, NonFiniteMarginIsRejected) {
    for (double margin : {static_cast<double>(NAN), static_cast<double>(INFINITY), -static_cast<double>(INFINITY)}) {
        EXPECT_THROW(safety::joint_limit_for(3, margin), std::invalid_argument);
        EXPECT_THROW(safety::stop_limit_for(3, margin), std::invalid_argument);
        EXPECT_THROW(safety::exceeds_joint_limit(99.0, 3, margin), std::invalid_argument);
        EXPECT_THROW(safety::exceeds_stop_limit(99.0, 3, margin), std::invalid_argument);
    }
}

TEST(FootRoll, ClipRejectsBadInput) {
    const std::array<double, 6> coeffs = {-0.001195, 0.498159, 0.491024, -0.105182, -0.031960, 0.006356};
    const double limit = 12.0 * M_PI / 180.0;
    EXPECT_THROW(safety::clip_foot_roll(NAN, 0.1, {-0.6, 0.5}, {-0.6, 0.5}, coeffs, limit), std::invalid_argument);
    EXPECT_THROW(safety::clip_foot_roll(0.1, INFINITY, {-0.6, 0.5}, {-0.6, 0.5}, coeffs, limit), std::invalid_argument);
    EXPECT_THROW(safety::clip_foot_roll(0.1, 0.1, {NAN, 0.5}, {-0.6, 0.5}, coeffs, limit), std::invalid_argument);
    EXPECT_THROW(safety::clip_foot_roll(0.1, 0.1, {-0.6, 0.5}, {-0.6, 0.5}, coeffs, NAN), std::invalid_argument);
    EXPECT_THROW(safety::clip_foot_roll(0.1, 0.1, {-0.6, 0.5}, {-0.6, 0.5}, coeffs, 0.0), std::invalid_argument);
    EXPECT_THROW(safety::clip_foot_roll(0.1, 0.1, {-0.6, 0.5}, {-0.6, 0.5}, coeffs, -0.1), std::invalid_argument);
    EXPECT_THROW(safety::clip_foot_roll(0.45, 0.45, {-0.6, 0.5}, {-0.6, 0.5}, coeffs, limit, 0), std::invalid_argument);
    auto bad = coeffs;
    bad[3] = NAN;
    EXPECT_THROW(safety::clip_foot_roll(0.1, 0.1, {-0.6, 0.5}, {-0.6, 0.5}, bad, limit), std::invalid_argument);
    auto [upper, lower] = safety::clip_foot_roll(5.0, 5.0, {-0.6, 0.5}, {-0.6, 0.5}, coeffs, limit, 1);
    EXPECT_TRUE(std::isfinite(upper) && std::isfinite(lower));
}
