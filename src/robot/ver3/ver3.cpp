#include "robonex/robot/ver3/ver3.hpp"

#include <cmath>

#include "robonex/robot/robot.hpp"

namespace robonex::robot::ver3 {

namespace {

constexpr double DEG_TO_RAD = M_PI / 180.0;

}  // namespace

const std::vector<int>& motor_ids() {
    static const std::vector<int> ids = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12,
                                         16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27};
    return ids;
}

const std::vector<std::pair<int, Range>>& stop_limits_deg() {
    static const std::vector<std::pair<int, Range>> limits = {
        {1, {-46.8, 44.5}},   {2, {-89.2, 113.8}}, {3, {-145.0, 13.9}}, {4, {-63.6, 4.2}},
        {5, {-38.6, 31.2}},   {6, {-36.2, 28.1}},  {7, {-44.5, 46.8}},  {8, {-113.8, 89.2}},
        {9, {-13.9, 145.0}},  {10, {-4.2, 63.6}},  {11, {-31.2, 38.6}}, {12, {-28.1, 36.2}},
    };
    return limits;
}

const Robot& robot() {
    static const Robot model = [] {
        Robot built;
        built.name = "ver3";
        built.motor_ids = motor_ids();
        for (const auto& [motor_id, bounds] : stop_limits_deg()) {
            built.stop_limits[motor_id] = {bounds.first * DEG_TO_RAD, bounds.second * DEG_TO_RAD};
        }
        built.foot_roll = FootRollClip{
            12.0 * DEG_TO_RAD,
            {-0.001195, 0.498159, 0.491024, -0.105182, -0.031960, 0.006356},
            {{5, 6, 1.0}, {11, 12, -1.0}},
        };
        return built;
    }();
    return model;
}

}  // namespace robonex::robot::ver3
