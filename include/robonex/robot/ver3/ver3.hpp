#pragma once

#include <utility>
#include <vector>

#include "robonex/robot/joints.hpp"

namespace robonex::robot {
struct Robot;
}

namespace robonex::robot::ver3 {

const std::vector<int>& motor_ids();
const std::vector<std::pair<int, Range>>& stop_limits_deg();

const Robot& robot();

}  // namespace robonex::robot::ver3
