#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "robonex/robot/joints.hpp"

namespace robonex::safety {

using robot::Range;

inline constexpr double DEFAULT_LIMIT_MARGIN_RAD = 0.05;

Range joint_limit_for(int motor_id, double margin = DEFAULT_LIMIT_MARGIN_RAD, std::string_view robot = "ver3");
bool exceeds_joint_limit(double position, int motor_id, double margin = DEFAULT_LIMIT_MARGIN_RAD,
                         std::string_view robot = "ver3");
Range stop_limit_for(int motor_id, double margin = 0.0, std::string_view robot = "ver3");
bool exceeds_stop_limit(double position, int motor_id, double margin = 0.0, std::string_view robot = "ver3");


}  // namespace robonex::safety
