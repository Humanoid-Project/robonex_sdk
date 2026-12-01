#pragma once

#include <array>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "robonex/robot/joints.hpp"

namespace robonex::robot {

struct FootRollPairIds {
    int upper_id;
    int lower_id;
    double sign;
};

struct FootRollClip {
    double limit;
    std::array<double, 6> coeffs;
    std::vector<FootRollPairIds> pairs;
};

struct Robot {
    std::string name;
    std::vector<int> motor_ids;
    std::map<int, Range> stop_limits;
    FootRollClip foot_roll;
};

const Robot& robot(std::string_view name);
std::vector<std::string> robot_names();

void validate_robot(const Robot& robot);
void validate_robots();

}  // namespace robonex::robot
