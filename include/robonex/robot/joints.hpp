#pragma once

#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "robonex/robot/buses.hpp"

namespace robonex::robot {

using Range = std::pair<double, double>;

struct JointSpec {
    int motor_id;
    std::string hardware_name;
    std::string motor_model;
    std::string group;
    double lower;
    double upper;

    std::string channel() const;
};

const std::vector<JointSpec>& actuated_joints();
const std::vector<JointSpec>& auxiliary_joints();
const std::vector<JointSpec>& all_motors();

const JointSpec* joint_by_id(int motor_id);
const JointSpec* motor_by_id(int motor_id);
const JointSpec* joint_by_hardware_name(std::string_view hardware_name);
const std::vector<std::pair<std::string, std::string>>& hardware_name_aliases();
const JointSpec* motor_by_hardware_name(std::string_view hardware_name);

struct GroupIdRange {
    std::string group;
    int first;
    int end;
};
const std::vector<GroupIdRange>& group_id_ranges();

std::string channel_for_motor_id(int motor_id);
std::vector<std::pair<std::string, std::vector<int>>> motor_ids_by_channel(
    const std::vector<JointSpec>& motors, const BusMap* mapping = nullptr);

}  // namespace robonex::robot
