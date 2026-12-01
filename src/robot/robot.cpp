#include "robonex/robot/robot.hpp"

#include <set>
#include <stdexcept>

#include "robonex/robot/ver3/ver3.hpp"

namespace robonex::robot {

namespace {

[[noreturn]] void fail(const Robot& robot, const std::string& what) {
    throw std::invalid_argument("robot " + robot.name + ": " + what);
}

}  // namespace

const Robot& robot(std::string_view name) {
    if (name == "ver3") {
        static const bool validated = (validate_robot(ver3::robot()), true);
        (void)validated;
        return ver3::robot();
    }
    throw std::invalid_argument("unknown robot '" + std::string(name) + "'; known: ver3");
}

std::vector<std::string> robot_names() { return {"ver3"}; }

void validate_robot(const Robot& robot) {
    std::set<int> ids(robot.motor_ids.begin(), robot.motor_ids.end());
    if (ids.size() != robot.motor_ids.size()) {
        fail(robot, "repeats a motor ID");
    }
    for (int motor_id : robot.motor_ids) {
        if (motor_by_id(motor_id) == nullptr) fail(robot, "motor ID " + std::to_string(motor_id) + " is not registered");
    }
    for (const auto& joint : actuated_joints()) {
        if (!ids.count(joint.motor_id)) fail(robot, "is missing leg motor " + std::to_string(joint.motor_id));
        auto stop = robot.stop_limits.find(joint.motor_id);
        if (stop == robot.stop_limits.end()) {
            fail(robot, "has no stop limit for leg motor " + std::to_string(joint.motor_id));
        }
        const Range& bounds = stop->second;
        if (!(bounds.first <= joint.lower && joint.lower < joint.upper && joint.upper <= bounds.second)) {
            fail(robot, "command limit of motor " + std::to_string(joint.motor_id) + " is not inside its stop limit");
        }
    }
    for (const auto& [motor_id, bounds] : robot.stop_limits) {
        if (joint_by_id(motor_id) == nullptr) {
            fail(robot, "gives a stop limit for non-leg motor " + std::to_string(motor_id));
        }
    }
    if (robot.foot_roll.pairs.empty() || !(robot.foot_roll.limit > 0.0)) {
        fail(robot, "has no foot-roll clip");
    }
    for (const auto& pair : robot.foot_roll.pairs) {
        if (joint_by_id(pair.upper_id) == nullptr || joint_by_id(pair.lower_id) == nullptr ||
            (pair.sign != 1.0 && pair.sign != -1.0)) {
            fail(robot, "foot-roll pair is not two leg motors with sign +-1");
        }
    }
}

void validate_robots() {
    for (const auto& name : robot_names()) {
        validate_robot(robot(name));
    }
}

}  // namespace robonex::robot
