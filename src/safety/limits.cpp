#include "robonex/safety/limits.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

#include "robonex/common/error.hpp"
#include "robonex/robot/robot.hpp"

namespace robonex::safety {

Range joint_limit_for(int motor_id, double margin, std::string_view robot_name) {
    robot::robot(robot_name);
    const auto* motor = robot::motor_by_id(motor_id);
    if (motor == nullptr) {
        throw std::out_of_range("no joint limit for motor " + std::to_string(motor_id));
    }
    if (!(margin >= 0.0) || !std::isfinite(margin) || motor->lower + margin >= motor->upper - margin) {
        throw std::invalid_argument("invalid joint-limit margin for motor " + std::to_string(motor_id) + ": " +
                                    format_double(margin));
    }
    return {motor->lower + margin, motor->upper - margin};
}

bool exceeds_joint_limit(double position, int motor_id, double margin, std::string_view robot_name) {
    auto [lower, upper] = joint_limit_for(motor_id, margin, robot_name);
    return !(position > lower && position < upper);
}

Range stop_limit_for(int motor_id, double margin, std::string_view robot_name) {
    const auto& model = robot::robot(robot_name);
    const auto* motor = robot::motor_by_id(motor_id);
    if (motor == nullptr) {
        throw std::out_of_range("no stop limit for motor " + std::to_string(motor_id));
    }
    auto stop = model.stop_limits.find(motor_id);
    const Range bounds = stop != model.stop_limits.end() ? stop->second : Range{motor->lower, motor->upper};
    if (!(margin >= 0.0) || !std::isfinite(margin) || bounds.first + margin >= bounds.second - margin) {
        throw std::invalid_argument("invalid stop-limit margin for motor " + std::to_string(motor_id) + ": " +
                                    format_double(margin));
    }
    return {bounds.first + margin, bounds.second - margin};
}

bool exceeds_stop_limit(double position, int motor_id, double margin, std::string_view robot_name) {
    auto [lower, upper] = stop_limit_for(motor_id, margin, robot_name);
    return !(position > lower && position < upper);
}

}  // namespace robonex::safety
