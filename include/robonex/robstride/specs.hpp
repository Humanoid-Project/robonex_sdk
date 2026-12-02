#pragma once

#include <optional>
#include <string_view>
#include <utility>
#include <vector>

namespace robonex::robstride {

struct MotorSpec {
    std::string_view name;
    double p_min;
    double p_max;
    double v_min;
    double v_max;
    double t_min;
    double t_max;
    double kp_max;
    double kd_max;
};

const std::vector<std::string_view>& motor_models();
const MotorSpec& motor_spec(std::string_view motor_model);

double armature(std::string_view motor_model);
double rated_torque(std::string_view motor_model);
std::optional<double> spinning_rated_torque(std::string_view motor_model);
double peak_torque(std::string_view motor_model);
double no_load_speed(std::string_view motor_model);
inline constexpr double VELOCITY_LIMIT_DERATE = 0.9;
double velocity_limit(std::string_view motor_model);
std::optional<double> default_velocity_limit_current(std::string_view motor_model);
std::optional<double> default_velocity_acceleration(std::string_view motor_model);

}  // namespace robonex::robstride
