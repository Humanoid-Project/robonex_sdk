#include "robonex/robstride/specs.hpp"

#include <stdexcept>
#include <string>

namespace robonex::robstride {

namespace {

struct ModelRow {
    std::string_view model;
    MotorSpec spec;
    double rated;
    double peak;
    double no_load;
    double velocity_limit;
};

const std::vector<ModelRow>& rows() {
    static const std::vector<ModelRow> table = {
        {"rs02", {"RS02", -12.57, 12.57, -44.0, 44.0, -17.0, 17.0, 500.0, 5.0}, 6.0, 17.0, 42.9, 38.61},
        {"rs03", {"RS03", -12.57, 12.57, -20.0, 20.0, -60.0, 60.0, 5000.0, 100.0}, 13.0, 60.0, 20.9, 18.81},
        {"rs05", {"RS05", -12.57, 12.57, -50.0, 50.0, -5.5, 5.5, 500.0, 5.0}, 1.2, 5.5, 50.3, 45.27},
        {"rs00", {"RS00", -12.57, 12.57, -33.0, 33.0, -14.0, 14.0, 500.0, 5.0}, 3.6, 14.0, 33.0, 29.7},
        {"rs10p", {"RS10P", -12.57, 12.57, -13.0, 13.0, -42.0, 42.0, 500.0, 5.0}, 9.5, 42.0, 13.1, 11.79},
    };
    return table;
}

const ModelRow& row(std::string_view motor_model) {
    for (const auto& entry : rows()) {
        if (entry.model == motor_model) {
            return entry;
        }
    }
    throw std::out_of_range("unknown motor model '" + std::string(motor_model) + "'");
}

}  // namespace

const std::vector<std::string_view>& motor_models() {
    static const std::vector<std::string_view> models = [] {
        std::vector<std::string_view> names;
        for (const auto& entry : rows()) {
            names.push_back(entry.model);
        }
        return names;
    }();
    return models;
}

const MotorSpec& motor_spec(std::string_view motor_model) { return row(motor_model).spec; }

double armature(std::string_view motor_model) {
    if (motor_model == "rs02") return 0.0042;
    if (motor_model == "rs03") return 0.02;
    if (motor_model == "rs05") return 0.0007;
    if (motor_model == "rs00") return 0.001;
    if (motor_model == "rs10p") return 0.00625;
    throw std::out_of_range("unknown motor model '" + std::string(motor_model) + "'");
}

double rated_torque(std::string_view motor_model) { return row(motor_model).rated; }
double peak_torque(std::string_view motor_model) { return row(motor_model).peak; }
double no_load_speed(std::string_view motor_model) { return row(motor_model).no_load; }
double velocity_limit(std::string_view motor_model) { return row(motor_model).velocity_limit; }

std::optional<double> default_velocity_limit_current(std::string_view motor_model) {
    if (motor_model == "rs02") return 4.0;
    if (motor_model == "rs03") return 8.0;
    return std::nullopt;
}

std::optional<double> default_velocity_acceleration(std::string_view motor_model) {
    if (motor_model == "rs02") return 20.0;
    if (motor_model == "rs03") return 10.0;
    return std::nullopt;
}

}  // namespace robonex::robstride
