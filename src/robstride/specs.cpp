#include "robonex/robstride/specs.hpp"
#include "robonex/robstride/protocol.hpp"

#include <stdexcept>
#include <string>

namespace robonex::robstride {

namespace {

struct ModelRow {
    std::string_view model;
    MotorSpec spec;
    double armature;
    double rated;
    std::optional<double> spinning_rated;
    double peak;
    double no_load;
    double velocity_limit;
    std::optional<double> velocity_limit_current;
    std::optional<double> velocity_acceleration;
    int overtemp_fault_c;
};

const std::vector<ModelRow>& rows() {
    static const std::vector<ModelRow> table = {
        {"rs02", {"RS02", -12.57, 12.57, -44.0, 44.0, -17.0, 17.0, 500.0, 5.0}, 0.0042, 6.0, 6.0, 17.0, 42.9, 38.61,
         4.0, 20.0, 135},
        {"rs03", {"RS03", -12.57, 12.57, -20.0, 20.0, -60.0, 60.0, 5000.0, 100.0}, 0.02, 13.0, 20.0, 60.0, 20.9,
         18.81, 8.0, 10.0, 145},
        {"rs05", {"RS05", -12.57, 12.57, -50.0, 50.0, -5.5, 5.5, 500.0, 5.0}, 0.0007, 1.2, std::nullopt, 5.5, 50.3,
         45.27, std::nullopt, std::nullopt, 135},
        {"rs00", {"RS00", -12.57, 12.57, -33.0, 33.0, -14.0, 14.0, 500.0, 5.0}, 0.001, 3.6, std::nullopt, 14.0, 33.0,
         29.7, std::nullopt, std::nullopt, 145},
        {"rs10p", {"RS10P", -12.57, 12.57, -13.0, 13.0, -42.0, 42.0, 5000.0, 100.0}, 0.00625, 9.5, std::nullopt, 42.0,
         13.1, 11.79, std::nullopt, std::nullopt, 145},
    };
    return table;
}

const ModelRow* find_row(std::string_view motor_model) {
    for (const auto& entry : rows()) {
        if (entry.model == motor_model) {
            return &entry;
        }
    }
    return nullptr;
}

const ModelRow& row(std::string_view motor_model) {
    const ModelRow* entry = find_row(motor_model);
    if (entry == nullptr) {
        throw std::out_of_range("unknown motor model '" + std::string(motor_model) + "'");
    }
    return *entry;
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

double armature(std::string_view motor_model) { return row(motor_model).armature; }
double rated_torque(std::string_view motor_model) { return row(motor_model).rated; }
double peak_torque(std::string_view motor_model) { return row(motor_model).peak; }

std::optional<double> spinning_rated_torque(std::string_view motor_model) {
    const ModelRow* entry = find_row(motor_model);
    return entry == nullptr ? std::nullopt : entry->spinning_rated;
}
double no_load_speed(std::string_view motor_model) { return row(motor_model).no_load; }
double velocity_limit(std::string_view motor_model) { return row(motor_model).velocity_limit; }

std::optional<double> default_velocity_limit_current(std::string_view motor_model) {
    const ModelRow* entry = find_row(motor_model);
    return entry == nullptr ? std::nullopt : entry->velocity_limit_current;
}

std::optional<double> default_velocity_acceleration(std::string_view motor_model) {
    const ModelRow* entry = find_row(motor_model);
    return entry == nullptr ? std::nullopt : entry->velocity_acceleration;
}

int overtemp_fault_c(std::string_view motor_model) { return row(motor_model).overtemp_fault_c; }

}  // namespace robonex::robstride
