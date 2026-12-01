#include "robonex/robstride/protocol.hpp"

#include <cmath>
#include <stdexcept>

#include "robonex/common/error.hpp"

namespace robonex::robstride {

namespace {

[[noreturn]] void non_finite(double value) {
    throw std::invalid_argument("non-finite value " + format_double(value));
}

}  // namespace

double clamp(double value, double lower, double upper) {
    if (!(value < upper)) {
        if (std::isnan(value) || std::isinf(value)) {
            non_finite(value);
        }
        value = upper;
    }
    if (value > lower) {
        return value;
    }
    if (std::isinf(value) && value < 0.0) {
        non_finite(value);
    }
    return lower;
}

std::uint32_t float_to_uint(double value, double lower, double upper, int bits) {
    if (bits < 1 || bits > 32) {
        throw std::invalid_argument("bits must be in 1..32");
    }
    if (!(value < upper)) {
        if (std::isnan(value) || std::isinf(value)) {
            non_finite(value);
        }
        value = upper;
    }
    if (!(value > lower)) {
        if (std::isinf(value) && value < 0.0) {
            non_finite(value);
        }
        value = lower;
    }
    const double full_scale = static_cast<double>((std::uint64_t{1} << bits) - 1);
    return static_cast<std::uint32_t>((value - lower) / (upper - lower) * full_scale);
}

double uint_to_float(std::uint32_t raw, double lower, double upper, int bits) {
    if (bits < 1 || bits > 32) {
        throw std::invalid_argument("bits must be in 1..32");
    }
    const double full_scale = static_cast<double>((std::uint64_t{1} << bits) - 1);
    return static_cast<double>(raw) / full_scale * (upper - lower) + lower;
}

const std::vector<std::pair<int, std::string_view>>& fault_status_bit_names() {
    static const std::vector<std::pair<int, std::string_view>> names = {
        {0, "Overtemperature (>135C RS02/RS05, >145C RS00/RS03/RS10P)"},
        {1, "Driver chip fault"},
        {2, "Undervoltage (<12V)"},
        {3, "Overvoltage (>60V)"},
        {4, "Phase B overcurrent"},
        {5, "Phase C overcurrent"},
        {7, "Encoder not calibrated"},
        {8, "Hardware identification fault"},
        {9, "Position initialization fault"},
        {14, "Stall overload"},
        {16, "Phase A overcurrent"},
    };
    return names;
}

const std::vector<std::pair<int, std::string_view>>& feedback_fault_bit_names() {
    static const std::vector<std::pair<int, std::string_view>> names = {
        {0, "Undervoltage"},
        {1, "Three-phase overcurrent"},
        {2, "Overtemperature"},
        {3, "Magnetic encoder fault"},
        {4, "Stall overload"},
        {5, "Encoder not calibrated"},
    };
    return names;
}

const std::vector<std::pair<int, std::string_view>>& fault_bit_names() { return fault_status_bit_names(); }

int overtemp_fault_c(std::string_view motor_model) {
    if (motor_model == "rs00") return 145;
    if (motor_model == "rs02") return 135;
    if (motor_model == "rs03") return 145;
    if (motor_model == "rs05") return 135;
    if (motor_model == "rs10p") return 145;
    throw std::out_of_range("unknown motor model '" + std::string(motor_model) + "'");
}

std::vector<std::string> decode_fault_status_bits(std::uint32_t value, std::optional<std::string_view> motor_model) {
    std::string overtemp;
    if (motor_model) {
        overtemp = "Overtemperature (>" + std::to_string(overtemp_fault_c(*motor_model)) + "C)";
    }
    std::vector<std::string> found;
    for (const auto& [bit, name] : fault_status_bit_names()) {
        if (value & (std::uint32_t{1} << bit)) {
            found.emplace_back(bit == 0 && motor_model ? std::string_view(overtemp) : name);
        }
    }
    return found;
}

std::vector<std::string> decode_feedback_fault_bits(std::uint32_t value) {
    std::vector<std::string> found;
    for (const auto& [bit, name] : feedback_fault_bit_names()) {
        if (value & (std::uint32_t{1} << bit)) {
            found.emplace_back(name);
        }
    }
    return found;
}

std::vector<std::string> decode_fault_bits(std::uint32_t value, std::optional<std::string_view> motor_model) {
    return decode_fault_status_bits(value, motor_model);
}

}  // namespace robonex::robstride
