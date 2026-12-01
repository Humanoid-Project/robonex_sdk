#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robonex::robstride {

inline constexpr std::uint8_t HOST_ID = 0xFD;
inline constexpr std::string_view DEFAULT_INTERFACE = "socketcan";

inline constexpr std::uint16_t RUN_MODE_INDEX = 0x7005;
inline constexpr std::uint16_t SPEED_REFERENCE_INDEX = 0x700A;
inline constexpr std::uint16_t TORQUE_LIMIT_INDEX = 0x700B;
inline constexpr std::uint16_t CURRENT_LIMIT_INDEX = 0x7018;
inline constexpr std::uint16_t MECHANICAL_POSITION_INDEX = 0x7019;
inline constexpr std::uint16_t MECHANICAL_VELOCITY_INDEX = 0x701B;
inline constexpr std::uint16_t ACCELERATION_INDEX = 0x7022;
inline constexpr std::uint16_t EPSCAN_TIME_INDEX = 0x7026;
inline constexpr std::uint16_t FAULT_STATUS_INDEX = 0x3022;

inline constexpr std::uint8_t RUN_MODE_OPERATION = 0;
inline constexpr std::uint8_t RUN_MODE_VELOCITY = 2;

inline constexpr std::uint8_t COMM_DEVICE_ID = 0x00;
inline constexpr std::uint8_t COMM_OPERATION = 0x01;
inline constexpr std::uint8_t COMM_FEEDBACK = 0x02;
inline constexpr std::uint8_t COMM_ENABLE = 0x03;
inline constexpr std::uint8_t COMM_STOP = 0x04;
inline constexpr std::uint8_t COMM_SET_ZERO = 0x06;
inline constexpr std::uint8_t COMM_SET_CAN_ID = 0x07;
inline constexpr std::uint8_t COMM_PARAMETER_READ = 0x11;
inline constexpr std::uint8_t COMM_PARAMETER_WRITE = 0x12;
inline constexpr std::uint8_t COMM_SAVE = 0x16;
inline constexpr std::uint8_t COMM_ACTIVE_REPORT = 0x18;

inline constexpr std::uint8_t DEVICE_ID_DESTINATION = 0xFE;
inline constexpr int MOTOR_ID_MIN = 1;
inline constexpr int MOTOR_ID_MAX = 0xFE;
inline constexpr std::uint16_t ZERO_STATUS_INDEX = 0x7029;
inline constexpr std::uint16_t VBUS_INDEX = 0x701C;

double clamp(double value, double lower, double upper);
std::uint32_t float_to_uint(double value, double lower, double upper, int bits);
double uint_to_float(std::uint32_t raw, double lower, double upper, int bits);

constexpr std::uint32_t build_arbitration_id(std::uint32_t comm_type, std::uint32_t data16, std::uint32_t target_id) {
    return ((comm_type & 0x1Fu) << 24) | ((data16 & 0xFFFFu) << 8) | (target_id & 0xFFu);
}

struct ArbitrationFields {
    std::uint8_t comm_type;
    std::uint16_t data16;
    std::uint8_t target_id;
};

constexpr ArbitrationFields parse_arbitration_id(std::uint32_t arbitration_id) {
    return {static_cast<std::uint8_t>((arbitration_id >> 24) & 0x1Fu),
            static_cast<std::uint16_t>((arbitration_id >> 8) & 0xFFFFu),
            static_cast<std::uint8_t>(arbitration_id & 0xFFu)};
}

const std::vector<std::pair<int, std::string_view>>& fault_status_bit_names();
const std::vector<std::pair<int, std::string_view>>& feedback_fault_bit_names();
int overtemp_fault_c(std::string_view motor_model);
std::vector<std::string> decode_fault_status_bits(std::uint32_t value,
                                                  std::optional<std::string_view> motor_model = std::nullopt);
std::vector<std::string> decode_feedback_fault_bits(std::uint32_t value);

[[deprecated("use fault_status_bit_names")]] const std::vector<std::pair<int, std::string_view>>& fault_bit_names();
[[deprecated("use decode_fault_status_bits, or decode_feedback_fault_bits for Feedback::fault")]]
std::vector<std::string> decode_fault_bits(std::uint32_t value,
                                           std::optional<std::string_view> motor_model = std::nullopt);

}  // namespace robonex::robstride
