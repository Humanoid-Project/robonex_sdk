#include "robonex/robstride/motor.hpp"

#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

#include "robonex/common/error.hpp"

namespace robonex::robstride {

namespace {

void put_u16_le(std::array<std::uint8_t, 8>& data, std::size_t offset, std::uint16_t value) {
    data[offset] = static_cast<std::uint8_t>(value & 0xFF);
    data[offset + 1] = static_cast<std::uint8_t>(value >> 8);
}

void put_u16_be(std::array<std::uint8_t, 8>& data, std::size_t offset, std::uint32_t value) {
    data[offset] = static_cast<std::uint8_t>((value >> 8) & 0xFF);
    data[offset + 1] = static_cast<std::uint8_t>(value & 0xFF);
}

std::array<std::uint8_t, 8> index_payload(std::uint16_t index) {
    std::array<std::uint8_t, 8> data{};
    put_u16_le(data, 0, index);
    return data;
}

std::string hex_index(std::uint16_t index) {
    char buffer[8];
    std::snprintf(buffer, sizeof(buffer), "%#06x", index);
    return buffer;
}

}  // namespace

Motor::Motor(can::CanBus& bus, int motor_id, const MotorSpec& spec, std::uint8_t host_id)
    : bus_(bus), motor_id_(motor_id), spec_(spec), host_id_(host_id) {
    if (motor_id < MOTOR_ID_MIN || motor_id > MOTOR_ID_MAX) {
        throw std::invalid_argument("motor ID " + std::to_string(motor_id) + " is outside 1..254");
    }
}

Motor::Motor(can::CanBus& bus, int motor_id, std::string_view motor_model, std::uint8_t host_id)
    : Motor(bus, motor_id, motor_spec(motor_model), host_id) {}

void Motor::send(std::uint8_t comm_type, std::uint16_t data16, const std::array<std::uint8_t, 8>& data) {
    can::CanFrame frame;
    frame.arbitration_id = build_arbitration_id(comm_type, data16, static_cast<std::uint32_t>(motor_id_));
    frame.is_extended_id = true;
    frame.dlc = 8;
    frame.data = data;
    bus_.send(frame);
}

void Motor::enable() { send(COMM_ENABLE, host_id_, {}); }

void Motor::stop(bool clear_fault) {
    std::array<std::uint8_t, 8> data{};
    data[0] = clear_fault ? 1 : 0;
    send(COMM_STOP, host_id_, data);
}

void Motor::control(double pos, double vel, double kp, double kd, double torque) {
    const auto data16 = float_to_uint(torque, spec_.t_min, spec_.t_max, 16);
    const auto raw_pos = float_to_uint(pos, spec_.p_min, spec_.p_max, 16);
    const auto raw_vel = float_to_uint(vel, spec_.v_min, spec_.v_max, 16);
    const auto raw_kp = float_to_uint(kp, 0.0, spec_.kp_max, 16);
    const auto raw_kd = float_to_uint(kd, 0.0, spec_.kd_max, 16);
    std::array<std::uint8_t, 8> data{};
    put_u16_be(data, 0, raw_pos);
    put_u16_be(data, 2, raw_vel);
    put_u16_be(data, 4, raw_kp);
    put_u16_be(data, 6, raw_kd);
    send(COMM_OPERATION, static_cast<std::uint16_t>(data16), data);
}

void Motor::write_parameter_u8(std::uint16_t index, std::uint8_t value) {
    auto data = index_payload(index);
    data[4] = value;
    send(COMM_PARAMETER_WRITE, host_id_, data);
}

void Motor::write_parameter_u16(std::uint16_t index, std::uint16_t value) {
    auto data = index_payload(index);
    put_u16_le(data, 4, value);
    send(COMM_PARAMETER_WRITE, host_id_, data);
}

void Motor::write_parameter_f32(std::uint16_t index, double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument("non-finite parameter value " + format_double(value) + " for index " +
                                    hex_index(index));
    }
    const float narrowed = static_cast<float>(value);
    if (std::isinf(narrowed)) {
        throw std::overflow_error("float too large to pack with f format");
    }
    auto data = index_payload(index);
    std::uint32_t bits;
    std::memcpy(&bits, &narrowed, sizeof(bits));
    for (int byte = 0; byte < 4; ++byte) {
        data[4 + byte] = static_cast<std::uint8_t>((bits >> (8 * byte)) & 0xFF);
    }
    send(COMM_PARAMETER_WRITE, host_id_, data);
}

void Motor::set_active_report(bool enable) {
    const std::array<std::uint8_t, 8> data{1, 2, 3, 4, 5, 6, static_cast<std::uint8_t>(enable ? 1 : 0), 0};
    send(COMM_ACTIVE_REPORT, host_id_, data);
}

void Motor::write_run_mode_operation() { write_parameter_u8(RUN_MODE_INDEX, RUN_MODE_OPERATION); }

std::optional<std::array<std::uint8_t, 4>> Motor::read_parameter_raw(std::uint16_t index, double timeout) {
    send(COMM_PARAMETER_READ, host_id_, index_payload(index));
    const double deadline = can::monotonic_seconds() + timeout;
    while (can::monotonic_seconds() < deadline) {
        double remaining = deadline - can::monotonic_seconds();
        auto frame = bus_.recv(remaining > 0.0 ? remaining : 0.0);
        if (!frame || !frame->is_extended_id) {
            continue;
        }
        const auto fields = parse_arbitration_id(frame->arbitration_id);
        if (fields.comm_type != COMM_PARAMETER_READ || fields.target_id != host_id_ ||
            (fields.data16 & 0xFF) != static_cast<std::uint16_t>(motor_id_)) {
            continue;
        }
        if (frame->dlc >= 8 &&
            static_cast<std::uint16_t>(frame->data[0] | (frame->data[1] << 8)) == index) {
            if (fields.data16 >> 8) {
                return std::nullopt;
            }
            return std::array<std::uint8_t, 4>{frame->data[4], frame->data[5], frame->data[6], frame->data[7]};
        }
    }
    return std::nullopt;
}

std::optional<float> Motor::read_parameter_f32(std::uint16_t index, double timeout) {
    auto raw = read_parameter_raw(index, timeout);
    if (!raw) {
        return std::nullopt;
    }
    std::uint32_t bits = static_cast<std::uint32_t>((*raw)[0]) | (static_cast<std::uint32_t>((*raw)[1]) << 8) |
                         (static_cast<std::uint32_t>((*raw)[2]) << 16) | (static_cast<std::uint32_t>((*raw)[3]) << 24);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

std::optional<double> Motor::read_mechanical_position(double timeout) {
    auto value = read_parameter_f32(MECHANICAL_POSITION_INDEX, timeout);
    if (!value) {
        return std::nullopt;
    }
    return static_cast<double>(*value);
}

std::optional<Feedback> Motor::ingest_feedback(const std::uint8_t* data, std::size_t size, std::uint16_t data16,
                                               std::optional<double> now) {
    if (size < 8) {
        return std::nullopt;
    }
    const std::uint32_t raw_pos = (static_cast<std::uint32_t>(data[0]) << 8) | data[1];
    const std::uint32_t raw_vel = (static_cast<std::uint32_t>(data[2]) << 8) | data[3];
    const std::uint32_t raw_torque = (static_cast<std::uint32_t>(data[4]) << 8) | data[5];
    const std::uint32_t raw_temp = (static_cast<std::uint32_t>(data[6]) << 8) | data[7];
    last_position_ = static_cast<double>(raw_pos) / 65535.0 * (spec_.p_max - spec_.p_min) + spec_.p_min;
    last_velocity_ = static_cast<double>(raw_vel) / 65535.0 * (spec_.v_max - spec_.v_min) + spec_.v_min;
    last_torque_ = static_cast<double>(raw_torque) / 65535.0 * (spec_.t_max - spec_.t_min) + spec_.t_min;
    last_temp_ = static_cast<double>(raw_temp) / 10.0;
    last_fault_ = (data16 >> 8) & 0x3F;
    last_mode_status_ = (data16 >> 14) & 0x03;
    last_feedback_time_ = now ? *now : can::monotonic_seconds();
    return Feedback{last_feedback_time_, *last_position_, last_velocity_, last_torque_, last_temp_, last_fault_};
}

std::optional<Feedback> Motor::poll_feedback(double timeout) {
    const double deadline = can::monotonic_seconds() + timeout;
    bool first = true;
    while (first || can::monotonic_seconds() < deadline) {
        first = false;
        double remaining = deadline - can::monotonic_seconds();
        auto frame = bus_.recv(remaining > 0.0 ? remaining : 0.0);
        if (!frame) {
            if (timeout <= 0.0) {
                return std::nullopt;
            }
            continue;
        }
        if (!frame->is_extended_id) {
            continue;
        }
        const auto fields = parse_arbitration_id(frame->arbitration_id);
        if (fields.comm_type != COMM_FEEDBACK || fields.target_id != host_id_ ||
            (fields.data16 & 0xFF) != static_cast<std::uint16_t>(motor_id_)) {
            continue;
        }
        auto feedback = ingest_feedback(frame->data.data(), frame->dlc, fields.data16);
        if (!feedback) {
            if (timeout <= 0.0) {
                return std::nullopt;
            }
            continue;
        }
        return feedback;
    }
    return std::nullopt;
}

FeedbackHub::FeedbackHub(can::CanBus& bus, const std::vector<Motor*>& motors, std::uint8_t host_id)
    : bus_(bus), host_id_(host_id) {
    for (Motor* motor : motors) {
        motors_[motor->motor_id()] = motor;
    }
}

Motor* FeedbackHub::route(const can::CanFrame& frame, std::optional<double> now) {
    if (!frame.is_extended_id) {
        return nullptr;
    }
    const std::uint32_t arbitration_id = frame.arbitration_id;
    if (((arbitration_id >> 24) & 0x1F) != COMM_FEEDBACK || (arbitration_id & 0xFF) != host_id_) {
        return nullptr;
    }
    const auto data16 = static_cast<std::uint16_t>((arbitration_id >> 8) & 0xFFFF);
    auto found = motors_.find(data16 & 0xFF);
    if (found == motors_.end()) {
        return nullptr;
    }
    if (!found->second->ingest_feedback(frame.data.data(), frame.dlc, data16, now ? *now : can::monotonic_seconds())) {
        return nullptr;
    }
    return found->second;
}

void FeedbackHub::pump(std::size_t max_frames) {
    const double now = can::monotonic_seconds();
    for (std::size_t count = 0; count < max_frames; ++count) {
        auto frame = bus_.recv(0.0);
        if (!frame) {
            return;
        }
        route(*frame, now);
    }
}

std::optional<double> FeedbackHub::wait_for(int motor_id, double timeout) {
    const double deadline = can::monotonic_seconds() + timeout;
    auto found = motors_.find(motor_id);
    Motor* target = found == motors_.end() ? nullptr : found->second;
    while (can::monotonic_seconds() < deadline) {
        double remaining = deadline - can::monotonic_seconds();
        auto frame = bus_.recv(remaining > 0.0 ? remaining : 0.0);
        if (!frame) {
            return std::nullopt;
        }
        Motor* routed = route(*frame);
        if (target != nullptr && routed == target) {
            return target->last_position();
        }
    }
    return std::nullopt;
}

}  // namespace robonex::robstride
