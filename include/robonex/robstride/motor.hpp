#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string_view>
#include <vector>

#include "robonex/can/can_bus.hpp"
#include "robonex/robstride/protocol.hpp"
#include "robonex/robstride/specs.hpp"

namespace robonex::robstride {

struct Feedback {
    double time;
    double position;
    double velocity;
    double torque;
    double temperature;
    int fault;
};

class Motor {
public:
    Motor(can::CanBus& bus, int motor_id, const MotorSpec& spec, std::uint8_t host_id = HOST_ID);
    Motor(can::CanBus& bus, int motor_id, std::string_view motor_model, std::uint8_t host_id = HOST_ID);

    void enable();
    void stop(bool clear_fault = false);
    void control(double pos, double vel, double kp, double kd, double torque = 0.0);

    void write_parameter_u8(std::uint16_t index, std::uint8_t value);
    void write_parameter_u16(std::uint16_t index, std::uint16_t value);
    void write_parameter_f32(std::uint16_t index, double value);
    void set_active_report(bool enable);
    void write_run_mode_operation();

    std::optional<std::array<std::uint8_t, 4>> read_parameter_raw(std::uint16_t index, double timeout = 0.2);
    std::optional<float> read_parameter_f32(std::uint16_t index, double timeout = 0.2);
    std::optional<double> read_mechanical_position(double timeout = 0.2);

    std::optional<Feedback> ingest_feedback(const std::uint8_t* data, std::size_t size, std::uint16_t data16 = 0,
                                            std::optional<double> now = std::nullopt);
    std::optional<Feedback> poll_feedback(double timeout = 0.05);

    int motor_id() const { return motor_id_; }
    const MotorSpec& spec() const { return spec_; }
    std::uint8_t host_id() const { return host_id_; }
    std::optional<double> last_position() const { return last_position_; }
    double last_velocity() const { return last_velocity_; }
    double last_torque() const { return last_torque_; }
    double last_temp() const { return last_temp_; }
    int last_fault() const { return last_fault_; }
    int last_mode_status() const { return last_mode_status_; }
    double last_feedback_time() const { return last_feedback_time_; }

private:
    void send(std::uint8_t comm_type, std::uint16_t data16, const std::array<std::uint8_t, 8>& data);

    can::CanBus& bus_;
    int motor_id_;
    MotorSpec spec_;
    std::uint8_t host_id_;
    std::optional<double> last_position_;
    double last_velocity_ = 0.0;
    double last_torque_ = 0.0;
    double last_temp_ = 0.0;
    int last_fault_ = 0;
    int last_mode_status_ = 0;
    double last_feedback_time_ = 0.0;
};

class FeedbackHub {
public:
    FeedbackHub(can::CanBus& bus, const std::vector<Motor*>& motors, std::uint8_t host_id = HOST_ID);

    Motor* route(const can::CanFrame& frame, std::optional<double> now = std::nullopt);
    void pump(std::size_t max_frames = 512);
    std::optional<double> wait_for(int motor_id, double timeout);

private:
    can::CanBus& bus_;
    std::map<int, Motor*> motors_;
    std::uint8_t host_id_;
};

}  // namespace robonex::robstride
