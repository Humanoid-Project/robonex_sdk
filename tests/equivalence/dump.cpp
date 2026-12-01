#include <cmath>
#include <deque>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "robonex/can/can_bus.hpp"
#include "robonex/common/error.hpp"
#include "robonex/robot/joints.hpp"
#include "robonex/robot/robot.hpp"
#include "robonex/robstride/motor.hpp"
#include "robonex/robstride/protocol.hpp"
#include "robonex/robstride/specs.hpp"
#include "robonex/safety/foot_roll.hpp"
#include "robonex/safety/limits.hpp"
#include "robonex/sensors/imu.hpp"

using nlohmann::json;
using namespace robonex;

namespace {

class RecordingBus : public can::CanBus {
public:
    void send(const can::CanFrame& frame) override { sent.push_back(frame); }
    std::optional<can::CanFrame> recv(double) override {
        if (queue.empty()) return std::nullopt;
        auto frame = queue.front();
        queue.pop_front();
        return frame;
    }
    std::vector<can::CanFrame> sent;
    std::deque<can::CanFrame> queue;
};

json frame_json(const can::CanFrame& frame) {
    json bytes = json::array();
    for (int index = 0; index < frame.dlc; ++index) bytes.push_back(frame.data[index]);
    return json{{"id", frame.arbitration_id}, {"data", bytes}};
}

template <typename Function>
json guarded(Function function) {
    try {
        return function();
    } catch (const std::out_of_range&) {
        return "error:KeyError";
    } catch (const std::overflow_error&) {
        return "error:OverflowError";
    } catch (const std::invalid_argument&) {
        return "error:ValueError";
    }
}

json range_json(const robot::Range& range) { return json::array({range.first, range.second}); }

const std::vector<double> SAMPLES = {-1e3, -60.0, -44.0, -12.57, -1.5, -0.0, 0.0, 1e-9, 0.3, 1.0, 5.0, 12.57,
                                     13.0, 17.0, 44.0, 5000.0, 1e3};

}  // namespace

int main() {
    json out;

    json protocol;
    protocol["arbitration"] = json::array();
    for (std::uint32_t comm : {0u, 1u, 2u, 0x11u, 0x18u, 0x3Fu}) {
        for (std::uint32_t data16 : {0u, 0xFDu, 0x1234u, 0x1FFFFu}) {
            for (std::uint32_t target : {0u, 7u, 0xFFu, 0x1FFu}) {
                auto id = robstride::build_arbitration_id(comm, data16, target);
                auto fields = robstride::parse_arbitration_id(id);
                protocol["arbitration"].push_back(json::array({id, fields.comm_type, fields.data16, fields.target_id}));
            }
        }
    }
    protocol["codec"] = json::array();
    protocol["clamp"] = json::array();
    std::vector<std::pair<double, double>> ranges = {{-12.57, 12.57}, {-44.0, 44.0}, {-60.0, 60.0}, {0.0, 500.0},
                                                     {0.0, 5.0}, {0.0, 5000.0}};
    for (const auto& [lower, upper] : ranges) {
        for (double value : SAMPLES) {
            for (int bits : {12, 16}) {
                protocol["codec"].push_back(guarded([&] { return json(robstride::float_to_uint(value, lower, upper, bits)); }));
            }
            protocol["clamp"].push_back(guarded([&] { return json(robstride::clamp(value, lower, upper)); }));
        }
        for (std::uint32_t raw : {0u, 1u, 2047u, 32767u, 32768u, 65534u, 65535u}) {
            protocol["codec"].push_back(robstride::uint_to_float(raw, lower, upper, 16));
        }
    }
    for (double bad : {NAN, INFINITY, -INFINITY}) {
        protocol["codec"].push_back(guarded([&] { return json(robstride::float_to_uint(bad, -1.0, 1.0, 16)); }));
        protocol["clamp"].push_back(guarded([&] { return json(robstride::clamp(bad, -1.0, 1.0)); }));
    }
    protocol["faults"] = json::array();
    std::vector<std::optional<std::string_view>> fault_models = {std::nullopt, "rs00", "rs02", "rs03", "rs05", "rs10p"};
    for (std::uint32_t value : {0u, 1u, 0x3FFu, 0x1FFFFu, 0x4000u, 0x40u}) {
        for (const auto& model : fault_models) {
            protocol["faults"].push_back(robstride::decode_fault_bits(value, model));
        }
    }
    out["protocol"] = protocol;

    json specs = json::object();
    for (auto model : robstride::motor_models()) {
        const auto& spec = robstride::motor_spec(model);
        specs[std::string(model)] = {
            {"spec", {spec.name, spec.p_min, spec.p_max, spec.v_min, spec.v_max, spec.t_min, spec.t_max, spec.kp_max,
                      spec.kd_max}},
            {"armature", robstride::armature(model)},
            {"rated", robstride::rated_torque(model)},
            {"peak", robstride::peak_torque(model)},
            {"no_load", robstride::no_load_speed(model)},
            {"velocity_limit", robstride::velocity_limit(model)},
            {"limit_current", robstride::default_velocity_limit_current(model)
                                  ? json(*robstride::default_velocity_limit_current(model)) : json(nullptr)},
            {"acceleration", robstride::default_velocity_acceleration(model)
                                 ? json(*robstride::default_velocity_acceleration(model)) : json(nullptr)},
            {"overtemp", robstride::overtemp_fault_c(model)},
        };
    }
    out["specs"] = specs;

    json joints = json::array();
    for (const auto& joint : robot::all_motors()) {
        joints.push_back({joint.motor_id, joint.hardware_name, joint.motor_model, joint.group,
                          joint.lower, joint.upper, robot::joint_by_id(joint.motor_id) != nullptr});
    }
    out["joints"] = joints;
    json group_ranges = json::array();
    for (const auto& range : robot::group_id_ranges()) group_ranges.push_back({range.group, range.first, range.end});
    out["group_id_ranges"] = group_ranges;
    json by_channel = json::array();
    for (const auto& [channel, ids] : robot::motor_ids_by_channel(robot::all_motors(), &robot::default_bus_map())) {
        by_channel.push_back(json::array({channel, ids}));
    }
    out["all_channel_motor_ids"] = by_channel;

    json robots = json::object();
    for (const std::string name : {"ver3"}) {
        const auto& model = robot::robot(name);
        json stops = json::array();
        for (const auto& [motor_id, bounds] : model.stop_limits) stops.push_back(json::array({motor_id, range_json(bounds)}));
        json pairs = json::array();
        for (const auto& pair : model.foot_roll.pairs) pairs.push_back(json::array({pair.upper_id, pair.lower_id, pair.sign}));
        robots[name] = {{"motor_ids", model.motor_ids}, {"stop_limits", stops},
                        {"foot_roll", {{"limit", model.foot_roll.limit}, {"coeffs", model.foot_roll.coeffs}, {"pairs", pairs}}}};
    }
    out["robots"] = robots;
    robot::validate_robots();

    json limits;
    limits["joint"] = json::array();
    limits["stop"] = json::array();
    for (const std::string name : {"ver3"}) {
        for (int motor_id = 0; motor_id <= 30; ++motor_id) {
            for (double margin : {0.0, 0.05, -0.1, 3.0}) {
                limits["joint"].push_back(guarded([&] { return range_json(safety::joint_limit_for(motor_id, margin, name)); }));
                limits["stop"].push_back(guarded([&] { return range_json(safety::stop_limit_for(motor_id, margin, name)); }));
            }
            for (double position : {-3.0, -0.5, 0.0, 0.5, 3.0}) {
                limits["joint"].push_back(guarded([&] { return json(safety::exceeds_joint_limit(position, motor_id, 0.05, name)); }));
                limits["stop"].push_back(guarded([&] { return json(safety::exceeds_stop_limit(position, motor_id, 0.0, name)); }));
            }
        }
    }
    out["limits"] = limits;

    json roll = json::array();
    const auto& clip = robot::robot("ver3").foot_roll;
    for (int i = 0; i <= 16; ++i) {
        for (int j = 0; j <= 16; ++j) {
            double upper = -0.8 + 0.1 * i;
            double lower = -0.8 + 0.1 * j;
            auto clipped = safety::clip_foot_roll(upper, lower, {-0.646244, 0.496145}, {-0.583412, 0.462984},
                                                  clip.coeffs, clip.limit);
            roll.push_back(json::array({safety::foot_roll(upper, lower, clip.coeffs), clipped.first, clipped.second}));
        }
    }
    out["foot_roll"] = roll;

    json motors = json::object();
    for (auto model : robstride::motor_models()) {
        RecordingBus bus;
        robstride::Motor motor(bus, 5, model);
        json calls = json::array();
        auto record = [&](auto function) {
            bus.sent.clear();
            json result = guarded([&] {
                function();
                return json("ok");
            });
            json frames = json::array();
            for (const auto& frame : bus.sent) frames.push_back(frame_json(frame));
            calls.push_back(json::array({result, frames}));
        };
        record([&] { motor.enable(); });
        record([&] { motor.stop(false); });
        record([&] { motor.stop(true); });
        for (double pos : {-20.0, -1.0, 0.0, 0.37, 20.0}) {
            for (double kp : {0.0, 40.0, 1e4}) {
                record([&] { motor.control(pos, pos * 2.0, kp, kp / 20.0, pos); });
            }
        }
        record([&] { motor.control(NAN, 0.0, 1.0, 1.0); });
        record([&] { motor.write_parameter_u8(0x7005, 2); });
        record([&] { motor.write_parameter_u16(0x7026, 0xBEEF); });
        record([&] { motor.write_parameter_f32(0x700B, 12.345678901); });
        record([&] { motor.write_parameter_f32(0x700B, 1e40); });
        record([&] { motor.write_parameter_f32(0x700B, INFINITY); });
        record([&] { motor.set_active_report(true); });
        record([&] { motor.write_run_mode_operation(); });
        json feedback = json::array();
        for (std::array<std::uint8_t, 8> data : {std::array<std::uint8_t, 8>{0, 0, 0, 0, 0, 0, 0, 0},
                                                 std::array<std::uint8_t, 8>{0x80, 0, 0x7F, 0xFF, 0x12, 0x34, 0x01, 0x90},
                                                 std::array<std::uint8_t, 8>{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}}) {
            for (std::uint16_t data16 : {0x0005, 0x3F05, 0xC105, 0xFFFF}) {
                auto result = motor.ingest_feedback(data.data(), data.size(), data16, 1.5);
                feedback.push_back({result->time, result->position, result->velocity, result->torque,
                                    result->temperature, result->fault, motor.last_mode_status()});
            }
        }
        motors[std::string(model)] = {{"calls", calls}, {"feedback", feedback}};
    }
    out["motors"] = motors;

    out["imu"] = {std::string(sensors::DEFAULT_IMU_PORT), sensors::DEFAULT_IMU_BAUDRATE, sensors::MOUNT_ROLL_DEG,
                  sensors::EXPECTED_UPRIGHT_GRAVITY};

    std::cout << out.dump() << std::endl;
    return 0;
}
