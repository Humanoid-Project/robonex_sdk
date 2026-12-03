#include <gtest/gtest.h>

#include <cmath>

#include "fake_bus.hpp"
#include "robonex/common/error.hpp"
#include "robonex/robstride/motor.hpp"
#include "robonex/robstride/specs.hpp"

using namespace robonex;

TEST(Specs, SpinningRatedTorqueCoversOnlyTheDocumentedLegMotors) {
    EXPECT_EQ(robstride::spinning_rated_torque("rs02"), 6.0);
    EXPECT_EQ(robstride::spinning_rated_torque("rs03"), 20.0);
    for (auto model : {"rs05", "rs00", "rs10p", "rs99"}) {
        EXPECT_FALSE(robstride::spinning_rated_torque(model).has_value()) << model;
    }
}

TEST(Specs, GainRangesPerMotorModel) {
    EXPECT_EQ(robstride::motor_spec("rs10p").kp_max, 5000.0);
    EXPECT_EQ(robstride::motor_spec("rs10p").kd_max, 100.0);
    EXPECT_EQ(robstride::motor_spec("rs03").kp_max, 5000.0);
    EXPECT_EQ(robstride::motor_spec("rs03").kd_max, 100.0);
    for (auto model : {"rs00", "rs02", "rs05"}) {
        EXPECT_EQ(robstride::motor_spec(model).kp_max, 500.0) << model;
        EXPECT_EQ(robstride::motor_spec(model).kd_max, 5.0) << model;
    }
}

TEST(Protocol, CodecEndpoints) {
    EXPECT_EQ(robstride::float_to_uint(12.57, -12.57, 12.57, 16), 65535u);
    EXPECT_EQ(robstride::float_to_uint(-99.0, -12.57, 12.57, 16), 0u);
    EXPECT_THROW(robstride::float_to_uint(NAN, -1.0, 1.0, 16), std::invalid_argument);
    EXPECT_THROW(robstride::clamp(-INFINITY, -1.0, 1.0), std::invalid_argument);
    EXPECT_DOUBLE_EQ(robstride::uint_to_float(65535, -1.0, 1.0, 16), 1.0);
}

TEST(Motor, ControlFrameLayout) {
    test::FakeBus bus;
    robstride::Motor motor(bus, 3, "rs03");
    motor.control(0.0, 0.0, 0.0, 0.0, 0.0);
    ASSERT_EQ(bus.sent.size(), 1u);
    auto fields = robstride::parse_arbitration_id(bus.sent[0].arbitration_id);
    EXPECT_EQ(fields.comm_type, robstride::COMM_OPERATION);
    EXPECT_EQ(fields.target_id, 3);
    EXPECT_EQ(fields.data16, 32767);
    EXPECT_EQ(bus.sent[0].data[0], 0x7F);
    EXPECT_EQ(bus.sent[0].data[1], 0xFF);
    EXPECT_EQ(bus.sent[0].data[4], 0);
}

TEST(Motor, ReadParameterReturnsNulloptOnFailStatus) {
    test::FakeBus bus;
    robstride::Motor motor(bus, 4, "rs03");
    bus.push(robstride::COMM_PARAMETER_READ, 0x0104, robstride::HOST_ID, {0x19, 0x70, 0, 0, 0, 0, 0x80, 0x3F});
    EXPECT_FALSE(motor.read_parameter_f32(robstride::MECHANICAL_POSITION_INDEX, 0.05).has_value());
    bus.push(robstride::COMM_PARAMETER_READ, 0x0004, robstride::HOST_ID, {0x19, 0x70, 0, 0, 0, 0, 0x80, 0x3F});
    auto value = motor.read_mechanical_position(0.05);
    ASSERT_TRUE(value.has_value());
    EXPECT_EQ(*value, 1.0);
}

TEST(FeedbackHub, RoutesByMotorId) {
    test::FakeBus bus;
    robstride::Motor left(bus, 1, "rs02");
    robstride::Motor right(bus, 2, "rs03");
    robstride::FeedbackHub hub(bus, {&left, &right});
    bus.push(robstride::COMM_FEEDBACK, 0x0002, robstride::HOST_ID, {0x80, 0, 0x80, 0, 0x80, 0, 0x01, 0x2C});
    bus.push(robstride::COMM_FEEDBACK, 0x0009, robstride::HOST_ID, {0, 0, 0, 0, 0, 0, 0, 0});
    bus.push(robstride::COMM_FEEDBACK, 0x0001, 0x00, {0, 0, 0, 0, 0, 0, 0, 0});
    hub.pump();
    EXPECT_FALSE(left.last_position().has_value());
    ASSERT_TRUE(right.last_position().has_value());
    EXPECT_DOUBLE_EQ(right.last_temp(), 30.0);
}

TEST(Motor, Rs10pIsNotBlocked) {
    test::FakeBus bus;
    robstride::Motor motor(bus, 17, "rs10p");
    motor.enable();
    motor.control(0.0, 0.0, 1.0, 0.1);
    EXPECT_EQ(bus.sent.size(), 2u);
}

TEST(Motor, WriteF32RejectsNonFiniteAndOverflow) {
    test::FakeBus bus;
    robstride::Motor motor(bus, 1, "rs02");
    EXPECT_THROW(motor.write_parameter_f32(0x700B, NAN), std::invalid_argument);
    EXPECT_THROW(motor.write_parameter_f32(0x700B, 1e40), std::overflow_error);
    EXPECT_TRUE(bus.sent.empty());
}

TEST(Motor, ActiveReportFrameFollowsTheManual) {
    test::FakeBus bus;
    robstride::Motor motor(bus, 7, "rs02");
    motor.set_active_report(true);
    motor.set_active_report(false);
    ASSERT_EQ(bus.sent.size(), 2u);
    const auto fields = robstride::parse_arbitration_id(bus.sent[0].arbitration_id);
    EXPECT_EQ(fields.comm_type, 0x18);
    EXPECT_EQ(fields.data16, robstride::HOST_ID);
    EXPECT_EQ(fields.target_id, 7);
    const std::array<std::uint8_t, 8> on = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x01, 0x00};
    const std::array<std::uint8_t, 8> off = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x00, 0x00};
    EXPECT_EQ(bus.sent[0].data, on);
    EXPECT_EQ(bus.sent[1].data, off);
    EXPECT_EQ(bus.sent[0].dlc, 8);
}

TEST(Motor, MotorIdMustFitTheProtocol) {
    test::FakeBus bus;
    for (int motor_id : {0, 0xFF, 261, -1, 256}) {
        EXPECT_THROW(robstride::Motor(bus, motor_id, "rs02"), std::invalid_argument) << motor_id;
    }
    EXPECT_NO_THROW(robstride::Motor(bus, 1, "rs02"));
    EXPECT_NO_THROW(robstride::Motor(bus, 0xFE, "rs02"));
    EXPECT_THROW(robstride::Motor(bus, 0, "rs99"), std::out_of_range);
}

TEST(FeedbackHub, ShortFrameIsNotRouted) {
    test::FakeBus bus;
    robstride::Motor motor(bus, 5, "rs02");
    robstride::FeedbackHub hub(bus, {&motor});
    can::CanFrame good;
    good.arbitration_id = robstride::build_arbitration_id(robstride::COMM_FEEDBACK, 0x0005, robstride::HOST_ID);
    good.data = {0x80, 0, 0x80, 0, 0x80, 0, 0x01, 0x2C};
    ASSERT_EQ(hub.route(good, 1.0), &motor);
    can::CanFrame truncated = good;
    truncated.dlc = 2;
    truncated.data = {0xFF, 0xFF, 0, 0, 0, 0, 0, 0};
    EXPECT_EQ(hub.route(truncated, 2.0), nullptr);
    EXPECT_EQ(motor.last_feedback_time(), 1.0);

    bus.incoming.push_back(truncated);
    bus.incoming.push_back(good);
    bus.incoming.back().data[0] = 0xFF;
    auto position = hub.wait_for(5, 0.2);
    ASSERT_TRUE(position.has_value());
    EXPECT_GT(*position, 12.0);
}

TEST(Motor, PollFeedbackSkipsShortFrames) {
    test::FakeBus bus;
    robstride::Motor motor(bus, 5, "rs02");
    bus.push(robstride::COMM_FEEDBACK, 0x0005, robstride::HOST_ID, {0, 0, 0, 0, 0, 0, 0, 0});
    bus.incoming.back().dlc = 3;
    bus.push(robstride::COMM_FEEDBACK, 0x0005, robstride::HOST_ID, {0xFF, 0xFF, 0, 0, 0, 0, 0, 0});
    auto feedback = motor.poll_feedback(0.2);
    ASSERT_TRUE(feedback.has_value());
    EXPECT_DOUBLE_EQ(feedback->position, 12.57);
    bus.push(robstride::COMM_FEEDBACK, 0x0005, robstride::HOST_ID, {0, 0, 0, 0, 0, 0, 0, 0});
    bus.incoming.back().dlc = 3;
    EXPECT_FALSE(motor.poll_feedback(0.0).has_value());
}

TEST(Protocol, FeedbackAndStatusFaultDecoders) {
    EXPECT_EQ(robstride::decode_feedback_fault_bits(0x01), std::vector<std::string>{"Undervoltage"});
    EXPECT_EQ(robstride::decode_feedback_fault_bits(0x04), std::vector<std::string>{"Overtemperature"});
    EXPECT_EQ(robstride::decode_feedback_fault_bits(0x20), std::vector<std::string>{"Encoder not calibrated"});
    EXPECT_EQ(robstride::decode_feedback_fault_bits(0x3F).size(), 6u);
    EXPECT_EQ(robstride::decode_fault_status_bits(0x01, "rs02"),
              std::vector<std::string>{"Overtemperature (>135C)"});
    EXPECT_EQ(robstride::decode_fault_status_bits(0x04), std::vector<std::string>{"Undervoltage (<12V)"});
    test::FakeBus bus;
    robstride::Motor motor(bus, 5, "rs02");
    const std::array<std::uint8_t, 8> data{};
    motor.ingest_feedback(data.data(), data.size(), 0x0105, 1.0);
    EXPECT_EQ(robstride::decode_feedback_fault_bits(motor.last_fault()), std::vector<std::string>{"Undervoltage"});
}
