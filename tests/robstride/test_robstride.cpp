#include <gtest/gtest.h>

#include <cmath>

#include "fake_bus.hpp"
#include "robonex/common/error.hpp"
#include "robonex/robstride/motor.hpp"

using namespace robonex;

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
