#pragma once

#include <array>
#include <string_view>

namespace robonex::sensors {

inline constexpr std::string_view DEFAULT_IMU_PORT = "/dev/ttyUSB0";
inline constexpr int DEFAULT_IMU_BAUDRATE = 921600;
inline constexpr double MOUNT_ROLL_DEG = 180.0;
inline constexpr std::array<double, 3> EXPECTED_UPRIGHT_GRAVITY = {-0.049, -0.036, -0.998};

}  // namespace robonex::sensors
