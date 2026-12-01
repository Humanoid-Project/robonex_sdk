#ifndef ROBONEX_SENSORS_N100_CRC_HPP_
#define ROBONEX_SENSORS_N100_CRC_HPP_

#include <cstddef>
#include <cstdint>

namespace robonex::sensors::n100 {

// Table driven CRC8 used for the 4 byte frame header.
std::uint8_t crc8(const std::uint8_t* data, std::size_t length);

// CCITT style CRC16 used for the frame payload.
std::uint16_t crc16(const std::uint8_t* data, std::size_t length);

}  // namespace robonex::sensors::n100

#endif  // ROBONEX_SENSORS_N100_CRC_HPP_
