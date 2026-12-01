#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace robonex::can {

struct CanFrame {
    std::uint32_t arbitration_id = 0;
    bool is_extended_id = true;
    std::uint8_t dlc = 8;
    std::array<std::uint8_t, 8> data{};
};

class CanBus {
public:
    virtual ~CanBus() = default;
    virtual void send(const CanFrame& frame) = 0;
    virtual std::optional<CanFrame> recv(double timeout_s) = 0;
};

std::size_t drain(CanBus& bus);

double monotonic_seconds();

}  // namespace robonex::can
