#pragma once

#include <deque>
#include <vector>

#include "robonex/can/can_bus.hpp"
#include "robonex/robstride/protocol.hpp"

namespace robonex::test {

class FakeBus : public can::CanBus {
public:
    void send(const can::CanFrame& frame) override { sent.push_back(frame); }
    std::optional<can::CanFrame> recv(double) override {
        if (incoming.empty()) return std::nullopt;
        auto frame = incoming.front();
        incoming.pop_front();
        return frame;
    }

    void push(std::uint8_t comm_type, std::uint16_t data16, std::uint8_t target, std::array<std::uint8_t, 8> data,
              bool extended = true) {
        can::CanFrame frame;
        frame.arbitration_id = robstride::build_arbitration_id(comm_type, data16, target);
        frame.is_extended_id = extended;
        frame.data = data;
        incoming.push_back(frame);
    }

    std::vector<can::CanFrame> sent;
    std::deque<can::CanFrame> incoming;
};

}  // namespace robonex::test
