#pragma once

#include <string>

#include "robonex/can/can_bus.hpp"

namespace robonex::can {

class SocketCan : public CanBus {
public:
    explicit SocketCan(const std::string& channel);
    ~SocketCan() override;
    SocketCan(const SocketCan&) = delete;
    SocketCan& operator=(const SocketCan&) = delete;

    void send(const CanFrame& frame) override;
    std::optional<CanFrame> recv(double timeout_s) override;

    const std::string& channel() const { return channel_; }

private:
    std::string channel_;
    int fd_ = -1;
};

}  // namespace robonex::can
