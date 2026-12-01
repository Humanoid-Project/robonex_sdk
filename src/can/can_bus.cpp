#include "robonex/can/can_bus.hpp"

#include <chrono>

namespace robonex::can {

std::size_t drain(CanBus& bus) {
    std::size_t dropped = 0;
    while (bus.recv(0.0).has_value()) {
        ++dropped;
    }
    return dropped;
}

double monotonic_seconds() {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

}  // namespace robonex::can
