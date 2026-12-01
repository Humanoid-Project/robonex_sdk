#include "robonex/can/socket_can.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <system_error>

namespace robonex::can {

namespace {

std::system_error os_error(const std::string& what) {
    return std::system_error(errno, std::generic_category(), what);
}

}  // namespace

SocketCan::SocketCan(const std::string& channel) : channel_(channel) {
    if (channel.empty() || channel.size() >= IFNAMSIZ) {
        throw std::invalid_argument("invalid CAN channel name: '" + channel + "'");
    }
    fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
    if (fd_ < 0) {
        throw os_error("socket(PF_CAN) for " + channel);
    }
    ifreq request{};
    std::strncpy(request.ifr_name, channel.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd_, SIOCGIFINDEX, &request) < 0) {
        auto error = os_error("no CAN interface " + channel);
        ::close(fd_);
        throw error;
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = request.ifr_ifindex;
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
        auto error = os_error("bind " + channel);
        ::close(fd_);
        throw error;
    }
}

SocketCan::~SocketCan() {
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

void SocketCan::send(const CanFrame& frame) {
    if (frame.dlc > 8) {
        throw std::invalid_argument("CAN frame dlc above 8");
    }
    can_frame raw{};
    raw.can_id = frame.is_extended_id ? ((frame.arbitration_id & CAN_EFF_MASK) | CAN_EFF_FLAG)
                                      : (frame.arbitration_id & CAN_SFF_MASK);
    raw.can_dlc = frame.dlc;
    std::memcpy(raw.data, frame.data.data(), frame.dlc);
    ssize_t written = ::write(fd_, &raw, sizeof(raw));
    if (written != static_cast<ssize_t>(sizeof(raw))) {
        throw os_error("write " + channel_);
    }
}

std::optional<CanFrame> SocketCan::recv(double timeout_s) {
    if (!(timeout_s >= 0.0)) {
        timeout_s = 0.0;
    }
    pollfd descriptor{fd_, POLLIN, 0};
    int timeout_ms = static_cast<int>(std::ceil(timeout_s * 1000.0));
    for (;;) {
        int ready = ::poll(&descriptor, 1, timeout_ms);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw os_error("poll " + channel_);
        }
        if (ready == 0) {
            return std::nullopt;
        }
        break;
    }
    can_frame raw{};
    ssize_t received = ::read(fd_, &raw, sizeof(raw));
    if (received != static_cast<ssize_t>(sizeof(raw))) {
        throw os_error("read " + channel_);
    }
    if (raw.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG)) {
        return std::nullopt;
    }
    CanFrame frame;
    frame.is_extended_id = (raw.can_id & CAN_EFF_FLAG) != 0;
    frame.arbitration_id = raw.can_id & (frame.is_extended_id ? CAN_EFF_MASK : CAN_SFF_MASK);
    frame.dlc = raw.can_dlc > 8 ? 8 : raw.can_dlc;
    std::memcpy(frame.data.data(), raw.data, frame.dlc);
    return frame;
}

}  // namespace robonex::can
