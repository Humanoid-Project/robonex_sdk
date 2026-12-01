#include <gtest/gtest.h>
#include <linux/can.h>
#include <net/if.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstring>
#include <thread>

#include "robonex/can/socket_can.hpp"

namespace {

std::atomic<int> fake_fd{-1};
std::atomic<int> peer_fd{-1};

}  // namespace

extern "C" {

int __real_socket(int domain, int type, int protocol);
int __real_ioctl(int fd, unsigned long request, void* argument);
int __real_bind(int fd, const sockaddr* address, socklen_t length);

int __wrap_socket(int domain, int type, int protocol) {
    if (domain != PF_CAN) {
        return __real_socket(domain, type, protocol);
    }
    int pair[2];
    if (::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair) != 0) {
        return -1;
    }
    fake_fd = pair[0];
    peer_fd = pair[1];
    return pair[0];
}

int __wrap_ioctl(int fd, unsigned long request, ...) {
    va_list arguments;
    va_start(arguments, request);
    void* argument = va_arg(arguments, void*);
    va_end(arguments);
    if (fd == fake_fd && request == SIOCGIFINDEX) {
        static_cast<ifreq*>(argument)->ifr_ifindex = 1;
        return 0;
    }
    return __real_ioctl(fd, request, argument);
}

int __wrap_bind(int fd, const sockaddr* address, socklen_t length) {
    if (fd == fake_fd) {
        return 0;
    }
    return __real_bind(fd, address, length);
}

}  // extern "C"

namespace {

using robonex::can::monotonic_seconds;
using robonex::can::SocketCan;

void put(canid_t id, std::uint8_t first = 0) {
    can_frame raw{};
    raw.can_id = id;
    raw.can_dlc = 8;
    raw.data[0] = first;
    ASSERT_EQ(::write(peer_fd, &raw, sizeof(raw)), static_cast<ssize_t>(sizeof(raw)));
}

constexpr canid_t kData = 0x02FD0105u | CAN_EFF_FLAG;

void on_alarm(int) {}

}  // namespace

TEST(SocketCan, RemoteAndErrorFramesDoNotEndTheWait) {
    SocketCan bus("vcan_fake");
    put(kData | CAN_RTR_FLAG);
    put(CAN_ERR_FLAG | 0x4);
    put(kData, 0x42);
    auto frame = bus.recv(0.2);
    ASSERT_TRUE(frame.has_value());
    EXPECT_EQ(frame->arbitration_id, kData & CAN_EFF_MASK);
    EXPECT_EQ(frame->data[0], 0x42);
}

TEST(SocketCan, DrainSkipsRemoteFrames) {
    SocketCan bus("vcan_fake");
    put(kData, 1);
    put(kData | CAN_RTR_FLAG);
    put(kData, 2);
    put(kData, 3);
    EXPECT_EQ(robonex::can::drain(bus), 3u);
    EXPECT_FALSE(bus.recv(0.0).has_value());
}

TEST(SocketCan, OnlyRemoteFramesStillWaitForTheTimeout) {
    SocketCan bus("vcan_fake");
    put(kData | CAN_RTR_FLAG);
    const double start = monotonic_seconds();
    EXPECT_FALSE(bus.recv(0.08).has_value());
    EXPECT_GE(monotonic_seconds() - start, 0.07);
}

TEST(SocketCan, InfiniteAndHugeTimeoutsWaitForAFrame) {
    for (double timeout : {static_cast<double>(INFINITY), 1e10, 3e6}) {
        SocketCan bus("vcan_fake");
        std::thread writer([] {
            std::this_thread::sleep_for(std::chrono::milliseconds(60));
            put(kData, 7);
        });
        const double start = monotonic_seconds();
        auto frame = bus.recv(timeout);
        writer.join();
        ASSERT_TRUE(frame.has_value()) << timeout;
        EXPECT_EQ(frame->data[0], 7);
        EXPECT_GE(monotonic_seconds() - start, 0.05);
    }
}

TEST(SocketCan, NegativeAndNanTimeoutsPollOnce) {
    SocketCan bus("vcan_fake");
    for (double timeout : {-1.0, static_cast<double>(NAN), 0.0}) {
        const double start = monotonic_seconds();
        EXPECT_FALSE(bus.recv(timeout).has_value());
        EXPECT_LT(monotonic_seconds() - start, 0.02);
    }
}

TEST(SocketCan, SignalDoesNotStretchTheTimeout) {
    SocketCan bus("vcan_fake");
    struct sigaction action {};
    action.sa_handler = on_alarm;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    struct sigaction previous {};
    ASSERT_EQ(::sigaction(SIGALRM, &action, &previous), 0);
    itimerval timer{};
    timer.it_value.tv_usec = 60000;
    ASSERT_EQ(::setitimer(ITIMER_REAL, &timer, nullptr), 0);
    const double start = monotonic_seconds();
    EXPECT_FALSE(bus.recv(0.1).has_value());
    const double elapsed = monotonic_seconds() - start;
    ::sigaction(SIGALRM, &previous, nullptr);
    EXPECT_GE(elapsed, 0.095);
    EXPECT_LT(elapsed, 0.14);
}
