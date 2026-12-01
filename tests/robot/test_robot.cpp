#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>

#include "robonex/common/error.hpp"
#include "robonex/robot/buses.hpp"
#include "robonex/robot/robot.hpp"

using namespace robonex;
namespace fs = std::filesystem;

namespace {

fs::path scratch(const std::string& name) {
    fs::path dir = fs::temp_directory_path() / ("robonex_sdk_test_" + std::to_string(::getpid()));
    fs::create_directories(dir);
    return dir / name;
}

}  // namespace

TEST(Robot, AllRobotsValidate) { EXPECT_NO_THROW(robot::validate_robots()); }

TEST(Robot, OnlyVer3) {
    EXPECT_EQ(robot::robot_names(), std::vector<std::string>{"ver3"});
    EXPECT_EQ(robot::robot("ver3").stop_limits.size(), 12u);
    EXPECT_THROW(robot::robot("ver2"), std::invalid_argument);
    EXPECT_THROW(robot::robot("ver2_edu"), std::invalid_argument);
}

TEST(Buses, BusMapFileOverridesAndRejectsUnknownGroups) {
    auto path = scratch("bus_map.json");
    ::setenv("ROBONEX_BUS_MAP", path.c_str(), 1);
    {
        std::ofstream(path) << R"({"head": "can9"})";
    }
    robot::reset_bus_map_cache();
    EXPECT_EQ(robot::channel_for_group("head"), "can9");
    EXPECT_EQ(robot::channel_for_group("left_leg"), "can0");
    {
        std::ofstream(path) << R"({"tail": "can9"})";
    }
    robot::reset_bus_map_cache();
    EXPECT_THROW(robot::bus_map(), BusMapError);
    {
        std::ofstream(path) << R"({"head": "  "})";
    }
    robot::reset_bus_map_cache();
    EXPECT_THROW(robot::bus_map(), BusMapError);
    ::unsetenv("ROBONEX_BUS_MAP");
    robot::reset_bus_map_cache();
    fs::remove(path);
}

TEST(Robot, LookupValidatesTheModel) { EXPECT_NO_THROW(robot::robot("ver3")); }

TEST(Buses, BusMapIsASnapshotThatSurvivesAReset) {
    auto path = scratch("bus_map_snapshot.json");
    ::setenv("ROBONEX_BUS_MAP", path.c_str(), 1);
    {
        std::ofstream(path) << R"({"head": "can7"})";
    }
    robot::reset_bus_map_cache();
    const robot::BusMap first = robot::bus_map();
    robot::reset_bus_map_cache();
    {
        std::ofstream(path) << R"({"head": "can8"})";
    }
    EXPECT_EQ(first.at("head"), "can7");
    EXPECT_EQ(robot::bus_map().at("head"), "can8");

    std::atomic<bool> done{false};
    std::thread resetter([&] {
        while (!done.load()) robot::reset_bus_map_cache();
    });
    for (int index = 0; index < 2000; ++index) {
        EXPECT_EQ(robot::channel_for_group("head"), "can8");
    }
    done.store(true);
    resetter.join();
    ::unsetenv("ROBONEX_BUS_MAP");
    robot::reset_bus_map_cache();
    fs::remove(path);
}
