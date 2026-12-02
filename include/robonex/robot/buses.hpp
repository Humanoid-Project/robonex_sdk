#pragma once

#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace robonex::robot {

using BusMap = std::map<std::string, std::string, std::less<>>;

inline constexpr std::string_view BUS_MAP_ENV = "ROBONEX_BUS_MAP";
inline constexpr int CAN_BITRATE = 1000000;

const std::vector<std::string>& groups();
const BusMap& default_bus_map();
std::string bus_map_file();
std::string bus_map_path();
BusMap bus_map();
void reset_bus_map_cache();
std::string channel_for_group(std::string_view group, const BusMap* mapping = nullptr);

std::string expand_user(const std::string& path);
std::string home_directory();

}  // namespace robonex::robot
