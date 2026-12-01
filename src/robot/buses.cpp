#include "robonex/robot/buses.hpp"

#include <pwd.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>

#include "robonex/common/error.hpp"

namespace robonex::robot {

namespace {

std::mutex cache_mutex;
std::unique_ptr<BusMap> cached;

bool is_file(const std::string& path) {
    struct stat status {};
    return ::stat(path.c_str(), &status) == 0 && S_ISREG(status.st_mode);
}

bool blank(const std::string& text) {
    for (char character : text) {
        if (!std::isspace(static_cast<unsigned char>(character))) {
            return false;
        }
    }
    return true;
}

BusMap load_bus_map() {
    BusMap mapping = default_bus_map();
    const std::string path = bus_map_path();
    if (!is_file(path)) {
        return mapping;
    }
    nlohmann::json loaded;
    try {
        std::ifstream stream(path);
        if (!stream) {
            throw std::runtime_error("cannot open file");
        }
        loaded = nlohmann::json::parse(stream);
    } catch (const std::exception& error) {
        throw BusMapError(path + ": cannot read the bus map (" + error.what() + ")");
    }
    if (!loaded.is_object()) {
        throw BusMapError(path + ": the bus map must be a JSON object of group -> channel");
    }
    std::vector<std::string> unknown;
    for (const auto& item : loaded.items()) {
        bool known = false;
        for (const auto& group : groups()) {
            known = known || item.key() == group;
        }
        if (!known) {
            unknown.push_back(item.key());
        }
    }
    if (!unknown.empty()) {
        std::string names;
        for (const auto& name : unknown) {
            names += (names.empty() ? "" : ", ") + ("'" + name + "'");
        }
        throw BusMapError(path + ": unknown motor groups [" + names +
                          "]; known: ('left_leg', 'right_leg', 'left_arm', 'right_arm', 'head')");
    }
    for (const auto& item : loaded.items()) {
        if (!item.value().is_string() || blank(item.value().get<std::string>())) {
            throw BusMapError(path + ": channel for " + item.key() + " must be a non-empty string");
        }
        mapping[item.key()] = item.value().get<std::string>();
    }
    return mapping;
}

}  // namespace

const std::vector<std::string>& groups() {
    static const std::vector<std::string> names = {"left_leg", "right_leg", "left_arm", "right_arm", "head"};
    return names;
}

const BusMap& default_bus_map() {
    static const BusMap mapping = {
        {"left_leg", "can0"}, {"right_leg", "can1"}, {"left_arm", "can2"}, {"right_arm", "can3"}, {"head", "can4"},
    };
    return mapping;
}

std::string home_directory() {
    const char* home = std::getenv("HOME");
    if (home != nullptr && *home != '\0') {
        return home;
    }
    const passwd* entry = ::getpwuid(::getuid());
    if (entry == nullptr || entry->pw_dir == nullptr) {
        throw std::runtime_error("cannot determine the home directory");
    }
    return entry->pw_dir;
}

std::string expand_user(const std::string& path) {
    if (path == "~" || path.rfind("~/", 0) == 0) {
        return home_directory() + path.substr(1);
    }
    return path;
}

std::string bus_map_file() { return home_directory() + "/.config/robonex/bus_map.json"; }

std::string bus_map_path() {
    const char* configured = std::getenv(std::string(BUS_MAP_ENV).c_str());
    if (configured != nullptr && *configured != '\0') {
        return expand_user(configured);
    }
    return bus_map_file();
}

BusMap bus_map() {
    std::lock_guard<std::mutex> lock(cache_mutex);
    if (!cached) {
        cached = std::make_unique<BusMap>(load_bus_map());
    }
    return *cached;
}

void reset_bus_map_cache() {
    std::lock_guard<std::mutex> lock(cache_mutex);
    cached.reset();
}

std::string channel_for_group(std::string_view group, const BusMap* mapping) {
    BusMap loaded;
    if (mapping == nullptr) {
        loaded = bus_map();
        mapping = &loaded;
    }
    auto found = mapping->find(group);
    if (found == mapping->end()) {
        throw std::invalid_argument("No CAN channel for motor group '" + std::string(group) + "'");
    }
    return found->second;
}

}  // namespace robonex::robot
