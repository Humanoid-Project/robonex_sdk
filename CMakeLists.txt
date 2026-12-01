cmake_minimum_required(VERSION 3.16)
project(robonex_sdk VERSION 3.2.0 LANGUAGES CXX)

option(BUILD_EXAMPLES "Build examples" OFF)
option(BUILD_TESTING "Build tests" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if (NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif ()

include(GNUInstallDirs)

find_package(Threads REQUIRED)
find_package(nlohmann_json 3.10 REQUIRED)

add_library(robonex_sdk
    src/common/error.cpp
    src/can/can_bus.cpp
    src/can/socket_can.cpp
    src/robstride/protocol.cpp
    src/robstride/specs.cpp
    src/robstride/motor.cpp
    src/robot/buses.cpp
    src/robot/joints.cpp
    src/robot/robot.cpp
    src/robot/ver3/ver3.cpp
    src/safety/limits.cpp
    src/safety/foot_roll.cpp
    src/sensors/n100/crc.cpp
    src/sensors/n100/serial_port.cpp
    src/sensors/n100/imu_driver.cpp
)
add_library(robonex_sdk::robonex_sdk ALIAS robonex_sdk)

target_include_directories(robonex_sdk PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(robonex_sdk
    PUBLIC Threads::Threads
    PRIVATE nlohmann_json::nlohmann_json)
target_compile_options(robonex_sdk PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)
set_target_properties(robonex_sdk PROPERTIES POSITION_INDEPENDENT_CODE ON)

if (BUILD_TESTING)
    enable_testing()
    add_subdirectory(tests)
endif ()

if (BUILD_EXAMPLES)
    add_subdirectory(example)
endif ()

install(TARGETS robonex_sdk EXPORT robonex_sdkTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT robonex_sdkTargets
    NAMESPACE robonex_sdk::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robonex_sdk)

include(CMakePackageConfigHelpers)
configure_package_config_file(cmake/robonex_sdkConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/robonex_sdkConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robonex_sdk)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/robonex_sdkConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/robonex_sdkConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/robonex_sdkConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robonex_sdk)
