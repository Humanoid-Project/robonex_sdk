find_package(GTest REQUIRED)
find_package(Python3 COMPONENTS Interpreter)

add_executable(robonex_sdk_tests
    robstride/test_robstride.cpp
    robot/test_robot.cpp
    safety/test_safety.cpp
)
target_include_directories(robonex_sdk_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/support)
target_link_libraries(robonex_sdk_tests PRIVATE robonex_sdk GTest::gtest GTest::gtest_main)
target_compile_options(robonex_sdk_tests PRIVATE -Wall -Wextra -ffp-contract=off)
add_test(NAME robonex_sdk_tests COMMAND robonex_sdk_tests)

add_executable(robonex_sdk_n100_tests sensors/test_n100_protocol.cpp)
target_link_libraries(robonex_sdk_n100_tests PRIVATE robonex_sdk)
target_compile_options(robonex_sdk_n100_tests PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME robonex_sdk_n100_tests COMMAND robonex_sdk_n100_tests)

add_executable(robonex_sdk_dump equivalence/dump.cpp)
target_link_libraries(robonex_sdk_dump PRIVATE robonex_sdk nlohmann_json::nlohmann_json)
target_compile_options(robonex_sdk_dump PRIVATE -ffp-contract=off)

if (Python3_Interpreter_FOUND)
    add_test(NAME python_equivalence
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/equivalence/test_equivalence.py)
    set_tests_properties(python_equivalence PROPERTIES
        ENVIRONMENT "ROBONEX_SDK_DUMP=$<TARGET_FILE:robonex_sdk_dump>"
        SKIP_RETURN_CODE 77)
endif ()

add_executable(robonex_sdk_socket_can_tests can/test_socket_can.cpp)
target_link_libraries(robonex_sdk_socket_can_tests PRIVATE robonex_sdk GTest::gtest GTest::gtest_main)
target_link_options(robonex_sdk_socket_can_tests PRIVATE -Wl,--wrap=socket -Wl,--wrap=ioctl -Wl,--wrap=bind)
target_compile_options(robonex_sdk_socket_can_tests PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME robonex_sdk_socket_can_tests COMMAND robonex_sdk_socket_can_tests)
