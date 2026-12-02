# Core lib, unit tests and sim for the host. See scripts/run_host_tests.sh.
cmake_minimum_required(VERSION 3.16)
project(attitude_core_host LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(ATTCORE_SANITIZE "Build with ASan + UBSan" OFF)
if(ATTCORE_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../components/attitude_core attitude_core)

enable_testing()

add_executable(core_tests
    test/test_main.cpp
    test/test_math.cpp
    test/test_estimator.cpp
    test/test_control.cpp
    test/test_safety_telemetry.cpp)
target_link_libraries(core_tests PRIVATE attitude_core)
target_compile_options(core_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME core_tests COMMAND core_tests)

add_executable(attitude_sim sim/sim_main.cpp)
target_link_libraries(attitude_sim PRIVATE attitude_core)
target_compile_options(attitude_sim PRIVATE -Wall -Wextra -Werror)
add_test(NAME closed_loop_sim COMMAND attitude_sim ${CMAKE_BINARY_DIR}/sim_out)
