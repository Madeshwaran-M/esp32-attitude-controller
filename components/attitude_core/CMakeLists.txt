# ESP-IDF component when built by idf.py, plain static lib for host/ otherwise.

set(ATTCORE_SRCS
    src/attitude_controller.cpp
    src/estimator.cpp
    src/filters.cpp
    src/flight_core.cpp
    src/gyro_calibrator.cpp
    src/mixer.cpp
    src/pid.cpp
    src/quat.cpp
    src/safety.cpp
    src/telemetry.cpp)

if(ESP_PLATFORM)
  idf_component_register(SRCS ${ATTCORE_SRCS} INCLUDE_DIRS include)
  target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wshadow -Wdouble-promotion)
else()
  add_library(attitude_core STATIC ${ATTCORE_SRCS})
  target_include_directories(attitude_core PUBLIC include)
  target_compile_features(attitude_core PUBLIC cxx_std_17)
  set_target_properties(attitude_core PROPERTIES CXX_EXTENSIONS OFF)
  target_compile_options(attitude_core PRIVATE
      -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Werror)
endif()
