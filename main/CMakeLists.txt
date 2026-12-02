idf_component_register(
    SRCS main.cpp imu_driver.cpp esc_output.cpp telemetry_link.cpp
    INCLUDE_DIRS .
    PRIV_REQUIRES attitude_core esp_driver_i2c esp_driver_ledc esp_driver_gpio
                  esp_driver_uart esp_timer)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)
