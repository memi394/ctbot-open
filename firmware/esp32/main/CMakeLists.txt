idf_component_register(
  SRCS "main.c" "encoder.c" "pid.c" "odom.c" "motor.c" "esp32_serial_transport.c"
  INCLUDE_DIRS "."
  REQUIRES driver esp_timer console micro_ros_espidf_component
)
