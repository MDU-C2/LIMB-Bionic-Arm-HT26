idf_component_register(
  SRCS
  "main.c"
  "open_loop_stepper.c"
  INCLUDE_DIRS
  "."
  REQUIRES
  can_driver
  absolute_encoder
  elbow_feedback
  esp_driver_gpio
  esp_driver_spi
  imu
  stepper
  driver
  freertos
  limb_utils
  PRIV_REQUIRES esp_driver_rmt motor_ramping)
