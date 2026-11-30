set(shoulder_requires can_driver esp_driver_gpio limb_utils)
if(IDF_TARGET STREQUAL "esp32c3")
  list(APPEND shoulder_requires adc_manager continuous_servo potentiometer stepper)
endif()

idf_component_register(
  SRCS "robot_shoulder_module.c"
  INCLUDE_DIRS "."
  REQUIRES ${shoulder_requires})
