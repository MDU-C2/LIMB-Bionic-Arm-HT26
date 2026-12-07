idf_component_register(SRCS "main.c" "open_loop_stepper.c"
                       REQUIRES can_driver stepper limb_utils motor_ramping driver freertos log)
