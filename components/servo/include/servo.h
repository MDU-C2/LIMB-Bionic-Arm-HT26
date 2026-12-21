#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "hal/ledc_types.h"
#include "limb_utils.h"
#include "soc/gpio_num.h"

#define SERVO_FREQ_HZ 50
#define SERVO_RES_BITS 13
#define SERVO_PERIOD_US (1000000UL / SERVO_FREQ_HZ)
#define SERVO_MAX_DUTY ((1U << SERVO_RES_BITS) - 1U)

typedef enum {
  SERVO_DIR_NORMAL = 1,
  SERVO_DIR_REVERSE = -1,
} servo_direction_t;

typedef struct {
  gpio_num_t gpio_pin;
  ledc_channel_t ledc_channel;
  float min_angle;
  float max_angle;
  uint32_t min_pulse_us;
  uint32_t max_pulse_us;
  AngularVelocity max_speed;
  float current_force;
  servo_direction_t direction;
  const char* name;
} servo_config_t;

esp_err_t servo_led_init(const servo_config_t* servos, size_t servos_size);
esp_err_t servo_led_init_at_min(const servo_config_t* servos,
                                size_t servos_size);
esp_err_t servo_move_to_angle(const servo_config_t* servo, float angle);
esp_err_t servo_move_to_angle_with_speed(const servo_config_t* servo,
                                         float angle, AngularVelocity speed);
esp_err_t servo_stop_motion(const servo_config_t* servo);
