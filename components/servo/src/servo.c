#include "servo.h"

#include <math.h>
#include <stdbool.h>

#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"

static const char* const TAG = "Servo";

static uint32_t us_to_duty(uint32_t pulse_us) {
  return (uint32_t)((uint64_t)SERVO_MAX_DUTY * pulse_us / SERVO_PERIOD_US);
}

static uint32_t duty_to_us(uint32_t duty) {
  return (uint32_t)((uint64_t)duty * SERVO_PERIOD_US / SERVO_MAX_DUTY);
}

static uint16_t angle_to_pulse_width(const servo_config_t* servo,
                                     float angle) {
  angle = LIMB_CLAMP(angle, servo->min_angle, servo->max_angle);
  if (servo->direction == SERVO_DIR_REVERSE) {
    angle = servo->min_angle + servo->max_angle - angle;
  }
  const float pulse =
      LIMB_LERP_FROM_RANGE(angle, servo->min_angle, servo->max_angle,
                           servo->min_pulse_us, servo->max_pulse_us);
  return (uint16_t)pulse;
}

static float pulse_width_to_angle(const servo_config_t* servo,
                                  uint32_t pulse_us) {
  float angle = LIMB_LERP_FROM_RANGE(
      (float)pulse_us, (float)servo->min_pulse_us,
      (float)servo->max_pulse_us, servo->min_angle, servo->max_angle);
  if (servo->direction == SERVO_DIR_REVERSE) {
    angle = servo->min_angle + servo->max_angle - angle;
  }
  return angle;
}

static esp_err_t validate_config(const servo_config_t* servo) {
  if (servo == NULL || servo->name == NULL ||
      servo->ledc_channel >= LEDC_CHANNEL_MAX ||
      servo->min_angle >= servo->max_angle ||
      servo->min_pulse_us >= servo->max_pulse_us ||
      servo->min_pulse_us < 500U || servo->max_pulse_us > 2500U ||
      servo->max_speed.dps <= 0.F) {
    return ESP_ERR_INVALID_ARG;
  }
  return ESP_OK;
}

static esp_err_t servo_led_init_impl(const servo_config_t* servos,
                                     size_t servos_size,
                                     bool start_at_minimum) {
  if (servos == NULL || servos_size == 0U ||
      servos_size > LEDC_CHANNEL_MAX) {
    return ESP_ERR_INVALID_ARG;
  }

  const ledc_timer_config_t timer = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .duty_resolution = SERVO_RES_BITS,
      .timer_num = LEDC_TIMER_0,
      .freq_hz = SERVO_FREQ_HZ,
      .clk_cfg = LEDC_AUTO_CLK,
  };
  esp_err_t err = ledc_timer_config(&timer);
  if (err != ESP_OK) {
    return err;
  }

  for (size_t i = 0; i < servos_size; ++i) {
    const servo_config_t* servo = &servos[i];
    err = validate_config(servo);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Invalid configuration for servo %u", (unsigned int)i);
      return err;
    }
    const float initial_angle =
        start_at_minimum
            ? servo->min_angle
            : servo->min_angle + (servo->max_angle - servo->min_angle) / 2.F;
    const ledc_channel_config_t channel = {
        .gpio_num = servo->gpio_pin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = servo->ledc_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = us_to_duty(angle_to_pulse_width(servo, initial_angle)),
        .hpoint = 0,
    };
    err = ledc_channel_config(&channel);
    if (err != ESP_OK) {
      return err;
    }
    ESP_LOGI(TAG, "%s initialized at %.1f deg", servo->name,
             (double)initial_angle);
  }

  err = ledc_fade_func_install(0);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    return err;
  }
  return ESP_OK;
}

esp_err_t servo_led_init(const servo_config_t* servos, size_t servos_size) {
  return servo_led_init_impl(servos, servos_size, false);
}

esp_err_t servo_led_init_at_min(const servo_config_t* servos,
                                size_t servos_size) {
  return servo_led_init_impl(servos, servos_size, true);
}

esp_err_t servo_move_to_angle(const servo_config_t* servo, float angle) {
  if (validate_config(servo) != ESP_OK || !isfinite(angle) ||
      angle < servo->min_angle || angle > servo->max_angle) {
    return ESP_ERR_INVALID_ARG;
  }
  const uint32_t duty = us_to_duty(angle_to_pulse_width(servo, angle));
  esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, servo->ledc_channel,
                                duty);
  if (err != ESP_OK) {
    return err;
  }
  return ledc_update_duty(LEDC_LOW_SPEED_MODE, servo->ledc_channel);
}

esp_err_t servo_move_to_angle_with_speed(const servo_config_t* servo,
                                         float angle,
                                         AngularVelocity speed) {
  if (validate_config(servo) != ESP_OK || !isfinite(angle) ||
      !isfinite(speed.dps) || angle < servo->min_angle ||
      angle > servo->max_angle || speed.dps <= 0.F ||
      speed.dps > servo->max_speed.dps) {
    return ESP_ERR_INVALID_ARG;
  }

  const uint32_t current_duty =
      ledc_get_duty(LEDC_LOW_SPEED_MODE, servo->ledc_channel);
  const float current_angle =
      pulse_width_to_angle(servo, duty_to_us(current_duty));
  const float distance = fabsf(angle - current_angle);
  if (distance < 0.5F) {
    return ESP_OK;
  }
  const uint32_t move_ms = (uint32_t)fmaxf(1.F, distance / speed.dps * 1000.F);
  const uint32_t duty = us_to_duty(angle_to_pulse_width(servo, angle));

  esp_err_t err = ledc_fade_stop(LEDC_LOW_SPEED_MODE, servo->ledc_channel);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    return err;
  }
  err = ledc_set_fade_time_and_start(LEDC_LOW_SPEED_MODE,
                                     servo->ledc_channel, duty, move_ms,
                                     LEDC_FADE_NO_WAIT);
  if (err == ESP_OK) {
    ESP_LOGI(TAG, "%s -> %.1f deg at %.1f deg/s", servo->name,
             (double)angle, (double)speed.dps);
  }
  return err;
}

esp_err_t servo_stop_motion(const servo_config_t* servo) {
  if (validate_config(servo) != ESP_OK) {
    return ESP_ERR_INVALID_ARG;
  }
  const esp_err_t err =
      ledc_fade_stop(LEDC_LOW_SPEED_MODE, servo->ledc_channel);
  return err == ESP_ERR_INVALID_STATE ? ESP_OK : err;
}
