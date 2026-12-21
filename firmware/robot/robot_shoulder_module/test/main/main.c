/* Oskar Lind */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

static const char* const TAG = "shoulder_motor_test";

typedef enum {
  kMotorNone,              // Keeps all STEP outputs idle.
  kMotorUpDown,            // Drives the motor that raises and lowers the arm.
  kMotorLeftRight,         // Drives the motor that swings the arm left and right.
  kMotorUpperArmRotation,  // Drives the motor that rotates the upper arm on its long axis.
  kMotorCount,             // Sizes the motor table and marks the end of the enum.
} ShoulderMotor;

// Select one motor and assign an angle to its physical pose at boot.
// From a starting angle of zero, try +0.1f or -0.1f for a direction check.
static const ShoulderMotor kMotorToTest = kMotorNone;
static const float kStartingAngleDeg = 0.0f;
static const float kTargetAngleDeg = 0.0f;
static const float kJogSpeedDegPerSec = 0.5f;
static const float kMaxTravelDeg = 2.0f;

typedef struct {
  const char* name;
  gpio_num_t step_gpio;
  gpio_num_t dir_gpio;
  float gear_ratio;
  bool reverse_direction;
} MotorConfig;

// Match the shoulder firmware's STEP, DIR, gearing and direction settings.
static const MotorConfig kMotors[kMotorCount] = {
    [kMotorUpDown] = {
        .name = "up/down",
        .step_gpio = GPIO_NUM_19,
        .dir_gpio = GPIO_NUM_18,
        .gear_ratio = 120.0f,
        .reverse_direction = true,
    },
    [kMotorLeftRight] = {
        .name = "left/right",
        .step_gpio = GPIO_NUM_0,
        .dir_gpio = GPIO_NUM_4,
        .gear_ratio = 285.0f,
    },
    [kMotorUpperArmRotation] = {
        .name = "upper-arm rotation",
        .step_gpio = GPIO_NUM_15,
        .dir_gpio = GPIO_NUM_2,
        .gear_ratio = 15.0f,
    },
};

enum {
  FULL_STEPS_PER_REV = 200,
  MICROSTEPS_PER_FULL_STEP = 32,  // Match the driver's hardware setting.
  RMT_RESOLUTION_HZ = 200000,
  RMT_MAX_HALF_PERIOD_TICKS = 32767,
  // Fit each batch and its end marker in the initial RMT buffer.
  STEP_BATCH_SIZE = SOC_RMT_MEM_WORDS_PER_CHANNEL / 2 - 1,
};

// Keep every STEP pin low. Only the selected pin is routed to RMT later.
static esp_err_t idle_step_outputs(void) {
  gpio_config_t outputs = {.mode = GPIO_MODE_OUTPUT};
  for (ShoulderMotor index = kMotorUpDown; index < kMotorCount; ++index) {
    const gpio_num_t pin = kMotors[index].step_gpio;
    ESP_RETURN_ON_ERROR(gpio_set_level(pin, 0), TAG, "Set STEP idle");
    outputs.pin_bit_mask |= 1ULL << pin;
  }
  return gpio_config(&outputs);
}

// Send a finite number of STEP pulses to the selected motor.
static esp_err_t move_stepper(const MotorConfig* motor, int signed_steps,
                              uint32_t period_ticks) {
  ESP_RETURN_ON_ERROR(gpio_set_level(motor->dir_gpio,
                                    (signed_steps < 0) != motor->reverse_direction),
                      TAG, "Set DIR");
  ESP_RETURN_ON_ERROR(gpio_set_direction(motor->dir_gpio, GPIO_MODE_OUTPUT),
                      TAG, "Configure DIR");

  const rmt_tx_channel_config_t channel_config = {
      .gpio_num = motor->step_gpio,
      .clk_src = RMT_CLK_SRC_REF_TICK,
      .resolution_hz = RMT_RESOLUTION_HZ,
      .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
      .trans_queue_depth = 1,
  };
  const rmt_copy_encoder_config_t encoder_config = {};
  rmt_channel_handle_t channel;
  rmt_encoder_handle_t encoder;
  ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&channel_config, &channel), TAG,
                      "Create STEP channel");
  esp_err_t ret = ESP_OK;
  ESP_GOTO_ON_ERROR(rmt_new_copy_encoder(&encoder_config, &encoder), delete_channel,
                    TAG, "Create STEP encoder");
  ESP_GOTO_ON_ERROR(rmt_enable(channel), delete_encoder, TAG, "Enable STEP channel");

  // Each STEP edge commands one microstep. A 200 kHz tick is 5 microseconds.
  const rmt_symbol_word_t step = {
      .level0 = 1,
      .duration0 = period_ticks / 2,
      .level1 = 0,
      .duration1 = period_ticks - period_ticks / 2,
  };
  rmt_symbol_word_t pulses[STEP_BATCH_SIZE];
  for (size_t index = 0; index < STEP_BATCH_SIZE; ++index) {
    pulses[index] = step;
  }
  const rmt_transmit_config_t transmit_config = {0};
  ESP_LOGI(TAG, "Move starts in one second");
  vTaskDelay(pdMS_TO_TICKS(1000));
  for (int remaining = abs(signed_steps); remaining > 0;) {
    const int count = remaining < STEP_BATCH_SIZE ? remaining : STEP_BATCH_SIZE;
    const int timeout_ms = (int)(count * period_ticks / (RMT_RESOLUTION_HZ / 1000)) + 1000;
    ESP_GOTO_ON_ERROR(
        rmt_transmit(channel, encoder, pulses, count * sizeof(pulses[0]), &transmit_config),
        disable_channel, TAG, "Start STEP pulses");
    ESP_GOTO_ON_ERROR(rmt_tx_wait_all_done(channel, timeout_ms), disable_channel,
                      TAG, "Wait for STEP pulses");
    remaining -= count;
  }

disable_channel:
  ESP_ERROR_CHECK_WITHOUT_ABORT(rmt_disable(channel));
delete_encoder:
  ESP_ERROR_CHECK_WITHOUT_ABORT(rmt_del_encoder(encoder));
delete_channel:
  ESP_ERROR_CHECK_WITHOUT_ABORT(rmt_del_channel(channel));
  ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_set_direction(motor->step_gpio, GPIO_MODE_OUTPUT));
  return ret;
}

// Run one move per boot and report the joint angle estimated from STEP pulses.
void app_main(void) {
  const esp_err_t gpio_error = idle_step_outputs();
  if (gpio_error != ESP_OK) {
    ESP_LOGE(TAG, "Failed to hold STEP outputs low (%s)", esp_err_to_name(gpio_error));
    return;
  }
  if (kMotorToTest == kMotorNone) {
    ESP_LOGI(TAG, "No motor selected. Edit kMotorToTest to run a test.");
    return;
  }
  if (kMotorToTest < kMotorUpDown || kMotorToTest >= kMotorCount) {
    ESP_LOGE(TAG, "Invalid motor selection");
    return;
  }

  const MotorConfig* motor = &kMotors[kMotorToTest];
  const float travel_deg = kTargetAngleDeg - kStartingAngleDeg;
  if (!isfinite(travel_deg) || fabsf(travel_deg) > kMaxTravelDeg) {
    ESP_LOGE(TAG, "Requested move exceeds the %.2f degree test limit", kMaxTravelDeg);
    return;
  }

  const float steps_per_degree =
      FULL_STEPS_PER_REV * MICROSTEPS_PER_FULL_STEP * motor->gear_ratio / 360.0f;
  const int signed_steps = (int)lroundf(travel_deg * steps_per_degree);
  if (signed_steps == 0) {
    ESP_LOGI(TAG, "No move requested for %s. Edit kTargetAngleDeg.", motor->name);
    return;
  }

  const float period_ticks = RMT_RESOLUTION_HZ / (kJogSpeedDegPerSec * steps_per_degree);
  if (!isfinite(period_ticks) || period_ticks < 2 ||
      period_ticks > 2 * RMT_MAX_HALF_PERIOD_TICKS) {
    ESP_LOGE(TAG, "Jog speed is outside the STEP pulse timing range");
    return;
  }

  ESP_LOGI(TAG, "%s move from %.3f to %.3f degrees (%d signed steps)",
           motor->name, kStartingAngleDeg, kTargetAngleDeg, signed_steps);
  if (move_stepper(motor, signed_steps, (uint32_t)lroundf(period_ticks)) == ESP_OK) {
    const float estimated_angle = kStartingAngleDeg + signed_steps / steps_per_degree;
    ESP_LOGI(TAG, "Move complete. Estimated %s angle is %.3f degrees",
             motor->name, estimated_angle);
  }
}
