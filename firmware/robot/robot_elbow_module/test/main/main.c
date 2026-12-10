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

static const char* const TAG = "elbow_motor_test";

// Assign the physical pose at boot a joint angle, then set the desired angle.
// With a starting angle of 0, try +0.1 or -0.1 for the first direction check.
//Positive move forearm downward, negative move forearm upward. The test will fail if the requested move exceeds kMaxTravelDeg.
static const float kStartingAngleDeg = 0.0f;
static const float kTargetAngleDeg = 0.0f;
static const float kJogSpeedDegPerSec = 0.5f;
static const float kMaxTravelDeg = 2.0f;

// Match the elbow motor, gearing and hardware microstep mode.
static const float kGearRatio = 15.0f;
static const bool kReverseDirection = true;

enum {
  ELBOW_DIR_GPIO = GPIO_NUM_6,
  ELBOW_STEP_GPIO = GPIO_NUM_7,
  FULL_STEPS_PER_REV = 200,
  MICROSTEPS_PER_FULL_STEP = 32,
  RMT_RESOLUTION_HZ = 200000,
  RMT_MAX_HALF_PERIOD_TICKS = 32767,
  // Fit each batch and its end marker in the initial RMT buffer.
  STEP_BATCH_SIZE = SOC_RMT_MEM_WORDS_PER_CHANNEL / 2 - 1,
};

// Run a finite pulse train. Each rising STEP edge represents one microstep.
static esp_err_t move_stepper(int signed_steps, uint32_t period_ticks) {
  const int step_count = abs(signed_steps);
  const gpio_config_t outputs = {
      .pin_bit_mask = (1ULL << ELBOW_DIR_GPIO) | (1ULL << ELBOW_STEP_GPIO),
      .mode = GPIO_MODE_OUTPUT,
  };
  ESP_RETURN_ON_ERROR(gpio_set_level(ELBOW_STEP_GPIO, 0), TAG, "Set STEP idle");
  ESP_RETURN_ON_ERROR(gpio_set_level(ELBOW_DIR_GPIO,
                                     (signed_steps < 0) != kReverseDirection),
                      TAG, "Set DIR");
  ESP_RETURN_ON_ERROR(gpio_config(&outputs), TAG, "Configure STEP and DIR");

  const rmt_tx_channel_config_t channel_config = {
      .gpio_num = ELBOW_STEP_GPIO,
      .clk_src = RMT_CLK_SRC_XTAL,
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

  // At 200 kHz, each nonzero duration meets the DRV8825 pulse width requirement.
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
  for (int remaining = step_count; remaining > 0;) {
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
  ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_config(&outputs));
  return ret;
}

// Run one move per boot and report the final angle estimated from STEP pulses.
void app_main(void) {
  const float travel_deg = kTargetAngleDeg - kStartingAngleDeg;
  if (!isfinite(travel_deg) || fabsf(travel_deg) > kMaxTravelDeg) {
    ESP_LOGE(TAG, "Requested move exceeds the %.2f degree test limit", kMaxTravelDeg);
    return;
  }

  const float steps_per_degree =
      FULL_STEPS_PER_REV * MICROSTEPS_PER_FULL_STEP * kGearRatio / 360.0f;
  const int signed_steps = (int)lroundf(travel_deg * steps_per_degree);
  if (signed_steps == 0) {
    ESP_LOGI(TAG, "No move requested. Edit kTargetAngleDeg to run a test.");
    return;
  }

  const float period_ticks = RMT_RESOLUTION_HZ / (kJogSpeedDegPerSec * steps_per_degree);
  if (!isfinite(period_ticks) || period_ticks < 2 ||
      period_ticks > 2 * RMT_MAX_HALF_PERIOD_TICKS) {
    ESP_LOGE(TAG, "Jog speed is outside the STEP pulse timing range");
    return;
  }

  ESP_LOGI(TAG, "Elbow move from %.3f to %.3f degrees (%d signed steps)",
           kStartingAngleDeg, kTargetAngleDeg, signed_steps);
  if (move_stepper(signed_steps, (uint32_t)lroundf(period_ticks)) == ESP_OK) {
    const float estimated_angle = kStartingAngleDeg + signed_steps / steps_per_degree;
    ESP_LOGI(TAG, "Move complete. Estimated elbow angle is %.3f degrees", estimated_angle);
  }
}
