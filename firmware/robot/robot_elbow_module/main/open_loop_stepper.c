/* Oskar Lind, Majd */
#include "open_loop_stepper.h"

#include <limits.h>
#include <math.h>
#include <stdlib.h>

#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "motor_ramping.h"
#include "soc/soc_caps.h"

static const char* const TAG = "Elbow open loop";

enum {
  RMT_CLOCK_HZ = 1000000,
  STEP_HIGH_US = 5,
  // Leave one millisecond for task overhead. The 40 deg/s configuration
  // needs up to 107 STEP symbols per update. Store the whole burst plus EOF.
  BURST_DURATION_US = (ELBOW_OPEN_LOOP_UPDATE_MS - 1) * 1000,
  RMT_BUFFER_SYMBOLS = 3 * SOC_RMT_MEM_WORDS_PER_CHANNEL,
  MAX_BURST_STEPS = RMT_BUFFER_SYMBOLS - 1,
  BURST_TIMEOUT_MS = 2 * ELBOW_OPEN_LOOP_UPDATE_MS,
};

typedef struct {
  int target_steps;
  AngularVelocity speed;
  bool stop_requested;
  bool faulted;
  bool target_pending;
} OpenLoopCommand;

static OpenLoopCommand s_command;
static portMUX_TYPE s_command_lock = portMUX_INITIALIZER_UNLOCKED;

// Once initialized, only the motor task accesses the RMT and position state.
static const stepper_control_config_t* s_config;
static rmt_channel_handle_t s_step_channel;
static rmt_encoder_handle_t s_pulse_encoder;
static rmt_symbol_word_t s_pulses[MAX_BURST_STEPS];
static JointAngle s_starting_angle;
static float s_steps_per_degree;
static int s_position_steps;
static AngularVelocity s_velocity;
static float s_fractional_steps;
static bool s_stopped;
static bool s_position_unknown;

// Initialize the RMT transmitter and the scale used to count completed steps.
esp_err_t elbow_open_loop_init(const stepper_control_config_t* config,
                              JointAngle starting_angle) {
  const unsigned microsteps = MAX((unsigned)config->microstepping_mode, 1U);
  const float steps_per_degree =
      config->steps_per_rev * microsteps * config->gear_ratio / 360.0f;
  ESP_RETURN_ON_FALSE(
      isfinite(steps_per_degree) && steps_per_degree > 0.0f && isfinite(starting_angle.degree),
      ESP_ERR_INVALID_ARG, TAG, "Invalid motor scale or boot angle");
  ESP_RETURN_ON_FALSE(
      isfinite(config->max_accel.dps2) && config->max_accel.dps2 > 0.0f &&
          isfinite(config->max_speed_increasing_angle.dps) &&
          isfinite(config->max_speed_decreasing_angle.dps) &&
          config->max_speed_increasing_angle.dps > 0.0f &&
          config->max_speed_decreasing_angle.dps > 0.0f,
      ESP_ERR_INVALID_ARG, TAG, "Invalid open-loop speed or acceleration limits");

  ESP_RETURN_ON_ERROR(gpio_set_level(config->step_gpio, 0), TAG, "Set STEP idle");
  ESP_RETURN_ON_ERROR(gpio_set_level(config->dir_gpio, 0), TAG, "Set DIR idle");
  uint64_t pin_mask = (1ULL << config->step_gpio) | (1ULL << config->dir_gpio);
  if (config->enable_gpio != GPIO_NUM_NC) {
    ESP_RETURN_ON_ERROR(gpio_set_level(config->enable_gpio, 1), TAG, "Disable motor driver");
    pin_mask |= 1ULL << config->enable_gpio;
  }
  const gpio_config_t outputs = {.pin_bit_mask = pin_mask, .mode = GPIO_MODE_OUTPUT};
  ESP_RETURN_ON_ERROR(gpio_config(&outputs), TAG, "Configure stepper GPIOs");

  const rmt_tx_channel_config_t tx_config = {
      .gpio_num = config->step_gpio,
      .clk_src = RMT_CLK_SRC_XTAL,
      .resolution_hz = RMT_CLOCK_HZ,
      .mem_block_symbols = RMT_BUFFER_SYMBOLS,
      .trans_queue_depth = 1,
  };
  const rmt_copy_encoder_config_t encoder_config = {};
  ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_config, &s_step_channel), TAG,
                      "Create STEP transmitter");
  esp_err_t ret;
  ESP_GOTO_ON_ERROR(rmt_new_copy_encoder(&encoder_config, &s_pulse_encoder),
                    delete_channel, TAG, "Create STEP encoder");
  ESP_GOTO_ON_ERROR(rmt_enable(s_step_channel), delete_encoder, TAG, "Enable STEP transmitter");

  s_config = config;
  s_starting_angle = starting_angle;
  s_steps_per_degree = steps_per_degree;
  return ESP_OK;

delete_encoder:
  ESP_ERROR_CHECK_WITHOUT_ABORT(rmt_del_encoder(s_pulse_encoder));
delete_channel:
  ESP_ERROR_CHECK_WITHOUT_ABORT(rmt_del_channel(s_step_channel));
  ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_set_direction(config->step_gpio, GPIO_MODE_OUTPUT));
  return ret;
}

// Store angle and speed together so the motor task sees a complete command.
esp_err_t elbow_open_loop_set_target(JointAngle angle, AngularVelocity speed) {
  const double steps = ((double)angle.degree - s_starting_angle.degree) * s_steps_per_degree;
  // Keep the distance between any two targets representable as a signed int.
  const int count_limit = INT_MAX / 2;
  if (!isfinite(steps) || steps < -count_limit || steps > count_limit ||
      !isfinite(speed.dps) || speed.dps <= 0.0f) {
    return ESP_ERR_INVALID_ARG;
  }
  const int target_steps = (int)lround(steps);
  portENTER_CRITICAL(&s_command_lock);
  const bool blocked = s_command.stop_requested || s_command.faulted;
  if (!blocked) {
    s_command.target_steps = target_steps;
    s_command.speed = speed;
    s_command.target_pending = true;
  }
  portEXIT_CRITICAL(&s_command_lock);
  return blocked ? ESP_ERR_INVALID_STATE : ESP_OK;
}

// Prevent further bursts after the current finite transmission completes.
void elbow_open_loop_request_stop(void) {
  portENTER_CRITICAL(&s_command_lock);
  s_command.stop_requested = true;
  s_command.target_pending = false;
  portEXIT_CRITICAL(&s_command_lock);
}

// Ramp toward a quantized joint target and carry fractional steps across ticks.
static int plan_burst(const OpenLoopCommand* command) {
  const int remaining = command->target_steps - s_position_steps;
  if (remaining == 0 || command->speed.dps <= 0.0f) {
    s_velocity.dps = 0.0f;
    s_fractional_steps = 0.0f;
    return 0;
  }

  // The ramp only uses the angle difference, so supply joint degrees directly.
  const MotorRampingArgs ramp = {
      .current_angle = {0.0f},
      .target_angle = {(float)remaining / s_steps_per_degree},
      .current_velocity = s_velocity,
      .max_acceleration = s_config->max_accel,
      .max_speed_decreasing_angle = {
          fminf(command->speed.dps, s_config->max_speed_decreasing_angle.dps)},
      .max_speed_increasing_angle = {
          fminf(command->speed.dps, s_config->max_speed_increasing_angle.dps)},
      .timestep_ms = ELBOW_OPEN_LOOP_UPDATE_MS,
  };
  s_velocity = motor_ramping_trapezoidal(&ramp);
  if ((s_velocity.dps < 0.0f) != (remaining < 0)) {
    s_fractional_steps = 0.0f;
    return 0;
  }

  const float budget = s_fractional_steps + fabsf(s_velocity.dps) *
      s_steps_per_degree * (ELBOW_OPEN_LOOP_UPDATE_MS / 1000.0f);
  const int count = (int)fminf(budget, MAX_BURST_STEPS);
  s_fractional_steps = budget - floorf(budget);
  const int bounded_count = MIN(count, abs(remaining));
  return remaining < 0 ? -bounded_count : bounded_count;
}

// Send an entire finite waveform and wait while other tasks can receive CAN.
static esp_err_t send_burst(int signed_steps) {
  const int count = abs(signed_steps);
  const int period_us = BURST_DURATION_US / count;
  const rmt_symbol_word_t pulse = {
      .level0 = 1, .duration0 = STEP_HIGH_US,
      .level1 = 0, .duration1 = period_us - STEP_HIGH_US,
  };
  for (int i = 0; i < count; ++i) {
    s_pulses[i] = pulse;
  }
  const bool dir_high = (signed_steps < 0) != (s_config->direction == STEPPER_DIR_REVERSE);
  ESP_RETURN_ON_ERROR(gpio_set_level(s_config->dir_gpio, dir_high), TAG, "Set DIR");
  if (s_config->enable_gpio != GPIO_NUM_NC) {
    ESP_RETURN_ON_ERROR(gpio_set_level(s_config->enable_gpio, 0), TAG, "Enable motor driver");
  }
  esp_rom_delay_us(5);
  const rmt_transmit_config_t tx_config = {.flags.queue_nonblocking = true};
  ESP_RETURN_ON_ERROR(
      rmt_transmit(s_step_channel, s_pulse_encoder, s_pulses, count * sizeof(pulse), &tx_config),
      TAG, "Queue STEP burst");
  return rmt_tx_wait_all_done(s_step_channel, BURST_TIMEOUT_MS);
}

// Only a burst fault disables the transmitter and requires a new reference.
static void disable_failed_motor(void) {
  if (s_config->enable_gpio != GPIO_NUM_NC) {
    ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_set_level(s_config->enable_gpio, 1));
  }
  esp_err_t err = rmt_disable(s_step_channel);
  if (err == ESP_ERR_INVALID_STATE) {
    // TX can finish between the driver's checks for its running and idle states.
    err = rmt_disable(s_step_channel);
  }
  ESP_ERROR_CHECK_WITHOUT_ABORT(err);
  ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_set_direction(s_config->step_gpio, GPIO_MODE_OUTPUT));
}

ElbowOpenLoopState elbow_open_loop_state(void) {
  if (s_position_unknown) {
    return ELBOW_STATE_ESTIMATE_LOST;
  }
  return s_stopped ? ELBOW_STATE_STOPPED : ELBOW_STATE_READY;
}

int32_t elbow_open_loop_steps(void) {
  return s_position_steps;
}

float elbow_open_loop_scale(void) {
  return s_steps_per_degree;
}

// Count completed bursts only. An unconfirmed burst invalidates the estimate.
bool elbow_open_loop_update(JointAngle* estimated_angle) {
  if (!s_position_unknown) {
    portENTER_CRITICAL(&s_command_lock);
    const OpenLoopCommand command = s_command;
    s_command.stop_requested = false;
    s_command.target_pending = false;
    portEXIT_CRITICAL(&s_command_lock);

    if (command.stop_requested) {
      // The preceding burst has finished. Discard its old target and hold still.
      // Only a new CAN target can start another burst.
      s_stopped = true;
      s_velocity.dps = 0.0f;
      s_fractional_steps = 0.0f;
      if (s_config->enable_gpio != GPIO_NUM_NC) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_set_level(s_config->enable_gpio, 1));
      }
    } else if (!s_stopped || command.target_pending) {
      s_stopped = false;
      const int steps = plan_burst(&command);
      if (steps != 0) {
        const esp_err_t err = send_burst(steps);
        if (err == ESP_OK) {
          s_position_steps += steps;
        } else {
          portENTER_CRITICAL(&s_command_lock);
          s_command.faulted = true;
          s_command.target_pending = false;
          portEXIT_CRITICAL(&s_command_lock);
          disable_failed_motor();
          s_position_unknown = true;
          ESP_LOGE(TAG, "STEP burst failed (%s). Reboot from the reference pose.",
                   esp_err_to_name(err));
        }
      }
    }
  }
  *estimated_angle = (JointAngle){
      s_starting_angle.degree + (float)s_position_steps / s_steps_per_degree};
  return !s_position_unknown;
}
