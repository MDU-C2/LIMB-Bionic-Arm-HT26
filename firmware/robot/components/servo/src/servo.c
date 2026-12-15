/* Johan Sandred (LIMB-HT25), Jonas Gerne, Christian Mokhtar, Majd */
#include "servo.h"

#include <limits.h>
#include <math.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_err.h"
#include "hal/ledc_types.h"
#include "limb_utils.h"

static const char* const TAG = "Servo";

// We support a static amount of servo motors, so we statically allocate space
// for them.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
static servo_config_t s_servo_configs[LEDC_CHANNEL_MAX] = {0};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

// Convert microseconds to duty cycle
uint32_t us_to_duty(uint32_t us) {
  us = LIMB_CLAMP(us, SERVO_MIN_US, SERVO_MAX_US);
  return (uint32_t)((uint64_t)SERVO_MAX_DUTY * us / SERVO_PERIOD_US);
}

uint32_t duty_to_us(uint32_t duty) {
  return (uint32_t)((uint64_t)duty * SERVO_PERIOD_US / SERVO_MAX_DUTY);
}

float pulse_width_to_angle(const servo_config_t* servo, uint16_t pw_us) {
  float angle = LIMB_LERP_FROM_RANGE((float)pw_us, (float)servo->min_pulse_us,
                                     (float)servo->max_pulse_us,
                                     servo->min_angle, servo->max_angle);
  if (servo->direction == SERVO_DIR_REVERSE) {
    angle = servo->min_angle + (servo->max_angle - angle);
  }
  return angle;
}

uint16_t angle_to_pulse_width(const servo_config_t* servo, float angle_deg) {
  angle_deg = LIMB_CLAMP(angle_deg, servo->min_angle, servo->max_angle);
  if (servo->direction == SERVO_DIR_REVERSE) {
    angle_deg = servo->min_angle + (servo->max_angle - angle_deg);
  }
  const float us =
      LIMB_LERP_FROM_RANGE(angle_deg, servo->min_angle, servo->max_angle,
                           servo->min_pulse_us, servo->max_pulse_us);
  return (uint16_t)us;
}

// Initialize all servos
static esp_err_t servo_led_init_impl(const servo_config_t* servos, size_t servos_size,
                                    bool start_at_minimum, bool drive_at_boot) {
  if (servos_size > LIMB_ARR_LEN(s_servo_configs)) {
    ESP_LOGE(TAG, "Tried to initialize more servos than are supported (%u)",
             LIMB_ARR_LEN(s_servo_configs));
    return ESP_ERR_INVALID_ARG;
  }

  ESP_LOGI(TAG, "Initializing LEDC for %d servos", servos_size);

  // Configure LEDC timer (shared by all servos)
  ledc_timer_config_t ledc_timer = {.speed_mode = LEDC_LOW_SPEED_MODE,
                                    .duty_resolution = SERVO_RES_BITS,
                                    .timer_num = LEDC_TIMER_0,
                                    .freq_hz = SERVO_FREQ_HZ,
                                    .clk_cfg = LEDC_AUTO_CLK};
  ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

  ESP_LOGI(TAG, "Timer configured");
  // Configure each servo channel individually
  for (int i = 0; i < servos_size; i++) {
    ESP_LOGI(TAG, "Configuring %s on GPIO%d, Channel %d", servos[i].name,
             servos[i].gpio_pin, servos[i].ledc_channel);

    ledc_channel_config_t channel_config1 = {.gpio_num = servos[i].gpio_pin,
                                             .speed_mode = LEDC_LOW_SPEED_MODE,
                                             .channel = servos[i].ledc_channel,
                                             .intr_type = LEDC_INTR_DISABLE,
                                             .timer_sel = LEDC_TIMER_0,
                                             .duty = 0,
                                             .hpoint = 0};

    ESP_ERROR_CHECK(ledc_channel_config(&channel_config1));
    vTaskDelay(pdMS_TO_TICKS(10));
  }

  ESP_RETURN_ON_ERROR(ledc_fade_func_install(0), TAG, "Install servo fade driver");

  ESP_LOGI(TAG, "All channels configured, setting initial positions");

  // The hand demo uses logical minimum as its wrist reference.
  for (size_t i = 0; drive_at_boot && i < servos_size; i++) {
    const servo_config_t* servo = &servos[i];
    const float initial_angle = start_at_minimum
                                    ? servo->min_angle
                                    : (servo->min_angle + servo->max_angle) / 2.F;
    servo_move_to_angle(servo, initial_angle);
    vTaskDelay(pdMS_TO_TICKS(50));  // Small delay between servo movements
  }

  // Copy the configs.
  for (int i = 0; i < servos_size; i++) {
    s_servo_configs[i] = servos[i];
  }

  ESP_LOGI(TAG, "All servos initialized");
  // vTaskDelay(pdMS_TO_TICKS(2000));
  return ESP_OK;
}

esp_err_t servo_led_init(const servo_config_t* servos, size_t servos_size) {
  return servo_led_init_impl(servos, servos_size, false, true);
}

esp_err_t servo_led_init_idle(const servo_config_t* servos, size_t servos_size) {
  return servo_led_init_impl(servos, servos_size, false, false);
}

esp_err_t servo_led_init_at_minimum(const servo_config_t* servos, size_t servos_size) {
  return servo_led_init_impl(servos, servos_size, true, true);
}

/* Christian Mokhtar, Majd */
esp_err_t servo_stop_motion(const servo_config_t* servo) {
#if SOC_LEDC_SUPPORT_FADE_STOP
  return ledc_fade_stop(LEDC_LOW_SPEED_MODE, servo->ledc_channel);
#else
  (void)servo;
  return ESP_ERR_NOT_SUPPORTED;
#endif
}

static void cancel_servo_fade(const servo_config_t* servo) {
#if SOC_LEDC_SUPPORT_FADE_STOP
  ESP_ERROR_CHECK_WITHOUT_ABORT(servo_stop_motion(servo));
#else
  (void)servo;
#endif
}

uint16_t servo_read_pulse_us(const servo_config_t* servo) {
  const uint32_t pulse = duty_to_us(ledc_get_duty(LEDC_LOW_SPEED_MODE, servo->ledc_channel));
  return (uint16_t)LIMB_CLAMP(pulse, SERVO_MIN_US, SERVO_MAX_US);
}

esp_err_t servo_jog_pulse(const servo_config_t* servo, bool increase, bool expanded) {
#if SOC_LEDC_SUPPORT_FADE_STOP
  const esp_err_t stopped = servo_stop_motion(servo);
  if (stopped != ESP_OK) {
    return stopped;
  }
#endif
  // Keep the command relative to the current PWM, including after widening the range.
  const int current = servo_read_pulse_us(servo);
  const int lower = expanded ? SERVO_MIN_US : (int)servo->min_pulse_us;
  const int upper = expanded ? SERVO_MAX_US : (int)servo->max_pulse_us;
  if ((increase && current >= upper) || (!increase && current <= lower)) {
    return ESP_OK;
  }
  const int target = increase ? MIN(current + 10, upper) : MAX(current - 10, lower);
  return ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, servo->ledc_channel, us_to_duty(target), 0);
}

esp_err_t servo_move_to_angle_with_speed(const servo_config_t* servo, float angle,
                                    AngularVelocity speed) {
  const AngularVelocity clamped_speed = {MIN(speed.dps, servo->max_speed.dps)};
  const float clamped_angle =
      LIMB_CLAMP(angle, servo->min_angle, servo->max_angle);

  // Stop the previous fade before reading the PWM used for the next ramp.
#if SOC_LEDC_SUPPORT_FADE_STOP
  ESP_RETURN_ON_ERROR(servo_stop_motion(servo), TAG, "Stop previous servo ramp");
#endif
  // We find the current angle based on the current duty.
  const uint32_t current_duty =
      ledc_get_duty(LEDC_LOW_SPEED_MODE, servo->ledc_channel);
  const uint16_t current_us = duty_to_us(current_duty);
  const float current_angle = pulse_width_to_angle(servo, current_us);

  const uint16_t us = angle_to_pulse_width(servo, clamped_angle);
  const uint32_t duty = us_to_duty(us);
  if (duty == current_duty) {
    return ESP_OK;
  }
  const float abs_angle_diff = fabsf(clamped_angle - current_angle);
  const float duration_ms = abs_angle_diff / clamped_speed.dps * 1000.F;
  if (!isfinite(duration_ms) || duration_ms > INT_MAX / 2) {
    ESP_LOGW(TAG, "Servo travel time is out of range");
    return ESP_ERR_INVALID_ARG;
  }
  const int time_to_move_ms = (int)fmaxf(1.F, duration_ms);

  const ledc_channel_t channel = servo->ledc_channel;
  ESP_RETURN_ON_ERROR(ledc_set_fade_time_and_start(
      LEDC_LOW_SPEED_MODE, channel, duty, time_to_move_ms, LEDC_FADE_NO_WAIT),
      TAG, "Start servo ramp");
  ESP_LOGI(TAG, "%s -> %f° (%u us)", servo->name, clamped_angle, us);
  return ESP_OK;
}

void servo_fade_to_angle(const servo_config_t* servo, float angle,
                         uint32_t fade_ms) {
  const uint16_t us = angle_to_pulse_width(servo, angle);
  const uint32_t duty = us_to_duty(us);

  cancel_servo_fade(servo);
  ESP_ERROR_CHECK_WITHOUT_ABORT(
      ledc_set_fade_time_and_start(LEDC_LOW_SPEED_MODE, servo->ledc_channel,
                                   duty, fade_ms, LEDC_FADE_NO_WAIT));

  ESP_LOGI(TAG, "%s -> %f° (%u us)", servo->name, angle, us);
}

// Write angle to specific servo channel
void servo_move_to_angle(const servo_config_t* servo, float angle) {
  const uint16_t us = angle_to_pulse_width(servo, angle);

  // Set duty cycle
  const uint32_t duty = us_to_duty(us);
  ledc_set_duty(LEDC_LOW_SPEED_MODE, servo->ledc_channel, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, servo->ledc_channel);

  ESP_LOGI(TAG, "%s -> %f° (%u us)", servo->name, angle, us);
}

// ============================================================================
// GESTURE IMPLEMENTATION
// ============================================================================

void make_fist_gesture(void) {
  ESP_LOGI(TAG, "Executing 'Make Fist' gesture");
  for (int i = 0; i < LIMB_ARR_LEN(s_servo_configs); i++) {
    if (s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
      servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
    } else {
      servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
    }
  }
  vTaskDelay(pdMS_TO_TICKS(1000));  // Hold for 1 second
}

void open_hand_gesture(void) {
  ESP_LOGI(TAG, "Executing 'Open Hand' gesture");
  for (int i = 0; i < LIMB_ARR_LEN(s_servo_configs); i++) {
    if (s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
      servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
    } else {
      servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
    }
  }
  vTaskDelay(pdMS_TO_TICKS(1000));  // Hold for 1 second
}

void make_peace_gesture(void) {
  ESP_LOGI(TAG, "Executing 'Peace' gesture");
  for (int i = 0; i < LIMB_ARR_LEN(s_servo_configs); i++) {
    if (i == 1 || i == 2) {  // Index and Middle fingers
      if (s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
      } else {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
      }
    } else {  // Other fingers
      if (s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
      } else {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
      }
    }
  }
  vTaskDelay(pdMS_TO_TICKS(1000));  // Hold for 1 second
}

void count_to_five_gesture(void) {
  ESP_LOGI(TAG, "Executing 'Count to Five' gesture");
  // Start with all fingers closed
  make_fist_gesture();

  // Open fingers one by one
  for (int i = 0; i < 5; i++) {
    if (s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
      servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
    } else {
      servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
    }
    vTaskDelay(pdMS_TO_TICKS(500));  // Wait half a second between fingers
  }

  vTaskDelay(pdMS_TO_TICKS(1000));  // Hold for 1 second
}

void rock_gesture(void) {
  ESP_LOGI(TAG, "Executing 'Rock' gesture");
  for (int i = 0; i < LIMB_ARR_LEN(s_servo_configs); i++) {
    if (i == 0 || i == 1 || i == 4) {  // Thumb, Index, Pinky fingers
      if (s_servo_configs[i].direction == SERVO_DIR_NORMAL) {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
      } else {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
      }
    } else {  // Index and Middle fingers
      if (s_servo_configs[i].direction == SERVO_DIR_NORMAL) {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
      } else {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
      }
    }
  }
  vTaskDelay(pdMS_TO_TICKS(1000));  // Hold for 1 second
}

void flip_off_gesture(void) {
  ESP_LOGI(TAG, "Executing 'Flip Off' gesture");
  for (int i = 0; i < LIMB_ARR_LEN(s_servo_configs); i++) {
    if (i == 2) {  // Middle finger
      if (s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
      } else {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
      }
    } else {  // Other fingers
      if (s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].max_angle);
      } else {
        servo_move_to_angle(&s_servo_configs[i], s_servo_configs[i].min_angle);
      }
    }
  }
  vTaskDelay(pdMS_TO_TICKS(1000));  // Hold for 1 second
}

void custom_grip_1(void) {
  ESP_LOGI(TAG, "Executing 'custom grip 1' gesture");
  // for (int i = 0; i < LIMB_ARR_LEN(s_servo_configs); i++) {
  //     if(s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
  //         //always in reverse direction
  //         servo_write_deg_channel(i, 90);
  //     }
  // }
  servo_move_to_angle(&s_servo_configs[0], 120);  // thumb
  servo_move_to_angle(&s_servo_configs[1], 90);   // pinky
  servo_move_to_angle(&s_servo_configs[2], 90);   // ring
  servo_move_to_angle(&s_servo_configs[3], 120);  // mid
  servo_move_to_angle(&s_servo_configs[4], 120);  // index
  vTaskDelay(pdMS_TO_TICKS(1000));                // Hold for 1 second
  vTaskDelay(pdMS_TO_TICKS(1000));                // Hold for 1 second
}

void custom_grip_2(void) {
  ESP_LOGI(TAG, "Executing 'custom grip 2' gesture");
  // for (int i = 0; i < LIMB_ARR_LEN(s_servo_configs); i++) {
  //     if(s_servo_configs[i].direction == SERVO_DIR_REVERSE) {
  //         //always in reverse direction
  //         servo_write_deg_channel(i, 60);
  //     }
  // }
  servo_move_to_angle(&s_servo_configs[0], 60);  // thumb
  servo_move_to_angle(&s_servo_configs[1], 60);  // pinky
  servo_move_to_angle(&s_servo_configs[2], 60);  // ring
  servo_move_to_angle(&s_servo_configs[3], 60);  // mid
  servo_move_to_angle(&s_servo_configs[4], 60);  // index
  vTaskDelay(pdMS_TO_TICKS(1000));               // Hold for 1 second
}

// ============================================================================
// ROTARY ENCODER IMPLEMENTATION
// ============================================================================

static int encoder_value = 0;
static bool button_pressed = false;
static uint32_t last_button_time = 0;
static const uint32_t DEBOUNCE_TIME_MS = 200;

// ISR for CLK pin (rotary encoder rotation)
static void IRAM_ATTR rotary_clk_isr_handler(void* arg) {
  int clk_state = gpio_get_level(ROTARY_ENCODER_CLK_GPIO);
  int dt_state = gpio_get_level(ROTARY_ENCODER_DT_GPIO);

  if (clk_state == 0) {  // Falling edge on CLK
    if (dt_state == 1) {
      encoder_value++;  // Clockwise
    } else {
      encoder_value--;  // Counter-clockwise
    }
  }
}

// ISR for button press
static void IRAM_ATTR rotary_button_isr_handler(void* arg) {
  uint32_t current_time = xTaskGetTickCountFromISR() * portTICK_PERIOD_MS;

  // Debounce check
  if (current_time - last_button_time > DEBOUNCE_TIME_MS) {
    button_pressed = true;
    last_button_time = current_time;
  }
}

// Initialize rotary encoder
esp_err_t rotary_encoder_init(void) {
  ESP_LOGI(TAG, "Initializing rotary encoder");

  // Configure CLK pin (rotation detection)
  gpio_config_t clk_conf = {
      .pin_bit_mask = (1ULL << ROTARY_ENCODER_CLK_GPIO),
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_NEGEDGE  // Trigger on falling edge
  };
  ESP_ERROR_CHECK(gpio_config(&clk_conf));

  // Configure DT pin (direction detection)
  gpio_config_t dt_conf = {.pin_bit_mask = (1ULL << ROTARY_ENCODER_DT_GPIO),
                           .mode = GPIO_MODE_INPUT,
                           .pull_up_en = GPIO_PULLUP_ENABLE,
                           .pull_down_en = GPIO_PULLDOWN_DISABLE,
                           .intr_type = GPIO_INTR_DISABLE};
  ESP_ERROR_CHECK(gpio_config(&dt_conf));

  // Configure SW pin (button)
  gpio_config_t sw_conf = {
      .pin_bit_mask = (1ULL << ROTARY_ENCODER_SW_GPIO),
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_NEGEDGE  // Trigger on button press
  };
  ESP_ERROR_CHECK(gpio_config(&sw_conf));

  // Install GPIO ISR service
  gpio_install_isr_service(0);

  // Attach interrupt handlers
  gpio_isr_handler_add(ROTARY_ENCODER_CLK_GPIO, rotary_clk_isr_handler, NULL);
  gpio_isr_handler_add(ROTARY_ENCODER_SW_GPIO, rotary_button_isr_handler, NULL);

  ESP_LOGI(TAG, "Rotary encoder initialized on CLK:%d, DT:%d, SW:%d",
           ROTARY_ENCODER_CLK_GPIO, ROTARY_ENCODER_DT_GPIO,
           ROTARY_ENCODER_SW_GPIO);

  return ESP_OK;
}

// Get current encoder value
int get_encoder_value(void) { return encoder_value; }

// Check if button was pressed and clear the flag
bool is_encoder_button_pressed(void) {
  if (button_pressed) {
    button_pressed = false;
    return true;
  }
  return false;
}

// Calibration mode function
void start_calibration_mode(void) {
  ESP_LOGI(TAG, "=== STARTING CALIBRATION MODE ===");
  ESP_LOGI(TAG, "Use rotary encoder to adjust angles");
  ESP_LOGI(TAG, "Press button to confirm each setting");

  calibration_state_t state = CAL_STATE_SELECT_FINGER;
  int selected_finger = 0;
  int temp_min_angle = 0;
  int temp_max_angle = 180;

  encoder_value = selected_finger;  // Start at first finger

  while (state != CAL_STATE_DONE) {
    vTaskDelay(pdMS_TO_TICKS(50));  // Small delay for responsiveness

    switch (state) {
      case CAL_STATE_SELECT_FINGER:
        // Select which finger to calibrate
        selected_finger = encoder_value;
        if (selected_finger < 0) {
          selected_finger = 0;
          encoder_value = 0;
        }
        if (selected_finger >= LIMB_ARR_LEN(s_servo_configs)) {
          selected_finger = LIMB_ARR_LEN(s_servo_configs) - 1;
          encoder_value = LIMB_ARR_LEN(s_servo_configs) - 1;
        }

        // Visual feedback - move the selected servo slightly
        static int last_selected = -1;
        if (last_selected != selected_finger) {
          ESP_LOGI(TAG, "Selected finger: %s",
                   s_servo_configs[selected_finger].name);
          servo_move_to_angle(&s_servo_configs[selected_finger], 90);
          last_selected = selected_finger;
        }

        if (is_encoder_button_pressed()) {
          ESP_LOGI(TAG, "Calibrating %s",
                   s_servo_configs[selected_finger].name);
          state = CAL_STATE_SET_MIN;
          temp_min_angle = s_servo_configs[selected_finger].min_angle;
          encoder_value = temp_min_angle;
        }
        break;

      case CAL_STATE_SET_MIN:
        // Set minimum angle
        temp_min_angle = encoder_value;
        if (temp_min_angle < 0) {
          temp_min_angle = 0;
          encoder_value = 0;
        }
        if (temp_min_angle > 180) {
          temp_min_angle = 180;
          encoder_value = 180;
        }

        // Move servo to current angle for visual feedback
        servo_move_to_angle(&s_servo_configs[selected_finger], temp_min_angle);
        vTaskDelay(pdMS_TO_TICKS(20));

        if (is_encoder_button_pressed()) {
          ESP_LOGI(TAG, "Min angle set to %d°", temp_min_angle);
          state = CAL_STATE_SET_MAX;
          temp_max_angle = s_servo_configs[selected_finger].max_angle;
          encoder_value = temp_max_angle;
        }
        break;

      case CAL_STATE_SET_MAX:
        // Set maximum angle
        temp_max_angle = encoder_value;
        if (temp_max_angle < 0) {
          temp_max_angle = 0;
          encoder_value = 0;
        }
        if (temp_max_angle > 180) {
          temp_max_angle = 180;
          encoder_value = 180;
        }

        // Move servo to current angle for visual feedback
        servo_move_to_angle(&s_servo_configs[selected_finger], temp_max_angle);
        vTaskDelay(pdMS_TO_TICKS(20));

        if (is_encoder_button_pressed()) {
          // Validate min < max
          if (temp_min_angle >= temp_max_angle) {
            ESP_LOGW(TAG,
                     "Invalid range! Min must be less than Max. Try again.");
            state = CAL_STATE_SET_MIN;
            encoder_value = temp_min_angle;
          } else {
            // Save the calibration
            ESP_LOGI(TAG, "Max angle set to %d°", temp_max_angle);
            ESP_LOGI(TAG, "%s calibration complete: Min=%d°, Max=%d°",
                     s_servo_configs[selected_finger].name, temp_min_angle,
                     temp_max_angle);

            // Return to finger selection or exit
            ESP_LOGI(TAG, "Select another finger or wait 3 seconds to exit...");
            state = CAL_STATE_SELECT_FINGER;
            encoder_value = selected_finger;

            // Check if user wants to exit (no action for 3 seconds)
            int timeout_count = 0;
            while (timeout_count < 30) {  // 3 seconds / 100ms
              if (is_encoder_button_pressed()) {
                break;  // Continue calibration
              }
              vTaskDelay(pdMS_TO_TICKS(100));
              timeout_count++;
            }

            if (timeout_count >= 30) {
              state = CAL_STATE_DONE;
            }
          }
        }
        break;

      case CAL_STATE_DONE:
        // Should not reach here
        break;
    }
  }

  ESP_LOGI(TAG, "=== CALIBRATION COMPLETE ===");
  ESP_LOGI(TAG, "Final calibration values:");
  for (int i = 0; i < LIMB_ARR_LEN(s_servo_configs); i++) {
    ESP_LOGI(TAG, "%s: Min=%.2f°, Max=%.2f°", s_servo_configs[i].name,
             s_servo_configs[i].min_angle, s_servo_configs[i].max_angle);
  }
}
