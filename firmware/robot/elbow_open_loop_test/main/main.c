/* Majd */
#include <inttypes.h>
#include <math.h>
#include <stdlib.h>

#include "can_driver.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "limb_utils.h"
#include "stepper.h"

static const char* const TAG = "Elbow motor test";

static const float kManualTestMaxAbsAngleDeg = 10.0f;
static const float kManualTestMaxSpeedDps = 1.0f;

enum {
  // Elbow V3.0 CAN transceiver connector J5.
  CAN_TX_PIN = GPIO_NUM_1,
  CAN_RX_PIN = GPIO_NUM_0,
  CAN_BAUDRATE = 1000000,

  // GPIO pin definitions
  // The enable pin is enabled by default.
  STEPPER_ELBOW_ENABLE_PIN = GPIO_NUM_NC,
  STEPPER_ELBOW_DIR_PIN = GPIO_NUM_6,
  STEPPER_ELBOW_STEP_PIN = GPIO_NUM_7,

  // PWM timers and channels
  PWM_ELBOW_CHANNEL = LEDC_CHANNEL_0,
  PWM_ELBOW_TIMER = LEDC_TIMER_0,

  TASK_STACK_DEPTH = 4096,
  TASK_STEPPER_UPDATE_PRIORITY = 6,
  TASK_CAN_RX_PRIORITY = 5,
};

static const stepper_control_config_t s_elbow_stepper_cfg = {
    .step_gpio = STEPPER_ELBOW_STEP_PIN,
    .dir_gpio = STEPPER_ELBOW_DIR_PIN,
    .enable_gpio = STEPPER_ELBOW_ENABLE_PIN,

    // Set these if you want microstepping.
    .microstepping_type = MICROSTEP_HARDWARE,
    .microstepping_mode = MICROSTEP_1_32,
    // We're setting the stepper driver's pins in hardware, so we don't need to
    // use them in the software.
    .microstep_m0_gpio = GPIO_NUM_NC,
    .microstep_m1_gpio = GPIO_NUM_NC,
    .microstep_m2_gpio = GPIO_NUM_NC,

    .direction = STEPPER_DIR_REVERSE,
    .steps_per_rev = 200,
    .gear_ratio = 15.0F,
    .max_speed_decreasing_angle = {40.0F},
    .max_speed_increasing_angle = {40.0F},
    .max_accel = {20.0F},
    .pwm_channel = PWM_ELBOW_CHANNEL,
    .pwm_timer = PWM_ELBOW_TIMER,
    // Synthetic encoder frame used only by the encoder-free manual test.
    // Encoder 110 degrees is joint zero; the allowed test range is +/-10 degrees.
    .encoder = {
        .range_of_motion = {285.0F},
        .min_encoder_angle_as_joint_angle = {-10.0F},
        .min_encoder_angle = {100.0F},
        .max_encoder_angle = {120.0F},
        .joint_angle_to_encoder_angle_ratio = 1.0F,
    },
};

static stepper_control_handle_t s_elbow_stepper_handle;
static EncoderAngle s_open_loop_estimated_encoder_angle = {110.0F};

static void can_rx_task([[maybe_unused]] void* pvParameter) {
  uint8_t msg_rx[CAN_MAX_MESSAGE_SIZE];
  uint8_t rx_len = CAN_MAX_MESSAGE_SIZE;
  uint32_t rx_id = 0;

  while (1) {
    esp_err_t err = can_receive(&rx_id, msg_rx, &rx_len, portMAX_DELAY);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "Error calling can_receive: %s", esp_err_to_name(err));
      continue;
    }

    switch (rx_id) {
      case CAN_ID_ROBOT_ELBOW_UP_DOWN_ACTUATION: {
        enum {
          kExpectedPayloadSize = 2 * sizeof(float),
        };
        if (rx_len != kExpectedPayloadSize) {
          ESP_LOGW(
              TAG,
              "Invalid actuation payload length for elbow: %u (expected %u)",
              rx_len, kExpectedPayloadSize);
          break;
        }

        JointAngle target_angle = {
            deserialize_float(msg_rx, kFromLittleEndian)};
        AngularVelocity target_velocity = {
            deserialize_float(msg_rx + sizeof(float), kFromLittleEndian)};
        if (!isfinite(target_angle.degree) ||
            !isfinite(target_velocity.dps) || target_velocity.dps <= 0.0F ||
            fabsf(target_angle.degree) > kManualTestMaxAbsAngleDeg ||
            target_velocity.dps > kManualTestMaxSpeedDps) {
          ESP_LOGW(TAG, "Rejected unsafe elbow manual-test command");
          break;
        }
        stepper_set_target_angle(s_elbow_stepper_handle, target_angle);
        stepper_set_target_velocity(s_elbow_stepper_handle, target_velocity);
        stepper_set_estop(s_elbow_stepper_handle, false);
        ESP_LOGI(TAG,
                 "Received elbow actuation: angle=%f degrees, velocity=%f dps",
                 target_angle.degree, target_velocity.dps);
        break;
      }
      case CAN_ID_ROBOT_ELBOW_UP_DOWN_STOP: {
        stepper_set_estop(s_elbow_stepper_handle, true);
        ESP_LOGI(TAG, "Received stop command: 0x%" PRIx32, rx_id);
        break;
      }
      default: {
        ESP_LOGW(TAG, "Received unknown CAN message: 0x%" PRIx32, rx_id);
      }
    }
  }
}

static void init_elbow_can(void) {
  const CanMsgFilter can_filter = {
      .id = CAN_RECIPIENT_ROBOT_ELBOW,
      .ignore_mask = create_filter_mask(CAN_MESSAGE_TYPE_FILTER_ANY,
                                        CAN_RECIPIENT_FILTER_EXACT,
                                        CAN_GENERIC_FILTER_ANY),
  };
  const esp_err_t err =
      can_init(CAN_TX_PIN, CAN_RX_PIN, CAN_BAUDRATE, &can_filter);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize CAN driver: %s", esp_err_to_name(err));
    abort();
  }
}

// Encoder-free test loop. The estimate starts at joint zero on every boot and
// follows the velocity sent to the existing STEP/DIR generator.
static void open_loop_stepper_task([[maybe_unused]] void* pvParameter) {
  const uint16_t dt_ms = 10;
  TickType_t last_wake_time = xTaskGetTickCount();
  uint32_t can_errors_count = 0;
  uint32_t status_counter = 0;

  for (;;) {
    xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(dt_ms));
    stepper_update(s_elbow_stepper_handle, dt_ms,
                   s_open_loop_estimated_encoder_angle);

    const AngularVelocity velocity =
        stepper_get_current_velocity(s_elbow_stepper_handle);
    s_open_loop_estimated_encoder_angle.degree +=
        velocity.dps * ((float)dt_ms / 1000.0F);
    s_open_loop_estimated_encoder_angle = clamp_encoder_angle(
        &s_elbow_stepper_cfg.encoder, s_open_loop_estimated_encoder_angle);

    const JointAngle estimated_joint_angle = to_joint_angle(
        &s_elbow_stepper_cfg.encoder, s_open_loop_estimated_encoder_angle);
    const float can_angle = htolef(estimated_joint_angle.degree);
    const esp_err_t err = can_send(CAN_ID_ROBOT_ELBOW_UP_DOWN_POTENTIOMETER,
                                   (const uint8_t*)&can_angle,
                                   sizeof(can_angle), 0);
    if (err != ESP_OK && can_errors_count++ % 100 == 0) {
      ESP_LOGW(TAG, "Error sending estimated elbow angle: %s, count: %" PRIu32,
               esp_err_to_name(err), can_errors_count);
    }

    if (++status_counter >= 100) {
      status_counter = 0;
      ESP_LOGI(TAG, "Manual test estimate: %.2f deg, speed: %.2f deg/s",
               estimated_joint_angle.degree, velocity.dps);
    }
  }
}

void app_main(void) {
  ESP_LOGW(TAG, "ENCODER-FREE MANUAL TEST MODE: boot position is joint 0 deg");
  esp_err_t stepper_error =
      stepper_init(&s_elbow_stepper_cfg,
                   s_open_loop_estimated_encoder_angle,
                   &s_elbow_stepper_handle);
  if (stepper_error != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize elbow test stepper: %s",
             esp_err_to_name(stepper_error));
    abort();
  }
  init_elbow_can();
  if (xTaskCreate(can_rx_task, "can_rx", TASK_STACK_DEPTH, NULL,
                  TASK_CAN_RX_PRIORITY, NULL) != pdPASS ||
      xTaskCreate(open_loop_stepper_task, "open_loop_stepper",
                  TASK_STACK_DEPTH, NULL, TASK_STEPPER_UPDATE_PRIORITY,
                  NULL) != pdPASS) {
    ESP_LOGE(TAG, "Failed to create encoder-free elbow tasks");
    abort();
  }
}
