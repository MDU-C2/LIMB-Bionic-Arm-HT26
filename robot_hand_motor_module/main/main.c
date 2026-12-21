#include <math.h>
#include <stdlib.h>

#include "can_driver.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "limb_utils.h"
#include "servo.h"

static const char* const TAG = "Hand motor module";

enum {
  CAN_TX_PIN = GPIO_NUM_6,
  CAN_RX_PIN = GPIO_NUM_10,
  CAN_BAUDRATE = 1000000,
  THUMB_INDEX = 0,
  INDEX_INDEX = 1,
  MIDDLE_INDEX = 2,
  RING_INDEX = 3,
  PINKY_INDEX = 4,
  WRIST_INDEX = 5,
};

static const servo_config_t s_servos[] = {
    [THUMB_INDEX] = {.gpio_pin = GPIO_NUM_0,
                     .ledc_channel = LEDC_CHANNEL_0,
                     .min_angle = 0,
                     .max_angle = 30,
                     .min_pulse_us = 1400,
                     .max_pulse_us = 1900,
                     .max_speed = {40},
                     .direction = SERVO_DIR_REVERSE,
                     .name = "Thumb"},
    [INDEX_INDEX] = {.gpio_pin = GPIO_NUM_1,
                     .ledc_channel = LEDC_CHANNEL_1,
                     .min_angle = 0,
                     .max_angle = 85,
                     .min_pulse_us = 1100,
                     .max_pulse_us = 1900,
                     .max_speed = {40},
                     .direction = SERVO_DIR_REVERSE,
                     .name = "Index"},
    [MIDDLE_INDEX] = {.gpio_pin = GPIO_NUM_2,
                      .ledc_channel = LEDC_CHANNEL_2,
                      .min_angle = 0,
                      .max_angle = 90,
                      .min_pulse_us = 800,
                      .max_pulse_us = 1700,
                      .max_speed = {40},
                      .direction = SERVO_DIR_REVERSE,
                      .name = "Middle"},
    [RING_INDEX] = {.gpio_pin = GPIO_NUM_3,
                    .ledc_channel = LEDC_CHANNEL_3,
                    .min_angle = 0,
                    .max_angle = 50,
                    .min_pulse_us = 1400,
                    .max_pulse_us = 2200,
                    .max_speed = {40},
                    .direction = SERVO_DIR_REVERSE,
                    .name = "Ring"},
    [PINKY_INDEX] = {.gpio_pin = GPIO_NUM_4,
                     .ledc_channel = LEDC_CHANNEL_4,
                     .min_angle = 0,
                     .max_angle = 90,
                     .min_pulse_us = 700,
                     .max_pulse_us = 1600,
                     .max_speed = {120},
                     .direction = SERVO_DIR_REVERSE,
                     .name = "Pinky"},
    [WRIST_INDEX] = {.gpio_pin = GPIO_NUM_5,
                     .ledc_channel = LEDC_CHANNEL_5,
                     .min_angle = 0,
                     .max_angle = 140,
                     .min_pulse_us = 500,
                     .max_pulse_us = 2500,
                     .max_speed = {100},
                     .direction = SERVO_DIR_REVERSE,
                     .name = "Wrist"},
};

typedef struct {
  uint32_t actuation_id;
  uint32_t stop_id;
  size_t servo_index;
} HandAxis;

static const HandAxis s_axes[] = {
    {CAN_ID_ROBOT_LOWER_ARM_ROTATION_ACTUATION,
     CAN_ID_ROBOT_LOWER_ARM_ROTATION_STOP, WRIST_INDEX},
    {CAN_ID_ROBOT_THUMB_ACTUATION, CAN_ID_ROBOT_THUMB_STOP, THUMB_INDEX},
    {CAN_ID_ROBOT_INDEX_ACTUATION, CAN_ID_ROBOT_INDEX_STOP, INDEX_INDEX},
    {CAN_ID_ROBOT_MIDDLE_ACTUATION, CAN_ID_ROBOT_MIDDLE_STOP, MIDDLE_INDEX},
    {CAN_ID_ROBOT_RING_ACTUATION, CAN_ID_ROBOT_RING_STOP, RING_INDEX},
    {CAN_ID_ROBOT_PINKY_ACTUATION, CAN_ID_ROBOT_PINKY_STOP, PINKY_INDEX},
};

static const HandAxis* find_axis(uint32_t id, bool stop) {
  for (size_t i = 0; i < LIMB_ARR_LEN(s_axes); ++i) {
    if ((stop ? s_axes[i].stop_id : s_axes[i].actuation_id) == id) {
      return &s_axes[i];
    }
  }
  return NULL;
}

static void stop_fingers(void) {
  for (size_t i = THUMB_INDEX; i <= PINKY_INDEX; ++i) {
    ESP_ERROR_CHECK_WITHOUT_ABORT(servo_stop_motion(&s_servos[i]));
  }
  ESP_LOGW(TAG, "Finger motion stopped");
}

static void handle_can_message(uint32_t id, uint8_t* data, uint8_t len) {
  if (id == CAN_ID_ROBOT_FINGERS_STOP) {
    stop_fingers();
    return;
  }

  const HandAxis* stop_axis = find_axis(id, true);
  if (stop_axis != NULL) {
    ESP_ERROR_CHECK_WITHOUT_ABORT(
        servo_stop_motion(&s_servos[stop_axis->servo_index]));
    return;
  }

  const HandAxis* axis = find_axis(id, false);
  if (axis == NULL) {
    return;
  }
  if (len != 2 * sizeof(float)) {
    ESP_LOGW(TAG, "Rejected ID 0x%03lX: DLC %u, expected 8",
             (unsigned long)id, (unsigned int)len);
    return;
  }

  const float angle = deserialize_float(data, kFromLittleEndian);
  const AngularVelocity speed = {
      deserialize_float(data + sizeof(float), kFromLittleEndian)};
  const servo_config_t* servo = &s_servos[axis->servo_index];
  if (!isfinite(angle) || !isfinite(speed.dps) || speed.dps <= 0.F ||
      speed.dps > servo->max_speed.dps || angle < servo->min_angle ||
      angle > servo->max_angle) {
    ESP_LOGW(TAG, "Rejected %s command: angle=%.2f speed=%.2f",
             servo->name, (double)angle, (double)speed.dps);
    return;
  }

  const esp_err_t move_err =
      servo_move_to_angle_with_speed(servo, angle, speed);
  if (move_err != ESP_OK) {
    ESP_LOGW(TAG, "Could not move %s: %s", servo->name,
             esp_err_to_name(move_err));
    return;
  }
  ESP_LOGI(TAG, "%s -> %.2f deg at %.2f dps", servo->name, (double)angle,
           (double)speed.dps);
}

static void can_rx_task(void* unused) {
  (void)unused;
  while (true) {
    uint32_t id = 0;
    uint8_t data[CAN_MAX_MESSAGE_SIZE] = {0};
    uint8_t len = 0;
    const esp_err_t err = can_receive(&id, data, &len, 1000);
    if (err == ESP_OK) {
      handle_can_message(id, data, len);
    } else if (err != ESP_ERR_TIMEOUT) {
      ESP_LOGW(TAG, "CAN receive failed: %s", esp_err_to_name(err));
    }
  }
}

#if CONFIG_FORCE_REENABLE_CAN_ON_BUS_OFF
static void can_recovery_task(void* unused) {
  (void)unused;
  ESP_ERROR_CHECK_WITHOUT_ABORT(can_automatically_reenable_on_bus_off());
  vTaskDelete(NULL);
}
#endif

void app_main(void) {
  ESP_LOGW(TAG, "Startup pose is OPEN HAND (logical minimum angles)");
  ESP_ERROR_CHECK(servo_led_init_at_min(s_servos, LIMB_ARR_LEN(s_servos)));

  const CanMsgFilter filter = {
      .id = CAN_RECIPIENT_ROBOT_WRIST,
      .ignore_mask = create_filter_mask(CAN_MESSAGE_TYPE_FILTER_ANY,
                                        CAN_RECIPIENT_FILTER_EXACT,
                                        CAN_GENERIC_FILTER_ANY),
  };
  ESP_ERROR_CHECK(can_init(CAN_TX_PIN, CAN_RX_PIN, CAN_BAUDRATE, &filter));

#if CONFIG_FORCE_REENABLE_CAN_ON_BUS_OFF
  if (xTaskCreate(can_recovery_task, "can_recovery", 4096, NULL, 6, NULL) !=
      pdPASS) {
    abort();
  }
#endif
  if (xTaskCreate(can_rx_task, "can_rx", 4096, NULL, 6, NULL) != pdPASS) {
    abort();
  }
}
