/* Jonas Gerne, Christian Mokhtar, Majd */
#include <inttypes.h>
#include <math.h>

#include "can_driver.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "imu.h"
#include "limb_utils.h"
#include "portmacro.h"
#include "servo.h"
#include "motion_session.h"

static const char* TAG = "Hand motor module";
// Configuration for the GPIO pins and other constants
enum {
  CAN_TX_PIN = GPIO_NUM_6,
  CAN_RX_PIN = GPIO_NUM_10,
  CAN_BAUDRATE = 1000000,

  IMU_SDA_GPIO = GPIO_NUM_9,
  IMU_SCL_GPIO = GPIO_NUM_7,

  THUMB_CONFIG_INDEX = 0,
  INDEX_CONFIG_INDEX = 1,
  MIDDLE_CONFIG_INDEX = 2,
  RING_CONFIG_INDEX = 3,
  PINKY_CONFIG_INDEX = 4,
  WRIST_CONFIG_INDEX = 5,

  THUMB_SERVO_GPIO = GPIO_NUM_0,
  INDEX_SERVO_GPIO = GPIO_NUM_1,
  MID_SERVO_GPIO = GPIO_NUM_2,
  RING_SERVO_GPIO = GPIO_NUM_3,
  PINKY_SERVO_GPIO = GPIO_NUM_4,
  TWIST_SERVO_GPIO = GPIO_NUM_5,
};

// Servo configurations - customize each servo individually
static const servo_config_t s_servo_configs[] = {
    // Thumb servo
    [THUMB_CONFIG_INDEX] = {.gpio_pin = THUMB_SERVO_GPIO,
                            .ledc_channel = LEDC_CHANNEL_0,
                            .max_angle = 30,
                            .min_angle = 0,
                            .min_pulse_us = 1400,
                            .max_pulse_us = 1900,
                            .max_speed = {40},
                            .direction = SERVO_DIR_REVERSE,
                            .name = "Thumb"},
    // Index finger
    [INDEX_CONFIG_INDEX] = {.gpio_pin = INDEX_SERVO_GPIO,
                            .ledc_channel = LEDC_CHANNEL_1,
                            .max_angle = 85,
                            .min_angle = 0,
                            .min_pulse_us = 1100,
                            .max_pulse_us = 1900,
                            .max_speed = {40},
                            .direction = SERVO_DIR_REVERSE,
                            .name = "Index"},
    // Middle finger
    [MIDDLE_CONFIG_INDEX] = {.gpio_pin = MID_SERVO_GPIO,
                             .ledc_channel = LEDC_CHANNEL_2,
                             .max_angle = 90,
                             .min_angle = 0,
                             .min_pulse_us = 800,
                             .max_pulse_us = 1700,
                             .max_speed = {40},
                             .direction = SERVO_DIR_REVERSE,
                             .name = "Middle"},
    // Ring finger
    [RING_CONFIG_INDEX] = {.gpio_pin = RING_SERVO_GPIO,
                           .ledc_channel = LEDC_CHANNEL_3,
                           .max_angle = 50,
                           .min_angle = 0,
                           .min_pulse_us = 1400,
                           .max_pulse_us = 2200,
                           .max_speed = {40},
                           .direction = SERVO_DIR_REVERSE,
                           .name = "Ring"},
    // Pinky finger
    [PINKY_CONFIG_INDEX] = {.gpio_pin = PINKY_SERVO_GPIO,
                            .ledc_channel = LEDC_CHANNEL_4,
                            .max_angle = 90,
                            .min_angle = 0,
                            .min_pulse_us = 700,
                            .max_pulse_us = 1600,
                            .max_speed = {120},
                            .direction = SERVO_DIR_REVERSE,
                            .name = "Pinky"},
    [WRIST_CONFIG_INDEX] = {.gpio_pin = TWIST_SERVO_GPIO,
                            .ledc_channel = LEDC_CHANNEL_5,
                            .min_angle = 0,
                            .max_angle = 140,
                            .min_pulse_us = 500,
                            .max_pulse_us = 2500,
                            .max_speed = {100},
                            .direction = SERVO_DIR_REVERSE,
                            .name = "Wrist"},
};

// Task to re-enable CAN bus if it goes into bus-off state
[[maybe_unused]]
static void reenable_can_task([[maybe_unused]] void* pvParameter) {
  ESP_LOGI(TAG, "Starting CAN monitoring task");
    esp_err_t err = can_automatically_reenable_on_bus_off();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CAN monitoring failed: %s", esp_err_to_name(err));
    }
    ESP_LOGE(TAG, "CAN monitoring task stopped unexpectedly");
    vTaskDelete(NULL);
}

// Task to read IMU data and send it over CAN bus
[[maybe_unused]]
static void imu_task([[maybe_unused]] void* pvParameter) {
  uint32_t can_error_count = 0;
  esp_err_t err = ESP_OK;
  uint32_t can_error_count_since_last_log = 0;

  const uint16_t period_ms = 10;
  TickType_t current_tick = xTaskGetTickCount();
  while (true) {
    xTaskDelayUntil(&current_tick, pdMS_TO_TICKS(period_ms));
    ImuRawData raw_data = {0};
    err = imu_read_data(&raw_data);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "Error reading IMU data: %s", esp_err_to_name(err));
      continue;
    }

    ImuData data = imu_to_mg_and_mdps(raw_data);

    ESP_LOGI(
        TAG,
        "Read IMU accel [%.2f, %.2f, %.2f] mG, gyro [%.2f, %.2f, %.2f] mdps",
        data.accel.x, data.accel.y, data.accel.z, data.gyro.pitch,
        data.gyro.roll, data.gyro.yaw);

    // We first copy the floats we want to send to a buffer so we can reverse
    // the bytes if necessary to guarantee that we send them in little-endian
    // byte order.
    float can_buf[1] = {0};

    can_buf[0] = htolef(data.gyro.pitch); 
    err = can_send(CAN_ID_ROBOT_LOWER_ARM_IMU_GYRO_PITCH,
                   (const uint8_t*)can_buf, sizeof(can_buf), 0);
    if (err != ESP_OK) {
      ++can_error_count_since_last_log;
    }

    can_buf[0] = htolef(data.gyro.roll);
    err = can_send(CAN_ID_ROBOT_LOWER_ARM_IMU_GYRO_ROLL,
                   (const uint8_t*)can_buf, sizeof(can_buf), 0);
    if (err != ESP_OK) {
      ++can_error_count_since_last_log;
    }

    can_buf[0] = htolef(data.gyro.yaw);
    err = can_send(CAN_ID_ROBOT_LOWER_ARM_IMU_GYRO_YAW, (const uint8_t*)can_buf,
                   sizeof(can_buf), 0);
    if (err != ESP_OK) {
      ++can_error_count_since_last_log;
    }

    can_buf[0] = htolef(data.accel.x);
    err = can_send(CAN_ID_ROBOT_LOWER_ARM_IMU_ACCEL_X, (const uint8_t*)can_buf,
                   sizeof(can_buf), 0);
    if (err != ESP_OK) {
      ++can_error_count_since_last_log;
    }

    can_buf[0] = htolef(data.accel.y);
    err = can_send(CAN_ID_ROBOT_LOWER_ARM_IMU_ACCEL_Y, (const uint8_t*)can_buf,
                   sizeof(can_buf), 0);
    if (err != ESP_OK) {
      ++can_error_count_since_last_log;
    }

    can_buf[0] = htolef(data.accel.z);
    err = can_send(CAN_ID_ROBOT_LOWER_ARM_IMU_ACCEL_Z, (const uint8_t*)can_buf,
                   sizeof(can_buf), 0);
    if (err != ESP_OK) {
      ++can_error_count_since_last_log;
    }

    enum {
      kMinCanErrorCountPerLogging = 100,
    };
    if (can_error_count_since_last_log > kMinCanErrorCountPerLogging) {
      can_error_count += can_error_count_since_last_log;
      can_error_count_since_last_log = 0;
      ESP_LOGW(TAG, "CAN errors: %" PRIu32 ", last_error: %s", can_error_count,
               esp_err_to_name(err));
    }
  }
}

static const struct {
  uint32_t move_id;
  uint32_t stop_id;
} s_hand_commands[] = {
    [THUMB_CONFIG_INDEX] = {CAN_ID_ROBOT_THUMB_ACTUATION, CAN_ID_ROBOT_THUMB_STOP},
    [INDEX_CONFIG_INDEX] = {CAN_ID_ROBOT_INDEX_ACTUATION, CAN_ID_ROBOT_INDEX_STOP},
    [MIDDLE_CONFIG_INDEX] = {CAN_ID_ROBOT_MIDDLE_ACTUATION, CAN_ID_ROBOT_MIDDLE_STOP},
    [RING_CONFIG_INDEX] = {CAN_ID_ROBOT_RING_ACTUATION, CAN_ID_ROBOT_RING_STOP},
    [PINKY_CONFIG_INDEX] = {CAN_ID_ROBOT_PINKY_ACTUATION, CAN_ID_ROBOT_PINKY_STOP},
    [WRIST_CONFIG_INDEX] = {CAN_ID_ROBOT_LOWER_ARM_ROTATION_ACTUATION,
                            CAN_ID_ROBOT_LOWER_ARM_ROTATION_STOP},
};

static void publish_servo_pwm(size_t index) {
  const servo_config_t* servo = &s_servo_configs[index];
  const uint16_t pulse = servo_read_pulse_us(servo);
  const uint8_t data[] = {
      s_hand_commands[index].move_id - CAN_ID_ROBOT_LOWER_ARM_ROTATION_ACTUATION,
      (uint8_t)pulse, pulse >> 8,
      (uint8_t)servo->min_pulse_us, servo->min_pulse_us >> 8,
      (uint8_t)servo->max_pulse_us, servo->max_pulse_us >> 8,
  };
  // Skip telemetry when the TX queue is busy. The next sweep supplies fresh PWM.
  const esp_err_t err = can_send(CAN_ID_ROBOT_SERVO_PWM_STATE, data, sizeof(data), 0);
  static TickType_t last_warning = 0;
  const TickType_t now = xTaskGetTickCount();
  if (err != ESP_OK && (last_warning == 0 || now - last_warning >= pdMS_TO_TICKS(3000))) {
    last_warning = now;
    ESP_LOGW(TAG, "Could not queue PWM report 0x4A4 (%s)", esp_err_to_name(err));
  }
}

static void handle_servo_command(uint32_t id, const uint8_t* data, uint8_t size) {
  if (id == CAN_ID_ROBOT_SERVO_PWM_JOG) {
    if (size != 3 || data[0] >= LIMB_ARR_LEN(s_hand_commands) || data[1] > 1 || data[2] > 1) {
      ESP_LOGW(TAG, "Invalid servo PWM jog");
      return;
    }
    const uint32_t move_id = CAN_ID_ROBOT_LOWER_ARM_ROTATION_ACTUATION + data[0];
    for (size_t index = 0; index < LIMB_ARR_LEN(s_hand_commands); ++index) {
      if (s_hand_commands[index].move_id == move_id) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(servo_jog_pulse(&s_servo_configs[index], data[1], data[2]));
        publish_servo_pwm(index);
        return;
      }
    }
    return;
  }
  if (id == CAN_ID_ROBOT_FINGERS_STOP) {
    for (size_t index = THUMB_CONFIG_INDEX; index <= PINKY_CONFIG_INDEX; ++index) {
      ESP_ERROR_CHECK_WITHOUT_ABORT(servo_stop_motion(&s_servo_configs[index]));
    }
    ESP_LOGI(TAG, "Received CAN 0x%03" PRIX32 ": finger STOP handled", id);
    return;
  }
  for (size_t index = 0; index < LIMB_ARR_LEN(s_hand_commands); ++index) {
    const servo_config_t* servo = &s_servo_configs[index];
    if (id == s_hand_commands[index].stop_id) {
      ESP_ERROR_CHECK_WITHOUT_ABORT(servo_stop_motion(servo));
      ESP_LOGI(TAG, "Received CAN 0x%03" PRIX32 ": %s STOP handled", id, servo->name);
      return;
    }
    if (id != s_hand_commands[index].move_id) {
      continue;
    }
    if (size != 2 * sizeof(float)) {
      ESP_LOGW(TAG, "Invalid %s actuation payload length: %u", servo->name, size);
      return;
    }
    const float angle = deserialize_float(data, kFromLittleEndian);
    const AngularVelocity velocity = {deserialize_float(data + sizeof(float), kFromLittleEndian)};
    if (!isfinite(angle) || angle < servo->min_angle || angle > servo->max_angle ||
        !isfinite(velocity.dps) || velocity.dps <= 0.F || velocity.dps > servo->max_speed.dps) {
      ESP_LOGW(TAG, "Invalid %s angle or speed", servo->name);
      return;
    }
    ESP_LOGI(TAG, "Received CAN 0x%03" PRIX32 ": %s target %.2f deg at %.2f deg/s",
             id, servo->name, angle, velocity.dps);
    const esp_err_t result = servo_move_to_angle_with_speed(servo, angle, velocity);
    if (result != ESP_OK) {
      ESP_LOGW(TAG, "%s PWM command rejected: %s", servo->name, esp_err_to_name(result));
    } else {
      publish_servo_pwm(index);
    }
    return;
  }
}

static bool s_hand_output_started;

static void hand_motion_state(bool enabled) {
  if (enabled && !s_hand_output_started) {
    for (size_t index = 0; index < LIMB_ARR_LEN(s_servo_configs); ++index) {
      const servo_config_t* servo = &s_servo_configs[index];
#if CONFIG_AURORA_HAND_DEMO_HOME
      servo_move_to_angle(servo, servo->min_angle);
#else
      servo_move_to_angle(servo, (servo->min_angle + servo->max_angle) / 2.0f);
#endif
      vTaskDelay(pdMS_TO_TICKS(50));
    }
    s_hand_output_started = true;
  } else if (!enabled && s_hand_output_started) {
    for (size_t index = 0; index < LIMB_ARR_LEN(s_servo_configs); ++index) {
      // Halt the active ramp and hold the last output rather than releasing a load.
      ESP_ERROR_CHECK_WITHOUT_ABORT(servo_stop_motion(&s_servo_configs[index]));
    }
  }
}

// Task to receive CAN messages and actuate servos accordingly
static void can_rx_task([[maybe_unused]] void* pvParameter) {
  ESP_LOGI(TAG, "Hand CAN ready: wrist/fingers 0x260–0x265, commanded PWM reports 0x4A4");
  size_t next_servo = 0;
  TickType_t last_report = xTaskGetTickCount();
  MotionSession session;
  motion_session_init(&session, MOTION_HAND, hand_motion_state);

  while (true) {
    uint32_t rx_id = 0;
    uint8_t rx_data[CAN_MAX_MESSAGE_SIZE] = {0};
    uint8_t rx_len = 0;

    const esp_err_t err = motion_session_receive(&session, &rx_id, rx_data, &rx_len);
    if (err == ESP_OK && s_hand_output_started) {
      handle_servo_command(rx_id, rx_data, rx_len);
    } else if (err != ESP_OK && err != ESP_ERR_TIMEOUT && err != ESP_ERR_NOT_FOUND) {
      ESP_LOGW(TAG, "Error receiving CAN message: %s", esp_err_to_name(err));
      vTaskDelay(pdMS_TO_TICKS(50));
    }
    const TickType_t now = xTaskGetTickCount();
    if (s_hand_output_started && now - last_report >= pdMS_TO_TICKS(80)) {
      publish_servo_pwm(next_servo);
      next_servo = (next_servo + 1) % LIMB_ARR_LEN(s_hand_commands);
      last_report = now;
    }
  }
}

void app_main() {
  ESP_LOGI(TAG, "Starting servo control application");
  // vTaskDelay(pdMS_TO_TICKS(2000));

  // Initialize all servos
  ESP_LOGI(TAG, "Initializing servos...");
  ESP_ERROR_CHECK(servo_led_init_idle(s_servo_configs, LIMB_ARR_LEN(s_servo_configs)));
  // vTaskDelay(pdMS_TO_TICKS(1000));

  // Initialize rotary encoder
  // ESP_LOGI(TAG, "Initializing rotary encoder...");
  // rotary_encoder_init();
  // vTaskDelay(pdMS_TO_TICKS(1000));

  // Start calibration mode
  // Uncomment the line below to enter calibration mode
  // start_calibration_mode();

  // init CAN CX---------------
  {
    esp_err_t err = can_init(CAN_TX_PIN, CAN_RX_PIN, CAN_BAUDRATE, NULL);
    if (err) {
      ESP_LOGE(TAG, "Couldn't start can driver: %s", esp_err_to_name(err));
      abort();
    }
  }
  // TEST: Send a CAN frame from ESP32-C3 to AGX Orin
  /*{
    const uint8_t test_data[] = {0x11, 0x22, 0x33, 0x44};

    // Allow the CAN bus and receiving node to become ready
    vTaskDelay(pdMS_TO_TICKS(1000));

    esp_err_t err = can_send(0x123, test_data, sizeof(test_data), 1000);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "CAN test frame queued: ID=0x123, DLC=4");
    } else {
        ESP_LOGE(TAG, "CAN test failed: %s", esp_err_to_name(err));
    }
  }*/
  {
    BaseType_t err = xTaskCreate(reenable_can_task, "reenable_can_task",
                                 1024 * 2 * 2, NULL, 6, NULL);
    if (err != pdPASS) {
      ESP_LOGE(TAG, "Failed to create reenable_can_task, err code: %ld", (long)err);
      abort();
    }
  }

  {
    BaseType_t err =
        xTaskCreate(can_rx_task, "can_rx_task", 1024 * 2 * 2, NULL, 6, NULL);
    if (err != pdPASS) {
      ESP_LOGE(TAG, "Failed to create can_rx_task, err code: %ld", (long)err);
      abort();
    }
  }

#if CONFIG_IMU_ENABLED
  ImuConfig imu_config = IMU_CONFIG_DEFAULT();
  imu_config.sda_pin = IMU_SDA_GPIO;
  imu_config.scl_pin = IMU_SCL_GPIO;
  const esp_err_t imu_error = imu_init(&imu_config);
  if (imu_error != ESP_OK) {
    ESP_LOGW(TAG, "Hand IMU unavailable (%s). CAN servo control is ready.",
             esp_err_to_name(imu_error));
  } else if (!imu_is_present()) {
    ESP_LOGW(TAG, "Hand IMU not detected. CAN servo control is ready.");
    imu_deinit();
  } else if (xTaskCreate(imu_task, "imu_task", 1024 * 2 * 2, NULL, 5, NULL) != pdPASS) {
    ESP_LOGE(TAG, "Could not start hand IMU telemetry. CAN servo control is ready.");
    imu_deinit();
  }
#else
  ESP_LOGI(TAG, "Hand IMU disabled. CAN servo control is ready.");
#endif
}
