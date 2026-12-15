/* Johan Sandred (LIMB-HT25), Oskar Lind, Christian Mokhtar, Majd */
#include "can_driver.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <string.h>

#include "driver/twai.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "portmacro.h"

static const char* TAG = "CAN_DRIVER";
static _Atomic uint32_t s_bus_fault_generation;

void can_note_bus_off(void) {
  atomic_fetch_add(&s_bus_fault_generation, 1);
}

uint32_t can_bus_fault_generation(void) {
  return atomic_load(&s_bus_fault_generation);
}

/* Oskar Lind */
void can_log_twai_status(void) {
  twai_status_info_t status;
  const esp_err_t err = twai_get_status_info(&status);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Could not read TWAI status: %s", esp_err_to_name(err));
    return;
  }
  ESP_LOGW(TAG,
           "TWAI state=%d queued TX=%" PRIu32 " RX=%" PRIu32
           " error counters TX=%" PRIu32 " RX=%" PRIu32
           " failed TX=%" PRIu32 " arb lost=%" PRIu32
           " bus errors=%" PRIu32 " missed RX=%" PRIu32 " overrun RX=%" PRIu32,
           (int)status.state, status.msgs_to_tx, status.msgs_to_rx,
           status.tx_error_counter, status.rx_error_counter,
           status.tx_failed_count, status.arb_lost_count, status.bus_error_count,
           status.rx_missed_count, status.rx_overrun_count);
}

uint16_t create_filter_mask(
    CanMessageTypeFilterMask msg_type_filter_mask,
    CanRecipientNodeFilterMask recipient_node_filter_mask,
    CanGenericFilterMask generic_filter_mask) {
  return msg_type_filter_mask | recipient_node_filter_mask |
         generic_filter_mask;
}

static esp_err_t monitor_alerts(bool recover_bus_off, bool log_transmission) {
  const uint32_t alerts_to_enable =
      (recover_bus_off ? TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED : 0U) |
      (log_transmission ? TWAI_ALERT_TX_SUCCESS : 0U);
  ESP_RETURN_ON_ERROR(
      twai_reconfigure_alerts(alerts_to_enable, NULL), TAG, "Could not enable TWAI alerts");
  if (recover_bus_off) {
    ESP_LOGI(TAG, "CAN driver will now be re-enabled if a Bus Off state occurs");
  }
  bool logged_tx = false;
  TickType_t last_tx_log = 0;
  while (true) {
    uint32_t alerts = 0;
    ESP_RETURN_ON_ERROR(twai_read_alerts(&alerts, portMAX_DELAY), TAG, "Could not read TWAI alerts");
    if (alerts & TWAI_ALERT_BUS_OFF) {
      can_note_bus_off();
      ESP_LOGW(TAG, "ALERT: CAN bus in Bus Off state");
      ESP_ERROR_CHECK_WITHOUT_ABORT(twai_initiate_recovery());
    } else if (alerts & TWAI_ALERT_BUS_RECOVERED) {
      ESP_LOGW(TAG, "ALERT: CAN bus recovered from Bus Off state");
      ESP_ERROR_CHECK_WITHOUT_ABORT(twai_start());
    }
    if (alerts & TWAI_ALERT_TX_SUCCESS) {
      const TickType_t now = xTaskGetTickCount();
      if (!logged_tx || now - last_tx_log >= pdMS_TO_TICKS(1000)) {
        ESP_LOGI(TAG, "TWAI TX success: CAN frame transmitted and ACKed");
        last_tx_log = now;
        logged_tx = true;
      }
    }
  }
}

esp_err_t can_automatically_reenable_on_bus_off(void) {
  return monitor_alerts(true, false);
}

/* Oskar Lind */
esp_err_t can_monitor_transmission(bool recover_bus_off) {
  return monitor_alerts(recover_bus_off, true);
}

esp_err_t can_init(int tx_pin, int rx_pin, int baudrate,
                   const CanMsgFilter* filter) {
  // General configuration
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(tx_pin, rx_pin, TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 5;
  g_config.rx_queue_len = filter == NULL ? 24 : 5;

  // Timing configuration based on baudrate
  twai_timing_config_t t_config;
  if (baudrate == 1000000) {
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_1MBITS();
    t_config = temp;
  } else if (baudrate == 800000) {
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_800KBITS();
    t_config = temp;
  } else if (baudrate == 500000) {
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_500KBITS();
    t_config = temp;
  } else if (baudrate == 250000) {
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_250KBITS();
    t_config = temp;
  } else if (baudrate == 125000) {
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_125KBITS();
    t_config = temp;
  } else if (baudrate == 100000) {
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_100KBITS();
    t_config = temp;
  } else if (baudrate == 50000) {
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_50KBITS();
    t_config = temp;
  } else if (baudrate == 25000) {
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_25KBITS();
    t_config = temp;
  } else {
    // Default to 500kbps
    twai_timing_config_t temp = TWAI_TIMING_CONFIG_500KBITS();
    t_config = temp;
  }

  // Filter configuration (accept all messages by default)
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  enum {
    // The id field in the CAN frame is 11 bits wide and, in the acceptance
    // code/mask, is located in the 11 most significant bits. By taking a
    // value with the 11 least significant bits set and shifting it 21 bits,
    // we get a value with the 11 most significant bits set and nothing else.
    BITS_TO_SHIFT_ID = 21U,
    // All bits set except for the most significant 11 bits.
    ID_BITS_MASK = ~(0x7FFU << BITS_TO_SHIFT_ID),
  };
  if (filter != NULL) {
    f_config.acceptance_code = filter->id << BITS_TO_SHIFT_ID;
    // The ignore_mask determines which ID bits should be set or unset.
    // However, we also want to make sure we ignore any other bits in the
    // frame (the RTR bit and data bits) so we only filter on the ID. To
    // do that, we have to make sure all other bits are set (ID_BITS_MASK).
    // We then also have to shift the provided ignore mask so it covers the
    // 11 most significant bits instead of the 11 least significant bits.
    f_config.acceptance_mask =
        ID_BITS_MASK | (filter->ignore_mask << BITS_TO_SHIFT_ID);
    f_config.single_filter = true;
  }

  // Install and start TWAI driver
  esp_err_t ret = twai_driver_install(&g_config, &t_config, &f_config);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to install TWAI driver");
    return ret;
  }

  ret = twai_start();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to start TWAI driver");
    return ret;
  }

  ESP_LOGI(TAG, "CAN initialized (TX=%d, RX=%d, %d bps)", tx_pin, rx_pin,
           baudrate);
  return ESP_OK;
}

esp_err_t can_send(uint32_t id, const uint8_t* data, uint8_t len,
                   uint32_t ms_to_wait) {
  if (len > CAN_MAX_MESSAGE_SIZE || (len && !data)) {
    return ESP_ERR_INVALID_ARG;
  }
  twai_message_t message = {
      .identifier = id,
      .data_length_code = len,
      .flags = 0,  // Standard frame, data frame
  };

  for (int i = 0; i < len && i < 8; i++) {
    message.data[i] = data[i];
  }

  return twai_transmit(&message, pdMS_TO_TICKS(ms_to_wait));
}

esp_err_t can_send_step_count(uint32_t id, int32_t count, float steps_per_degree) {
  const uint32_t steps = (uint32_t)count;
  uint32_t scale_bits;
  memcpy(&scale_bits, &steps_per_degree, sizeof(scale_bits));
  const uint8_t data[] = {
      (uint8_t)steps, (uint8_t)(steps >> 8), (uint8_t)(steps >> 16), (uint8_t)(steps >> 24),
      (uint8_t)scale_bits, (uint8_t)(scale_bits >> 8),
      (uint8_t)(scale_bits >> 16), (uint8_t)(scale_bits >> 24),
  };
  return can_send(id, data, sizeof(data), 0);
}

esp_err_t can_receive_frame(uint32_t* id, uint8_t* data, uint8_t* len,
                            int timeout_ms, bool* extended) {
  twai_message_t message;
  const TickType_t wait = (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
  esp_err_t ret = twai_receive(&message, wait);

  if (ret == ESP_OK) {
    if (message.rtr || message.data_length_code > CAN_MAX_MESSAGE_SIZE) {
      return ESP_ERR_INVALID_RESPONSE;
    }
    *id = message.identifier;
    *extended = message.extd;
    *len = message.data_length_code;
    memcpy(data, message.data, *len);
  }

  return ret;
}

esp_err_t can_receive(uint32_t* id, uint8_t* data, uint8_t* len, int timeout_ms) {
  bool extended = false;
  const esp_err_t result = can_receive_frame(id, data, len, timeout_ms, &extended);
  return result == ESP_OK && extended ? ESP_ERR_INVALID_RESPONSE : result;
}

void can_deinit(void) {
  twai_stop();
  twai_driver_uninstall();
  ESP_LOGI(TAG, "CAN deinitialized");
}
