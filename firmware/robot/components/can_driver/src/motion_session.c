/* Majd */
#include "motion_session.h"

#include "driver/twai.h"
#include "esp_random.h"
#include "freertos/task.h"

enum {
  CHALLENGE_MASK = 0xFFFFFF,
  CONTROL_ENABLE = 1,
  CONTROL_KEEPALIVE = 2,
  CONTROL_DISABLE = 3,
};

static const uint16_t kControlIds[] = {0x23E, 0x25E, 0x27E};
static const uint16_t kReportIds[] = {0x4AA, 0x4AB, 0x4AC};
// The low five bits of an extended actuation ID select the legacy payload.
static const uint16_t kActuationIds[] = {
    0x220, 0x221, 0x222, 0x240, 0x260, 0x261, 0x262, 0x263, 0x264, 0x265, 0x270,
};
static const MotionBoard kActuationBoards[] = {
    MOTION_SHOULDER, MOTION_SHOULDER, MOTION_SHOULDER, MOTION_ELBOW,
    MOTION_HAND, MOTION_HAND, MOTION_HAND, MOTION_HAND, MOTION_HAND, MOTION_HAND, MOTION_HAND,
};

static uint32_t new_challenge(uint32_t previous) {
  uint32_t challenge;
  do {
    challenge = esp_random() & CHALLENGE_MASK;
  } while (challenge == 0 || challenge == previous);
  return challenge;
}

static void report(MotionSession* session, TickType_t now) {
  const uint32_t challenge = session->challenge;
  const uint8_t data[] = {
      2, session->awaiting_confirmation ? 2 : session->enabled, (uint8_t)challenge, (uint8_t)(challenge >> 8), (uint8_t)(challenge >> 16),
  };
  (void)can_send(kReportIds[session->board], data, sizeof(data), 0);
  session->last_report = now;
}

static void disarm(MotionSession* session, TickType_t now) {
  session->enabled = false;
  session->awaiting_confirmation = false;
  session->challenge = new_challenge(session->challenge);
  session->state_change(false);
  report(session, now);
}

void motion_session_init(MotionSession* session, MotionBoard board, MotionStateChange state_change) {
  *session = (MotionSession){
      .challenge = new_challenge(0),
      .bus_fault_generation = can_bus_fault_generation(),
      .board = board,
      .state_change = state_change,
  };
  report(session, xTaskGetTickCount());
}

esp_err_t motion_session_receive(MotionSession* session, uint32_t* id, uint8_t* data, uint8_t* size) {
  bool extended = false;
  const esp_err_t received = can_receive_frame(id, data, size, 50, &extended);
  const TickType_t now = xTaskGetTickCount();
  const uint32_t fault_generation = can_bus_fault_generation();
  twai_status_info_t status;
  const bool running = twai_get_status_info(&status) == ESP_OK && status.state == TWAI_STATE_RUNNING;
  const bool fault_changed = fault_generation != session->bus_fault_generation;
  session->bus_fault_generation = fault_generation;
  if ((session->enabled || session->awaiting_confirmation) && (!running || fault_changed ||
      now - session->last_keepalive >= pdMS_TO_TICKS(session->enabled ? 1000 : 650))) {
    disarm(session, now);
  }
  if (now - session->last_report >= pdMS_TO_TICKS(200)) {
    report(session, now);
  }
  if (!running) {
    vTaskDelay(pdMS_TO_TICKS(10));
    return ESP_ERR_INVALID_STATE;
  }
  if (received != ESP_OK) {
    return received;
  }
  if (extended) {
    const unsigned index = *id & 31U;
    if (!session->enabled || (*id >> 5) != session->challenge ||
        index >= sizeof(kActuationBoards) / sizeof(kActuationBoards[0]) ||
        kActuationBoards[index] != session->board) {
      return ESP_ERR_NOT_FOUND;
    }
    *id = kActuationIds[index];
    return ESP_OK;
  }
  if (*id == kControlIds[session->board] && *size == 4) {
    const uint32_t challenge = (uint32_t)data[1] | ((uint32_t)data[2] << 8) | ((uint32_t)data[3] << 16);
    if (challenge == session->challenge && running && !fault_changed) {
      if (data[0] == CONTROL_ENABLE && !session->enabled && !session->awaiting_confirmation) {
        // A delayed enable request alone must never start the hand's PWM.
        session->challenge = new_challenge(session->challenge);
        session->awaiting_confirmation = true;
        session->last_keepalive = now;
        report(session, now);
      } else if (data[0] == CONTROL_KEEPALIVE && session->awaiting_confirmation) {
        session->awaiting_confirmation = false;
        session->enabled = true;
        session->last_keepalive = now;
        session->state_change(true);
        report(session, xTaskGetTickCount());
      } else if (data[0] == CONTROL_KEEPALIVE && session->enabled) {
        session->last_keepalive = now;
      } else if (data[0] == CONTROL_DISABLE && (session->enabled || session->awaiting_confirmation)) {
        disarm(session, now);
      }
    }
    return ESP_ERR_NOT_FOUND;
  }
  // Standard STOP messages remain available regardless of session state.
  const uint16_t stop_first[] = {0x120, 0x140, 0x160};
  const uint16_t stop_last[] = {0x122, 0x140, 0x166};
  if (*id >= stop_first[session->board] && *id <= stop_last[session->board] &&
      (*size == 0 || (session->board != MOTION_HAND && *size == 4))) {
    return ESP_OK;
  }
  return ESP_ERR_NOT_FOUND;
}
