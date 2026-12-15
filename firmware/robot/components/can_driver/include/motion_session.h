/* Majd */
#pragma once

#include "can_driver.h"
#include "freertos/FreeRTOS.h"

typedef enum {
  MOTION_SHOULDER,
  MOTION_ELBOW,
  MOTION_HAND,
} MotionBoard;

typedef void (*MotionStateChange)(bool enabled);

typedef struct {
  uint32_t challenge;
  uint32_t bus_fault_generation;
  TickType_t last_keepalive;
  TickType_t last_report;
  MotionBoard board;
  MotionStateChange state_change;
  bool enabled;
  bool awaiting_confirmation;
} MotionSession;

void motion_session_init(MotionSession* session, MotionBoard board, MotionStateChange state_change);
esp_err_t motion_session_receive(MotionSession* session, uint32_t* id, uint8_t* data, uint8_t* size);
