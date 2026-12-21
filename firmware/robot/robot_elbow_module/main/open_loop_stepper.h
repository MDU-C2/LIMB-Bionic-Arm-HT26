/* Oskar Lind, Majd */
#pragma once

#include "stepper.h"

enum { ELBOW_OPEN_LOOP_UPDATE_MS = 10 };

// Configure STEP and DIR and assign an angle to the physical power-on pose.
esp_err_t elbow_open_loop_init(const stepper_control_config_t* config,
                              JointAngle starting_angle);

// A clean STOP cancels the target. A new target can start once STOP has been processed.
esp_err_t elbow_open_loop_set_target(JointAngle angle, AngularVelocity speed);
void elbow_open_loop_request_stop(void);

typedef enum {
  ELBOW_STATE_READY = 0,
  ELBOW_STATE_STOP_LATCHED = 1,
  ELBOW_STATE_ESTIMATE_LOST = 2,
  ELBOW_STATE_STOPPED = 3,
} ElbowOpenLoopState;

// Read from the same task as elbow_open_loop_update.
ElbowOpenLoopState elbow_open_loop_state(void);
int32_t elbow_open_loop_steps(void);
float elbow_open_loop_scale(void);

// The motor task sends one burst and returns the estimate once it completes.
bool elbow_open_loop_update(JointAngle* estimated_angle);
