/* Oskar Lind, Christian Mokhtar, Majd */
#pragma once

#include "stepper.h"

enum { ELBOW_OPEN_LOOP_UPDATE_MS = 10 };

// Configure STEP and DIR and assign an angle to the physical power-on pose.
esp_err_t elbow_open_loop_init(const stepper_control_config_t* config,
                              JointAngle starting_angle, JointAngle min_angle,
                              JointAngle max_angle);

// The CAN task sends targets and requests a stop.
void elbow_open_loop_set_target(JointAngle angle, AngularVelocity speed);
void elbow_open_loop_request_stop(uint32_t token);

// The motor task sends one burst and returns the estimate once it completes.
bool elbow_open_loop_update(JointAngle* estimated_angle, uint32_t* stop_token);
