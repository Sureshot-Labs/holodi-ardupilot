// EKF3 fed by the simulated flight (ekf.cpp). That file is built as an
// ArduPilot Replay build, like the EKF libraries; the rest of the vehicle is
// an ArduCopter build, so only plain functions cross between the two.
#pragma once

#include <stdint.h>

// Hands the sensor data of frame `frame` to EKF3's data layer. False after
// the last frame of the flight.
bool ekf_feed(uint32_t frame);
// One 400 Hz step: initialises the filter until that succeeds, then updates it.
void ekf_step(uint32_t frame);
bool ekf_initialised();
// Prints a STATE line: filter status and error against the true trajectory.
void ekf_report_state(uint32_t frame);
