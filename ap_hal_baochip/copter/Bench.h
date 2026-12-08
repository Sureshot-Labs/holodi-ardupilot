// The whole-vehicle test's own thread: it advances the simulated world,
// plays the ground station, and collects and prints the measurements. All of
// its work happens with the vehicle's clock stopped (port_world_pause), so it
// costs the vehicle no time.
#pragma once

#include <stdint.h>

namespace Bench {

// Starts the thread on the first call; the simulated sensors call it from
// their probe functions, so the world runs from the moment a sensor exists.
void start();

// From the main thread, once per main loop (the simulated IMU's update()).
void note_main_loop();

// From the logger's IO thread, once per data flash page written.
void note_log_page();

// From the simulated ground station, with the clock stopped: it has just put
// an ATTITUDE or a GLOBAL_POSITION_INT message into Sim::telemetry, in frame
// `frame`. Every message of a phase counts for the phase's error statistic.
void note_attitude(uint32_t frame);
void note_position(uint32_t frame);

}
