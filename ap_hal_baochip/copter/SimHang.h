// The hang tests of build.sh's `-hang` and `-spin` cases, 30 s after the
// start. Both must end in a system reset (port/io_host.h).
//   1  a deliberate deadlock between the main loop and the IO thread. The
//      HAL's monitor thread sees that the main loop makes no progress and
//      resets the system.
//   2  the main loop suspends the scheduler and spins with interrupts on. No
//      thread runs any more, the monitor included, so nobody feeds the
//      watchdog: its first expiry raises the interrupt whose handler resets
//      the system.
#pragma once

#ifndef BAOCHIP_SIM_HANG
#define BAOCHIP_SIM_HANG 0
#endif

namespace Sim {

#if BAOCHIP_SIM_HANG
// From the main thread, once per main loop. Does not return once the time
// of the hang has come.
void hang_main_loop();
#else
inline void hang_main_loop() {}
#endif

}
