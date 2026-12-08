// AP_HAL's free functions: the clock and panic.

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/system.h>

#include <stdarg.h>
#include <stdio.h>

#include "baochip_port.h"

namespace {

// build.sh's `-micro` cases take the millisecond from the count of tick
// periods; the value is the same (port/port_millis.h).
#ifdef PORT_MILLIS_FROM_TICKS
inline uint64_t milliseconds() { return port_millis64(); }
#else
inline uint64_t milliseconds() { return port_micros64() / 1000u; }
#endif

}

namespace AP_HAL {

void init() {}

uint64_t micros64() { return port_micros64(); }
uint64_t millis64() { return milliseconds(); }
uint32_t micros() { return uint32_t(port_micros64()); }
uint32_t millis() { return uint32_t(milliseconds()); }
uint16_t micros16() { return uint16_t(port_micros64()); }
uint16_t millis16() { return uint16_t(milliseconds()); }

void panic(const char *errormsg, ...)
{
    va_list ap;
    va_start(ap, errormsg);
    printf("ERROR panic: ");
    vprintf(errormsg, ap);
    printf("\n");
    va_end(ap);
    port_panic_exit();
}

}
