// Stand-ins for the vehicle parts that the inertial sensor front end reaches
// but that are outside this benchmark.

#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Motors/AP_Motors.h>
#include <AP_Notify/AP_Notify.h>

struct AP_Notify::notify_flags_and_values_type AP_Notify::flags;
struct AP_Notify::notify_events_type AP_Notify::events;

void AP_BoardConfig::config_error(const char *reason, ...)
{
    AP_HAL::panic("config error: %s", reason);
}

namespace AP {

// Only asked for the throttle that steers the harmonic notch, which is off.
AP_Motors *motors() { return nullptr; }

}
