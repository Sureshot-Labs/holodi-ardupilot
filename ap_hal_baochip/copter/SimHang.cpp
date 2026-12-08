#include "SimHang.h"

#if BAOCHIP_SIM_HANG

#include <AP_HAL/AP_HAL.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"

extern const AP_HAL::HAL &hal;

namespace {

const uint32_t HANG_MS = 30000;
// Long enough for the other thread to take its first lock.
const uint16_t HOLD_US = 50000;

#if BAOCHIP_SIM_HANG == 2
// What the spin writes, as a hung loop in real code would write RAM.
volatile uint32_t spin_count;

void spin()
{
    // The host must see when the hang began: nothing flushes after it.
    port_console_flush();
    vTaskSuspendAll();
    for (;;) {
        spin_count = spin_count + 1;
    }
}
#else
HAL_Semaphore lock_one;
HAL_Semaphore lock_two;

// The IO thread's half: the two locks in the opposite order.
class IoSide {
public:
    void step()
    {
        if (AP_HAL::millis() < HANG_MS) {
            return;
        }
        lock_two.take_blocking();
        hal.scheduler->delay_microseconds(HOLD_US);
        lock_one.take_blocking();
        AP_HAL::panic("the IO thread got both locks");
    }
};

IoSide io_side;
bool io_registered;

void deadlock()
{
    lock_one.take_blocking();
    hal.scheduler->delay_microseconds(HOLD_US);
    lock_two.take_blocking();
    AP_HAL::panic("the main thread got both locks");
}
#endif

}

void Sim::hang_main_loop()
{
#if BAOCHIP_SIM_HANG != 2
    if (!io_registered) {
        io_registered = true;
        hal.scheduler->register_io_process(FUNCTOR_BIND(&io_side, &IoSide::step, void));
    }
#endif
    const uint32_t now = AP_HAL::millis();
    if (now < HANG_MS) {
        return;
    }
    // The line must be in the port's console buffer, not in the C library's,
    // when the console is sent for the last time.
#if BAOCHIP_SIM_HANG == 2
    printf("COPTER hang kind=spin_scheduler_suspended ms=%lu\n", (unsigned long)now);
    fflush(stdout);
    spin();
#else
    printf("COPTER hang kind=deadlock_main_io ms=%lu\n", (unsigned long)now);
    fflush(stdout);
    deadlock();
#endif
}

#endif
