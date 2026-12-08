// ArduPilot's locks on FreeRTOS. The FreeRTOS objects live inside these
// classes, so ArduPilot's static and member semaphores need no heap.
#pragma once

#include <AP_HAL/AP_HAL_Macros.h>
#include <AP_HAL/Semaphores.h>
#include <stdint.h>

#include "AP_HAL_Baochip_Namespace.h"

namespace Baochip {

// Room for a FreeRTOS StaticSemaphore_t; Semaphores.cpp checks the size.
const uint32_t SEMAPHORE_STORAGE_WORDS = 22;
// FreeRTOS priority levels (configMAX_PRIORITIES); Semaphores.cpp checks it.
const uint32_t SEMAPHORE_WAITER_LEVELS = 16;

// Recursive mutex with priority inheritance. The inherited priority ends when
// the lock that was waited for is given back, as on ChibiOS, not when the
// thread has given back every lock it holds, as FreeRTOS does it by itself
// (see Semaphores.cpp).
class Semaphore : public AP_HAL::Semaphore {
public:
    Semaphore();
    bool give() override;
    bool take(uint32_t timeout_ms) override;
    bool take_nonblocking() override;

private:
    void end_inherited_priority();

    uint32_t _storage[SEMAPHORE_STORAGE_WORDS];
    // Threads blocked in take() right now: all, and by their FreeRTOS level.
    volatile uint16_t _waiters;
    volatile uint8_t _waiters_at_level[SEMAPHORE_WAITER_LEVELS];
    // A thread gave up waiting: the holder may be left with its priority.
    volatile bool _waiter_timed_out;
};

class BinarySemaphore : public AP_HAL::BinarySemaphore {
public:
    BinarySemaphore(bool initial_state = false);
    bool wait(uint32_t timeout_us) override;
    bool wait_blocking() override;
    void signal() override;
    // From the tick hook (baochip_port.h): the woken thread runs when the
    // interrupt returns.
    void signal_ISR() override;

private:
    uint32_t _storage[SEMAPHORE_STORAGE_WORDS];
};

}
