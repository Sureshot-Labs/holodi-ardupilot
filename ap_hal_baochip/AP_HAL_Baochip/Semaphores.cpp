#include "Semaphores.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include "baochip_port.h"

using namespace Baochip;

static_assert(sizeof(StaticSemaphore_t) <= SEMAPHORE_STORAGE_WORDS * sizeof(uint32_t),
              "SEMAPHORE_STORAGE_WORDS is too small for a FreeRTOS semaphore");
static_assert(SEMAPHORE_WAITER_LEVELS == configMAX_PRIORITIES,
              "SEMAPHORE_WAITER_LEVELS is not the number of FreeRTOS priority levels");

namespace {

SemaphoreHandle_t handle_of(uint32_t *storage)
{
    return reinterpret_cast<SemaphoreHandle_t>(storage);
}

// A wait of n ticks ends at the n-th tick from now, which is up to one tick
// early; one more keeps a timeout from being shorter than asked for.
TickType_t ticks_for_us(uint64_t us)
{
    if (us == 0) {
        return 0;
    }
    return TickType_t((us + PORT_TICK_US - 1u) / PORT_TICK_US + 1u);
}

// Threads blocked in Semaphore::take() right now, on any lock, by their
// FreeRTOS level.
volatile uint16_t waiters_at_level[SEMAPHORE_WAITER_LEVELS];

}

Semaphore::Semaphore() : _waiters(0), _waiters_at_level{}, _waiter_timed_out(false)
{
    xSemaphoreCreateRecursiveMutexStatic(reinterpret_cast<StaticSemaphore_t *>(_storage));
}

// Before the scheduler runs there is one thread of execution and nothing to
// lock against.
bool Semaphore::take(uint32_t timeout_ms)
{
    if (!port_scheduler_running()) {
        return true;
    }
    if (xSemaphoreTakeRecursive(handle_of(_storage), 0) == pdTRUE) {
        return true;
    }
    // Another thread holds the lock. The counts tell that thread, when it
    // gives the lock back, that it may have this thread's priority.
    const TickType_t ticks = timeout_ms == HAL_SEMAPHORE_BLOCK_FOREVER
                                 ? portMAX_DELAY
                                 : ticks_for_us(timeout_ms * 1000ull);
    const UBaseType_t level = uxTaskPriorityGet(nullptr);
    taskENTER_CRITICAL();
    _waiters = _waiters + 1;
    _waiters_at_level[level] = _waiters_at_level[level] + 1;
    waiters_at_level[level] = waiters_at_level[level] + 1;
    taskEXIT_CRITICAL();
    const bool taken = xSemaphoreTakeRecursive(handle_of(_storage), ticks) == pdTRUE;
    taskENTER_CRITICAL();
    _waiters = _waiters - 1;
    _waiters_at_level[level] = _waiters_at_level[level] - 1;
    waiters_at_level[level] = waiters_at_level[level] - 1;
    if (!taken) {
        _waiter_timed_out = true;
    }
    taskEXIT_CRITICAL();
    return taken;
}

bool Semaphore::take_nonblocking()
{
    if (!port_scheduler_running()) {
        return true;
    }
    return xSemaphoreTakeRecursive(handle_of(_storage), 0) == pdTRUE;
}

bool Semaphore::give()
{
    if (!port_scheduler_running()) {
        return true;
    }
    // Read before the lock is given: a waiter may run and leave at once.
    const bool waited_for = _waiters != 0 || _waiter_timed_out;
    const bool given = xSemaphoreGiveRecursive(handle_of(_storage)) == pdTRUE;
    if (waited_for) {
        end_inherited_priority();
    }
    return given;
}

// FreeRTOS raises the priority of a lock's holder to that of a thread that
// waits for the lock, and lowers it again only when the holder has given back
// every mutex it holds. ArduCopter's main loop holds AP_Scheduler's lock for
// the whole loop: after one moment in which the timer thread waited for
// another of its locks, the main loop would run at the timer thread's level
// until the loop ends, and keep the timer thread (the IMU samples, and with
// them Copter's rate thread) from running for up to a loop's length. On
// ChibiOS the priority falls back when the contended lock is given.
//
// Called after a give() of a lock that was waited for. If the thread no
// longer holds this lock, and no thread above the thread's own priority waits
// for any other lock, nobody needs the thread's inherited priority, and it
// goes back to its own. (If such a thread waits for another lock, that lock
// may be one this thread holds; the priority then stays as FreeRTOS left it.)
void Semaphore::end_inherited_priority()
{
    if (xSemaphoreGetMutexHolder(handle_of(_storage)) == xTaskGetCurrentTaskHandle()) {
        return;
    }
    taskENTER_CRITICAL();
    _waiter_timed_out = false;
    const UBaseType_t own_priority = uxTaskBasePriorityGet(nullptr);
    bool needed = uxTaskPriorityGet(nullptr) == own_priority;
    for (UBaseType_t level = own_priority + 1; level < SEMAPHORE_WAITER_LEVELS; level++) {
        needed = needed || waiters_at_level[level] != _waiters_at_level[level];
    }
    if (!needed) {
        // vTaskPrioritySet() leaves an inherited priority in place. Raised to
        // the top first, the thread has no inherited priority any more, and
        // the second call sets the priority it runs at.
        vTaskPrioritySet(nullptr, configMAX_PRIORITIES - 1);
        vTaskPrioritySet(nullptr, own_priority);
    }
    taskEXIT_CRITICAL();
}

BinarySemaphore::BinarySemaphore(bool initial_state) : AP_HAL::BinarySemaphore(initial_state)
{
    xSemaphoreCreateBinaryStatic(reinterpret_cast<StaticSemaphore_t *>(_storage));
    if (initial_state) {
        xSemaphoreGive(handle_of(_storage));
    }
}

bool BinarySemaphore::wait(uint32_t timeout_us)
{
    return xSemaphoreTake(handle_of(_storage), ticks_for_us(timeout_us)) == pdTRUE;
}

bool BinarySemaphore::wait_blocking()
{
    return xSemaphoreTake(handle_of(_storage), portMAX_DELAY) == pdTRUE;
}

void BinarySemaphore::signal()
{
    if (port_in_interrupt()) {
        signal_ISR();
        return;
    }
    xSemaphoreGive(handle_of(_storage));
}

void BinarySemaphore::signal_ISR()
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(handle_of(_storage), &woken);
    if (woken != pdFALSE) {
        port_request_switch_from_interrupt();
    }
}
