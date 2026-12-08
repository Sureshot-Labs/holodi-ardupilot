#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/*
 * FreeRTOS for AP_HAL_Baochip. The chip has no mtime/mtimecmp, so the port's
 * own tick timer is off: TIMER0 interrupts 10,000 times per second and its
 * handler (baochip_port.c) advances the kernel tick. One tick is 100 us, which
 * is what lets AP_HAL::Scheduler::delay_microseconds() sleep instead of spin.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
void port_assert_failed(const char *file, int line);
uint64_t port_ticks64(void);
#ifdef __cplusplus
}
#endif

#define configMTIME_BASE_ADDRESS 0
#define configMTIMECMP_BASE_ADDRESS 0
#define configCPU_CLOCK_HZ 350000000u
#define configTICK_RATE_HZ 10000u
#define configISR_STACK_SIZE_WORDS 1024

#define configUSE_PREEMPTION 1
/* As ChibiOS under ArduPilot: equal priorities do not take turns. */
#define configUSE_TIME_SLICING 0
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configUSE_TICKLESS_IDLE 0
/* 0 idle, 1..14 threads (Scheduler.cpp maps ArduPilot's priorities), 15 unused. */
#define configMAX_PRIORITIES 16
#define configMINIMAL_STACK_SIZE 512
#define configMAX_TASK_NAME_LEN 12
#define configTICK_TYPE_WIDTH_IN_BITS TICK_TYPE_WIDTH_32_BITS
#define configIDLE_SHOULD_YIELD 1
#define configUSE_TASK_NOTIFICATIONS 1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 1
#define configUSE_MUTEXES 1
#define configUSE_RECURSIVE_MUTEXES 1
#define configUSE_COUNTING_SEMAPHORES 0
#define configQUEUE_REGISTRY_SIZE 0
#define configUSE_QUEUE_SETS 0
#define configUSE_NEWLIB_REENTRANT 0
#define configENABLE_BACKWARD_COMPATIBILITY 0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0

/* Semaphores are static members of ArduPilot objects; threads come from the
 * C library's heap (heap_3.c), which thread_create() needs. */
#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 1
#define configKERNEL_PROVIDED_STATIC_MEMORY 1

#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0
#define configUSE_MALLOC_FAILED_HOOK 0
#define configCHECK_FOR_STACK_OVERFLOW 2
#define configUSE_CO_ROUTINES 0
#define configUSE_TIMERS 0

/* Processor time per thread, in TIMER0 ticks. */
#define configGENERATE_RUN_TIME_STATS 1
#define configUSE_TRACE_FACILITY 1
#define configRUN_TIME_COUNTER_TYPE uint64_t
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()
#define portGET_RUN_TIME_COUNTER_VALUE() port_ticks64()

#define configASSERT(condition)                    \
    do {                                           \
        if (!(condition)) {                        \
            port_assert_failed(__FILE__, __LINE__); \
        }                                          \
    } while (0)

#define INCLUDE_vTaskPrioritySet 1
#define INCLUDE_uxTaskPriorityGet 1
#define INCLUDE_vTaskDelete 1
#define INCLUDE_vTaskSuspend 1
#define INCLUDE_xTaskDelayUntil 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_xTaskGetCurrentTaskHandle 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xTaskGetIdleTaskHandle 1
/* Baochip::Semaphore asks whether the giving thread still holds the lock. */
#define INCLUDE_xSemaphoreGetMutexHolder 1

/* The profiler (profile.h) follows the main thread's run time from the
 * kernel's own run-time counter at every context switch. */
#ifdef PORT_PROFILE
#define INCLUDE_xTaskGetHandle 1
#ifdef __cplusplus
extern "C" {
#endif
void port_profile_switched_in(uint64_t now_ticks);
#ifdef __cplusplus
}
#endif
#define traceTASK_SWITCHED_IN() port_profile_switched_in(ulTaskSwitchedInTime[0])
#endif

#endif
