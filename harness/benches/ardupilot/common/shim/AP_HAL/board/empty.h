/*
 * Board header of the benchmark build. It shadows ArduPilot's
 * libraries/AP_HAL/board/empty.h (this directory comes first on the include
 * path), which no longer compiles on its own: it names Empty::Semaphore
 * without declaring it and has no binary semaphore.
 *
 * CPU and memory class are those of ArduPilot's STM32F4 boards.
 */
#pragma once

#define HAL_BOARD_NAME "BAO1X-BENCH"
#define HAL_CPU_CLASS HAL_CPU_CLASS_150
#define HAL_MEM_CLASS HAL_MEM_CLASS_192
#define HAL_STORAGE_SIZE 16384
#define HAL_STORAGE_SIZE_AVAILABLE HAL_STORAGE_SIZE
#define HAL_INS_DEFAULT HAL_INS_NONE
#define CONFIG_HAL_BOARD_SUBTYPE HAL_BOARD_SUBTYPE_NONE
#define HAL_PROGRAM_SIZE_LIMIT_KB 2048

#define HAL_HAVE_BOARD_VOLTAGE 0
#define HAL_HAVE_SERVO_VOLTAGE 0
#define HAL_HAVE_SAFETY_SWITCH 0

#ifdef __cplusplus
#include <AP_HAL/AP_HAL_Macros.h>
#include <AP_HAL/Semaphores.h>
#include <stdint.h>

/* Single-threaded benchmark: locks always succeed. */
namespace Bench {

class Semaphore : public AP_HAL::Semaphore {
public:
    bool give() override { return true; }
    bool take(uint32_t) override { return true; }
    bool take_nonblocking() override { return true; }
};

class BinarySemaphore : public AP_HAL::BinarySemaphore {
public:
    BinarySemaphore(bool initial_state = false) : AP_HAL::BinarySemaphore(initial_state) {}
    bool wait(uint32_t) override { return true; }
    bool wait_blocking() override { return true; }
    void signal() override {}
};

}

#define HAL_Semaphore Bench::Semaphore
#define HAL_BinarySemaphore Bench::BinarySemaphore
#endif

/* AP_Filesystem.h needs the type; newlib for bare metal has no directory API. */
struct dirent {
    char d_name[64];
    unsigned char d_type;
};
#define DT_REG 0
#define DT_DIR 1
#define DT_LNK 10
