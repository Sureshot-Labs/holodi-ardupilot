/*
 * Board header of AP_HAL_Baochip while it lives outside the ArduPilot tree.
 * It shadows ArduPilot's libraries/AP_HAL/board/empty.h (this directory comes
 * first on the include path), so the build selects HAL_BOARD_EMPTY and gets
 * this board. An in-tree port would add HAL_BOARD_BAOCHIP and board/baochip.h
 * instead; see README.md.
 *
 * CPU and memory class are those of ArduPilot's STM32F4 boards.
 */
#pragma once

/* The whole-vehicle build brings its feature set and its sensors. */
#ifdef BAOCHIP_COPTER
#include "copter/hwdef.h"
#endif

#define HAL_BOARD_NAME "BAOCHIP-1X"
#define HAL_CPU_CLASS HAL_CPU_CLASS_150
#define HAL_MEM_CLASS HAL_MEM_CLASS_192
#define HAL_STORAGE_SIZE 16384
#define HAL_STORAGE_SIZE_AVAILABLE HAL_STORAGE_SIZE
#define HAL_INS_DEFAULT HAL_INS_NONE
#define CONFIG_HAL_BOARD_SUBTYPE HAL_BOARD_SUBTYPE_NONE
#ifndef HAL_PROGRAM_SIZE_LIMIT_KB
#define HAL_PROGRAM_SIZE_LIMIT_KB 2048
#endif

#define HAL_HAVE_BOARD_VOLTAGE 0
#define HAL_HAVE_SERVO_VOLTAGE 0
#define HAL_HAVE_SAFETY_SWITCH 0
/* Gyro samples can be handed to a separate rate thread (Copter's FSTRATE). */
#define HAL_INS_RATE_LOOP 1

#ifdef __cplusplus
#include <AP_HAL_Baochip/Semaphores.h>

#define HAL_Semaphore Baochip::Semaphore
#define HAL_BinarySemaphore Baochip::BinarySemaphore
#endif

/* AP_Filesystem.h needs the type; newlib for bare metal has no directory API. */
struct dirent {
    char d_name[64];
    unsigned char d_type;
};
#define DT_REG 0
#define DT_DIR 1
#define DT_LNK 10
