/*
 * Board configuration of the whole-ArduCopter build (build.sh copter and
 * copter-full), the counterpart of a hwdef.dat. Included by the board header
 * (shim/AP_HAL/board/empty.h) before any ArduPilot default is set.
 *
 * BAOCHIP_COPTER_MINIMIZE=1 is the feature set of a 1 MiB FPV board without
 * OSD chip: HAL_PROGRAM_SIZE_LIMIT_KB 1024 plus ArduPilot's own
 * hwdef/include/minimize_fpv_osd.inc and minimize_common.inc, which build.sh
 * turns into hwdef_minimize.h. With 0 the features are ArduPilot's defaults
 * for a 2 MiB board.
 */
#pragma once

#if BAOCHIP_COPTER_MINIMIZE
#define HAL_PROGRAM_SIZE_LIMIT_KB 1024
#include "hwdef_minimize.h"
#else
#define HAL_PROGRAM_SIZE_LIMIT_KB 2048
#endif

/* ---- off in both feature sets: the chip or this build cannot do them ----- */

/* No FPU: positions and the EKF stay in single precision. */
#define HAL_WITH_POSTYPE_DOUBLE 0
#define HAL_WITH_EKF_DOUBLE 0
/* Lua needs bindings that waf generates; waf also drops it on 1 MiB boards. */
#define AP_SCRIPTING_ENABLED 0
/* ROS 2 link: needs generated sources and an external library. */
#define AP_DDS_ENABLED 0
/* No Ethernet, no CAN controller. No SD card and no file system: only
 * ArduPilot's virtual files (@SYS, @PARAM, @MISSION) exist, so no terrain
 * data and no logging to files. */
#define AP_NETWORKING_ENABLED 0
#define HAL_NUM_CAN_IFACES 0
#define AP_TERRAIN_AVAILABLE 0
/* newlib declares neither memmem nor asprintf: no Septentrio driver. */
#define AP_GPS_SBF_ENABLED 0

/* ---- what this board has -------------------------------------------------- */

#define HAL_BOARD_LOG_DIRECTORY "/APM/LOGS"
#define HAL_BOARD_TERRAIN_DIRECTORY "/APM/TERRAIN"
#define HAL_BOARD_STORAGE_DIRECTORY "/APM"

/* ESC telemetry library, on as on every ChibiOS board (there it follows from
 * HAL_SUPPORT_RCOUT_SERIAL). It is not optional for a Copter: Copter-4.7.2
 * releases the motors for take-off only in code compiled with it
 * (Copter::takeoff_check() clears AP_Motors' spool-up block); without it an
 * armed vehicle stays at ground idle for ever. HAL_SUPPORT_RCOUT_SERIAL
 * itself (BLHeli pass-through) stays off: AP_BLHeli.cpp reads the STM32's
 * unique ID address and does not compile for another chip. */
#define HAL_WITH_ESC_TELEM 1

/* Quad X, as the frame of the simulated flight. */
#define HAL_FRAME_TYPE_DEFAULT 1

/* Logging to a data flash chip through AP_Logger_Block, as small boards do.
 * The chip is a RAM model (copter/SimLoggerFlash.cpp). */
#define HAL_LOGGING_DATAFLASH_ENABLED 1
#define HAL_LOGGING_DATAFLASH_DRIVER BaochipLoggerFlash

/* Per-task timing of AP_Scheduler with full task names. minimize_common.inc
 * shortens the names; the bench report wants them whole. */
#undef AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED
#define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 1

/* One IMU (two when EK3_IMU_MASK asks for a core on a second one), one
 * barometer, one compass. The real drivers a small board ships
 * are probed first (ICM-42688 on SPI, BMP280 on I2C, external I2C compasses)
 * and find nothing; the simulated sensors of copter/SimSensors.cpp follow. */
#define AP_BARO_BACKEND_DEFAULT_ENABLED 0
#define AP_BARO_BMP280_ENABLED 1
#define AP_COMPASS_PROBING_ENABLED 1
#define HAL_INS_PROBE_LIST                                                                      \
    ADD_BACKEND(AP_InertialSensor_Invensensev3::probe(*this, hal.spi->get_device("icm42688"),   \
                                                      ROTATION_NONE));                          \
    ADD_BACKEND(baochip_sim_ins_probe(*this));                                                 \
    ADD_BACKEND(baochip_sim_ins2_probe(*this))
#define HAL_BARO_PROBE_LIST                         \
    probe_i2c_dev(AP_Baro_BMP280::probe, 0, 0x76); \
    RETURN_IF_NO_SPACE;                             \
    _add_backend(baochip_sim_baro_probe(*this));    \
    RETURN_IF_NO_SPACE
/* 13 is DRIVER_SITL, an enumerator that only simulator builds declare. */
#define HAL_MAG_PROBE_LIST                                   \
    add_backend(DriverType(13), baochip_sim_compass_probe()); \
    RETURN_IF_NO_SPACE

#ifdef __cplusplus
class AP_InertialSensor;
class AP_InertialSensor_Backend;
class AP_Baro;
class AP_Baro_Backend;
class AP_Compass_Backend;
class AP_Logger;
class AP_Logger_Backend;
class LoggerMessageWriter_DFLogStart;

AP_InertialSensor_Backend *baochip_sim_ins_probe(AP_InertialSensor &imu);
AP_InertialSensor_Backend *baochip_sim_ins2_probe(AP_InertialSensor &imu);
AP_Baro_Backend *baochip_sim_baro_probe(AP_Baro &baro);
AP_Compass_Backend *baochip_sim_compass_probe();

struct BaochipLoggerFlash {
    static AP_Logger_Backend *probe(AP_Logger &front, LoggerMessageWriter_DFLogStart *writer);
};
#endif
