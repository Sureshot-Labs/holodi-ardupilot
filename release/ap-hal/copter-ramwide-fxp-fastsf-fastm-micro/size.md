# Size of freertos-aphal-copter-ramwide-fxp-fastsf-fastm-micro

Bytes, from the linker map; `--gc-sections` has removed what nothing refers to. String literals and numeric constants that the linker merges across files are counted once, at their merged size, in rows of their own: the map does not say which file a merged byte came from.

| | bytes | KiB |
|---|---:|---:|
| text (code) | 458636 | 447.9 |
| rodata (constants, tables, init arrays) | 134532 | 131.4 |
| data (initialised variables, stored in flash, copied to RAM) | 515664 | 503.6 |
| **flash image** (text + rodata + data) | 1108832 | 1082.8 |
| image file as flashed (`blob.bin`) | 1108840 | 1082.9 |
| bss (zeroed variables, RAM only) | 141920 | 138.6 |
| **static RAM** (data + bss) | 657584 | 642.2 |

Against the chip:

| | bytes | KiB | image uses |
|---|---:|---:|---:|
| RRAM, whole | 4194304 | 4096.0 | 26.4% |
| RRAM from the bare-metal slot (0x60060000) to the end of storage (0x603DA000): what a stand-alone image can use | 3645440 | 3560.0 | 30.4% |
| RRAM from 0x600A0000 to the end of storage: where this blob sits, above the 256 KiB slot of the image that starts it | 3383296 | 3304.0 | 32.8% |
| SRAM, whole (static RAM only; heap and stacks are in the run's report) | 2097152 | 2048.0 | 31.4% |

Where the image goes: it is flashed at 0x600a0000 and ends at 0x601aeb68. Below it lie boot0 (0x60000000), boot1 (0x60020000) and the signed bare-metal image that starts the blob (0x60060000, linked to end below 0x6009fc00); none of them is touched. boot1 accepts UF2 blocks for addresses from 0x60060000 to 0x603da000 (`bao1x-boot/boot1/src/platform/bao1x/usb/handlers.rs`), and the 152 KiB above that are reserved for the chip's security data. The region that used to hold the Xous kernel and applications is overwritten. The linker script gives the blob all of 0x600a0000 to 0x603da000 for code and 0x61100000 to 0x611e0000 (896 KiB) for data, bss and heap, and fails the build if either overflows.

Output sections:

| section | address | bytes |
|---|---|---:|
| `.text` | 0x600a0000 | 458636 |
| `.rodata` | 0x6010ff90 | 134436 |
| `.init_array` | 0x60130cb4 | 96 |
| `.data` | 0x61100000 | 515664 |
| `.bss` | 0x6117de50 | 141920 |

## By library

| | text | rodata | data | flash (sum) | bss |
|---|---:|---:|---:|---:|---:|
| ArduCopter | 0 | 15323 | 99828 | 115151 | 24201 |
| AP_NavEKF3 | 0 | 1192 | 104864 | 106056 | 8 |
| GCS_MAVLink | 61694 | 8119 | 2 | 69815 | 1107 |
| string literals of all files (merged by the linker) | 0 | 51903 | 0 | 51903 | 0 |
| AP_Math | 0 | 2226 | 48054 | 50280 | 1 |
| AP_Compass | 43358 | 1388 | 0 | 44746 | 4 |
| newlib libc | 0 | 1493 | 33556 | 35049 | 805 |
| AC_AttitudeControl | 0 | 1100 | 30550 | 31650 | 40 |
| AP_GPS | 27916 | 3042 | 160 | 31118 | 12 |
| AP_OSD | 24988 | 3568 | 1404 | 29960 | 111 |
| AP_Logger | 27390 | 1768 | 0 | 29158 | 4 |
| AP_InertialSensor | 0 | 960 | 26106 | 27066 | 4 |
| test only: simulated world, ground station, bench | 25004 | 972 | 24 | 26000 | 39090 |
| newlib libm | 0 | 632 | 23340 | 23972 | 0 |
| AP_AHRS | 0 | 412 | 23206 | 23618 | 4 |
| AP_Motors | 0 | 3368 | 20024 | 23392 | 8 |
| blob start-up and console | 1914 | 646 | 19000 | 21560 | 9524 |
| AP_Mission | 16876 | 2468 | 0 | 19344 | 124 |
| AC_AutoTune | 17668 | 588 | 0 | 18256 | 0 |
| AP_Param | 16832 | 1053 | 1 | 17886 | 274 |
| RVfplib (soft float) | 0 | 3408 | 13760 | 17168 | 0 |
| AP_Frsky_Telem | 15334 | 476 | 0 | 15810 | 12 |
| AP_Camera | 13846 | 936 | 183 | 14965 | 24 |
| AP_MSP | 12362 | 1331 | 0 | 13693 | 4 |
| AC_Fence | 12838 | 484 | 0 | 13322 | 16 |
| AP_RCTelemetry | 11168 | 208 | 0 | 11376 | 8 |
| AC_WPNav | 0 | 604 | 10134 | 10738 | 0 |
| AP_Filesystem | 10054 | 468 | 4 | 10526 | 319 |
| AC_Avoidance | 9886 | 160 | 0 | 10046 | 4 |
| AP_HAL_Baochip | 0 | 1240 | 8718 | 9958 | 18512 |
| FreeRTOS kernel | 0 | 8 | 9848 | 9856 | 6740 |
| AP_Declination | 1292 | 8456 | 0 | 9748 | 0 |
| AP_BattMonitor | 8128 | 1276 | 0 | 9404 | 40 |
| AP_NavEKF | 0 | 335 | 8970 | 9305 | 2416 |
| AP_VideoTX | 8092 | 396 | 164 | 8652 | 12 |
| AP_Arming | 7998 | 280 | 0 | 8278 | 4 |
| AP_Baro | 7844 | 372 | 0 | 8216 | 4 |
| RC_Channel | 6954 | 836 | 0 | 7790 | 52 |
| utility | 7014 | 228 | 0 | 7242 | 0 |
| Filter | 0 | 180 | 6760 | 6940 | 0 |
| AP_Common | 6788 | 52 | 0 | 6840 | 16 |
| AP_SmartRTL | 6202 | 64 | 0 | 6266 | 0 |
| AP_Notify | 5646 | 604 | 0 | 6250 | 62 |
| AP_AccelCal | 5958 | 44 | 0 | 6002 | 18 |
| AP_RangeFinder | 4982 | 1016 | 0 | 5998 | 44 |
| libgcc | 0 | 320 | 5602 | 5922 | 0 |
| SRV_Channel | 0 | 1228 | 4224 | 5452 | 1607 |
| AP_DAL | 0 | 0 | 5134 | 5134 | 6 |
| AC_PID | 0 | 544 | 4178 | 4722 | 0 |
| AP_Vehicle | 4272 | 336 | 0 | 4608 | 296 |
| AP_Scheduler | 0 | 64 | 4438 | 4502 | 3076 |
| AP_ESC_Telem | 3296 | 32 | 0 | 3328 | 4 |
| AP_HAL_Baochip port | 0 | 0 | 3196 | 3196 | 32912 |
| AP_RPM | 2726 | 272 | 0 | 2998 | 28 |
| AP_HAL | 2942 | 52 | 0 | 2994 | 0 |
| numeric constants of all files (merged by the linker) | 0 | 2956 | 0 | 2956 | 0 |
| AP_SerialManager | 1934 | 796 | 0 | 2730 | 4 |
| AP_Button | 1588 | 240 | 0 | 1828 | 4 |
| AP_Relay | 1556 | 192 | 0 | 1748 | 4 |
| AP_RTC | 1464 | 48 | 0 | 1512 | 4 |
| the other 23 | 12832 | 1769 | 232 | 14833 | 347 |

## Largest object files

| | text | rodata | data | flash (sum) | bss |
|---|---:|---:|---:|---:|---:|
| string literals of all files (merged by the linker) | 0 | 51903 | 0 | 51903 | 0 |
| AP_NavEKF3/AP_NavEKF3_core.o (AP_NavEKF3) | 0 | 0 | 46078 | 46078 | 0 |
| GCS_MAVLink/GCS_Common.o (GCS_MAVLink) | 33244 | 2668 | 0 | 35912 | 58 |
| AP_Mission/AP_Mission.o (AP_Mission) | 15108 | 2468 | 0 | 17576 | 124 |
| AP_OSD/AP_OSD_Screen.o (AP_OSD) | 15922 | 1302 | 0 | 17224 | 107 |
| AP_Param/AP_Param.o (AP_Param) | 15770 | 1053 | 1 | 16824 | 274 |
| AP_Math/SCurve.o (AP_Math) | 0 | 0 | 14620 | 14620 | 1 |
| AC_AttitudeControl/AC_AttitudeControl.o (AC_AttitudeControl) | 0 | 572 | 13756 | 14328 | 4 |
| AC_AutoTune/AC_AutoTune_Multi.o (AC_AutoTune) | 13750 | 284 | 0 | 14034 | 0 |
| AP_InertialSensor/AP_InertialSensor.o (AP_InertialSensor) | 0 | 600 | 12684 | 13284 | 4 |
| AP_GPS/AP_GPS_UBLOX.o (AP_GPS) | 11644 | 957 | 0 | 12601 | 0 |
| AC_AttitudeControl/AC_PosControl.o (AC_AttitudeControl) | 0 | 144 | 11384 | 11528 | 36 |
| GCS_MAVLink/GCS_MAVLink.o (GCS_MAVLink) | 6976 | 4528 | 2 | 11506 | 838 |
| AP_Compass/CompassCalibrator.o (AP_Compass) | 11184 | 32 | 0 | 11216 | 0 |
| ArduCopter/mode_auto.o (ArduCopter) | 0 | 1104 | 9888 | 10992 | 0 |
| AP_NavEKF3/AP_NavEKF3_MagFusion.o (AP_NavEKF3) | 0 | 0 | 10288 | 10288 | 0 |
| AP_AHRS/AP_AHRS.o (AP_AHRS) | 0 | 240 | 9786 | 10026 | 4 |
| AP_NavEKF3/AP_NavEKF3_PosVelFusion.o (AP_NavEKF3) | 0 | 56 | 9916 | 9972 | 0 |
| AC_Avoidance/AC_Avoid.o (AC_Avoidance) | 9606 | 160 | 0 | 9766 | 4 |
| AP_GPS/AP_GPS.o (AP_GPS) | 8852 | 421 | 160 | 9433 | 12 |
| AP_RCTelemetry/AP_CRSF_Telem.o (AP_RCTelemetry) | 9232 | 160 | 0 | 9392 | 4 |
| AP_Compass/AP_Compass.o (AP_Compass) | 8546 | 768 | 0 | 9314 | 4 |
| AP_AHRS/AP_AHRS_DCM.o (AP_AHRS) | 0 | 156 | 8748 | 8904 | 0 |
| AP_Declination/tables.o (AP_Declination) | 0 | 8456 | 0 | 8456 | 0 |
| AP_NavEKF3/AP_NavEKF3_Measurements.o (AP_NavEKF3) | 0 | 0 | 8328 | 8328 | 0 |
| copter_Bench.o (test only: simulated world, ground station, bench) | 8208 | 64 | 8 | 8280 | 12161 |
| AP_Arming/AP_Arming.o (AP_Arming) | 7998 | 280 | 0 | 8278 | 4 |
| AP_MSP/AP_MSP_Telem_Backend.o (AP_MSP) | 7666 | 592 | 0 | 8258 | 0 |
| ArduCopter/mode_guided.o (ArduCopter) | 0 | 196 | 7700 | 7896 | 118 |
| AP_NavEKF3/AP_NavEKF3.o (AP_NavEKF3) | 0 | 1136 | 6708 | 7844 | 8 |
| ArduCopter/GCS_MAVLink_Copter.o (ArduCopter) | 0 | 448 | 7266 | 7714 | 0 |
| AP_Motors/AP_MotorsMatrix.o (AP_Motors) | 0 | 2004 | 5250 | 7254 | 4 |
| ArduCopter/Log.o (ArduCopter) | 0 | 4480 | 2670 | 7150 | 0 |
| AP_Frsky_Telem/AP_Frsky_SPort_Passthrough.o (AP_Frsky_Telem) | 6624 | 248 | 0 | 6872 | 4 |
| AC_WPNav/AC_WPNav.o (AC_WPNav) | 0 | 332 | 6420 | 6752 | 0 |
| AC_Fence/AC_PolyFence_loader.o (AC_Fence) | 6548 | 196 | 0 | 6744 | 8 |
| fxpk_kernel_fixed.o (blob start-up and console) | 0 | 292 | 6338 | 6630 | 3760 |
| AC_Fence/AC_Fence.o (AC_Fence) | 6290 | 288 | 0 | 6578 | 8 |
| AP_GPS/AP_GPS_NMEA.o (AP_GPS) | 5138 | 1392 | 0 | 6530 | 0 |
| fxpk_mag_orig.o (blob start-up and console) | 0 | 0 | 6454 | 6454 | 2400 |
| the other 508 | 250330 | 44552 | 311211 | 606093 | 121971 |

