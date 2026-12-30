/*
 * Options of the Luckfox Lume port (the ESP builds set these through Kconfig). Most can also be
 * changed at run time with an environment variable, named after each option; the init script
 * (luckfox/rootfs/S90ehmi) sets them.
 */
#pragma once

/* Board facts (luckfox/README.md): Allwinner T153, 4x Cortex-A7, 2x GbE (eth0, eth1). */

/* EtherCAT port. eth0 stays the LAN port (SSH, deploy); eth1 goes to the first slave's IN port.
 * Give eth1 no IP address and no DHCP client. Env EHMI_ECAT_IF. */
#define LUME_ECAT_IFNAME "eth1"

/* CPU for the EtherCAT cycle task ("core 1" of the ESP code); the other tasks run on the
 * other CPUs ("core 0"). Env EHMI_RT_CPU. */
#define LUME_RT_CPU 3

/* SCHED_FIFO priority of a task with the ESP priority CONFIG_SOEM_RT_TASK_PRIO; tasks below
 * CONFIG_SOEM_WORKER_TASK_PRIO run as normal (SCHED_OTHER) threads. */
#define LUME_RT_FIFO_PRIO 80

/* Display: sunxi DRM's fbdev emulation, 32 bpp, two pages (yres_virtual = 2 x yres). */
#define LUME_FBDEV "/dev/fb0"
/* Clockwise turn from the HMI's landscape picture to the panel as wired. The 5-DSI-TOUCH-B is 720x1280
 * portrait. 270 is what is right side up on the 9-DSI-TOUCH-B and matches the kernel's 'fbcon=rotate:3'; not
 * seen on the 5" yet, and it also depends on how the display is mounted. Touch follows the same value.
 * Env EHMI_ROTATION (90 turns it upside down). */
#define LUME_PANEL_ROTATION 270
/* The HMI's size after the turn above. */
#define LUME_UI_H_RES 1280
#define LUME_UI_V_RES 720
#define LUME_PANEL_NAME "5-DSI-TOUCH-B"

/* Touch: the evdev node whose name contains this ("gt9xx" vendor driver), or env EHMI_TOUCH_DEV
 * with a /dev/input/eventN path. */
#define LUME_TOUCH_NAME "gt9"

/* Backlight: first entry of /sys/class/backlight unless env EHMI_BACKLIGHT names one. */

/* Settings (NVS keys, machine store) live here. Env EHMI_DATA. */
#define LUME_DATA_DIR "/opt/ehmi/data"

/* Size of the machine store file (the ESP 'mstore' partition, firmware/partitions.csv). */
#define LUME_MSTORE_SIZE (512 * 1024)
/* Size of the history of the tested watches ('reslog'). */
#define LUME_RESLOG_SIZE (8 * 1024 * 1024)

/* A microSD slot for the results (components/result, luckfox/port/card_lume.c). Env EHMI_CARD names another
 * block device in /dev. */
#define CONFIG_RESULT_CARD 1

/* The last time known and a line per power-on, on the board's flash (luckfox/port/clock_log_lume.c). */
#define CONFIG_MACHINE_CLOCK_LOG 1

/* LVGL draws with three threads on the CPUs besides the EtherCAT one, with its NEON code (sdkconfig.h has the
 * ESP32's one thread and plain C). The glyph cache holds more too (a glyph is
 * a few hundred bytes; the board has 79 MB, about 33 MB of it free). Not in the simulator on the PC:
 * MSVC has no pthread. */
#ifndef SIM_LUME
#undef CONFIG_LV_USE_OS
#undef CONFIG_LV_USE_DRAW_SW_ASM
#undef CONFIG_LV_DRAW_SW_ASM_NONE
#undef CONFIG_LV_DRAW_SW_DRAW_UNIT_CNT
#undef CONFIG_LV_DRAW_THREAD_STACK_SIZE
#undef CONFIG_LV_TINY_TTF_CACHE_GLYPH_CNT
#define CONFIG_LV_USE_OS                    1 /* LV_OS_PTHREAD */
#define CONFIG_LV_DRAW_SW_DRAW_UNIT_CNT     3
#define CONFIG_LV_DRAW_THREAD_STACK_SIZE    (128 * 1024)
#ifdef __ARM_NEON
#define CONFIG_LV_USE_DRAW_SW_ASM           1 /* LV_DRAW_SW_ASM_NEON */
#else
#define CONFIG_LV_USE_DRAW_SW_ASM           0
#endif
#define CONFIG_LV_TINY_TTF_CACHE_GLYPH_CNT  512
#endif /* SIM_LUME */
