/*
 * Machine parameters edited on the HMI and used by the machine logic (core 0 only): the per-axis
 * motion settings the HMI sends with every move (Settings > Servo). The measuring points are in
 * the inspect recipe (inspect_recipe.h).
 *
 * Per-axis data is keyed by axis name, never by cable position (CLAUDE.md, topology rule).
 * Everything is stored through machine_store.h, so a save in OP waits until the bus leaves OP.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MACHINE_AXIS_NAME_LEN 8 /*!< Same as ECAT_TOPO_NAME_LEN */

/* ---- Axis settings of the HMI (not drive objects) ---- */

/** Unit the HMI shows an axis in. Only the display changes: drives and teach points keep pulses. */
typedef enum {
    MACHINE_UNIT_REV, /*!< Motor revolutions and rpm */
    MACHINE_UNIT_MM,  /*!< mm and mm/s (linear axis): dist_per_rev = mm per motor revolution (screw lead) */
    MACHINE_UNIT_DEG, /*!< deg and deg/s (rotary axis): dist_per_rev = degrees of the load per motor revolution */
    MACHINE_UNIT_COUNT,
} machine_unit_t;

typedef struct {
    float max_rpm;      /*!< Speed limit of every HMI move and jog, motor rpm; reference of the ramp times */
    float acc_ms;       /*!< Time from standstill to max_rpm (sets 0x6083, sent with every command) */
    float dec_ms;       /*!< Time from max_rpm to standstill (0x6084) */
    float jog_high_rpm; /*!< "High" jog speed, motor rpm; Teaching go-to speeds scale from it */
    float dist_per_rev; /*!< Load travel per motor revolution in `unit` (mm or deg); 0 = not set (shown in rev) */
    uint8_t unit;       /*!< machine_unit_t */
} machine_axis_cfg_t;

#define MACHINE_MAX_RPM_MAX  6000.0f
#define MACHINE_RAMP_MS_MIN  10.0f
#define MACHINE_RAMP_MS_MAX  10000.0f
#define MACHINE_DIST_MAX     10000.0f
#define MACHINE_DEG_PER_REV  360.0f /*!< Distance/Rev given when an axis is switched to deg (direct drive) */

void machine_axis_defaults(machine_axis_cfg_t *out);
/** Settings of axis `name`, or the defaults if none were saved. */
void machine_axis_get(const char *name, machine_axis_cfg_t *out);
/** Store the settings of axis `name` (values clamped). */
esp_err_t machine_axis_set(const char *name, const machine_axis_cfg_t *cfg);

#ifdef __cplusplus
}
#endif
