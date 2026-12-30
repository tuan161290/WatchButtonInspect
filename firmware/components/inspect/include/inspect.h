/*
 * Inspection service of the watch button machine: runs the sequence (inspect_seq.h) on the board
 * against the EtherCAT axes (ecat_axis.h), keeps the recipes and the machine setup in the machine
 * store, raises the sequence alarm, and adds the console command `insp`.
 *
 * Core 0 only. Every function here may be called from the console, the HMI or an app task; none
 * may be called from the EtherCAT cycle task.
 *
 * Axes: the three roles (Y, A, Impact) are axis names of the accepted topology (machine setup,
 * AX1/AX2/AX3 until changed). Speeds and ramps of the moves between points come from Settings >
 * Servo of each axis (Max speed, Acc/Dec time); the Impact axis must have Unit mm and a
 * Distance/Rev there, because the press is given in mm.
 *
 * Force: the load cell driver registers itself with inspect_force_register(). Until one does,
 * only homing, the dry run and go-to work; a measuring cycle is refused.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "inspect_guard.h"
#include "inspect_seq.h"

#ifdef __cplusplus
extern "C" {
#endif

#define INSPECT_RECIPE_SLOTS 8 /*!< Watch models kept in the machine store */

/** Load the stored data and start the sequence task. Call once, after app_core_start(). */
esp_err_t inspect_start(void);

/* ---- Load cell ---- */

typedef struct {
    void *ctx;
    /** Force since the last tare in gf, positive when pushing. @return false: no valid reading.
     *  Called every 2 ms from the sequence task: must not block. */
    bool (*read)(void *ctx, float *gf);
    /** Zero the reading; the new zero must be in place within the machine's tare time. */
    void (*tare)(void *ctx);
    /** Optional: the unfiltered samples since the last call, oldest first, at most `max`, with
     *  their esp_timer time. They make the press trace (inspect_seq.h). @return how many */
    int (*samples)(void *ctx, inspect_sample_t *out, int max);
} inspect_force_source_t;

/** Give the sequence its load cell (NULL: none). */
void inspect_force_register(const inspect_force_source_t *src);

/* ---- Hooks (components/result) ---- */

typedef struct {
    void *ctx;
    /** Before a cycle over all points starts, from the caller of inspect_run().
     *  @return why it is refused (INSPECT_ERR_NO_CODE), else INSPECT_ERR_NONE; `why` gets a
     *  static detail text */
    inspect_err_t (*may_start)(void *ctx, const char **why);
    /** A cycle over all points has finished (not stopped, no error). From the sequence task: must not block. */
    void (*finished)(void *ctx, const inspect_recipe_t *recipe, const inspect_status_t *st);
} inspect_hooks_t;

/** `hooks` must stay valid. */
void inspect_hooks_register(const inspect_hooks_t *hooks);

/* ---- AUTO and MANUAL (user, 2026-12-27) ---- */

/*
 * AUTO: START measures the phone. MANUAL: jog, teaching and settings; START - the two buttons of the
 * machine as well as the one on the screen - is refused with INSPECT_ERR_MANUAL, so nobody teaching a point
 * is surprised by a cycle. A Test of one point, go-to, homing and the dry run work in MANUAL. The machine
 * starts up in AUTO, and only inspect_auto_set() changes that.
 */
bool inspect_auto(void);

/**
 * Change the mode. Refused (INSPECT_ERR_BUSY) only while anything moves: with an error, without the drives,
 * before homing or with points not taught the operator's page must be reachable too (user, 2026-12-27);
 * inspect_run() refuses START then. To AUTO lets go of the phone, unless X may still stand at a key (an error,
 * axes not homed): then the phone stays held until STOP.
 * @param why as inspect_run()
 */
inspect_err_t inspect_auto_set(bool on, const char **why);

/* ---- Moves by hand (inspect_guard.h) ---- */

/**
 * May the axis of this name (a role's, else always) be moved by hand now?
 * @param travel   drive units, signed; INFINITY or -INFINITY: until the button is released
 * @param max_mm_s highest speed of X, 0: no limit; may be NULL
 */
inspect_jog_t inspect_jog_ask(const char *axis, double travel, float *max_mm_s);

/** Zero the force (nothing may touch the probe). ESP_ERR_INVALID_STATE while running or without a reading. */
esp_err_t inspect_force_zero(void);

/* ---- Runs ---- */

/**
 * Start homing, a cycle, a dry run or a go-to.
 * @param why if not NULL: on refusal, a text with the detail (which point, which axis); static
 *            or valid until the next call from the same task
 * @return INSPECT_ERR_NONE if the run started
 */
inspect_err_t inspect_run(const inspect_request_t *rq, const char **why);

/** Stop the run: the axes halt, then Impact goes back to safe. */
void inspect_stop(void);

/** Leave the error state; also clears the errors and drive faults of the three axes. Refused
 *  while the emergency stop is pressed. */
void inspect_reset(void);

/**
 * Emergency stop input (components/panel). Pressed: the run stops in ERROR, the three axes get a
 * quick stop (servo off), and runs and resets are refused until it is released. Released: nothing
 * moves by itself; the operator presses Reset, then ORG (the servos are off).
 */
void inspect_emergency(bool pressed);

/** Hold (clamp, then fix on) or release (fix, then clamp off) the watch by hand, with the waits of
 *  the machine setup; it stays until released. ESP_ERR_INVALID_STATE while running. */
esp_err_t inspect_hold(bool on);

/** One solenoid alone, to test it (`fix`: the fix solenoid, else the clamp). ESP_ERR_INVALID_STATE while running
 *  and in AUTO. */
esp_err_t inspect_valve(bool fix, bool on);

/** The sensors of the clamps (components/panel). */
void inspect_grip_set(const inspect_grip_t *g);

/** The watch sensor (components/panel). used and not present: no cycle starts (INSPECT_ERR_NO_WATCH). */
void inspect_watch_set(bool used, bool present);
/** The STOP button of the panel (components/panel), true while it is on: pressed, or its NC contact
 *  open. Meanwhile no cycle, test or dry run starts (INSPECT_ERR_STOP_ON), from the HMI and the console
 *  as from the two-hand start: a STOP that is already on could not stop it (user, 2026-12-09). */
void inspect_stop_input_set(bool active);

/* ---- Status ---- */

typedef struct {
    bool fitted;             /*!< The machine has this axis (inspect_axis_fitted()) */
    bool present;
    bool enabled;
    bool homed;
    bool busy;
    bool fault;
    int32_t pos;             /*!< Drive units */
    char name[INSPECT_AXIS_NAME_LEN];
} inspect_axis_view_t;

typedef struct {
    inspect_status_t seq;
    bool bus_ok;
    inspect_axis_view_t ax[INSPECT_AX_COUNT];
    bool force_ok;
    float force_gf;
    uint8_t slot;            /*!< Active recipe slot, from 0 */
    bool emergency;          /*!< Emergency stop pressed */
    bool no_watch;           /*!< The sensor is used and sees no watch */
    bool manual;             /*!< Mode MANUAL (inspect_auto()) */
    bool stop_on;            /*!< STOP of the panel on (inspect_stop_input_set()) */
    bool held;               /*!< The phone is clamped, seen by the sensors (inspect_seq_held()) */
    bool touching;           /*!< The probe is on something (inspect_guard_touching()) */
    uint8_t guard_why;       /*!< inspect_jog_t: why the guard last stopped a move by hand ... */
    uint32_t guard_stops;    /*!< ... and how many it stopped since start-up */
} inspect_view_t;

void inspect_view(inspect_view_t *out);

/**
 * Force curve of the last press of a point (cleared when a cycle starts, filled while it runs).
 * @return false if `point` is out of range
 */
bool inspect_curve(int point, inspect_curve_t *out);

/**
 * Display scale of a role's axis, from Settings > Servo.
 * @param units_per_pos drive units per displayed unit
 * @param unit          "mm", "deg" or "rev"
 */
void inspect_axis_scale(int role, double *units_per_pos, const char **unit);

/**
 * What a run of `point` (-1: every enabled point) would refuse about recipe `r` on machine `m`:
 * inspect_recipe_check(), then inspect_clear_check() with the Impact scale of Settings > Servo.
 * @return NULL, or the reason; `bad_point` (may be NULL) as inspect_recipe_check()
 */
const char *inspect_check(const inspect_recipe_t *r, const inspect_machine_t *m, int point, int *bad_point);

/* ---- Data. Changes are saved at once; a run in progress keeps the data it started with. ---- */

void inspect_recipe_get(inspect_recipe_t *out);
esp_err_t inspect_recipe_put(const inspect_recipe_t *r);

/** Make another slot the active recipe (an empty slot starts as an empty recipe). Not while running. */
esp_err_t inspect_recipe_select(uint8_t slot);

void inspect_machine_get(inspect_machine_t *out);
esp_err_t inspect_machine_put(const inspect_machine_t *m);

/** Register the console command `insp` (inspect_start() does it when the console is built in). */
esp_err_t inspect_console_register(void);

#ifdef __cplusplus
}
#endif
