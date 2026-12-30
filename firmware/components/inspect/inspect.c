/*
 * Inspection service (inspect.h): the sequence task on core 0, its port to ecat_axis.h, the
 * stored recipes and machine setup, and the sequence alarm.
 *
 * One mutex guards the sequence and the data. The task holds it for one step every STEP_MS;
 * callers (console, HMI) hold it for one call.
 *
 * Reaction time to a force threshold: one step (STEP_MS) plus one EtherCAT cycle for the stop
 * command, about 3 ms; at 1 mm/s that is 3 um of travel.
 */

#include <inttypes.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "ecat_axis.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "inspect.h"
#include "inspect_log.h"
#include "machine_alarm.h"
#include "machine_lock.h"
#include "machine_params.h"
#include "machine_store.h"
#include "sdkconfig.h"

static const char *TAG = "inspect";

#define STEP_MS          2
#define TASK_STACK       6144   /* the run log formats floats in this task */
#define TASK_PRIO        6      /* above LVGL (4): a force threshold must not wait for a redraw */
#define ASSUMED_UNITS    10000u /* units per rev when the drive reports none, as the HMI assumes */
#define TRACE_CAP        16384  /* samples of one press and its dwell: 16 s at 1000 SPS (PSRAM) */
#define STEP_SAMPLES     64     /* load-cell samples taken per step at most (2 per step at 1000 SPS) */
/* 2 (2026-11-26): taught Start and End per point instead of standby + search; approach_mm in place
 * of release_mm. Version 1 data is converted when loaded (recipe_from_v1, machine load).
 * Recipe 3 (2026-12-04): stroke_mm in place of the taught End, check positions with force limits.
 * Recipe 4 (2026-12-05): zones (the press distance in up to 10 equal parts, the average force of each)
 * in place of the three check positions; no stops at the positions any more.
 * Recipe 5 (2026-12-06): the same layout; the zones are positions on the way in and back (a hill).
 * Still recipe 5 (2026-12-07): a stop force and "from the contact" in the place of the 10th zone.
 * Recipe 6 (2026-12-08): the customer's method, Click or Linear, in place of the zones and their options
 * (a press of 32 bytes). Older versions keep the names, positions, the measuring speed, the contact force,
 * the dwell and the repeats; every point becomes Click with the customer's values (recipe_from_v5 ...).
 * Firmware before version 6 does not read a recipe written now: it starts an empty model (saving there
 * would overwrite the stored one).
 * Recipe 7 (2026-12-13, customer's spec): the range of the top A (force_min_gf, force_max_gf) added at the
 * end of the press (40 bytes), and the click ratio is a minimum (click_min_pct, OK at it or above) where
 * version 6 had a maximum: version 6 loads with its number kept and no range (recipe_from_v6).
 * Firmware before version 7 does not read it either.
 * Machine 3 (2026-11-26): vacuum_ms added at the end; versions 1 and 2 load into the front.
 * Machine 4 (2026-12-05): vacuum_ms is clamp_ms, and fix_ms took the reserved place behind it.
 * Machine 5 (2026-12-06): use_clamp and 3 reserved bytes added at the end; versions 3 and 4 load into
 * the front and get the default (the clamp not used: the user's fixture holds the watch with fix only).
 * search_mm (2026-12-09, until then fixed 2 mm) is kept under a key of its own, KEY_SEARCH, so that the
 * machine setup stays version 5 and earlier firmware, flashed back, still reads it (the axis roles, Ready,
 * the speeds); without the key the search is the default, 1 mm (user).
 * Clear far and Clear near (2026-12-14, first on the 4" board 2026-12-07) are kept the same way, under
 * KEY_CLEAR; without it the cycles back Impact off to safe, as before. The recipe holds the choice of
 * Clear near for a move (near_next, near_key) in what were reserved bytes of a point: 0 in older
 * recipes (Clear far), so the recipe stays version 7.
 * click_max_pct (user, 2026-12-29), the upper limit of the click ratio of each point, is kept the same way, under
 * KEY_RATE and the slot; without it, or with one of another number of points, there is no upper limit. Firmware
 * flashed back reads the recipe and judges without that limit. */
#define MACHINE_VERSION  5
#define RECIPE_VERSION   7
#define KEY_MACHINE      "insp_m"
#define KEY_SEARCH       "insp_search"
#define SEARCH_VERSION   1
#define KEY_CLEAR        "insp_clr"
#define CLEAR_VERSION    1
#define KEY_RATE         "insp_c" /* and the slot, as "insp_r" */
#define RATE_VERSION     1
#define MACHINE_V5_LEN   offsetof(inspect_machine_t, search_mm) /* the fields stored under KEY_MACHINE */
_Static_assert(offsetof(inspect_machine_t, search_mm) == offsetof(inspect_machine_t, reserved) + 3,
               "search_mm right behind the fields of machine version 5");

typedef struct {
    uint16_t version;
    uint8_t slot;
    uint8_t reserved;
    uint8_t m[MACHINE_V5_LEN];
} machine_blob_t;

/* Machine versions 3 and 4: the same fields without the last 4 bytes (use_clamp, reserved). */
typedef struct {
    uint16_t version;
    uint8_t slot;
    uint8_t reserved;
    uint8_t m[MACHINE_V5_LEN - 4];
} machine_blob_v4_t;

/* Machine versions 1 and 2: without the last 8 bytes (also clamp_ms, fix_ms). */
typedef struct {
    uint16_t version;
    uint8_t slot;
    uint8_t reserved;
    uint8_t m[MACHINE_V5_LEN - 8];
} machine_blob_v2_t;

typedef struct {
    uint16_t version;
    uint16_t reserved;
    float search_mm;
} search_blob_t;

/* Clear far and Clear near */
typedef struct {
    uint16_t version;
    uint8_t use_clear;
    uint8_t use_near;
    int32_t clear_impact;
    int32_t near_impact;
} clear_blob_t;

typedef struct {
    uint16_t version;
    uint16_t reserved;
    inspect_recipe_v7_t r;
} recipe_blob_t;

/* The upper limits of the click ratio, by point */
typedef struct {
    uint16_t version;
    uint8_t n_points;
    uint8_t reserved;
    float max_pct[INSPECT_MAX_POINTS];
} rate_blob_t;

/* Version 6 layout of a recipe, only to convert it: the press without the range of A. */
typedef struct {
    char name[INSPECT_NAME_LEN];
    uint8_t enabled;
    uint8_t reserved[3];
    int32_t pos[INSPECT_AX_COUNT];
    uint8_t press[offsetof(inspect_press_t, force_min_gf)];
} point_v6_t;

typedef struct {
    uint16_t version;
    uint16_t reserved;
    char name[INSPECT_NAME_LEN];
    uint8_t n_points;
    uint8_t reserved2[3];
    point_v6_t pt[INSPECT_MAX_POINTS];
} recipe_blob_v6_t;

_Static_assert(sizeof(recipe_blob_v6_t) == 1048, "recipe version 6 layout");

/* Versions 4 and 5 layout of a recipe, only to convert it. */
typedef struct {
    float press_mm_s, contact_gf, limit_gf, stroke_mm;
    uint16_t dwell_ms;
    uint8_t repeat, n_zones;
    uint8_t zones[80]; /* the force range of 9 zones, the stop force and the options: dropped */
} press_v5_t;

typedef struct {
    char name[INSPECT_NAME_LEN];
    uint8_t enabled;
    uint8_t reserved[3];
    int32_t pos[INSPECT_AX_COUNT];
    press_v5_t press;
} point_v5_t;

typedef struct {
    uint16_t version;
    uint16_t reserved;
    char name[INSPECT_NAME_LEN];
    uint8_t n_points;
    uint8_t reserved2[3];
    point_v5_t pt[INSPECT_MAX_POINTS];
} recipe_blob_v5_t;

/* The size versions 4 and 5 were stored with */
_Static_assert(sizeof(recipe_blob_v5_t) == 2136, "recipe version 5 layout");

/* Version 3 layout of a recipe, only to convert it: three check positions, each with a force range. */
typedef struct {
    float at_mm, min_gf, max_gf;
} check_v3_t;

typedef struct {
    float press_mm_s, contact_gf, limit_gf, stroke_mm;
    uint16_t dwell_ms, stop_ms;
    uint8_t repeat, stop, reserved[2];
    check_v3_t chk[3];
} press_v3_t;

typedef struct {
    char name[INSPECT_NAME_LEN];
    uint8_t enabled;
    uint8_t reserved[3];
    int32_t pos[INSPECT_AX_COUNT];
    press_v3_t press;
} point_v3_t;

typedef struct {
    uint16_t version;
    uint16_t reserved;
    char name[INSPECT_NAME_LEN];
    uint8_t n_points;
    uint8_t reserved2[3];
    point_v3_t pt[INSPECT_MAX_POINTS];
} recipe_blob_v3_t;

/* The size version 3 was stored with ("insp_r0", 1496 bytes on the machine, 2026-12-05). */
_Static_assert(sizeof(recipe_blob_v3_t) == 1496, "recipe version 3 layout");

/* Version 2 layout of a recipe, only to convert it. */
typedef struct {
    char name[INSPECT_NAME_LEN];
    uint8_t enabled;
    uint8_t reserved[3];
    int32_t pos[INSPECT_AX_COUNT];
    int32_t end;
    float press_mm_s, contact_gf, limit_gf;
    uint16_t dwell_ms;
    uint8_t repeat, reserved2;
} point_v2_t;

typedef struct {
    uint16_t version;
    uint16_t reserved;
    char name[INSPECT_NAME_LEN];
    uint8_t n_points;
    uint8_t reserved2[3];
    point_v2_t pt[INSPECT_MAX_POINTS];
} recipe_blob_v2_t;

/* Version 1 layout of a recipe, only to convert it. */
typedef struct {
    char name[INSPECT_NAME_LEN];
    uint8_t enabled;
    uint8_t reserved[3];
    int32_t pos[INSPECT_AX_COUNT]; /* Y, A, Impact standby */
    float search_mm, search_mm_s, press_mm_s, travel_max_mm, contact_gf, end_gf, limit_gf;
    uint16_t dwell_ms;
    uint8_t repeat, reserved2;
} point_v1_t;

typedef struct {
    uint16_t version;
    uint16_t reserved;
    char name[INSPECT_NAME_LEN];
    uint8_t n_points;
    uint8_t reserved2[3];
    point_v1_t pt[INSPECT_MAX_POINTS];
} recipe_blob_v1_t;

/* Large data in PSRAM: internal RAM is kept for the draw buffer and EtherCAT (CLAUDE.md). */
static EXT_RAM_BSS_ATTR inspect_seq_t s_seq;
static EXT_RAM_BSS_ATTR ecat_axes_status_t s_axes;
static EXT_RAM_BSS_ATTR inspect_recipe_t s_recipe;
static EXT_RAM_BSS_ATTR recipe_blob_t s_blob;
static EXT_RAM_BSS_ATTR recipe_blob_v1_t s_blob_v1;
static EXT_RAM_BSS_ATTR recipe_blob_v2_t s_blob_v2;
static EXT_RAM_BSS_ATTR recipe_blob_v3_t s_blob_v3;
static EXT_RAM_BSS_ATTR recipe_blob_v5_t s_blob_v5;
static EXT_RAM_BSS_ATTR recipe_blob_v6_t s_blob_v6;
static EXT_RAM_BSS_ATTR inspect_trace_pt_t s_trace[TRACE_CAP];
static inspect_sample_t s_samples[STEP_SAMPLES];
static inspect_machine_t s_machine;
static uint8_t s_slot;
static inspect_in_t s_in;
static int s_idx[INSPECT_AX_COUNT]; /* role -> index into s_axes.axis[], -1 = not found */
static inspect_force_source_t s_force;
static bool s_has_force;
static const inspect_hooks_t *s_hooks;
static SemaphoreHandle_t s_lock;
static StaticSemaphore_t s_lock_buf;
static UBaseType_t s_lock_own; /* machine_lock.h */
static bool s_started;
static bool s_emg;
static bool s_no_watch;
static inspect_grip_t s_grip;
static bool s_stop_on; /* STOP of the panel on (inspect_stop_input_set) */
static bool s_manual;  /* mode MANUAL; AUTO at start-up */
static inspect_guard_t s_guard;
static uint8_t s_guard_why;
static uint32_t s_guard_stops;
static char s_why[96];

/*
 * The HMI polls inspect_view() from its first frame, and app_core shows that frame before main.c
 * calls inspect_start(): the lock exists before app_main (static, no heap), and until the start
 * every view is the empty state. Asserted in xQueueSemaphoreTake on the DEV-KIT, 2026-11-26.
 */
__attribute__((constructor)) static void lock_create(void)
{
    s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);
}

/* The LVGL, panel, chartlink and console tasks take it too. Whoever holds it runs at this task's priority
 * (machine_lock.h): a wait here lifted the LVGL task above the panel task for a whole redraw, and the IO
 * board switched every output off (the menu button, 2026-12-14). */
_Static_assert(TASK_PRIO == MACHINE_LOCK_CEIL, "MACHINE_LOCK_CEIL is this task's priority, the highest that locks");

static void lock(void)
{
    machine_lock_take(s_lock, &s_lock_own);
}

static void unlock(void)
{
    machine_lock_give(s_lock, s_lock_own);
}

/* ---- Port: sequence -> ecat_axis ---- */

static bool axis_cmd(int role, uint8_t code, int32_t pos, uint32_t vel, uint32_t acc, uint32_t dec)
{
    if (s_idx[role] < 0) {
        return false;
    }
    const ecat_axis_cmd_t c = {
        .axis = (uint8_t)s_idx[role], .code = code, .position = pos, .velocity = vel, .accel = acc, .decel = dec,
    };
    return ecat_axis_command(&c);
}

static bool p_enable(void *ctx, int ax)
{
    (void)ctx;
    return axis_cmd(ax, ECAT_AXIS_ENABLE, 0, 0, 0, 0);
}

static bool p_clear(void *ctx, int ax)
{
    (void)ctx;
    return axis_cmd(ax, ECAT_AXIS_RESET, 0, 0, 0, 0);
}

static bool p_home(void *ctx, int ax)
{
    (void)ctx;
    return axis_cmd(ax, ECAT_AXIS_HOME, 0, 0, 0, 0);
}

static bool p_move(void *ctx, int ax, int32_t pos, uint32_t vel, uint32_t acc, uint32_t dec)
{
    (void)ctx;
    return axis_cmd(ax, ECAT_AXIS_MOVE_ABS, pos, vel, acc, dec);
}

static bool p_stop(void *ctx, int ax)
{
    (void)ctx;
    return axis_cmd(ax, ECAT_AXIS_STOP, 0, 0, 0, 0);
}

static void p_tare(void *ctx)
{
    (void)ctx;
    if (s_has_force && s_force.tare) {
        s_force.tare(s_force.ctx);
    }
}

/* ---- Inputs ---- */

/* Call with the lock held. */
static void read_inputs(void)
{
    memset(&s_in, 0, sizeof(s_in));
    s_in.grip = s_grip;
    /* Samples first, then the positions: every sample is older than in.t_us. */
    if (s_has_force && s_force.samples) {
        const int n = s_force.samples(s_force.ctx, s_samples, STEP_SAMPLES);
        s_in.samples = s_samples;
        s_in.n_samples = (uint16_t)(n > 0 ? n : 0);
    }
    ecat_axes_read(&s_axes);
    s_in.t_us = (uint32_t)esp_timer_get_time();
    s_in.bus_ok = s_axes.in_op && s_axes.bus_ok;
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        s_idx[role] = -1;
        for (int i = 0; inspect_axis_fitted(&s_machine, role) && s_axes.in_op && i < s_axes.n_axes; i++) {
            if (strncmp(s_axes.axis[i].name, s_machine.axis[role], INSPECT_AXIS_NAME_LEN) == 0) {
                s_idx[role] = i;
                break;
            }
        }
        if (s_idx[role] < 0) {
            continue;
        }
        const ecat_axis_status_t *a = &s_axes.axis[s_idx[role]];
        s_in.ax[role] = (inspect_axis_in_t){
            .present = a->available,
            .enabled = a->enabled,
            .homed = a->homed,
            .busy = a->busy,
            .fault = a->cia_state == ECAT_CIA_FAULT || a->cia_state == ECAT_CIA_FAULT_REACTION,
            .error = a->error,
            .pos = a->position,
            .moves = a->move.n,
        };
    }
    float gf = 0.0f;
    s_in.force_ok = s_has_force && s_force.read && s_force.read(s_force.ctx, &gf);
    s_in.force_gf = s_in.force_ok ? gf : 0.0f;
}

static uint32_t units_per_rev(int role)
{
    const uint32_t u = s_idx[role] >= 0 ? s_axes.axis[s_idx[role]].units_per_rev : 0;
    return u ? u : ASSUMED_UNITS;
}

static uint32_t to_u32(double v)
{
    return v < 1.0 ? 1u : v > 2.0e9 ? 2000000000u : (uint32_t)(v + 0.5);
}

/* Call with the lock held, after read_inputs(). */
static void make_scale(inspect_scale_t *sc)
{
    memset(sc, 0, sizeof(*sc));
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        machine_axis_cfg_t cfg;
        machine_axis_get(s_machine.axis[role], &cfg);
        const double upr = (double)units_per_rev(role);
        const double max_units = cfg.max_rpm / 60.0 * upr; /* units/s at Max speed */
        inspect_axis_scale_t *a = &sc->ax[role];
        a->vel = to_u32(max_units * s_machine.rapid_pct[role] / 100.0);
        /* Acc/Dec time: from standstill to Max speed, as the HMI moves (hmi_axis.c). */
        a->acc = to_u32(max_units * 1000.0 / cfg.acc_ms);
        a->dec = to_u32(max_units * 1000.0 / cfg.dec_ms);
        /* 2 % of a motor revolution: tells "arrived" from "halted on the way", not a precision. */
        a->inpos = (int32_t)(upr / 50.0) < 20 ? 20 : (int32_t)(upr / 50.0);
        if (role == INSPECT_AX_IMPACT && cfg.unit == MACHINE_UNIT_MM && cfg.dist_per_rev > 0.0f) {
            sc->impact_units_per_mm = upr / cfg.dist_per_rev;
        }
    }
}

/* Units of the run log's positions, as inspect_axis_scale() gives them. Call with the lock held. */
static void log_scale_locked(void)
{
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        machine_axis_cfg_t cfg;
        machine_axis_get(s_machine.axis[role], &cfg);
        const double upr = (double)units_per_rev(role);
        if (cfg.unit != MACHINE_UNIT_REV && cfg.dist_per_rev > 0.0f) {
            inspect_log_scale(role, upr / cfg.dist_per_rev, cfg.unit == MACHINE_UNIT_MM ? "mm" : "deg");
        } else {
            inspect_log_scale(role, upr, "rev");
        }
    }
}

void inspect_axis_scale(int role, double *units_per_pos, const char **unit)
{
    machine_axis_cfg_t cfg;
    char name[INSPECT_AXIS_NAME_LEN];
    lock();
    memcpy(name, s_machine.axis[role], sizeof(name));
    const double upr = (double)units_per_rev(role);
    unlock();
    machine_axis_get(name, &cfg);
    if (cfg.unit != MACHINE_UNIT_REV && cfg.dist_per_rev > 0.0f) {
        *units_per_pos = upr / cfg.dist_per_rev;
        *unit = cfg.unit == MACHINE_UNIT_MM ? "mm" : "deg";
    } else {
        *units_per_pos = upr;
        *unit = "rev";
    }
}

const char *inspect_check(const inspect_recipe_t *r, const inspect_machine_t *m, int point, int *bad_point)
{
    const char *why = inspect_recipe_check(r, m, point, bad_point);
    if (why == NULL) {
        double upp;
        const char *unit;
        inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
        why = inspect_clear_check(r, m, strcmp(unit, "mm") == 0 ? upp : 0.0, point, bad_point);
    }
    return why;
}

/* ---- Moves by hand ---- */

/* Call with the lock held, after read_inputs(). Without the mm scale of Impact: only inspect_guard_ask()
 * needs it, and the task calls this every step. */
static inspect_guard_in_t guard_in(void)
{
    const inspect_axis_in_t *x = &s_in.ax[INSPECT_AX_IMPACT];
    return (inspect_guard_in_t){
        .force_ok = s_in.force_ok,
        .force_gf = s_in.force_gf,
        .collision_gf = s_machine.collision_gf,
        .impact_homed = x->present && x->homed,
        .impact = x->pos,
        .safe_impact = s_machine.safe_impact,
        .impact_dir = s_machine.impact_dir,
    };
}

/* Watch the axes moved by hand, and stop one that runs into something. Call with the lock held. */
static void guard_step(uint32_t now_ms)
{
    const inspect_guard_in_t gi = guard_in();
    inspect_jog_t why = INSPECT_JOG_OK;
    const unsigned stop = inspect_guard_step(&s_guard, &gi, s_seq.st.busy ? NULL : s_in.ax, now_ms, &why);
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (stop & (1u << role)) {
            (void)axis_cmd(role, ECAT_AXIS_STOP, 0, 0, 0, 0);
        }
        if ((stop & (1u << role)) && why != INSPECT_JOG_OK) {
            inspect_log_note(now_ms, "Moved by hand: %s stopped at %.0f gf (%s)", inspect_axis_role_text(role),
                             (double)gi.force_gf,
                             why == INSPECT_JOG_LIMIT ? "limit force" : why == INSPECT_JOG_Y_HIT ? "collision" : "it touches");
        }
    }
    if (why != INSPECT_JOG_OK) {
        s_guard_why = (uint8_t)why;
        s_guard_stops++;
    }
}

inspect_jog_t inspect_jog_ask(const char *axis, double travel, float *max_mm_s)
{
    double upp;
    const char *unit;
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
    if (max_mm_s) {
        *max_mm_s = 0.0f;
    }
    inspect_jog_t r = INSPECT_JOG_OK;
    lock();
    inspect_guard_in_t gi = guard_in();
    gi.units_per_mm = strcmp(unit, "mm") == 0 ? upp : 0.0;
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (inspect_axis_fitted(&s_machine, role) && strncmp(axis, s_machine.axis[role], INSPECT_AXIS_NAME_LEN) == 0) {
            r = inspect_guard_ask(&gi, role, travel, max_mm_s);
            break;
        }
    }
    unlock();
    return r;
}

esp_err_t inspect_force_zero(void)
{
    lock();
    const bool ok = !s_seq.st.busy && s_in.force_ok;
    if (ok) {
        inspect_log_note((uint32_t)(esp_timer_get_time() / 1000), "Force zeroed by hand, %.1f gf before",
                         (double)s_in.force_gf);
        p_tare(NULL);
    }
    unlock();
    return ok ? ESP_OK : ESP_ERR_INVALID_STATE;
}

/* ---- Alarm ---- */

/* One alarm per error kind: M101.. = inspect_err_t. Core 0, outside the lock. */
static void report_alarm(const inspect_status_t *st, const inspect_machine_t *m, const inspect_recipe_t *r, bool active)
{
    static char code[MACHINE_ALARM_CODE_LEN];
    static char src[MACHINE_ALARM_SOURCE_LEN];
    static char cause[MACHINE_ALARM_CAUSE_LEN];
    if (active) {
        snprintf(code, sizeof(code), "M1%02u", (unsigned)st->error);
        int n = st->run == INSPECT_RUN_NONE ? snprintf(src, sizeof(src), "Cycle")
                                            : snprintf(src, sizeof(src), "%s", inspect_run_text(st->run));
        if (st->point >= 0 && st->point < r->n_points && n < (int)sizeof(src)) {
            n += snprintf(src + n, sizeof(src) - (size_t)n, " · point %d", st->point + 1);
        }
        if (st->err_axis >= 0 && st->err_axis < INSPECT_AX_COUNT) {
            snprintf(cause, sizeof(cause), "%s: axis %s (%s)%s%s.", inspect_err_text(st->error),
                     inspect_axis_role_text(st->err_axis), m->axis[st->err_axis], st->axis_error ? ", " : "",
                     st->axis_error ? ecat_axis_error_text(st->axis_error) : "");
        } else {
            snprintf(cause, sizeof(cause), "%s.", inspect_err_text(st->error));
        }
    }
    if (code[0] == '\0') {
        return; /* nothing was raised yet */
    }
    static bool emg;
    if (active) {
        emg = st->error == INSPECT_ERR_EMERGENCY;
    }
    const machine_alarm_spec_t spec = {
        .code = code,
        .sev = MACHINE_ALARM_ERROR,
        .title = emg ? "Emergency stop" : "Machine stopped by an error",
        .source = src,
        .cause = cause,
        .remedy = emg ? "Release the emergency stop, press Reset, then ORG (the servos are off)."
                      : "Remove the cause, then press Reset. If the machine is not homed, press ORG.",
    };
    machine_alarm_update(&spec, active);
    if (!active) {
        code[0] = '\0';
    }
}

/* ---- Task ---- */

static void inspect_task(void *arg)
{
    (void)arg;
    static EXT_RAM_BSS_ATTR inspect_status_t st;
    static EXT_RAM_BSS_ATTR inspect_recipe_t run_recipe;
    static inspect_machine_t run_machine;
    bool was_error = false, all_points = false;
    uint8_t last_state = INSPECT_ST_IDLE;
    TickType_t wake = xTaskGetTickCount();
    int64_t last_end = 0; /* end of the step before, for the run log's pause check */

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(STEP_MS));
        lock();
        const int64_t t_lock = esp_timer_get_time();
        read_inputs();
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        const int64_t t_seq = esp_timer_get_time();
        guard_step(now_ms);
        inspect_seq_step(&s_seq, &s_in, now_ms);
        const int64_t t_done = esp_timer_get_time();
        inspect_log_step(&s_seq, &s_in, &s_axes, s_idx, now_ms);
        inspect_log_timing(now_ms, (uint32_t)(t_done - t_seq), last_end ? (uint32_t)(t_lock - last_end) : 0);
        const bool error = s_seq.st.state == INSPECT_ST_ERROR;
        const bool changed = s_seq.st.state != last_state;
        if (changed || error != was_error) {
            st = s_seq.st;
            run_recipe = s_seq.r;
            run_machine = s_seq.m;
            all_points = s_seq.rq.point < 0;
        }
        unlock();

        /* A run ended (leaving ERROR by a reset is not one). */
        if (changed && last_state != INSPECT_ST_ERROR && (st.state == INSPECT_ST_IDLE || st.state == INSPECT_ST_ERROR)) {
            if (st.error == INSPECT_ERR_EMERGENCY) {
                ESP_LOGE(TAG, "emergency stop%s%s", st.run != INSPECT_RUN_NONE ? ": stopped " : "",
                         st.run != INSPECT_RUN_NONE ? inspect_run_text(st.run) : "");
            } else if (st.error != INSPECT_ERR_NONE) {
                ESP_LOGE(TAG, "%s stopped: %s (point %d, axis %d, axis error %u)", inspect_run_text(st.run),
                         inspect_err_text(st.error), st.point + 1, st.err_axis, st.axis_error);
            } else {
                ESP_LOGI(TAG, "%s %s in %" PRIu32 " ms%s%s", inspect_run_text(st.run), st.done ? "done" : "stopped",
                         st.run_ms, st.verdict ? ": " : "", inspect_verdict_text(st.verdict));
                if (st.done && st.run == INSPECT_RUN_CYCLE && all_points && s_hooks) {
                    s_hooks->finished(s_hooks->ctx, &run_recipe, &st);
                }
            }
        }
        if (error != was_error) {
            report_alarm(&st, &run_machine, &run_recipe, error);
            was_error = error;
        }
        last_state = st.state;
        last_end = esp_timer_get_time(); /* the pause before the next step: its sleep and any hold-up */
    }
}

/* ---- AUTO and MANUAL ---- */

bool inspect_auto(void)
{
    lock();
    const bool on = !s_manual;
    unlock();
    return on;
}

/* Why a run of `point` (-1: all) of the active recipe would be refused, into s_why. Call with the lock held. */
static void recipe_why(int point, const inspect_scale_t *sc)
{
    int bad = -1;
    const char *text = inspect_recipe_check(&s_recipe, &s_machine, point, &bad);
    if (text == NULL) {
        text = inspect_clear_check(&s_recipe, &s_machine, sc->impact_units_per_mm, point, &bad);
    }
    if (text && bad >= 0) {
        snprintf(s_why, sizeof(s_why), "Point %d %s: %s", bad + 1, s_recipe.pt[bad].name, text);
    } else if (text) {
        strlcpy(s_why, text, sizeof(s_why));
    }
}

inspect_err_t inspect_auto_set(bool on, const char **why)
{
    inspect_err_t err = INSPECT_ERR_NONE;
    lock();
    read_inputs();
    s_why[0] = '\0';
    if (why) {
        *why = s_why;
    }
    if (on == !s_manual) {
        unlock();
        return INSPECT_ERR_NONE;
    }
    bool moving = s_seq.st.busy || s_seq.hand;
    bool ready = !s_emg && s_seq.st.state != INSPECT_ST_ERROR && s_in.bus_ok; /* X is known to be off the phone */
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        const inspect_axis_in_t *a = &s_in.ax[role];
        moving = moving || (s_in.bus_ok && a->present && a->busy);
        ready = ready && (!inspect_axis_fitted(&s_machine, role) || (a->present && !a->fault && a->homed));
    }
    if (moving) {
        err = INSPECT_ERR_BUSY;
    } else {
        s_manual = !on;
        if (on && ready) {
            (void)inspect_seq_hold(&s_seq, false, &s_machine); /* held for teaching: the operator takes it out */
        }
    }
    inspect_log_note((uint32_t)(esp_timer_get_time() / 1000), "Mode %s%s%s", on ? "AUTO" : "MANUAL",
                     err != INSPECT_ERR_NONE ? " refused: " : "", err != INSPECT_ERR_NONE ? inspect_err_text(err) : "");
    unlock();
    if (err == INSPECT_ERR_NONE) {
        ESP_LOGI(TAG, "mode %s", on ? "AUTO" : "MANUAL");
    }
    return err;
}

/* ---- Runs ---- */

inspect_err_t inspect_run(const inspect_request_t *rq, const char **why)
{
    inspect_scale_t sc;
    const char *detail = "";
    if (rq->run == INSPECT_RUN_CYCLE && rq->point < 0 && s_manual) {
        if (why) {
            *why = "";
        }
        lock();
        inspect_log_refused(rq, INSPECT_ERR_MANUAL, "", (uint32_t)(esp_timer_get_time() / 1000));
        unlock();
        return INSPECT_ERR_MANUAL;
    }
    if ((rq->run == INSPECT_RUN_CYCLE || rq->run == INSPECT_RUN_DRY || rq->run == INSPECT_RUN_TOUCH ||
         rq->run == INSPECT_RUN_INIT) && s_stop_on) {
        if (why) {
            *why = "";
        }
        lock();
        inspect_log_refused(rq, INSPECT_ERR_STOP_ON, "STOP is on", (uint32_t)(esp_timer_get_time() / 1000));
        unlock();
        return INSPECT_ERR_STOP_ON;
    }
    if ((rq->run == INSPECT_RUN_CYCLE || rq->run == INSPECT_RUN_TOUCH) && s_no_watch) {
        if (why) {
            *why = "";
        }
        lock();
        inspect_log_refused(rq, INSPECT_ERR_NO_WATCH, "the phone sensor sees no phone",
                            (uint32_t)(esp_timer_get_time() / 1000));
        unlock();
        return INSPECT_ERR_NO_WATCH;
    }
    const inspect_err_t hook = rq->run == INSPECT_RUN_CYCLE && rq->point < 0 && s_hooks
                                   ? s_hooks->may_start(s_hooks->ctx, &detail) : INSPECT_ERR_NONE;
    if (hook != INSPECT_ERR_NONE) {
        if (why) {
            *why = detail;
        }
        lock();
        inspect_log_refused(rq, hook, detail, (uint32_t)(esp_timer_get_time() / 1000));
        unlock();
        return hook;
    }
    lock();
    read_inputs();
    make_scale(&sc);
    log_scale_locked();
    inspect_err_t err = s_emg ? INSPECT_ERR_EMERGENCY
                              : rq->run == INSPECT_RUN_CYCLE && rq->point < 0 && s_manual ? INSPECT_ERR_MANUAL
                              : inspect_seq_start(&s_seq, rq, &s_machine, &s_recipe, &sc, &s_in,
                                                  (uint32_t)(esp_timer_get_time() / 1000));
    s_why[0] = '\0';
    if (err == INSPECT_ERR_EMERGENCY) {
        strlcpy(s_why, "Release the emergency stop, then Reset", sizeof(s_why));
    }
    if (err == INSPECT_ERR_RECIPE) {
        recipe_why(rq->point, &sc);
    } else if (err == INSPECT_ERR_SCALE) {
        snprintf(s_why, sizeof(s_why), "Set Unit mm and Distance/Rev of %s in Settings > Servo",
                 s_machine.axis[INSPECT_AX_IMPACT]);
    } else if (err != INSPECT_ERR_NONE && err != INSPECT_ERR_BUS) {
        for (int role = 0; role < INSPECT_AX_COUNT; role++) {
            const inspect_axis_in_t *a = &s_in.ax[role];
            const bool bad = !inspect_axis_fitted(&s_machine, role) ? false
                             : err == INSPECT_ERR_AXIS_MISSING ? !a->present
                             : err == INSPECT_ERR_AXIS_FAULT ? a->fault
                             : err == INSPECT_ERR_AXIS_OFF ? !a->enabled
                             : err == INSPECT_ERR_NOT_HOMED ? !a->homed
                             : err == INSPECT_ERR_BUSY ? a->busy
                             : false;
            if (bad) {
                snprintf(s_why, sizeof(s_why), "Axis %s (%s)", inspect_axis_role_text(role), s_machine.axis[role]);
                break;
            }
        }
    }
    if (err != INSPECT_ERR_NONE) {
        inspect_log_refused(rq, err, s_why, (uint32_t)(esp_timer_get_time() / 1000));
    }
    unlock();
    if (why) {
        *why = s_why;
    }
    return err;
}

void inspect_stop(void)
{
    lock();
    inspect_seq_stop(&s_seq);
    unlock();
}

void inspect_reset(void)
{
    lock();
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (!s_emg) {
        read_inputs();
        inspect_log_note(now_ms, "Reset%s", s_seq.st.state == INSPECT_ST_ERROR ? ": the error is cleared" : "");
        inspect_seq_reset(&s_seq, &s_in);
    } else {
        inspect_log_note(now_ms, "Reset refused: the emergency stop is pressed");
    }
    unlock();
}

void inspect_emergency(bool pressed)
{
    lock();
    const bool was = s_emg;
    s_emg = pressed;
    if (pressed && !was) {
        read_inputs();
        inspect_log_note((uint32_t)(esp_timer_get_time() / 1000), "EMERGENCY STOP pressed");
        inspect_seq_emergency(&s_seq, &s_in);
        for (int role = 0; role < INSPECT_AX_COUNT; role++) {
            (void)axis_cmd(role, ECAT_AXIS_QUICK_STOP, 0, 0, 0, 0); /* quick stop, then servo off */
        }
    }
    unlock();
    if (pressed != was) {
        ESP_LOGW(TAG, "emergency stop %s", pressed ? "PRESSED: axes quick-stopped, servos off" : "released");
    }
}

void inspect_watch_set(bool used, bool present)
{
    lock();
    s_no_watch = used && !present;
    unlock();
}

void inspect_grip_set(const inspect_grip_t *g)
{
    lock();
    s_grip = *g;
    unlock();
}

void inspect_stop_input_set(bool active)
{
    lock();
    s_stop_on = active;
    unlock();
}

esp_err_t inspect_hold(bool on)
{
    lock();
    const bool ok = inspect_seq_hold(&s_seq, on, &s_machine);
    inspect_log_note((uint32_t)(esp_timer_get_time() / 1000), "Hold phone %s%s", on ? "on" : "off",
                     ok ? "" : ": refused, a run is in progress");
    unlock();
    return ok ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t inspect_valve(bool fix, bool on)
{
    lock();
    const bool ok = s_manual && inspect_seq_valve(&s_seq, fix, on);
    inspect_log_note((uint32_t)(esp_timer_get_time() / 1000), "Clamp %d %s%s", fix ? 2 : 1, on ? "on" : "off",
                     ok ? "" : ": refused, AUTO or a run is in progress");
    unlock();
    return ok ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void inspect_view(inspect_view_t *out)
{
    lock();
    out->seq = s_seq.st;
    out->bus_ok = s_in.bus_ok;
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        const inspect_axis_in_t *a = &s_in.ax[role];
        out->ax[role] = (inspect_axis_view_t){
            .fitted = inspect_axis_fitted(&s_machine, role),
            .present = a->present, .enabled = a->enabled, .homed = a->homed, .busy = a->busy, .fault = a->fault,
            .pos = a->pos,
        };
        memcpy(out->ax[role].name, s_machine.axis[role], sizeof(out->ax[role].name));
    }
    out->force_ok = s_in.force_ok;
    out->force_gf = s_in.force_gf;
    out->slot = s_slot;
    out->emergency = s_emg;
    out->no_watch = s_no_watch;
    out->manual = s_manual;
    out->stop_on = s_stop_on;
    out->held = inspect_seq_held(&s_seq, &s_machine, &s_in);
    const inspect_guard_in_t gi = guard_in();
    out->touching = inspect_guard_touching(&gi);
    out->guard_why = s_guard_why;
    out->guard_stops = s_guard_stops;
    unlock();
}

bool inspect_curve(int point, inspect_curve_t *out)
{
    if (point < 0 || point >= INSPECT_MAX_POINTS) {
        return false;
    }
    lock();
    *out = s_seq.curve[point];
    unlock();
    return true;
}

void inspect_hooks_register(const inspect_hooks_t *hooks)
{
    s_hooks = hooks;
}

void inspect_force_register(const inspect_force_source_t *src)
{
    lock();
    s_has_force = src != NULL;
    if (src) {
        s_force = *src;
    }
    unlock();
}

/* ---- Stored data ---- */

static void recipe_key(uint8_t slot, char *key, size_t len)
{
    snprintf(key, len, "insp_r%u", (unsigned)slot);
}

static void rate_key(uint8_t slot, char *key, size_t len)
{
    snprintf(key, len, KEY_RATE "%u", (unsigned)slot);
}

/* The press of an older version: its measuring speed, contact force, dwell and repeats; Click with the
 * customer's values (the press distance and the limit force were for the zones). */
static void press_from_old(inspect_press_t *q, float press_mm_s, float contact_gf, uint16_t dwell_ms, uint8_t repeat)
{
    inspect_press_defaults(q);
    q->press_mm_s = press_mm_s;
    q->contact_gf = contact_gf;
    q->dwell_ms = dwell_ms;
    q->repeat = repeat;
}

/* Version 6: the same press, without the range of A (not judged) */
static void recipe_from_v6(const recipe_blob_v6_t *o, inspect_recipe_t *r)
{
    inspect_recipe_init(r, NULL);
    memcpy(r->name, o->name, sizeof(r->name));
    r->n_points = o->n_points > INSPECT_MAX_POINTS ? INSPECT_MAX_POINTS : o->n_points;
    for (int i = 0; i < r->n_points; i++) {
        const point_v6_t *a = &o->pt[i];
        inspect_point_t *b = &r->pt[i];
        memcpy(b->name, a->name, sizeof(b->name));
        b->enabled = a->enabled;
        memcpy(b->pos, a->pos, sizeof(b->pos));
        memset(&b->press, 0, sizeof(b->press));
        memcpy(&b->press, a->press, sizeof(a->press));
    }
}

/* Versions 5 and 4 (zones) */
static void recipe_from_v5(const recipe_blob_v5_t *o, inspect_recipe_t *r)
{
    inspect_recipe_init(r, NULL);
    memcpy(r->name, o->name, sizeof(r->name));
    r->n_points = o->n_points > INSPECT_MAX_POINTS ? INSPECT_MAX_POINTS : o->n_points;
    for (int i = 0; i < r->n_points; i++) {
        const point_v5_t *a = &o->pt[i];
        inspect_point_t *b = &r->pt[i];
        memcpy(b->name, a->name, sizeof(b->name));
        b->enabled = a->enabled;
        memcpy(b->pos, a->pos, sizeof(b->pos));
        press_from_old(&b->press, a->press.press_mm_s, a->press.contact_gf, a->press.dwell_ms, a->press.repeat);
    }
}

/* Version 3 (three check positions) */
static void recipe_from_v3(const recipe_blob_v3_t *o, inspect_recipe_t *r)
{
    inspect_recipe_init(r, NULL);
    memcpy(r->name, o->name, sizeof(r->name));
    r->n_points = o->n_points > INSPECT_MAX_POINTS ? INSPECT_MAX_POINTS : o->n_points;
    for (int i = 0; i < r->n_points; i++) {
        const point_v3_t *a = &o->pt[i];
        inspect_point_t *b = &r->pt[i];
        memcpy(b->name, a->name, sizeof(b->name));
        b->enabled = a->enabled;
        memcpy(b->pos, a->pos, sizeof(b->pos));
        press_from_old(&b->press, a->press.press_mm_s, a->press.contact_gf, a->press.dwell_ms, a->press.repeat);
    }
}

/* Version 2 (a taught End) */
static void recipe_from_v2(const recipe_blob_v2_t *o, inspect_recipe_t *r)
{
    inspect_recipe_init(r, NULL);
    memcpy(r->name, o->name, sizeof(r->name));
    r->n_points = o->n_points > INSPECT_MAX_POINTS ? INSPECT_MAX_POINTS : o->n_points;
    for (int i = 0; i < r->n_points; i++) {
        const point_v2_t *a = &o->pt[i];
        inspect_point_t *b = &r->pt[i];
        memcpy(b->name, a->name, sizeof(b->name));
        b->enabled = a->enabled;
        memcpy(b->pos, a->pos, sizeof(b->pos));
        press_from_old(&b->press, a->press_mm_s, a->contact_gf, a->dwell_ms, a->repeat);
    }
}

/* Version 1: the old standby becomes Start, it has to be taught again. */
static void recipe_from_v1(const recipe_blob_v1_t *o, inspect_recipe_t *r)
{
    inspect_recipe_init(r, NULL);
    memcpy(r->name, o->name, sizeof(r->name));
    r->n_points = o->n_points > INSPECT_MAX_POINTS ? INSPECT_MAX_POINTS : o->n_points;
    for (int i = 0; i < r->n_points; i++) {
        const point_v1_t *a = &o->pt[i];
        inspect_point_t *b = &r->pt[i];
        memcpy(b->name, a->name, sizeof(b->name));
        b->enabled = a->enabled;
        memcpy(b->pos, a->pos, sizeof(b->pos));
        press_from_old(&b->press, a->press_mm_s, a->contact_gf, a->dwell_ms, a->repeat);
    }
}

/* Call with the lock held. */
static void recipe_load_locked(uint8_t slot)
{
    char key[16];
    recipe_key(slot, key, sizeof(key));
    if (machine_store_load(key, &s_blob, sizeof(s_blob)) == ESP_OK && s_blob.version == RECIPE_VERSION) {
        inspect_recipe_from_v7(&s_blob.r, &s_recipe);
        rate_blob_t rb;
        rate_key(slot, key, sizeof(key));
        if (machine_store_load(key, &rb, sizeof(rb)) == ESP_OK && rb.version == RATE_VERSION &&
            rb.n_points == s_recipe.n_points) {
            for (int i = 0; i < INSPECT_MAX_POINTS; i++) {
                s_recipe.pt[i].press.click_max_pct = rb.max_pct[i];
            }
        }
        inspect_recipe_sanitize(&s_recipe);
    } else if (machine_store_load(key, &s_blob_v6, sizeof(s_blob_v6)) == ESP_OK && s_blob_v6.version == 6) {
        recipe_from_v6(&s_blob_v6, &s_recipe);
        inspect_recipe_sanitize(&s_recipe);
        ESP_LOGW(TAG, "recipe %u converted from version 6: click ratio now OK at %.0f %% or above, Max Force not "
                 "judged until Volume / Power key is set per point", (unsigned)slot + 1,
                 s_recipe.n_points ? (double)s_recipe.pt[0].press.click_min_pct : (double)INSPECT_CLICK_MIN_PCT);
    } else if (machine_store_load(key, &s_blob_v5, sizeof(s_blob_v5)) == ESP_OK &&
               (s_blob_v5.version == 5 || s_blob_v5.version == 4)) {
        recipe_from_v5(&s_blob_v5, &s_recipe);
        inspect_recipe_sanitize(&s_recipe);
        ESP_LOGW(TAG, "recipe %u converted from version %u: every point Click with the customer's values, "
                 "the zones and their limits dropped", (unsigned)slot + 1, (unsigned)s_blob_v5.version);
    } else if (machine_store_load(key, &s_blob_v3, sizeof(s_blob_v3)) == ESP_OK && s_blob_v3.version == 3) {
        recipe_from_v3(&s_blob_v3, &s_recipe);
        inspect_recipe_sanitize(&s_recipe);
        ESP_LOGW(TAG, "recipe %u converted from version 3: every point Click with the customer's values",
                 (unsigned)slot + 1);
    } else if (machine_store_load(key, &s_blob_v2, sizeof(s_blob_v2)) == ESP_OK && s_blob_v2.version == 2) {
        recipe_from_v2(&s_blob_v2, &s_recipe);
        inspect_recipe_sanitize(&s_recipe);
        ESP_LOGW(TAG, "recipe %u converted from version 2: every point Click with the customer's values",
                 (unsigned)slot + 1);
    } else if (machine_store_load(key, &s_blob_v1, sizeof(s_blob_v1)) == ESP_OK && s_blob_v1.version == 1) {
        recipe_from_v1(&s_blob_v1, &s_recipe);
        inspect_recipe_sanitize(&s_recipe);
        ESP_LOGW(TAG, "recipe %u converted from version 1: teach Start of every point", (unsigned)slot + 1);
    } else {
        /* nothing stored: the 12 points of the phone frame, to be taught (user, 2026-12-27) */
        char name[INSPECT_NAME_LEN];
        if (slot == 0) {
            snprintf(name, sizeof(name), "Phone Frame");
        } else {
            snprintf(name, sizeof(name), "Phone Frame %u", (unsigned)slot + 1);
        }
        inspect_recipe_phone(&s_recipe, name);
    }
}

static esp_err_t machine_save_locked(void)
{
    machine_blob_t b = {.version = MACHINE_VERSION, .slot = s_slot};
    memcpy(b.m, &s_machine, sizeof(b.m));
    const search_blob_t sb = {.version = SEARCH_VERSION, .search_mm = s_machine.search_mm};
    const clear_blob_t cb = {.version = CLEAR_VERSION, .use_clear = s_machine.use_clear, .use_near = s_machine.use_near,
                             .clear_impact = s_machine.clear_impact, .near_impact = s_machine.near_impact};
    const esp_err_t err = machine_store_save(KEY_MACHINE, &b, sizeof(b));
    const esp_err_t err2 = machine_store_save(KEY_SEARCH, &sb, sizeof(sb));
    const esp_err_t err3 = machine_store_save(KEY_CLEAR, &cb, sizeof(cb));
    return err != ESP_OK ? err : err2 != ESP_OK ? err2 : err3;
}

void inspect_recipe_get(inspect_recipe_t *out)
{
    lock();
    *out = s_recipe;
    unlock();
}

esp_err_t inspect_recipe_put(const inspect_recipe_t *r)
{
    char key[16];
    lock();
    s_recipe = *r;
    inspect_recipe_sanitize(&s_recipe);
    memset(&s_blob, 0, sizeof(s_blob));
    s_blob.version = RECIPE_VERSION;
    inspect_recipe_to_v7(&s_recipe, &s_blob.r);
    recipe_key(s_slot, key, sizeof(key));
    const esp_err_t err = machine_store_save(key, &s_blob, sizeof(s_blob));
    rate_blob_t rb = {.version = RATE_VERSION, .n_points = s_recipe.n_points};
    for (int i = 0; i < INSPECT_MAX_POINTS; i++) {
        rb.max_pct[i] = s_recipe.pt[i].press.click_max_pct;
    }
    rate_key(s_slot, key, sizeof(key));
    const esp_err_t err2 = machine_store_save(key, &rb, sizeof(rb));
    unlock();
    return err != ESP_OK ? err : err2;
}

esp_err_t inspect_recipe_select(uint8_t slot)
{
    if (slot >= INSPECT_RECIPE_SLOTS) {
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    if (s_seq.st.busy) {
        unlock();
        return ESP_ERR_INVALID_STATE;
    }
    s_slot = slot;
    recipe_load_locked(slot);
    const esp_err_t err = machine_save_locked();
    unlock();
    return err;
}

void inspect_machine_get(inspect_machine_t *out)
{
    lock();
    *out = s_machine;
    unlock();
}

esp_err_t inspect_machine_put(const inspect_machine_t *m)
{
    lock();
    s_machine = *m;
    inspect_machine_sanitize(&s_machine);
    const esp_err_t err = machine_save_locked();
    unlock();
    return err;
}

esp_err_t inspect_start(void)
{
    static const inspect_port_t port = {
        .enable = p_enable, .clear = p_clear, .home = p_home, .move = p_move, .stop = p_stop, .tare = p_tare,
    };
    if (s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    s_started = true;
    inspect_log_init();
    lock();
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        s_idx[role] = -1;
    }
    machine_blob_t b;
    machine_blob_v4_t o4;
    machine_blob_v2_t o;
    inspect_machine_t d;
    inspect_machine_defaults(&d);
    if (machine_store_load(KEY_MACHINE, &b, sizeof(b)) == ESP_OK && b.version == MACHINE_VERSION &&
        b.slot < INSPECT_RECIPE_SLOTS) {
        s_machine = d;
        memcpy(&s_machine, b.m, sizeof(b.m));
        s_slot = b.slot;
        inspect_machine_sanitize(&s_machine);
    } else if (machine_store_load(KEY_MACHINE, &o4, sizeof(o4)) == ESP_OK && (o4.version == 3 || o4.version == 4) &&
               o4.slot < INSPECT_RECIPE_SLOTS) {
        s_machine = d;
        memcpy(&s_machine, o4.m, sizeof(o4.m));
        if (o4.version == 3) {
            s_machine.fix_ms = d.fix_ms;
        }
        s_slot = o4.slot;
        inspect_machine_sanitize(&s_machine);
        ESP_LOGW(TAG, "machine setup converted from version %u: the clamp is not used (fix only)",
                 (unsigned)o4.version);
    } else if (machine_store_load(KEY_MACHINE, &o, sizeof(o)) == ESP_OK && (o.version == 1 || o.version == 2) &&
               o.slot < INSPECT_RECIPE_SLOTS) {
        /* Same fields in front; version 1 has release_mm where approach_mm is now. */
        s_machine = d;
        memcpy(&s_machine, o.m, sizeof(o.m));
        if (o.version == 1) {
            s_machine.approach_mm = d.approach_mm;
        }
        s_slot = o.slot;
        inspect_machine_sanitize(&s_machine);
    } else {
        inspect_machine_defaults(&s_machine);
        s_slot = 0;
    }
    search_blob_t sb;
    if (machine_store_load(KEY_SEARCH, &sb, sizeof(sb)) == ESP_OK && sb.version == SEARCH_VERSION) {
        s_machine.search_mm = sb.search_mm;
        inspect_machine_sanitize(&s_machine);
    }
    clear_blob_t cb;
    if (machine_store_load(KEY_CLEAR, &cb, sizeof(cb)) == ESP_OK && cb.version == CLEAR_VERSION) {
        s_machine.use_clear = cb.use_clear;
        s_machine.use_near = cb.use_near;
        s_machine.clear_impact = cb.clear_impact;
        s_machine.near_impact = cb.near_impact;
    } else { /* not taught: Impact backs off to safe between the points */
        s_machine.use_clear = 0;
        s_machine.use_near = 0;
        s_machine.clear_impact = s_machine.safe_impact;
        s_machine.near_impact = s_machine.safe_impact;
    }
    inspect_machine_sanitize(&s_machine);
    recipe_load_locked(s_slot);
    inspect_seq_init(&s_seq, &port);
    inspect_seq_set_trace(&s_seq, s_trace, TRACE_CAP);
    ESP_LOGI(TAG, "recipe %u \"%s\": %u point(s); axes X=%s Y=%s A=%s", (unsigned)s_slot + 1, s_recipe.name,
             s_recipe.n_points, s_machine.axis[INSPECT_AX_IMPACT], s_machine.axis[INSPECT_AX_Y],
             inspect_axis_fitted(&s_machine, INSPECT_AX_A) ? s_machine.axis[INSPECT_AX_A] : "none");
    unlock();

    if (xTaskCreatePinnedToCore(inspect_task, "inspect", TASK_STACK, NULL, TASK_PRIO, NULL, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
#if CONFIG_APP_ECAT_CONSOLE
    return inspect_console_register();
#else
    return ESP_OK;
#endif
}
