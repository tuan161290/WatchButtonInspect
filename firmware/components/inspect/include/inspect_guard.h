/*
 * Guard of the jog in MANUAL (user 2026-12-27: a hand on X pressed the probe into the phone as hard as the
 * servo could, and Y could be moved with the probe still on a key). Portable C, also built on the PC by
 * firmware/test. While no run is in progress:
 *   - inspect_guard_ask() is asked before a move by hand starts: it refuses Y while the probe touches, and X
 *     further in except in small steps, and gives the highest speed;
 *   - inspect_guard_step() watches every step of the task while an axis moves and says which one to stop: X
 *     when it touches, or at the limit force; Y when the force changes as in a collision.
 * "Touches" is a force of INSPECT_GUARD_TOUCH_GF since the last zeroing: homing zeroes it with X at Ready, and
 * the Manual page has a button for it. X at or behind Ready cannot touch, whatever the force says, so a zero
 * that drifted never locks Y there. Without a force reading X may still go in, slowly.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "inspect_seq.h"

#ifdef __cplusplus
extern "C" {
#endif

#define INSPECT_GUARD_TOUCH_GF   20.0f  /*!< The probe touches */
#define INSPECT_GUARD_LIMIT_GF   600.0f /*!< X goes no further in by hand (the keys click below 410 gf) */
#define INSPECT_GUARD_STEP_MM    0.1    /*!< Largest step of X further in while it touches */
#define INSPECT_GUARD_IN_MM_S    5.0f   /*!< X towards the phone: it touches at about 0.1 mm past the key */
#define INSPECT_GUARD_SLOW_MM_S  1.0f   /*!< The same while it touches, or without a force reading */
#define INSPECT_GUARD_HOLD_MS    400    /*!< After a stop: a jog button still held (it repeats its command)
                                             must not start X again */

typedef enum {
    INSPECT_JOG_OK,
    INSPECT_JOG_TOUCHING,   /*!< X further in while it touches: only steps of INSPECT_GUARD_STEP_MM */
    INSPECT_JOG_LIMIT,      /*!< X further in at the limit force */
    INSPECT_JOG_Y_LOCKED,   /*!< Y (or A) while the probe touches */
    INSPECT_JOG_Y_HIT,      /*!< inspect_guard_step() only: Y stopped by a force on the probe */
} inspect_jog_t;

typedef struct {
    bool force_ok;
    float force_gf;
    float collision_gf;     /*!< inspect_machine_t.collision_gf */
    bool impact_homed;
    int32_t impact;         /*!< Position, drive units */
    int32_t safe_impact;
    int8_t impact_dir;
    double units_per_mm;    /*!< Of Impact; 0: unknown (then no step further in while it touches) */
} inspect_guard_in_t;

/** The probe is on something: a force of INSPECT_GUARD_TOUCH_GF, with X not at or behind Ready. */
bool inspect_guard_touching(const inspect_guard_in_t *in);

/**
 * May axis `role` be moved by hand?
 * @param travel   drive units, signed; INFINITY or -INFINITY: until the button is released
 * @param max_mm_s highest speed of the move, 0: no limit; may be NULL
 */
inspect_jog_t inspect_guard_ask(const inspect_guard_in_t *in, int role, double travel, float *max_mm_s);

typedef struct {
    bool busy[INSPECT_AX_COUNT];
    bool stopped[INSPECT_AX_COUNT]; /*!< This motion was stopped by the guard */
    int8_t sdir[INSPECT_AX_COUNT];  /*!< The way it went then; going on that way it is stopped again: the axis
                                         layer takes a jog command while it still slows down */
    int32_t spos[INSPECT_AX_COUNT];
    float gf0[INSPECT_AX_COUNT];    /*!< Force when the motion started */
    int32_t pos0[INSPECT_AX_COUNT];
    bool held;                      /*!< X was stopped by the guard at t_held */
    uint32_t t_held;
} inspect_guard_t;

/**
 * One step of the watch, while no run is in progress (a run has its own: call with ax NULL then).
 * @param why INSPECT_JOG_TOUCHING, _LIMIT or _Y_HIT when an axis must stop; may be NULL
 * @return the roles to stop, bit (1 << role). `why` stays INSPECT_JOG_OK when only a motion stopped before is
 *         stopped again
 */
unsigned inspect_guard_step(inspect_guard_t *g, const inspect_guard_in_t *in, const inspect_axis_in_t *ax,
                            uint32_t now_ms, inspect_jog_t *why);

#ifdef __cplusplus
}
#endif
