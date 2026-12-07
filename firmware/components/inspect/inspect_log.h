/*
 * Run log: what every run (Test, cycle, dry run, go-to, homing) did, step by step, as text in a
 * ring in PSRAM; the console prints it with 'insp log'. Kept until the next start-up.
 *
 * Per run: the recipe and machine values it ran with, every state with the time and the axis
 * positions and force, every axis move (with the drive's set-point handshake timing), the force
 * before and after each tare, the result of each point, and on a failure the state it happened in,
 * the axes' targets and statuswords and the last steps before it (a black box, 2 ms per step).
 *
 * The inspection task calls inspect_log_step() after every step, with the inspect lock held; the
 * other writers also hold that lock. Printing takes a lock of its own for short copies only.
 */

#pragma once

#include <stdint.h>
#include "ecat_axis.h"
#include "inspect_seq.h"

void inspect_log_init(void);

/** Units of the positions in the log: drive units per mm, deg or rev, and that unit, per role. */
void inspect_log_scale(int role, double units_per_pos, const char *unit);

/** After every step of the sequence: follows the run and writes what changed. Empties s->hist. */
void inspect_log_step(inspect_seq_t *s, const inspect_in_t *in, const ecat_axes_status_t *ax,
                      const int idx[INSPECT_AX_COUNT], uint32_t now_ms);

#define INSPECT_LOG_SLOW_US 10000 /*!< A step of the sequence longer than this is written down ... */
#define INSPECT_LOG_GAP_US  12000 /*!< ... and so is a pause between two steps longer than this */

/**
 * After inspect_log_step(), during a run: a slow step (`step_us`, the sequence alone: a move it sent
 * waits that long for the axis layer) or a long pause before it (`gap_us`, from the end of the step
 * before: the task was held up, by another task or the lock). Writes nothing below the limits above.
 */
void inspect_log_timing(uint32_t now_ms, uint32_t step_us, uint32_t gap_us);

/** A start that was refused, and why. */
void inspect_log_refused(const inspect_request_t *rq, uint8_t err, const char *why, uint32_t now_ms);

/** A line between runs (Reset, hold by hand), printf style, without the newline. */
void inspect_log_note(uint32_t now_ms, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/** Print the last `entries` entries (runs and refused starts) to stdout; 0: all that are kept. */
void inspect_log_print(int entries);

void inspect_log_clear(void);
