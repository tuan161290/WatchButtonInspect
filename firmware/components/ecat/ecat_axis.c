/*
 * CiA402 axis control in the cyclic task (ecat_axis.h).
 *
 * Every cycle, after the process data exchange: read the drive inputs, take queued commands,
 * advance each axis' job, and write the outputs for the next frame. Nothing here allocates,
 * logs or blocks (core 1 rules, CLAUDE.md); logging happens in bind/unbind only.
 *
 * Handshakes follow CiA402 and the traps the PGM project hit (docs/REFERENCE_PGM.md 3.3):
 *   - enable: Shutdown 0x06 -> Switch on 0x07 -> Enable operation 0x0F, driven by the statusword;
 *   - PP: 0x607A first, then controlword bit 4 up until statusword bit 12 (set-point acknowledge),
 *     bit 4 down, and only then trust bit 10 (target reached), which may still be set from before:
 *     even after the handshake the CL3B kept it a few ms (a press ended "done" 0.9 mm from its
 *     target), so the bit counts once it was seen low after the acknowledge, or ECAT_TR_STALE_MS
 *     after it (a move to where the axis stands never clears it);
 *   - HM: bit 4 starts homing; bit 12 = attained, bit 13 = error. A stale "attained" is ignored
 *     until bit 12 was seen low or HOMING_SETTLE_US has passed;
 *   - halt (bit 8) stops PP/PV/HM with the profile deceleration and stays set until the next
 *     motion, so a halted move is never resumed by clearing it.
 */

#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <string.h>
#include "ecat_axis.h"
#include "ecat_drive.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "soem/soem.h"

static const char *TAG = "ecat_axis";

#define CMD_QUEUE_LEN      16
#define CMDS_PER_CYCLE     4
#define BUS_ERR_CYCLES     3          /* consecutive WKC errors before every axis is switched off */
#define ENABLE_TIMEOUT_US  2000000
#define RESET_PULSE_US     20000
#define RESET_TIMEOUT_US   1000000
#define MODE_TIMEOUT_US    200000
#define ACK_TIMEOUT_US     200000
#define STOP_MIN_US        10000
#define STOP_TIMEOUT_US    5000000
#define QSTOP_TIMEOUT_US   3000000
#define HOMING_TIMEOUT_US  120000000LL
#define HOMING_SETTLE_US   500000

#define SW_TARGET_REACHED  (1u << 10)
#define SW_BIT12           (1u << 12) /* PP: set-point acknowledge; HM: homing attained */
#define SW_BIT13           (1u << 13) /* HM: homing error */

#define CW_DISABLE_VOLTAGE 0x0000
#define CW_QUICK_STOP      0x0002
#define CW_SHUTDOWN        0x0006
#define CW_SWITCH_ON       0x0007
#define CW_ENABLE_OP       0x000F
#define CW_BIT4            (1u << 4) /* PP: new set-point; HM: start homing */
#define CW_BIT5            (1u << 5) /* PP: change set immediately */
#define CW_FAULT_RESET     (1u << 7)
#define CW_HALT            (1u << 8)

#define MODE_PP  1
#define MODE_PV  3
#define MODE_HM  6

typedef struct {
    ecat_axis_status_t st;    /* published part */
    ecat_drive_out_t *out;    /* NULL if the layout is not the expected one */
    const ecat_drive_in_t *in;
    bool has_vendor_error;
    volatile bool blocked;
    bool power;               /* operator wants Operation enabled */
    bool halt;
    bool setpoint;            /* controlword bit 4 */
    bool saw_bit12_low;
    bool saw_tr_low;          /* PP: "target reached" seen low since the set-point was acknowledged */
    int64_t t_cmd;            /* PP: when the move was taken */
    int64_t t_ack;            /* PP: when the drive acknowledged the set-point */
    uint8_t phase;
    int64_t t_phase;
    int64_t jog_deadline;
    int8_t mode;
    int32_t tpos;
    int32_t tvel;
    uint32_t pvel, pacc, pdec;
} axis_t;

/* The axis with the panel's holding brake (ecat_axis.h), NULL without one */
#if defined(CONFIG_PANEL_BRAKE_OUT) && CONFIG_PANEL_BRAKE_OUT >= 0 && defined(CONFIG_PANEL_BRAKE_AXIS)
#define BRAKE_AXIS CONFIG_PANEL_BRAKE_AXIS
#else
#define BRAKE_AXIS NULL
#endif

static axis_t s_ax[ECAT_MAX_AXES];
static uint8_t s_n;
static bool s_in_op;
static volatile bool s_testing; /* ecat_axis_selftest() owns the axes */
static bool s_bus_ok = true;
static uint8_t s_wkc_bad;
static volatile bool s_shutdown;
static int64_t s_now; /* time of the cycle being run, for the move diagnostics */
static QueueHandle_t s_q;
static uint32_t s_cycle_us = 1000;

/* Status snapshot, seqlock: one writer (cyclic task), readers on core 0. */
static atomic_uint s_seq;
static ecat_axes_status_t s_snap;

/* ---- Helpers ---- */

static uint8_t cia_state(uint16_t sw)
{
    if ((sw & 0x4F) == 0x40) {
        return ECAT_CIA_SWITCH_ON_DISABLED;
    }
    if ((sw & 0x4F) == 0x0F) {
        return ECAT_CIA_FAULT_REACTION;
    }
    if ((sw & 0x4F) == 0x08) {
        return ECAT_CIA_FAULT;
    }
    switch (sw & 0x6F) {
    case 0x21:
        return ECAT_CIA_READY;
    case 0x23:
        return ECAT_CIA_SWITCHED_ON;
    case 0x27:
        return ECAT_CIA_OP_ENABLED;
    case 0x07:
        return ECAT_CIA_QUICK_STOP;
    default:
        return ECAT_CIA_NOT_READY;
    }
}

static bool in_fault(uint8_t st)
{
    return st == ECAT_CIA_FAULT || st == ECAT_CIA_FAULT_REACTION;
}

static bool is_motion(uint8_t job)
{
    return job == ECAT_JOB_MOVING || job == ECAT_JOB_JOGGING || job == ECAT_JOB_HOMING;
}

static int32_t sat32(int64_t v)
{
    return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (int32_t)v;
}

static uint32_t us_since(int64_t t)
{
    const int64_t d = s_now - t;
    return d <= 0 ? 0u : d > (int64_t)UINT32_MAX ? UINT32_MAX : (uint32_t)d;
}

/* The running PP move ends `how` (its diagnostics only). */
static void move_close(axis_t *a, uint8_t how)
{
    ecat_move_diag_t *m = &a->st.move;
    if (a->st.job != ECAT_JOB_MOVING || m->end != ECAT_MOVE_RUNNING) {
        return;
    }
    m->end = how;
    m->sw_end = a->st.statusword;
    m->end_pos = a->st.position;
    m->done_us = us_since(a->t_cmd);
}

static void start_job(axis_t *a, uint8_t job, int64_t now)
{
    move_close(a, ECAT_MOVE_HALTED);
    a->st.job = job;
    a->phase = 0;
    a->t_phase = now;
}

static void next_phase(axis_t *a, int64_t now)
{
    a->phase++;
    a->t_phase = now;
}

static void end_job(axis_t *a, uint8_t err)
{
    move_close(a, err != ECAT_AXERR_NONE ? ECAT_MOVE_FAILED : ECAT_MOVE_REACHED);
    a->st.job = ECAT_JOB_IDLE;
    a->phase = 0;
    a->setpoint = false;
    a->st.error = err;
}

/* Stop at once: halt, no new set-point, servo stays as it is. */
static void halt_now(axis_t *a, int64_t now, uint8_t err)
{
    move_close(a, err != ECAT_AXERR_NONE ? ECAT_MOVE_FAILED : ECAT_MOVE_HALTED);
    a->halt = true;
    a->tvel = 0;
    a->setpoint = false;
    start_job(a, ECAT_JOB_STOPPING, now);
    a->st.error = err;
}

static void switch_off(axis_t *a, uint8_t err)
{
    move_close(a, ECAT_MOVE_FAILED);
    a->power = false;
    a->halt = false;
    end_job(a, err);
}

/* The brake axis with its servo holding: a servo off must wait for the brake (ecat_axis.h). */
static bool brake_holds(const axis_t *a, uint8_t st)
{
    return a->st.brake && a->power && st == ECAT_CIA_OP_ENABLED;
}

/* Brake axis: hold still with the servo on while the panel closes the brake, then switch off
 * (job BRAKING). Used by servo off, quick stop, STOP while switching on and leaving OP. */
static void brake_hold(axis_t *a, int64_t now)
{
    if (a->st.job == ECAT_JOB_BRAKING) {
        return;
    }
    move_close(a, ECAT_MOVE_HALTED);
    a->halt = true;
    a->tvel = 0;
    a->setpoint = false;
    start_job(a, ECAT_JOB_BRAKING, now);
}

static void set_profile(axis_t *a, const ecat_axis_cmd_t *c)
{
    a->pvel = c->velocity ? c->velocity : 1;
    /* A zero ramp would make PP/PV never move: default to 0.2 s from standstill. */
    const uint64_t ramp = (uint64_t)a->pvel * 5u;
    a->pacc = c->accel ? c->accel : (ramp > UINT32_MAX ? UINT32_MAX : (uint32_t)ramp);
    a->pdec = c->decel ? c->decel : a->pacc;
}

/* A jog released a moment ago is still decelerating: pressing again resumes it. */
static bool jog_can_resume(const axis_t *a)
{
    return a->st.job == ECAT_JOB_JOGGING || (a->st.job == ECAT_JOB_STOPPING && a->mode == MODE_PV);
}

/* ---- Commands ---- */

static void apply_cmd(axis_t *a, const ecat_axis_cmd_t *c, int64_t now)
{
    const uint8_t st = a->st.cia_state;
    const bool enabled = st == ECAT_CIA_OP_ENABLED;
    const bool motion_cmd = c->code == ECAT_AXIS_JOG || c->code == ECAT_AXIS_MOVE_ABS ||
                            c->code == ECAT_AXIS_MOVE_REL || c->code == ECAT_AXIS_HOME;

    if (c->code == ECAT_AXIS_SET_SCALE) {
        if (c->velocity) {
            a->st.units_per_rev = c->velocity; /* display only: the axis logic works in drive units */
        }
        return;
    }
    if (!a->st.available && c->code != ECAT_AXIS_DISABLE) {
        a->st.error = ECAT_AXERR_UNAVAILABLE;
        return;
    }
    if (!s_bus_ok && (c->code == ECAT_AXIS_ENABLE || motion_cmd)) {
        a->st.error = ECAT_AXERR_BUS;
        return;
    }
    if (motion_cmd && !(c->code == ECAT_AXIS_JOG && c->dir == 0)) {
        if (!enabled || !a->power || a->st.job == ECAT_JOB_ENABLING) {
            a->st.error = ECAT_AXERR_NOT_ENABLED;
            return;
        }
        if (a->st.job != ECAT_JOB_IDLE && !(c->code == ECAT_AXIS_JOG && jog_can_resume(a))) {
            a->st.error = ECAT_AXERR_BUSY;
            return;
        }
    }

    switch (c->code) {
    case ECAT_AXIS_ENABLE:
        if (in_fault(st)) {
            a->st.error = ECAT_AXERR_FAULT;
            break;
        }
        if (!(a->power && enabled) || a->st.job == ECAT_JOB_BRAKING) {
            /* During BRAKING the drive is still on with its old PP target: halt stays set, so it
             * does not resume that move; the next move sends a new set-point. */
            a->halt = a->st.job == ECAT_JOB_BRAKING && a->power && enabled;
            a->power = true;
            start_job(a, ECAT_JOB_ENABLING, now); /* during BRAKING: waits for the brake again */
        }
        a->st.error = ECAT_AXERR_NONE;
        break;
    case ECAT_AXIS_DISABLE:
        if (brake_holds(a, st)) {
            brake_hold(a, now); /* hold still while the brake closes, then switch off (ecat_axis.h) */
            a->st.error = ECAT_AXERR_NONE;
        } else {
            switch_off(a, ECAT_AXERR_NONE);
        }
        break;
    case ECAT_AXIS_RESET:
        a->st.error = ECAT_AXERR_NONE;
        if (!in_fault(st)) {
            break; /* no drive fault: only the last error is cleared, the servo stays as it is */
        }
        a->power = false;
        a->halt = false;
        start_job(a, ECAT_JOB_RESETTING, now);
        break;
    case ECAT_AXIS_STOP:
        if (is_motion(a->st.job)) {
            halt_now(a, now, ECAT_AXERR_NONE);
        } else if (a->st.job == ECAT_JOB_ENABLING && brake_holds(a, st)) {
            brake_hold(a, now); /* the brake may be open already */
        } else if (a->st.job == ECAT_JOB_ENABLING) {
            switch_off(a, ECAT_AXERR_NONE);
        }
        break;
    case ECAT_AXIS_QUICK_STOP:
        if (brake_holds(a, st)) {
            /* EMG: a CiA quick stop would let the drive drop the axis before its brake grips */
            brake_hold(a, now);
            a->st.error = ECAT_AXERR_NONE;
        } else if (enabled) {
            a->setpoint = false;
            start_job(a, ECAT_JOB_QUICK_STOP, now);
            a->st.error = ECAT_AXERR_NONE;
        } else {
            switch_off(a, ECAT_AXERR_NONE);
        }
        break;
    case ECAT_AXIS_JOG:
        if (c->dir == 0) {
            if (a->st.job == ECAT_JOB_JOGGING) {
                halt_now(a, now, ECAT_AXERR_NONE);
            }
            break;
        }
        set_profile(a, c);
        a->tvel = c->dir > 0 ? sat32(a->pvel) : -sat32(a->pvel);
        a->jog_deadline = now + (int64_t)ECAT_JOG_DEADMAN_MS * 1000;
        a->halt = false;
        if (a->st.job != ECAT_JOB_JOGGING) {
            a->mode = MODE_PV;
            a->halt = false;
            a->setpoint = false;
            start_job(a, ECAT_JOB_JOGGING, now);
            a->st.error = ECAT_AXERR_NONE;
        }
        break;
    case ECAT_AXIS_MOVE_ABS:
    case ECAT_AXIS_MOVE_REL:
        set_profile(a, c);
        a->tpos = c->code == ECAT_AXIS_MOVE_ABS ? c->position : sat32((int64_t)a->st.position + c->position);
        a->st.target = a->tpos;
        a->mode = MODE_PP;
        a->halt = false;
        a->setpoint = false;
        start_job(a, ECAT_JOB_MOVING, now);
        a->st.error = ECAT_AXERR_NONE;
        a->t_cmd = now;
        a->t_ack = now;
        a->saw_tr_low = false;
        a->st.move = (ecat_move_diag_t){.n = a->st.move.n + 1, .end = ECAT_MOVE_RUNNING, .from = a->st.position,
                                        .target = a->tpos, .tr_low_us = UINT32_MAX};
        break;
    case ECAT_AXIS_HOME:
        a->mode = MODE_HM;
        a->halt = false;
        a->setpoint = false;
        a->saw_bit12_low = false;
        a->st.homed = false;
        start_job(a, ECAT_JOB_HOMING, now);
        a->st.error = ECAT_AXERR_NONE;
        break;
    default:
        break;
    }
}

/* ---- Jobs ---- */

static void run_job(axis_t *a, uint16_t sw, int64_t now)
{
    const uint8_t st = a->st.cia_state;
    const int64_t dt = now - a->t_phase;

    switch (a->st.job) {
    case ECAT_JOB_ENABLING:
        if (a->phase == 0) {
            if (st == ECAT_CIA_OP_ENABLED && a->st.brake) {
                next_phase(a, now); /* the panel opens the brake meanwhile (ecat_axis.h) */
            } else if (st == ECAT_CIA_OP_ENABLED) {
                end_job(a, ECAT_AXERR_NONE);
            } else if (dt > ENABLE_TIMEOUT_US) {
                switch_off(a, ECAT_AXERR_ENABLE_TIMEOUT);
            }
        } else if (st != ECAT_CIA_OP_ENABLED) {
            switch_off(a, ECAT_AXERR_DROPPED);
        } else if (dt >= ECAT_BRAKE_ON_MS * 1000LL) {
            end_job(a, ECAT_AXERR_NONE);
        }
        break;

    case ECAT_JOB_BRAKING:
        if (st != ECAT_CIA_OP_ENABLED || dt >= ECAT_BRAKE_OFF_MS * 1000LL) {
            switch_off(a, a->st.error);
        }
        break;

    case ECAT_JOB_RESETTING:
        if (a->phase == 0) {
            if (dt > RESET_PULSE_US) {
                next_phase(a, now);
            }
        } else if (!in_fault(st)) {
            end_job(a, ECAT_AXERR_NONE);
        } else if (dt > RESET_TIMEOUT_US) {
            end_job(a, ECAT_AXERR_RESET_FAILED);
        }
        break;

    case ECAT_JOB_MOVING:
        switch (a->phase) {
        case 0: /* wait for the drive to be in PP */
            if (a->st.mode_display == MODE_PP) {
                a->setpoint = true;
                next_phase(a, now);
            } else if (dt > MODE_TIMEOUT_US) {
                halt_now(a, now, ECAT_AXERR_MODE_TIMEOUT);
            }
            break;
        case 1: /* new set-point up until acknowledged */
            if (sw & SW_BIT12) {
                a->setpoint = false;
                a->t_ack = now;
                a->st.move.ack_us = us_since(a->t_cmd);
                next_phase(a, now);
            } else if (dt > ACK_TIMEOUT_US) {
                halt_now(a, now, ECAT_AXERR_SETPOINT_TIMEOUT);
            }
            break;
        default: /* 2: acknowledge back down (or not, on some drives); then moving */
            if (!(sw & SW_TARGET_REACHED)) {
                if (!a->saw_tr_low) {
                    a->saw_tr_low = true;
                    a->st.move.tr_low_us = us_since(a->t_ack);
                }
            } else if (a->phase > 2 && (a->saw_tr_low || now - a->t_ack >= (int64_t)ECAT_TR_STALE_MS * 1000)) {
                move_close(a, a->saw_tr_low ? ECAT_MOVE_REACHED : ECAT_MOVE_REACHED_LATE);
                end_job(a, ECAT_AXERR_NONE);
                break;
            }
            if (a->phase == 2 && (!(sw & SW_BIT12) || dt > ACK_TIMEOUT_US)) {
                next_phase(a, now);
            }
            break;
        }
        break;

    case ECAT_JOB_JOGGING:
        if (now > a->jog_deadline) {
            halt_now(a, now, ECAT_AXERR_JOG_TIMEOUT);
        }
        break;

    case ECAT_JOB_HOMING:
        if (a->phase == 0) {
            if (a->st.mode_display == MODE_HM) {
                a->setpoint = true;
                next_phase(a, now);
            } else if (dt > MODE_TIMEOUT_US) {
                halt_now(a, now, ECAT_AXERR_MODE_TIMEOUT);
            }
            break;
        }
        if (!(sw & SW_BIT12)) {
            a->saw_bit12_low = true;
        }
        if (sw & SW_BIT13) {
            halt_now(a, now, ECAT_AXERR_HOMING);
        } else if ((a->saw_bit12_low || dt > HOMING_SETTLE_US) && (sw & SW_BIT12) && (sw & SW_TARGET_REACHED)) {
            a->st.homed = true;
            a->setpoint = false;
            a->mode = MODE_PP;
            a->tpos = a->st.position;
            a->st.target = a->tpos;
            end_job(a, ECAT_AXERR_NONE);
        } else if (dt > HOMING_TIMEOUT_US) {
            halt_now(a, now, ECAT_AXERR_HOMING_TIMEOUT);
        }
        break;

    case ECAT_JOB_STOPPING:
        if ((dt > STOP_MIN_US && (sw & SW_TARGET_REACHED)) || dt > STOP_TIMEOUT_US) {
            end_job(a, a->st.error); /* keep the reason of the stop; halt stays set */
        }
        break;

    case ECAT_JOB_QUICK_STOP:
        if (st == ECAT_CIA_SWITCH_ON_DISABLED || dt > QSTOP_TIMEOUT_US) {
            switch_off(a, ECAT_AXERR_NONE);
        }
        break;

    default:
        break;
    }
}

static uint16_t controlword(const axis_t *a, uint8_t st)
{
    if (a->st.job == ECAT_JOB_RESETTING) {
        return a->phase == 0 ? CW_FAULT_RESET : CW_DISABLE_VOLTAGE;
    }
    if (a->st.job == ECAT_JOB_QUICK_STOP) {
        return CW_QUICK_STOP;
    }
    if (!a->power) {
        return st == ECAT_CIA_QUICK_STOP ? CW_DISABLE_VOLTAGE : CW_SHUTDOWN;
    }
    switch (st) {
    case ECAT_CIA_READY:
        return CW_SWITCH_ON;
    case ECAT_CIA_SWITCHED_ON:
        return CW_ENABLE_OP;
    case ECAT_CIA_OP_ENABLED: {
        uint16_t cw = CW_ENABLE_OP;
        if (a->setpoint) {
            cw |= CW_BIT4;
        }
        if (a->mode == MODE_PP) {
            cw |= CW_BIT5;
        }
        if (a->halt) {
            cw |= CW_HALT;
        }
        return cw;
    }
    case ECAT_CIA_QUICK_STOP:
        return CW_DISABLE_VOLTAGE; /* back to Switch on disabled, then the enable sequence again */
    default:
        return CW_SHUTDOWN;
    }
}

/* Read the drive, apply the fail-safe rules and advance the job; outputs come later. */
static void axis_update(axis_t *a, int64_t now)
{
    if (a->blocked && a->st.available) {
        a->st.available = false;
        switch_off(a, ECAT_AXERR_UNAVAILABLE);
    }
    if (a->in == NULL || a->out == NULL) {
        return;
    }
    if (!a->st.available) {
        a->out->controlword = CW_SHUTDOWN; /* blocked slave: never enabled again in this OP */
        return;
    }

    const ecat_drive_in_t *in = a->in;
    const uint16_t sw = in->statusword;
    const uint8_t prev = a->st.cia_state;
    const uint8_t st = cia_state(sw);
    a->st.statusword = sw;
    a->st.cia_state = st;
    a->st.error_code = in->error_code;
    a->st.vendor_error = a->has_vendor_error ? in->vendor_error : 0;
    a->st.mode_display = in->mode_display;
    a->st.position = in->position;
    a->st.velocity = in->velocity;
    a->st.digital_inputs = in->digital_inputs;

    /* Fail safe: a fault, or Operation enabled lost without being asked, switches the axis off. */
    if (in_fault(st) && a->st.job != ECAT_JOB_RESETTING) {
        if (!in_fault(prev) || a->power || a->st.job != ECAT_JOB_IDLE) {
            switch_off(a, ECAT_AXERR_FAULT);
        }
    } else if (a->power && prev == ECAT_CIA_OP_ENABLED && st != ECAT_CIA_OP_ENABLED &&
               a->st.job != ECAT_JOB_ENABLING && a->st.job != ECAT_JOB_QUICK_STOP) {
        switch_off(a, ECAT_AXERR_DROPPED);
    }

    if (s_shutdown) {
        if (is_motion(a->st.job)) {
            halt_now(a, now, ECAT_AXERR_NONE);
        } else if (a->st.job == ECAT_JOB_STOPPING || a->st.job == ECAT_JOB_BRAKING) {
            /* wait: stopping, or the brake axis holding while its brake closes */
        } else if (brake_holds(a, st)) {
            brake_hold(a, now);
        } else {
            switch_off(a, a->st.error);
        }
    }

    run_job(a, sw, now);

    /* Until the drive runs, follow it: Enable operation starts in PP at the actual position. */
    if (st != ECAT_CIA_OP_ENABLED) {
        a->mode = MODE_PP;
        a->tpos = in->position;
        a->tvel = 0;
        a->setpoint = false;
    }
}

static void axis_output(axis_t *a)
{
    if (a->in == NULL || a->out == NULL || !a->st.available) {
        return;
    }
    const uint8_t st = a->st.cia_state;
    const uint16_t cw = controlword(a, st);
    a->st.controlword = cw;
    a->st.enabled = st == ECAT_CIA_OP_ENABLED;
    a->st.busy = is_motion(a->st.job) || a->st.job == ECAT_JOB_STOPPING ||
                 (a->st.job == ECAT_JOB_ENABLING && a->phase > 0);

    ecat_drive_out_t *out = a->out;
    out->controlword = cw;
    out->target_position = a->tpos;
    out->target_velocity = a->tvel;
    out->profile_velocity = a->pvel;
    out->profile_accel = a->pacc;
    out->profile_decel = a->pdec;
    out->mode = a->mode;
}

static void publish(void)
{
    unsigned seq = atomic_load_explicit(&s_seq, memory_order_relaxed);
    atomic_store_explicit(&s_seq, seq + 1, memory_order_relaxed); /* odd: write in progress */
    atomic_thread_fence(memory_order_release);
    s_snap.in_op = s_in_op;
    s_snap.bus_ok = s_bus_ok;
    s_snap.n_axes = s_n;
    for (uint8_t i = 0; i < s_n; i++) {
        s_snap.axis[i] = s_ax[i].st;
    }
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&s_seq, seq + 2, memory_order_relaxed);
}

/* ---- Core 1 API ---- */

void ecat_axes_init(uint32_t cycle_us)
{
    s_cycle_us = cycle_us ? cycle_us : 1000;
    if (s_q == NULL) {
        s_q = xQueueCreate(CMD_QUEUE_LEN, sizeof(ecat_axis_cmd_t));
        configASSERT(s_q);
    }
    publish();
}

void ecat_axes_bind(struct ecx_context *ctx, const ecat_topology_t *bus)
{
    while (s_testing) {
        vTaskDelay(1); /* a self-test runs for a few ms */
    }
    memset(s_ax, 0, sizeof(s_ax));
    s_n = 0;
    for (uint16_t k = 0; k < bus->n_slaves && s_n < ECAT_MAX_AXES; k++) {
        const ecat_topo_slave_t *s = &bus->slave[k];
        if (!ecat_kind_is_drive((ecat_kind_t)s->kind)) {
            continue;
        }
        axis_t *a = &s_ax[s_n++];
        strlcpy(a->st.name, s->name, sizeof(a->st.name));
        a->st.brake = BRAKE_AXIS != NULL && strcmp(s->name, BRAKE_AXIS ? BRAKE_AXIS : "") == 0;
        a->st.slave = s->position;
        a->st.kind = s->kind;
        const ecat_drive_info_t *info = ecat_drive_info(s->position);
        if (info) {
            a->has_vendor_error = info->has_vendor_error;
            a->st.units_per_rev = ecat_drive_units_per_rev(info);
            a->st.home_method = info->home_method;
            a->st.home_method_valid = info->home_method_valid;
        }
        if (ecat_drive_layout_ok(ctx, s->position)) {
            a->out = (ecat_drive_out_t *)ctx->slavelist[s->position].outputs;
            a->in = (const ecat_drive_in_t *)ctx->slavelist[s->position].inputs;
            a->st.available = true;
            a->tpos = a->in->position;
        } else {
            a->st.error = ECAT_AXERR_UNAVAILABLE;
        }
        a->mode = MODE_PP;
    }
    /* bus->slave[] is in cable order, so the axes are too: AX1 is the first drive on the chain. */
    s_wkc_bad = 0;
    s_bus_ok = true;
    s_shutdown = false;
    xQueueReset(s_q); /* commands sent before OP are stale */
    s_in_op = true;
    publish();

    for (uint8_t i = 0; i < s_n; i++) {
        const ecat_axis_status_t *st = &s_ax[i].st;
        ESP_LOGI(TAG, "%s: slave %u %s, %" PRIu32 " units/rev%s, homing method %d", st->name, st->slave,
                 st->available ? "ready" : "UNAVAILABLE (PDO layout)", st->units_per_rev,
                 st->units_per_rev ? "" : " (unknown)", st->home_method);
    }
}

void ecat_axes_unbind(void)
{
    s_in_op = false;
    s_n = 0;
    publish();
}

void ecat_axes_block_slave(uint16_t slave)
{
    for (uint8_t i = 0; i < s_n; i++) {
        if (s_ax[i].st.slave == slave) {
            s_ax[i].blocked = true;
        }
    }
}

void ecat_axes_cycle(bool wkc_ok, int64_t now_us)
{
    s_now = now_us;
    s_wkc_bad = wkc_ok ? 0 : (s_wkc_bad < UINT8_MAX ? s_wkc_bad + 1 : s_wkc_bad);
    const bool bus_ok = s_wkc_bad < BUS_ERR_CYCLES;
    if (!bus_ok && s_bus_ok) {
        for (uint8_t i = 0; i < s_n; i++) {
            if (s_ax[i].power || s_ax[i].st.job != ECAT_JOB_IDLE) {
                switch_off(&s_ax[i], ECAT_AXERR_BUS);
            }
        }
    }
    s_bus_ok = bus_ok;

    ecat_axis_cmd_t cmd;
    for (int k = 0; k < CMDS_PER_CYCLE && xQueueReceive(s_q, &cmd, 0) == pdTRUE; k++) {
        if (cmd.axis < s_n && !s_shutdown) {
            apply_cmd(&s_ax[cmd.axis], &cmd, now_us);
        }
    }
    for (uint8_t i = 0; i < s_n; i++) {
        axis_update(&s_ax[i], now_us);
    }
    for (uint8_t i = 0; i < s_n; i++) {
        axis_output(&s_ax[i]);
    }
    if (!s_testing) {
        publish();
    }
}

void ecat_axes_shutdown(void)
{
    s_shutdown = true;
}

bool ecat_axes_all_off(void)
{
    for (uint8_t i = 0; i < s_n; i++) {
        if (s_ax[i].st.available && s_ax[i].st.cia_state == ECAT_CIA_OP_ENABLED) {
            return false;
        }
    }
    return true;
}

/* ---- Core 0 API ---- */

bool ecat_axis_command(const ecat_axis_cmd_t *cmd)
{
    if (s_q == NULL || cmd == NULL || cmd->axis >= ECAT_MAX_AXES) {
        return false;
    }
    return xQueueSend(s_q, cmd, 0) == pdTRUE;
}

void ecat_axes_read(ecat_axes_status_t *out)
{
    unsigned before, after;
    do {
        before = atomic_load_explicit(&s_seq, memory_order_acquire);
        out->in_op = s_snap.in_op;
        out->bus_ok = s_snap.bus_ok;
        out->n_axes = s_snap.n_axes <= ECAT_MAX_AXES ? s_snap.n_axes : ECAT_MAX_AXES;
        memcpy(out->axis, s_snap.axis, sizeof(out->axis[0]) * out->n_axes);
        atomic_thread_fence(memory_order_acquire);
        after = atomic_load_explicit(&s_seq, memory_order_relaxed);
    } while ((before & 1u) || before != after);
}

const char *ecat_axis_error_text(uint8_t err)
{
    switch (err) {
    case ECAT_AXERR_NONE:             return "No error";
    case ECAT_AXERR_UNAVAILABLE:      return "Axis not available";
    case ECAT_AXERR_BUS:              return "EtherCAT error: motion stopped, servo off";
    case ECAT_AXERR_FAULT:            return "Drive fault";
    case ECAT_AXERR_ENABLE_TIMEOUT:   return "Servo on timed out: check STO, 24 V and main power";
    case ECAT_AXERR_NOT_ENABLED:      return "Servo is off";
    case ECAT_AXERR_BUSY:             return "Axis is busy";
    case ECAT_AXERR_MODE_TIMEOUT:     return "Drive did not change the operation mode";
    case ECAT_AXERR_SETPOINT_TIMEOUT: return "Drive did not accept the target";
    case ECAT_AXERR_HOMING:           return "Homing error";
    case ECAT_AXERR_HOMING_TIMEOUT:   return "Homing timed out";
    case ECAT_AXERR_RESET_FAILED:     return "Fault still active after reset";
    case ECAT_AXERR_JOG_TIMEOUT:      return "Jog stopped: no refresh from the panel";
    case ECAT_AXERR_DROPPED:          return "Drive switched the servo off (STO, main power?)";
    default:                          return "Unknown error";
    }
}

const char *ecat_cia_state_text(uint8_t state)
{
    switch (state) {
    case ECAT_CIA_SWITCH_ON_DISABLED: return "Switch on disabled";
    case ECAT_CIA_READY:              return "Ready to switch on";
    case ECAT_CIA_SWITCHED_ON:        return "Switched on";
    case ECAT_CIA_OP_ENABLED:         return "Operation enabled";
    case ECAT_CIA_QUICK_STOP:         return "Quick stop active";
    case ECAT_CIA_FAULT_REACTION:     return "Fault reaction active";
    case ECAT_CIA_FAULT:              return "Fault";
    case ECAT_CIA_NOT_READY:
    default:                          return "Not ready to switch on";
    }
}

const char *ecat_move_end_text(uint8_t end)
{
    switch (end) {
    case ECAT_MOVE_RUNNING:      return "running";
    case ECAT_MOVE_REACHED:      return "reached";
    case ECAT_MOVE_REACHED_LATE: return "reached (target-reached bit never dropped)";
    case ECAT_MOVE_HALTED:       return "halted";
    case ECAT_MOVE_FAILED:       return "failed";
    default:                     return "none";
    }
}

const char *ecat_axis_job_text(uint8_t job)
{
    switch (job) {
    case ECAT_JOB_ENABLING:   return "Switching on";
    case ECAT_JOB_RESETTING:  return "Resetting";
    case ECAT_JOB_MOVING:     return "Moving";
    case ECAT_JOB_JOGGING:    return "Jogging";
    case ECAT_JOB_HOMING:     return "Homing";
    case ECAT_JOB_STOPPING:   return "Stopping";
    case ECAT_JOB_QUICK_STOP: return "Quick stop";
    case ECAT_JOB_BRAKING:    return "Closing brake";
    case ECAT_JOB_IDLE:
    default:                  return "Idle";
    }
}

/* ---- Self-test against a simulated CiA402 drive ---- */

/*
 * The simulated drive follows the CiA402 state machine and runs PP (constant speed, set-point
 * handshake), PV (instant speed) and HM (homes to 0 after 50 ms). Like real drives it keeps
 * "target reached" set while idle and "homing attained" set after a homing, so the checks also
 * cover the stale-bit traps of docs/REFERENCE_PGM.md 3.3.
 */
typedef struct {
    ecat_drive_out_t out;
    ecat_drive_in_t in;
    uint8_t state;
    uint16_t prev_cw;
    bool inject_fault;
    bool inject_drop;
    int64_t pos;
    int32_t vel;
    int32_t target;
    bool pp_active;
    bool ack;
    bool homing;
    bool homed_bit;
    int home_ms;
    int tr_stale;         /* PP: "target reached" stays set this many cycles after a new set-point */
    int tr_hold;
} sim_t;

static int s_fail;
static int64_t s_t_now;

static uint16_t sim_statusword(uint8_t st)
{
    switch (st) {
    case ECAT_CIA_SWITCH_ON_DISABLED: return 0x0240;
    case ECAT_CIA_READY:              return 0x0221;
    case ECAT_CIA_SWITCHED_ON:        return 0x0233;
    case ECAT_CIA_OP_ENABLED:         return 0x0237;
    case ECAT_CIA_QUICK_STOP:         return 0x0217;
    case ECAT_CIA_FAULT:              return 0x0208;
    default:                          return 0x0000;
    }
}

static void sim_step(sim_t *d)
{
    const uint16_t cw = d->out.controlword;
    uint8_t st = d->state;
    if (d->inject_fault) {
        d->inject_fault = false;
        st = ECAT_CIA_FAULT;
    } else if (d->inject_drop) {
        d->inject_drop = false;
        st = ECAT_CIA_SWITCH_ON_DISABLED;
    } else if (st == ECAT_CIA_FAULT) {
        if ((cw & CW_FAULT_RESET) && !(d->prev_cw & CW_FAULT_RESET)) {
            st = ECAT_CIA_SWITCH_ON_DISABLED;
        }
    } else if ((cw & 0x02) == 0) {
        st = ECAT_CIA_SWITCH_ON_DISABLED; /* disable voltage */
    } else if ((cw & 0x06) == 0x02) {
        st = st == ECAT_CIA_OP_ENABLED ? ECAT_CIA_QUICK_STOP : ECAT_CIA_SWITCH_ON_DISABLED;
    } else if ((cw & 0x07) == 0x06) {
        if (st == ECAT_CIA_SWITCH_ON_DISABLED || st == ECAT_CIA_SWITCHED_ON || st == ECAT_CIA_OP_ENABLED) {
            st = ECAT_CIA_READY;
        }
    } else if ((cw & 0x0F) == 0x07) {
        if (st == ECAT_CIA_READY || st == ECAT_CIA_OP_ENABLED) {
            st = ECAT_CIA_SWITCHED_ON;
        }
    } else if ((cw & 0x0F) == 0x0F && st == ECAT_CIA_SWITCHED_ON) {
        st = ECAT_CIA_OP_ENABLED;
    }
    if (st != ECAT_CIA_OP_ENABLED) {
        d->vel = 0;
        d->pp_active = false;
        d->homing = false;
        d->ack = false;
    }
    d->state = st;

    const int8_t mode = d->out.mode;
    const bool halt = (cw & CW_HALT) != 0;
    const bool b4 = (cw & CW_BIT4) != 0;
    const bool b4_rise = b4 && !(d->prev_cw & CW_BIT4);
    uint16_t bits = 0;
    if (st == ECAT_CIA_OP_ENABLED && mode == MODE_PP) {
        if (b4_rise && !halt) {
            d->target = d->out.target_position;
            d->pp_active = true;
            d->ack = true;
            d->tr_hold = d->tr_stale;
        }
        if (!b4) {
            d->ack = false;
        }
        if (halt) {
            d->pp_active = false;
        }
        if (d->pp_active) {
            const int64_t step = (int64_t)d->out.profile_velocity / 1000;
            const int64_t diff = (int64_t)d->target - d->pos;
            if (diff <= step && diff >= -step) {
                d->pos = d->target;
                d->pp_active = false;
            } else {
                d->pos += diff > 0 ? step : -step;
            }
        }
        bool reached = !d->pp_active;
        if (d->tr_hold > 0) {
            d->tr_hold--;
            reached = true; /* still the bit of the last target, like the CL3B after a press */
        }
        bits |= (d->ack ? SW_BIT12 : 0) | (reached ? SW_TARGET_REACHED : 0);
    } else if (st == ECAT_CIA_OP_ENABLED && mode == MODE_PV) {
        d->vel = halt ? 0 : d->out.target_velocity;
        d->pos += d->vel / 1000;
        bits |= SW_TARGET_REACHED;
    } else if (st == ECAT_CIA_OP_ENABLED && mode == MODE_HM) {
        if (b4_rise) {
            d->homing = true;
            d->homed_bit = false;
            d->home_ms = 0;
        }
        if (halt) {
            d->homing = false;
        }
        if (d->homing && ++d->home_ms >= 50) {
            d->pos = 0;
            d->homing = false;
            d->homed_bit = true;
        }
        bits |= (d->homed_bit && !d->homing) ? (SW_BIT12 | SW_TARGET_REACHED) : 0;
    } else {
        bits |= SW_TARGET_REACHED;
    }
    d->in.statusword = sim_statusword(st) | bits;
    d->in.mode_display = mode;
    d->in.position = (int32_t)d->pos;
    d->in.velocity = d->vel;
    d->in.error_code = st == ECAT_CIA_FAULT ? 0x7500 : 0;
    d->prev_cw = cw;
}

static void sim_run(sim_t *d, int cycles, bool wkc_ok)
{
    for (int i = 0; i < cycles; i++) {
        s_t_now += 1000; /* 1 ms cycle */
        ecat_axes_cycle(wkc_ok, s_t_now);
        sim_step(d);
    }
}

static bool sim_run_until_idle(sim_t *d, int max_cycles)
{
    for (int i = 0; i < max_cycles; i++) {
        sim_run(d, 1, true);
        if (s_ax[0].st.job == ECAT_JOB_IDLE) {
            return true;
        }
    }
    return false;
}

static void sim_cmd(uint8_t code, int8_t dir, int32_t position, uint32_t velocity)
{
    const ecat_axis_cmd_t c = {.axis = 0, .code = code, .dir = dir, .position = position, .velocity = velocity};
    (void)ecat_axis_command(&c);
}

static void check(bool ok, const char *what)
{
    const ecat_axis_status_t *st = &s_ax[0].st;
    if (ok) {
        ESP_LOGI(TAG, "  ok   %s", what);
    } else {
        s_fail++;
        ESP_LOGE(TAG, "  FAIL %s (job %s, error %s, %s, pos %ld)", what, ecat_axis_job_text(st->job),
                 ecat_axis_error_text(st->error), ecat_cia_state_text(st->cia_state), (long)st->position);
    }
}

int ecat_axis_selftest(void)
{
    if (s_in_op) {
        ESP_LOGW(TAG, "axis self-test skipped: the bus is in OP");
        return -1;
    }
    static sim_t d;
    s_testing = true;
    memset(&d, 0, sizeof(d));
    d.state = ECAT_CIA_SWITCH_ON_DISABLED;
    sim_step(&d);
    memset(s_ax, 0, sizeof(s_ax));
    s_n = 1;
    axis_t *a = &s_ax[0];
    strlcpy(a->st.name, "SIM", sizeof(a->st.name));
    a->out = &d.out;
    a->in = &d.in;
    a->st.available = true;
    a->mode = MODE_PP;
    s_bus_ok = true;
    s_wkc_bad = 0;
    s_shutdown = false;
    s_fail = 0;
    s_t_now = 0;
    xQueueReset(s_q);
    ESP_LOGI(TAG, "axis self-test with a simulated CiA402 drive:");

    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 1000, 100000);
    sim_run(&d, 3, true);
    check(a->st.error == ECAT_AXERR_NOT_ENABLED && d.pos == 0, "move refused while the servo is off");

    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    check(a->st.enabled && a->st.job == ECAT_JOB_IDLE && a->st.error == ECAT_AXERR_NONE, "servo on");

    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 1000, 100000);
    sim_run(&d, 2, true);
    check(a->st.job == ECAT_JOB_MOVING, "a stale target-reached bit does not end a new move");
    check(sim_run_until_idle(&d, 200) && a->st.position == 1000 && a->st.error == ECAT_AXERR_NONE,
          "absolute move to 1000");

    sim_cmd(ECAT_AXIS_MOVE_REL, 0, -400, 100000);
    check(sim_run_until_idle(&d, 200) && a->st.position == 600, "relative move by -400");

    /* The drive keeps "target reached" of the last target for 8 ms after taking the new one. */
    d.tr_stale = 8;
    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 4000, 100000);
    check(sim_run_until_idle(&d, 300) && a->st.position == 4000 && a->st.error == ECAT_AXERR_NONE,
          "a target-reached bit that lags the new set-point does not end the move early");
    check(a->st.move.end == ECAT_MOVE_REACHED && a->st.move.from == 600 && a->st.move.target == 4000 &&
              a->st.move.end_pos == 4000 && a->st.move.ack_us > 0 && a->st.move.tr_low_us >= 6000 &&
              a->st.move.done_us >= a->st.move.ack_us + a->st.move.tr_low_us,
          "the move's diagnostics: reached, the bit low some ms after the acknowledge");
    const uint32_t n_moves = a->st.move.n;
    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 4000, 100000);
    check(sim_run_until_idle(&d, 300) && a->st.position == 4000 && a->st.error == ECAT_AXERR_NONE,
          "a move to where the axis stands ends although the bit never drops");
    check(a->st.move.n == n_moves + 1 && a->st.move.end == ECAT_MOVE_REACHED_LATE &&
              a->st.move.tr_low_us == UINT32_MAX && a->st.move.done_us >= ECAT_TR_STALE_MS * 1000u,
          "... and says so in its diagnostics");
    d.tr_stale = 0;
    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 600, 100000);
    check(sim_run_until_idle(&d, 300) && a->st.position == 600, "back to 600");

    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 100600, 10000);
    sim_run(&d, 5, true);
    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 0, 10000);
    sim_run(&d, 2, true);
    check(a->st.error == ECAT_AXERR_BUSY && a->st.job == ECAT_JOB_MOVING, "second move refused while moving");
    sim_cmd(ECAT_AXIS_STOP, 0, 0, 0);
    sim_run_until_idle(&d, 100);
    int32_t p = a->st.position;
    sim_run(&d, 50, true);
    check(a->st.job == ECAT_JOB_IDLE && a->st.position == p && p < 100600, "stop halts the move, no resume");
    check(a->st.move.end == ECAT_MOVE_HALTED && a->st.move.target == 100600, "the halted move says halted");
    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 0, 1000000);
    check(sim_run_until_idle(&d, 300) && a->st.position == 0, "move after a stop");

    for (int i = 0; i < 50; i++) {
        if (i % 10 == 0) {
            sim_cmd(ECAT_AXIS_JOG, 1, 0, 1000);
        }
        sim_run(&d, 1, true);
    }
    check(a->st.job == ECAT_JOB_JOGGING && a->st.position > 0, "jog runs while refreshed");
    sim_cmd(ECAT_AXIS_JOG, 0, 0, 0);
    bool ok = sim_run_until_idle(&d, 100);
    p = a->st.position;
    sim_run(&d, 20, true);
    check(ok && a->st.error == ECAT_AXERR_NONE && a->st.position == p, "jog stops on release");

    sim_cmd(ECAT_AXIS_JOG, -1, 0, 1000);
    sim_run(&d, ECAT_JOG_DEADMAN_MS + 50, true);
    p = a->st.position;
    sim_run(&d, 20, true);
    check(a->st.error == ECAT_AXERR_JOG_TIMEOUT && a->st.job == ECAT_JOB_IDLE && a->st.position == p,
          "jog stops by itself without refresh (dead-man)");

    sim_cmd(ECAT_AXIS_HOME, 0, 0, 0);
    check(sim_run_until_idle(&d, 2000) && a->st.homed && a->st.position == 0 && a->st.error == ECAT_AXERR_NONE,
          "homing");
    sim_cmd(ECAT_AXIS_HOME, 0, 0, 0);
    sim_run(&d, 10, true);
    check(a->st.job == ECAT_JOB_HOMING && !a->st.homed, "a stale homing-attained bit does not end a new homing");
    check(sim_run_until_idle(&d, 2000) && a->st.homed, "second homing");

    d.inject_fault = true;
    sim_run(&d, 3, true);
    check(a->st.error == ECAT_AXERR_FAULT && !a->power && !a->st.enabled, "a drive fault switches the axis off");
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 3, true);
    check(a->st.error == ECAT_AXERR_FAULT && !a->st.enabled, "servo on refused while in fault");
    sim_cmd(ECAT_AXIS_RESET, 0, 0, 0);
    check(sim_run_until_idle(&d, 100) && a->st.error == ECAT_AXERR_NONE && a->st.cia_state != ECAT_CIA_FAULT,
          "fault reset");
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    check(a->st.enabled, "servo on after the reset");

    d.inject_drop = true;
    sim_run(&d, 20, true);
    check(a->st.error == ECAT_AXERR_DROPPED && !a->st.enabled, "servo dropped by the drive is not switched on again");

    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    sim_run(&d, BUS_ERR_CYCLES, false);
    check(a->st.error == ECAT_AXERR_BUS && !a->power, "working counter errors switch the axis off");
    sim_run(&d, 20, true);
    check(!a->st.enabled, "servo stays off after the bus recovers");

    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    sim_cmd(ECAT_AXIS_QUICK_STOP, 0, 0, 0);
    check(sim_run_until_idle(&d, 100) && !a->st.enabled && !a->power && a->st.error == ECAT_AXERR_NONE,
          "quick stop ends with the servo off");

    /* The axis with the panel's holding brake (ecat_axis.h) */
    a->st.brake = true;
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    check(a->st.enabled && a->st.busy && a->st.job == ECAT_JOB_ENABLING, "brake axis: servo on waits for the brake");
    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 1000, 100000);
    sim_run(&d, 3, true);
    check(a->st.error == ECAT_AXERR_NOT_ENABLED && d.pos == 0, "brake axis: move refused while waiting");
    check(!sim_run_until_idle(&d, ECAT_BRAKE_ON_MS - 40), "brake axis: still waiting before ECAT_BRAKE_ON_MS");
    check(sim_run_until_idle(&d, 100) && a->st.enabled && !a->st.busy && a->st.error == ECAT_AXERR_NONE,
          "brake axis: servo on");
    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 1000, 100000);
    check(sim_run_until_idle(&d, 300) && a->st.position == 1000, "brake axis: moves after the wait");
    sim_cmd(ECAT_AXIS_DISABLE, 0, 0, 0);
    sim_run(&d, 3, true);
    check(a->st.enabled && a->st.job == ECAT_JOB_BRAKING, "brake axis: servo off holds still first");
    check(!sim_run_until_idle(&d, ECAT_BRAKE_OFF_MS - 40) && a->st.enabled, "brake axis: holding while the brake closes");
    check(sim_run_until_idle(&d, 100) && !a->power && a->st.error == ECAT_AXERR_NONE, "brake axis: then servo off");
    sim_run(&d, 20, true);
    check(!a->st.enabled && a->st.position == 1000, "brake axis: off where it stood");
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    sim_cmd(ECAT_AXIS_DISABLE, 0, 0, 0);
    sim_run(&d, 3, true);
    check(a->st.job == ECAT_JOB_BRAKING, "brake axis: servo off while waiting for the brake");
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 3, true);
    check(a->st.job == ECAT_JOB_ENABLING && a->power, "brake axis: servo on again while braking waits again");
    check(sim_run_until_idle(&d, ECAT_BRAKE_ON_MS + 100) && a->st.enabled, "brake axis: on after the wait");
    d.inject_drop = true;
    sim_run(&d, 20, true);
    check(a->st.error == ECAT_AXERR_DROPPED && !a->st.enabled, "brake axis: dropped by the drive, stays off");
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    d.inject_drop = true;
    sim_run(&d, 20, true);
    check(a->st.error == ECAT_AXERR_DROPPED && !a->st.enabled, "brake axis: dropped while waiting, stays off");
    /* Quick stop (EMG), STOP while switching on and leaving OP hold for the brake too (review, 2026-12-13) */
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    sim_cmd(ECAT_AXIS_QUICK_STOP, 0, 0, 0);
    sim_run(&d, 3, true);
    check(a->st.enabled && a->st.job == ECAT_JOB_BRAKING, "brake axis: quick stop holds while the brake closes");
    check(sim_run_until_idle(&d, ECAT_BRAKE_OFF_MS + 100) && !a->power, "brake axis: quick stop, then servo off");
    sim_run(&d, 20, true);
    check(!a->st.enabled, "brake axis: off after the quick stop");
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 20, true);
    sim_cmd(ECAT_AXIS_STOP, 0, 0, 0);
    sim_run(&d, 3, true);
    check(a->st.enabled && a->st.job == ECAT_JOB_BRAKING, "brake axis: STOP while waiting holds for the brake");
    sim_cmd(ECAT_AXIS_ENABLE, 0, 0, 0);
    sim_run(&d, 3, true);
    check(a->st.job == ECAT_JOB_ENABLING && a->halt, "brake axis: servo on while braking keeps halt");
    check(sim_run_until_idle(&d, ECAT_BRAKE_ON_MS + 100) && a->st.enabled, "brake axis: on again");
    sim_cmd(ECAT_AXIS_MOVE_ABS, 0, 2000, 100000);
    check(sim_run_until_idle(&d, 300) && a->st.position == 2000, "brake axis: a new move clears the halt");
    s_shutdown = true;
    sim_run(&d, 3, true);
    check(a->st.enabled && a->st.job == ECAT_JOB_BRAKING, "brake axis: leaving OP holds for the brake");
    check(sim_run_until_idle(&d, ECAT_BRAKE_OFF_MS + 100) && !a->power, "brake axis: leaving OP, then servo off");
    s_shutdown = false;
    sim_run(&d, 20, true);
    check(!a->st.enabled, "brake axis: off after leaving OP");

    memset(s_ax, 0, sizeof(s_ax));
    s_n = 0;
    s_testing = false;
    publish();
    if (s_fail) {
        ESP_LOGE(TAG, "axis self-test: %d check(s) FAILED", s_fail);
    } else {
        ESP_LOGI(TAG, "axis self-test: all checks passed");
    }
    return s_fail;
}
