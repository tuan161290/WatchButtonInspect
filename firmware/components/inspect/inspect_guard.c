/* Guard of the jog in MANUAL (inspect_guard.h). Portable C. */

#include <math.h>
#include <string.h>
#include "inspect_guard.h"

#define AX_I INSPECT_AX_IMPACT

/* X at Ready counts as "at or behind" within this much (its in-position window is of that size) */
#define READY_MM 0.2

static int dir_of(const inspect_guard_in_t *in)
{
    return in->impact_dir < 0 ? -1 : 1;
}

bool inspect_guard_touching(const inspect_guard_in_t *in)
{
    if (!in->force_ok || !(in->force_gf >= INSPECT_GUARD_TOUCH_GF)) {
        return false;
    }
    if (in->impact_homed) {
        const double past = ((double)in->impact - in->safe_impact) * dir_of(in);
        if (past <= READY_MM * (in->units_per_mm > 0.0 ? in->units_per_mm : 0.0)) {
            return false; /* nothing within reach: the zero of the force drifted */
        }
    }
    return true;
}

inspect_jog_t inspect_guard_ask(const inspect_guard_in_t *in, int role, double travel, float *max_mm_s)
{
    float cap = 0.0f;
    inspect_jog_t r = INSPECT_JOG_OK;
    const bool touching = inspect_guard_touching(in);
    if (role != AX_I) {
        r = touching ? INSPECT_JOG_Y_LOCKED : INSPECT_JOG_OK;
    } else if (travel * dir_of(in) > 0.0) { /* X towards the phone */
        cap = in->force_ok && !touching ? INSPECT_GUARD_IN_MM_S : INSPECT_GUARD_SLOW_MM_S;
        if (touching && in->force_gf >= INSPECT_GUARD_LIMIT_GF) {
            r = INSPECT_JOG_LIMIT;
        } else if (touching && !(fabs(travel) <= INSPECT_GUARD_STEP_MM * in->units_per_mm * 1.001)) {
            r = INSPECT_JOG_TOUCHING;
        }
    }
    if (max_mm_s) {
        *max_mm_s = cap;
    }
    return r;
}

unsigned inspect_guard_step(inspect_guard_t *g, const inspect_guard_in_t *in, const inspect_axis_in_t *ax,
                            uint32_t now_ms, inspect_jog_t *why)
{
    if (ax == NULL) {
        memset(g, 0, sizeof(*g));
        return 0;
    }
    if (g->held && now_ms - g->t_held >= INSPECT_GUARD_HOLD_MS) {
        g->held = false;
    }
    unsigned stop = 0;
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        const inspect_axis_in_t *a = &ax[role];
        if (!a->present || !a->busy) {
            g->busy[role] = false;
            continue;
        }
        if (!g->busy[role]) {
            g->busy[role] = true;
            g->stopped[role] = false;
            g->gf0[role] = in->force_gf;
            g->pos0[role] = a->pos;
        }
        if (g->stopped[role]) {
            if (((int64_t)a->pos - g->spos[role]) * g->sdir[role] > 0) {
                stop |= 1u << role;
                g->spos[role] = a->pos;
            }
            continue;
        }
        if (!in->force_ok) {
            continue;
        }
        inspect_jog_t r = INSPECT_JOG_OK;
        const float gf = in->force_gf, rise = gf - g->gf0[role];
        if (role != AX_I) {
            r = fabsf(rise) >= in->collision_gf ? INSPECT_JOG_Y_HIT : INSPECT_JOG_OK;
        } else {
            const bool inwards = ((int64_t)a->pos - g->pos0[role]) * dir_of(in) > 0;
            /* Moving away the force of a touch does not come up; a real one there means a direction set
               the wrong way round, so it stops too, at the force of a collision. */
            const float touch = inwards ? INSPECT_GUARD_TOUCH_GF : in->collision_gf;
            if (gf >= INSPECT_GUARD_LIMIT_GF && (inwards || rise > INSPECT_GUARD_TOUCH_GF)) {
                r = INSPECT_JOG_LIMIT;
            } else if (g->gf0[role] < touch && gf >= touch) {
                r = INSPECT_JOG_TOUCHING;
            } else if (inwards && g->held) {
                r = INSPECT_JOG_TOUCHING; /* the button that was stopped is still held */
            }
        }
        if (r != INSPECT_JOG_OK) {
            g->stopped[role] = true;
            g->sdir[role] = a->pos >= g->pos0[role] ? 1 : -1;
            g->spos[role] = a->pos;
            stop |= 1u << role;
            if (role == AX_I) {
                g->held = true;
                g->t_held = now_ms;
            }
            if (why) {
                *why = r;
            }
        }
    }
    return stop;
}
