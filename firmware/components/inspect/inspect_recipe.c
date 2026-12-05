/*
 * Recipe and machine setup: defaults, list editing and checks (inspect_recipe.h). Portable C.
 */

#include <stdio.h>
#include <string.h>
#include "inspect_recipe.h"

static float clampf(float v, float lo, float hi)
{
    /* The first test also catches NaN (every comparison with NaN is false). */
    return !(v >= lo) ? lo : v > hi ? hi : v;
}

static void copy_name(char *dst, const char *src)
{
    size_t n = strlen(src);
    if (n > INSPECT_NAME_LEN - 1) {
        n = INSPECT_NAME_LEN - 1;
    }
    memcpy(dst, src, n);
    memset(dst + n, 0, INSPECT_NAME_LEN - n);
}

void inspect_press_defaults(inspect_press_t *p)
{
    memset(p, 0, sizeof(*p));
    p->press_mm_s = 0.5f;
    p->contact_gf = 5.0f;
    p->limit_gf = 500.0f;
    p->stroke_mm = 0.5f;
    p->dwell_ms = 0;
    p->stop_ms = 100;
    p->repeat = 1;
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        p->chk[i].at_mm = 0.2f * (float)i; /* limits not set */
    }
}

bool inspect_check_set(const inspect_check_t *c)
{
    return c->max_gf > 0.0f;
}

void inspect_machine_defaults(inspect_machine_t *m)
{
    memset(m, 0, sizeof(*m));
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        snprintf(m->axis[i], sizeof(m->axis[i]), "AX%d", i + 1);
        m->rapid_pct[i] = 50;
    }
    m->impact_dir = 1;
    m->settle_ms = 100;
    m->tare_ms = 100;
    m->collision_gf = 100.0f;
    m->approach_mm = 0.5f;
    m->clamp_ms = 300;
    m->fix_ms = 300;
}

void inspect_recipe_init(inspect_recipe_t *r, const char *name)
{
    memset(r, 0, sizeof(*r));
    copy_name(r->name, name && *name ? name : "Model");
}

int inspect_recipe_add(inspect_recipe_t *r, int at, const char *name, const int32_t pos[INSPECT_AX_COUNT])
{
    if (r->n_points >= INSPECT_MAX_POINTS) {
        return -1;
    }
    if (at < 0) {
        at = r->n_points;
    }
    if (at > r->n_points) {
        return -1;
    }
    inspect_point_t p;
    memset(&p, 0, sizeof(p));
    if (name && *name) {
        copy_name(p.name, name);
    } else {
        char buf[INSPECT_NAME_LEN];
        snprintf(buf, sizeof(buf), "P%d", r->n_points + 1);
        copy_name(p.name, buf);
    }
    p.enabled = 1;
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        p.pos[i] = pos ? pos[i] : 0;
    }
    if (r->n_points > 0) {
        p.press = r->pt[at > 0 ? at - 1 : 0].press;
        for (int i = 0; i < INSPECT_CHECKS; i++) {
            p.press.chk[i].min_gf = p.press.chk[i].max_gf = 0.0f;
        }
    } else {
        inspect_press_defaults(&p.press);
    }
    memmove(&r->pt[at + 1], &r->pt[at], sizeof(r->pt[0]) * (size_t)(r->n_points - at));
    r->pt[at] = p;
    r->n_points++;
    return at;
}

bool inspect_recipe_remove(inspect_recipe_t *r, int i)
{
    if (i < 0 || i >= r->n_points) {
        return false;
    }
    memmove(&r->pt[i], &r->pt[i + 1], sizeof(r->pt[0]) * (size_t)(r->n_points - 1 - i));
    r->n_points--;
    memset(&r->pt[r->n_points], 0, sizeof(r->pt[0]));
    return true;
}

bool inspect_recipe_move(inspect_recipe_t *r, int from, int to)
{
    if (from < 0 || from >= r->n_points || to < 0 || to >= r->n_points) {
        return false;
    }
    const inspect_point_t p = r->pt[from];
    if (from < to) {
        memmove(&r->pt[from], &r->pt[from + 1], sizeof(r->pt[0]) * (size_t)(to - from));
    } else {
        memmove(&r->pt[to + 1], &r->pt[to], sizeof(r->pt[0]) * (size_t)(from - to));
    }
    r->pt[to] = p;
    return true;
}

static void press_sanitize(inspect_press_t *p)
{
    p->press_mm_s = clampf(p->press_mm_s, INSPECT_SPEED_MM_S_MIN, INSPECT_SPEED_MM_S_MAX);
    p->contact_gf = clampf(p->contact_gf, 0.0f, INSPECT_FORCE_GF_MAX);
    p->limit_gf = clampf(p->limit_gf, 0.0f, INSPECT_FORCE_GF_MAX);
    if (p->dwell_ms > INSPECT_DWELL_MS_MAX) {
        p->dwell_ms = INSPECT_DWELL_MS_MAX;
    }
    if (p->stop_ms > INSPECT_DWELL_MS_MAX) {
        p->stop_ms = INSPECT_DWELL_MS_MAX;
    }
    p->repeat = p->repeat < 1 ? 1 : p->repeat > INSPECT_REPEAT_MAX ? INSPECT_REPEAT_MAX : p->repeat;
    p->stop = p->stop ? 1 : 0;
    memset(p->reserved, 0, sizeof(p->reserved));
    p->stroke_mm = clampf(p->stroke_mm, 0.0f, INSPECT_STROKE_MM_MAX);
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        inspect_check_t *c = &p->chk[i];
        c->at_mm = clampf(c->at_mm, 0.0f, INSPECT_STROKE_MM_MAX);
        c->min_gf = clampf(c->min_gf, 0.0f, INSPECT_FORCE_GF_MAX);
        c->max_gf = clampf(c->max_gf, 0.0f, INSPECT_FORCE_GF_MAX);
    }
}

void inspect_recipe_sanitize(inspect_recipe_t *r)
{
    r->name[INSPECT_NAME_LEN - 1] = '\0';
    if (r->n_points > INSPECT_MAX_POINTS) {
        r->n_points = INSPECT_MAX_POINTS;
    }
    for (int i = 0; i < r->n_points; i++) {
        inspect_point_t *p = &r->pt[i];
        p->name[INSPECT_NAME_LEN - 1] = '\0';
        p->enabled = p->enabled ? 1 : 0;
        press_sanitize(&p->press);
    }
    memset(&r->pt[r->n_points], 0, sizeof(r->pt[0]) * (size_t)(INSPECT_MAX_POINTS - r->n_points));
}

void inspect_machine_sanitize(inspect_machine_t *m)
{
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        m->axis[i][INSPECT_AXIS_NAME_LEN - 1] = '\0';
        m->rapid_pct[i] = m->rapid_pct[i] < 1 ? 1 : m->rapid_pct[i] > 100 ? 100 : m->rapid_pct[i];
    }
    m->impact_dir = m->impact_dir < 0 ? -1 : 1;
    if (m->settle_ms > INSPECT_SETTLE_MS_MAX) {
        m->settle_ms = INSPECT_SETTLE_MS_MAX;
    }
    if (m->tare_ms > INSPECT_SETTLE_MS_MAX) {
        m->tare_ms = INSPECT_SETTLE_MS_MAX;
    }
    m->collision_gf = clampf(m->collision_gf, 1.0f, INSPECT_FORCE_GF_MAX);
    m->approach_mm = clampf(m->approach_mm, 0.0f, INSPECT_APPROACH_MM_MAX);
    if (m->clamp_ms > INSPECT_SETTLE_MS_MAX) {
        m->clamp_ms = INSPECT_SETTLE_MS_MAX;
    }
    if (m->fix_ms > INSPECT_SETTLE_MS_MAX) {
        m->fix_ms = INSPECT_SETTLE_MS_MAX;
    }
}

static const char *point_check(const inspect_point_t *p, const inspect_machine_t *m)
{
    const inspect_press_t *q = &p->press;
    const int dir = m->impact_dir < 0 ? -1 : 1;
    /* 64-bit: the difference of two int32 positions may not fit an int32. */
    if (((int64_t)p->pos[INSPECT_AX_IMPACT] - m->safe_impact) * dir <= 0) {
        return "Start is not in front of the safe position (check the Impact direction)";
    }
    if (!(q->stroke_mm >= 0.01f)) {
        return "Press distance must be above 0";
    }
    if (!(q->contact_gf > 0.0f)) {
        return "Contact force must be above 0";
    }
    if (!(q->limit_gf > q->contact_gf)) {
        return "Limit force must be above the contact force";
    }
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        const inspect_check_t *c = &q->chk[i];
        if (i > 0 && !(c->at_mm > q->chk[i - 1].at_mm)) {
            return "The check positions must rise from 1 to 3";
        }
        if (c->at_mm > q->stroke_mm + 1e-4f) {
            return "A check position is past the press distance";
        }
        if (c->min_gf > 0.0f && !(c->max_gf > c->min_gf)) {
            return "Max force must be above Min";
        }
        if (inspect_check_set(c) && !(q->limit_gf > c->max_gf)) {
            return "Limit force must be above every Max force";
        }
    }
    return NULL;
}

const char *inspect_recipe_check(const inspect_recipe_t *r, const inspect_machine_t *m, int only, int *bad_point)
{
    if (bad_point) {
        *bad_point = -1;
    }
    for (int a = 0; a < INSPECT_AX_COUNT; a++) {
        if (m->axis[a][0] == '\0') {
            return "An axis of the machine setup has no name";
        }
        for (int b = 0; b < a; b++) {
            if (strncmp(m->axis[a], m->axis[b], INSPECT_AXIS_NAME_LEN) == 0) {
                return "Two roles of the machine setup use the same axis";
            }
        }
    }
    if (only >= r->n_points) {
        return "No such point";
    }
    int n = 0;
    for (int i = 0; i < r->n_points; i++) {
        if (only >= 0 ? i != only : !r->pt[i].enabled) {
            continue;
        }
        n++;
        const char *why = point_check(&r->pt[i], m);
        if (why) {
            if (bad_point) {
                *bad_point = i;
            }
            return why;
        }
    }
    return n ? NULL : "The recipe has no enabled point";
}
