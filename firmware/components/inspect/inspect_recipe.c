/*
 * Recipe and machine setup: defaults, list editing and checks (inspect_recipe.h). Portable C.
 */

#include <math.h>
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
    p->stroke_mm = INSPECT_CLICK_STROKE_MM;
    p->limit_gf = INSPECT_CLICK_LIMIT_GF;
    p->dwell_ms = 0;
    p->repeat = 1;
    p->mode = INSPECT_MODE_CLICK;
    p->click_min_pct = INSPECT_CLICK_MIN_PCT;
    p->click_drop_gf = INSPECT_CLICK_DROP_GF;
    p->click_rise_gf = INSPECT_CLICK_RISE_GF;
}

void inspect_press_set_mode(inspect_press_t *q, int mode)
{
    if (mode < 0 || mode >= INSPECT_MODE_COUNT || mode == q->mode) {
        return;
    }
    q->mode = (uint8_t)mode;
    if (mode == INSPECT_MODE_CLICK) {
        q->stroke_mm = INSPECT_CLICK_STROKE_MM;
        q->limit_gf = INSPECT_CLICK_LIMIT_GF;
        q->click_min_pct = INSPECT_CLICK_MIN_PCT;
        q->click_drop_gf = INSPECT_CLICK_DROP_GF;
        q->click_rise_gf = INSPECT_CLICK_RISE_GF;
    } else if (mode == INSPECT_MODE_LINEAR) {
        q->stroke_mm = INSPECT_LINEAR_STROKE_MM;
        q->limit_gf = INSPECT_CLICK_LIMIT_GF;
    }
}

bool inspect_press_set_key(inspect_press_t *q, char kind)
{
    switch (kind) {
    case 's': q->force_min_gf = INSPECT_SIDE_MIN_GF; q->force_max_gf = INSPECT_SIDE_MAX_GF; return true;
    case 'c': q->force_min_gf = INSPECT_CROWN_MIN_GF; q->force_max_gf = INSPECT_CROWN_MAX_GF; return true;
    case 'n': q->force_min_gf = 0.0f; q->force_max_gf = 0.0f; return true;
    default: return false;
    }
}

const char *inspect_press_key_text(const inspect_press_t *q)
{
    if (q->force_min_gf == INSPECT_SIDE_MIN_GF && q->force_max_gf == INSPECT_SIDE_MAX_GF) {
        return "Side key";
    }
    if (q->force_min_gf == INSPECT_CROWN_MIN_GF && q->force_max_gf == INSPECT_CROWN_MAX_GF) {
        return "Crown key";
    }
    return q->force_min_gf > 0.0f || q->force_max_gf > 0.0f ? "" : "-";
}

const char *inspect_mode_text(int mode)
{
    return mode == INSPECT_MODE_LINEAR ? "Linear" : "Click";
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
    m->search_mm = INSPECT_SEARCH_MM_DEF;
    m->clamp_ms = 300;
    m->fix_ms = 300;
    m->use_clamp = 0; /* only the fix solenoid (user, 2026-12-06) */
    m->use_clear = 0; /* Impact back to safe between the points until Clear far is taught */
    m->use_near = 0;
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
    p->repeat = p->repeat < 1 ? 1 : p->repeat > INSPECT_REPEAT_MAX ? INSPECT_REPEAT_MAX : p->repeat;
    p->stroke_mm = clampf(p->stroke_mm, 0.0f, INSPECT_STROKE_MM_MAX);
    p->mode = p->mode < INSPECT_MODE_COUNT ? p->mode : INSPECT_MODE_CLICK;
    p->click_min_pct = clampf(p->click_min_pct, 0.0f, 100.0f);
    p->force_min_gf = clampf(p->force_min_gf, 0.0f, INSPECT_FORCE_GF_MAX);
    p->force_max_gf = clampf(p->force_max_gf, 0.0f, INSPECT_FORCE_GF_MAX);
    p->click_drop_gf = clampf(p->click_drop_gf, 0.0f, INSPECT_FORCE_GF_MAX);
    p->click_rise_gf = clampf(p->click_rise_gf, 0.0f, INSPECT_FORCE_GF_MAX);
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
        p->near_next = p->near_next ? 1 : 0;
        if (!p->near_next) {
            p->near_key = 0;
        }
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
    m->search_mm = clampf(m->search_mm, 0.0f, INSPECT_SEARCH_MM_MAX);
    if (m->clamp_ms > INSPECT_SETTLE_MS_MAX) {
        m->clamp_ms = INSPECT_SETTLE_MS_MAX;
    }
    if (m->fix_ms > INSPECT_SETTLE_MS_MAX) {
        m->fix_ms = INSPECT_SETTLE_MS_MAX;
    }
    m->use_clamp = m->use_clamp ? 1 : 0;
    memset(m->reserved, 0, sizeof(m->reserved));
    m->use_clear = m->use_clear ? 1 : 0;
    m->use_near = m->use_near ? 1 : 0;
    memset(m->reserved2, 0, sizeof(m->reserved2));
}

bool inspect_impact_past(const inspect_machine_t *m, int32_t a, int32_t b)
{
    /* 64-bit: the difference of two int32 positions may not fit an int32. */
    return ((int64_t)b - a) * (m->impact_dir < 0 ? -1 : 1) > 0;
}

uint16_t inspect_near_key(const inspect_recipe_t *r, int i)
{
    if (i < 0 || i + 1 >= r->n_points) {
        return 0;
    }
    const int32_t v[4] = {r->pt[i].pos[INSPECT_AX_X], r->pt[i].pos[INSPECT_AX_A], r->pt[i + 1].pos[INSPECT_AX_X],
                          r->pt[i + 1].pos[INSPECT_AX_A]};
    uint32_t h = 2166136261u; /* FNV-1a over the 16 bytes, little end first */
    for (int k = 0; k < 4; k++) {
        const uint32_t u = (uint32_t)v[k];
        for (int b = 0; b < 4; b++) {
            h = (h ^ ((u >> (8 * b)) & 0xFFu)) * 16777619u;
        }
    }
    const uint16_t key = (uint16_t)(h ^ (h >> 16));
    return key ? key : 1;
}

bool inspect_near_valid(const inspect_recipe_t *r, int i)
{
    return i >= 0 && i + 1 < r->n_points && r->pt[i].near_next && r->pt[i].near_key == inspect_near_key(r, i);
}

bool inspect_near_used(const inspect_recipe_t *r, int i)
{
    return inspect_near_valid(r, i) && r->pt[i].enabled && r->pt[i + 1].enabled;
}

bool inspect_near_set(inspect_recipe_t *r, int i, bool on)
{
    if (i < 0 || i >= r->n_points || (on && i + 1 >= r->n_points)) {
        return false;
    }
    r->pt[i].near_next = on ? 1 : 0;
    r->pt[i].near_key = on ? inspect_near_key(r, i) : 0;
    return true;
}

static const char *point_check(const inspect_point_t *p, const inspect_machine_t *m)
{
    const inspect_press_t *q = &p->press;
    if (!inspect_impact_past(m, m->safe_impact, p->pos[INSPECT_AX_IMPACT])) {
        return "Start is behind Ready: check Ready or I+ / I-";
    }
    if (m->use_clear && !inspect_impact_past(m, m->clear_impact, p->pos[INSPECT_AX_IMPACT])) {
        return "Start is behind Clear far: teach Clear far again";
    }
    if (!(q->stroke_mm >= 0.01f)) {
        return "The travel past the contact must be above 0";
    }
    if (!(q->contact_gf > 0.0f)) {
        return "Contact force must be above 0";
    }
    if (!(q->limit_gf > q->contact_gf)) {
        return "Limit force must be above the contact force";
    }
    if (q->mode == INSPECT_MODE_CLICK) {
        if (q->force_max_gf > 0.0f && q->force_min_gf > q->force_max_gf) {
            return "Max Force: min is above max";
        }
        if (q->force_max_gf > 0.0f && !(q->limit_gf > q->force_max_gf)) {
            return "Limit force must be above Max Force max";
        }
        if (!(q->click_drop_gf >= 1.0f)) {
            return "Click drop must be 1 gf or more";
        }
        if (!(q->click_rise_gf >= 1.0f)) {
            return "Rise after B must be 1 gf or more";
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
    if (m->use_clear && inspect_impact_past(m, m->clear_impact, m->safe_impact)) {
        return "Clear far is behind Ready: teach it again";
    }
    if (m->use_near && inspect_impact_past(m, m->near_impact, m->safe_impact)) {
        return "Clear near is behind Ready: teach it again";
    }
    if (m->use_near && m->use_clear && inspect_impact_past(m, m->near_impact, m->clear_impact)) {
        return "Clear near is behind Clear far: teach one of them again";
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

/* Impact position `c` lies at least approach_mm + INSPECT_CLEAR_MARGIN_MM behind Start of point p. */
static bool clear_of(const inspect_machine_t *m, double upm, const inspect_point_t *p, int32_t c)
{
    const double back = ((double)m->approach_mm + (double)INSPECT_CLEAR_MARGIN_MM) * upm;
    const int64_t limit = (int64_t)p->pos[INSPECT_AX_IMPACT] - (int64_t)llround(back) * (m->impact_dir < 0 ? -1 : 1);
    return ((int64_t)c - limit) * (m->impact_dir < 0 ? -1 : 1) <= 0;
}

const char *inspect_clear_check(const inspect_recipe_t *r, const inspect_machine_t *m, double impact_units_per_mm,
                                int only, int *bad_point)
{
    if (bad_point) {
        *bad_point = -1;
    }
    if (!(impact_units_per_mm > 0.0) || only >= r->n_points) {
        return NULL;
    }
    for (int i = 0; i < r->n_points; i++) {
        if (only >= 0 ? i != only : !r->pt[i].enabled) {
            continue;
        }
        int bad = -1;
        const char *why = NULL;
        if (m->use_clear && !clear_of(m, impact_units_per_mm, &r->pt[i], m->clear_impact)) {
            bad = i;
            why = "Clear far is less than 1 mm behind the standby: teach it further back";
        } else if (only < 0 && m->use_near && inspect_near_used(r, i)) {
            bad = !clear_of(m, impact_units_per_mm, &r->pt[i], m->near_impact)       ? i
                  : !clear_of(m, impact_units_per_mm, &r->pt[i + 1], m->near_impact) ? i + 1
                                                                                     : -1;
            why = bad >= 0 ? "Clear near is less than 1 mm behind the standby: teach it further back" : NULL;
        }
        if (why) {
            if (bad_point) {
                *bad_point = bad;
            }
            return why;
        }
    }
    return NULL;
}
