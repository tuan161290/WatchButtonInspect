/*
 * HMI simulator: stand-ins for the inspection service (inspect.h) and the load cell (loadcell.h).
 * The 12 points of the phone frame (inspect_recipe_phone()), taught, and a calibrated load cell, so the
 * Home and Teaching pages show realistic values. The portable inspect_recipe.c and inspect_seq.c (texts)
 * are compiled for real. The forces are made up (s_btn): P2 clicks too soft, P6 too hard.
 *
 * Without a variable: a cycle is running, P5 is being pressed. In the environment:
 *   SIM_POINT=n  P<n> is being pressed, those before it are measured
 *   SIM_NG=1     the cycle has ended, NG at P2 and P6; with SIM_OK=1 too: every point OK; with SIM_READY=1
 *                too: nothing measured yet; with SIM_TEST=1 too: a Test of P1 has just ended
 *   SIM_FRESH=1  no point is taught (a new machine); SIM_TAUGHT=n: only P1 to P<n>
 *   SIM_UNHOMED=1  not homed; SIM_ERROR=n  inspect_err_t n waits for Reset (SIM_ERR_AXIS=role); SIM_EMG=1  the
 *                emergency stop; SIM_NOWATCH=1  no phone on the sensor; SIM_BYPASS=1  the sensor is not checked
 *   SIM_NOBUS=1  the drives are not connected
 *   SIM_STOPPED=1  the cycle was stopped at the point pressed; SIM_INIT=1  an Init runs
 *   SIM_TOUCH=1  MANUAL: the probe is on the key; SIM_OFF=1  the servos are off
 * In MANUAL (inspect_auto_set()) nothing runs and nothing is measured.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ecat_axis.h"
#include "inspect.h"
#include "loadcell.h"
#include "lvgl.h"

static inspect_recipe_t s_r;
static inspect_machine_t s_m;
static bool s_init;

/* Each point's button: the force it clicks at (gf), how far that falls, the contact against Start (mm) */
static const struct {
    float a_gf, fall, contact;
} s_btn[INSPECT_PHONE_POINTS] = {
    {341, .43f, .008f}, {279, .41f, .031f}, {352, .44f, -.012f}, {336, .42f, .015f},
    {348, .45f, .020f}, {397, .43f, .004f}, {372, .40f, .011f}, {361, .42f, .026f},
    {384, .43f, -.006f}, {379, .44f, .018f}, {366, .41f, .009f}, {391, .42f, .022f},
};

static bool env_on(const char *name)
{
    const char *e = getenv(name);
    return e && *e && *e != '0';
}

static float btn_a(int p)
{
    return env_on("SIM_OK") && p == 1 ? 338.0f : env_on("SIM_OK") && p == 5 ? 357.0f : s_btn[p].a_gf;
}

static void init(void)
{
    if (s_init) {
        return;
    }
    s_init = true;
    inspect_machine_defaults(&s_m);
    s_m.safe_impact = 2000;
    s_m.load_pos[0] = 5000;
    s_m.load_pos[1] = 0;
    inspect_recipe_phone(&s_r, "Phone Frame");
    if (env_on("SIM_FRESH")) {
        return;
    }
    static const int32_t x[INSPECT_PHONE_POINTS] = {24100, 27400, 30700, 35200, 38500, 41800,
                                                    57600, 61000, 64400, 75300, 78900, 82500};
    for (int i = 0; i < INSPECT_PHONE_POINTS; i++) {
        s_r.pt[i].pos[INSPECT_AX_Y] = x[i];
        s_r.pt[i].pos[INSPECT_AX_A] = 0;
        s_r.pt[i].pos[INSPECT_AX_IMPACT] = 11000 + 40 * (i / 3);
        if (getenv("SIM_TAUGHT") && i >= atoi(getenv("SIM_TAUGHT"))) {
            memset(s_r.pt[i].pos, 0, sizeof(s_r.pt[i].pos));
        }
    }
    /* Clear far 8 mm, Clear near 9.5 mm (1 mm behind the standby), used within a key */
    s_m.use_clear = 1;
    s_m.clear_impact = 8000;
    s_m.use_near = 1;
    s_m.near_impact = 9500;
    for (int i = 0; i + 1 < INSPECT_PHONE_POINTS; i++) {
        inspect_near_set(&s_r, i, i % 3 != 2);
    }
}

/* The point being pressed; INSPECT_PHONE_POINTS: the cycle has ended; -1: it has not begun */
static bool s_auto = true;

bool inspect_auto(void)
{
    return s_auto;
}

static bool idle(void)
{
    return env_on("SIM_ERROR") || env_on("SIM_UNHOMED") || env_on("SIM_EMG") || env_on("SIM_NOWATCH") || env_on("SIM_NOBUS");
}

static int cur_point(void)
{
    if (!s_auto && !env_on("SIM_NG")) {
        return -1;
    }
    if (env_on("SIM_READY") || env_on("SIM_FRESH") || env_on("SIM_TAUGHT") || idle()) {
        return -1;
    }
    if (env_on("SIM_NG")) {
        return INSPECT_PHONE_POINTS;
    }
    const char *e = getenv("SIM_POINT");
    return e && *e ? atoi(e) - 1 : 4;
}

/* Past the contact: the top A of the click, its bottom B, where the press ends */
#define A_MM   0.24
#define B_MM   0.30
#define END_MM 0.37

static bool s_clamp, s_fix; /* by hand (inspect_hold, inspect_valve) */

esp_err_t inspect_valve(bool fix, bool on)
{
    *(fix ? &s_fix : &s_clamp) = on;
    return ESP_OK;
}

esp_err_t inspect_hold(bool on)
{
    s_clamp = on && s_m.use_clamp;
    s_fix = on;
    return ESP_OK;
}

void inspect_view(inspect_view_t *out)
{
    init();
    memset(out, 0, sizeof(*out));
    out->bus_ok = !env_on("SIM_NOBUS");
    const int32_t pos[INSPECT_AX_COUNT] = {
        [INSPECT_AX_Y] = 38500, [INSPECT_AX_IMPACT] = env_on("SIM_TOUCH") || s_auto ? 11214 : 9500}; /* AX1 and AX2 of sim_machine.c */
    static ecat_axes_status_t drives;
    ecat_axes_read(&drives);
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        const bool fitted = inspect_axis_fitted(&s_m, i);
        const ecat_axis_status_t *d = NULL;
        for (int k = 0; k < drives.n_axes; k++) {
            d = strcmp(drives.axis[k].name, s_m.axis[i]) == 0 ? &drives.axis[k] : d;
        }
        out->ax[i] = (inspect_axis_view_t){
            .fitted = fitted, .present = fitted && d, .enabled = fitted && d && d->enabled,
            .fault = fitted && d && d->cia_state == ECAT_CIA_FAULT, .homed = fitted && !env_on("SIM_UNHOMED"),
            .pos = pos[i]};
        memcpy(out->ax[i].name, s_m.axis[i], sizeof(out->ax[i].name));
    }
    out->force_ok = !env_on("SIM_NOFORCE"); /* SIM_NOFORCE: the ADC does not answer */
    out->force_gf = 212.6f;
    out->slot = 0;
    inspect_status_t *st = &out->seq;
    const int cur = cur_point();
    st->run = INSPECT_RUN_CYCLE;
    st->busy = cur >= 0 && cur < INSPECT_PHONE_POINTS;
    st->state = st->busy ? INSPECT_ST_PRESS : INSPECT_ST_IDLE;
    st->point = st->busy ? cur : -1;
    st->press = 1;
    st->err_axis = -1;
    st->cycles = 128;
    st->run_ms = 2100 + 2400 * (cur > 0 ? cur : 0);
    st->tact_ms = 30100;
    st->fix = st->busy || s_fix; /* a cycle holds the phone */
    st->clamp = (st->busy && s_m.use_clamp) || s_clamp;
    st->n_ok = 121;
    st->n_ng = 7;
    if (!st->busy) {
        out->force_gf = getenv("SIM_FORCE") ? (float)atof(getenv("SIM_FORCE")) : 0.2f; /* the resting force shown */
    }
    out->manual = !s_auto;
    out->held = st->fix && st->clamp && !env_on("SIM_NOCLAMP");
    out->emergency = env_on("SIM_EMG");
    out->no_watch = env_on("SIM_NOWATCH");
    if (!s_auto && env_on("SIM_TOUCH")) {
        out->touching = true;
        out->force_gf = 34.2f;
    }
    if (env_on("SIM_STOPPED")) {
        st->busy = false;
        st->state = INSPECT_ST_IDLE;
        st->clamp = st->fix = true;
        out->force_gf = 0.2f;
    } else if (env_on("SIM_INIT")) {
        st->run = INSPECT_RUN_INIT;
        st->busy = true;
        st->state = INSPECT_ST_UNLOAD;
        st->point = -1;
        return;
    } else if (cur == -1 || cur >= INSPECT_PHONE_POINTS) {
        st->done = true; /* nothing was stopped short */
    }
    if (env_on("SIM_ERROR")) {
        st->state = INSPECT_ST_ERROR;
        st->error = (uint8_t)atoi(getenv("SIM_ERROR"));
        st->grip_bad = 1; /* SIM_ERROR=24: clamp 1 not closed */
        st->grip_on = true;
        st->err_axis = getenv("SIM_ERR_AXIS") ? (int8_t)atoi(getenv("SIM_ERR_AXIS")) : -1;
    }
    /* The points before it measured: a Click press, judged as inspect_seq.c does */
    bool ng = false;
    for (int p = 0; p < cur; p++) {
        const inspect_press_t *q = &s_r.pt[p].press;
        inspect_result_t *r = &st->res[p];
        const float a = btn_a(p), contact = s_btn[p].contact;
        *r = (inspect_result_t){.status = INSPECT_RES_DONE, .presses = 1, .mode = INSPECT_MODE_CLICK,
                                .stroke_mm = q->stroke_mm,
                                .contact_pos = s_r.pt[p].pos[INSPECT_AX_IMPACT] + (int32_t)lroundf(contact * 1000.0f),
                                .contact_mm = contact, .travel_mm = (float)END_MM, .click = true};
        r->click_a_gf = a;
        r->click_a_mm = contact + (float)A_MM;
        r->click_b_gf = a * (1.0f - s_btn[p].fall);
        r->click_b_mm = contact + (float)B_MM;
        r->click_pct = 100.0f * s_btn[p].fall;
        r->peak_gf = a;
        r->ms = 2400;
        r->verdict = inspect_press_rate_ok(q, r->click_pct) && a >= q->force_min_gf && a <= q->force_max_gf ? INSPECT_V_OK
                                                                                                      : INSPECT_V_NG;
        if (env_on("SIM_OVER") && (p == 1 || p == 3)) { /* P2 stopped at the limit force, P4 hit before the press */
            r->limit_hit = true;
            r->click = false;
            r->verdict = INSPECT_V_NG;
            r->presses = p == 1;
            r->peak_gf = p == 1 ? 1007.0f : 561.0f;
            r->limit_mm = p == 1 ? 0.545f : -0.865f;
        }
        ng = ng || r->verdict == INSPECT_V_NG;
    }
    if (cur == INSPECT_PHONE_POINTS) {
        st->done = true;
        st->verdict = ng ? INSPECT_V_NG : INSPECT_V_OK;
        if (env_on("SIM_TEST")) { /* a Test of P1 just ended: the contact 0.246 mm before Start */
            memset(&st->res[1], 0, sizeof(st->res) - sizeof(st->res[0]));
            st->test = true;
            st->res[0].contact_pos = s_r.pt[0].pos[INSPECT_AX_IMPACT] - 246;
            st->res[0].contact_mm = -0.246f;
        }
    } else if (cur >= 0) {
        st->res[cur].ms = 1300;
    }
}

void inspect_axis_scale(int role, double *units_per_pos, const char **unit)
{
    *units_per_pos = role == INSPECT_AX_A ? 100.0 : 1000.0;
    *unit = role == INSPECT_AX_A ? "deg" : "mm";
}

/* Force of button p, x mm past its contact: up to the click, the fall, then slowly up again */
static float btn_gf(int p, double x)
{
    const double a = btn_a(p), b = a * (1.0 - s_btn[p].fall);
    if (x <= 0) {
        return 0.0f;
    }
    if (x < A_MM) {
        const double u = x / A_MM;
        return (float)(a * (1.18 * u - 0.18 * u * u * u)); /* bends a little towards the top */
    }
    if (x < B_MM) {
        return (float)(a + (b - a) * (x - A_MM) / (B_MM - A_MM));
    }
    return (float)(b + (x - B_MM) * 300.0);
}

/* The points before cur_point() measured, that one pressed as far as the click. Against time: from the
 * standby (approach_mm before Start) at press_mm_s to the end of the press, then back fast, as
 * inspect_seq.c records it. */
bool inspect_curve(int point, inspect_curve_t *out)
{
    if (point < 0 || point >= INSPECT_MAX_POINTS) {
        return false;
    }
    init();
    memset(out, 0, sizeof(*out));
    const int cur = cur_point();
    const bool test = env_on("SIM_TEST") && point > 0;
    const bool done = point < cur && point < INSPECT_PHONE_POINTS && !test, now = point == cur;
    out->at_end_ms = out->back_ms = out->click_ms[0] = out->click_ms[1] = NAN;
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        out->press[b] = out->release[b] = out->pos[b] = NAN;
    }
    if (!done && !now) {
        return true; /* cleared at the start of the cycle: seq 0 */
    }
    const inspect_press_t *q = &s_r.pt[point].press;
    const double v = q->press_mm_s / 1000.0, sb = -s_m.approach_mm, vb = 8.0 * v; /* mm/ms, mm */
    const double contact = s_btn[point].contact, end = contact + END_MM;
    const double t_end = (end - sb) / v;
    out->seq = 1;
    out->end_ms = (float)(t_end + (end - sb) / vb);
    out->bin_ms = (float)(1.25 * out->end_ms / INSPECT_CURVE_BINS);
    if (done) {
        out->at_end_ms = out->back_ms = (float)t_end;
        out->click_ms[0] = (float)((contact + A_MM - sb) / v);
        out->click_ms[1] = (float)((contact + B_MM - sb) / v);
    }
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        const double t = (b + 0.5) * out->bin_ms;
        const bool back = t >= t_end;
        const double x = back ? end - (t - t_end) * vb : sb + t * v;
        if (t > out->end_ms || (now && (back || x > contact + 0.15))) {
            continue;
        }
        const float f = btn_gf(point, x - contact);
        out->pos[b] = (float)x;
        if (back) {
            out->release[b] = f > 25.0f ? f - 25.0f : 0.0f;
        } else {
            out->press[b] = f;
        }
    }
    return true;
}

inspect_err_t inspect_run(const inspect_request_t *rq, const char **why)
{
    (void)rq;
    if (why) {
        *why = "";
    }
    return getenv("SIM_NOWATCH") ? INSPECT_ERR_NO_WATCH : INSPECT_ERR_NONE; /* scene main_start */
}

inspect_err_t inspect_auto_set(bool on, const char **why)
{
    if (why) {
        *why = "";
    }
    s_auto = on;
    return INSPECT_ERR_NONE;
}

inspect_jog_t inspect_jog_ask(const char *axis, double travel, float *max_mm_s)
{
    (void)axis;
    (void)travel;
    if (max_mm_s) {
        *max_mm_s = 0.0f;
    }
    return INSPECT_JOG_OK;
}

esp_err_t inspect_force_zero(void)
{
    return ESP_OK;
}

void inspect_stop(void)
{
}

void inspect_reset(void)
{
    printf("inspect_reset\n");
    _putenv("SIM_ERROR="); /* cleared, as on the machine */
}

void inspect_recipe_get(inspect_recipe_t *out)
{
    init();
    *out = s_r;
}

esp_err_t inspect_recipe_put(const inspect_recipe_t *r)
{
    s_r = *r;
    inspect_recipe_sanitize(&s_r);
    return ESP_OK;
}

esp_err_t inspect_recipe_select(uint8_t slot)
{
    (void)slot;
    return ESP_OK;
}

const char *inspect_check(const inspect_recipe_t *r, const inspect_machine_t *m, int point, int *bad_point)
{
    const char *why = inspect_recipe_check(r, m, point, bad_point);
    return why ? why : inspect_clear_check(r, m, 1000.0, point, bad_point);
}

void inspect_machine_get(inspect_machine_t *out)
{
    init();
    *out = s_m;
}

esp_err_t inspect_machine_put(const inspect_machine_t *m)
{
    s_m = *m;
    return ESP_OK;
}

void loadcell_status(loadcell_status_t *out)
{
    memset(out, 0, sizeof(*out));
    out->found = out->running = out->calibrated = true;
    out->found = !env_on("SIM_NOFORCE");
    out->counts_per_gf = 716.0f;
    out->gf = 212.6f;
    out->rate_sps = 1000;
}

/* A press every 3 s (ramp to 150 gf, click to 90 gf, release) with 1 gf of noise, 1000 SPS on
 * the LVGL clock. */
int loadcell_samples(uint32_t *next, loadcell_sample_t *out, int max)
{
    static uint32_t rng = 1;
    static float avg;
    const uint32_t now = lv_tick_get();
    if (*next == 0 || now - *next > 256) {
        *next = now > 256 ? now - 256 : 1;
    }
    int n = 0;
    while (*next < now && n < max) {
        const uint32_t t = *next % 3000;
        float f = t < 800 ? 150.0f * t / 800 : t < 830 ? 150.0f - 60.0f * (t - 800) / 30 : t < 1300 ? 90.0f + (t - 830) * 0.05f : t < 1800 ? 113.5f * (1800 - t) / 500 : 0.0f;
        float u = 0;
        for (int k = 0; k < 4; k++) {
            rng = rng * 1103515245u + 12345u;
            u += (float)(rng >> 8) / 16777216.0f - 0.5f;
        }
        f += u * 1.73f;
        avg += (f - avg) * 0.2f;
        out[n++] = (loadcell_sample_t){.t_us = *next * 1000u, .gf = f, .avg_gf = avg};
        (*next)++;
    }
    return n;
}

static int s_filter = 10;

int loadcell_filter(void)
{
    return s_filter;
}

esp_err_t loadcell_set_filter(int n)
{
    s_filter = n;
    return ESP_OK;
}

/* ---- Operator panel (panel.h): EMG and STOP closed, START left pressed, a phone, a cycle running;
 *      SIM_IOB_OFFLINE=1 in the environment: the IO board does not answer. No holding brake on
 *      this machine; FIX on OUT14, CLAMP on OUT12. ---- */

#include <stdlib.h>
#include "panel.h"

static bool iob_offline(void)
{
    const char *e = getenv("SIM_IOB_OFFLINE");
    return e && *e == '1';
}

static bool s_force;
static bool s_forced[PANEL_OUT_COUNT];
static panel_cfg_t s_pcfg = {.stop_nc = true, .use_watch = true, .buzzer = true, .fix_ch = 1, .clamp_ch = 12, .clamp_sw = true};

void panel_status(panel_status_t *out)
{
    static const bool closed[PANEL_IN_COUNT] = {true, true, false, true, false, true};
    inspect_view_t iv;
    inspect_view(&iv);
    const bool sees[4] = {iv.seq.clamp && !getenv("SIM_NOCLAMP"), !iv.seq.clamp, iv.seq.fix, !iv.seq.fix}; /* B1 to B4 */
    static const bool outs[PANEL_OUT_COUNT] = {false, false, true, false, false, false, true, true, true};
    out->link_ok = !iob_offline();
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        out->closed[i] = out->link_ok && (i >= PANEL_IN_B1 ? sees[i - PANEL_IN_B1] : closed[i]) && !(i == PANEL_IN_STOP && getenv("SIM_STOP")); /* STOP open */
        out->active[i] = panel_in_info(i).nc ? !out->closed[i] : out->closed[i];
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        out->out[o] = s_force ? s_forced[o] : outs[o];
    }
    out->force = s_force;
    out->brake_manual = getenv("SIM_BRAKE") != NULL;
}

void panel_last_refusal(panel_refusal_t *out)
{
    memset(out, 0, sizeof(*out));
}

esp_err_t panel_force_mode(bool on)
{
    s_force = on;
    return ESP_OK;
}

esp_err_t panel_force_set(panel_out_t o, bool on)
{
    s_forced[o] = on;
    return s_force ? ESP_OK : ESP_ERR_INVALID_STATE;
}

static uint16_t s_spare; /* forced terminals nothing uses */

esp_err_t panel_force_ch(int ch, bool on)
{
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        if (panel_out_info(o).ch == ch) {
            return panel_force_set(o, on);
        }
    }
    s_spare = (uint16_t)(on ? s_spare | (1u << ch) : s_spare & ~(1u << ch));
    return s_force ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void panel_link(panel_link_t *out)
{
    panel_status_t p;
    panel_status(&p);
    memset(out, 0, sizeof(*out));
    out->ok = p.link_ok;
    out->last_error = "";
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        out->inputs |= (uint16_t)(p.closed[i] << panel_in_info(i).ch);
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        const int ch = panel_out_info(o).ch;
        out->outputs |= ch >= 0 ? (uint16_t)(p.out[o] << ch) : 0;
    }
    out->outputs |= s_force ? s_spare : 0;
}

void panel_cfg_get(panel_cfg_t *out)
{
    static bool init;
    if (!init) {
        init = true;
        s_pcfg.use_watch = !env_on("SIM_BYPASS");
    }
    *out = s_pcfg;
}

esp_err_t panel_cfg_set(const panel_cfg_t *cfg)
{
    s_pcfg = *cfg;
    return ESP_OK;
}

const char *panel_in_name(panel_in_t i)
{
    static const char *const n[PANEL_IN_COUNT] = {"EMG", "START left", "START right", "STOP", "RESET", "PHONE"};
    return n[i];
}

const char *panel_out_name(panel_out_t o)
{
    static const char *const n[PANEL_OUT_COUNT] = {"OK lamp", "NG lamp", "START L lamp", "STOP lamp", "START R lamp", "BUZZER", "CLAMP", "FIX", "BRAKE"};
    return n[o];
}

panel_io_info_t panel_in_info(panel_in_t i)
{
    static const int ch[PANEL_IN_COUNT] = {0, 2, 4, 10, 12, 9, 1, 3, 5, 7};
    return (panel_io_info_t){.ch = ch[i], .nc = i == PANEL_IN_EMG || (i == PANEL_IN_STOP && s_pcfg.stop_nc)};
}

panel_io_info_t panel_out_info(panel_out_t o)
{
    return (panel_io_info_t){.ch = o == PANEL_OUT_BRAKE ? -1 : o == PANEL_OUT_FIX ? s_pcfg.fix_ch : 2 * (int)o};
}

const char *panel_brake_axis(void)
{
    return NULL;
}

esp_err_t panel_brake_hold(const char **why)
{
    if (why) {
        *why = "";
    }
    return ESP_OK;
}

/* ---- Load cell calibration (loadcell.h) ---- */

void loadcell_tare(void)
{
}

esp_err_t loadcell_set_calibration(float counts_per_gf, int32_t zero)
{
    (void)counts_per_gf;
    (void)zero;
    return ESP_OK;
}

esp_err_t loadcell_measure_begin(int n)
{
    (void)n;
    return ESP_OK;
}

bool loadcell_measure_poll(int32_t *out)
{
    *out = 0;
    return false;
}

float loadcell_scale_from_sheet(float capacity_gf, float mv_per_v)
{
    return capacity_gf > 0 && mv_per_v > 0 ? (float)(mv_per_v * 1e-3 * 128.0 * 8388608.0 / capacity_gf) : 0.0f;
}

esp_err_t loadcell_calibrate_sheet(float capacity_gf, float mv_per_v, bool negative)
{
    (void)capacity_gf;
    (void)mv_per_v;
    (void)negative;
    return ESP_OK;
}

void loadcell_sheet(float *capacity_gf, float *mv_per_v)
{
    *capacity_gf = 3000.0f;
    *mv_per_v = 0.973f;
}

/* ---- Results (result.h) ---- */

#include <stdio.h>
#include "result.h"

static result_cfg_t s_rcfg = {.save_usb = true, .need_qr = true, .baud = 9600, .save_card = true};

void result_status(result_status_t *out)
{
    const bool no_disk = getenv("SIM_NG") != NULL;
    *out = (result_status_t){.disk = no_disk ? RESULT_DISK_NONE : RESULT_DISK_OK, .total_mb = 29800, .free_mb = 29120,
                             .file = "20261227_Phone_Frame.csv", .written = 128, .waiting = no_disk ? 3 : 0,
                             .qr = "R9XT70A1B2C3", .total = 128, .ok = 121, .ng = 7};
    if (getenv("SIM_COUNT")) { /* SIM_COUNT=<OK count>: large counts */
        out->ok = (uint32_t)atoi(getenv("SIM_COUNT"));
        out->total = out->ok + out->ng;
    }
    /* the history in flash: SIM_COPY=1 a copy running, 2 done */
    out->hist_ok = true;
    out->hist_count = 8432;
    out->hist_new = 1250;
    out->hist_used_pct = 13;
    out->hist_first = (struct tm){.tm_year = 126, .tm_mon = 10, .tm_mday = 18};
    out->hist_last = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 15};
    /* the memory card of the Lume: SIM_CARD=none, full, wait (phones to write) or bad */
#ifdef SIM_LUME
    out->card_fitted = true;
#endif
    const char *card = getenv("SIM_CARD");
    const char how = card ? card[0] : ' ';
    out->card = how == 'n' ? RESULT_DISK_NONE : how == 'b' ? RESULT_DISK_BAD : RESULT_DISK_OK;
    out->card_error = out->card_full = how == 'f';
    out->card_total_mb = 29800;
    out->card_free_mb = how == 'f' ? 0 : 29730;
    out->card_waiting = how == ' ' ? 0 : 1250;
    snprintf(out->card_file, sizeof(out->card_file), "20261227_Phone_Frame.csv");
    const char *copy = getenv("SIM_COPY"); /* 3, 4, 5: the card's copy running, done, failed */
    if (copy && copy[0] >= '3') {
        out->copy_card = true;
        out->copy = copy[0] == '3' ? RESULT_COPY_RUNNING : copy[0] == '4' ? RESULT_COPY_DONE : RESULT_COPY_FAILED;
        out->copy_done = copy[0] == '4' ? 36 : 12;
        out->copy_total = 36;
        out->copy_written = 5;
        snprintf(out->copy_why, sizeof(out->copy_why), "Writing to the USB disk failed (pulled out?)");
    } else if (copy) {
        out->copy = copy[0] == '1' ? RESULT_COPY_RUNNING : RESULT_COPY_DONE;
        out->copy_done = copy[0] == '1' ? 600 : 1250;
        out->copy_total = 1250;
    }
}

void result_copy(bool all)
{
    (void)all;
}

void result_copy_card(void)
{
}

void result_card_eject(void)
{
}

void result_cfg_get(result_cfg_t *out)
{
    *out = s_rcfg;
}

esp_err_t result_cfg_set(const result_cfg_t *cfg)
{
    s_rcfg = *cfg;
    return ESP_OK;
}

void result_qr_set(const char *qr)
{
    (void)qr;
}

void result_eject(void)
{
}

void result_counter_reset(void)
{
}

bool result_disk_missing(const result_cfg_t *cfg, const result_status_t *st)
{
    return cfg->save_usb && (st->disk != RESULT_DISK_OK || st->write_error);
}

/* History: the 128 phones of the counter, 7 of them NG at one point (its Max Force out of the range);
 * one about every 33 s up to 11:20:05. SIM_HIST_EMPTY: none since power on. */
#define SIM_HIST_N 128

static bool hist_ng(uint32_t seq)
{
    static const uint32_t ng[] = {128, 119, 97, 76, 52, 31, 9};
    for (size_t i = 0; i < sizeof(ng) / sizeof(ng[0]); i++) {
        if (ng[i] == seq) {
            return true;
        }
    }
    return false;
}

uint32_t result_hist_seq(void)
{
    return getenv("SIM_HIST_EMPTY") ? 0 : SIM_HIST_N;
}

bool result_hist_get(uint32_t i, result_rec_t *out)
{
    const uint32_t n = result_hist_seq();
    if (i >= n || i >= RESULT_HIST_MAX) {
        return false;
    }
    init();
    const uint32_t seq = n - i;
    memset(out, 0, sizeof(*out));
    int back_s = 0;
    for (uint32_t k = n; k > seq; k--) {
        back_s += 31 + (int)(k * 7 % 5);
    }
    out->local = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 8, .tm_hour = 11, .tm_min = 20, .tm_sec = 5 - back_s,
                             .tm_isdst = -1};
    (void)mktime(&out->local);
    snprintf(out->qr, sizeof(out->qr), "R9XT%08X", (unsigned)(seq * 2654435761u));
    snprintf(out->model, sizeof(out->model), "%s", s_r.name);
    out->seq = seq;
    out->counter = seq;
    out->tact_ms = 29600 + seq * 37 % 1100;
    const bool ng = hist_ng(seq);
    out->verdict = ng ? INSPECT_V_NG : INSPECT_V_OK;
    for (int p = 0; p < s_r.n_points; p++) {
        if (!s_r.pt[p].enabled) {
            continue; /* left out of the cycle: not in the record */
        }
        const inspect_press_t *q = &s_r.pt[p].press;
        result_pt_t *o = &out->pt[out->n++];
        const float noise = (float)((int)((seq * 31 + p * 7) % 11) - 5) * 0.6f;
        o->no = (uint8_t)(p + 1);
        o->mode = q->mode;
        o->click = true;
        o->a_gf = btn_a(p) + noise + (p == 1 ? 55.0f : p == 5 ? -40.0f : 0.0f); /* P2 and P6 in the range too */
        if (ng && p == (int)(seq * 5 % 12)) {
            o->a_gf = seq % 2 ? q->force_max_gf + 11.0f : q->force_min_gf - 9.0f;
        }
        o->b_gf = o->a_gf * (1.0f - s_btn[p].fall);
        o->pct = 100.0f * (o->a_gf - o->b_gf) / o->a_gf;
        o->peak_gf = o->a_gf;
        o->travel_mm = (float)END_MM;
        o->verdict = inspect_press_rate_ok(q, o->pct) && o->a_gf >= q->force_min_gf && o->a_gf <= q->force_max_gf
                         ? INSPECT_V_OK
                         : INSPECT_V_NG;
    }
    return true;
}
