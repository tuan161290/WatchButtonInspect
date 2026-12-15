/*
 * HMI simulator: stand-ins for the inspection service (inspect.h) and the load cell (loadcell.h).
 * A 4-button recipe, a cycle running at point 2 with point 1 measured, and a calibrated load cell,
 * so the Main and Teaching pages show realistic values. The portable inspect_recipe.c and
 * inspect_seq.c (texts) are compiled for real.
 *
 * The customer's method (inspect_recipe.h): HOME, BACK and BOTTOM Click, TOP Linear. HOME's click is
 * (180 - 105) / 180 = 41.7 %, NG below 35 %; SIM_CLICK=ok makes its limit 45 % (OK). SIM_POINTS=n: n
 * points instead, all enabled.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "inspect.h"
#include "loadcell.h"
#include "lvgl.h"

static inspect_recipe_t s_r;
static inspect_machine_t s_m;
static bool s_init;

static float tactile_gf(double x);

static void init(void)
{
    if (s_init) {
        return;
    }
    s_init = true;
    inspect_machine_defaults(&s_m);
    s_m.safe_impact = 2000;
    s_m.load_pos[0] = 60000;
    s_m.load_pos[1] = 0;
    inspect_recipe_init(&s_r, "Watch 7 44mm");
    const int32_t pts[4][3] = {{120500, 9000, 11000}, {120500, 27000, 11400}, {96000, 9000, 10800}, {96000, 27000, 10900}};
    static const char *const names[4] = {"HOME", "BACK", "TOP", "BOTTOM"};
    const char *np = getenv("SIM_POINTS"); /* SIM_POINTS=n: n points, all enabled (Main: a card each) */
    const int n = np ? atoi(np) : 4;
    for (int i = 0; i < n && i < INSPECT_MAX_POINTS; i++) {
        inspect_recipe_add(&s_r, -1, names[i % 4], pts[i % 4]);
        inspect_press_set_mode(&s_r.pt[i].press, i % 4 == 2 ? INSPECT_MODE_LINEAR : INSPECT_MODE_CLICK);
    }
    if (!np) {
        s_r.pt[3].enabled = 0;
    }
    s_r.pt[3].enabled = 0;
    /* HOME's click (35-45 %) NG unless SIM_CLICK=ok: OK from 45 %, else from 30 % */
    const bool ck_ok = getenv("SIM_CLICK") && strcmp(getenv("SIM_CLICK"), "ok") == 0;
    s_r.pt[0].press.click_min_pct = ck_ok ? 30.0f : 45.0f;
    /* BACK as a Side key on a small scale: the Max Force band on its chart */
    s_r.pt[1].press.force_min_gf = 150.0f;
    s_r.pt[1].press.force_max_gf = 210.0f;
    /* Clear far 8 mm, Clear near 9.5 mm (1 mm behind the standby of HOME), HOME to BACK by Clear near */
    s_m.use_clear = 1;
    s_m.clear_impact = 8000;
    s_m.use_near = 1;
    s_m.near_impact = 9500;
    inspect_near_set(&s_r, 0, true);
}

/* Where the Click press of the tactile button stops: the force 20 gf (Rise after B) over B */
#define CLICK_END_MM 0.383

static bool s_held; /* Hold watch (inspect_hold) */

esp_err_t inspect_hold(bool on)
{
    s_held = on;
    return ESP_OK;
}

void inspect_view(inspect_view_t *out)
{
    init();
    memset(out, 0, sizeof(*out));
    out->bus_ok = true;
    const int32_t pos[3] = {120500, 27000, 11482};
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        out->ax[i] = (inspect_axis_view_t){.present = true, .enabled = true, .homed = true, .pos = pos[i]};
        memcpy(out->ax[i].name, s_m.axis[i], sizeof(out->ax[i].name));
    }
    out->force_ok = true;
    out->force_gf = 152.3f;
    out->slot = 0;
    inspect_status_t *st = &out->seq;
    st->state = INSPECT_ST_PRESS;
    st->run = INSPECT_RUN_CYCLE;
    st->busy = true;
    st->point = 1;
    st->press = 1;
    st->err_axis = -1;
    st->cycles = 128;
    st->run_ms = 23400;
    st->tact_ms = 48300;
    st->fix = true; /* a cycle holds the watch */
    st->clamp = s_m.use_clamp;
    /* HOME measured: a Click press of the tactile button, judged as inspect_seq.c does */
    const inspect_press_t *q = &s_r.pt[0].press;
    inspect_result_t *r = &st->res[0];
    *r = (inspect_result_t){.status = INSPECT_RES_DONE, .presses = 1, .mode = INSPECT_MODE_CLICK,
                            .stroke_mm = q->stroke_mm, .contact_pos = 12008, .contact_mm = 0.008f,
                            .travel_mm = (float)(CLICK_END_MM - 0.008), .click = true};
    r->click_a_gf = tactile_gf(0.25);
    r->click_a_mm = 0.25f;
    r->click_b_gf = tactile_gf(0.31);
    r->click_b_mm = 0.31f;
    r->click_pct = 100.0f * (r->click_a_gf - r->click_b_gf) / r->click_a_gf;
    r->peak_gf = r->click_a_gf;
    r->verdict = r->click_pct >= q->click_min_pct ? INSPECT_V_OK : INSPECT_V_NG;
    r->ms = 14200;          /* P1 took 14.2 s (with the clamp and the first tare) */
    st->res[1].ms = 6300;   /* P2 at 6.3 s, being pressed */
    st->n_ok = 121;
    st->n_ng = 7;
    if (getenv("SIM_NG")) { /* the cycle ended NG, idle */
        st->state = INSPECT_ST_IDLE;
        st->busy = false;
        st->done = true;
        st->point = -1;
        st->verdict = INSPECT_V_NG;
        st->fix = s_held;
        st->clamp = s_held && s_m.use_clamp;
        if (getenv("SIM_TEST")) { /* a Test of P1 just ended: the contact 0.246 mm before Start */
            double upp;
            const char *unit;
            inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
            st->test = true;
            st->res[0].contact_pos = s_r.pt[0].pos[INSPECT_AX_IMPACT] - (int32_t)lround(0.246 * upp);
            st->res[0].contact_mm = -0.246f;
        }
        if (getenv("SIM_READY")) { /* nothing judged yet: ready for the first cycle */
            st->done = false;
            st->verdict = INSPECT_V_NONE;
            memset(st->res, 0, sizeof(st->res));
        }
    }
}

void inspect_axis_scale(int role, double *units_per_pos, const char **unit)
{
    *units_per_pos = role == INSPECT_AX_A ? 100.0 : 1000.0;
    *unit = role == INSPECT_AX_A ? "deg" : "mm";
}

/* A tactile button: rise to the click, drop, then the hard stop. Release 25 gf lower. */
static float tactile_gf(double x)
{
    if (x <= 0) {
        return 0.0f;
    }
    if (x < 0.25) {
        return (float)(x / 0.25 * 180.0);
    }
    if (x < 0.31) {
        return (float)(180.0 - (x - 0.25) / 0.06 * 75.0);
    }
    if (x < 0.42) {
        return (float)(105.0 + (x - 0.31) / 0.11 * 30.0);
    }
    return (float)(135.0 + (x - 0.42) / 0.06 * 166.0);
}

/* Point 1 measured, point 2 pressed half way (the cycle runs there), point 3 not yet. Against time:
 * from the standby (approach_mm before Start) at press_mm_s to the end of the press, then back to the
 * standby, as inspect_seq.c records it. Click ends past the click and backs off fast (8 x here);
 * Linear goes on to its travel and backs off at the press speed after the dwell. */
bool inspect_curve(int point, inspect_curve_t *out)
{
    if (point < 0 || point >= INSPECT_MAX_POINTS) {
        return false;
    }
    init();
    memset(out, 0, sizeof(*out));
    const inspect_press_t *q = &s_r.pt[point < s_r.n_points ? point : 0].press;
    const bool click = q->mode == INSPECT_MODE_CLICK;
    const double v = q->press_mm_s / 1000.0, sb = -s_m.approach_mm; /* mm/ms, mm */
    const double end = click ? CLICK_END_MM : q->stroke_mm, vb = click ? 8.0 * v : v;
    const double back_to = sb; /* the release goes back to the standby */
    const double t_end = (end - sb) / v, t_back = t_end + (click ? 0.0 : q->dwell_ms);
    out->end_ms = (float)(t_back + (end - back_to) / vb);
    out->bin_ms = (float)(1.25 * out->end_ms / INSPECT_CURVE_BINS);
    out->at_end_ms = point == 0 ? (float)t_end : NAN;
    out->back_ms = point == 0 ? (float)t_back : NAN;
    out->seq = 1;
    out->click_ms[0] = click && point == 0 ? (float)((0.25 - sb) / v) : NAN;
    out->click_ms[1] = click && point == 0 ? (float)((0.31 - sb) / v) : NAN;
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        const double t = (b + 0.5) * out->bin_ms;
        const bool back = t >= t_back;
        const double x = back ? end - (t - t_back) * vb : sb + t * v;
        out->press[b] = NAN;
        out->release[b] = NAN;
        out->pos[b] = NAN;
        if (t > out->end_ms || (point == 1 && (back || x > 0.27)) || point >= 2) {
            continue;
        }
        const float f = tactile_gf(point == 1 ? x + 0.03 : x) * (point == 1 ? 0.95f : 1.0f);
        out->pos[b] = (float)(x < end ? x : end); /* stands at End during the dwell */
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

void inspect_stop(void)
{
}

void inspect_reset(void)
{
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
    out->counts_per_gf = 716.0f;
    out->gf = 152.3f;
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

/* ---- Operator panel (panel.h): EMG and STOP closed, START left pressed, a watch, a cycle running;
 *      SIM_IOB_OFFLINE=1 in the environment: the IO board does not answer. The brake of AX3 on OUT14 is
 *      released by its servo; SIM_BRAKE=hand: by the brake button. FIX is not wired. ---- */

#include <stdlib.h>
#include "panel.h"

static bool iob_offline(void)
{
    const char *e = getenv("SIM_IOB_OFFLINE");
    return e && *e == '1';
}

static bool s_force;
static bool s_forced[PANEL_OUT_COUNT];
static panel_cfg_t s_pcfg = {.stop_nc = true, .use_watch = true, .buzzer = true, .fix_ch = -1, .clamp_ch = 12};

void panel_status(panel_status_t *out)
{
    static const bool closed[PANEL_IN_COUNT] = {true, true, false, true, false, true};
    static const bool outs[PANEL_OUT_COUNT] = {false, false, true, false, false, false, true, true, true};
    out->link_ok = !iob_offline();
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        out->closed[i] = out->link_ok && closed[i] && !(i == PANEL_IN_STOP && getenv("SIM_STOP")); /* STOP open */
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

void panel_cfg_get(panel_cfg_t *out)
{
    *out = s_pcfg;
}

esp_err_t panel_cfg_set(const panel_cfg_t *cfg)
{
    s_pcfg = *cfg;
    return ESP_OK;
}

const char *panel_in_name(panel_in_t i)
{
    static const char *const n[PANEL_IN_COUNT] = {"EMG", "START left", "START right", "STOP", "RESET", "WATCH"};
    return n[i];
}

const char *panel_out_name(panel_out_t o)
{
    static const char *const n[PANEL_OUT_COUNT] = {"OK lamp", "NG lamp", "START lamp", "STOP lamp", "RESET lamp", "BUZZER", "CLAMP", "FIX", "BRAKE"};
    return n[o];
}

panel_io_info_t panel_in_info(panel_in_t i)
{
    static const int ch[PANEL_IN_COUNT] = {0, 2, 4, 10, 12, 14};
    return (panel_io_info_t){.ch = ch[i], .nc = i == PANEL_IN_EMG || (i == PANEL_IN_STOP && s_pcfg.stop_nc)};
}

panel_io_info_t panel_out_info(panel_out_t o)
{
    return (panel_io_info_t){.ch = o == PANEL_OUT_BRAKE ? 14 : o == PANEL_OUT_FIX ? s_pcfg.fix_ch : 2 * (int)o};
}

const char *panel_brake_axis(void)
{
    return "AX3";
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

static result_cfg_t s_rcfg = {.save_usb = true, .need_qr = true, .baud = 9600};

void result_status(result_status_t *out)
{
    const bool no_disk = getenv("SIM_NG") != NULL;
    *out = (result_status_t){.disk = no_disk ? RESULT_DISK_NONE : RESULT_DISK_OK, .total_mb = 29800, .free_mb = 29120,
                             .file = "20261204_Watch_7_44mm.csv", .written = 128, .waiting = no_disk ? 3 : 0,
                             .qr = "R9XT70A1B2C3", .total = 128, .ok = 121, .ng = 7};
    /* the history in flash: SIM_COPY=1 a copy running, 2 done */
    out->hist_ok = true;
    out->hist_count = 8432;
    out->hist_new = 1250;
    out->hist_used_pct = 13;
    out->hist_first = (struct tm){.tm_year = 126, .tm_mon = 10, .tm_mday = 18};
    out->hist_last = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 15};
    const char *copy = getenv("SIM_COPY");
    if (copy) {
        out->copy = copy[0] == '1' ? RESULT_COPY_RUNNING : RESULT_COPY_DONE;
        out->copy_done = copy[0] == '1' ? 600 : 1250;
        out->copy_total = 1250;
    }
}

void result_copy(bool all)
{
    (void)all;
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

/* History: the 128 watches of the counter, 7 of them NG at P1 (its click 41.7 %, as on the Main page);
 * one about every 51 s up to 11:20:05. SIM_HIST_EMPTY: none since power on. */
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
        back_s += 49 + (int)(k * 7 % 5);
    }
    out->local = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 8, .tm_hour = 11, .tm_min = 20, .tm_sec = 5 - back_s,
                             .tm_isdst = -1};
    (void)mktime(&out->local);
    snprintf(out->qr, sizeof(out->qr), "R9XT%08X", (unsigned)(seq * 2654435761u));
    snprintf(out->model, sizeof(out->model), "%s", s_r.name);
    out->seq = seq;
    out->counter = seq;
    out->tact_ms = 47800 + seq * 37 % 1800;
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
        if (q->mode == INSPECT_MODE_LINEAR) { /* measured, the customer judges */
            o->peak_gf = 605.0f + 2.0f * noise;
            o->travel_mm = q->stroke_mm;
            o->verdict = INSPECT_V_MEASURED;
            continue;
        }
        o->click = true;
        o->a_gf = 180.0f + noise;
        o->b_gf = (ng && p == 0 ? 128.0f : 105.0f) - noise;
        o->pct = 100.0f * (o->a_gf - o->b_gf) / o->a_gf;
        o->peak_gf = o->a_gf;
        o->travel_mm = (float)(CLICK_END_MM - 0.008);
        o->verdict = o->pct >= q->click_min_pct ? INSPECT_V_OK : INSPECT_V_NG;
    }
    return true;
}
