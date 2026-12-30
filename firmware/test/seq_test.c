/*
 * PC test of the inspection sequence (inspect_seq.c, inspect_recipe.c) against three simulated
 * axes and a simulated button. Build and run: python firmware/test/run_test.py
 *
 * The simulated axes behave like ecat_axis.c as far as the sequence can see: commands are taken
 * one tick (1 ms) after they are queued, a move or homing makes the axis busy, a stop keeps it
 * busy for a moment, a refused command leaves an error.
 *
 * The load cell gives a sample every tick (1000 SPS) for the press trace, noise-free unless a
 * scenario adds noise; the filtered force of the steps is exact.
 *
 * Checked on every tick, whatever the scenario:
 *   - Y and A never move while Impact is away from the safe position;
 * and in the scenarios: Impact never goes past End of the point (stroke_mm past the contact).
 *
 * The points are Linear presses of 0.5 mm unless a scenario switches them (test_click_linear): a plain
 * spring of 600 gf/mm is pressed 0.5 mm past its contact and released at the measuring speed.
 */

#include <math.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include "inspect_guard.h"
#include "inspect_seq.h"

#define UPM        1000.0 /* Impact and Y: units per mm */
#define STEP_MS    2      /* the sequence runs every 2 ms, the axes every 1 ms */
#define N_BUTTONS  INSPECT_PHONE_POINTS

enum { JOB_IDLE, JOB_MOVE, JOB_HOME, JOB_STOPPING };
enum { C_ENABLE, C_CLEAR, C_HOME, C_MOVE, C_STOP };

typedef struct {
    bool present, enabled, homed, fault;
    uint8_t error;
    int job;
    double pos, target, vel;
    int wait;        /* ticks left: enable, stop */
    bool enabling;
    int miss;        /* the next miss_moves moves end this many units beside their target */
    int miss_moves;
    int creep_ms;    /* > 0: after such a miss, the axis creeps 1 unit towards the target every creep_ms
                        (A on the machine, 2026-12-06) */
    bool creeping;
    int moves;       /* moves taken */
    /* queued command, taken on the next tick */
    bool q_valid[4];
    int q_code[4];
    double q_pos[4], q_vel[4];
} sim_axis_t;

typedef struct {
    bool present;      /* a watch with this button is loaded */
    int32_t x, a;      /* where Y and A put it in front of the probe */
    double surface;    /* Impact position of the button surface */
    double k_gf_mm;    /* stiffness */
    double click_mm;   /* > 0: at this depth the dome snaps, the force falls 40 % over 30 um, then rises at k/6 */
    double click_frac; /* > 0: the click falls this much instead of 40 % */
    double bottom_mm;  /* > 0: at this depth the button bottoms out: k_hard gf/mm more from there (the case) */
    double k_hard;
} sim_button_t;

static sim_axis_t g_ax[INSPECT_AX_COUNT];
static int g_cmds[INSPECT_AX_COUNT]; /* commands sent to each axis */
static sim_button_t g_btn[N_BUTTONS];
static double g_force_offset = 37.0; /* untared load cell */
static double g_tare;
static bool g_force_ok = true;
static bool g_bus_ok = true;
static int g_tares;
static uint32_t g_now;
static inspect_seq_t g_seq;
static inspect_machine_t g_m;
static inspect_recipe_t g_r;
static inspect_scale_t g_sc;
static int g_fail, g_checks;
static bool g_ya_moved_unsafe;
static inspect_trace_pt_t g_trace[8192];
static inspect_sample_t g_smp[64], g_smp_in[64];
static int g_nsmp;
static double g_noise_gf;        /* rms noise of the samples */
static uint32_t g_rng = 12345;
static double g_impact_max;      /* farthest Impact went in this scenario */
static int g_home_order_bad;     /* Y or A homing while Impact was not homed */
static bool g_no_samples;        /* a load cell without a sample stream: only the filtered force */
static double g_back_factor = 1; /* the button pushes back this much less while Impact backs off */
static double g_ya_limit;        /* Y and A may only move while Impact stands between safe and this */
static double g_ya_impact_max;   /* farthest Impact stood while Y or A moved, in this scenario */
static double g_ya_impact_min;   /* nearest to safe Impact stood while Y or A moved */
static bool g_track_min;         /* track the nearest Impact came back towards safe */
static double g_impact_min;

static void check(bool ok, const char *what)
{
    g_checks++;
    if (!ok) {
        g_fail++;
    }
    printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* ---- Port ---- */

static bool q_push(int ax, int code, double pos, double vel)
{
    sim_axis_t *a = &g_ax[ax];
    g_cmds[ax]++;
    for (int i = 0; i < 4; i++) {
        if (!a->q_valid[i]) {
            a->q_valid[i] = true;
            a->q_code[i] = code;
            a->q_pos[i] = pos;
            a->q_vel[i] = vel;
            return true;
        }
    }
    return false;
}

static bool p_enable(void *c, int ax) { (void)c; return q_push(ax, C_ENABLE, 0, 0); }
static bool p_clear(void *c, int ax) { (void)c; return q_push(ax, C_CLEAR, 0, 0); }
static bool p_home(void *c, int ax) { (void)c; return q_push(ax, C_HOME, 0, 0); }
static bool p_stop(void *c, int ax) { (void)c; return q_push(ax, C_STOP, 0, 0); }
static bool p_move(void *c, int ax, int32_t pos, uint32_t vel, uint32_t acc, uint32_t dec)
{
    (void)c;
    (void)acc;
    (void)dec;
    return q_push(ax, C_MOVE, pos, vel);
}

static double raw_force(void)
{
    double f = g_force_offset;
    for (int i = 0; i < N_BUTTONS; i++) {
        const sim_button_t *b = &g_btn[i];
        if (b->present && fabs(g_ax[INSPECT_AX_Y].pos - b->x) < 30 && fabs(g_ax[INSPECT_AX_A].pos - b->a) < 30) {
            const sim_axis_t *im = &g_ax[INSPECT_AX_IMPACT];
            const double depth = (im->pos - b->surface) / UPM;
            const double c = b->click_mm, w = 0.030, fr = b->click_frac > 0 ? b->click_frac : 0.4;
            const double k = im->job == JOB_MOVE && im->target < im->pos ? g_back_factor : 1.0;
            if (depth > 0 && (c <= 0 || depth < c)) {
                f += k * depth * b->k_gf_mm;
            } else if (depth > 0 && depth < c + w) {
                f += k * c * b->k_gf_mm * (1.0 - fr * (depth - c) / w);
            } else if (depth > 0) {
                f += k * ((1.0 - fr) * c * b->k_gf_mm + (depth - c - w) * b->k_gf_mm / 6); /* softer after the click */
            }
            if (b->bottom_mm > 0 && depth > b->bottom_mm) {
                f += k * (depth - b->bottom_mm) * b->k_hard;
            }
        }
    }
    return f;
}

static void p_tare(void *c)
{
    (void)c;
    g_tare = raw_force();
    g_tares++;
}

/* ---- Simulated axes ---- */

static void axis_apply(sim_axis_t *a, int code, double pos, double vel)
{
    switch (code) {
    case C_ENABLE:
        if (a->fault) {
            a->error = 3;
        } else if (!a->enabled) {
            a->enabling = true;
            a->wait = 40;
            a->error = 0;
        }
        break;
    case C_CLEAR:
        a->error = 0;
        if (a->fault) {
            a->fault = false;
            a->enabled = false;
        }
        break;
    case C_HOME:
    case C_MOVE:
        if (!a->enabled) {
            a->error = 5;
        } else if (a->job != JOB_IDLE) {
            a->error = 6;
        } else {
            a->error = 0;
            a->job = code == C_HOME ? JOB_HOME : JOB_MOVE;
            a->moves += code == C_MOVE;
            a->target = code == C_HOME ? 0 : pos;
            a->vel = code == C_HOME ? 20000 : vel;
            if (code == C_HOME) {
                a->homed = false;
            }
        }
        break;
    case C_STOP:
        if (a->job == JOB_MOVE || a->job == JOB_HOME) {
            a->job = JOB_STOPPING;
            a->wait = 12;
            a->error = 0;
        }
        break;
    }
}

static void sim_tick(void)
{
    g_now++;
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        sim_axis_t *a = &g_ax[i];
        for (int k = 0; k < 4; k++) {
            if (a->q_valid[k]) {
                a->q_valid[k] = false;
                axis_apply(a, a->q_code[k], a->q_pos[k], a->q_vel[k]);
            }
        }
        const double before = a->pos;
        if (a->fault) {
            a->job = JOB_IDLE;
            a->enabled = false;
            a->enabling = false;
        }
        if (a->enabling && --a->wait <= 0) {
            a->enabling = false;
            a->enabled = true;
        }
        if (a->job == JOB_MOVE || a->job == JOB_HOME) {
            const double step = a->vel / 1000.0;
            if (fabs(a->target - a->pos) <= step) {
                a->pos = a->target;
                if (a->job == JOB_MOVE && a->miss_moves > 0) {
                    a->pos += a->miss;
                    a->miss_moves--;
                    a->creeping = a->creep_ms > 0;
                }
                if (a->job == JOB_HOME) {
                    a->homed = true;
                }
                a->job = JOB_IDLE;
            } else {
                a->pos += a->target > a->pos ? step : -step;
            }
        } else if (a->job == JOB_STOPPING && --a->wait <= 0) {
            a->job = JOB_IDLE;
        }
        if (a->job != JOB_IDLE || fabs(a->target - a->pos) < 1) {
            a->creeping = false;
        } else if (a->creeping && g_now % (uint32_t)a->creep_ms == 0) {
            a->pos += a->target > a->pos ? 1 : -1;
        }
        if (i != INSPECT_AX_IMPACT && a->pos != before && g_ax[INSPECT_AX_IMPACT].homed) {
            const double ip = g_ax[INSPECT_AX_IMPACT].pos, w = g_sc.ax[INSPECT_AX_IMPACT].inpos;
            g_ya_impact_max = fmax(g_ya_impact_max, ip);
            g_ya_impact_min = fmin(g_ya_impact_min, ip);
            if (ip > g_ya_limit + w || ip < g_m.safe_impact - w) {
                g_ya_moved_unsafe = true;
            }
        }
        if (i != INSPECT_AX_IMPACT && a->job == JOB_HOME && !g_ax[INSPECT_AX_IMPACT].homed) {
            g_home_order_bad++;
        }
    }
    /* a load-cell sample at the end of the tick (Gaussian noise: sum of 4 uniforms) */
    if (g_nsmp < 64) {
        double u = 0;
        for (int k = 0; k < 4; k++) {
            g_rng = g_rng * 1103515245u + 12345u;
            u += (double)(g_rng >> 8) / 16777216.0 - 0.5;
        }
        g_smp[g_nsmp++] = (inspect_sample_t){.t_us = g_now * 1000u, .gf = (float)(raw_force() - g_tare + u * g_noise_gf * 1.732)};
    }
    if (g_ax[INSPECT_AX_IMPACT].pos > g_impact_max) {
        g_impact_max = g_ax[INSPECT_AX_IMPACT].pos;
    }
    if (g_track_min && g_ax[INSPECT_AX_IMPACT].pos < g_impact_min) {
        g_impact_min = g_ax[INSPECT_AX_IMPACT].pos;
    }
}

/* log_test (SEQ_LOG): the run log follows every step, with an axis layer status made from the fake
 * axes; SEQ_LOG_PRINT=1 prints it at the end. */
#ifdef SEQ_LOG
#include "inspect_log.h"
static ecat_axes_status_t g_axs;
static const int g_idx[INSPECT_AX_COUNT] = {0, 1, 2};
static int g_last_job[INSPECT_AX_COUNT];
static uint32_t g_move_t0[INSPECT_AX_COUNT];

static void log_step(const inspect_in_t *in)
{
    g_axs.in_op = true;
    g_axs.bus_ok = g_bus_ok;
    g_axs.n_axes = INSPECT_AX_COUNT;
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        const sim_axis_t *f = &g_ax[i];
        ecat_axis_status_t *a = &g_axs.axis[i];
        snprintf(a->name, sizeof(a->name), "AX%d", i + 1);
        a->available = f->present;
        a->enabled = f->enabled;
        a->homed = f->homed;
        a->busy = f->job != JOB_IDLE;
        a->job = f->job == JOB_MOVE ? ECAT_JOB_MOVING : f->job == JOB_STOPPING ? ECAT_JOB_STOPPING : ECAT_JOB_IDLE;
        a->cia_state = f->enabled ? ECAT_CIA_OP_ENABLED : ECAT_CIA_SWITCH_ON_DISABLED;
        a->position = (int32_t)lround(f->pos);
        a->target = (int32_t)lround(f->target);
        a->statusword = (uint16_t)(f->enabled ? (a->busy ? 0x0237 : 0x0637) : 0x0240);
        a->error = f->error;
        if (f->job == JOB_MOVE && g_last_job[i] != JOB_MOVE) {
            a->move = (ecat_move_diag_t){.n = a->move.n + 1, .end = ECAT_MOVE_RUNNING, .from = a->position,
                                         .target = a->target, .ack_us = 1000, .tr_low_us = 1000};
            g_move_t0[i] = g_now;
        } else if (f->job != JOB_MOVE && g_last_job[i] == JOB_MOVE) {
            a->move.end = f->job == JOB_STOPPING ? ECAT_MOVE_HALTED : ECAT_MOVE_REACHED;
            a->move.end_pos = a->position;
            a->move.sw_end = a->statusword;
            a->move.done_us = (g_now - g_move_t0[i]) * 1000u;
        }
        g_last_job[i] = f->job;
    }
    inspect_log_scale(INSPECT_AX_IMPACT, UPM, "mm");
    inspect_log_scale(INSPECT_AX_Y, UPM, "mm");
    inspect_log_scale(INSPECT_AX_A, 1.0, "units");
    inspect_log_step(&g_seq, in, &g_axs, g_idx, g_now);
}
#define LOG_STEP(in) log_step(in)
#else
#define LOG_STEP(in) ((void)0)
#endif

static bool g_grip_used, g_grip_stuck[2]; /* clamp sensors: they follow the solenoids 500 ms later */
static bool g_grip_at[2];
static uint32_t g_grip_t[2];

static void read_in(inspect_in_t *in)
{
    memset(in, 0, sizeof(*in));
    in->grip.used = g_grip_used;
    for (int k = 0; k < 2; k++) {
        const bool on = k ? g_seq.st.fix : g_seq.st.clamp;
        if (on == g_grip_at[k] || g_grip_stuck[k]) {
            g_grip_t[k] = g_now;
        } else if (g_now - g_grip_t[k] >= 500) {
            g_grip_at[k] = on;
        }
        in->grip.closed[k] = g_grip_at[k];
        in->grip.open[k] = !g_grip_at[k];
    }
    in->bus_ok = g_bus_ok;
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        const sim_axis_t *a = &g_ax[i];
        in->ax[i] = (inspect_axis_in_t){
            .present = a->present, .enabled = a->enabled, .homed = a->homed, .busy = a->job != JOB_IDLE,
            .fault = a->fault, .error = a->error, .pos = (int32_t)lround(a->pos), .moves = (uint32_t)a->moves,
        };
    }
    in->force_ok = g_force_ok;
    in->force_gf = (float)(raw_force() - g_tare);
    in->t_us = g_now * 1000u;
    memcpy(g_smp_in, g_smp, sizeof(g_smp[0]) * (size_t)g_nsmp);
    in->samples = g_no_samples ? NULL : g_smp_in;
    in->n_samples = g_no_samples ? 0 : (uint16_t)g_nsmp;
    g_nsmp = 0;
}

/* Run until the sequence is no longer busy (or `until` says stop). @return false on time-out */
static bool run(int max_ms, bool (*until)(void))
{
    inspect_in_t in;
    for (int t = 0; t < max_ms; t++) {
        sim_tick();
        if (t % STEP_MS == 0) {
            read_in(&in);
            inspect_seq_step(&g_seq, &in, g_now);
            LOG_STEP(&in);
            if (!g_seq.st.busy || (until && until())) {
                return true;
            }
        }
    }
    return false;
}

/* Before a run: where Impact may stand while Y and A move (Clear far and near: cycles and dry runs
 * only; the farther of the two). */
static void watch_from(uint8_t run_kind)
{
    const bool clear = run_kind == INSPECT_RUN_CYCLE || run_kind == INSPECT_RUN_DRY;
    g_ya_limit = g_m.safe_impact;
    if (clear && g_m.use_clear) {
        g_ya_limit = fmax(g_ya_limit, g_m.clear_impact);
    }
    if (clear && g_m.use_near) {
        g_ya_limit = fmax(g_ya_limit, g_m.near_impact);
    }
    g_ya_impact_max = -1e9;
    g_ya_impact_min = 1e9;
    g_ya_moved_unsafe = false;
    g_impact_max = g_ax[INSPECT_AX_IMPACT].pos;
}

static inspect_err_t start(uint8_t run_kind, int point, bool standby)
{
    inspect_in_t in;
    read_in(&in);
    const inspect_request_t rq = {.run = run_kind, .point = (int8_t)point, .standby = standby};
    watch_from(run_kind);
    return inspect_seq_start(&g_seq, &rq, &g_m, &g_r, &g_sc, &in, g_now);
}

/* Let the sequence run `ms` while idle (run() returns as soon as nothing runs). Always true. */
static bool idle(int ms)
{
    inspect_in_t in;
    for (int t = 0; t < ms; t++) {
        sim_tick();
        if (t % STEP_MS == 0) {
            read_in(&in);
            inspect_seq_step(&g_seq, &in, g_now);
            LOG_STEP(&in);
        }
    }
    return true;
}

static void reset(void)
{
    inspect_in_t in;
    read_in(&in);
    inspect_seq_reset(&g_seq, &in);
    run(20, NULL);
}

static bool impact_at(double pos)
{
    return fabs(g_ax[INSPECT_AX_IMPACT].pos - pos) <= g_sc.ax[INSPECT_AX_IMPACT].inpos;
}

static bool at_load(void)
{
    return impact_at(g_m.safe_impact) && fabs(g_ax[INSPECT_AX_Y].pos - g_m.load_pos[0]) < 1 &&
           fabs(g_ax[INSPECT_AX_A].pos - g_m.load_pos[1]) < 1;
}

static bool in_press(void) { return g_seq.st.state == INSPECT_ST_PRESS; }
static bool in_move_ya(void) { return g_seq.st.state == INSPECT_ST_MOVE_YA; }
static bool in_approach(void) { return g_seq.st.state == INSPECT_ST_APPROACH; }
static bool in_hit(void) { return g_seq.st.state == INSPECT_ST_HIT; }

/* ---- Set-up ---- */

static int add_button(int b)
{
    const int32_t pos[3] = {g_btn[b].x, g_btn[b].a, (int32_t)g_btn[b].surface};
    const int i = inspect_recipe_add(&g_r, -1, NULL, pos);
    if (i >= 0) {
        inspect_press_set_mode(&g_r.pt[i].press, INSPECT_MODE_LINEAR);
        g_r.pt[i].press.stroke_mm = 0.5f;
    }
    return i;
}

static void setup(void)
{
    static const inspect_port_t port = {
        .enable = p_enable, .clear = p_clear, .home = p_home, .move = p_move, .stop = p_stop, .tare = p_tare,
    };
    memset(g_ax, 0, sizeof(g_ax));
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        g_ax[i].present = true;
        g_ax[i].pos = 1234.0 * (i + 1); /* somewhere, encoders are incremental */
    }
    inspect_seq_init(&g_seq, &port);
    inspect_seq_set_trace(&g_seq, g_trace, sizeof(g_trace) / sizeof(g_trace[0]));

    inspect_machine_defaults(&g_m);
    for (int i = 0; i < INSPECT_AX_COUNT; i++) { /* with the rotary axis; test_two_axes(): without */
        snprintf(g_m.axis[i], sizeof(g_m.axis[i]), "AX%d", i + 1);
    }
    g_m.use_clamp = 1;        /* clamp and fix: test_fixture also runs without the clamp */
    g_m.safe_impact = 2000;   /* 2 mm in front of home */
    g_m.load_pos[0] = 5000;
    g_m.load_pos[1] = 0;
    g_m.settle_ms = 20;
    g_m.tare_ms = 20;
    g_ya_limit = g_m.safe_impact;

    g_sc = (inspect_scale_t){
        .ax = {
            [INSPECT_AX_Y] = {.vel = 100000, .acc = 1000000, .dec = 1000000, .inpos = 20},
            [INSPECT_AX_A] = {.vel = 9000, .acc = 90000, .dec = 90000, .inpos = 20},
            [INSPECT_AX_IMPACT] = {.vel = 30000, .acc = 1000000, .dec = 1000000, .inpos = 20},
        },
        .impact_units_per_mm = UPM,
    };

    /* Two buttons; Start taught on the surface, End 0.5 mm past the contact (305 gf at 600 gf/mm). */
    inspect_recipe_init(&g_r, "Watch 2B");
    g_btn[0] = (sim_button_t){.present = true, .x = 20000, .a = 3000, .surface = 11000, .k_gf_mm = 600};
    g_btn[1] = (sim_button_t){.present = true, .x = 26000, .a = 6000, .surface = 11500, .k_gf_mm = 600};
    g_btn[2] = (sim_button_t){.present = true, .x = 20000, .a = 12000, .surface = 11200, .k_gf_mm = 600};
    g_btn[3] = (sim_button_t){.present = true, .x = 26000, .a = 15000, .surface = 11300, .k_gf_mm = 600};
    for (int i = 0; i < 2; i++) {
        add_button(i);
    }
}

/* End of point i on button i: stroke_mm past the contact (5 gf, 8 um past the surface), a few units for
 * the step and the stop */
static double point_limit(int i)
{
    return g_btn[i].surface + (5.0 / 600.0 + g_r.pt[i].press.stroke_mm) * UPM + 4;
}

static double standby_of(int i)
{
    return g_r.pt[i].pos[INSPECT_AX_IMPACT] - g_m.approach_mm * UPM;
}

/* ---- Scenarios ---- */

static void test_recipe_edit(void)
{
    printf("Recipe editing\n");
    inspect_recipe_t r;
    inspect_recipe_init(&r, "T");
    const int32_t p0[3] = {1, 2, 3};
    check(inspect_recipe_add(&r, -1, "HOME", p0) == 0 && r.n_points == 1 && r.pt[0].press.repeat == 1,
          "first point gets the default press settings");
    r.pt[0].press.limit_gf = 777;
    check(inspect_recipe_add(&r, -1, NULL, p0) == 1 && r.pt[1].press.limit_gf == 777 && strcmp(r.pt[1].name, "P2") == 0,
          "a new point copies the press settings of the point before it");
    check(inspect_recipe_add(&r, 0, "FIRST", p0) == 0 && strcmp(r.pt[1].name, "HOME") == 0 && r.n_points == 3,
          "insert before point 1");
    check(inspect_recipe_move(&r, 0, 2) && strcmp(r.pt[2].name, "FIRST") == 0 && strcmp(r.pt[0].name, "HOME") == 0,
          "move a point to the end");
    check(inspect_recipe_move(&r, 2, 0) && strcmp(r.pt[0].name, "FIRST") == 0 && strcmp(r.pt[1].name, "HOME") == 0,
          "move it back to the front");
    check(inspect_recipe_remove(&r, 1) && r.n_points == 2 && strcmp(r.pt[1].name, "P2") == 0, "remove a point");
    check(!inspect_recipe_remove(&r, 2) && !inspect_recipe_move(&r, 0, 2) && inspect_recipe_add(&r, 5, NULL, p0) < 0,
          "out-of-range indexes are refused");
    while (inspect_recipe_add(&r, -1, NULL, p0) >= 0) {
    }
    check(r.n_points == INSPECT_MAX_POINTS, "the recipe holds INSPECT_MAX_POINTS points, then refuses");
    check(INSPECT_PRESS_V7_LEN == 40 && sizeof(inspect_point_v7_t) == 72 && sizeof(inspect_recipe_v7_t) == 1172,
          "stored: a press of 40 bytes, a recipe of 1172 (recipe version 7)");
    {
        static inspect_recipe_t a, b;
        static inspect_recipe_v7_t v7;
        a = r;
        for (int i = 0; i < a.n_points; i++) {
            a.pt[i].press.force_max_gf = 300.0f + (float)i;
            a.pt[i].press.click_max_pct = 75.0f;
            a.pt[i].near_key = (uint16_t)(1000 + i);
        }
        inspect_recipe_to_v7(&a, &v7);
        inspect_recipe_from_v7(&v7, &b);
        bool none = true;
        for (int i = 0; i < a.n_points; i++) {
            none = none && b.pt[i].press.click_max_pct == 0.0f;
            b.pt[i].press.click_max_pct = 75.0f;
        }
        check(none && memcmp(&a, &b, sizeof(a)) == 0, "stored and read back: the same, but for the upper click rate");
    }

    inspect_machine_t m;
    inspect_machine_defaults(&m);
    int bad = -2;
    inspect_recipe_init(&r, "T");
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "an empty recipe may not run");
    inspect_recipe_add(&r, -1, NULL, p0);
    const inspect_press_t *d = &r.pt[0].press;
    check(d->mode == INSPECT_MODE_CLICK && d->stroke_mm == 0.5f && d->limit_gf == 1000.0f && d->contact_gf == 5.0f &&
              d->click_min_pct == 35.0f && d->click_drop_gf == 10.0f && d->click_rise_gf == 20.0f &&
              d->force_min_gf == 0.0f && d->force_max_gf == 0.0f,
          "a new point is Click with the customer's values: 0.5 mm, 1000 gf, OK from 35 %, drop 10, rise 20 gf, "
          "Max Force not judged");
    check(inspect_recipe_check(&r, &m, -1, &bad) == NULL, "one point with Start may run");
    r.pt[0].press.stroke_mm = 0;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == 0, "a press distance of 0 is refused");
    r.pt[0].press.stroke_mm = 0.5f;
    r.pt[0].press.limit_gf = r.pt[0].press.contact_gf;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == 0, "limit force not above the contact force is refused");
    r.pt[0].enabled = 0;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == -1, "a recipe with every point disabled may not run");
    inspect_press_defaults(&r.pt[0].press);
    r.pt[0].enabled = 1;
    m.impact_dir = -1;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == 0, "Start behind safe is refused");
}

static bool homing_impact(void)
{
    return g_seq.st.state == INSPECT_ST_HOME_IMPACT;
}

static void test_home(void)
{
    printf("Homing\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_AXIS_OFF, "cycle refused while the servos are off");
    uint32_t t0 = g_now;
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE, "homing starts with the servos off");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_BUSY, "a second start is refused while running");
    check(run(60000, homing_impact) && g_now - t0 >= 3000 && g_now - t0 < 3100,
          "it switched the servos on: Impact homes 3 s after the servo on, not before");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.done, "homing ends");
    check(g_ax[0].homed && g_ax[1].homed && g_ax[2].homed && g_ax[0].enabled && g_ax[1].enabled && g_ax[2].enabled,
          "all three axes are on and homed");
    check(g_home_order_bad == 0, "Y and A homed only after Impact");
    check(at_load(), "Impact at safe, Y and A at the load position");
    t0 = g_now;
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE && run(60000, homing_impact) && g_now - t0 < 100,
          "servos on already: Impact homes at once");
    check(run(60000, NULL) && g_seq.st.done && at_load(), "that homing ends too");
}

/* The force curve of point 0 at `ms` after the press started, on the way in (and at End) or back;
 * NAN: nothing there */
static float curve_at_ms(double ms, bool back)
{
    const inspect_curve_t *c = &g_seq.curve[0];
    const int b = c->bin_ms > 0 ? (int)(ms / c->bin_ms) : -1;
    if (b < 0 || b >= INSPECT_CURVE_BINS) {
        return NAN;
    }
    return back ? c->release[b] : c->press[b];
}

/* Impact position in point 0's curve at `ms` after the press started, mm past Start; NAN: none */
static float curve_pos_at_ms(double ms)
{
    const inspect_curve_t *c = &g_seq.curve[0];
    const int b = c->bin_ms > 0 ? (int)(ms / c->bin_ms) : -1;
    return b < 0 || b >= INSPECT_CURVE_BINS ? NAN : c->pos[b];
}

/* Bins of point 0's curve without a sample from `from` to `to` ms on one way */
static int curve_gaps(double from, double to, bool back)
{
    const inspect_curve_t *c = &g_seq.curve[0];
    int gaps = 0;
    for (int b = (int)(from / c->bin_ms); b <= (int)(to / c->bin_ms) && b < INSPECT_CURVE_BINS; b++) {
        gaps += isnan(back ? c->release[b] : c->press[b]);
    }
    return gaps;
}

static void test_cycle_two(void)
{
    printf("Cycle, 2 points\n");
    g_tares = 0;
    check(g_seq.st.tact_ms == 0, "no tact time before the first cycle");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.done && g_seq.st.cycles == 1, "cycle ends");
    check(g_seq.st.tact_ms > 0 && g_seq.st.tact_ms == g_seq.st.run_ms, "tact time: the duration of that cycle");
    printf("    tact %" PRIu32 " ms, P1 %" PRIu32 " ms, P2 %" PRIu32 " ms\n", g_seq.st.tact_ms, g_seq.st.res[0].ms,
           g_seq.st.res[1].ms);
    check(g_seq.st.res[0].ms > 4000 && g_seq.st.res[1].ms > 4000 &&
              g_seq.st.res[0].ms + g_seq.st.res[1].ms < g_seq.st.tact_ms,
          "each point has its time (a press of about 4 s), together less than the tact time");
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        const inspect_result_t *res = &g_seq.st.res[i];
        /* contact 5 gf at 600 gf/mm = 8 um past the surface (= Start); press at 0.5 mm/s, 2 ms steps */
        ok = ok && res->status == INSPECT_RES_DONE && res->presses == 1 && res->mode == INSPECT_MODE_LINEAR &&
             res->verdict == INSPECT_V_MEASURED && fabs(res->contact_pos - (g_btn[i].surface + 8)) < 4 &&
             fabs(res->contact_mm - 0.008) < 0.004 && fabs(res->travel_mm - 0.5) < 0.004 && fabs(res->peak_gf - 305) < 3;
    }
    check(ok, "both points: contact at Start, pressed 0.5 mm past it (305 gf), measured");
    check(g_seq.st.verdict == INSPECT_V_MEASURED, "Linear points only: the watch is Measured");
    check(g_tares == 3, "force zeroed once at the start and once per press");
    {
        /* From the standby 0.5 mm before Start at 0.5 mm/s: Start at 1.0 s, End (0.508 mm) at 2.016 s, back
           to the standby at 4.03 s; the move is sent 1 mm past Start: bins of 1.25 x 6.0 s / 256 */
        const inspect_curve_t *c = &g_seq.curve[0];
        float top = 0;
        for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
            top = isnan(c->press[b]) ? top : fmaxf(top, c->press[b]);
        }
        printf("    curve: bin %.2f ms, End at %.0f ms, back at %.0f ms, end %.0f ms, top %.1f gf" "\n", (double)c->bin_ms,
               (double)c->at_end_ms, (double)c->back_ms, (double)c->end_ms, (double)top);
        check(fabs(c->bin_ms - 7500.0 / 256) < 0.01 && fabs(c->at_end_ms - 2016) < 30 &&
                  c->back_ms >= c->at_end_ms && c->back_ms - c->at_end_ms < 10 && fabs(c->end_ms - 4032) < 40,
              "curve against time: End at 2.0 s, back at once, back at the standby at 4.0 s");
        check(curve_gaps(0, c->at_end_ms - 1, false) == 0 && curve_gaps(c->back_ms + c->bin_ms, c->end_ms - 1, true) == 0,
              "every bin filled, in and back");
        check(fabs(curve_at_ms(500, false)) < 1 && fabs(curve_at_ms(1500, false) - 150) < 6 &&
                  fabs(curve_at_ms(2532, true) - 150) < 6 && fabs(top - 305) < 6 && fabs(curve_at_ms(3900, true)) < 1,
              "0 gf before Start, 150 gf half way in and back, 305 gf at End, 0 gf at the end");
        /* 0.5 mm/s from 0.5 mm before Start; a bin is 0.01 mm of travel */
        printf("    position: %.3f %.3f %.3f %.3f %.3f mm" "\n", (double)curve_pos_at_ms(10), (double)curve_pos_at_ms(500),
               (double)curve_pos_at_ms(1500), (double)curve_pos_at_ms(2005), (double)curve_pos_at_ms(2532));
        check(fabs(curve_pos_at_ms(10) + 0.5) < 0.02 && fabs(curve_pos_at_ms(500) + 0.25) < 0.02 &&
                  fabs(curve_pos_at_ms(1500) - 0.25) < 0.02 && fabs(curve_pos_at_ms(2005) - 0.5) < 0.02 &&
                  fabs(curve_pos_at_ms(2532) - 0.25) < 0.02,
              "the Impact position in the curve: -0.5 mm at the standby, Start at 1 s, End at 2 s, back");
    }
    check(!g_ya_moved_unsafe, "Y and A never moved while Impact was away from safe");
    check(g_impact_max < point_limit(1), "Impact never went past End");
    check(at_load(), "ends with Impact at safe and Y/A at the load position");
}

static void test_four_points(void)
{
    printf("Cycle, 4 points, one disabled, 3 presses on one\n");
    for (int i = 2; i < 4; i++) {
        check(add_button(i) == i, "point added");
    }
    g_r.pt[1].enabled = 0;
    g_r.pt[2].press.repeat = 3;
    g_tares = 0;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(120000, NULL) && g_seq.st.done && g_seq.st.cycles == 2, "cycle ends");
    const inspect_result_t *res = g_seq.st.res;
    check(res[0].status == INSPECT_RES_DONE && res[2].status == INSPECT_RES_DONE && res[3].status == INSPECT_RES_DONE,
          "the three enabled points were measured");
    check(res[1].status == INSPECT_RES_NONE, "the disabled point was skipped");
    check(res[2].presses == 3 && g_tares == 1 + 1 + 3 + 1, "the point with repeat 3 was pressed three times");
    check(!g_ya_moved_unsafe && at_load(), "interlock kept, ends at the load position");
    g_r.pt[1].enabled = 1;
    g_r.pt[2].press.repeat = 1;

    check(start(INSPECT_RUN_CYCLE, 3, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          g_seq.st.res[3].status == INSPECT_RES_DONE && g_seq.st.res[0].status == INSPECT_RES_NONE,
          "a single point can be run alone");
}

static void test_contact_offset(void)
{
    printf("Watch sits 0.2 mm deeper than taught\n");
    g_btn[0].surface += 200;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done, "cycle ends");
    const inspect_result_t *res = &g_seq.st.res[0];
    check(res->status == INSPECT_RES_DONE && fabs(res->contact_mm - 0.208) < 0.004 &&
          fabs(res->travel_mm - 0.5) < 0.004 && fabs(res->peak_gf - 305) < 3,
          "contact 0.208 mm after Start, then 0.5 mm past it: the same 305 gf");
    check(g_impact_max < point_limit(0), "pressed only to End, 0.5 mm past this contact");
    g_btn[0].surface -= 200;
}

static void test_trace_click(void)
{
    printf("Press trace: a button that clicks, noisy load cell\n");
    /* Click at 0.25 mm: 150 gf, falls to 90 gf; 1 gf rms noise per sample. */
    g_btn[0].click_mm = 0.25;
    g_noise_gf = 1.0;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done, "cycle ends");
    const inspect_result_t *res = &g_seq.st.res[0];
    printf("    contact %+.4f mm, travel %.4f mm, peak %.2f gf\n", (double)res->contact_mm, (double)res->travel_mm,
           (double)res->peak_gf);
    /* contact 5 gf at 600 gf/mm: 8.3 um past the surface */
    check(res->status == INSPECT_RES_DONE && fabs(res->contact_mm - 0.0083) < 0.003, "contact within 3 um, noise or not");
    check(fabs(res->peak_gf - 150) < 3, "peak within 3 gf of the click force (150 gf)");
    /* depth x mm is reached (x + 0.5) / 0.5 s after the press started */
    const float before = curve_at_ms((0.235 + 0.5) / 0.5e-3, false), after = curve_at_ms((0.29 + 0.5) / 0.5e-3, false);
    printf("    curve before the click %.1f gf, after %.1f gf" "\n", (double)before, (double)after);
    check(before > 130 && after < 100, "the curve shows the drop of the click");
    g_btn[0].click_mm = 0;
    g_noise_gf = 0;
}

static bool cycle(int point)
{
    return start(INSPECT_RUN_CYCLE, point, false) == INSPECT_ERR_NONE && run(200000, NULL) && g_seq.st.done;
}

/* Dwell, standby on Start, and the press without the trace buffer or the sample stream */
static void test_press_more(void)
{
    const inspect_result_t *res = g_seq.st.res;
    inspect_press_t *q0 = &g_r.pt[0].press;
    g_noise_gf = 0.5;

    printf("Dwell at End, two presses\n");
    q0->dwell_ms = 300;
    q0->repeat = 2;
    check(cycle(0) && res[0].presses == 2 && fabs(res[0].peak_gf - 305) < 3 &&
              fabs(g_seq.curve[0].back_ms - g_seq.curve[0].at_end_ms - 300) < 10,
          "Linear stands 300 ms at End, pressed twice");
    q0->dwell_ms = 0;
    q0->repeat = 1;

    printf("Standby on Start itself (approach 0)\n");
    const float approach = g_m.approach_mm;
    g_m.approach_mm = 0;
    check(cycle(0) && fabs(res[0].peak_gf - 305) < 3 && fabs(g_seq.curve[0].at_end_ms - 1000.0 * 0.508 / 0.5) < 30,
          "the same press; the curve starts at the standby (Start)");
    g_m.approach_mm = approach;

    printf("No trace buffer, then no sample stream\n");
    inspect_seq_set_trace(&g_seq, NULL, 0);
    check(cycle(0) && fabs(res[0].peak_gf - 305) < 3 && fabs(res[0].contact_mm - 0.008) < 0.004 &&
              fabs(res[0].travel_mm - 0.5) < 0.004,
          "contact, travel and peak from the steps, without the trace buffer");
    inspect_seq_set_trace(&g_seq, g_trace, sizeof(g_trace) / sizeof(g_trace[0]));
    g_no_samples = true;
    check(cycle(0) && fabs(res[0].peak_gf - 305) < 3 && fabs(res[0].travel_mm - 0.5) < 0.004 &&
              curve_gaps(0, g_seq.curve[0].at_end_ms - 1, false) == 0,
          "from the filtered force of each step: the same, and the curve filled");
    g_no_samples = false;
    g_noise_gf = 0;
}

/* Y or A stops a few units beside the point (user, 2026-12-06: A stood 3 units short through a press) */
/* Click and Linear (user, 2026-12-08, the customer's method): Click finds the top A of the click and the
 * bottom B after it, stops as soon as the force rises again and backs off fast; OK below 35 %. Linear
 * presses 1 mm past the contact and back, measured only. */
static void test_click_linear(void)
{
    const inspect_result_t *res = g_seq.st.res;
    const inspect_curve_t *c = &g_seq.curve[0];
    const inspect_point_t keep_p0 = g_r.pt[0], keep_p1 = g_r.pt[1];
    const sim_button_t keep_b0 = g_btn[0], keep_b1 = g_btn[1];
    const double start = g_r.pt[0].pos[INSPECT_AX_IMPACT];
    inspect_press_t *q = &g_r.pt[0].press;
    g_noise_gf = 0;

    printf("Click: switching a point takes the customer's values\n");
    q->click_min_pct = 50;
    inspect_press_set_mode(q, INSPECT_MODE_CLICK);
    check(q->mode == INSPECT_MODE_CLICK && q->stroke_mm == 0.5f && q->limit_gf == 1000.0f && q->click_min_pct == 35.0f &&
              q->click_drop_gf == 10.0f && q->click_rise_gf == 20.0f && inspect_recipe_check(&g_r, &g_m, 0, NULL) == NULL,
          "0.5 mm past the contact, limit 1000 gf, OK from 35 %, drop 10 gf, rise 20 gf");

    printf("A click at 0.25 mm (150 gf) falling 20 %% to 120 gf, the button bottoming out 0.30 mm in\n");
    g_btn[0].click_mm = 0.25;
    g_btn[0].click_frac = 0.2;
    g_btn[0].bottom_mm = 0.30;
    g_btn[0].k_hard = 5000;
    for (int noisy = 0; noisy < 2; noisy++) {
        g_noise_gf = noisy ? 1.0 : 0.0;
        const bool ran = cycle(0);
        printf("    noise %.0f gf: A %.1f gf at %+.4f mm, B %.1f gf at %+.4f mm, %.1f %%, peak %.1f gf, deepest %+.4f mm, "
               "back off %.0f ms\n", g_noise_gf, (double)res[0].click_a_gf, (double)res[0].click_a_mm,
               (double)res[0].click_b_gf, (double)res[0].click_b_mm, (double)res[0].click_pct, (double)res[0].peak_gf,
               (g_impact_max - start) / UPM, (double)(c->end_ms - c->back_ms));
        check(ran && res[0].mode == INSPECT_MODE_CLICK && res[0].click && res[0].verdict == INSPECT_V_NG,
              "the click is found, 20 % is below 35 %: NG (customer, 2026-12-13: 35 % up)");
        check(fabs(res[0].click_a_gf - 150) < 3 && fabs(res[0].click_b_gf - 120) < 3 && fabs(res[0].click_pct - 20) < 1.5,
              "A 150 gf, B 120 gf, 20 %, within 3 gf");
        check(fabs(res[0].click_a_mm - 0.25) < 0.006 && fabs(res[0].click_b_mm - 0.28) < 0.006,
              "A 0.25 mm and B 0.28 mm past Start, within 6 um");
        check((g_impact_max - start) / UPM < 0.31 && res[0].peak_gf < 160,
              "stopped as the force rose 20 gf over B, 0.004 mm into the bottom: not pressed on");
        check(!isnan(c->click_ms[0]) && !isnan(c->click_ms[1]) && c->click_ms[1] > c->click_ms[0] &&
                  c->end_ms - c->back_ms < 100,
              "the curve marks A and B; backed off fast (not 0.5 mm/s)");
        check(curve_at_ms(c->click_ms[0], false) == res[0].click_a_gf &&
                  curve_at_ms(c->click_ms[1], false) == res[0].click_b_gf && c->bin_ms < 16.0f,
              "the line goes through A and B (their bins hold them); bins under 16 ms for Click");
    }
    g_noise_gf = 0;

    printf("Without the sample stream: the click on the filtered force of the steps\n");
    g_no_samples = true;
    check(cycle(0) && res[0].click && res[0].verdict == INSPECT_V_NG && fabs(res[0].click_pct - 20) < 2,
          "found all the same: 20 %, NG");
    g_no_samples = false;

    {
        char why[80];
        inspect_result_why(q, &res[0], why, sizeof(why));
        printf("    why: %s\n", why);
        check(strncmp(why, "click 2", 7) == 0 && strstr(why, "< 35") != NULL, "why: the click rate under 35 %");
    }

    printf("The same button falling 40 %%: OK (35 %% or more)\n");
    g_btn[0].click_frac = 0.4;
    check(cycle(0) && res[0].click && fabs(res[0].click_pct - 40) < 1.5 && res[0].verdict == INSPECT_V_OK &&
              g_seq.st.verdict == INSPECT_V_OK,
          "40 %: OK, and the watch is OK");

    printf("Max Force: the top A (150 gf) against the point's range (customer, 2026-12-13)\n");
    q->force_min_gf = 100;
    q->force_max_gf = 200;
    check(cycle(0) && res[0].verdict == INSPECT_V_OK, "A 150 gf within 100..200: OK");
    q->force_max_gf = 140;
    {
        char why[80];
        const bool ng_hi = cycle(0) && res[0].verdict == INSPECT_V_NG && g_seq.st.verdict == INSPECT_V_NG;
        inspect_result_why(q, &res[0], why, sizeof(why));
        printf("    why: %s\n", why);
        check(ng_hi && strncmp(why, "A 1", 3) == 0 && strstr(why, "> 140") != NULL, "A over 140 gf: NG, why A > 140");
        q->force_min_gf = 160;
        q->force_max_gf = 0;
        const bool ng_lo = cycle(0) && res[0].verdict == INSPECT_V_NG;
        inspect_result_why(q, &res[0], why, sizeof(why));
        printf("    why: %s\n", why);
        check(ng_lo && strstr(why, "< 160") != NULL, "A under min 160 gf (max not judged): NG, why A < 160");
    }
    check(inspect_press_set_key(q, 'v') && q->force_min_gf == 300.0f && q->force_max_gf == 380.0f &&
              strcmp(inspect_press_key_text(q), "Volume key") == 0,
          "Volume key: 300..380 gf");
    check(inspect_press_set_key(q, 'p') && q->force_min_gf == 330.0f && q->force_max_gf == 410.0f &&
              strcmp(inspect_press_key_text(q), "Power/Function key") == 0,
          "Power and Function key: 330..410 gf");
    check(cycle(0) && res[0].verdict == INSPECT_V_NG, "Power key, A 150 gf: NG");
    check(inspect_press_set_key(q, 'n') && q->force_min_gf == 0.0f && q->force_max_gf == 0.0f &&
              strcmp(inspect_press_key_text(q), "-") == 0 && !inspect_press_set_key(q, 'x'),
          "not judged: 0 and 0; another letter refused");

    printf("No click: a plain spring\n");
    g_btn[0].click_mm = 0;
    g_btn[0].bottom_mm = 0;
    check(cycle(0) && !res[0].click && !res[0].no_contact && res[0].verdict == INSPECT_V_NG &&
              fabs((g_impact_max - start) / UPM - (5.0 / 600 + 0.5)) < 0.004 && isnan(res[0].click_b_gf) &&
              fabs(res[0].click_a_gf - 305) < 4,
          "no click by 0.5 mm past the contact: NG; A is the highest force (305 gf)");

    printf("Limit force before the click: the button bottoms out 0.1 mm in, 20000 gf/mm\n");
    g_btn[0].bottom_mm = 0.1;
    g_btn[0].k_hard = 20000;
    check(cycle(0) && res[0].limit_hit && !res[0].click && res[0].verdict == INSPECT_V_NG && res[0].peak_gf < 1050,
          "stopped at 1000 gf: NG, no click");
    g_btn[0].bottom_mm = 0;

    printf("The button 0.8 mm past Start: the press goes on until it touches (user, 2026-12-08)\n");
    g_btn[0].surface = start + 0.8 * UPM;
    check(cycle(0) && !res[0].no_contact && fabs(res[0].contact_mm - (0.8 + 5.0 / 600)) < 0.004 &&
              fabs((g_impact_max - start) / UPM - (0.8 + 5.0 / 600 + 0.5)) < 0.004 && fabs(res[0].click_a_gf - 305) < 4,
          "touched 0.808 mm past Start, then on 0.5 mm past the contact (a plain spring, no click: NG)");

    printf("Not touched within the machine's search, %.1f mm past Start (user, 2026-12-09)\n", (double)g_m.search_mm);
    check(g_m.search_mm == 1.0f, "the search is 1 mm unless set");
    g_btn[0].surface = start + 1.2 * UPM;
    check(cycle(0) && res[0].no_contact && res[0].verdict == INSPECT_V_NG &&
              fabs((g_impact_max - start) / UPM - 1.0) < 0.005,
          "the button 1.2 mm past Start: not touched, NG, Impact stopped 1 mm past Start");
    g_m.search_mm = 1.5f;
    check(cycle(0) && !res[0].no_contact && fabs(res[0].contact_mm - (1.2 + 5.0 / 600)) < 0.004,
          "search set to 1.5 mm: the same button is touched 1.208 mm past Start");
    g_btn[0].surface = start + 1.8 * UPM;
    check(cycle(0) && res[0].no_contact && fabs((g_impact_max - start) / UPM - 1.5) < 0.005,
          "1.8 mm past Start: not touched, Impact stopped 1.5 mm past Start");
    g_m.search_mm = 1.0f;
    g_btn[0].surface = start;

    printf("Linear: 1 mm past the contact and back at the measuring speed, a plain spring\n");
    inspect_press_set_mode(q, INSPECT_MODE_LINEAR);
    check(q->stroke_mm == 1.0f && q->limit_gf == 1000.0f && inspect_recipe_check(&g_r, &g_m, 0, NULL) == NULL,
          "switching takes 1 mm and 1000 gf");
    check(cycle(0) && res[0].mode == INSPECT_MODE_LINEAR && res[0].verdict == INSPECT_V_MEASURED &&
              fabs(res[0].travel_mm - 1.0) < 0.004 && fabs(res[0].peak_gf - 605) < 5 &&
              fabs((g_impact_max - start) / UPM - (5.0 / 600 + 1.0)) < 0.004 && c->end_ms - c->back_ms > 2500,
          "measured, not judged: 1 mm past the contact (605 gf), released at 0.5 mm/s");
    check(g_seq.st.verdict == INSPECT_V_MEASURED, "a watch of Linear points only: Measured");

    printf("Linear, the button 1.9 mm past Start: a longer press than the bins were made for\n");
    const float bin0 = c->bin_ms;
    g_btn[0].surface = start + 1.9 * UPM;
    g_m.search_mm = 2.0f;
    const bool late = cycle(0);
    g_m.search_mm = 1.0f;
    printf("    bin %.2f -> %.2f ms, End at %.0f ms, back at %.0f ms, end %.0f ms\n", (double)bin0, (double)c->bin_ms,
           (double)c->at_end_ms, (double)c->back_ms, (double)c->end_ms);
    check(late && !res[0].no_contact && fabs(res[0].contact_mm - (1.9 + 5.0 / 600)) < 0.004 &&
              fabs(res[0].travel_mm - 1.0) < 0.004 && fabs(res[0].peak_gf - 605) < 5,
          "touched 1.908 mm past Start, 1 mm past the contact (605 gf)");
    check(fabs(c->bin_ms - 2.0f * bin0) < 0.01f && c->end_ms <= INSPECT_CURVE_BINS * c->bin_ms &&
              curve_gaps(0, c->at_end_ms - 1, false) == 0 && curve_gaps(c->back_ms + c->bin_ms, c->end_ms - 1, true) == 0,
          "the bins twice as long: the whole press in them, no gap in or back");
    const double near_end = c->at_end_ms - 2.0 * c->bin_ms;
    const float f_end = curve_at_ms(near_end, false), mm_end = curve_pos_at_ms(near_end);
    printf("    %.0f ms: %.1f gf at %+.3f mm\n", near_end, (double)f_end, (double)mm_end);
    check(fabs(mm_end - 2.908) < 0.15 && fabs(f_end - 600.0 * (mm_end - 1.9)) < 10,
          "just before End: the force of the spring at the position of the bin (600 gf/mm past 1.9 mm)");
    g_btn[0].surface = start;

    printf("Linear P1, P3 and P4 with a Click P2 that is OK, then NG\n");
    inspect_press_set_mode(&g_r.pt[1].press, INSPECT_MODE_CLICK);
    g_btn[1].click_mm = 0.2;
    g_btn[1].click_frac = 0.45;
    g_btn[1].bottom_mm = 0.25;
    g_btn[1].k_hard = 5000;
    const bool mixed = cycle(-1);
    printf("    P1 %s, P2 %s: A %.1f B %.1f %.1f %%, click %d, limit %d, no contact %d; watch %s\n",
           inspect_verdict_text(res[0].verdict), inspect_verdict_text(res[1].verdict), (double)res[1].click_a_gf,
           (double)res[1].click_b_gf, (double)res[1].click_pct, res[1].click, res[1].limit_hit, res[1].no_contact,
           inspect_verdict_text(g_seq.st.verdict));
    check(mixed && res[0].verdict == INSPECT_V_MEASURED && res[1].verdict == INSPECT_V_OK &&
              g_seq.st.verdict == INSPECT_V_OK,
          "the watch takes the verdict of its Click point: OK");
    g_btn[1].click_frac = 0.2;
    check(cycle(-1) && res[1].verdict == INSPECT_V_NG && g_seq.st.verdict == INSPECT_V_NG, "and NG");

    printf("Checks and stored values\n");
    q->mode = INSPECT_MODE_CLICK;
    q->click_drop_gf = 0;
    check(inspect_recipe_check(&g_r, &g_m, 0, NULL) != NULL, "a click drop of 0 is refused");
    q->click_drop_gf = 10;
    q->force_min_gf = 400;
    q->force_max_gf = 300;
    check(inspect_recipe_check(&g_r, &g_m, 0, NULL) != NULL, "Max Force min above max is refused");
    q->force_min_gf = 300;
    q->force_max_gf = 1200;
    check(inspect_recipe_check(&g_r, &g_m, 0, NULL) != NULL, "the limit force under Max Force max is refused");
    q->force_min_gf = q->force_max_gf = 0;
    {
        inspect_press_t k = *q;
        char t[32];
        k.click_min_pct = 40;
        k.click_max_pct = 0;
        inspect_press_rate_text(&k, t, sizeof(t));
        check(inspect_press_rate_ok(&k, 40) && inspect_press_rate_ok(&k, 113) && !inspect_press_rate_ok(&k, 39.9f) &&
                  !inspect_press_rate_ok(&k, NAN) && strcmp(t, "OK from 40 %") == 0, "click rate from 40 %, no upper limit");
        k.click_max_pct = 75;
        inspect_press_rate_text(&k, t, sizeof(t));
        check(inspect_press_rate_ok(&k, 40) && inspect_press_rate_ok(&k, 75) && !inspect_press_rate_ok(&k, 75.1f) &&
                  !inspect_press_rate_ok(&k, 39.9f) && !inspect_press_rate_ok(&k, NAN) && strcmp(t, "OK 40-75 %") == 0,
              "click rate 40 to 75 %");
        const inspect_press_t keep = *q;
        *q = k;
        check(inspect_recipe_check(&g_r, &g_m, 0, NULL) == NULL, "40 to 75 % may run");
        q->click_min_pct = 80;
        check(inspect_recipe_check(&g_r, &g_m, 0, NULL) != NULL, "a click rate from above its to is refused");
        *q = keep;
        /* measured: the click of 20 % within and above the range */
        g_btn[0].click_mm = 0.25;
        g_btn[0].click_frac = 0.2;
        g_btn[0].bottom_mm = 0.30;
        g_btn[0].k_hard = 5000;
        inspect_press_set_mode(q, INSPECT_MODE_CLICK);
        q->click_min_pct = 10;
        q->click_max_pct = 25;
        const bool ran = cycle(0);
        check(ran && res[0].verdict == INSPECT_V_OK, "20 % is within 10 to 25 %: OK");
        q->click_max_pct = 15;
        const bool ran2 = cycle(0);
        inspect_result_why(q, &res[0], t, sizeof(t));
        check(ran2 && res[0].verdict == INSPECT_V_NG && strstr(t, "> 15"), "20 % is above 10 to 15 %: NG, and why");
        *q = keep;
    }
    static inspect_recipe_t r;
    r = g_r;
    r.pt[0].press.mode = 9;
    r.pt[0].press.click_rise_gf = NAN;
    r.pt[0].press.click_min_pct = 300;
    r.pt[0].press.click_max_pct = NAN;
    r.pt[0].press.force_max_gf = NAN;
    inspect_recipe_sanitize(&r);
    check(r.pt[0].press.mode == INSPECT_MODE_CLICK && r.pt[0].press.click_rise_gf == 0 &&
              r.pt[0].press.click_min_pct == 100 && r.pt[0].press.click_max_pct == 0 && r.pt[0].press.force_max_gf == 0,
          "sanitized: an unknown mode is Click, the click values in range");

    g_r.pt[0] = keep_p0;
    g_r.pt[1] = keep_p1;
    g_btn[0] = keep_b0;
    g_btn[1] = keep_b1;
}

static bool in_ya_settle(void) { return g_seq.st.state == INSPECT_ST_YA_SETTLE; }

static void test_ya_exact(void)
{
    sim_axis_t *a = &g_ax[INSPECT_AX_A];
    const int32_t want = g_r.pt[0].pos[INSPECT_AX_A];
    /* Machine, 2026-12-08: A stopped 2 and 3 units short; sent again, it jerked back to 7 and 8 short
     * before it crept onto the point. The user does not want that jerk. */
    printf("A stops 4 units short of the point and stays there\n");
    a->miss = -4;
    a->miss_moves = 1;
    int moves = a->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_ya_settle) && in_ya_settle(),
          "Y and A at the point: settling");
    const uint32_t t_settle = g_now;
    check(run(60000, in_approach) && in_approach() && g_now - t_settle >= (uint32_t)g_m.settle_ms + 700 &&
              fabs(a->pos - (want - 4)) < 0.5 && a->moves == moves + 1,
          "A gets the settle time and 700 ms to creep on, then stays 4 units short: within the drive's "
          "window, so no move is sent again (A would jerk back first)");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");

    printf("A stops 5 units short of the point\n");
    a->miss = -5;
    a->miss_moves = 1;
    moves = a->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              fabs(a->pos - want) <= 1 && a->moves == moves + 2,
          "outside the window: A is sent to the point once more; Impact leaves safe only when A is on it");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");

    printf("A stays off\n");
    a->miss = 5;
    a->miss_moves = 3; /* the move to the point and both moves sent again (YA_EXACT_TRIES) */
    moves = a->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) &&
              g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_YA_OFF &&
              g_seq.st.err_axis == INSPECT_AX_A && a->moves == moves + 3,
          "still 5 units off after it was sent twice more: error 'not exactly on the point', about A");
    check(g_impact_max <= g_m.safe_impact + 1 && impact_at(g_m.safe_impact), "Impact never left safe");
    reset();

    /* Machine, 2026-12-06: after P1, Y stood 2 units short and A 1; both were sent again, and the
     * move put A 8 units short; it crept back only to 3 and the cycle stopped. */
    printf("Y 2 units off, A 1 unit off\n");
    sim_axis_t *x = &g_ax[INSPECT_AX_Y];
    x->miss = -2;
    x->miss_moves = 1;
    a->miss = -1;
    a->miss_moves = 1;
    moves = a->moves;
    int x_moves = x->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              x->moves == x_moves + 1 && a->moves == moves + 1,
          "both within the window: neither is sent to the point again");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");

    printf("Y 6 units off, A 3 units off\n");
    x->miss = -6;
    x->miss_moves = 1;
    a->miss = -3;
    a->miss_moves = 1;
    moves = a->moves;
    x_moves = x->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              x->moves == x_moves + 2 && a->moves == moves + 1 && fabs(a->pos - (want - 3)) < 0.5,
          "only Y is sent to the point again; A, within the window, is left alone");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");

    printf("A ends 6 units short and creeps onto the point, 1 unit every 100 ms\n");
    a->miss = -6;
    a->miss_moves = 1;
    a->creep_ms = 100;
    moves = a->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              fabs(a->pos - want) <= 1 && a->moves == moves + 1,
          "the sequence waits for it: no second move");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");
    a->creep_ms = 0;

    printf("A 1 unit off is close enough\n");
    a->miss = 1;
    a->miss_moves = 1;
    moves = a->moves;
    check(cycle(0) && a->moves == moves + 2 && a->miss_moves == 0, "no second move (to the point and back to load)");

    printf("A dry run does not wait for it\n");
    a->miss = -3;
    a->miss_moves = 1;
    check(start(INSPECT_RUN_DRY, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done, "dry run ends");
    a->miss_moves = 0;
}

static bool in_release(void) { return g_seq.st.state == INSPECT_ST_RELEASE; }

/* The step that ends the press ran 63 ms on the machine (2026-12-06: the trace analysis in double,
 * which the chip emulates): the next step looked before the axis layer had taken the release move,
 * saw Impact standing at End and stopped with "Axis stopped away from its target". */
static void test_slow_step(void)
{
    sim_axis_t *im = &g_ax[INSPECT_AX_IMPACT];
    inspect_in_t in;
    printf("The step that sends the release takes 63 ms\n");
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_release) && in_release(), "releasing");
    check(im->q_valid[0] && im->q_code[0] == C_MOVE && !g_seq.trace_on,
          "the step that ends the press sends the release move and analyses the trace");
#ifdef SEQ_LOG
    inspect_log_timing(g_now, 63000, 0); /* what inspect_task writes after such a step */
#endif
    g_now += 63; /* the axis layer has not run since the move was queued */
    read_in(&in);
    inspect_seq_step(&g_seq, &in, g_now);
    LOG_STEP(&in);
    check(in_release() && g_seq.st.error == INSPECT_ERR_NONE, "the next step waits until the axis has taken the move");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.error == INSPECT_ERR_NONE &&
              g_seq.st.res[0].status == INSPECT_RES_DONE && at_load(),
          "the cycle ends normally");

    printf("The axis layer never takes the release move\n");
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_release) && in_release(), "releasing");
    memset(im->q_valid, 0, sizeof(im->q_valid)); /* the command is lost */
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_COMMAND &&
              g_seq.st.err_axis == INSPECT_AX_IMPACT,
          "error 'axis command not taken', about Impact");
    check(impact_at(g_m.safe_impact), "Impact went back to safe");
    reset();
}

static void test_no_part(void)
{
    printf("No watch loaded\n");
    g_btn[0].present = false;
    const uint32_t ng = g_seq.st.n_ng;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done &&
          g_seq.st.error == INSPECT_ERR_NONE, "the button of point 1 is missing: the cycle still ends");
    check(g_seq.st.res[0].verdict == INSPECT_V_NG && g_seq.st.res[0].no_contact && g_seq.st.verdict == INSPECT_V_NG &&
          g_seq.st.n_ng == ng + 1, "point 1 NG (not touched), cycle NG");
    check(g_seq.st.res[1].status == INSPECT_RES_DONE && g_seq.st.res[1].verdict == INSPECT_V_MEASURED &&
          !g_seq.st.res[1].no_contact, "the other points were measured (Linear: not judged)");
    check(at_load() && !g_ya_moved_unsafe, "ends at the load position");
    g_btn[0].present = true;
}

static void test_collision(void)
{
    printf("Obstacle in front of standby\n");
    const double keep = g_btn[0].surface;
    g_btn[0].surface = standby_of(0) - 500; /* 0.5 mm before standby, stiff */
    g_btn[0].k_gf_mm = 3000;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_COLLISION,
          "stops with 'force during a move'");
    check(impact_at(g_m.safe_impact) && g_impact_max < standby_of(0), "stopped before standby, back at safe");
    reset();
    g_btn[0].surface = keep;
    g_btn[0].k_gf_mm = 600;
}

static void test_overload(void)
{
    printf("Button far stiffer than expected\n");
    g_btn[0].k_gf_mm = 3000000; /* 2 ms at 0.5 mm/s = 3000 gf: jumps over contact and 1.5 x the limit */
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_OVERLOAD,
          "stops with 'force above the limit'");
    check(impact_at(g_m.safe_impact), "Impact went back to safe");
    reset();
    g_btn[0].k_gf_mm = 600;
}

static bool g_stuck; /* the force stays high although Impact backs off */
static bool stuck_until(void)
{
    if (g_seq.st.state == INSPECT_ST_PRESS && g_seq.contact && g_seq.st.point == 0) {
        g_stuck = true;
        g_force_offset += 5000;
        return true;
    }
    return false;
}

/* User, 2026-12-29: a point with far too much force is NG and the cycle still measures the others */
static void test_overload_cycle(void)
{
    printf("Cycle over all points, one far stiffer than expected\n");
    const inspect_result_t *res = g_seq.st.res;
    for (int bad = 0; bad < 2; bad++) {
        const int other = 1 - bad;
        g_btn[bad].k_gf_mm = 3000000; /* jumps over contact and 1.5 x the limit within one step */
        g_ya_moved_unsafe = false;
        const uint32_t ng = g_seq.st.n_ng;
        check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done &&
                  g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.error == INSPECT_ERR_NONE,
              "no error, the cycle ends");
        check(res[bad].status == INSPECT_RES_DONE && res[bad].limit_hit && res[bad].verdict == INSPECT_V_NG &&
                  !res[bad].no_contact && res[bad].peak_gf > 1500.0f,
              "that point is NG: limit reached, its peak force kept");
        check(res[other].status == INSPECT_RES_DONE && !res[other].limit_hit && res[other].presses == 1,
              "the other point is measured");
        check(g_seq.st.verdict == INSPECT_V_NG && g_seq.st.n_ng == ng + 1, "the phone is NG and counted");
        check(impact_at(g_m.safe_impact) && !g_ya_moved_unsafe && !g_seq.st.clamp,
              "Y never moved with X in, the cycle ends as usual");
        g_btn[bad].k_gf_mm = 600;
    }
    printf("The force does not fall although X backs off\n");
    const double offset = g_force_offset;
    g_stuck = false;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, stuck_until) && g_stuck, "force stuck high at point 1");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR &&
              (g_seq.st.error == INSPECT_ERR_OVERLOAD || g_seq.st.error == INSPECT_ERR_COLLISION) &&
              res[1].status == INSPECT_RES_NONE && impact_at(g_m.safe_impact),
          "stops with an error, X at safe, the next point is not pressed");
    g_force_offset = offset;
    reset();
}

/* User, 2026-12-29: VOL-DOWN stood 0.65 .. 0.9 mm nearer than taught, X ran into it on its fast way to the point */
static void test_hit_cycle(void)
{
    printf("Cycle over all points, a key nearer than taught\n");
    const inspect_result_t *res = g_seq.st.res;
    for (int bad = 0; bad < 2; bad++) {
        const int other = 1 - bad;
        const double keep = g_btn[bad].surface;
        g_btn[bad].surface = standby_of(bad) - 0.4 * UPM;
        g_btn[bad].k_gf_mm = 3000;
        g_ya_moved_unsafe = false;
        const uint32_t ng = g_seq.st.n_ng;
        check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done &&
                  g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.error == INSPECT_ERR_NONE,
              "no error, the cycle ends");
        check(res[bad].status == INSPECT_RES_DONE && res[bad].limit_hit && res[bad].verdict == INSPECT_V_NG &&
                  !res[bad].no_contact && !res[bad].click && res[bad].presses == 0 && res[bad].peak_gf > 100.0f &&
                  res[bad].limit_mm < -0.5f && res[bad].limit_mm > -2.0f,
              "that point is NG without a press, with where it was hit");
        check(res[other].status == INSPECT_RES_DONE && !res[other].limit_hit && res[other].presses == 1,
              "the other point is measured");
        check(g_seq.st.verdict == INSPECT_V_NG && g_seq.st.n_ng == ng + 1, "the phone is NG and counted");
        check(impact_at(g_m.safe_impact) && !g_ya_moved_unsafe && !g_seq.st.clamp,
              "Y never moved with X in, the cycle ends as usual");
        g_btn[bad].surface = keep;
        g_btn[bad].k_gf_mm = 600;
    }
    printf("Something in the way, far from the key\n");
    const double keep = g_btn[0].surface;
    g_btn[0].surface = g_r.pt[0].pos[INSPECT_AX_IMPACT] - 2.6 * UPM;
    g_btn[0].k_gf_mm = 3000;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) &&
              g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_COLLISION &&
              res[1].status == INSPECT_RES_NONE && impact_at(g_m.safe_impact),
          "stops the cycle as before, X at safe");
    reset();
    g_btn[0].surface = keep;
    printf("Hit early, and the force stays at Ready\n");
    g_btn[0].surface = standby_of(0) - 0.4 * UPM;
    const double offset = g_force_offset;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_hit), "hit early");
    g_force_offset += 500;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_COLLISION &&
              res[1].status == INSPECT_RES_NONE && impact_at(g_m.safe_impact),
          "stops with an error, the next point is not approached");
    g_force_offset = offset;
    reset();
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_hit), "hit early again");
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && !g_seq.st.busy && g_seq.st.error == INSPECT_ERR_NONE && !g_seq.st.done &&
              impact_at(g_m.safe_impact),
          "STOP meanwhile: stops, X at safe");
    g_btn[0].surface = keep;
    g_btn[0].k_gf_mm = 600;
}

static void test_operator_stop(void)
{
    printf("Stop during the press\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && !g_seq.st.done && g_seq.st.error == INSPECT_ERR_NONE,
          "stops without an error");
    check(impact_at(g_m.safe_impact) && !g_ya_moved_unsafe, "Impact back at safe, Y/A did not move");

    printf("Stop while Y and A move\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_move_ya) && in_move_ya(), "moving Y/A");
    run(30, in_press);
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && g_ax[0].job == JOB_IDLE && g_ax[1].job == JOB_IDLE,
          "Y and A halted, idle");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done,
          "the next cycle runs from wherever the axes stopped");
}

static void test_drive_fault(void)
{
    printf("Drive fault of A while Impact approaches\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach(), "approaching");
    run(6, in_press);
    g_ax[INSPECT_AX_A].fault = true;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_AXIS_FAULT &&
          g_seq.st.err_axis == INSPECT_AX_A, "stops with 'drive fault' of A");
    check(impact_at(g_m.safe_impact), "Impact, still healthy, went back to safe");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_BUSY, "nothing starts before reset");
    reset();
    check(!g_ax[INSPECT_AX_A].fault && g_seq.st.state == INSPECT_ST_IDLE, "reset clears the drive fault");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_AXIS_OFF, "cycle refused: A is off after the fault");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && at_load(),
          "homing brings the machine back");

    printf("Drive fault of Impact during the press\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    g_ax[INSPECT_AX_IMPACT].fault = true;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.err_axis == INSPECT_AX_IMPACT,
          "stops with the fault of Impact");
    check(!impact_at(g_m.safe_impact) && !g_ya_moved_unsafe, "no recovery move is tried; Y and A stay");
    reset();
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && at_load() &&
          !g_ya_moved_unsafe, "homing from on the button: Impact leaves first");
}

static void test_bus_and_force_loss(void)
{
    printf("EtherCAT lost during the cycle\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_move_ya), "running");
    g_bus_ok = false;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_BUS, "stops with a bus error");
    g_bus_ok = true;
    reset();

    printf("Load cell lost\n");
    g_force_ok = false;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NO_FORCE, "cycle refused without a load cell");
    g_force_ok = true;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    g_force_ok = false;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_NO_FORCE &&
          impact_at(g_m.safe_impact), "reading lost during the press: error, Impact back at safe");
    reset();
}

static void test_dry_and_goto(void)
{
    printf("Dry run without a load cell\n");
    g_force_ok = false;
    g_tares = 0;
    check(start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done, "dry run ends");
    double far = 0;
    for (int i = 0; i < g_r.n_points; i++) {
        far = fmax(far, standby_of(i));
    }
    check(g_impact_max <= far + 1 && g_tares == 0 && !g_ya_moved_unsafe && at_load(),
          "Impact never went past standby; ends at the load position");

    printf("Go to a point (teaching)\n");
    check(start(INSPECT_RUN_GOTO, 2, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          fabs(g_ax[0].pos - g_r.pt[2].pos[0]) < 1 && fabs(g_ax[1].pos - g_r.pt[2].pos[1]) < 1 && impact_at(g_m.safe_impact),
          "Y/A at point 3, Impact stays at safe");
    check(start(INSPECT_RUN_GOTO, 1, true) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          impact_at(standby_of(1)) && fabs(g_ax[0].pos - g_r.pt[1].pos[0]) < 1 && !g_ya_moved_unsafe,
          "with standby: Impact retracts, Y/A move, Impact waits 0.5 mm before Start of point 2");
    check(start(INSPECT_RUN_GOTO, 1, true) == INSPECT_ERR_NONE && run(60000, in_move_ya) && in_move_ya() &&
          impact_at(g_m.safe_impact) && run(60000, NULL) && g_seq.st.done && impact_at(standby_of(1)),
          "go-to the point Y/A already stand on: Impact still goes back to safe first");
    check(start(INSPECT_RUN_GOTO, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && at_load() &&
          !g_ya_moved_unsafe, "go to the load position from there");
    check(start(INSPECT_RUN_GOTO, 9, false) == INSPECT_ERR_RECIPE, "a point that does not exist is refused");
    g_force_ok = true;
}

static bool in_first_tare(void) { return g_seq.st.state == INSPECT_ST_FIRST_TARE; }
static bool fix_changed(void)
{
    static bool was;
    const bool c = g_seq.st.fix != was;
    was = g_seq.st.fix;
    return c;
}

static inspect_err_t start_test(int point) /* on a phone held as it is */
{
    inspect_in_t in;
    read_in(&in);
    const inspect_request_t rq = {.run = INSPECT_RUN_CYCLE, .point = (int8_t)point, .test = true};
    watch_from(INSPECT_RUN_CYCLE);
    return inspect_seq_start(&g_seq, &rq, &g_m, &g_r, &g_sc, &in, g_now);
}

/* Held by hand first */
static inspect_err_t hold_test(int point)
{
    inspect_seq_hold(&g_seq, true, &g_m);
    idle(700);
    return start_test(point);
}

static void test_test_point(void)
{
    printf("Test of one point (Main page)\n");
    inspect_seq_hold(&g_seq, false, &g_m);
    idle(1400);
    const int moves = g_ax[0].moves + g_ax[2].moves;
    check(start_test(1) == INSPECT_ERR_NOT_HELD && !g_seq.st.busy && idle(100) && !g_seq.st.fix &&
              moves == g_ax[0].moves + g_ax[2].moves,
          "phone not held: refused, nothing switches or moves");
    check(inspect_seq_valve(&g_seq, true, true) && start_test(1) == INSPECT_ERR_NOT_HELD, "only one clamp on: refused");
    g_grip_used = true;
    g_grip_stuck[0] = true;
    inspect_seq_hold(&g_seq, true, &g_m);
    check(idle(1500) && g_seq.st.fix && g_seq.st.clamp && start_test(1) == INSPECT_ERR_NOT_HELD,
          "both on, but clamp 1 not seen closed: refused");
    g_grip_stuck[0] = false;
    check(idle(700) && inspect_seq_hold(&g_seq, false, &g_m) && idle(1400) && !g_grip_at[0] && !g_grip_at[1], "released");
    g_grip_used = false;
    const uint32_t cycles = g_seq.st.cycles;
    const uint32_t tact = g_seq.st.tact_ms;
    g_seq.st.res[0].status = INSPECT_RES_DONE; /* a result of point 1 from before */
    g_seq.st.res[0].peak_gf = 123.0f;
    check(hold_test(1) == INSPECT_ERR_NONE && g_seq.st.test, "phone held: test of point 2 starts");
    (void)fix_changed();
    check(run(60000, in_first_tare) && g_seq.st.fix && run(60000, fix_changed) && !g_seq.st.busy,
          "the phone stays held all the way");
    check(g_seq.st.done && g_seq.st.state == INSPECT_ST_IDLE, "it ends without an error");
    const inspect_result_t *r = &g_seq.st.res[1];
    check(r->status == INSPECT_RES_DONE && !r->no_contact && !r->limit_hit && fabs(r->contact_mm - 0.008) < 0.01,
          "point 2 measured, contact on Start");
    check(impact_at(g_m.safe_impact) && fabs(g_ax[0].pos - g_r.pt[1].pos[0]) < 1 &&
              fabs(g_ax[1].pos - g_r.pt[1].pos[1]) < 1 && !g_ya_moved_unsafe,
          "Impact back at safe, Y and A stay on point 2");
    check(idle(700) && g_seq.st.fix && g_seq.st.clamp, "and the phone is still held after it");
    check(g_seq.st.res[0].status == INSPECT_RES_DONE && g_seq.st.res[0].peak_gf == 123.0f && g_seq.st.cycles == cycles,
          "point 1 keeps its result; a test is not counted");
    check(tact > 0 && g_seq.st.tact_ms == tact, "the tact time stays that of the last cycle");

    /* Start taught too deep: the limit is reached on the way to End */
    const inspect_press_t keep = g_r.pt[1].press;
    g_r.pt[1].press.limit_gf = 90.0f; /* 0.15 mm into the button at 600 gf/mm */
    check(start_test(1) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && g_seq.st.state == INSPECT_ST_IDLE &&
              g_seq.st.error == INSPECT_ERR_NONE,
          "limit reached in a test: no error");
    check(r->limit_hit && r->verdict == INSPECT_V_NG && fabs(r->limit_mm - 0.15) < 0.03 && r->peak_gf >= 90.0f &&
              r->peak_gf < 105.0f,
          "the press stopped at the limit, about 0.15 mm past Start (NG)");
    check(g_impact_max < g_r.pt[1].pos[INSPECT_AX_IMPACT] + 0.2 * UPM, "Impact did not go on to End");
    check(impact_at(g_m.safe_impact) && g_seq.st.fix && r->presses == 1, "backed off to safe, phone held, no second press");
    /* The same in a cycle, on the first point: NG, and the cycle goes on (user, 2026-12-07) */
    const inspect_press_t keep0 = g_r.pt[0].press;
    const inspect_press_t lim1 = g_r.pt[1].press;
    g_r.pt[1].press = keep;
    g_r.pt[0].press = lim1;
    const inspect_result_t *r0 = &g_seq.st.res[0];
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done &&
              g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.error == INSPECT_ERR_NONE,
          "the limit in a cycle: no error, the cycle ends");
    check(r0->limit_hit && r0->verdict == INSPECT_V_NG && r0->peak_gf < 105.0f && g_seq.st.verdict == INSPECT_V_NG,
          "the point stopped at the limit is NG, and so is the cycle");
    check(r->status == INSPECT_RES_DONE && !r->limit_hit && r->presses == 1,
          "the next point is still measured");
    check(impact_at(g_m.safe_impact) && !g_seq.st.fix, "the cycle ends as usual: Impact at safe, watch released");
    g_r.pt[0].press = keep0;
    g_r.pt[1].press = lim1;
    g_btn[1].k_gf_mm = 800000; /* jumps far above the limit within one step */
    check(hold_test(1) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR &&
              g_seq.st.error == INSPECT_ERR_OVERLOAD,
          "a test above 1.5 x the limit: error after all");
    check(g_seq.st.clamp && g_seq.st.fix, "a test that ends in an error keeps the watch held");
    reset();
    g_btn[1].k_gf_mm = 600;
    g_r.pt[1].press = keep;
    check(start_test(1) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && !r->limit_hit && g_seq.st.clamp &&
              g_seq.st.fix,
          "back to normal: the phone still held, the next test starts at once and keeps it");
    check(inspect_seq_hold(&g_seq, false, &g_m) && idle(700) && !g_seq.st.clamp && !g_seq.st.fix, "released by hand");
}

static void test_fixture(void)
{
    printf("Fixture: clamp, then fix; released the other way round\n");
    inspect_seq_hold(&g_seq, false, &g_m);
    idle(400);
    (void)fix_changed();
    g_m.clamp_ms = 200;
    g_m.fix_ms = 100;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "cycle starts");
    const uint32_t t0 = g_now;
    check(run(5000, fix_changed) && g_seq.st.clamp && g_seq.st.fix && g_now - t0 >= 200 && g_now - t0 < 230,
          "fix comes on 200 ms after clamp");
    const uint32_t t1 = g_now;
    check(run(5000, in_first_tare) && g_now - t1 >= 100 && g_now - t1 < 110 && impact_at(g_m.safe_impact),
          "the cycle goes on 100 ms after that");
    check(run(60000, fix_changed) && g_seq.st.clamp && !g_seq.st.fix && at_load(), "at the load position: fix off first");
    const uint32_t t2 = g_now;
    check(run(5000, NULL) && g_seq.st.done && !g_seq.st.clamp && !g_seq.st.fix && g_now - t2 >= 300 && g_now - t2 < 320,
          "then clamp off, then the cycle is done");
    check(start(INSPECT_RUN_DRY, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && !g_seq.st.clamp,
          "a dry run leaves the fixture alone");
    /* By hand (teaching with the watch held): the same order and waits */
    check(inspect_seq_hold(&g_seq, true, &g_m) && g_seq.st.clamp && !g_seq.st.fix, "hold by hand: clamp on at once");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_BUSY, "no run starts while the fixture switches");
    check(idle(190) && g_seq.st.clamp && !g_seq.st.fix, "fix still off 190 ms later");
    check(idle(20) && g_seq.st.clamp && g_seq.st.fix, "fix on 200 ms after clamp");
    check(inspect_seq_hold(&g_seq, true, &g_m) && g_seq.st.clamp && g_seq.st.fix, "held again: nothing switches");
    check(inspect_seq_hold(&g_seq, false, &g_m) && g_seq.st.clamp && !g_seq.st.fix, "release by hand: fix off first");
    check(idle(90) && g_seq.st.clamp && idle(20) && !g_seq.st.clamp, "clamp off 100 ms after fix");
    check(start(INSPECT_RUN_DRY, 0, false) == INSPECT_ERR_NONE && run(60000, NULL), "then runs start again");
    check(inspect_seq_hold(&g_seq, true, &g_m) && idle(400) && start(INSPECT_RUN_GOTO, 1, false) == INSPECT_ERR_NONE &&
              run(60000, NULL) && g_seq.st.done && g_seq.st.clamp && g_seq.st.fix,
          "held by hand, a go-to keeps the watch held");
    check(inspect_seq_hold(&g_seq, false, &g_m) && idle(400) && !g_seq.st.clamp && !g_seq.st.fix, "released again");

    /* Fix only (machine.use_clamp 0, user 2026-12-06): the clamp output never comes on */
    g_m.use_clamp = 0;
    (void)fix_changed();
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "without the clamp: cycle starts");
    const uint32_t t3 = g_now;
    check(run(5000, fix_changed) && g_seq.st.fix && !g_seq.st.clamp && g_now - t3 < 20, "fix comes on at once");
    const uint32_t t4 = g_now;
    check(run(5000, in_first_tare) && g_now - t4 >= 100 && g_now - t4 < 110 && !g_seq.st.clamp,
          "the cycle goes on fix_ms after that");
    check(run(60000, fix_changed) && !g_seq.st.fix && !g_seq.st.clamp && at_load(), "at the load position: fix off");
    const uint32_t t5 = g_now;
    check(run(5000, NULL) && g_seq.st.done && !g_seq.st.clamp && g_now - t5 >= 100 && g_now - t5 < 120,
          "then the cycle is done fix_ms later (no clamp to wait for)");
    check(inspect_seq_hold(&g_seq, true, &g_m) && g_seq.st.fix && !g_seq.st.clamp, "hold by hand: fix on at once");
    check(start(INSPECT_RUN_DRY, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.fix && !g_seq.st.clamp,
          "nothing left switching: a run may start at once, the watch stays held");
    check(inspect_seq_hold(&g_seq, false, &g_m) && !g_seq.st.fix && !g_seq.st.clamp, "release by hand: fix off at once");

    /* Both together (INSPECT_HOLD_TOGETHER, the phone machine): one wait, the longer of the two */
    g_m.use_clamp = INSPECT_HOLD_TOGETHER; /* clamp 200 ms, fix 100 ms */
    (void)fix_changed();
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "both together: cycle starts");
    const uint32_t t6 = g_now;
    check(run(5000, fix_changed) && g_seq.st.fix && g_seq.st.clamp && g_now - t6 < 20, "both on at once");
    const uint32_t t7 = g_now;
    check(run(5000, in_first_tare) && g_now - t7 >= 200 && g_now - t7 < 210, "the cycle goes on after the longer wait");
    check(run(60000, fix_changed) && !g_seq.st.fix && !g_seq.st.clamp && at_load(), "both off at the load position");
    const uint32_t t8 = g_now;
    check(run(5000, NULL) && g_seq.st.done && g_now - t8 >= 200 && g_now - t8 < 220, "done one wait later");
    check(inspect_seq_hold(&g_seq, true, &g_m) && g_seq.st.fix && g_seq.st.clamp, "by hand: both on at once");
    check(inspect_seq_hold(&g_seq, false, &g_m) && !g_seq.st.fix && !g_seq.st.clamp, "by hand: both off at once");
    /* One alone, to test it; the cycle after it still switches and waits for the other */
    check(inspect_seq_valve(&g_seq, false, true) && g_seq.st.clamp && !g_seq.st.fix, "clamp alone on");
    check(inspect_seq_valve(&g_seq, true, true) && inspect_seq_valve(&g_seq, false, false) && !g_seq.st.clamp && g_seq.st.fix,
          "fix alone on");
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "a cycle starts with one still on");
    const uint32_t t9 = g_now;
    check(run(5000, in_first_tare) && g_seq.st.fix && g_seq.st.clamp && g_now - t9 >= 200, "it brings the other on and waits");
    check(!inspect_seq_valve(&g_seq, false, false) && g_seq.st.clamp, "no solenoid by hand during a run");
    check(run(60000, NULL) && g_seq.st.done && !g_seq.st.fix && !g_seq.st.clamp, "released at the end");

    /* With sensors: the run waits for them, and stops if one is not reached or lost */
    idle(700);
    g_grip_used = true;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "sensors: cycle starts");
    const uint32_t t10 = g_now;
    check(run(5000, in_first_tare) && g_now - t10 >= 500 && g_now - t10 < 530, "it waits until both are seen closed");
    check(run(60000, NULL) && g_seq.st.done && !g_grip_at[0] && !g_grip_at[1], "and at the end until both are seen open");
    g_grip_stuck[1] = true;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "clamp 2 stuck open: cycle starts");
    const uint32_t t11 = g_now;
    check(run(10000, NULL) && g_seq.st.error == INSPECT_ERR_CLAMP && g_seq.st.grip_bad == 2 && g_seq.st.grip_on &&
              g_now - t11 >= 3200 && g_now - t11 < 4000,
          "error after 3 s: clamp 2 not closed, nothing measured");
    g_grip_stuck[1] = false;
    reset();
    check(inspect_seq_hold(&g_seq, false, &g_m) && idle(700), "reset and released");
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_press), "next cycle presses");
    g_grip_at[0] = false;
    g_grip_stuck[0] = true;
    check(run(10000, NULL) && g_seq.st.error == INSPECT_ERR_CLAMP && g_seq.st.grip_bad == 1 && impact_at(g_m.safe_impact),
          "clamp 1 opens during the press: error, X back at Ready");
    g_grip_stuck[0] = false;
    reset();
    check(inspect_seq_hold(&g_seq, false, &g_m) && idle(700), "reset and released again");
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_press), "clamps close, press");
    g_grip_stuck[0] = g_grip_stuck[1] = true;
    check(run(60000, NULL) && g_seq.st.error == INSPECT_ERR_CLAMP && g_seq.st.grip_bad == 3 && !g_seq.st.grip_on,
          "not seen open at the end: error");
    g_grip_stuck[0] = g_grip_stuck[1] = false;
    reset();
    idle(700);
    g_grip_used = false;
    g_m.use_clamp = INSPECT_HOLD_IN_TURN;
    g_m.clamp_ms = g_m.fix_ms = 300;
}

static void test_hold_and_emergency(void)
{
    printf("Fixture and emergency stop\n");
    /* An error keeps the watch held (test_test_point); the last test released it at its end. */
    check(!g_seq.st.clamp && !g_seq.st.fix && inspect_seq_hold(&g_seq, true, &g_m) && idle(400) && g_seq.st.clamp &&
              g_seq.st.fix && inspect_seq_hold(&g_seq, false, &g_m) && idle(400) && !g_seq.st.clamp && !g_seq.st.fix,
          "held and released by hand");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_move_ya) && g_seq.st.clamp && g_seq.st.fix,
          "clamp and fix on before Y and A move");
    run(60000, in_press);
    inspect_in_t in;
    read_in(&in);
    const double at = g_ax[INSPECT_AX_IMPACT].pos;
    inspect_seq_emergency(&g_seq, &in);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_EMERGENCY,
          "emergency during the press: ERROR 'Emergency stop'");
    check(fabs(g_ax[INSPECT_AX_IMPACT].pos - at) < 50 && !g_ya_moved_unsafe, "no recovery move: Impact stays");
    check(g_seq.st.clamp && g_seq.st.fix, "the watch stays held");
    check(inspect_seq_hold(&g_seq, false, &g_m) && idle(400) && !g_seq.st.clamp, "released by hand when stopped");
    reset();
    read_in(&in);
    inspect_seq_emergency(&g_seq, &in);
    check(g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_EMERGENCY && !g_seq.st.busy,
          "emergency while idle: ERROR too");
    reset();
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done &&
          !g_seq.st.clamp && !g_seq.st.fix, "next cycle runs and releases the watch at the end");
}

static bool in_unload(void) { return g_seq.st.state == INSPECT_ST_UNLOAD; }
static bool in_home_ya(void) { return g_seq.st.state == INSPECT_ST_HOME_YA; }

/* INIT (user, 2026-12-28): from wherever a stop, an error or the emergency stop left the machine */
static void test_init(void)
{
    const uint8_t clamp_was = g_m.use_clamp;
    g_m.use_clamp = INSPECT_HOLD_TOGETHER;
    g_grip_used = true;
    idle(1400);
    printf("Init after a stop during a press\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_BUSY, "refused while the cycle runs");
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && !g_seq.st.done && g_seq.st.clamp && g_seq.st.fix && !at_load(),
          "stopped: Y at the point, the phone clamped");
    reset();
    check(g_seq.st.clamp && !at_load(), "a reset does not change that");
    const uint32_t cycles = g_seq.st.cycles;
    g_force_offset += 500.0; /* the zero is off, e.g. zeroed by hand while the reading was wrong */
    g_tares = 0;
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_NONE && run(60000, in_unload) && in_unload() &&
              impact_at(g_m.safe_impact) && g_seq.st.clamp, "init: X at Ready first, the phone still clamped");
    check(g_tares == 1 && fabs(raw_force() - g_tare) < 1.0, "the force zeroed there, X off the key");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.state == INSPECT_ST_IDLE && at_load() && !g_seq.st.clamp &&
              !g_seq.st.fix && !g_ya_moved_unsafe, "then Y at Ready, clamps open");
    check(g_seq.st.res[0].status == INSPECT_RES_NONE && g_seq.st.verdict == INSPECT_V_NONE && g_seq.st.cycles == cycles,
          "no results, no verdict, the counter as before");
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && at_load() &&
              g_seq.st.run_ms < 1000 && g_tares == 2, "again, already there: done at once, zeroed again");

    printf("Init from an error, a drive fault and the emergency stop\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    g_ax[INSPECT_AX_IMPACT].fault = true;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && !impact_at(g_m.safe_impact), "fault of X on the key");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_BUSY, "a cycle needs the reset");
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && at_load() &&
              g_seq.st.error == INSPECT_ERR_NONE && !g_seq.st.clamp && !g_ya_moved_unsafe && g_ax[INSPECT_AX_IMPACT].enabled,
          "init clears the fault, X leaves the key before Y moves");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    inspect_in_t in;
    read_in(&in);
    inspect_seq_emergency(&g_seq, &in);
    run(60000, NULL);
    for (int i = 0; i < INSPECT_AX_COUNT; i++) { /* as inspect.c: servos off; and one lost its home */
        g_ax[i].enabled = false;
    }
    g_ax[INSPECT_AX_Y].homed = false;
    g_home_order_bad = 0;
    g_tares = 0;
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_NONE && run(60000, in_home_ya) && in_home_ya() &&
              impact_at(g_m.safe_impact) && g_seq.st.clamp, "servos off, not homed: X homes first, the phone still clamped");
    check(run(60000, NULL) && g_seq.st.done && at_load() && !g_seq.st.clamp && g_home_order_bad == 0 && g_tares == 1,
          "then Y, then released, the force zeroed once");

    printf("Init stopped, a clamp that does not open, no EtherCAT\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press), "pressing");
    inspect_seq_stop(&g_seq);
    run(60000, NULL);
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_NONE && run(60000, in_unload), "init runs");
    run(30, in_press);
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && !g_seq.st.done && g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.clamp && g_ax[0].job == JOB_IDLE,
          "STOP stops it, the phone stays clamped");
    g_grip_stuck[1] = true;
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR &&
              g_seq.st.error == INSPECT_ERR_CLAMP, "a clamp that does not open is an error");
    g_grip_stuck[1] = false;
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
              g_seq.st.error == INSPECT_ERR_NONE, "init again after it is freed");
    g_bus_ok = false;
    check(start(INSPECT_RUN_INIT, -1, false) == INSPECT_ERR_BUS, "refused without EtherCAT");
    g_bus_ok = true;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done, "a cycle runs after it");
    g_grip_used = false;
    g_m.use_clamp = clamp_was;
    idle(1400);
}

static bool in_end_retract(void) { return g_seq.st.state == INSPECT_ST_END_RETRACT; }

/* Clear far (user, 2026-12-07 and 2026-12-14: a shorter tact time) */
static void test_clear(void)
{
    const inspect_result_t *res = g_seq.st.res;
    for (int i = 0; i < g_r.n_points; i++) {
        g_r.pt[i].enabled = i < 2;
    }
    printf("Clear: Impact backs off only to Clear between the points\n");
    check(cycle(-1) && at_load(), "reference: a cycle of 2 points without Clear");
    const uint32_t t_safe = g_seq.st.run_ms;
    g_m.use_clear = 1;
    g_m.clear_impact = 9000; /* 1.5 mm behind the nearest standby (10.5 mm) */
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(),
          "cycle with Clear: first press");
    check(g_ya_impact_max > g_m.safe_impact + 1000 && g_ya_impact_max <= g_m.clear_impact + 20,
          "Impact went from safe to Clear while Y and A moved to the first point, never past Clear");
    g_track_min = true;
    g_impact_min = g_ax[INSPECT_AX_IMPACT].pos;
    check(run(60000, in_end_retract) && in_end_retract(), "last point done");
    g_track_min = false;
    check(g_impact_min >= g_m.clear_impact - 20, "between the two points Impact backed off only to Clear");
    check(run(60000, NULL) && g_seq.st.done && res[0].status == INSPECT_RES_DONE && res[1].status == INSPECT_RES_DONE,
          "the cycle ends, both points measured");
    check(!g_ya_moved_unsafe && at_load(),
          "Y and A moved only with Impact between safe and Clear; ends with Impact at safe, Y/A at load");
    printf("    tact %u ms with Clear, %u ms without\n", (unsigned)g_seq.st.run_ms, (unsigned)t_safe);
    check(g_seq.st.run_ms + 300 < t_safe, "shorter tact time");

    printf("Y and A moved by hand: the first move with Impact at safe\n");
    g_ax[INSPECT_AX_Y].pos = g_ax[INSPECT_AX_Y].target = 15000;          /* neither load nor a point */
    g_ax[INSPECT_AX_IMPACT].pos = g_ax[INSPECT_AX_IMPACT].target = 5000; /* between safe and Clear */
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach(),
          "approaching the first point");
    check(g_ya_impact_max <= g_m.safe_impact + 20, "Impact went back to safe first and stood there while Y and A moved");
    check(run(60000, NULL) && g_seq.st.done && !g_ya_moved_unsafe && at_load(), "then the cycle as usual");

    printf("Test, go-to and dry run with Clear\n");
    check(hold_test(1) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && !g_ya_moved_unsafe &&
              g_ya_impact_max > g_m.safe_impact + 1000,
          "a test from the load position: Impact to Clear while Y and A move");
    check(impact_at(g_m.safe_impact) && fabs(g_ax[0].pos - g_r.pt[1].pos[0]) < 1 && fabs(g_ax[1].pos - g_r.pt[1].pos[1]) < 1,
          "it ends with Impact at safe, Y and A on the point");
    check(start(INSPECT_RUN_GOTO, 0, true) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
              impact_at(standby_of(0)) && !g_ya_moved_unsafe && g_ya_impact_max <= g_m.safe_impact + 20,
          "go-to (teaching) still moves Y and A with Impact at safe");
    check(start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
              !g_ya_moved_unsafe && at_load() && g_impact_max <= standby_of(1) + 1,
          "dry run: never past standby, Y and A move with Impact at Clear, ends at load");

    printf("Stop while Y and A move and Impact goes to Clear\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_move_ya) && in_move_ya(), "moving");
    run(30, in_press);
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && impact_at(g_m.safe_impact) && !g_ya_moved_unsafe,
          "Impact back at safe");

    printf("Clear taught wrong\n");
    int bad = -2;
    g_m.clear_impact = 11200; /* in front of Start of point 1 (11.0 mm) */
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_RECIPE && inspect_recipe_check(&g_r, &g_m, -1, &bad) &&
              bad == 0,
          "Clear in front of a Start: cycle refused, about that point");
    g_m.clear_impact = 1000; /* behind safe */
    const char *why = inspect_recipe_check(&g_r, &g_m, -1, &bad);
    check(start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_RECIPE && why && strstr(why, "Clear far is behind Ready") &&
              bad == -1,
          "Clear behind safe: refused");
    check(start(INSPECT_RUN_GOTO, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done,
          "go-to does not use Clear: it runs");
    check(start(INSPECT_RUN_GOTO, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && at_load(), "back to load");
    g_m.use_clear = 0;
    g_m.clear_impact = 0;
    for (int i = 0; i < g_r.n_points; i++) {
        g_r.pt[i].enabled = 1;
    }
}

static int g_wait_point;
static bool moving_to(void) { return g_seq.st.state == INSPECT_ST_MOVE_YA && g_seq.st.point == g_wait_point; }
static bool ya_settling(void) { return g_seq.st.state == INSPECT_ST_YA_SETTLE; }

/* The next move of the run in progress to point p: the nearest and farthest Impact stood from safe
 * while Y and A moved. */
static bool move_impact(int p, double *lo, double *hi)
{
    g_wait_point = p;
    if (!run(60000, moving_to) || !moving_to()) {
        return false;
    }
    g_ya_impact_min = 1e9;
    g_ya_impact_max = -1e9;
    if (!run(60000, ya_settling) || !ya_settling()) {
        return false;
    }
    *lo = g_ya_impact_min;
    *hi = g_ya_impact_max;
    return true;
}

static bool stood_at(double lo, double hi, double pos)
{
    return fabs(lo - pos) <= 20 && fabs(hi - pos) <= 20;
}

/* Clear near (user, 2026-12-07): two buttons on the same side, a short turn between them */
static void test_clear_near(void)
{
    const inspect_recipe_t keep_r = g_r;
    const inspect_machine_t keep_m = g_m;
    inspect_recipe_init(&g_r, "Near");
    for (int b = 0; b < 3; b++) {
        add_button(b); /* standby 10.5, 11.0, 10.7 mm */
    }
    g_m.use_clear = 1;
    g_m.clear_impact = 6000;
    double lo = 0, hi = 0;
    int bad = -2;

    printf("Clear near: chosen for P1 to P2, P2 to P3 by Clear far\n");
    /* twice: the first starts with the watch still held from the scenario before, without the waits */
    check(cycle(-1) && cycle(-1) && at_load(), "reference: 3 points, every move by Clear far");
    const uint32_t t_far = g_seq.st.run_ms;
    check(inspect_near_key(&g_r, 0) != 0 && inspect_near_key(&g_r, 2) == 0 && !inspect_near_valid(&g_r, 0),
          "a move has a key; none after the last point; nothing chosen yet");
    check(!inspect_near_set(&g_r, 2, true) && inspect_near_set(&g_r, 0, true) && inspect_near_valid(&g_r, 0) &&
              inspect_near_used(&g_r, 0) && !inspect_near_valid(&g_r, 1),
          "Clear near chosen for P1 to P2 (refused after the last point)");
    g_m.use_near = 1;
    g_m.near_impact = 9500; /* 1.0 mm behind the standby of P1, the nearer of the two */
    check(inspect_recipe_check(&g_r, &g_m, -1, &bad) == NULL && inspect_clear_check(&g_r, &g_m, UPM, -1, &bad) == NULL,
          "the recipe may run");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && move_impact(0, &lo, &hi) &&
              lo >= g_m.safe_impact - 20 && stood_at(hi, hi, g_m.clear_impact),
          "load to P1: Impact from safe to Clear far while Y and A move");
    check(move_impact(1, &lo, &hi) && stood_at(lo, hi, g_m.near_impact),
          "P1 to P2: Y and A moved with Impact at Clear near");
    check(move_impact(2, &lo, &hi) && stood_at(lo, hi, g_m.clear_impact), "P2 to P3: by Clear far");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[2].status == INSPECT_RES_DONE && !g_ya_moved_unsafe &&
              at_load(),
          "the cycle ends at the load position, all measured");
    printf("    tact %u ms, %u ms with every move by Clear far\n", (unsigned)g_seq.st.run_ms, (unsigned)t_far);
    check(g_seq.st.run_ms + 150 < t_far, "shorter tact time");

    printf("The choice holds only for the move it was made for\n");
    g_r.pt[1].pos[INSPECT_AX_Y] += 10; /* P2 taught again a little elsewhere */
    check(!inspect_near_valid(&g_r, 0) && start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_NONE &&
              move_impact(1, &lo, &hi) && stood_at(lo, hi, g_m.clear_impact) && run(60000, NULL) && g_seq.st.done,
          "Y of P2 changed: the choice no longer holds, P1 to P2 by Clear far (dry run)");
    g_r.pt[1].pos[INSPECT_AX_Y] -= 10;
    check(inspect_near_valid(&g_r, 0), "Y of P2 back as it was: it holds again");
    inspect_recipe_move(&g_r, 1, 2);
    check(!inspect_near_valid(&g_r, 0), "P2 and P3 swapped: P1 goes elsewhere now, the choice no longer holds");
    inspect_recipe_move(&g_r, 2, 1);
    check(inspect_near_valid(&g_r, 0), "swapped back: it holds");
    g_r.pt[1].enabled = 0;
    check(!inspect_near_used(&g_r, 0) && start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_NONE &&
              move_impact(2, &lo, &hi) && stood_at(lo, hi, g_m.clear_impact) && run(60000, NULL) && g_seq.st.done &&
              !g_ya_moved_unsafe,
          "P2 left out: P1 to P3 by Clear far");
    g_r.pt[1].enabled = 1;
    check(cycle(1) && g_seq.st.res[1].status == INSPECT_RES_DONE && !g_ya_moved_unsafe,
          "a cycle of P2 alone: no move between points");

    printf("Clear near without Clear far\n");
    g_m.use_clear = 0;
    check(start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_NONE && move_impact(0, &lo, &hi) &&
              hi <= g_m.safe_impact + 20 && move_impact(1, &lo, &hi) && stood_at(lo, hi, g_m.near_impact) &&
              move_impact(2, &lo, &hi) && hi <= g_m.safe_impact + 20 && run(60000, NULL) && g_seq.st.done &&
              !g_ya_moved_unsafe && at_load(),
          "the chosen move by Clear near, the others with Impact at safe");
    g_m.use_clear = 1;

    printf("Stop while Y and A move by Clear near\n");
    g_wait_point = 1;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, moving_to) && moving_to(), "moving");
    run(30, NULL);
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && impact_at(g_m.safe_impact) && !g_ya_moved_unsafe,
          "Impact back at safe");
    check(start(INSPECT_RUN_GOTO, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && at_load(), "back to load");

    printf("Clear near or far taught wrong\n");
    g_m.near_impact = 9600; /* 0.9 mm behind the standby of P1 */
    const char *why = inspect_clear_check(&g_r, &g_m, UPM, -1, &bad);
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_RECIPE && why && strstr(why, "Clear near") && bad == 0,
          "Clear near less than 1 mm behind the standby of P1: refused, about P1");
    check(start(INSPECT_RUN_CYCLE, 2, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done,
          "a cycle of P3 alone does not use Clear near: it runs");
    g_m.near_impact = 9500;
    g_m.clear_impact = 5000;
    g_r.pt[0].pos[INSPECT_AX_IMPACT] = 6300; /* Start of P1 1.3 mm in front of Clear far: standby 0.8 mm */
    why = inspect_clear_check(&g_r, &g_m, UPM, -1, &bad);
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_RECIPE && why && strstr(why, "Clear far") && bad == 0,
          "Clear far less than 1 mm behind a standby: refused, about that point");
    g_r.pt[0].pos[INSPECT_AX_IMPACT] = 11000;
    g_m.clear_impact = 6000;
    g_m.near_impact = 5000;
    why = inspect_recipe_check(&g_r, &g_m, -1, &bad);
    check(start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_RECIPE && why && strstr(why, "Clear near is behind Clear far"),
          "Clear near behind Clear far: refused");
    g_m.near_impact = 1000;
    why = inspect_recipe_check(&g_r, &g_m, -1, &bad);
    check(start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_RECIPE && why && strstr(why, "Clear near is behind Ready"),
          "Clear near behind safe: refused");

    g_r.pt[0].near_next = 1;
    g_r.pt[0].near_key = 0;
    g_r.pt[1].near_next = 0;
    g_r.pt[1].near_key = 0x1234;
    inspect_recipe_sanitize(&g_r);
    check(!inspect_near_valid(&g_r, 0) && g_r.pt[1].near_key == 0, "a stored choice without its key does not hold");
    g_r = keep_r;
    g_m = keep_m;
}

static void test_not_homed(void)
{
    printf("Axis lost its home (bus restart)\n");
    g_ax[INSPECT_AX_Y].homed = false;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NOT_HOMED && start(INSPECT_RUN_GOTO, 0, false) == INSPECT_ERR_NOT_HOMED,
          "cycle and go-to refused until homed again");
    g_ax[INSPECT_AX_Y].homed = true;

    printf("Old axis error left from a manual jog\n");
    g_ax[INSPECT_AX_A].error = 12;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done,
          "cleared at the start, the cycle runs");
}

/* The phone frame (user, 2026-12-27): 4 keys x 3 points with the customer's ranges, then a whole cycle */
static void test_phone(void)
{
    printf("Phone frame: 4 keys x 3 points\n");
    static const char *const names[INSPECT_PHONE_POINTS] = {
        "VOL-UP 1", "VOL-UP 2", "VOL-UP 3", "VOL-DOWN 4", "VOL-DOWN 5", "VOL-DOWN 6",
        "POWER 7", "POWER 8", "POWER 9", "FUNCTION 10", "FUNCTION 11", "FUNCTION 12"};
    static inspect_recipe_t keep_r;
    static sim_button_t keep_b[N_BUTTONS];
    keep_r = g_r;
    memcpy(keep_b, g_btn, sizeof(keep_b));
    inspect_recipe_phone(&g_r, "Phone Frame");
    bool ok = g_r.n_points == 12 && strcmp(g_r.name, "Phone Frame") == 0;
    for (int i = 0; i < g_r.n_points; i++) {
        const inspect_press_t *q = &g_r.pt[i].press;
        ok = ok && strcmp(g_r.pt[i].name, names[i]) == 0 && g_r.pt[i].enabled && q->mode == INSPECT_MODE_CLICK &&
             q->click_min_pct == 35.0f && q->force_min_gf == (i < 6 ? 300.0f : 330.0f) &&
             q->force_max_gf == (i < 6 ? 380.0f : 410.0f) && q->limit_gf > q->force_max_gf;
    }
    check(ok, "12 points named by key; Volume 300..380, Power and Function 330..410 gf, click from 35 %");

    int bad = -2;
    const inspect_machine_t keep_m = g_m;
    g_m.safe_impact = -500; /* Ready behind 0: Start 0 of a point not taught lies in front of it */
    g_m.use_clear = 0;
    g_m.use_near = 0;
    const char *why = inspect_recipe_check(&g_r, &g_m, -1, &bad);
    check(why != NULL && bad == 0 && strstr(why, "Not taught") != NULL, "a point not taught is refused, wherever Ready is");
    check(start(INSPECT_RUN_GOTO, 4, false) == INSPECT_ERR_RECIPE, "no go-to to a point not taught (Y and A would go to 0)");
    g_m = keep_m;
    g_m.use_clear = 0;
    g_m.use_near = 0;

    /* the force each button clicks at (gf) and its fall (%); P2 too soft, P6 too hard, P8 no better than 30 % */
    static const double a_gf[12] = {340, 280, 350, 330, 365, 395, 370, 380, 350, 395, 340, 400};
    static const double fall[12] = {.42, .42, .42, .42, .42, .42, .42, .30, .42, .42, .42, .42};
    memset(g_btn, 0, sizeof(g_btn));
    for (int i = 0; i < 12; i++) {
        g_btn[i] = (sim_button_t){.present = true, .x = 20000 + 1000 * i, .a = 3000, .surface = 11000 + 20 * i,
                                  .k_gf_mm = a_gf[i] / 0.25, .click_mm = 0.25, .click_frac = fall[i]};
        g_r.pt[i].pos[INSPECT_AX_Y] = g_btn[i].x;
        g_r.pt[i].pos[INSPECT_AX_A] = g_btn[i].a;
        g_r.pt[i].pos[INSPECT_AX_IMPACT] = (int32_t)g_btn[i].surface;
    }
    g_noise_gf = 1.0;
    check(inspect_recipe_check(&g_r, &g_m, -1, &bad) == NULL && cycle(-1), "taught: the cycle of 12 points runs to its end");
    g_noise_gf = 0;
    const inspect_result_t *res = g_seq.st.res;
    ok = true;
    for (int i = 0; i < 12; i++) {
        char t[80] = "";
        inspect_result_why(&g_r.pt[i].press, &res[i], t, sizeof(t));
        printf("    P%-2d %-10s A %.1f gf, click %.1f %%  %s %s\n", i + 1, g_r.pt[i].name, (double)res[i].click_a_gf,
               (double)res[i].click_pct, res[i].verdict == INSPECT_V_OK ? "OK" : "NG", t);
        ok = ok && res[i].status == INSPECT_RES_DONE && fabs(res[i].click_a_gf - a_gf[i]) < 5 &&
             (res[i].verdict == INSPECT_V_NG) == (i == 1 || i == 5 || i == 7);
    }
    check(ok && g_seq.st.verdict == INSPECT_V_NG,
          "NG: P2 (280 gf under 300), P6 (395 gf over 380), P8 (click 30 %); 395 and 400 gf are OK on FUNCTION");
    check(!g_ya_moved_unsafe && at_load(), "interlock kept, ends at the load position");
    g_m = keep_m;
    g_r = keep_r;
    memcpy(g_btn, keep_b, sizeof(keep_b));
}

/* The phone button machine (user, 2026-12-27): two servos, X presses (Impact) and Y runs along the phone,
 * no rotary axis. The machine setup as delivered; A is not on the bus and must never get a command. */
static bool in_touch(void)
{
    return g_seq.st.state == INSPECT_ST_TOUCH;
}

static void y_by_hand(double pos)
{
    g_ax[INSPECT_AX_Y].pos = pos;
    g_ax[INSPECT_AX_Y].target = pos;
}

/* The two runs of the guided teaching, on the machine with X and Y (from test_two_axes) */
static void test_touch(void)
{
    printf("Find contact and Back (guided teaching)\n");
    sim_axis_t *x = &g_ax[INSPECT_AX_IMPACT], *y = &g_ax[INSPECT_AX_Y];
    check(!g_seq.st.touch, "no touch before");
    check(start(INSPECT_RUN_BACK, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
              impact_at(g_m.safe_impact),
          "Back: X at Ready");
    const inspect_point_t keep = g_r.pt[5];
    memset(g_r.pt[5].pos, 0, sizeof(g_r.pt[5].pos)); /* not taught yet */
    y_by_hand(g_btn[5].x);
    g_force_offset += 60; /* the zero of the load cell drifted */
    int tares = g_tares;
    check(start(INSPECT_RUN_TOUCH, 5, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
              g_seq.st.touch && g_seq.st.point == 5 && g_seq.st.error == INSPECT_ERR_NONE,
          "a point not taught yet: X finds the key");
    double past = x->pos - g_btn[5].surface;
    printf("    X stopped %.0f um past the surface, %.0f gf\n", past, raw_force() - g_tare);
    check(past > 0 && past < 60 && g_tares == tares + 1, "it stands on it, the force zeroed once before");
    check(g_seq.st.fix && fabs(y->pos - g_btn[5].x) < 1, "the phone is held, Y stayed");

    tares = g_tares;
    check(start(INSPECT_RUN_TOUCH, 5, false) == INSPECT_ERR_NONE && run(60000, in_touch) && in_touch() && !g_seq.st.touch &&
              g_tares == tares + 1 && fabs(x->pos - (g_btn[5].surface + past - 2000)) < 5,
          "asked again on the key: X backs off 2 mm first, then zeroes the force");
    check(run(60000, NULL) && g_seq.st.touch && fabs(x->pos - g_btn[5].surface - past) < 30, "and finds the same place");

    check(start(INSPECT_RUN_BACK, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
              !g_seq.st.touch && g_seq.st.fix && impact_at(g_m.safe_impact) && fabs(y->pos - g_btn[5].x) < 1,
          "Back: X at Ready, Y and the phone stay");

    g_btn[5].present = false;
    check(start(INSPECT_RUN_TOUCH, 5, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
              !g_seq.st.touch && g_seq.st.error == INSPECT_ERR_NONE && impact_at(g_m.safe_impact),
          "nothing there: no touch, no error, X back at Ready");
    g_btn[5].present = true;

    check(start(INSPECT_RUN_TOUCH, 5, false) == INSPECT_ERR_NONE && run(60000, in_touch) && in_touch(), "searching");
    run(200, NULL);
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && !g_seq.st.done && !g_seq.st.touch &&
              impact_at(g_m.safe_impact),
          "Stop: X back at Ready");

    check(start(INSPECT_RUN_TOUCH, 5, false) == INSPECT_ERR_NONE && run(60000, in_touch) && in_touch(), "searching");
    run(200, NULL);
    g_force_ok = false;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_NO_FORCE &&
              impact_at(g_m.safe_impact),
          "the load cell lost while searching: error, X back at Ready");
    reset();
    check(start(INSPECT_RUN_TOUCH, 5, false) == INSPECT_ERR_NO_FORCE, "without a load cell it is refused");
    check(start(INSPECT_RUN_BACK, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done,
          "Back needs none");
    g_force_ok = true;

    check(start(INSPECT_RUN_TOUCH, 5, false) == INSPECT_ERR_NONE && run(60000, in_touch) && in_touch(), "searching");
    run(100, NULL);
    q_push(INSPECT_AX_Y, C_MOVE, y->pos + 50000, 2000);
    check(run(60000, NULL) && g_seq.st.error == INSPECT_ERR_YA_MOVED && impact_at(g_m.safe_impact),
          "Y moved by somebody else meanwhile: error, X back at Ready");
    reset();
    check(start(INSPECT_RUN_TOUCH, -1, false) == INSPECT_ERR_RECIPE && start(INSPECT_RUN_TOUCH, 12, false) == INSPECT_ERR_RECIPE,
          "no such point: refused");
    const double upm = g_sc.impact_units_per_mm;
    g_sc.impact_units_per_mm = 0;
    check(start(INSPECT_RUN_TOUCH, 5, false) == INSPECT_ERR_SCALE, "X without a mm scale: refused");
    g_sc.impact_units_per_mm = upm;
    g_r.pt[5] = keep;
}

static inspect_guard_in_t guard_in(const inspect_in_t *in)
{
    return (inspect_guard_in_t){
        .force_ok = in->force_ok, .force_gf = in->force_gf, .collision_gf = g_m.collision_gf,
        .impact_homed = in->ax[INSPECT_AX_IMPACT].homed, .impact = in->ax[INSPECT_AX_IMPACT].pos,
        .safe_impact = g_m.safe_impact, .impact_dir = g_m.impact_dir, .units_per_mm = UPM,
    };
}

/* Move an axis by hand under the guard until it stands; `again`: the button repeats the command every 100 ms */
static inspect_jog_t jog(int ax, double to, double vel, bool again)
{
    static inspect_guard_t g;
    inspect_jog_t why = INSPECT_JOG_OK;
    inspect_guard_step(&g, NULL, NULL, 0, NULL);
    q_push(ax, C_MOVE, to, vel);
    for (int k = 0; k < 20000; k++) {
        sim_tick();
        sim_tick();
        inspect_in_t in;
        read_in(&in);
        const inspect_guard_in_t gi = guard_in(&in);
        const unsigned stop = inspect_guard_step(&g, &gi, in.ax, g_now, &why);
        for (int i = 0; i < INSPECT_AX_COUNT; i++) {
            if (stop & (1u << i)) {
                q_push(i, C_STOP, 0, 0);
            }
        }
        if (again && k % 50 == 49 && k < 250 && g_ax[ax].job == JOB_IDLE) {
            q_push(ax, C_MOVE, to, vel);
        }
        if (g_ax[ax].job == JOB_IDLE && k > (again ? 260 : 5)) {
            break;
        }
    }
    return why;
}

static void test_guard(void)
{
    printf("Guard of the jog\n");
    sim_axis_t *x = &g_ax[INSPECT_AX_IMPACT], *y = &g_ax[INSPECT_AX_Y];
    float cap = -1;
    inspect_guard_in_t gi = {.force_ok = true, .force_gf = 0, .collision_gf = 100, .impact_homed = true, .impact = 9000,
                             .safe_impact = 2000, .impact_dir = 1, .units_per_mm = UPM};
    check(inspect_guard_ask(&gi, INSPECT_AX_IMPACT, INFINITY, &cap) == INSPECT_JOG_OK && cap == 5.0f &&
              inspect_guard_ask(&gi, INSPECT_AX_IMPACT, -INFINITY, &cap) == INSPECT_JOG_OK && cap == 0.0f &&
              inspect_guard_ask(&gi, INSPECT_AX_Y, -INFINITY, &cap) == INSPECT_JOG_OK && cap == 0.0f,
          "free: every axis moves, X towards the phone at 5 mm/s at most");
    gi.force_gf = 35;
    check(inspect_guard_ask(&gi, INSPECT_AX_IMPACT, INFINITY, NULL) == INSPECT_JOG_TOUCHING &&
              inspect_guard_ask(&gi, INSPECT_AX_IMPACT, 1000, NULL) == INSPECT_JOG_TOUCHING &&
              inspect_guard_ask(&gi, INSPECT_AX_IMPACT, 100, &cap) == INSPECT_JOG_OK && cap == 1.0f &&
              inspect_guard_ask(&gi, INSPECT_AX_IMPACT, -INFINITY, NULL) == INSPECT_JOG_OK,
          "touching: X further in only in steps of 0.1 mm, slowly; back as it likes");
    check(inspect_guard_ask(&gi, INSPECT_AX_Y, 10, NULL) == INSPECT_JOG_Y_LOCKED, "touching: Y is locked");
    gi.force_gf = 640;
    check(inspect_guard_ask(&gi, INSPECT_AX_IMPACT, 10, NULL) == INSPECT_JOG_LIMIT &&
              inspect_guard_ask(&gi, INSPECT_AX_IMPACT, -10, NULL) == INSPECT_JOG_OK,
          "600 gf: X no further in, but back");
    gi.force_gf = 35;
    gi.impact = 2100;
    check(inspect_guard_ask(&gi, INSPECT_AX_Y, INFINITY, NULL) == INSPECT_JOG_OK &&
              inspect_guard_ask(&gi, INSPECT_AX_IMPACT, INFINITY, NULL) == INSPECT_JOG_OK,
          "X at Ready with a drifted zero: nothing is locked");
    gi.impact_homed = false;
    check(inspect_guard_ask(&gi, INSPECT_AX_Y, INFINITY, NULL) == INSPECT_JOG_Y_LOCKED, "not homed: the force counts everywhere");
    gi.force_ok = false;
    check(inspect_guard_ask(&gi, INSPECT_AX_IMPACT, INFINITY, &cap) == INSPECT_JOG_OK && cap == 1.0f &&
              inspect_guard_ask(&gi, INSPECT_AX_Y, INFINITY, NULL) == INSPECT_JOG_OK,
          "no force reading: X in slowly");
    gi = (inspect_guard_in_t){.force_ok = true, .force_gf = 35, .impact_homed = true, .impact = -9000,
                              .safe_impact = -2000, .impact_dir = -1, .units_per_mm = UPM};
    check(inspect_guard_ask(&gi, INSPECT_AX_IMPACT, -INFINITY, NULL) == INSPECT_JOG_TOUCHING &&
              inspect_guard_ask(&gi, INSPECT_AX_IMPACT, INFINITY, NULL) == INSPECT_JOG_OK,
          "the same with the phone on the minus side of X");

    /* the axis layer resumes a jog that is still slowing down: the same motion goes on after the stop */
    static inspect_guard_t g;
    inspect_axis_in_t a[INSPECT_AX_COUNT] = {0};
    inspect_axis_in_t *ax = &a[INSPECT_AX_IMPACT];
    *ax = (inspect_axis_in_t){.present = true, .homed = true, .busy = true, .pos = 9000};
    gi = (inspect_guard_in_t){.force_ok = true, .force_gf = 0, .collision_gf = 100, .impact_homed = true, .impact = 9000,
                              .safe_impact = 2000, .impact_dir = 1};
    inspect_jog_t w = INSPECT_JOG_OK;
    bool ok = inspect_guard_step(&g, &gi, a, 0, &w) == 0;
    ax->pos = 9100;
    gi.force_gf = 25;
    ok = ok && inspect_guard_step(&g, &gi, a, 2, &w) == 1u << INSPECT_AX_IMPACT && w == INSPECT_JOG_TOUCHING;
    w = INSPECT_JOG_OK;
    ok = ok && inspect_guard_step(&g, &gi, a, 4, &w) == 0;
    ax->pos = 9130;
    ok = ok && inspect_guard_step(&g, &gi, a, 60, &w) == 1u << INSPECT_AX_IMPACT && w == INSPECT_JOG_OK;
    ax->pos = 9080;
    ok = ok && inspect_guard_step(&g, &gi, a, 80, &w) == 0;
    check(ok, "going on inwards after the stop: stopped again; turned back: let go");

    /* on the simulated machine: X in front of P6 */
    g_noise_gf = 0;
    check(start(INSPECT_RUN_BACK, -1, false) == INSPECT_ERR_NONE && run(60000, NULL), "X at Ready");
    y_by_hand(g_btn[5].x);
    p_tare(NULL);
    inspect_jog_t why = jog(INSPECT_AX_IMPACT, 40000, 5000, false);
    double gf = raw_force() - g_tare;
    printf("    X held in at 5 mm/s: stopped at %.0f gf, %.0f um past the surface\n", gf, x->pos - g_btn[5].surface);
    check(why == INSPECT_JOG_TOUCHING && gf >= 20 && gf < 120, "X held in stops by itself on the key");
    check(jog(INSPECT_AX_IMPACT, x->pos - 3000, 5000, false) == INSPECT_JOG_OK && raw_force() - g_tare < 1,
          "X back is not stopped");
    why = jog(INSPECT_AX_IMPACT, 40000, 5000, true);
    gf = raw_force() - g_tare;
    printf("    the button still held: %.0f gf\n", gf);
    check(why == INSPECT_JOG_TOUCHING && gf < 120, "a button that goes on asking does not press on");
    why = jog(INSPECT_AX_IMPACT, x->pos + 50, 1000, false);
    check(why == INSPECT_JOG_OK && raw_force() - g_tare > gf + 20, "a small step while touching goes on");
    why = jog(INSPECT_AX_IMPACT, 40000, 1000, false);
    gf = raw_force() - g_tare;
    check(why == INSPECT_JOG_LIMIT && gf >= 600 && gf < 640, "whatever sent it: X stops at 600 gf");
    check(jog(INSPECT_AX_IMPACT, 9000, 5000, false) == INSPECT_JOG_OK, "back off");
    g_btn[5].surface = 8000; /* something in the way of the probe: Y runs into it */
    y_by_hand(g_btn[5].x - 3000);
    why = jog(INSPECT_AX_Y, g_btn[5].x + 3000, 20000, false);
    check(why == INSPECT_JOG_Y_HIT && fabs(y->pos - g_btn[5].x) < 60, "Y stops when the force jumps");
    g_btn[5].surface = 11000 + 20 * 5;
    y_by_hand(g_btn[5].x);
    check(start(INSPECT_RUN_BACK, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done, "X at Ready");
}

static void test_two_axes(void)
{
    printf("Two axes: X presses, Y along the phone, no A\n");
    static inspect_recipe_t keep_r;
    static sim_button_t keep_b[N_BUTTONS];
    static sim_axis_t keep_ax[INSPECT_AX_COUNT];
    const inspect_machine_t keep_m = g_m;
    keep_r = g_r;
    memcpy(keep_b, g_btn, sizeof(keep_b));
    memcpy(keep_ax, g_ax, sizeof(keep_ax));

    inspect_machine_defaults(&g_m);
    check(strcmp(g_m.axis[INSPECT_AX_IMPACT], "AX1") == 0 && strcmp(g_m.axis[INSPECT_AX_Y], "AX2") == 0 &&
              !inspect_axis_fitted(&g_m, INSPECT_AX_A) && inspect_axis_fitted(&g_m, INSPECT_AX_Y) &&
              inspect_axis_fitted(&g_m, INSPECT_AX_IMPACT),
          "as delivered: X = AX1, Y = AX2, no A");
    g_m.safe_impact = 2000;
    g_m.load_pos[0] = 5000;
    g_m.load_pos[1] = 777; /* left over from a machine with A: must not matter */
    g_m.settle_ms = 20;
    g_m.tare_ms = 20;

    inspect_recipe_phone(&g_r, "Phone Frame");
    memset(g_btn, 0, sizeof(g_btn));
    for (int i = 0; i < 12; i++) {
        g_btn[i] = (sim_button_t){.present = true, .x = 20000 + 9000 * i, .surface = 11000 + 20 * i,
                                  .k_gf_mm = 355 / 0.25, .click_mm = 0.25, .click_frac = .42};
        g_r.pt[i].pos[INSPECT_AX_Y] = g_btn[i].x;
        g_r.pt[i].pos[INSPECT_AX_A] = i == 3 ? 3000 : 0; /* P4: left over from a machine with A */
        g_r.pt[i].pos[INSPECT_AX_IMPACT] = (int32_t)g_btn[i].surface;
    }
    inspect_machine_t m = g_m;
    m.axis[INSPECT_AX_Y][0] = '\0';
    check(inspect_recipe_check(&g_r, &m, -1, NULL) != NULL, "Y without an axis name is refused: only A may be missing");
    m = g_m;
    memcpy(m.axis[INSPECT_AX_Y], m.axis[INSPECT_AX_IMPACT], sizeof(m.axis[0]));
    check(inspect_recipe_check(&g_r, &m, -1, NULL) != NULL, "X and Y on the same drive are refused");
    check(inspect_recipe_check(&g_r, &g_m, -1, NULL) == NULL, "12 points taught with Y and X alone");

    /* power-up: the servos off, not homed */
    memset(g_ax, 0, sizeof(g_ax));
    g_ax[INSPECT_AX_Y] = (sim_axis_t){.present = true, .pos = 40000, .target = 40000};
    g_ax[INSPECT_AX_IMPACT] = (sim_axis_t){.present = true, .pos = 6000, .target = 6000};
    memset(g_cmds, 0, sizeof(g_cmds));
    g_home_order_bad = 0;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_AXIS_OFF, "no cycle before homing");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done,
          "homing ends without A");
    check(g_home_order_bad == 0 && g_ax[INSPECT_AX_Y].homed && g_ax[INSPECT_AX_IMPACT].homed &&
              impact_at(g_m.safe_impact) && fabs(g_ax[INSPECT_AX_Y].pos - g_m.load_pos[0]) < 1,
          "X homed first, then Y; both at Ready");

    g_noise_gf = 1.0;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(200000, NULL) && g_seq.st.done,
          "the cycle of 12 points runs to its end");
    bool ok = g_seq.st.verdict == INSPECT_V_OK;
    for (int i = 0; i < 12; i++) {
        ok = ok && g_seq.st.res[i].status == INSPECT_RES_DONE && g_seq.st.res[i].verdict == INSPECT_V_OK;
    }
    check(ok && !g_ya_moved_unsafe, "12 points OK; Y moved only while X stood back");
    printf("    tact %.1f s\n", g_seq.st.tact_ms / 1000.0);
    check(impact_at(g_m.safe_impact) && fabs(g_ax[INSPECT_AX_Y].pos - g_m.load_pos[0]) < 1, "ends at Ready");

    check(start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_NONE && run(200000, NULL) && g_seq.st.done, "dry run");
    check(start(INSPECT_RUN_GOTO, 4, true) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
              fabs(g_ax[INSPECT_AX_Y].pos - g_btn[4].x) < 1 && impact_at(standby_of(4)),
          "go-to P5: Y on the point, X at the standby");

    /* the clear positions and the short way between two points of one key */
    g_m.use_clear = 1;
    g_m.clear_impact = 9000;
    g_m.use_near = 1;
    g_m.near_impact = 9400;
    inspect_near_set(&g_r, 0, true);
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(200000, NULL) && g_seq.st.done &&
              g_seq.st.verdict == INSPECT_V_OK && !g_ya_moved_unsafe && g_ya_impact_max > 9300,
          "with Clear far and Clear near too");
    g_m.use_clear = 0;
    g_m.use_near = 0;

    sim_axis_t *y = &g_ax[INSPECT_AX_Y];
    y->miss = -6;
    y->miss_moves = 1;
    const int moves = y->moves;
    check(start(INSPECT_RUN_CYCLE, 3, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              y->moves == moves + 2 && fabs(y->pos - g_btn[3].x) <= 1,
          "Y 6 units short of P4: sent to it once more");
    check(run(60000, NULL) && g_seq.st.done, "that cycle ends");

    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && !g_seq.st.done && g_seq.st.error == INSPECT_ERR_NONE &&
              impact_at(g_m.safe_impact),
          "Stop during the press: X back at Ready, no error");

    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_move_ya) && in_move_ya(), "Y moving");
    run(6, in_press);
    y->fault = true;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_AXIS_FAULT &&
              g_seq.st.err_axis == INSPECT_AX_Y && strcmp(inspect_axis_role_text(g_seq.st.err_axis), "Y") == 0,
          "drive fault of Y: stops and names Y");
    reset();
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done,
          "homing brings the machine back");
    inspect_in_t in;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    read_in(&in);
    inspect_seq_emergency(&g_seq, &in);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_EMERGENCY,
          "emergency stop during the press: ERROR 'Emergency stop'");
    reset();
    check(g_cmds[INSPECT_AX_A] == 0 && g_cmds[INSPECT_AX_Y] > 0 && g_cmds[INSPECT_AX_IMPACT] > 0,
          "A, which is not there, never got a command");

    test_touch();
    test_guard();

    g_noise_gf = 0;
    g_m.axis[INSPECT_AX_A][0] = 'A';
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_AXIS_MISSING, "A named in the setup but absent: refused");

    g_m = keep_m;
    g_r = keep_r;
    memcpy(g_btn, keep_b, sizeof(keep_b));
    memcpy(g_ax, keep_ax, sizeof(keep_ax));
}

int main(void)
{
#ifdef SEQ_LOG
    inspect_log_init();
#endif
    setup();
    test_recipe_edit();
    test_home();
    test_cycle_two();
    test_four_points();
    test_contact_offset();
    test_trace_click();
    test_press_more();
    test_click_linear();
    test_ya_exact();
    test_slow_step();
    test_no_part();
    test_collision();
    test_overload();
    test_overload_cycle();
    test_hit_cycle();
    test_operator_stop();
    test_drive_fault();
    test_bus_and_force_loss();
    test_dry_and_goto();
    test_test_point();
    test_hold_and_emergency();
    test_init();
    test_fixture();
    test_clear();
    test_clear_near();
    test_phone();
    test_two_axes();
    test_not_homed();
    printf("\n%d checks, %d failed\n", g_checks, g_fail);
#ifdef SEQ_LOG
    if (getenv("SEQ_LOG_PRINT")) {
        inspect_log_print(0);
    }
#endif
    return g_fail ? 1 : 0;
}
