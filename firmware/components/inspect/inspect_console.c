/*
 * Console command `insp`: run the inspection sequence and edit its points without the HMI
 * (console task, core 0). Points are numbered from 1, as on the HMI.
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "esp_attr.h"
#include "esp_console.h"
#include "inspect.h"
#include "inspect_log.h"

/* Console task only; too big for its stack. */
static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static inspect_machine_t s_m;

static const char *const ROLE_KEY[INSPECT_AX_COUNT] = {"x", "a", "i"};

/* What `teach` and `pos` set: X, A, Start (Impact), End (Impact). */
enum { WHAT_X, WHAT_A, WHAT_START, WHAT_END, WHAT_ALL };

static void usage(void)
{
    printf("insp                              status: state, axes, force, results of the last cycle\n"
           "insp home                         servo on, home Impact, then X and A, go to Ready\n"
           "insp start [n]                    measure every enabled point, or point n only\n"
           "insp dry [n]                      visit the points up to standby, without touching\n"
           "insp goto <n|load> [standby]      Impact to safe, X/A to point n (then Impact to standby,\n"
           "                                  the approach before Start, if 'standby')\n"
           "insp stop | reset\n"
           "insp hold <on|off>                fix (and clamp, if used) by hand: holds / releases the watch\n"
           "insp log [n|all|clear]            what the last run (n runs, all kept) did, step by step; kept\n"
           "                                  until the next start-up\n"
           "insp list                         the points of the active recipe\n"
           "insp add [name]                   new point at the end, at the current axis positions\n"
           "insp ins <n> [name]               new point before point n\n"
           "insp del <n> | mv <n> <to> | name <n> <text> | on <n> | off <n>\n"
           "insp teach <n> [x|a|start|end]    current position(s) into point n; default: X, A and Start\n"
           "                                  (probe just on the button); 'end': the press distance, from Start\n"
           "                                  to where Impact is now\n"
           "insp pos <n> <x|a|start> <v>      a position of point n in the axis' unit (mm, deg or rev)\n"
           "insp set <n|all> <key> <value>    press settings: stroke (mm from Start), vpress (mm/s), contact,\n"
           "                                  limit (gf), dwell (ms), repeat, zones (1, 3 .. %d: half + 1 in, the\n"
           "                                  rest back at the same positions), stop (gf: the press ends there;\n"
           "                                  0 = off), fromcontact (1: stroke and zones from the contact; 0: Start)\n"
           "insp check <n|all> <zone|all> <min> <max>   force range (gf) of a zone: the force there; min 0 =\n"
           "                                  no lower limit; 0 0 = measure only\n"
           "insp machine                      machine setup\n"
           "insp machine axis <x|a|i> <name>  axis of a role (AX1 ...)\n"
           "insp machine ready                teach Ready (HMI Teaching): Impact safe and X-A load position at once\n"
           "insp machine safe | load          teach only Impact safe / only the X-A load position\n"
           "insp machine dir <+|->            sign of the Impact position towards the button\n"
           "insp machine <rapid_x|rapid_a|rapid_i (%%)|settle|tare (ms)|collision (gf)|approach (mm)|clamp|fix (ms)> <value>\n"
           "insp machine clamp <on|off>       the clamp solenoid holds the watch too / only fix does (default)\n"
           "insp recipe [1..%d]               show or select the recipe slot\n"
           "insp recipe name <text>\n",
           INSPECT_ZONES_N_MAX, INSPECT_RECIPE_SLOTS);
}

static bool parse_num(const char *s, double *out)
{
    char *end;
    const double v = strtod(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) {
        return false;
    }
    *out = v;
    return true;
}

/* Point number from 1 -> index, or -1. */
static int parse_point(const char *s)
{
    char *end;
    const long n = strtol(s, &end, 10);
    return (end != s && *end == '\0' && n >= 1 && n <= s_r.n_points) ? (int)n - 1 : -1;
}

static int parse_role(const char *s)
{
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (strcasecmp(s, ROLE_KEY[i]) == 0) {
            return i;
        }
    }
    return -1;
}

static int parse_what(const char *s)
{
    static const char *const key[] = {"x", "a", "start", "end"};
    for (int i = 0; i < 4; i++) {
        if (strcasecmp(s, key[i]) == 0) {
            return i;
        }
    }
    return strcasecmp(s, "i") == 0 ? WHAT_START : -1;
}

static int bad_point(const char *arg)
{
    printf("No point '%s' (the recipe has %u). Type 'insp list'.\n", arg, s_r.n_points);
    return 1;
}

static int saved(esp_err_t err)
{
    if (err != ESP_OK) {
        printf("Not saved: %s\n", esp_err_to_name(err));
        return 1;
    }
    return 0;
}

static void print_pos(int role, int32_t units)
{
    double upp;
    const char *unit;
    inspect_axis_scale(role, &upp, &unit);
    printf("%s %.3f %s", inspect_axis_role_text(role), (double)units / upp, unit);
}

static void print_point(int i)
{
    const inspect_point_t *p = &s_r.pt[i];
    const inspect_press_t *q = &p->press;
    printf("%2d %-15s %s | ", i + 1, p->name, p->enabled ? "on " : "off");
    print_pos(INSPECT_AX_X, p->pos[INSPECT_AX_X]);
    printf(", ");
    print_pos(INSPECT_AX_A, p->pos[INSPECT_AX_A]);
    double upp;
    const char *unit;
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
    printf(" | Impact start %.3f %s, press %.3f mm from %s\n", (double)p->pos[INSPECT_AX_IMPACT] / upp, unit,
           (double)q->stroke_mm, q->from_contact ? "the contact" : "Start");
    printf("     press %.2f mm/s | contact %.1f, limit %.0f gf | ", (double)q->press_mm_s, (double)q->contact_gf,
           (double)q->limit_gf);
    if (q->stop_gf > 0.0f) {
        printf("stop at %.0f gf | ", (double)q->stop_gf);
    }
    printf("dwell %u ms, x%u\n", q->dwell_ms, q->repeat);
    printf("     %u zone(s), every %.3f mm, %d in and %d back:", q->n_zones, (double)inspect_zone_step_mm(q),
           inspect_zones_in(q), q->n_zones - inspect_zones_in(q));
    for (int k = 0; k < q->n_zones; k++) {
        const inspect_zone_t *z = &q->zone[k];
        bool back;
        const float mm = inspect_zone_mm(q, k, &back);
        if (k % 5 == 0) {
            printf("\n      ");
        }
        if (inspect_zone_set(z)) {
            printf("  %d (%.3f %s): %.1f..%.1f", k + 1, (double)mm, back ? "back" : "in", (double)z->min_gf,
                   (double)z->max_gf);
        } else {
            printf("  %d (%.3f %s): -", k + 1, (double)mm, back ? "back" : "in");
        }
    }
    printf(" gf\n");
}

static int cmd_list(void)
{
    inspect_view(&s_v);
    printf("Recipe %u \"%s\": %u of %d point(s)\n", (unsigned)s_v.slot + 1, s_r.name, s_r.n_points,
           INSPECT_MAX_POINTS);
    for (int i = 0; i < s_r.n_points; i++) {
        print_point(i);
    }
    return 0;
}

static int cmd_status(void)
{
    inspect_view(&s_v);
    const inspect_status_t *st = &s_v.seq;
    printf("%s | %s", inspect_run_text(st->run), inspect_state_text(st->state));
    if (st->point >= 0 && st->point < s_r.n_points) {
        printf(" | point %d %s, press %u", st->point + 1, s_r.pt[st->point].name, st->press);
    }
    printf(" | %" PRIu32 " ms | %" PRIu32 " cycle(s), %" PRIu32 " OK, %" PRIu32 " NG", st->run_ms, st->cycles, st->n_ok,
           st->n_ng);
    if (st->tact_ms) {
        printf(" | tact %.1f s", st->tact_ms / 1000.0);
    }
    printf("\n");
    if (st->verdict != INSPECT_V_NONE) {
        printf("RESULT: %s\n", inspect_verdict_text(st->verdict));
    }
    if (st->error != INSPECT_ERR_NONE) {
        printf("ERROR: %s", inspect_err_text(st->error));
        if (st->err_axis >= 0) {
            printf(" (%s, %s)", inspect_axis_role_text(st->err_axis), s_v.ax[st->err_axis].name);
        }
        printf(". 'insp reset' to continue.\n");
    }
    printf("EtherCAT %s | clamp %s, fix %s%s%s\n", s_v.bus_ok ? "OK" : "NOT RUNNING", st->clamp ? "on" : "off",
           st->fix ? "on" : "off", s_v.no_watch ? " | NO WATCH" : "", s_v.emergency ? " | EMERGENCY STOP PRESSED" : "");
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        const inspect_axis_view_t *a = &s_v.ax[role];
        printf("  %-6s %-6s ", inspect_axis_role_text(role), a->name);
        if (!a->present) {
            printf("not on the bus\n");
            continue;
        }
        print_pos(role, a->pos);
        printf(" (%ld) | %s%s%s\n", (long)a->pos, a->fault ? "FAULT" : a->enabled ? "on" : "off",
               a->homed ? ", homed" : ", NOT homed", a->busy ? ", moving" : "");
    }
    if (s_v.force_ok) {
        printf("  Force  %.1f gf\n", (double)s_v.force_gf);
    } else {
        printf("  Force  no load cell: only home, dry and goto work\n");
    }
    static const char *const res_text[] = {"-", "done", "FAILED"};
    for (int i = 0; i < s_r.n_points; i++) {
        const inspect_result_t *r = &st->res[i];
        if (r->status == INSPECT_RES_NONE) {
            continue;
        }
        printf("  %2d %-15s %-6s contact %+.3f mm from Start, travel to %s %.3f mm, peak %.1f gf, %u press(es)\n",
               i + 1, s_r.pt[i].name, res_text[r->status < 3 ? r->status : 0], (double)r->contact_mm,
               r->stop_hit ? "the stop force" : "End", (double)r->travel_mm, (double)r->peak_gf, r->presses);
        if (r->verdict == INSPECT_V_NONE) {
            continue;
        }
        printf("     %s%s, force at each zone (%d in, then back):\n    ", inspect_verdict_text(r->verdict),
               r->no_contact ? " (button not touched)" : "", (r->n_zones + 1) / 2);
        for (int k = 0; k < r->n_zones; k++) {
            if (r->zone_have & (1u << k)) {
                printf("  %d: %.1f%s", k + 1, (double)r->zone_gf[k], r->zone_bad & (1u << k) ? " NG" : "");
            } else {
                printf("  %d: -%s", k + 1, r->zone_bad & (1u << k) ? " NG" : "");
            }
        }
        printf(" gf\n");
    }
    return 0;
}

static int cmd_run(uint8_t run, int point, bool standby)
{
    const inspect_request_t rq = {.run = run, .point = (int8_t)point, .standby = standby};
    const char *why = "";
    const inspect_err_t err = inspect_run(&rq, &why);
    if (err != INSPECT_ERR_NONE) {
        printf("Not started: %s%s%s\n", inspect_err_text(err), *why ? ". " : "", why);
        return 1;
    }
    printf("%s started. 'insp' shows the progress, 'insp stop' stops.\n", inspect_run_text(run));
    return 0;
}

static int cmd_add(int at, const char *name)
{
    inspect_view(&s_v);
    int32_t pos[INSPECT_AX_COUNT];
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (!s_v.ax[role].present) {
            printf("Axis %s (%s) is not on the bus: the point gets position 0 there.\n", inspect_axis_role_text(role),
                   s_v.ax[role].name);
        }
        pos[role] = s_v.ax[role].present ? s_v.ax[role].pos : 0;
    }
    const int i = inspect_recipe_add(&s_r, at, name, pos);
    if (i < 0) {
        printf("The recipe is full (%d points).\n", INSPECT_MAX_POINTS);
        return 1;
    }
    if (saved(inspect_recipe_put(&s_r))) {
        return 1;
    }
    print_point(i);
    return 0;
}

static int cmd_teach(int i, const char *which)
{
    const int what = which ? parse_what(which) : WHAT_ALL;
    if (what < 0) {
        usage();
        return 1;
    }
    inspect_view(&s_v);
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        const bool used = what == WHAT_ALL || what == role || (role == INSPECT_AX_IMPACT && what == WHAT_END);
        if (used && (!s_v.ax[role].present || !s_v.ax[role].homed)) {
            printf("Axis %s (%s) is not homed: nothing taught.\n", inspect_axis_role_text(role), s_v.ax[role].name);
            return 1;
        }
    }
    if (what == WHAT_END) {
        double upp;
        const char *unit;
        inspect_machine_get(&s_m);
        inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
        const double mm = ((double)s_v.ax[INSPECT_AX_IMPACT].pos - s_r.pt[i].pos[INSPECT_AX_IMPACT]) / upp * s_m.impact_dir;
        if (strcmp(unit, "mm") != 0 || !(mm > 0.0) || mm > (double)INSPECT_STROKE_MM_MAX) {
            printf("Impact must have Unit mm (Settings > Servo) and stand 0..%.0f mm past Start: nothing taught.\n",
                   (double)INSPECT_STROKE_MM_MAX);
            return 1;
        }
        s_r.pt[i].press.stroke_mm = (float)mm;
    } else {
        for (int role = 0; role < INSPECT_AX_COUNT; role++) {
            if (what == WHAT_ALL || what == role) {
                s_r.pt[i].pos[role] = s_v.ax[role].pos;
            }
        }
    }
    if (saved(inspect_recipe_put(&s_r))) {
        return 1;
    }
    print_point(i);
    return 0;
}

static bool set_press(inspect_press_t *q, const char *key, double v)
{
    if (strcmp(key, "vpress") == 0) {
        q->press_mm_s = (float)v;
    } else if (strcmp(key, "contact") == 0) {
        q->contact_gf = (float)v;
    } else if (strcmp(key, "limit") == 0) {
        q->limit_gf = (float)v;
    } else if (strcmp(key, "dwell") == 0) {
        q->dwell_ms = v < 0 ? 0 : v > INSPECT_DWELL_MS_MAX ? INSPECT_DWELL_MS_MAX : (uint16_t)v;
    } else if (strcmp(key, "stroke") == 0) {
        q->stroke_mm = (float)v;
    } else if (strcmp(key, "zones") == 0) {
        inspect_press_set_zones(q, v < 1 ? 1 : v > INSPECT_ZONES_N_MAX ? INSPECT_ZONES_N_MAX : (int)v);
    } else if (strcmp(key, "repeat") == 0) {
        q->repeat = v < 1 ? 1 : v > INSPECT_REPEAT_MAX ? INSPECT_REPEAT_MAX : (uint8_t)v;
    } else if (strcmp(key, "stop") == 0) {
        q->stop_gf = v > 0 ? (float)v : 0.0f;
    } else if (strcmp(key, "fromcontact") == 0) {
        q->from_contact = v != 0;
    } else {
        return false;
    }
    return true;
}

static int cmd_set(const char *who, const char *key, const char *value)
{
    double v;
    const bool all = strcmp(who, "all") == 0;
    const int i = all ? 0 : parse_point(who);
    if (i < 0) {
        return bad_point(who);
    }
    if (!parse_num(value, &v)) {
        usage();
        return 1;
    }
    for (int k = all ? 0 : i; k <= (all ? s_r.n_points - 1 : i); k++) {
        if (!set_press(&s_r.pt[k].press, key, v)) {
            printf("No setting '%s'.\n", key);
            return 1;
        }
    }
    if (saved(inspect_recipe_put(&s_r))) {
        return 1;
    }
    inspect_recipe_get(&s_r); /* values as clamped */
    for (int k = all ? 0 : i; k <= (all ? s_r.n_points - 1 : i); k++) {
        print_point(k);
    }
    return 0;
}

static int cmd_check(char **argv)
{
    double k = 0, lo, hi;
    const bool all = strcmp(argv[2], "all") == 0;
    const int i = all ? 0 : parse_point(argv[2]);
    if (i < 0) {
        return bad_point(argv[2]);
    }
    const bool every = strcmp(argv[3], "all") == 0;
    if ((!every && (!parse_num(argv[3], &k) || k < 1 || k > INSPECT_ZONES_N_MAX || k != floor(k))) ||
        !parse_num(argv[4], &lo) || !parse_num(argv[5], &hi) || lo < 0 || hi < 0) {
        usage();
        return 1;
    }
    for (int p = all ? 0 : i; p <= (all ? s_r.n_points - 1 : i); p++) {
        inspect_press_t *q = &s_r.pt[p].press;
        if (!every && (int)k > q->n_zones) {
            printf("Point %d has %u zone(s): nothing set.\n", p + 1, q->n_zones);
            return 1;
        }
        for (int z = every ? 0 : (int)k - 1; z < (every ? q->n_zones : (int)k); z++) {
            q->zone[z] = (inspect_zone_t){.min_gf = (float)lo, .max_gf = (float)hi};
        }
    }
    if (saved(inspect_recipe_put(&s_r))) {
        return 1;
    }
    inspect_recipe_get(&s_r);
    inspect_machine_get(&s_m);
    for (int p = all ? 0 : i; p <= (all ? s_r.n_points - 1 : i); p++) {
        print_point(p);
        const char *why = inspect_recipe_check(&s_r, &s_m, p, NULL);
        if (why) {
            printf("     A cycle would refuse this point: %s\n", why);
        }
    }
    return 0;
}

static void print_machine(void)
{
    printf("Axes: X = %s, A = %s, Impact = %s\n", s_m.axis[INSPECT_AX_X], s_m.axis[INSPECT_AX_A],
           s_m.axis[INSPECT_AX_IMPACT]);
    printf("Ready: ");
    print_pos(INSPECT_AX_X, s_m.load_pos[0]);
    printf(", ");
    print_pos(INSPECT_AX_A, s_m.load_pos[1]);
    printf(" (load), ");
    print_pos(INSPECT_AX_IMPACT, s_m.safe_impact);
    printf(" (safe) | towards the button: %s", s_m.impact_dir > 0 ? "+" : "-");
    printf("\nSpeed between points: X %u %%, A %u %%, Impact %u %% of Max speed (Settings > Servo)\n",
           s_m.rapid_pct[INSPECT_AX_X], s_m.rapid_pct[INSPECT_AX_A], s_m.rapid_pct[INSPECT_AX_IMPACT]);
    printf("Settle %u ms, tare %u ms, collision %.0f gf, standby %.3f mm before Start\n", s_m.settle_ms, s_m.tare_ms,
           (double)s_m.collision_gf, (double)s_m.approach_mm);
    if (s_m.use_clamp) {
        printf("Fixture: clamp %u ms, then fix %u ms\n", s_m.clamp_ms, s_m.fix_ms);
    } else {
        printf("Fixture: fix only, %u ms (clamp not used)\n", s_m.fix_ms);
    }
}

static int cmd_machine(int argc, char **argv)
{
    inspect_machine_get(&s_m);
    if (argc == 2) {
        print_machine();
        return 0;
    }
    const char *op = argv[2];
    double v = 0;
    inspect_view(&s_v);
    if (s_v.seq.busy) {
        printf("Not while a run is in progress.\n");
        return 1;
    }
    if (strcmp(op, "axis") == 0 && argc == 5 && parse_role(argv[3]) >= 0 && strlen(argv[4]) < INSPECT_AXIS_NAME_LEN) {
        const int role = parse_role(argv[3]);
        memset(s_m.axis[role], 0, sizeof(s_m.axis[role]));
        for (size_t k = 0; argv[4][k]; k++) {
            s_m.axis[role][k] = (char)((argv[4][k] >= 'a' && argv[4][k] <= 'z') ? argv[4][k] - 32 : argv[4][k]);
        }
    } else if (strcmp(op, "ready") == 0 && argc == 3) {
        for (int role = 0; role < INSPECT_AX_COUNT; role++) {
            if (!s_v.ax[role].present || !s_v.ax[role].homed) {
                printf("Axis %s is not homed: nothing taught.\n", inspect_axis_role_text(role));
                return 1;
            }
        }
        s_m.safe_impact = s_v.ax[INSPECT_AX_IMPACT].pos;
        s_m.load_pos[0] = s_v.ax[INSPECT_AX_X].pos;
        s_m.load_pos[1] = s_v.ax[INSPECT_AX_A].pos;
    } else if (strcmp(op, "safe") == 0 && argc == 3) {
        if (!s_v.ax[INSPECT_AX_IMPACT].present || !s_v.ax[INSPECT_AX_IMPACT].homed) {
            printf("Impact is not homed: nothing taught.\n");
            return 1;
        }
        s_m.safe_impact = s_v.ax[INSPECT_AX_IMPACT].pos;
    } else if (strcmp(op, "load") == 0 && argc == 3) {
        for (int role = INSPECT_AX_X; role <= INSPECT_AX_A; role++) {
            if (!s_v.ax[role].present || !s_v.ax[role].homed) {
                printf("Axis %s is not homed: nothing taught.\n", inspect_axis_role_text(role));
                return 1;
            }
            s_m.load_pos[role] = s_v.ax[role].pos;
        }
    } else if (strcmp(op, "clamp") == 0 && argc == 4 && (strcmp(argv[3], "on") == 0 || strcmp(argv[3], "off") == 0)) {
        if (s_v.seq.clamp || s_v.seq.fix) {
            printf("Release the watch first ('insp hold off').\n");
            return 1;
        }
        s_m.use_clamp = strcmp(argv[3], "on") == 0;
    } else if (strcmp(op, "dir") == 0 && argc == 4 && (strcmp(argv[3], "+") == 0 || strcmp(argv[3], "-") == 0)) {
        s_m.impact_dir = argv[3][0] == '+' ? 1 : -1;
    } else if (argc == 4 && parse_num(argv[3], &v) && v >= 0) {
        if (strncmp(op, "rapid_", 6) == 0 && parse_role(op + 6) >= 0) {
            s_m.rapid_pct[parse_role(op + 6)] = v > 100 ? 100 : (uint8_t)v;
        } else if (strcmp(op, "settle") == 0) {
            s_m.settle_ms = v > INSPECT_SETTLE_MS_MAX ? INSPECT_SETTLE_MS_MAX : (uint16_t)v;
        } else if (strcmp(op, "tare") == 0) {
            s_m.tare_ms = v > INSPECT_SETTLE_MS_MAX ? INSPECT_SETTLE_MS_MAX : (uint16_t)v;
        } else if (strcmp(op, "collision") == 0) {
            s_m.collision_gf = (float)v;
        } else if (strcmp(op, "approach") == 0) {
            s_m.approach_mm = (float)v;
        } else if (strcmp(op, "clamp") == 0) {
            s_m.clamp_ms = v > INSPECT_SETTLE_MS_MAX ? INSPECT_SETTLE_MS_MAX : (uint16_t)v;
        } else if (strcmp(op, "fix") == 0) {
            s_m.fix_ms = v > INSPECT_SETTLE_MS_MAX ? INSPECT_SETTLE_MS_MAX : (uint16_t)v;
        } else {
            usage();
            return 1;
        }
    } else {
        usage();
        return 1;
    }
    if (saved(inspect_machine_put(&s_m))) {
        return 1;
    }
    inspect_machine_get(&s_m);
    print_machine();
    return 0;
}

static int cmd_recipe(int argc, char **argv)
{
    if (argc >= 4 && strcmp(argv[2], "name") == 0) {
        memset(s_r.name, 0, sizeof(s_r.name));
        strncpy(s_r.name, argv[3], sizeof(s_r.name) - 1);
        if (saved(inspect_recipe_put(&s_r))) {
            return 1;
        }
    } else if (argc == 3) {
        char *end;
        const long n = strtol(argv[2], &end, 10);
        if (end == argv[2] || *end != '\0' || n < 1 || n > INSPECT_RECIPE_SLOTS) {
            usage();
            return 1;
        }
        const esp_err_t err = inspect_recipe_select((uint8_t)(n - 1));
        if (err == ESP_ERR_INVALID_STATE) {
            printf("Not while a run is in progress.\n");
            return 1;
        }
        if (saved(err)) {
            return 1;
        }
        inspect_recipe_get(&s_r);
    } else if (argc != 2) {
        usage();
        return 1;
    }
    return cmd_list();
}

static int cmd_insp(int argc, char **argv)
{
    inspect_recipe_get(&s_r);
    if (argc == 1) {
        return cmd_status();
    }
    const char *op = argv[1];
    int i;

    if (strcmp(op, "home") == 0 && argc == 2) {
        return cmd_run(INSPECT_RUN_HOME, -1, false);
    }
    if ((strcmp(op, "start") == 0 || strcmp(op, "dry") == 0) && argc <= 3) {
        i = -1;
        if (argc == 3 && (i = parse_point(argv[2])) < 0) {
            return bad_point(argv[2]);
        }
        return cmd_run(op[0] == 's' ? INSPECT_RUN_CYCLE : INSPECT_RUN_DRY, i, false);
    }
    if (strcmp(op, "goto") == 0 && (argc == 3 || (argc == 4 && strcmp(argv[3], "standby") == 0))) {
        i = -1;
        if (strcmp(argv[2], "load") != 0 && (i = parse_point(argv[2])) < 0) {
            return bad_point(argv[2]);
        }
        return cmd_run(INSPECT_RUN_GOTO, i, argc == 4);
    }
    if (strcmp(op, "stop") == 0) {
        inspect_stop();
        return 0;
    }
    if (strcmp(op, "reset") == 0) {
        inspect_reset();
        return 0;
    }
    if (strcmp(op, "hold") == 0 && argc == 3 && (strcmp(argv[2], "on") == 0 || strcmp(argv[2], "off") == 0)) {
        if (inspect_hold(strcmp(argv[2], "on") == 0) != ESP_OK) {
            printf("Not while a run is in progress.\n");
            return 1;
        }
        return 0;
    }
    if (strcmp(op, "list") == 0) {
        return cmd_list();
    }
    if (strcmp(op, "log") == 0 && argc <= 3) {
        if (argc == 3 && strcmp(argv[2], "clear") == 0) {
            inspect_log_clear();
            printf("Run log cleared.\n");
            return 0;
        }
        int n = 1;
        if (argc == 3) {
            n = strcmp(argv[2], "all") == 0 ? 0 : atoi(argv[2]);
            if (n <= 0 && strcmp(argv[2], "all") != 0) {
                printf("Use: insp log [n|all|clear]\n");
                return 1;
            }
        }
        inspect_log_print(n);
        return 0;
    }
    if (strcmp(op, "add") == 0 && argc <= 3) {
        return cmd_add(-1, argc == 3 ? argv[2] : NULL);
    }
    if (strcmp(op, "machine") == 0) {
        return cmd_machine(argc, argv);
    }
    if (strcmp(op, "recipe") == 0) {
        return cmd_recipe(argc, argv);
    }
    if (strcmp(op, "set") == 0 && argc == 5) {
        return cmd_set(argv[2], argv[3], argv[4]);
    }
    if (strcmp(op, "check") == 0 && argc == 6) {
        return cmd_check(argv);
    }

    /* The rest names a point first. */
    if (argc < 3) {
        usage();
        return 1;
    }
    if ((i = parse_point(argv[2])) < 0) {
        return bad_point(argv[2]);
    }
    if (strcmp(op, "ins") == 0 && argc <= 4) {
        return cmd_add(i, argc == 4 ? argv[3] : NULL);
    }
    if (strcmp(op, "teach") == 0 && argc <= 4) {
        return cmd_teach(i, argc == 4 ? argv[3] : NULL);
    }
    if (strcmp(op, "del") == 0 && argc == 3) {
        inspect_recipe_remove(&s_r, i);
    } else if (strcmp(op, "mv") == 0 && argc == 4) {
        const int to = parse_point(argv[3]);
        if (to < 0) {
            return bad_point(argv[3]);
        }
        inspect_recipe_move(&s_r, i, to);
    } else if (strcmp(op, "name") == 0 && argc == 4) {
        memset(s_r.pt[i].name, 0, sizeof(s_r.pt[i].name));
        strncpy(s_r.pt[i].name, argv[3], sizeof(s_r.pt[i].name) - 1);
    } else if ((strcmp(op, "on") == 0 || strcmp(op, "off") == 0) && argc == 3) {
        s_r.pt[i].enabled = op[1] == 'n';
    } else if (strcmp(op, "pos") == 0 && argc == 5 && parse_what(argv[3]) >= 0 &&
               parse_what(argv[3]) != WHAT_END) {
        double v, upp;
        const char *unit;
        const int what = parse_what(argv[3]);
        if (!parse_num(argv[4], &v)) {
            usage();
            return 1;
        }
        inspect_axis_scale(what, &upp, &unit);
        v *= upp;
        if (v > 2.0e9 || v < -2.0e9) {
            printf("Out of range.\n");
            return 1;
        }
        s_r.pt[i].pos[what] = (int32_t)(v < 0 ? v - 0.5 : v + 0.5);
    } else {
        usage();
        return 1;
    }
    if (saved(inspect_recipe_put(&s_r))) {
        return 1;
    }
    return cmd_list();
}

esp_err_t inspect_console_register(void)
{
    static const esp_console_cmd_t cmd = {
        .command = "insp",
        .help = "Watch button inspection: 'insp' status, 'insp home|start|dry|stop|reset', 'insp list|add|del|teach|set|check', "
                "'insp machine', 'insp recipe'; 'insp help' lists everything",
        .func = cmd_insp,
    };
    return esp_console_cmd_register(&cmd);
}
