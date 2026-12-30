/*
 * Console command `insp`: run the inspection sequence and edit its points without the HMI
 * (console task, core 0). Points are numbered from 1, as on the HMI.
 */

#include <ctype.h>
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

static const char *const ROLE_KEY[INSPECT_AX_COUNT] = {"y", "a", "x"}; /* X presses (the Impact role; "i" too) */

/* What `teach` and `pos` set: Y, A, Start (X). In the order of the roles. */
enum { WHAT_Y, WHAT_A, WHAT_START, WHAT_ALL };

static void usage(void)
{
    printf("insp                              status: state, axes, force, results of the last cycle\n"
           "insp home                         servo on, home X, then Y, go to Ready\n"
           "insp start [n]                    measure every enabled point, or point n only\n"
           "insp dry [n]                      visit the points up to standby, without touching\n"
           "insp goto <n|load> [standby]      X to safe, Y to point n (then X to standby,\n"
           "                                  the approach before Start, if 'standby')\n"
           "insp touch <n>                    X slowly towards the phone until it touches (point n, Y stays)\n"
           "insp back                         X back to Ready\n"
           "insp init                         Clear errors, home if needed, go to Ready, release the phone\n"
           "insp stop | reset\n"
           "insp auto | manual                the mode: START works in AUTO only (homed, every point taught)\n"
           "insp hold <on|off>                fix (and clamp, if used) by hand: holds / releases the phone\n"
           "insp log [n|all|clear]            what the last run (n runs, all kept) did, step by step; kept\n"
           "                                  until the next start-up\n"
           "insp list                         the points of the active recipe\n"
           "insp add [name]                   new point at the end, at the current axis positions\n"
           "insp ins <n> [name]               new point before point n\n"
           "insp del <n> | mv <n> <to> | name <n> <text> | on <n> | off <n>\n"
           "insp near <n> <on|off>            move from point n to n+1 by Clear near (on) or Clear far (off);\n"
           "                                  holds while Y of both points stay as they are now\n"
           "insp teach <n> [y|start]          current position(s) into point n; default: Y and Start\n"
           "                                  (probe just on the button)\n"
           "insp pos <n> <y|start> <v>        a position of point n in the axis' unit (mm, deg or rev)\n"
           "insp set <n|all> <key> <value>    press settings: mode (click | linear: takes the customer's travel\n"
           "                                  and limit), stroke (mm past the contact), vpress (mm/s), contact,\n"
           "                                  limit (gf), dwell (ms, Linear), repeat, clickmin (%%: OK at or above),\n"
           "                                  clickmax (%%: OK up to it, 0: no upper limit),\n"
           "                                  drop (gf: the click), rise (gf: after B), fmin / fmax (gf: range of\n"
           "                                  the top A, Max Force; 0 not judged), key (volume 300-380 |\n"
           "                                  power 330-410 (Power, Function) | none)\n"
           "insp machine                      machine setup\n"
           "insp machine axis <x|y|a> <name>  drive of an axis (AX1 ...): X presses, Y runs along the phone; a none:\n"
           "                                  the machine has no rotary axis A\n"
           "insp machine ready                teach Ready (HMI Teaching): X safe and Y load position at once\n"
           "insp machine safe | load          teach only X safe / only the Y load position\n"
           "insp machine clear <far|near> [off]   teach Clear far (X here: Y makes every move of\n"
           "                                  a cycle) or Clear near (only the moves chosen with 'insp near') /\n"
           "                                  not used (Clear far off: back to safe; Clear near off: Clear far)\n"
           "insp machine dir <+|->            sign of the X position towards the button\n"
           "insp machine <rapid_x|rapid_y (%%)|settle|tare (ms)|collision (gf)|approach|search (mm)|clamp|fix (ms)> <value>\n"
           "insp machine clamp <both|on|off>  clamp and fix together (default) / clamp, then fix / only fix\n"
           "insp recipe [1..%d]               show or select the recipe slot\n"
           "insp recipe name <text>\n",
           INSPECT_RECIPE_SLOTS);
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
    return strcasecmp(s, "i") == 0 ? INSPECT_AX_IMPACT : -1;
}

static int parse_what(const char *s)
{
    static const char *const key[] = {"y", "a", "start"};
    for (int i = 0; i < 3; i++) {
        if (strcasecmp(s, key[i]) == 0) {
            return i;
        }
    }
    return strcasecmp(s, "x") == 0 || strcasecmp(s, "i") == 0 ? WHAT_START : -1;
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
    print_pos(INSPECT_AX_Y, p->pos[INSPECT_AX_Y]);
    if (inspect_axis_fitted(&s_m, INSPECT_AX_A)) {
        printf(", ");
        print_pos(INSPECT_AX_A, p->pos[INSPECT_AX_A]);
    }
    double upp;
    const char *unit;
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
    printf(" | X start %.3f %s, %s, at most %.3f mm past the contact\n", (double)p->pos[INSPECT_AX_IMPACT] / upp,
           unit, inspect_mode_text(q->mode), (double)q->stroke_mm);
    if (q->mode == INSPECT_MODE_CLICK) {
        printf("     click: OK at %.1f %% or above, ", (double)q->click_min_pct);
        if (q->click_max_pct > 0.0f) {
            printf("up to %.1f %%, ", (double)q->click_max_pct);
        }
        if (q->force_min_gf > 0.0f || q->force_max_gf > 0.0f) {
            printf("Max Force %.0f..%.0f gf (%s), ", (double)q->force_min_gf, (double)q->force_max_gf,
                   *inspect_press_key_text(q) ? inspect_press_key_text(q) : "own range");
        } else {
            printf("Max Force not judged, ");
        }
        printf("drop %.1f gf, rise after B %.1f gf\n", (double)q->click_drop_gf, (double)q->click_rise_gf);
    }
    printf("     press %.2f mm/s | contact %.1f, limit %.0f gf | ", (double)q->press_mm_s, (double)q->contact_gf,
           (double)q->limit_gf);
    printf("dwell %u ms, x%u\n", q->dwell_ms, q->repeat);
    if (p->near_next) {
        printf("     to P%d by Clear near%s\n", i + 2,
               inspect_near_valid(&s_r, i) ? "" : ": NOT USED, Y of these points changed since ('insp near' again)");
    }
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
    printf("Mode %s | EtherCAT %s | clamp %s, fix %s%s%s\n", s_v.manual ? "MANUAL (START locked)" : "AUTO", s_v.bus_ok ? "OK" : "NOT RUNNING", st->clamp ? "on" : "off",
           st->fix ? "on" : "off", s_v.no_watch ? " | NO PHONE" : "", s_v.emergency ? " | EMERGENCY STOP PRESSED" : "");
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        const inspect_axis_view_t *a = &s_v.ax[role];
        if (!a->fitted) {
            continue;
        }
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
        printf("  %2d %-15s %-6s contact %+.3f mm from Start, travel %.3f mm past it, peak %.1f gf, %u press(es),"
               " %.1f s\n",
               i + 1, s_r.pt[i].name, res_text[r->status < 3 ? r->status : 0], (double)r->contact_mm,
               (double)r->travel_mm, (double)r->peak_gf, r->presses, r->ms / 1000.0);
        if (r->verdict == INSPECT_V_NONE) {
            continue;
        }
        if (r->mode == INSPECT_MODE_CLICK) {
            char why[80];
            inspect_result_why(&s_r.pt[i].press, r, why, sizeof(why));
            printf("     %s%s%s%s, click: ", inspect_verdict_text(r->verdict), why[0] ? " (" : "", why, why[0] ? ")" : "");
            if (r->click) {
                printf("A %.1f gf at %+.3f mm, B %.1f gf at %+.3f mm, %.1f %%\n", (double)r->click_a_gf,
                       (double)r->click_a_mm, (double)r->click_b_gf, (double)r->click_b_mm, (double)r->click_pct);
            } else {
                printf("none (top %.1f gf)\n", (double)r->click_a_gf);
            }
            continue;
        }
        printf("     Linear: %s%s%s\n", r->verdict == INSPECT_V_MEASURED ? "measured" : inspect_verdict_text(r->verdict),
               r->no_contact ? " (button not touched)" : "", r->limit_hit ? " (limit force)" : "");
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
        if (s_v.ax[role].fitted && !s_v.ax[role].present) {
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
        const bool used = what == role || (what == WHAT_ALL && s_v.ax[role].fitted);
        if (used && (!s_v.ax[role].present || !s_v.ax[role].homed)) {
            printf("Axis %s (%s) is not homed: nothing taught.\n", inspect_axis_role_text(role), s_v.ax[role].name);
            return 1;
        }
    }
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (what == WHAT_ALL || what == role) {
            s_r.pt[i].pos[role] = s_v.ax[role].pos;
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
    } else if (strcmp(key, "repeat") == 0) {
        q->repeat = v < 1 ? 1 : v > INSPECT_REPEAT_MAX ? INSPECT_REPEAT_MAX : (uint8_t)v;
    } else if (strcmp(key, "mode") == 0) {
        inspect_press_set_mode(q, (int)v);
    } else if (strcmp(key, "clickmin") == 0) {
        q->click_min_pct = (float)v;
    } else if (strcmp(key, "clickmax") == 0) {
        q->click_max_pct = (float)v;
    } else if (strcmp(key, "fmin") == 0) {
        q->force_min_gf = (float)v;
    } else if (strcmp(key, "fmax") == 0) {
        q->force_max_gf = (float)v;
    } else if (strcmp(key, "key") == 0) {
        return inspect_press_set_key(q, (char)v);
    } else if (strcmp(key, "drop") == 0) {
        q->click_drop_gf = (float)v;
    } else if (strcmp(key, "rise") == 0) {
        q->click_rise_gf = (float)v;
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
    if (strcmp(key, "mode") == 0 && !parse_num(value, &v)) { /* mode: a word */
        v = -1;
        for (int m = 0; m < INSPECT_MODE_COUNT; m++) {
            if (strcasecmp(value, inspect_mode_text(m)) == 0) {
                v = m;
            }
        }
        if (v < 0) {
            printf("Mode: click or linear.\n");
            return 1;
        }
    } else if (strcmp(key, "key") == 0) { /* key: a word, passed on as its first letter */
        const char c = (char)tolower((unsigned char)value[0]);
        if (c != 'v' && c != 'p' && c != 'n') {
            printf("Key: volume (300-380 gf), power (Power and Function, 330-410 gf) or none.\n");
            return 1;
        }
        v = c;
    } else if (!parse_num(value, &v)) {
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

static void print_machine(void)
{
    const bool has_a = inspect_axis_fitted(&s_m, INSPECT_AX_A);
    printf("Axes: X = %s (presses), Y = %s (along the phone), A = %s\n", s_m.axis[INSPECT_AX_IMPACT],
           s_m.axis[INSPECT_AX_Y], has_a ? s_m.axis[INSPECT_AX_A] : "none");
    printf("Ready: ");
    print_pos(INSPECT_AX_Y, s_m.load_pos[0]);
    if (has_a) {
        printf(", ");
        print_pos(INSPECT_AX_A, s_m.load_pos[1]);
    }
    printf(" (load), ");
    print_pos(INSPECT_AX_IMPACT, s_m.safe_impact);
    printf(" (safe) | towards the button: %s", s_m.impact_dir > 0 ? "+" : "-");
    if (s_m.use_clear) {
        printf("\nClear far: ");
        print_pos(INSPECT_AX_IMPACT, s_m.clear_impact);
        printf(" (cycles back off to here between points; Y moves with X here)");
    } else {
        printf("\nClear far: not taught (cycles back off to safe between points)");
    }
    if (s_m.use_near) {
        printf("\nClear near: ");
        print_pos(INSPECT_AX_IMPACT, s_m.near_impact);
        printf(" (only the moves chosen with 'insp near')");
    } else {
        printf("\nClear near: not taught (every move by Clear far)");
    }
    printf("\nSpeed between points: X %u %%, Y %u %%", s_m.rapid_pct[INSPECT_AX_IMPACT], s_m.rapid_pct[INSPECT_AX_Y]);
    if (has_a) {
        printf(", A %u %%", s_m.rapid_pct[INSPECT_AX_A]);
    }
    printf(" of Max speed (Settings > Servo)\n");
    printf("Settle %u ms, tare %u ms, collision %.0f gf, standby %.3f mm before Start, contact searched up to "
           "%.3f mm past Start\n",
           s_m.settle_ms, s_m.tare_ms, (double)s_m.collision_gf, (double)s_m.approach_mm, (double)s_m.search_mm);
    if (s_m.use_clamp == INSPECT_HOLD_TOGETHER) {
        printf("Fixture: clamp and fix together, %u ms\n", s_m.clamp_ms > s_m.fix_ms ? s_m.clamp_ms : s_m.fix_ms);
    } else if (s_m.use_clamp) {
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
        const bool none = strcasecmp(argv[4], "none") == 0;
        if (none && role != INSPECT_AX_A) {
            printf("The machine needs this axis: only A may be 'none'.\n");
            return 1;
        }
        memset(s_m.axis[role], 0, sizeof(s_m.axis[role]));
        for (size_t k = 0; !none && argv[4][k]; k++) {
            s_m.axis[role][k] = (char)((argv[4][k] >= 'a' && argv[4][k] <= 'z') ? argv[4][k] - 32 : argv[4][k]);
        }
    } else if (strcmp(op, "ready") == 0 && argc == 3) {
        for (int role = 0; role < INSPECT_AX_COUNT; role++) {
            if (s_v.ax[role].fitted && (!s_v.ax[role].present || !s_v.ax[role].homed)) {
                printf("Axis %s is not homed: nothing taught.\n", inspect_axis_role_text(role));
                return 1;
            }
        }
        s_m.safe_impact = s_v.ax[INSPECT_AX_IMPACT].pos;
        s_m.load_pos[0] = s_v.ax[INSPECT_AX_Y].pos;
        s_m.load_pos[1] = s_v.ax[INSPECT_AX_A].pos;
    } else if (strcmp(op, "safe") == 0 && argc == 3) {
        if (!s_v.ax[INSPECT_AX_IMPACT].present || !s_v.ax[INSPECT_AX_IMPACT].homed) {
            printf("X is not homed: nothing taught.\n");
            return 1;
        }
        s_m.safe_impact = s_v.ax[INSPECT_AX_IMPACT].pos;
    } else if (strcmp(op, "clear") == 0 && argc == 5 && strcmp(argv[4], "off") == 0 &&
               (strcmp(argv[3], "far") == 0 || strcmp(argv[3], "near") == 0)) {
        *(argv[3][0] == 'f' ? &s_m.use_clear : &s_m.use_near) = 0;
    } else if (strcmp(op, "clear") == 0 && argc == 4 && (strcmp(argv[3], "far") == 0 || strcmp(argv[3], "near") == 0)) {
        const bool far = argv[3][0] == 'f';
        const int32_t now = s_v.ax[INSPECT_AX_IMPACT].pos;
        if (!s_v.ax[INSPECT_AX_IMPACT].present || !s_v.ax[INSPECT_AX_IMPACT].homed) {
            printf("X is not homed: nothing taught.\n");
            return 1;
        }
        if (inspect_impact_past(&s_m, now, s_m.safe_impact)) {
            printf("X is behind safe here: a Clear must lie between safe and the points.\n");
            return 1;
        }
        if (!far && s_m.use_clear && inspect_impact_past(&s_m, now, s_m.clear_impact)) {
            printf("X is behind Clear far here: Clear near must lie in front of it.\n");
            return 1;
        }
        if (far && s_m.use_near && inspect_impact_past(&s_m, s_m.near_impact, now)) {
            printf("X is in front of Clear near here: Clear far must lie behind it.\n");
            return 1;
        }
        if (far) {
            s_m.clear_impact = now;
            s_m.use_clear = 1;
        } else {
            s_m.near_impact = now;
            s_m.use_near = 1;
        }
    } else if (strcmp(op, "load") == 0 && argc == 3) {
        for (int role = INSPECT_AX_Y; role <= INSPECT_AX_A; role++) {
            if (s_v.ax[role].fitted && (!s_v.ax[role].present || !s_v.ax[role].homed)) {
                printf("Axis %s is not homed: nothing taught.\n", inspect_axis_role_text(role));
                return 1;
            }
            s_m.load_pos[role] = s_v.ax[role].pos;
        }
    } else if (strcmp(op, "clamp") == 0 && argc == 4 &&
               (strcmp(argv[3], "on") == 0 || strcmp(argv[3], "off") == 0 || strcmp(argv[3], "both") == 0)) {
        if (s_v.seq.clamp || s_v.seq.fix) {
            printf("Release the phone first ('insp hold off').\n");
            return 1;
        }
        s_m.use_clamp = argv[3][0] == 'b' ? INSPECT_HOLD_TOGETHER
                        : strcmp(argv[3], "on") == 0 ? INSPECT_HOLD_IN_TURN : INSPECT_HOLD_FIX;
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
        } else if (strcmp(op, "search") == 0) {
            s_m.search_mm = (float)v;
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
    inspect_machine_get(&s_m); /* which axes it has */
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
    if (strcmp(op, "touch") == 0 && argc == 3) {
        if ((i = parse_point(argv[2])) < 0) {
            return bad_point(argv[2]);
        }
        return cmd_run(INSPECT_RUN_TOUCH, i, false);
    }
    if (strcmp(op, "back") == 0 && argc == 2) {
        return cmd_run(INSPECT_RUN_BACK, -1, false);
    }
    if (strcmp(op, "init") == 0 && argc == 2) {
        return cmd_run(INSPECT_RUN_INIT, -1, false);
    }
    if ((strcmp(op, "auto") == 0 || strcmp(op, "manual") == 0) && argc == 2) {
        const char *why = "";
        const inspect_err_t err = inspect_auto_set(op[0] == 'a', &why);
        if (err != INSPECT_ERR_NONE) {
            printf("Refused: %s%s%s\n", inspect_err_text(err), why[0] ? ": " : "", why);
            return 1;
        }
        printf("Mode %s\n", op[0] == 'a' ? "AUTO" : "MANUAL");
        return 0;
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
    } else if (strcmp(op, "near") == 0 && argc == 4 && (strcmp(argv[3], "on") == 0 || strcmp(argv[3], "off") == 0)) {
        if (!inspect_near_set(&s_r, i, strcmp(argv[3], "on") == 0)) {
            printf("Point %d is the last one: no move after it.\n", i + 1);
            return 1;
        }
    } else if ((strcmp(op, "on") == 0 || strcmp(op, "off") == 0) && argc == 3) {
        s_r.pt[i].enabled = op[1] == 'n';
    } else if (strcmp(op, "pos") == 0 && argc == 5 && parse_what(argv[3]) >= 0) {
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
        .help = "Phone button inspection: 'insp' status, 'insp home|start|dry|stop|reset', 'insp list|add|del|teach|set', "
                "'insp machine', 'insp recipe'; 'insp help' lists everything",
        .func = cmd_insp,
    };
    return esp_console_cmd_register(&cmd);
}
