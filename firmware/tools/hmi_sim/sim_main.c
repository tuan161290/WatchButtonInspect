/*
 * HMI simulator: builds the firmware's HMI (components/hmi) on top of LVGL in a memory frame
 * buffer, opens pages by name as the console command 'page' does, and writes each screen as raw
 * RGB565 (sim_build.py turns them into PNG files). Machine data comes from sim_fake.c.
 *
 *   hmi_sim.exe <out dir> [page ...]
 */

#include <stdio.h>
#include <string.h>
#include <time.h>
#include <stdlib.h>
#include "hmi_internal.h"
#include "inspect.h"
#include "machine_store.h"

#define W BOARD_LCD_H_RES
#define H BOARD_LCD_V_RES

static uint16_t s_fb[W * H];

void sim_fake_init(void); /* sim_machine.c */

static void flush_cb(lv_display_t *d, const lv_area_t *a, uint8_t *px)
{
    (void)a;
    (void)px;
    lv_display_flush_ready(d);
}

/* Let LVGL run `ms` of simulated time: timers, async calls, animations. */
static void pump(int ms)
{
    for (int t = 0; t < ms; t += 10) {
        lv_tick_inc(10);
        lv_timer_handler();
    }
}

static void shot(const char *dir, const char *name)
{
    lv_obj_invalidate(lv_screen_active());
    lv_refr_now(NULL);
    char path[512];
    snprintf(path, sizeof(path), "%s/%s.raw", dir, name);
    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        fprintf(stderr, "cannot write %s\n", path);
        return;
    }
    fwrite(s_fb, sizeof(s_fb[0]), W * H, f);
    fclose(f);
}

/* The first label that reads `text`, NULL if none. */
static lv_obj_t *find_text(lv_obj_t *obj, const char *text)
{
    if (lv_obj_check_type(obj, &lv_label_class) && strcmp(lv_label_get_text(obj), text) == 0) {
        return obj;
    }
    for (uint32_t i = 0; i < lv_obj_get_child_count(obj); i++) {
        lv_obj_t *l = find_text(lv_obj_get_child(obj, i), text);
        if (l) {
            return l;
        }
    }
    return NULL;
}

/* The last label that reads `text`, NULL if none. */
static lv_obj_t *last_text(lv_obj_t *obj, const char *text)
{
    lv_obj_t *found = lv_obj_check_type(obj, &lv_label_class) && strcmp(lv_label_get_text(obj), text) == 0 ? obj : NULL;
    for (uint32_t i = 0; i < lv_obj_get_child_count(obj); i++) {
        lv_obj_t *l = last_text(lv_obj_get_child(obj, i), text);
        found = l ? l : found;
    }
    return found;
}

/* Click the first object whose label reads `text`: LV_EVENT_CLICKED goes to what a finger would hit, the
 * nearest clickable object around the label (its parent if there is none). */
static bool click_text(lv_obj_t *obj, const char *text)
{
    lv_obj_t *l = find_text(obj, text);
    if (l) {
        lv_obj_t *o = lv_obj_get_parent(l);
        while (o && !lv_obj_is_clickable(o)) {
            o = lv_obj_get_parent(o);
        }
        lv_obj_send_event(o ? o : lv_obj_get_parent(l), LV_EVENT_CLICKED, NULL);
    }
    return l != NULL;
}

/* Report objects whose children reach past their bottom edge (content cut off or scrolling). The
 * screen is left out: the content layer of the shell reaches past its edges on purpose, so that
 * only its top-left corner is round. */
static void report_overflow(lv_obj_t *obj, const char *page)
{
    if (lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN)) {
        return;
    }
    lv_obj_update_layout(obj);
    const int32_t over = lv_obj_get_scroll_bottom(obj);
    if (over > 0 && obj != lv_screen_active() && lv_obj_get_child_count(obj) > 0 &&
        !lv_obj_check_type(obj, &lv_label_class)) {
        lv_area_t a;
        lv_obj_get_coords(obj, &a);
        fprintf(stderr, "%s: overflow %d px at (%d,%d %dx%d), %u children\n", page, (int)over, (int)a.x1, (int)a.y1,
                (int)lv_area_get_width(&a), (int)lv_area_get_height(&a), (unsigned)lv_obj_get_child_count(obj));
    }
    for (uint32_t i = 0; i < lv_obj_get_child_count(obj); i++) {
        report_overflow(lv_obj_get_child(obj, i), page);
    }
}

/* AUTO for Home, Results and Alarms, MANUAL with its menu open for the rest; "_menu" at the end of a name: MANUAL */
static void mode_for(const char *name)
{
    const bool automatic = (strncmp(name, "main", 4) == 0 || strncmp(name, "results", 7) == 0 ||
                            strncmp(name, "alarms", 6) == 0) && strstr(name, "_menu") == NULL;
    if (automatic != inspect_auto()) {
        const char *why;
        (void)inspect_auto_set(automatic, &why);
    }
    hmi_shell_set_rail(!automatic);
}

static bool click_any(const char *text)
{
    if (text[0] == '#') { /* "#24.25": keys of the keypad */
        bool ok = true;
        for (const char *c = text + 1; *c; c++) {
            const char key[3] = {c[0] == '-' ? '\xC2' : c[0], c[0] == '-' ? '\xB1' : '\0', '\0'};
            lv_obj_t *l = last_text(lv_layer_top(), key); /* the value above the keys may read the same */
            ok = l != NULL && ok;
            if (l) {
                lv_obj_send_event(lv_obj_get_parent(l), LV_EVENT_CLICKED, NULL);
            }
        }
        return ok;
    }
    return click_text(lv_layer_top(), text) || click_text(lv_screen_active(), text);
}

static lv_obj_t *find_textarea(lv_obj_t *obj)
{
    if (lv_obj_check_type(obj, &lv_textarea_class)) {
        return obj;
    }
    lv_obj_t *found = NULL;
    for (uint32_t i = 0; found == NULL && i < lv_obj_get_child_count(obj); i++) {
        found = find_textarea(lv_obj_get_child(obj, i));
    }
    return found;
}

static int s_flow_bad;

static void expect(bool ok, const char *what)
{
    fprintf(stderr, "flow %s: %s\n", ok ? "ok" : "BAD", what);
    s_flow_bad += !ok;
}

static void enter_password(const char *pw)
{
    click_text(lv_screen_active(), "MANUAL");
    pump(200);
    lv_obj_t *ta = find_textarea(lv_layer_top());
    expect(ta != NULL, "MANUAL asks for the password");
    if (ta) {
        lv_textarea_set_text(ta, pw);
        click_text(lv_layer_top(), "OK");
        pump(700);
    }
}

/* AUTO to MANUAL and back as a user does it, with the taps' results checked; run with SIM_READY=1 */
/* Typing the place of a point on the Teach page: what is saved, and what is not (SIM_TAUGHT=5) */
static void type_steps(const char *const *what)
{
    for (; *what; what++) {
        if (!click_any(*what)) {
            fprintf(stderr, "type: nothing reads \"%s\"\n", *what);
        }
        pump(300);
    }
}

static bool saved_at(int p, int32_t y, int32_t x)
{
    inspect_recipe_t r;
    inspect_recipe_get(&r);
    const int32_t *pos = r.pt[p].pos;
    if (pos[INSPECT_AX_Y] != y || pos[INSPECT_AX_IMPACT] != x) {
        fprintf(stderr, "point %d is at Y %d, X %d\n", p + 1, (int)pos[INSPECT_AX_Y], (int)pos[INSPECT_AX_IMPACT]);
        return false;
    }
    return true;
}

static void flow_type(void)
{
    hmi_open_page("teach");
    pump(500);
    expect(find_text(lv_screen_active(), "not taught") != NULL, "opens on point 6, not taught");
    type_steps((const char *const[]){"not taught", "#42.5", "OK", NULL});
    expect(find_text(lv_layer_top(), "Point 6: X contact") != NULL && saved_at(5, 0, 0), "after Y it asks for X");
    type_steps((const char *const[]){"Cancel", NULL});
    expect(saved_at(5, 0, 0) && lv_obj_get_child_count(lv_layer_top()) == 0, "Cancel at X saves nothing");
    type_steps((const char *const[]){"not taught", "#42.5", "OK", "#1.5", "OK", NULL});
    expect(find_text(lv_layer_top(), "Out of range") != NULL, "X behind Ready is refused");
    type_steps((const char *const[]){"C", "#11.05", "OK", NULL});
    expect(find_text(lv_layer_top(), "Save point 6?") != NULL && saved_at(5, 0, 0), "asks before it saves");
    type_steps((const char *const[]){"Cancel", NULL});
    expect(saved_at(5, 0, 0), "Cancel at the question saves nothing");
    type_steps((const char *const[]){"not taught", "#42.5", "OK", "#11.05", "OK", "Save", NULL});
    expect(saved_at(5, 42500, 11050), "point 6 saved at Y 42.5, X 11.05");
    expect(find_text(lv_screen_active(), "Point 6 \xC2\xB7 VOL-DOWN") != NULL, "stays on point 6");
    type_steps((const char *const[]){"42.500", "OK", NULL});
    expect(saved_at(5, 42500, 11050) && lv_obj_get_child_count(lv_layer_top()) == 0, "the same number changes nothing");
    type_steps((const char *const[]){"42.500", "#41.125", "OK", "Save", NULL});
    expect(saved_at(5, 41125, 11050), "Y alone: X stays");
    type_steps((const char *const[]){"11.050", "#11.6", "OK", "Cancel", NULL});
    expect(saved_at(5, 41125, 11050), "a deeper X, cancelled");
    type_steps((const char *const[]){"41.125", "#20", "OK", "Save", NULL});
    expect(saved_at(5, 20000, 11050) &&
               find_text(lv_screen_active(), "Point 6 saved, but point 6 is out of order along the phone: check Y") != NULL,
           "out of order is said");
    fprintf(stderr, "type: %d bad\n", s_flow_bad);
}

/* The first label of `obj` and below that begins with `head` */
static lv_obj_t *find_head(lv_obj_t *obj, const char *head)
{
    if (lv_obj_check_type(obj, &lv_label_class) && strncmp(lv_label_get_text(obj), head, strlen(head)) == 0) {
        return obj;
    }
    lv_obj_t *found = NULL;
    for (uint32_t i = 0; found == NULL && i < lv_obj_get_child_count(obj); i++) {
        found = find_head(lv_obj_get_child(obj, (int32_t)i), head);
    }
    return found;
}

/* The press settings: the arrows of the dialog (icons, beside its title) and the upper click rate */
static bool press_arrow(int dir)
{
    lv_obj_t *title = find_head(lv_layer_top(), "Point ");
    if (title == NULL) {
        return false;
    }
    lv_obj_send_event(lv_obj_get_child(lv_obj_get_parent(title), dir < 0 ? 0 : 2), LV_EVENT_CLICKED, NULL);
    pump(300);
    return true;
}

static bool press_title(const char *want)
{
    lv_obj_t *title = find_head(lv_layer_top(), "Point ");
    const bool ok = title && strcmp(lv_label_get_text(title), want) == 0;
    if (!ok) {
        fprintf(stderr, "title: %s\n", title ? lv_label_get_text(title) : "none");
    }
    return ok;
}

static void flow_press(void)
{
    inspect_recipe_t r;
    hmi_open_page("teach");
    pump(500);
    type_steps((const char *const[]){"Press settings", NULL});
    expect(press_title("Point 1 \xC2\xB7 VOL-UP") && find_text(lv_layer_top(), "No limit") != NULL,
           "point 1, no upper click rate yet");
    type_steps((const char *const[]){"No limit", "#75", "OK", NULL});
    inspect_recipe_get(&r);
    expect(r.pt[0].press.click_max_pct == 75.0f && r.pt[1].press.click_max_pct == 0.0f &&
               find_text(lv_layer_top(), "75.0 %") != NULL, "75 % typed: saved for point 1 only, and shown");
    press_arrow(1);
    expect(press_title("Point 2 \xC2\xB7 VOL-UP") && find_text(lv_layer_top(), "No limit") != NULL, "next: point 2, its own values");
    press_arrow(-1);
    press_arrow(-1);
    expect(press_title("Point 12 \xC2\xB7 FUNCTION"), "previous of point 1: point 12");
    press_arrow(1);
    expect(press_title("Point 1 \xC2\xB7 VOL-UP") && find_text(lv_layer_top(), "75.0 %") != NULL, "next of point 12: point 1");
    type_steps((const char *const[]){"Linear", NULL});
    expect(find_text(lv_layer_top(), "Hold time") != NULL, "point 1 Linear");
    press_arrow(1);
    expect(press_title("Point 2 \xC2\xB7 VOL-UP") && find_text(lv_layer_top(), "Click rate to") != NULL &&
               lv_obj_get_child_count(lv_layer_top()) == 1, "next, of the other method: its fields, one dialog");
    type_steps((const char *const[]){"No limit", "#20", "OK", NULL});
    expect(find_text(lv_screen_active(), "Click rate: from is above to") != NULL, "from above to is said");
    type_steps((const char *const[]){"20.0 %", "#0", "OK", NULL});
    inspect_recipe_get(&r);
    expect(r.pt[1].press.click_max_pct == 0.0f && find_text(lv_layer_top(), "No limit") != NULL, "0 takes the limit away");
    type_steps((const char *const[]){"Close", NULL});
    expect(lv_obj_get_child_count(lv_layer_top()) == 0 && find_text(lv_screen_active(), "Point 2 \xC2\xB7 VOL-UP") != NULL,
           "closed: the page stands on the same point");
    fprintf(stderr, "press: %d bad\n", s_flow_bad);
}

/* Copy to points: which points take what. The recipe of the simulator: every point its own Max Force range */
static bool copied(uint32_t points, float to_pct, uint32_t force_points)
{
    inspect_recipe_t r;
    inspect_recipe_get(&r);
    bool ok = true;
    for (int i = 0; i < r.n_points; i++) {
        const bool rate = r.pt[i].press.click_max_pct == to_pct, force = r.pt[i].press.force_max_gf == 555.0f;
        if (rate != (bool)(points >> i & 1u) || force != (bool)(force_points >> i & 1u)) {
            fprintf(stderr, "point %d: to %.0f %%, Max Force to %.0f\n", i + 1, (double)r.pt[i].press.click_max_pct,
                    (double)r.pt[i].press.force_max_gf);
            ok = false;
        }
    }
    return ok;
}

static void flow_copy(void)
{
    inspect_recipe_t r, was;
    inspect_recipe_get(&r);
    r.pt[0].press.click_max_pct = 66.0f;
    r.pt[0].press.force_max_gf = 555.0f;
    inspect_recipe_put(&r);
    was = r;
    hmi_open_page("teach");
    pump(500);
    type_steps((const char *const[]){"Press settings", "Copy to points", "Choose points", NULL});
    expect(find_text(lv_layer_top(), "Copy point 1 to") != NULL && copied(1u, 66.0f, 1u), "nothing chosen: nothing copied");
    type_steps((const char *const[]){"Point 1", "Point 2", "Point 5", NULL});
    expect(find_text(lv_layer_top(), "Copy to 2 points") != NULL, "point 1 itself cannot be chosen");
    type_steps((const char *const[]){"Point 5", "Point 5", "Point 2", "Copy to 1 point", NULL});
    expect(copied(1u | 1u << 4, 66.0f, 1u), "copied to point 5 only, its Max Force kept");
    expect(find_text(lv_screen_active(), "Settings of point 1 copied to 1 point, Max Force not") != NULL &&
               lv_obj_get_child_count(lv_layer_top()) == 1, "said, and back in the press settings");
    type_steps((const char *const[]){"Copy to points", "POWER", "Cancel", NULL});
    expect(copied(1u | 1u << 4, 66.0f, 1u), "Cancel copies nothing");
    type_steps((const char *const[]){"Copy to points", "POWER", "Max Force 300-555 gf too", "Copy to 3 points", NULL});
    expect(copied(1u | 1u << 4 | 7u << 6, 66.0f, 1u | 7u << 6), "a key: its three points, with Max Force");
    type_steps((const char *const[]){"Copy to points", "All points", "Copy to 11 points", NULL});
    expect(copied(0xFFFu, 66.0f, 1u | 7u << 6), "all points, each keeps its Max Force");
    inspect_recipe_get(&r);
    bool same = true;
    for (int i = 0; i < r.n_points; i++) {
        same = same && memcmp(&r.pt[i], &was.pt[i], offsetof(inspect_point_t, press)) == 0;
    }
    expect(same, "names and positions as before");
    fprintf(stderr, "copy: %d bad\n", s_flow_bad);
}

static void flow(void)
{
    expect(inspect_auto() && !hmi_shell_rail_shown(), "starts in AUTO, no menu");
    enter_password("wrong");
    expect(inspect_auto() && !hmi_shell_rail_shown(), "a wrong password stays in AUTO");
    click_text(lv_layer_top(), "OK");
    pump(200);
    enter_password("");
    expect(inspect_auto(), "an empty password stays in AUTO");
    while (lv_obj_get_child_count(lv_layer_top()) > 0 && (click_text(lv_layer_top(), "Cancel") || click_text(lv_layer_top(), "OK"))) {
        pump(200);
    }
    enter_password(getenv("SIM_PW") ? getenv("SIM_PW") : "");
    expect(!inspect_auto() && hmi_shell_rail_shown() && hmi_shell_page() == HMI_PAGE_JOG, "the password opens MANUAL, Jog");
    click_text(lv_screen_active(), "Teach");
    pump(500);
    expect(hmi_shell_page() == HMI_PAGE_TEACH, "the menu opens Teach");
    click_text(lv_screen_active(), "AUTO");
    pump(700);
    expect(inspect_auto() && !hmi_shell_rail_shown() && hmi_shell_page() == HMI_PAGE_MAIN, "AUTO closes the menu, Home");
    click_text(lv_screen_active(), "Alarms");
    pump(700);
    expect(hmi_shell_page() == HMI_PAGE_ALARMS && inspect_auto(), "Alarms opens in AUTO without a password");
    click_text(lv_screen_active(), "Back");
    pump(700);
    expect(hmi_shell_page() == HMI_PAGE_MAIN, "Back goes Home");
    fprintf(stderr, "flow: %d bad\n", s_flow_bad);
}

/* Scenes: a page with one to three things tapped, on a dialog that is open first. */
static bool scene(const char *name)
{
    static const char *const scenes[][6] = {{"teach_press", "teach", "Press settings"},
                                            {"teach_press_linear", "teach", "Press settings", "Linear"},
                                            {"teach_press_max", "teach", "Press settings", "No limit", "#75", "OK"},
                                            {"teach_copy", "teach", "Press settings", "Copy to points", "VOL-UP", "Point 8"},
                                            {"teach_edit", "teach", "Press settings", "More"},
                                            {"teach_ready", "teach", "Ready"},
                                            {"teach_ready_save", "teach", "Ready", "Save Ready"},
                                            {"teach_clear", "teach", "Ready", "Back-off"},
                                            {"teach_speed", "teach", "Ready", "Speed"},
                                            {"teach_test", "teach", "Test"},
                                            {"teach_test_no", "teach", "Test", "Test"}, /* phone not clamped */
                                            {"teach_test_yes", "teach", "Hold phone", "Test", "Test"},
                                            {"teach_save", "teach", "Save point 1"}, /* with SIM_TOUCH: asks first */
                                            {"teach_save_go", "teach", "Save point 1", "Save new"}, /* with SIM_OFF: no move after it */
                                            {"teach_save5", "teach", "Save point 5"}, /* with SIM_TOUCH, SIM_TAUGHT=4 */
                                            {"teach_type_y", "teach", "24.100"}, /* tap the saved Y of point 1 */
                                            {"teach_type_ok", "teach", "24.100", "#24.25", "OK"}, /* asks */
                                            {"teach_type_x", "teach", "11.000", "#12.4", "OK"}, /* too deep: in red */
                                            {"teach_type_far", "teach", "11.000", "#98", "OK"}, /* out of range */
                                            {"teach_type_new", "teach", "not taught", "#40", "OK"}, /* SIM_TAUGHT: Y, then X */
                                            {"teach_auto", "teach", "AUTO"}, /* with SIM_TAUGHT: Home says how many */
                                            {"teach_hold", "teach", "Hold phone"},
                                            {"jog_servo", "jog", "All Servo Off"},
                                            {"jog_home", "jog", "All ORG"},
                                            {"jog_reset", "jog", "All Reset"},
                                            {"jog_flip", "jog", "Wrong way?"},
                                            {"jog_y", "jog", "Y \xC2\xB7 Travel"},
                                            {"jog_x", "jog", "X \xC2\xB7 Impact"},
                                            {"jog_cont", "jog", "Continuous"},
                                            {"jog_clamp1", "jog", "Clamp 1"},
                                            {"jog_clamp_all", "jog", "Clamp all"},
                                            {"jog_step", "jog", "Step"},
                                            {"jog_off", "jog", "Servo Off"}, /* the axis chosen alone */
                                            {"jog_on", "jog", "Servo On"},   /* with SIM_FAULT: resets it first */
                                            {"jog_axreset", "jog", "Reset"},
                                            {"jog_org", "jog", "ORG"},
                                            {"jog_org_go", "jog", "ORG", "ORG"},
                                            {"jog_auto", "jog", "AUTO"}, /* with SIM_ERROR, SIM_UNHOMED: Home */
                                            {"jog_sensor", "jog", "Phone sensor"},
                                            {"main_manual", "main", "MANUAL"}, /* the password */
                                            {"main_reset_count", "main", "Reset\ncount"},
                                            {"main_reset", "main", "RESET"},
                                            {"main_start", "main", "START"}, /* with SIM_NOWATCH: refused */
                                            {"main_home", "main", "ORG"}, /* with SIM_UNHOMED */
                                            {"main_init", "main", "INIT"},
                                            {"main_details", "main", "2"}, /* the row of P2 in the table */
                                            {"settings_rename", "settings", "Rename"},
                                            {"settings_password", "settings", "Password"},
                                            {"timers", "press", "Timers"},
                                            {"results_ng", "results", "NG 7"},
                                            {"results_detail", "results", "128"},
                                            {"results_ng_detail", "results", "NG 7", "128"},
                                            {"loadcell_sheet", "loadcell", "Data sheet"},
                                            {"loadcell_weight", "loadcell", "Weight"},
                                            {"press_edit", "press", "1.00 mm"},
                                            {"alarms_history", "alarms", "History"},
                                            {"servo_edit", "servo", "Max speed"},
                                            {"servo_unit", "servo", "Unit"},
                                            {"io_force", "io", "Force outputs"},
                                            {"io_forced", "io", "Force outputs", "Force", "OUT3"},
                                            {"io_stop", "io", "STOP"},
                                            {"io_drives", "io", "Servo drives"}, /* SIM_DI1, SIM_DI2: 0x60FD */
                                            {"result_reset", "result", "Clear"},
                                            {"result_clock", "result", "Set"}};
    for (size_t i = 0; i < sizeof(scenes) / sizeof(scenes[0]); i++) {
        if (strcmp(name, scenes[i][0]) == 0) {
            hmi_open_page(scenes[i][1]);
            pump(500);
            for (int k = 2; k < 6 && scenes[i][k]; k++) {
                if (!click_any(scenes[i][k])) {
                    fprintf(stderr, "%s: nothing reads \"%s\"\n", name, scenes[i][k]);
                }
                pump(300);
            }
            pump(strcmp(name, "io_drives") == 0 ? 500 : 0); /* reads one drive after the other */
            return true;
        }
    }
    if (strcmp(name, "results_menu") == 0 || strcmp(name, "alarms_menu") == 0) {
        hmi_open_page(name[0] == 'r' ? "results" : "alarms");
        pump(500);
        return true;
    }
    if (strcmp(name, "main_blink") == 0 || strcmp(name, "main_locked_menu") == 0) {
        /* main_blink: the arrow of the point being pressed in the lit half of its blinking; Home alone comes out
         * in the dark half. main_locked_menu: MANUAL with the menu closed again after 5 min. */
        if (name[5] == 'l') {
            hmi_shell_set_rail(false);
        }
        hmi_open_page("main");
        pump(2000);
        while (lv_tick_get() / HMI_BLINK_MS % 2 != 0) {
            pump(20);
        }
        pump(200);
        return true;
    }
    return false;
}

static void text_cb(const char *text, void *user)
{
    (void)text;
    (void)user;
}

static void keypad_cb(double value, void *user)
{
    (void)value;
    (void)user;
}

/* Dialogs on the top layer, drawn over the page that is open. */
static bool open_dialog(const char *name)
{
    if (strcmp(name, "keyboard") == 0) {
        hmi_text_input("Connect to OpenWrt", "Password of the network (8 to 63 characters)", "factory2026", true, 8,
                       63, text_cb, NULL);
    } else if (strcmp(name, "keypad") == 0) {
        hmi_keypad("Max speed", "rpm", 3000, 1, 6000, 0, keypad_cb, NULL);
    } else if (strcmp(name, "choice") == 0) {
        hmi_choice("Axis", "AX1\nAX2\nAX3\nAX4\nAX5\nAX6\nAX7\nAX8\nAX9", 2, NULL, NULL);
    } else if (strcmp(name, "datetime") == 0) {
        const time_t now = time(NULL);
        struct tm tm;
        localtime_r(&now, &tm);
        hmi_datetime("Set date and time", &tm, NULL, NULL);
    } else if (strcmp(name, "confirm") == 0) {
        hmi_confirm("Delete P01?", "The point HOME of group 1 is removed. Save the points to keep the change.",
                    "Delete", true, NULL, NULL);
    } else {
        return false;
    }
    return true;
}

int main(int argc, char **argv)
{
    static const char *const all[] = {"main",     "results",  "jog",      "teach",
                                      "io",       "alarms",   "settings", "servo",   "ethercat",
                                      "system",   "info",     "loadcell", "press",    "keyboard",
    };
    if (argc < 2) {
        fprintf(stderr, "use: hmi_sim <out dir> [page ...]\n");
        return 2;
    }
    const char *dir = argv[1];

    sim_fake_init();
    lv_init();
    lv_display_t *d = lv_display_create(W, H);
    lv_display_set_color_format(d, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(d, s_fb, NULL, sizeof(s_fb), LV_DISPLAY_RENDER_MODE_DIRECT);
    lv_display_set_flush_cb(d, flush_cb);

    const hmi_config_t cfg = {.brightness = 80};
    hmi_display_init(d, &cfg);
    hmi_theme_init();
    if (getenv("SIM_NAME_V1")) { /* a name kept by the firmware before 2026-12-15 (32 characters at most) */
        struct {
            uint8_t version;
            char name[33];
        } b1 = {.version = 1};
        snprintf(b1.name, sizeof(b1.name), "%s", getenv("SIM_NAME_V1"));
        machine_store_save("hmi_name", &b1, sizeof(b1));
    }
    hmi_shell_create();
    if (getenv("SIM_NAME")) { /* set as Rename does */
        hmi_machine_name_set(getenv("SIM_NAME"));
    }
    pump(500);

    const int n = argc > 2 ? argc - 2 : (int)(sizeof(all) / sizeof(all[0]));
    for (int i = 0; i < n; i++) {
        const char *name = argc > 2 ? argv[i + 2] : all[i];
        if (strcmp(name, "flow_copy") == 0) {
            flow_copy();
            continue;
        }
        if (strcmp(name, "flow_press") == 0) {
            flow_press();
            continue;
        }
        if (strcmp(name, "flow_type") == 0) {
            flow_type();
            continue;
        }
        if (strcmp(name, "flow") == 0) {
            flow();
            continue;
        }
        mode_for(name);
        if (scene(name)) {
            report_overflow(lv_screen_active(), name);
            report_overflow(lv_layer_top(), name);
            shot(dir, name);
            /* close the dialogs the scene opened with their own buttons, so the page forgets them */
            for (int k = 0; k < 4 && lv_obj_get_child_count(lv_layer_top()) > 0; k++) {
                if (!click_text(lv_layer_top(), "Cancel") && !click_text(lv_layer_top(), "Close")) {
                    click_text(lv_layer_top(), "OK");
                }
                pump(100);
            }
            continue;
        }
        if (open_dialog(name)) {
            pump(300);
            shot(dir, name);
            lv_obj_clean(lv_layer_top());
            pump(100);
            continue;
        }
        if (!hmi_open_page(name)) {
            fprintf(stderr, "unknown page: %s\n", name);
            continue;
        }
        pump(2000);
        report_overflow(lv_screen_active(), name);
        shot(dir, name);
    }
    return 0;
}
