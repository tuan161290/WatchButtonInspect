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

/* Click the first object whose label reads `text`: its parent gets LV_EVENT_CLICKED. */
static bool click_text(lv_obj_t *obj, const char *text)
{
    lv_obj_t *l = find_text(obj, text);
    if (l) {
        lv_obj_send_event(lv_obj_get_parent(l), LV_EVENT_CLICKED, NULL);
    }
    return l != NULL;
}

/* Report objects whose children reach past their bottom edge (content cut off or scrolling). The
 * screen is left out: the content layer of the shell reaches past its edges on purpose, so that
 * only its top-left corner is round. */
static void report_overflow(lv_obj_t *obj, const char *page)
{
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

/* Scenes: a page with something done on it; main_details is the Main page with its first chart held. */
static bool scene(const char *name)
{
    /* A page with one button tapped: Teaching dialogs (teach_teach, teach_press, teach_edit; and
     * teach_press_linear, the Linear point TOP) and
     * the Known weight view of Settings > Load cell (loadcell_weight). */
    /* teach_ready: the Ready row selected; teach_ready_teach: then its Teach (asks first). */
    static const char *const scenes[][4] = {{"teach_teach", "teach", "Teach", NULL},
                                            {"teach_press", "teach", "Press", NULL},
                                            {"teach_edit", "teach", "Edit", NULL},
                                            {"teach_press_linear", "teach", "TOP", "Press"},
                                            {"teach_ready", "teach", "Ready", NULL},
                                            {"teach_ready_teach", "teach", "Ready", "Teach"},
                                            {"teach_edit_p1", "teach", "HOME", "Edit"},
                                            {"teach_hold", "teach", "Hold watch", NULL},
                                            {"teach_speed", "teach", "Ready", "Speed"},
                                            {"teach_step", "teach", "Step", NULL},
                                            {"timers", "main", "Timers", NULL},
                                            {"jog_all_off", "jog", "All off", NULL},
                                            {"main_bypass", "main", "Bypass sensor", NULL},
                                            {"main_test", "main", "Test", NULL},
                                            {"settings_rename", "settings", "Rename", NULL},
                                            {"settings_password", "settings", "Password", NULL},
                                            {"main_reset_count", "main", "Reset\ncount", NULL},
                                            {"main_start", "main", "Start", NULL}, /* with SIM_NOWATCH: refused */
                                            {"main_test_set", "main", "Set Start\n-0.246 mm", NULL},
                                            {"results_ng", "results", "NG 7", NULL},
                                            {"results_detail", "results", "128", NULL},
                                            {"results_ng_detail", "results", "NG 7", "128"},
                                            {"jog_all_reset", "jog", "All reset", NULL},
                                            {"jog_all_org", "jog", "All ORG", NULL},
                                            {"loadcell_weight", "loadcell", "Weight", NULL},
                                            {"press_edit", "press", "1.00 mm", NULL},
                                            {"alarms_history", "alarms", "History", NULL},
                                            {"servo_edit", "servo", "Max speed", NULL},
                                            {"result_format", "result", "Format", NULL}};
    for (size_t i = 0; i < sizeof(scenes) / sizeof(scenes[0]); i++) {
        if (strcmp(name, scenes[i][0]) == 0) {
            hmi_open_page(scenes[i][1]);
            pump(500);
            for (int k = 2; k < 4 && scenes[i][k]; k++) {
                click_text(lv_screen_active(), scenes[i][k]);
                pump(300);
            }
            return true;
        }
    }
    if (strcmp(name, "teach_ready_taught") == 0) {
        /* Ready taught where Impact stands (11.482 mm): points left behind it are named in red */
        hmi_open_page("teach");
        pump(500);
        click_text(lv_screen_active(), "Ready");
        pump(300);
        click_text(lv_screen_active(), "Teach");
        pump(300);
        click_text(lv_layer_top(), "Teach");
        pump(500);
        return true;
    }
    if (strcmp(name, "teach_behind") == 0) {
        /* then P1, now behind Ready: what a run would refuse, said when it is selected */
        hmi_open_page("teach");
        pump(500);
        click_text(lv_screen_active(), "HOME");
        pump(300);
        return true;
    }
    if (strcmp(name, "main_norail") == 0) {
        /* The rail hidden by the menu button of the title bar: Home takes the full width */
        hmi_open_page("main");
        pump(300);
        hmi_shell_set_rail(false);
        pump(2000);
        report_overflow(lv_screen_active(), name);
        return true;
    }
    if (strcmp(name, "main_rail") == 0) {
        /* The menu opened with its password (it starts locked, hidden) */
        hmi_open_page("main");
        pump(300);
        hmi_shell_set_rail(true);
        pump(2000);
        report_overflow(lv_screen_active(), name);
        return true;
    }
    if (strcmp(name, "main_details") == 0) {
        /* A long press on the first chart (its card holds the row with the point name) */
        hmi_open_page("main");
        pump(500);
        lv_obj_t *l = find_text(lv_screen_active(), "HOME");
        if (l) {
            lv_obj_send_event(lv_obj_get_parent(lv_obj_get_parent(l)), LV_EVENT_LONG_PRESSED, NULL);
        }
        pump(500);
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
    } else if (strcmp(name, "keypad_mm") == 0 || strcmp(name, "keypad_typed") == 0) {
        /* a Teaching position (4 decimals); keypad_typed: then 4 and 6 typed, which replace it */
        hmi_keypad("Start", "mm", 43.596, 0, 60, 4, keypad_cb, NULL);
        if (strcmp(name, "keypad_typed") == 0) {
            pump(100);
            click_text(lv_layer_top(), "4");
            pump(100);
            click_text(lv_layer_top(), "6");
        }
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
        if (scene(name)) {
            shot(dir, name);
            hmi_shell_set_rail(true); /* main_norail hid it */
            /* close a dialog the scene opened with its own button, so the page forgets it */
            if (!click_text(lv_layer_top(), "Cancel") && !click_text(lv_layer_top(), "Close")) {
                click_text(lv_layer_top(), "OK"); /* a message (main_start) */
            }
            pump(100);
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
