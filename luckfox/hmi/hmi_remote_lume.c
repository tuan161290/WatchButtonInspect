/*
 * What the remote screen (VNC, luckfox/port/vnc_lume.c) may not do, and the badge that shows a viewer is connected.
 *
 * Whoever sits at the PC does not see whether somebody has a hand in the machine. So whatever moves it, or arms it, is
 * refused when the last press on the screen came from the viewer (lume_vnc_remote_press()): start, homing, tests, reset,
 * AUTO, jog, moves, servo on and off, holding the phone, forced outputs, the brake, and the settings of the STOP button
 * and the phone sensor. STOP always works, and so do looking, the recipes and the other settings.
 *
 * The lock can be opened (user, 2026-12-29: works from a PC right beside the machine): by a tap on the badge at the machine
 * itself, never from the viewer, so somebody stands there. It holds for that connection only and closes when the
 * viewer goes, after UNLOCK_IDLE_MS without a press from it, on the emergency stop, and by another tap on the badge.
 * Or for good ("Always", user 2026-12-29: every connection may, without asking again): kept in the machine store, over a
 * restart too, until a tap on the badge ends it. The emergency stop still locks: until RESET at the machine.
 * Never from the viewer, unlocked or not: a jog that runs while the button is held (with the network gone the button
 * would count as held for up to 11 s: steps only), forced outputs, the brake, and the settings of STOP and the phone sensor.
 *
 * The refusal sits in front of the functions the pages call, not in the pages: the linker sends every call of
 * inspect_run() to __wrap_inspect_run() below, and __real_inspect_run() is the function itself (--wrap, luckfox/CMakeLists.txt).
 * Calls from other threads - the buttons of the machine, the console - pass. A new function that moves
 * the machine needs its line here and there. ecat_axis_command() is the way of all axis commands of the HMI.
 *
 * The page that was refused would give a reason of its own ("the machine is running"): its message is dropped,
 * and a note at the top says the real one for NOTE_MS. It is no dialog: that would lie over STOP on the machine.
 */

#include <arpa/inet.h>
#include <stdio.h>
#include "ecat_axis.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "machine_store.h"
#include "panel.h"
#include "vnc_lume.h"

#define BADGE_X    HMI_S(246) /* over the name of the machine: "START locked" beside it must stay in sight */
#define BADGE_W    HMI_S(174) /* at least: as wide as the name */
#define NOTE_MS    5000
#define UNLOCK_IDLE_MS (10 * 60 * 1000)
#define REMOTE_WHY "Only at the machine: not from the remote screen"
#define NOTE_LOCKED "Locked: somebody may have a hand in the machine.\nTo unlock, tap \"Remote\" on the machine's own screen."
#define NOTE_EMG    "Emergency stop: press RESET at the machine first."
#define KEEP_KEY    "rc_keep" /* 1: every viewer may work the machine */
#define NOTE_HERE   "Unlock it on the machine's own screen,\nnot from the PC."
#define NOTE_STEP   "From the PC the axes jog in steps only.\nChoose a step first."
#define NOTE_NEVER  "This one only on the machine's own screen."

static const char *TAG = "remote";

inspect_err_t __real_inspect_run(const inspect_request_t *rq, const char **why);
void __real_inspect_reset(void);
esp_err_t __real_inspect_hold(bool on);
esp_err_t __real_inspect_valve(bool fix, bool on);
inspect_err_t __real_inspect_auto_set(bool on, const char **why);
bool __real_ecat_axis_command(const ecat_axis_cmd_t *cmd);
esp_err_t __real_panel_force_mode(bool on);
esp_err_t __real_panel_force_set(panel_out_t o, bool on);
esp_err_t __real_panel_force_ch(int ch, bool on);
esp_err_t __real_panel_brake_hold(const char **why);
esp_err_t __real_panel_cfg_set(const panel_cfg_t *cfg);
const char *__real_hmi_axis_refusal(uint8_t code, int8_t dir);
void __real_hmi_confirm(const char *title, const char *body, const char *ok_text, bool danger, hmi_confirm_cb_t cb,
                        void *user);
void __real_hmi_strip_say(hmi_strip_t *s, const char *text, bool bad);

/* LVGL thread only */
static lv_obj_t *s_badge, *s_note;
static uint32_t s_note_at;
static bool s_mute;     /* until the callback of the page is through */
static uint32_t s_open;    /* the connection that may work the machine (lume_vnc_session()), 0: none */
static uint32_t s_asked;   /* the connection the question is about */
static uint32_t s_used, s_used_at; /* its last press */
static bool s_keep;        /* "Always": every connection may */
static bool s_held;        /* not since the emergency stop, until RESET at the machine */
static lv_obj_t *s_ask;    /* the question */
static uint32_t s_said; /* the press the note was shown for: a button held asks ten times a second */

static void unmute_cb(void *arg)
{
    (void)arg;
    s_mute = false;
}

/* If the last press was the viewer's: say `note` and return true */
static bool refuse(const char *note)
{
    const uint32_t press = lume_vnc_remote_press();
    if (press == 0) {
        return false;
    }
    if (press != s_said) {
        s_said = press;
        s_mute = lv_async_call(unmute_cb, NULL) == LV_RESULT_OK;
        s_note_at = lv_tick_get();
        lv_label_set_text(s_note, note);
        lv_obj_set_hidden(s_note, false);
        ESP_LOGI(TAG, "refused: only at the machine");
    }
    return true;
}

static bool unlocked(void)
{
    return s_open != 0 && s_open == lume_vnc_session();
}

/* What the lock covers */
static bool refused(void)
{
    return !unlocked() && refuse(s_keep && s_held ? NOTE_EMG : NOTE_LOCKED);
}

/* What stays at the machine even then */
static bool refused_always(void)
{
    return refuse(unlocked() ? NOTE_NEVER : NOTE_LOCKED);
}

/* Is a page about to give its own reason for what was refused here? */
static bool muted(void)
{
    return s_mute && lume_vnc_remote_press() != 0;
}

static bool harmless(uint8_t code, int8_t dir)
{
    return code == ECAT_AXIS_STOP || code == ECAT_AXIS_QUICK_STOP || code == ECAT_AXIS_SET_SCALE ||
           (code == ECAT_AXIS_JOG && dir == 0);
}

static bool axis_refused(uint8_t code, int8_t dir)
{
    if (harmless(code, dir)) {
        return false;
    }
    return code == ECAT_AXIS_JOG && unlocked() ? refuse(NOTE_STEP) : refused();
}

inspect_err_t __wrap_inspect_run(const inspect_request_t *rq, const char **why)
{
    if (refused()) {
        if (why) {
            *why = REMOTE_WHY;
        }
        return INSPECT_ERR_BUSY;
    }
    return __real_inspect_run(rq, why);
}

void __wrap_inspect_reset(void)
{
    if (!refused()) {
        __real_inspect_reset();
    }
}

esp_err_t __wrap_inspect_hold(bool on)
{
    return refused() ? ESP_ERR_INVALID_STATE : __real_inspect_hold(on);
}

esp_err_t __wrap_inspect_valve(bool fix, bool on)
{
    return refused() ? ESP_ERR_INVALID_STATE : __real_inspect_valve(fix, on);
}

/* To MANUAL locks START: that may be done from anywhere. */
inspect_err_t __wrap_inspect_auto_set(bool on, const char **why)
{
    if (on && refused()) {
        if (why) {
            *why = REMOTE_WHY;
        }
        return INSPECT_ERR_BUSY;
    }
    return __real_inspect_auto_set(on, why);
}

bool __wrap_ecat_axis_command(const ecat_axis_cmd_t *cmd)
{
    if (cmd && axis_refused(cmd->code, cmd->dir)) {
        return false;
    }
    return __real_ecat_axis_command(cmd);
}

/* The pages ask this first, and "Servo On" then does not start trying */
const char *__wrap_hmi_axis_refusal(uint8_t code, int8_t dir)
{
    return axis_refused(code, dir) ? REMOTE_WHY : __real_hmi_axis_refusal(code, dir);
}

esp_err_t __wrap_panel_force_mode(bool on)
{
    return on && refused_always() ? ESP_ERR_INVALID_STATE : __real_panel_force_mode(on);
}

esp_err_t __wrap_panel_force_set(panel_out_t o, bool on)
{
    return refused_always() ? ESP_ERR_INVALID_STATE : __real_panel_force_set(o, on);
}

esp_err_t __wrap_panel_force_ch(int ch, bool on)
{
    return refused_always() ? ESP_ERR_INVALID_STATE : __real_panel_force_ch(ch, on);
}

esp_err_t __wrap_panel_brake_hold(const char **why)
{
    if (refused_always()) {
        if (why) {
            *why = REMOTE_WHY;
        }
        return ESP_ERR_INVALID_STATE;
    }
    return __real_panel_brake_hold(why);
}

esp_err_t __wrap_panel_cfg_set(const panel_cfg_t *cfg)
{
    return refused_always() ? ESP_ERR_INVALID_STATE : __real_panel_cfg_set(cfg);
}

void __wrap_hmi_confirm(const char *title, const char *body, const char *ok_text, bool danger, hmi_confirm_cb_t cb,
                        void *user)
{
    if (cb || !muted()) {
        __real_hmi_confirm(title, body, ok_text, danger, cb, user);
    }
}

void __wrap_hmi_strip_say(hmi_strip_t *s, const char *text, bool bad)
{
    if (!muted()) {
        __real_hmi_strip_say(s, text, bad);
    }
}

/* ---- Settings > About ---- */

void hmi_net_text(char *t, size_t len)
{
    const uint32_t ip = lume_vnc_address();
    char a[40] = "No address: needs a router (DHCP)";
    if (ip) {
        inet_ntop(AF_INET, &ip, a, sizeof(a));
    }
    snprintf(t, len, "%s \xC2\xB7 remote screen %s", a, lume_vnc_on() ? "on" : "off");
}

/* ---- The badge in the title bar and the note below it, on every page and above every dialog ---- */

static void lock_again(const char *why)
{
    s_open = 0;
    ESP_LOGW(TAG, "locked again: %s", why);
}

static void keep_set(bool on)
{
    const uint8_t v = on;
    s_keep = on;
    if (machine_store_save(KEEP_KEY, &v, sizeof(v)) != ESP_OK) {
        ESP_LOGE(TAG, "\"Always\" not stored: %d until the next start", on);
    }
}

static void open_for(uint32_t session)
{
    s_open = session;
    s_used = 0;
    s_used_at = lv_tick_get();
}

enum { ASK_CANCEL, ASK_NOW, ASK_ALWAYS };

static void ask_cb(lv_event_t *e)
{
    const int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (act != ASK_CANCEL && refuse(NOTE_HERE)) { /* the question is asked at the machine, but the viewer sees it too */
        return;
    }
    if (s_ask) {
        lv_obj_delete_async(s_ask);
        s_ask = NULL;
    }
    if (act == ASK_CANCEL) {
        return;
    }
    if (act == ASK_ALWAYS) {
        keep_set(true);
    }
    s_held = false;
    if (s_asked != 0 && s_asked == lume_vnc_session()) {
        open_for(s_asked);
        ESP_LOGW(TAG, "unlocked at the machine: the viewer may work it%s", act == ASK_ALWAYS ? ", always" : "");
    }
}

static void ask_button(lv_obj_t *foot, const char *text, int act, uint32_t bg, uint32_t color)
{
    lv_obj_t *b = hmi_filled_button(foot, HMI_BTN_H, bg, HMI_S(6));
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, 1);
    hmi_label(b, text, HMI_FS_TEXT, HMI_SEMIBOLD, color);
    lv_obj_add_event_cb(b, ask_cb, LV_EVENT_CLICKED, (void *)(intptr_t)act);
}

static void ask_line(lv_obj_t *card, const char *text, int32_t size, int weight)
{
    lv_obj_t *l = hmi_label(card, text, size, weight, HMI_TEXT);
    lv_obj_set_width(l, LV_PCT(100));
}

static void ask_open(void)
{
    lv_obj_t *card, *foot;
    if (s_ask) {
        return;
    }
    ESP_LOGI(TAG, "asked: Let the PC run the machine?");
    s_ask = hmi_dialog(HMI_S(620), 0, &card, &foot);
    ask_line(card, "Let the PC run the machine?", HMI_FS_VALUE, HMI_SEMIBOLD);
    ask_line(card, "START, INIT, ORG, RESET, servos, clamps, tests and jog in steps then work from the PC too. "
             "Before START from the PC, make sure nobody has a hand in the machine.", HMI_FS_TEXT, HMI_REGULAR);
    ask_line(card, "Always: every time a PC connects, without asking again.\n"
             "This time: until the PC disconnects, or 10 minutes without a tap from it.", HMI_FS_TEXT, HMI_REGULAR);
    ask_line(card, "The emergency stop locks it, until RESET is pressed at the machine. A tap on \"PC control ON\" "
             "ends both.", HMI_FS_TEXT, HMI_REGULAR);
    ask_button(foot, "Always", ASK_ALWAYS, HMI_ACCENT, HMI_WHITE);
    ask_button(foot, "This time", ASK_NOW, HMI_CRITICAL, HMI_WHITE);
    ask_button(foot, "Cancel", ASK_CANCEL, HMI_WHITE, HMI_TEXT);
}

static void badge_tap_cb(lv_event_t *e)
{
    (void)e;
    if (unlocked()) { /* from either side */
        lock_again("tapped");
        if (s_keep) {
            keep_set(false);
        }
        return;
    }
    if (refuse(NOTE_HERE)) {
        return;
    }
    s_asked = lume_vnc_session();
    if (s_asked != 0) {
        ask_open();
    }
}

static void unlock_follow(void)
{
    static inspect_view_t v; /* LVGL thread only */
    if (s_open == 0 && !s_keep) {
        return;
    }
    inspect_view(&v);
    if (s_keep) {
        const uint32_t session = lume_vnc_session();
        if (v.emergency) {
            s_held = true;
        } else if (s_held && !(v.seq.state == INSPECT_ST_ERROR && v.seq.error == INSPECT_ERR_EMERGENCY)) {
            s_held = false; /* RESET was pressed: at the machine, the viewer is locked out */
        }
        if (!s_held && session != 0 && s_open != session) {
            open_for(session);
            ESP_LOGW(TAG, "open for this viewer: always");
        }
    }
    if (s_open == 0) {
        return;
    }
    const uint32_t press = lume_vnc_remote_press();
    if (press != 0 && press != s_used) {
        s_used = press;
        s_used_at = lv_tick_get();
    }
    if (!unlocked()) {
        lock_again("the viewer is gone");
    } else if (v.emergency) {
        lock_again("emergency stop");
    } else if (!s_keep && lv_tick_elaps(s_used_at) >= UNLOCK_IDLE_MS) {
        lock_again("not used");
    }
}

static void badge_cb(lv_timer_t *t)
{
    (void)t;
    unlock_follow();
    if (!lv_obj_is_hidden(s_note) && lv_tick_elaps(s_note_at) >= NOTE_MS) {
        lv_obj_set_hidden(s_note, true);
    }
    static uint32_t shown;
    static bool shown_open;
    const uint32_t peer = lume_vnc_peer();
    const bool open = unlocked();
    if (peer == shown && open == shown_open) {
        return;
    }
    shown = peer;
    shown_open = open;
    if (peer) {
        char ip[INET_ADDRSTRLEN] = "", text[48];
        inet_ntop(AF_INET, &peer, ip, sizeof(ip));
        snprintf(text, sizeof(text), open ? "PC control ON" : "Remote: %s", ip); /* short: "START locked" is beside it */
        lv_label_set_text(s_badge, text);
        lv_obj_set_style_bg_color(s_badge, HMI_C(open ? HMI_CAUTION : HMI_ACCENT), 0);
    }
    lv_obj_set_hidden(s_badge, peer == 0);
}

void hmi_remote_start(void)
{
    uint8_t keep = 0;
    lvgl_port_lock(0);
    s_keep = machine_store_load(KEEP_KEY, &keep, sizeof(keep)) == ESP_OK && keep == 1;
    s_badge = hmi_label(lv_layer_sys(), "", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_set_style_bg_color(s_badge, HMI_C(HMI_ACCENT), 0);
    lv_obj_set_style_bg_opa(s_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_badge, HMI_S(6), 0);
    lv_obj_set_style_pad_hor(s_badge, HMI_S(8), 0);
    lv_obj_set_style_pad_ver(s_badge, HMI_S(4), 0);
    lv_obj_set_style_min_width(s_badge, BADGE_W, 0);
    lv_obj_set_style_text_align(s_badge, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(s_badge, LV_ALIGN_TOP_LEFT, BADGE_X, HMI_S(9));
    lv_obj_set_clickable(s_badge, true);
    lv_obj_set_ext_click_area(s_badge, HMI_S(8));
    lv_obj_add_event_cb(s_badge, badge_tap_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_set_hidden(s_badge, true);

    s_note = hmi_label(lv_layer_sys(), NOTE_LOCKED, HMI_FS_TEXT, HMI_SEMIBOLD, HMI_CAUTION);
    lv_obj_set_style_text_align(s_note, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_bg_color(s_note, HMI_C(HMI_CAUTION_BG), 0);
    lv_obj_set_style_bg_opa(s_note, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_note, HMI_C(HMI_CAUTION), 0);
    lv_obj_set_style_border_width(s_note, HMI_S(2), 0);
    lv_obj_set_style_radius(s_note, HMI_S(8), 0);
    lv_obj_set_style_pad_all(s_note, HMI_S(12), 0);
    lv_obj_align(s_note, LV_ALIGN_TOP_MID, 0, HMI_TITLE_H + HMI_S(6));
    lv_obj_set_hidden(s_note, true);
    lv_timer_create(badge_cb, 500, NULL);
    lvgl_port_unlock();
}
