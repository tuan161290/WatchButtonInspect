/*
 * Operator panel (panel.h): buttons and sensor in, lamps, buzzer and solenoids out, on the IO board (STM32, Modbus RTU
 * over UART1; protocol in mb_master.c).
 *
 * The task runs on core 1 (CONFIG_PANEL_TASK_CORE, 2026-12-15), under the EtherCAT cycle: on core 0 a redraw of
 * Home held it off for 220 to 320 ms on the vertical machine, past the board's watchdog, which then switched every
 * output off. Its UART interrupt stays on core 0, where panel_start() installs the driver. What it shares with the
 * tasks of core 0 is under s_mux, which only ever guards a copy: no log, no UART, no wait inside. The task writes
 * no flash, allocates nothing and logs only events.
 */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "inspect.h"
#include "machine_alarm.h"
#include "machine_store.h"
#include "mb_master.h"
#include "panel.h"
#include "sdkconfig.h"
#if CONFIG_APP_ECAT_CONSOLE
#include "esp_console.h"
#endif

static const char *TAG = "panel";

#define POLL_MS       10
#define DEBOUNCE      3     /* equal samples in a row: 30 ms */
#define TWO_HAND_US   500000
#define FAST_BLINK_US 150000
#define TASK_STACK    4096
#define TASK_PRIO     5
#define GAP_WARN_US   60000 /* logged: a request this long after the one before (the board waits 200 ms) */

#if defined(CONFIG_SOEM_RT_CORE) && CONFIG_PANEL_TASK_CORE == CONFIG_SOEM_RT_CORE
_Static_assert(TASK_PRIO < CONFIG_SOEM_RT_TASK_PRIO, "on the EtherCAT core the panel task stays below the cycle");
#endif

#define IOB_PORT      ((uart_port_t)BOARD_IOB_UART_PORT)
#define IOB_ID        CONFIG_PANEL_IOB_SLAVE_ID
#define IOB_READ_N    5 /* INPUTS, WDT_TRIPS, VERSION, FRAMES, ERRORS */
#define IOB_RX_BUF    512
#define ALARM_CODE    "M201"

static const uint8_t s_in_ch[PANEL_IN_COUNT] = {
    BOARD_IOB_IN_EMG, BOARD_IOB_IN_START_L, BOARD_IOB_IN_START_R, BOARD_IOB_IN_STOP, BOARD_IOB_IN_RESET, BOARD_IOB_IN_WATCH,
};
static const uint8_t s_out_ch[PANEL_OUT_COUNT] = {
    BOARD_IOB_OUT_OK, BOARD_IOB_OUT_NG, BOARD_IOB_OUT_START_LAMP, BOARD_IOB_OUT_STOP_LAMP, BOARD_IOB_OUT_RESET_LAMP,
    BOARD_IOB_OUT_BUZZER, BOARD_IOB_OUT_CLAMP, BOARD_IOB_OUT_FIX,
};

#define CFG_KEY     "panel_cfg"
#define CFG_VERSION 1
typedef struct {
    uint16_t version;
    uint8_t stop_nc, use_watch, buzzer, reserved[3];
} cfg_blob_t;

/* Under s_mux: Settings and 'mio' write it on core 0, the panel task reads it on core 1. */
static panel_cfg_t s_cfg = {.stop_nc = true, .use_watch = true, .buzzer = true};
static panel_cfg_t s_tcfg; /* panel task: s_cfg as at the start of this cycle */

/* NC contacts: open (no 24 V on the input) means active, so a broken wire stops the machine. */
static bool is_nc(const panel_cfg_t *c, int i)
{
    return i == PANEL_IN_EMG || (i == PANEL_IN_STOP && c->stop_nc);
}

/* Buzzer: `beeps` times on and off, `half_us` each, from `start`. */
static struct {
    int64_t start;
    int beeps;
    int64_t half_us;
} s_buz;

/* active, out, test_until, force and forced under s_mux (read or written from core 0 too); the rest is the panel
 * task's own. */
static struct {
    bool active[PANEL_IN_COUNT];
    uint8_t count[PANEL_IN_COUNT];
    bool out[PANEL_OUT_COUNT];
    int64_t pressed_at[2]; /* START left / right */
    bool armed;            /* both STARTs were released since the last two-hand start */
    int64_t test_until;
    bool force;            /* outputs follow forced[] (IO monitor) */
    bool forced[PANEL_OUT_COUNT];
} s_p;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_task;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static panel_link_t s_link = {.last_error = ""}; /* under s_mux; written by the panel task */
static uint8_t s_fails;                          /* failed requests in a row (panel task) */
static bool s_lost;                              /* M201 raised (panel task) */

/* Contact closed: 24 V on the input. With the board lost every input reads as open. */
static bool raw_closed(int i)
{
    return s_link.ok && ((s_link.inputs >> s_in_ch[i]) & 1);
}

/* Panel task */
static bool raw_active(int i)
{
    const bool closed = raw_closed(i);
    if (i == PANEL_IN_STOP && !s_link.ok) {
        return true; /* the board is lost: stopped, whatever the contact is */
    }
    return is_nc(&s_tcfg, i) ? !closed : closed;
}

/* Under s_mux; reaches the board with the next request. */
static void set_out(int o, bool on)
{
    s_p.out[o] = on;
}

/* ---- IO board link ---- */

/* One FC 23 request: write OUTPUTS and WDT_MS, read INPUTS..ERRORS into regs. */
static mbm_result_t iob_request(uint16_t outputs, uint16_t *regs)
{
    uint8_t req[32], rx[64];
    const uint16_t wr[2] = {outputs, CONFIG_PANEL_IOB_WDT_MS};
    const int n = mbm_req_rw_regs(req, IOB_ID, IOB_REG_INPUTS, IOB_READ_N, IOB_REG_OUTPUTS, 2, wr);
    uart_flush_input(IOB_PORT);
    if (uart_write_bytes(IOB_PORT, req, n) != n) {
        return MBM_ERR_TIMEOUT;
    }
    const int64_t end = esp_timer_get_time() + CONFIG_PANEL_IOB_TIMEOUT_MS * 1000LL;
    int len = 0;
    for (;;) {
        const int want = mbm_reply_len(rx, len);
        if (len >= want) {
            break;
        }
        if (want > (int)sizeof(rx)) {
            return MBM_ERR_FRAME;
        }
        const int64_t left_us = end - esp_timer_get_time();
        if (left_us <= 0) {
            return MBM_ERR_TIMEOUT;
        }
        const int got = uart_read_bytes(IOB_PORT, rx + len, want - len, pdMS_TO_TICKS((left_us + 999) / 1000) + 1);
        if (got < 0) {
            return MBM_ERR_TIMEOUT;
        }
        len += got;
    }
    return mbm_parse_regs(rx, len, IOB_ID, 23, IOB_READ_N, regs, NULL);
}

static void lost_alarm(bool active, const char *why)
{
    char src[64], cause[128];
    snprintf(src, sizeof(src), "IO board \xC2\xB7 Modbus address %d \xC2\xB7 UART1 GPIO%d/%d", IOB_ID,
             BOARD_IOB_TX_GPIO, BOARD_IOB_RX_GPIO);
    snprintf(cause, sizeof(cause), "No valid reply to %d requests in a row (%s). Every input reads as open: "
             "emergency stop.", CONFIG_PANEL_IOB_FAIL_LIMIT, why);
    const machine_alarm_spec_t spec = {
        .code = ALARM_CODE,
        .sev = MACHINE_ALARM_ERROR,
        .title = "IO board not answering",
        .source = src,
        .cause = cause,
        .remedy = "Check the IO board power and its TX, RX and GND wires to header JP1 (pins 21 and 19, TX to RX). "
                  "Then Reset and ORG. Console: 'mio'.",
    };
    machine_alarm_update(&spec, active);
}

/* Sends the outputs, reads the inputs; declares the board lost or back. */
static void link_cycle(void)
{
    uint16_t regs[IOB_READ_N];
    uint16_t out = 0;
    taskENTER_CRITICAL(&s_mux);
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        out |= s_p.out[o] ? (uint16_t)(1u << s_out_ch[o]) : 0;
    }
    taskEXIT_CRITICAL(&s_mux);
    const mbm_result_t r = iob_request(out, regs);
    if (r == MBM_OK) {
        s_fails = 0;
    } else if (s_fails < UINT8_MAX) {
        s_fails++;
    }
    const bool lost = s_fails >= CONFIG_PANEL_IOB_FAIL_LIMIT;
    taskENTER_CRITICAL(&s_mux);
    s_link.requests++;
    s_link.outputs = out;
    if (r == MBM_OK) {
        s_link.inputs = regs[0];
        s_link.wdt_trips = regs[1];
        s_link.version = regs[2];
        s_link.frames = regs[3];
        s_link.errors = regs[4];
        s_link.ok = true;
    } else {
        s_link.failures++;
        s_link.last_error = mbm_result_text(r);
        if (lost) {
            s_link.ok = false;
        }
    }
    if (lost && !s_lost) {
        s_link.losses++;
    }
    taskEXIT_CRITICAL(&s_mux);
    if (lost != s_lost) {
        static const char *why = ""; /* failure that lost the board, kept for the cleared alarm */
        s_lost = lost;
        if (lost) {
            why = mbm_result_text(r);
            ESP_LOGE(TAG, "IO board not answering (%s): every input reads as open, emergency stop", why);
        } else {
            ESP_LOGI(TAG, "IO board answers again");
        }
        lost_alarm(lost, why);
    }
}

static void beep(int beeps, int half_ms)
{
    s_buz.start = esp_timer_get_time();
    s_buz.beeps = beeps;
    s_buz.half_us = half_ms * 1000LL;
}

static void on_edge(int i, bool active)
{
    ESP_LOGI(TAG, "%s %s", panel_in_name(i), active ? (is_nc(&s_tcfg, i) ? "OPEN" : "on") : "off");
    if (i == PANEL_IN_EMG) {
        inspect_emergency(active);
    } else if (i == PANEL_IN_STOP && active) {
        s_buz.beeps = 0;
        inspect_view(&s_v);
        if (s_v.seq.busy) {
            inspect_stop();
        } else if (s_link.ok && inspect_hold(false) == ESP_OK && (s_v.seq.clamp || s_v.seq.fix)) {
            ESP_LOGI(TAG, "watch released");
        }
    } else if (i == PANEL_IN_RESET && active) {
        s_buz.beeps = 0;
        inspect_reset();
    } else if ((i == PANEL_IN_START_L || i == PANEL_IN_START_R) && active) {
        s_p.pressed_at[i - PANEL_IN_START_L] = esp_timer_get_time();
    }
}

/* The last refused start, read by the HMI (panel_last_refusal) */
static portMUX_TYPE s_ref_lock = portMUX_INITIALIZER_UNLOCKED;
static panel_refusal_t s_ref;

static void refused(panel_refused_t kind, inspect_err_t err, const char *why)
{
    taskENTER_CRITICAL(&s_ref_lock);
    s_ref.seq++;
    s_ref.kind = (uint8_t)kind;
    s_ref.err = (uint8_t)err;
    strlcpy(s_ref.why, why ? why : "", sizeof(s_ref.why));
    taskEXIT_CRITICAL(&s_ref_lock);
}

void panel_last_refusal(panel_refusal_t *out)
{
    taskENTER_CRITICAL(&s_ref_lock);
    *out = s_ref;
    taskEXIT_CRITICAL(&s_ref_lock);
}

static void two_hand(void)
{
    const bool a = s_p.active[PANEL_IN_START_L], b = s_p.active[PANEL_IN_START_R];
    if (!a && !b) {
        s_p.armed = true;
        return;
    }
    if (!(a && b) || !s_p.armed) {
        return;
    }
    s_p.armed = false; /* one try per press of both */
    const int64_t gap = llabs(s_p.pressed_at[0] - s_p.pressed_at[1]);
    if (gap > TWO_HAND_US) {
        ESP_LOGW(TAG, "two-hand start refused: %lld ms between the two START buttons (max %d)", gap / 1000,
                 TWO_HAND_US / 1000);
        refused(PANEL_REFUSED_TWO_HAND, INSPECT_ERR_NONE, NULL);
        return;
    }
    if (s_p.active[PANEL_IN_STOP] || s_p.active[PANEL_IN_EMG]) {
        ESP_LOGW(TAG, "start refused: STOP or EMG STOP is active%s", s_link.ok ? "" : " (IO board not answering)");
        refused(PANEL_REFUSED_STOP, INSPECT_ERR_NONE, NULL);
        return;
    }
    taskENTER_CRITICAL(&s_mux); /* the IO monitor sets it on core 0 */
    const bool forced = s_p.force;
    taskEXIT_CRITICAL(&s_mux);
    if (forced) {
        ESP_LOGW(TAG, "start refused: outputs are forced (IO monitor)");
        refused(PANEL_REFUSED_FORCED, INSPECT_ERR_NONE, NULL);
        return;
    }
    const inspect_request_t rq = {.run = INSPECT_RUN_CYCLE, .point = -1};
    const char *why = "";
    const inspect_err_t err = inspect_run(&rq, &why);
    if (err != INSPECT_ERR_NONE) {
        ESP_LOGW(TAG, "start refused: %s%s%s", inspect_err_text(err), *why ? ": " : "", why);
        refused(PANEL_REFUSED_RUN, err, why);
        beep(2, 80);
    } else {
        ESP_LOGI(TAG, "cycle started from the buttons");
    }
}

static void outputs(int64_t now)
{
    inspect_view(&s_v);
    const inspect_status_t *st = &s_v.seq;
    const bool running = st->busy && st->run == INSPECT_RUN_CYCLE;
    const bool error = st->state == INSPECT_ST_ERROR || s_v.emergency;
    const bool fast = (now / FAST_BLINK_US) % 2 == 0;
    /* What the buzzer says: the end of a cycle, or a new error (not one that was there at start-up) */
    static bool was_running, was_error = true;
    if (error && !was_error) {
        beep(5, 500);
    } else if (was_running && !st->busy && st->done && !st->test && st->verdict == INSPECT_V_OK) {
        beep(1, 150);
    } else if (was_running && !st->busy && st->done && !st->test && st->verdict == INSPECT_V_NG) {
        beep(3, 200);
    }
    was_running = running;
    was_error = error;
    const int64_t t = now - s_buz.start;
    const bool buzz = s_tcfg.buzzer && s_buz.beeps > 0 && t < 2 * s_buz.half_us * s_buz.beeps &&
                      (t / s_buz.half_us) % 2 == 0;

    bool want[PANEL_OUT_COUNT] = {
        [PANEL_OUT_OK] = !st->busy && !st->test && st->verdict == INSPECT_V_OK, /* a Test (Main) lights neither */
        [PANEL_OUT_NG] = !st->busy && !st->test && st->verdict == INSPECT_V_NG,
        [PANEL_OUT_START_LAMP] = running, /* no "ready" blinking (user, 2026-12-06) */
        [PANEL_OUT_STOP_LAMP] = error ? fast : !st->busy,
        [PANEL_OUT_RESET_LAMP] = error && !s_v.emergency && fast,
        [PANEL_OUT_BUZZER] = buzz,
        [PANEL_OUT_CLAMP] = st->clamp,
        [PANEL_OUT_FIX] = st->fix,
    };
    taskENTER_CRITICAL(&s_mux);
    if (now < s_p.test_until) { /* 64 bits, written by panel_lamp_test() on core 0 */
        for (int o = PANEL_OUT_OK; o <= PANEL_OUT_RESET_LAMP; o++) {
            want[o] = true;
        }
    }
    if (s_p.force && st->busy) {
        s_p.force = false; /* a run started (console): the machine owns the outputs again */
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        set_out(o, s_p.force ? s_p.forced[o] : want[o]);
    }
    taskEXIT_CRITICAL(&s_mux);
}

/* The settings for this cycle: Settings and 'mio' change s_cfg on core 0 at any time. */
static void cfg_take(void)
{
    taskENTER_CRITICAL(&s_mux);
    s_tcfg = s_cfg;
    taskEXIT_CRITICAL(&s_mux);
}

static void panel_task(void *arg)
{
    (void)arg;
    cfg_take();
    /* Give the board a few requests to answer, then start from the inputs as they are: an open
     * E-stop (or no board) at power-up is an emergency at once. */
    for (int k = 0; k < CONFIG_PANEL_IOB_FAIL_LIMIT && !s_link.ok; k++) {
        link_cycle();
        if (!s_link.ok) {
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        }
    }
    if (s_link.ok) {
        ESP_LOGI(TAG, "IO board firmware %u.%02u answers", s_link.version >> 8, s_link.version & 0xFF);
    }
    taskENTER_CRITICAL(&s_mux); /* panel_status() reads s_p.active on core 0 */
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        s_p.active[i] = raw_active(i);
    }
    taskEXIT_CRITICAL(&s_mux);
    s_p.armed = !s_p.active[PANEL_IN_START_L] && !s_p.active[PANEL_IN_START_R];
    inspect_emergency(s_p.active[PANEL_IN_EMG]);
    if (s_link.ok && (s_p.active[PANEL_IN_EMG] || s_p.active[PANEL_IN_STOP])) {
        const char *what = s_p.active[PANEL_IN_EMG] && s_p.active[PANEL_IN_STOP] ? "EMG STOP and STOP"
                           : s_p.active[PANEL_IN_EMG]                            ? "EMG STOP"
                                                                                 : "STOP";
        ESP_LOGW(TAG, "%s active at start-up (an NC contact that is not wired reads as open: EMG is IN%d, STOP IN%d; "
                 "'mio stop no' if STOP is a normally open button)", what, BOARD_IOB_IN_EMG, BOARD_IOB_IN_STOP);
    }
    TickType_t wake = xTaskGetTickCount();
    int64_t t_last = 0; /* end of the last request */
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));
        cfg_take();
        const int64_t t0 = esp_timer_get_time();
        outputs(t0);  /* the outputs as the machine wants them now ... */
        const int64_t t1 = esp_timer_get_time();
        link_cycle(); /* ... go out with this request, which brings the inputs */
        const int64_t t2 = esp_timer_get_time();
        if (t_last) {
            const uint32_t gap = (uint32_t)(t2 - t_last);
            taskENTER_CRITICAL(&s_mux);
            s_link.gap_max_us = gap > s_link.gap_max_us ? gap : s_link.gap_max_us;
            s_link.gaps_late += gap > GAP_WARN_US;
            taskEXIT_CRITICAL(&s_mux);
            if (gap > GAP_WARN_US) {
                ESP_LOGW(TAG, "%.1f ms between two requests (woken %.1f ms late, outputs %.1f ms, request %.1f ms)",
                         gap / 1000.0, (t0 - t_last) / 1000.0 - POLL_MS, (t1 - t0) / 1000.0, (t2 - t1) / 1000.0);
            }
        }
        t_last = t2;
        bool edge[PANEL_IN_COUNT] = {false};
        taskENTER_CRITICAL(&s_mux); /* panel_status() reads s_p.active on core 0 */
        for (int i = 0; i < PANEL_IN_COUNT; i++) {
            const bool raw = raw_active(i);
            if (raw == s_p.active[i]) {
                s_p.count[i] = 0;
            } else if (++s_p.count[i] >= DEBOUNCE) {
                s_p.count[i] = 0;
                s_p.active[i] = raw;
                edge[i] = true;
            }
        }
        taskEXIT_CRITICAL(&s_mux);
        for (int i = 0; i < PANEL_IN_COUNT; i++) { /* outside the lock: these log and take the inspection's lock */
            if (edge[i]) {
                on_edge(i, s_p.active[i]);
            }
        }
        inspect_watch_set(s_tcfg.use_watch, s_p.active[PANEL_IN_WATCH]);
        two_hand();
    }
}

/* ---- API ---- */

void panel_status(panel_status_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    memcpy(out->active, s_p.active, sizeof(out->active));
    memcpy(out->out, s_p.out, sizeof(out->out));
    out->force = s_p.force;
    out->link_ok = s_link.ok;
    const panel_cfg_t c = s_cfg;
    taskEXIT_CRITICAL(&s_mux);
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        out->closed[i] = out->link_ok && (is_nc(&c, i) ? !out->active[i] : out->active[i]);
    }
}

void panel_link(panel_link_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    *out = s_link;
    taskEXIT_CRITICAL(&s_mux);
}

esp_err_t panel_force_mode(bool on)
{
    if (on) {
        static EXT_RAM_BSS_ATTR inspect_view_t v; /* s_v belongs to the panel task */
        inspect_view(&v);
        if (v.seq.busy) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    taskENTER_CRITICAL(&s_mux);
    if (on && !s_p.force) {
        memcpy(s_p.forced, s_p.out, sizeof(s_p.forced)); /* nothing jumps when it starts */
    }
    s_p.force = on;
    taskEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "force mode %s", on ? "on: outputs follow the IO monitor" : "off");
    return ESP_OK;
}

esp_err_t panel_force_set(panel_out_t o, bool on)
{
    if (o >= PANEL_OUT_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = ESP_OK;
    taskENTER_CRITICAL(&s_mux);
    if (s_p.force) {
        s_p.forced[o] = on;
    } else {
        err = ESP_ERR_INVALID_STATE;
    }
    taskEXIT_CRITICAL(&s_mux);
    return err;
}

panel_io_info_t panel_in_info(panel_in_t i)
{
    panel_cfg_t c;
    panel_cfg_get(&c);
    return i < PANEL_IN_COUNT ? (panel_io_info_t){.ch = s_in_ch[i], .nc = is_nc(&c, i)} : (panel_io_info_t){.ch = -1};
}

panel_io_info_t panel_out_info(panel_out_t o)
{
    /* No lock: the channels are a constant table on this machine */
    return o < PANEL_OUT_COUNT ? (panel_io_info_t){.ch = s_out_ch[o]} : (panel_io_info_t){.ch = -1};
}

void panel_cfg_get(panel_cfg_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    *out = s_cfg;
    taskEXIT_CRITICAL(&s_mux);
}

esp_err_t panel_cfg_set(const panel_cfg_t *cfg)
{
    static EXT_RAM_BSS_ATTR inspect_view_t v;
    inspect_view(&v);
    if (v.seq.busy) {
        return ESP_ERR_INVALID_STATE;
    }
    taskENTER_CRITICAL(&s_mux); /* the panel task reads it on the other core */
    s_cfg = *cfg;
    taskEXIT_CRITICAL(&s_mux);
    const cfg_blob_t b = {.version = CFG_VERSION, .stop_nc = cfg->stop_nc, .use_watch = cfg->use_watch, .buzzer = cfg->buzzer};
    return machine_store_save(CFG_KEY, &b, sizeof(b)); /* in the caller's task, never in the panel task */
}

void panel_lamp_test(unsigned ms)
{
    const int64_t until = esp_timer_get_time() + (int64_t)ms * 1000;
    taskENTER_CRITICAL(&s_mux); /* 64 bits, read by the panel task on the other core */
    s_p.test_until = until;
    taskEXIT_CRITICAL(&s_mux);
}

const char *panel_in_name(panel_in_t i)
{
    static const char *const n[PANEL_IN_COUNT] = {"EMG", "START left", "START right", "STOP", "RESET", "WATCH"};
    return i < PANEL_IN_COUNT ? n[i] : "?";
}

const char *panel_out_name(panel_out_t o)
{
    static const char *const n[PANEL_OUT_COUNT] = {"OK lamp", "NG lamp", "START lamp", "STOP lamp", "RESET lamp", "BUZZER", "CLAMP", "FIX"};
    return o < PANEL_OUT_COUNT ? n[o] : "?";
}

/* ---- Console: 'mio' (app_core already has 'panel', for the LCD type) ---- */

#if CONFIG_APP_ECAT_CONSOLE
static int cmd_mio(int argc, char **argv)
{
    if (argc == 3 && strcmp(argv[1], "lamps") == 0) {
        const int s = atoi(argv[2]);
        panel_lamp_test(s > 0 && s <= 60 ? (unsigned)s * 1000 : 3000);
        printf("All lamps on.\n");
        return 0;
    }
    panel_cfg_t c;
    panel_cfg_get(&c);
    bool *set = NULL;
    if (argc == 3) {
        const bool on = strcmp(argv[2], "on") == 0, off = strcmp(argv[2], "off") == 0;
        if (strcmp(argv[1], "stop") == 0 && (strcmp(argv[2], "nc") == 0 || strcmp(argv[2], "no") == 0)) {
            c.stop_nc = argv[2][1] == 'c';
            set = &c.stop_nc;
        } else if (strcmp(argv[1], "watch") == 0 && (on || off)) {
            c.use_watch = on;
            set = &c.use_watch;
        } else if (strcmp(argv[1], "buzzer") == 0 && (on || off)) {
            c.buzzer = on;
            set = &c.buzzer;
        }
    }
    if (set) {
        const esp_err_t err = panel_cfg_set(&c);
        printf("%s\n", err == ESP_OK ? "Stored." : err == ESP_ERR_INVALID_STATE ? "Not while a run is in progress." : "Not stored.");
        return err == ESP_OK ? 0 : 1;
    }
    if (argc != 1) {
        printf("Use: mio | mio lamps <s> | mio stop nc|no | mio watch on|off | mio buzzer on|off (hold the watch: insp hold)\n");
        return 1;
    }
    panel_status_t p;
    panel_link_t l;
    panel_status(&p);
    taskENTER_CRITICAL(&s_mux);
    l = s_link;
    s_link.gap_max_us = 0; /* each 'mio' starts a new window for the longest gap */
    taskEXIT_CRITICAL(&s_mux);
    printf("IO board: %s, Modbus address %d, UART1 TX GPIO%d RX GPIO%d, %d baud\n",
           l.ok ? "answering" : "NOT ANSWERING", IOB_ID, BOARD_IOB_TX_GPIO, BOARD_IOB_RX_GPIO, CONFIG_PANEL_IOB_BAUD);
    printf("  this side: %" PRIu32 " requests, %" PRIu32 " failed%s%s%s, lost %" PRIu32 " times\n", l.requests,
           l.failures, *l.last_error ? " (last: " : "", l.last_error, *l.last_error ? ")" : "", l.losses);
    printf("  timing: task on core %d, a request every %d ms; longest gap %.1f ms since the last 'mio' (the board "
           "switches its outputs off at %d ms); %" PRIu32 " gaps over %d ms since start-up\n", CONFIG_PANEL_TASK_CORE,
           POLL_MS, l.gap_max_us / 1000.0, CONFIG_PANEL_IOB_WDT_MS, l.gaps_late, GAP_WARN_US / 1000);
    if (l.version) {
        printf("  board: firmware %u.%02u, %u requests received, %u dropped, watchdog tripped %u times\n",
               l.version >> 8, l.version & 0xFF, l.frames, l.errors, l.wdt_trips);
    }
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        printf("  in  IN%-2d  %-12s %s\n", s_in_ch[i], panel_in_name(i),
               p.active[i] ? (is_nc(&c, i) ? "OPEN" : "ON") : (is_nc(&c, i) ? "closed" : "-"));
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        printf("  out OUT%-2d %-12s %s\n", s_out_ch[o], panel_out_name(o), p.out[o] ? "ON" : "off");
    }
    printf("  STOP is %s, watch sensor %s, buzzer %s\n  all inputs  IN15..0:  ", c.stop_nc ? "NC" : "NO",
           c.use_watch ? "needed for a start" : "not used", c.buzzer ? "on" : "off");
    for (int b = IOB_BITS - 1; b >= 0; b--) {
        printf("%d%s", (l.inputs >> b) & 1, b % 4 == 0 && b ? " " : "");
    }
    printf("%s\n  all outputs OUT15..0: ", l.ok ? "" : " (old)");
    for (int b = IOB_BITS - 1; b >= 0; b--) {
        printf("%d%s", (l.outputs >> b) & 1, b % 4 == 0 && b ? " " : "");
    }
    printf("\n");
    return 0;
}

static void console_register(void)
{
    static const esp_console_cmd_t cmd = {
        .command = "mio",
        .help = "Machine IO (operator panel on the IO board): link, buttons and outputs; 'mio lamps 5' lights "
                "every lamp 5 s; 'mio stop|watch|buzzer' settings",
        .func = cmd_mio,
    };
    (void)esp_console_cmd_register(&cmd);
}
#endif

esp_err_t panel_start(void)
{
    ESP_RETURN_ON_FALSE(s_task == NULL, ESP_ERR_INVALID_STATE, TAG, "already started");
    cfg_blob_t b;
    panel_cfg_t c;
    panel_cfg_get(&c);
    if (machine_store_load(CFG_KEY, &b, sizeof(b)) == ESP_OK && b.version == CFG_VERSION) {
        c = (panel_cfg_t){.stop_nc = b.stop_nc, .use_watch = b.use_watch, .buzzer = b.buzzer};
        taskENTER_CRITICAL(&s_mux);
        s_cfg = c;
        taskEXIT_CRITICAL(&s_mux);
    }
    const uart_config_t cfg = {
        .baud_rate = CONFIG_PANEL_IOB_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(IOB_PORT, IOB_RX_BUF, 0, 0, NULL, 0), TAG, "UART driver");
    ESP_RETURN_ON_ERROR(uart_param_config(IOB_PORT, &cfg), TAG, "UART config");
    ESP_RETURN_ON_ERROR(uart_set_pin(IOB_PORT, BOARD_IOB_TX_GPIO, BOARD_IOB_RX_GPIO, UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE), TAG, "UART pins");
    /* RX idles high with the IO board unplugged too: the JC1060 has no pull-up on GPIO32 (the
     * DEV-KIT had R50/R49). */
    ESP_RETURN_ON_ERROR(gpio_set_pull_mode(BOARD_IOB_RX_GPIO, GPIO_PULLUP_ONLY), TAG, "RX pull-up");
    /* Hand received bytes over after 2 idle character times, not the default 10: the reply is
     * read about 0.2 ms after its last byte. */
    ESP_RETURN_ON_ERROR(uart_set_rx_timeout(IOB_PORT, 2), TAG, "UART rx timeout");
    /* The driver is installed above, on this core (0): its interrupt stays here, away from the EtherCAT cycle,
     * whatever core the task below runs on. */
    if (xTaskCreatePinnedToCore(panel_task, "panel", TASK_STACK, NULL, TASK_PRIO, &s_task, CONFIG_PANEL_TASK_CORE) !=
        pdPASS) {
        return ESP_ERR_NO_MEM;
    }
#if CONFIG_APP_ECAT_CONSOLE
    console_register();
#endif
    ESP_LOGI(TAG, "IO board: Modbus address %d on UART1 (TX GPIO%d, RX GPIO%d, %d baud), task on core %d; STOP %s, "
             "watch sensor %s", IOB_ID, BOARD_IOB_TX_GPIO, BOARD_IOB_RX_GPIO, CONFIG_PANEL_IOB_BAUD,
             CONFIG_PANEL_TASK_CORE, c.stop_nc ? "NC" : "NO", c.use_watch ? "used" : "not used");
    return ESP_OK;
}
