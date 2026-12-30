/*
 * Operator panel (panel.h): buttons and sensor in, lamps, buzzer, solenoids and the brake relay out, on the IO
 * board (STM32, Modbus RTU over UART1; protocol in mb_master.c).
 *
 * The task runs on core 1 (CONFIG_PANEL_TASK_CORE, 2026-12-15), under the EtherCAT cycle: on core 0 a redraw
 * of Home held it off for 220 to 320 ms, past the board's watchdog, which then switched every output off
 * (the menu button, logs/bam_menu_20261214.txt and truoc_sua_nhan1_20261215.txt). Its UART interrupt stays
 * on core 0, where panel_start() installs the driver. Data it shares with the other tasks is under s_mux.
 */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "ecat_axis.h"
#include "esp_check.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "inspect.h"
#include "machine_alarm.h"
#include "machine_lock.h"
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

/* It takes the locks of inspect.c and machine_alarm.c: above their ceiling, a wait for one would lend its
 * priority to the LVGL task, which would keep it to the end of a redraw (machine_lock.h). */
_Static_assert(TASK_PRIO <= MACHINE_LOCK_CEIL, "the panel task takes machine locks: at most MACHINE_LOCK_CEIL");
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
    BOARD_IOB_IN_B1, BOARD_IOB_IN_B2, BOARD_IOB_IN_B3, BOARD_IOB_IN_B4,
};
/* Channels of the fixed outputs (lamps, buzzer); CLAMP and FIX come from the settings, BRAKE from
 * Kconfig (out_ch()) */
static const uint8_t s_out_fixed[PANEL_OUT_CLAMP] = {
    BOARD_IOB_OUT_OK, BOARD_IOB_OUT_NG, BOARD_IOB_OUT_START_LAMP, BOARD_IOB_OUT_STOP_LAMP, BOARD_IOB_OUT_START_R_LAMP,
    BOARD_IOB_OUT_BUZZER,
};
#define HAS_BRAKE (CONFIG_PANEL_BRAKE_OUT >= 0)

/* The solenoids of the first machine: CLAMP OUT12, FIX OUT14. On the second OUT14 is the brake and
 * the FIX solenoid is on OUT12, without a CLAMP (user, 2026-12-09: 'mio clamp none', 'mio fix 12'). */
#define CLAMP_DEFAULT (CONFIG_PANEL_BRAKE_OUT == BOARD_IOB_OUT_CLAMP ? -1 : BOARD_IOB_OUT_CLAMP)
#define FIX_DEFAULT   (CONFIG_PANEL_BRAKE_OUT == BOARD_IOB_OUT_FIX ? -1 : BOARD_IOB_OUT_FIX)

#define CFG_KEY     "panel_cfg"
#define CFG_VERSION 4 /* 4: clamp_sw; 3: clamp_ch; 2: fix_ch (version 1 had fixed CLAMP and FIX channels) */
typedef struct {
    uint16_t version;
    uint8_t stop_nc, use_watch, buzzer;
    int8_t fix_ch;
    int8_t clamp_ch; /* version 3; a reserved 0 before */
    uint8_t clamp_sw; /* version 4; a reserved 0 before */
} cfg_blob_t;

static panel_cfg_t s_cfg = {
    .stop_nc = true, .use_watch = true, .buzzer = true, .fix_ch = FIX_DEFAULT, .clamp_ch = CLAMP_DEFAULT,
    .clamp_sw = true};

/* IO board channel of an output, -1 if not wired */
static int out_ch(int o)
{
    if (o == PANEL_OUT_CLAMP) {
        return s_cfg.clamp_ch;
    }
    if (o == PANEL_OUT_FIX) {
        return s_cfg.fix_ch;
    }
    if (o == PANEL_OUT_BRAKE) {
        return CONFIG_PANEL_BRAKE_OUT;
    }
    return o >= 0 && o < PANEL_OUT_CLAMP ? s_out_fixed[o] : -1;
}

/* NC contacts: open (no 24 V on the input) means active, so a broken wire stops the machine. */
static bool is_nc(int i)
{
    return i == PANEL_IN_EMG || (i == PANEL_IN_STOP && s_cfg.stop_nc);
}

/* Buzzer: `beeps` times on and off, `half_us` each, from `start`. */
static struct {
    int64_t start;
    int beeps;
    int64_t half_us;
} s_buz;

static struct {
    bool active[PANEL_IN_COUNT];
    uint8_t count[PANEL_IN_COUNT];
    bool out[PANEL_OUT_COUNT];
    int64_t pressed_at[2]; /* START left / right */
    bool armed;            /* both STARTs were released since the last two-hand start */
    int64_t test_until;
    bool force;            /* outputs follow forced[] (IO monitor) */
    bool forced[PANEL_OUT_COUNT];
    uint16_t forced_spare; /* the same for the OUT terminals nothing uses, bit n = OUTn */
} s_p;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_task;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static panel_link_t s_link = {.last_error = ""}; /* under s_mux; written by the panel task */
static uint8_t s_fails;                          /* failed requests in a row (panel task) */
static bool s_lost;                              /* M201 raised (panel task) */

/* Holding brake (panel.h): the hold-to-run button writes under s_mux, the panel task decides. */
static struct {
    int64_t until;     /* manual release ends then (button) */
    int64_t since;     /* start of the current hold, without a break of PANEL_BRAKE_HOLD_MS */
    int64_t last_call; /* last panel_brake_hold(), released or not */
    bool manual;       /* panel task: released by the button */
    bool released;     /* panel task: the output, for the log */
} s_brk;
static EXT_RAM_BSS_ATTR ecat_axes_status_t s_ax; /* panel task: the brake axis' servo state */

/* Servo on of the brake axis (panel.h), panel task */
static struct {
    int64_t since;   /* in Operation enabled since, 0: off */
    int64_t opened;  /* the brake opened for the servo then, 0: not yet */
    int32_t pos_on;  /* axis position at servo on */
    int32_t pos0;    /* axis position when it opened */
    int32_t max;     /* largest distance from pos0 while watched */
    bool watching;   /* the axis takes no move yet: it must stay at pos0 */
    bool tripped;    /* it moved: brake closed, servo off asked, until the servo is off */
    bool alarm;      /* M202 raised, until the next servo on */
} s_hold;

/* The brake opens, relay and IO board latency included, and is watched a while before the first move. */
_Static_assert(PANEL_BRAKE_SERVO_MS + 300 <= ECAT_BRAKE_ON_MS, "brake opens too late for the first move");

/* Contact closed: 24 V on the input. With the board lost every input reads as open. */
static bool raw_closed(int i)
{
    return s_link.ok && ((s_link.inputs >> s_in_ch[i]) & 1);
}

static bool raw_active(int i)
{
    const bool closed = raw_closed(i);
    if (i == PANEL_IN_STOP && !s_link.ok) {
        return true; /* the board is lost: stopped, whatever the contact is */
    }
    return is_nc(i) ? !closed : closed;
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
    char src[MACHINE_ALARM_SOURCE_LEN], cause[MACHINE_ALARM_CAUSE_LEN];
    snprintf(src, sizeof(src), "IO board · Modbus address %d · " BOARD_IOB_UART_NAME " GPIO%d/%d", IOB_ID,
             BOARD_IOB_TX_GPIO, BOARD_IOB_RX_GPIO);
    snprintf(cause, sizeof(cause), "No valid reply to %d requests in a row (%s). Every input reads as open: "
                                   "emergency stop.", CONFIG_PANEL_IOB_FAIL_LIMIT, why);
    const machine_alarm_spec_t spec = {
        .code = ALARM_CODE,
        .sev = MACHINE_ALARM_ERROR,
        .title = "IO board not answering",
        .source = src,
        .cause = cause,
        .remedy = "Check the IO board power and its TX, RX and GND wires to " BOARD_IOB_WIRES ". Then press Reset, then ORG.",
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
        const int ch = out_ch(o);
        out |= s_p.out[o] && ch >= 0 ? (uint16_t)(1u << ch) : 0;
    }
    out |= s_p.force ? s_p.forced_spare : 0;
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
            /* At once, not after the EMG input's debounce: a dropout shorter than that only pulsed the
             * brake and the run went on (review, 2026-12-13). The run ends in error: Reset. */
            inspect_emergency(true);
        } else {
            ESP_LOGI(TAG, "IO board answers again");
            if (!s_p.active[PANEL_IN_EMG] && !raw_active(PANEL_IN_EMG)) {
                inspect_emergency(false); /* back before EMG's debounce saw it open: nothing else releases it */
            }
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
    ESP_LOGI(TAG, "%s %s", panel_in_name(i), active ? (is_nc(i) ? "OPEN" : "on") : "off");
    if (i == PANEL_IN_EMG) {
        inspect_emergency(active);
    } else if (i == PANEL_IN_STOP && active) {
        s_buz.beeps = 0;
        inspect_view(&s_v);
        if (s_v.seq.busy) {
            inspect_stop();
        } else if (s_link.ok && inspect_hold(false) == ESP_OK && (s_v.seq.clamp || s_v.seq.fix)) {
            ESP_LOGI(TAG, "phone released");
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
    if (s_p.force) {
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

/* ---- Holding brake (panel.h) ---- */

#define STR_(x) #x
#define STR(x)  STR_(x)

/* Why the button may not release the brake now, NULL if it may. */
static const char *brake_refusal(const inspect_view_t *v, bool link_ok)
{
#ifndef CONFIG_PANEL_BRAKE_BY_HAND
    (void)v;
    (void)link_ok;
    return CONFIG_PANEL_BRAKE_AXIS " would fall without its servo. Servo on opens the brake";
#endif
    if (!link_ok) {
        return "IO board not answering";
    }
    if (v->emergency) {
        return "Emergency stop";
    }
    if (v->seq.busy) {
        return "A run is in progress";
    }
    return NULL;
}

/* The brake's drive, NULL if the bus is not in OP or in trouble (counts as servo off). */
static const ecat_axis_status_t *brake_axis(uint8_t *index)
{
    ecat_axes_read(&s_ax);
    for (uint8_t i = 0; s_ax.in_op && s_ax.bus_ok && i < s_ax.n_axes; i++) {
        if (strcmp(s_ax.axis[i].name, CONFIG_PANEL_BRAKE_AXIS) == 0) {
            *index = i;
            return &s_ax.axis[i];
        }
    }
    return NULL;
}

static void hold_alarm(bool active, int32_t moved, uint32_t per_rev)
{
    char src[MACHINE_ALARM_SOURCE_LEN], cause[MACHINE_ALARM_CAUSE_LEN];
    snprintf(src, sizeof(src), "%s · brake OUT%d", CONFIG_PANEL_BRAKE_AXIS, CONFIG_PANEL_BRAKE_OUT);
    snprintf(cause, sizeof(cause), "At servo on the axis moved %ld units (%.3f rev) after its brake opened: the "
                                   "drive did not hold it. Brake closed, servo off.", (long)moved, (double)moved / per_rev);
    const machine_alarm_spec_t spec = {
        .code = "M202",
        .sev = MACHINE_ALARM_ERROR,
        .title = "Axis not held when the brake opened",
        .source = src,
        .cause = cause,
        .remedy = "Keep clear below the axis, then Servo on again. If it happens every time: the drive does not hold "
                  "the load (its peak current 0x2000, motor and encoder wiring).",
    };
    machine_alarm_update(&spec, active);
}

/* Servo on of the brake axis: open the brake once the drive holds, then watch that the axis stays put
 * until it may move (panel.h). @return true while the servo may hold the brake open */
static bool brake_servo(int64_t now)
{
    uint8_t idx = 0;
    const ecat_axis_status_t *a = brake_axis(&idx);
    /* On for the brake: Operation enabled and not closing the brake for a servo off (job BRAKING) */
    if (a == NULL || !a->available || !a->enabled || a->job == ECAT_JOB_BRAKING) {
        if (s_hold.since) {
            ESP_LOGI(TAG, "%s servo off%s", CONFIG_PANEL_BRAKE_AXIS, s_hold.tripped ? " (not held)" : "");
        }
        s_hold.since = 0;
        s_hold.opened = 0;
        s_hold.watching = false;
        s_hold.tripped = false;
        return false;
    }
    if (s_hold.since == 0) {
        s_hold.since = now;
        s_hold.pos_on = a->position;
        if (s_hold.alarm) {
            s_hold.alarm = false;
            hold_alarm(false, 0, 1);
        }
        ESP_LOGI(TAG, "%s servo on at %ld: brake opens in %d ms", CONFIG_PANEL_BRAKE_AXIS, (long)a->position,
                 PANEL_BRAKE_SERVO_MS);
    }
    if (s_hold.tripped) {
        /* Still on behind the closed brake: the servo off did not get through (queue full), again */
        const ecat_axis_cmd_t c = {.axis = idx, .code = ECAT_AXIS_DISABLE};
        (void)ecat_axis_command(&c);
        return false;
    }
    if (now - s_hold.since < PANEL_BRAKE_SERVO_MS * 1000LL) {
        return false;
    }
    const uint32_t per_rev = a->units_per_rev ? a->units_per_rev : 10000;
    if (s_hold.opened == 0) {
        s_hold.opened = now;
        s_hold.pos0 = a->position;
        s_hold.max = 0;
        s_hold.watching = a->job == ECAT_JOB_ENABLING;
        ESP_LOGI(TAG, "%s brake opens at %ld (%+ld since servo on)", CONFIG_PANEL_BRAKE_AXIS, (long)a->position,
                 (long)(a->position - s_hold.pos_on));
    }
    if (!s_hold.watching) {
        return true;
    }
    const int64_t d = (int64_t)a->position - s_hold.pos0;
    const int32_t moved = (int32_t)(d < 0 ? -d : d);
    s_hold.max = moved > s_hold.max ? moved : s_hold.max;
    if (moved > (int32_t)(per_rev * PANEL_BRAKE_DRIFT_REV)) {
        s_hold.tripped = true;
        s_hold.watching = false;
        const ecat_axis_cmd_t c = {.axis = idx, .code = ECAT_AXIS_DISABLE};
        const bool sent = ecat_axis_command(&c);
        ESP_LOGW(TAG, "%s NOT held: moved %ld units %ld ms after the brake opened; brake closed, servo off%s",
                 CONFIG_PANEL_BRAKE_AXIS, (long)d, (long)((now - s_hold.opened) / 1000), sent ? "" : " NOT SENT");
        s_hold.alarm = true;
        hold_alarm(true, (int32_t)d, per_rev);
        return false;
    }
    if (a->job != ECAT_JOB_ENABLING) {
        s_hold.watching = false;
        ESP_LOGI(TAG, "%s held: at most %ld units from where the brake opened, over %ld ms",
                 CONFIG_PANEL_BRAKE_AXIS, (long)s_hold.max, (long)((now - s_hold.opened) / 1000));
    }
    return true;
}

/* The brake output for this cycle (true = released), after inspect_view(&s_v). */
static bool brake_want(int64_t now)
{
    if (!HAS_BRAKE) {
        return false;
    }
    const bool servo = brake_servo(now);
    taskENTER_CRITICAL(&s_mux);
    const int64_t until = s_brk.until;
    taskEXIT_CRITICAL(&s_mux);
    const bool button = now < until && brake_refusal(&s_v, s_link.ok) == NULL;
    const bool on = s_link.ok && !s_v.emergency && (servo || button);
    const bool manual = on && !servo;
    if (on != s_brk.released || manual != s_brk.manual) {
        ESP_LOGI(TAG, "brake of %s (OUT%d) %s", CONFIG_PANEL_BRAKE_AXIS, CONFIG_PANEL_BRAKE_OUT,
                 !on ? "applied" : manual ? "released by hand (brake button)" : "released (servo on)");
    }
    taskENTER_CRITICAL(&s_mux);
    s_brk.released = on;
    s_brk.manual = manual;
    taskEXIT_CRITICAL(&s_mux);
    return on;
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
    const bool buzz = s_cfg.buzzer && s_buz.beeps > 0 && t < 2 * s_buz.half_us * s_buz.beeps &&
                      (t / s_buz.half_us) % 2 == 0;

    bool want[PANEL_OUT_COUNT] = {
        [PANEL_OUT_OK] = !st->busy && !st->test && st->verdict == INSPECT_V_OK, /* a Test (Main) lights neither */
        [PANEL_OUT_NG] = !st->busy && !st->test && st->verdict == INSPECT_V_NG,
        [PANEL_OUT_START_LAMP] = running, /* no "ready" blinking (user, 2026-12-06) */
        [PANEL_OUT_STOP_LAMP] = error ? fast : !st->busy,
        [PANEL_OUT_START_R_LAMP] = running,
        [PANEL_OUT_BUZZER] = buzz,
        [PANEL_OUT_CLAMP] = st->clamp,
        [PANEL_OUT_FIX] = st->fix,
        [PANEL_OUT_BRAKE] = brake_want(now),
    };
    taskENTER_CRITICAL(&s_mux);
    if (now < s_p.test_until) {
        for (int o = PANEL_OUT_OK; o <= PANEL_OUT_START_R_LAMP; o++) {
            want[o] = true;
        }
    }
    if (s_p.force && st->busy) {
        s_p.force = false; /* a run started (console): the machine owns the outputs again */
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        set_out(o, s_p.force && o != PANEL_OUT_BRAKE ? s_p.forced[o] : want[o]); /* the brake is never forced */
    }
    taskEXIT_CRITICAL(&s_mux);
}

static void panel_task(void *arg)
{
    (void)arg;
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
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        s_p.active[i] = raw_active(i);
    }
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
    int64_t t_last = 0; /* end of the request before: a gap near CONFIG_PANEL_IOB_WDT_MS is logged (2026-12-14) */
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));
        const int64_t t0 = esp_timer_get_time();
        outputs(t0); /* the outputs as the machine wants them now ... */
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
        for (int i = 0; i < PANEL_IN_COUNT; i++) {
            const bool raw = raw_active(i);
            if (raw == s_p.active[i]) {
                s_p.count[i] = 0;
            } else if (++s_p.count[i] >= DEBOUNCE) {
                s_p.count[i] = 0;
                s_p.active[i] = raw;
                on_edge(i, raw);
            }
        }
        inspect_watch_set(s_cfg.use_watch, s_p.active[PANEL_IN_WATCH]);
        inspect_stop_input_set(s_p.active[PANEL_IN_STOP]);
        inspect_grip_set(&(inspect_grip_t){.used = s_cfg.clamp_sw,
                                           .closed = {s_p.active[PANEL_IN_B1], s_p.active[PANEL_IN_B3]},
                                           .open = {s_p.active[PANEL_IN_B2], s_p.active[PANEL_IN_B4]}});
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
    out->brake_manual = s_brk.manual;
    taskEXIT_CRITICAL(&s_mux);
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        out->closed[i] = out->link_ok && (is_nc(i) ? !out->active[i] : out->active[i]);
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
    s_p.forced_spare = 0;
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
    if (o == PANEL_OUT_BRAKE) {
        return ESP_ERR_NOT_SUPPORTED;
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

esp_err_t panel_force_ch(int ch, bool on)
{
    if (ch < 0 || ch >= IOB_BITS) {
        return ESP_ERR_INVALID_ARG;
    }
    if (ch == BOARD_IOB_OUT_LINK_TX || ch == BOARD_IOB_OUT_LINK_RX) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        if (panel_out_info(o).ch == ch) {
            return panel_force_set(o, on);
        }
    }
    esp_err_t err = ESP_OK;
    taskENTER_CRITICAL(&s_mux);
    if (s_p.force) {
        s_p.forced_spare = (uint16_t)(on ? s_p.forced_spare | (1u << ch) : s_p.forced_spare & ~(1u << ch));
    } else {
        err = ESP_ERR_INVALID_STATE;
    }
    taskEXIT_CRITICAL(&s_mux);
    return err;
}

panel_io_info_t panel_in_info(panel_in_t i)
{
    return i < PANEL_IN_COUNT ? (panel_io_info_t){.ch = s_in_ch[i], .nc = is_nc(i)} : (panel_io_info_t){.ch = -1};
}

panel_io_info_t panel_out_info(panel_out_t o)
{
    taskENTER_CRITICAL(&s_mux);
    const int ch = out_ch(o);
    taskEXIT_CRITICAL(&s_mux);
    return (panel_io_info_t){.ch = ch};
}

void panel_cfg_get(panel_cfg_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    *out = s_cfg;
    taskEXIT_CRITICAL(&s_mux);
}

/* A solenoid channel (CLAMP or FIX) that exists and is not another output's, `other` being the other
 * solenoid's; -1: not wired */
static bool sol_ch_ok(int ch, int other)
{
    if (ch == -1) {
        return true;
    }
    if (ch < 0 || ch >= IOB_BITS || ch == CONFIG_PANEL_BRAKE_OUT || ch == other) {
        return false;
    }
    for (int o = 0; o < PANEL_OUT_CLAMP; o++) {
        if (s_out_fixed[o] == ch) {
            return false;
        }
    }
    return true;
}

esp_err_t panel_cfg_set(const panel_cfg_t *cfg)
{
    if (!sol_ch_ok(cfg->clamp_ch, -1) || !sol_ch_ok(cfg->fix_ch, cfg->clamp_ch)) {
        return ESP_ERR_INVALID_ARG;
    }
    static EXT_RAM_BSS_ATTR inspect_view_t v;
    inspect_view(&v);
    if (v.seq.busy) {
        return ESP_ERR_INVALID_STATE;
    }
    taskENTER_CRITICAL(&s_mux); /* the panel task reads it on the other core */
    s_cfg = *cfg;
    taskEXIT_CRITICAL(&s_mux);
    const cfg_blob_t b = {.version = CFG_VERSION, .stop_nc = cfg->stop_nc, .use_watch = cfg->use_watch, .buzzer = cfg->buzzer,
                          .fix_ch = cfg->fix_ch, .clamp_ch = cfg->clamp_ch, .clamp_sw = cfg->clamp_sw};
    return machine_store_save(CFG_KEY, &b, sizeof(b));
}

const char *panel_brake_axis(void)
{
    return HAS_BRAKE ? CONFIG_PANEL_BRAKE_AXIS : NULL;
}

esp_err_t panel_brake_hold(const char **why)
{
    const char *no = NULL;
    if (!HAS_BRAKE) {
        if (why) {
            *why = "No brake on the IO board";
        }
        return ESP_ERR_NOT_SUPPORTED;
    }
    static EXT_RAM_BSS_ATTR inspect_view_t v; /* s_v belongs to the panel task */
    inspect_view(&v);
    const int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_mux);
    no = brake_refusal(&v, s_link.ok);
    if (s_brk.last_call == 0 || now - s_brk.last_call > PANEL_BRAKE_HOLD_MS * 1000LL) {
        s_brk.since = now; /* a new hold: the finger was off the button */
    }
    s_brk.last_call = now;
    if (!no && now - s_brk.since >= PANEL_BRAKE_MAX_S * 1000000LL) {
        no = "Held " STR(PANEL_BRAKE_MAX_S) " s: let go, then hold again";
    }
    s_brk.until = no ? 0 : now + PANEL_BRAKE_HOLD_MS * 1000LL;
    taskEXIT_CRITICAL(&s_mux);
    if (why) {
        *why = no ? no : "";
    }
    return no ? ESP_ERR_INVALID_STATE : ESP_OK;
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
    static const char *const n[PANEL_IN_COUNT] = {"EMG", "START left", "START right", "STOP", "RESET", "PHONE",
                                                  "B1 clamp1 on", "B2 clamp1 off", "B3 clamp2 on", "B4 clamp2 off"};
    return i < PANEL_IN_COUNT ? n[i] : "?";
}

const char *panel_out_name(panel_out_t o)
{
    static const char *const n[PANEL_OUT_COUNT] = {"OK lamp", "NG lamp", "START L lamp", "STOP lamp", "START R lamp",
                                                   "BUZZER", "CLAMP", "FIX", "BRAKE"};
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
    bool set = false;
    if (argc == 3) {
        const bool on = strcmp(argv[2], "on") == 0, off = strcmp(argv[2], "off") == 0;
        if (strcmp(argv[1], "stop") == 0 && (strcmp(argv[2], "nc") == 0 || strcmp(argv[2], "no") == 0)) {
            c.stop_nc = argv[2][1] == 'c';
            set = true;
        } else if (strcmp(argv[1], "watch") == 0 && (on || off)) {
            c.use_watch = on;
            set = true;
        } else if (strcmp(argv[1], "buzzer") == 0 && (on || off)) {
            c.buzzer = on;
            set = true;
        } else if (strcmp(argv[1], "clampsw") == 0 && (on || off)) {
            c.clamp_sw = on;
            set = true;
        } else if (strcmp(argv[1], "fix") == 0 || strcmp(argv[1], "clamp") == 0) {
            char *end = NULL;
            const long ch = strcmp(argv[2], "none") == 0 ? -1 : strtol(argv[2], &end, 10);
            if (ch == -1 || (end && *end == '\0' && end != argv[2])) {
                *(argv[1][0] == 'f' ? &c.fix_ch : &c.clamp_ch) =
                    (int8_t)(ch < -1 || ch > 127 ? 127 : ch); /* out of range: refused below */
                set = true;
            }
        }
    }
    if (set) {
        const esp_err_t err = panel_cfg_set(&c);
        printf("%s\n", err == ESP_OK                  ? "Stored."
                       : err == ESP_ERR_INVALID_STATE ? "Not while a run is in progress."
                       : err == ESP_ERR_INVALID_ARG   ? "No such output, or it belongs to another one (lamps and buzzer "
                                                        "0-10, BRAKE, the other solenoid: 'mio' lists them)."
                                                      : "Not stored.");
        return err == ESP_OK ? 0 : 1;
    }
    if (argc != 1) {
        printf("Use: mio | mio lamps <s> | mio stop nc|no | mio watch on|off | mio buzzer on|off | mio clampsw on|off (sensors B1-B4) |\n"
               "     mio clamp|fix <output 0-15>|none (the solenoid's OUT terminal) (hold the phone: insp hold)\n");
        return 1;
    }
    panel_status_t p;
    panel_link_t l;
    panel_status(&p);
    taskENTER_CRITICAL(&s_mux);
    l = s_link;
    s_link.gap_max_us = 0; /* each 'mio' starts a new window for the longest gap */
    taskEXIT_CRITICAL(&s_mux);
    printf("IO board: %s, Modbus address %d, " BOARD_IOB_UART_NAME " TX GPIO%d RX GPIO%d, %d baud\n",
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
               p.active[i] ? (is_nc(i) ? "OPEN" : "ON") : (is_nc(i) ? "closed" : "-"));
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        const int ch = out_ch(o);
        char t[8] = "-";
        if (ch >= 0) {
            snprintf(t, sizeof(t), "OUT%d", ch);
        }
        if (o == PANEL_OUT_BRAKE && !HAS_BRAKE) {
            continue;
        }
        printf("  out %-5s %-12s %s%s\n", t, panel_out_name(o),
               o == PANEL_OUT_BRAKE ? (p.out[o] ? "RELEASED" : "applied") : p.out[o] ? "ON" : "off",
               o == PANEL_OUT_BRAKE ? (p.out[o] ? (p.brake_manual ? " (brake button)" : " (servo on)") : "")
               : o == PANEL_OUT_FIX && ch < 0   ? " (not wired: 'mio fix <n>')"
               : o == PANEL_OUT_CLAMP && ch < 0 ? " (not wired: 'mio clamp <n>')"
                                                : "");
    }
    if (HAS_BRAKE) {
#ifdef CONFIG_PANEL_BRAKE_BY_HAND
        static const char *const button = "or while the brake button is held";
#else
        static const char *const button = "(the brake button is refused)";
#endif
        printf("  BRAKE: holding brake of %s, released %.1f s after its servo is on %s\n", CONFIG_PANEL_BRAKE_AXIS,
               PANEL_BRAKE_SERVO_MS / 1000.0, button);
    }
    printf("  STOP is %s, phone sensor %s, buzzer %s\n  all inputs  IN15..0:  ", c.stop_nc ? "NC" : "NO",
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
                "every lamp 5 s; 'mio stop|watch|buzzer' settings; 'mio fix 12', 'mio clamp none' the solenoids' outputs",
        .func = cmd_mio,
    };
    (void)esp_console_cmd_register(&cmd);
}
#endif

esp_err_t panel_start(void)
{
    ESP_RETURN_ON_FALSE(s_task == NULL, ESP_ERR_INVALID_STATE, TAG, "already started");
    cfg_blob_t b;
    if (machine_store_load(CFG_KEY, &b, sizeof(b)) == ESP_OK && b.version >= 1 && b.version <= CFG_VERSION) {
        const int8_t clamp = b.version >= 3 && sol_ch_ok(b.clamp_ch, -1) ? b.clamp_ch : CLAMP_DEFAULT;
        const int8_t fix = b.version >= 2 ? b.fix_ch : FIX_DEFAULT;
        s_cfg = (panel_cfg_t){.stop_nc = b.stop_nc, .use_watch = b.use_watch, .buzzer = b.buzzer,
                              .fix_ch = sol_ch_ok(fix, clamp) ? fix : -1, .clamp_ch = clamp,
                              .clamp_sw = b.version < 4 || b.clamp_sw};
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
    if (xTaskCreatePinnedToCore(panel_task, "panel", TASK_STACK, NULL, TASK_PRIO, &s_task, CONFIG_PANEL_TASK_CORE) !=
        pdPASS) {
        return ESP_ERR_NO_MEM;
    }
#if CONFIG_APP_ECAT_CONSOLE
    console_register();
#endif
    ESP_LOGI(TAG, "IO board: Modbus address %d on " BOARD_IOB_UART_NAME " (TX GPIO%d, RX GPIO%d, %d baud), task on core %d; STOP %s, "
             "phone sensor %s", IOB_ID, BOARD_IOB_TX_GPIO, BOARD_IOB_RX_GPIO, CONFIG_PANEL_IOB_BAUD,
             CONFIG_PANEL_TASK_CORE, s_cfg.stop_nc ? "NC" : "NO", s_cfg.use_watch ? "used" : "not used");
    if (HAS_BRAKE) {
        ESP_LOGI(TAG, "holding brake of %s on OUT%d", CONFIG_PANEL_BRAKE_AXIS, CONFIG_PANEL_BRAKE_OUT);
    }
    if (s_cfg.fix_ch < 0) {
        ESP_LOGW(TAG, "FIX solenoid not wired: set its output with 'mio fix <n>'");
    } else {
        ESP_LOGI(TAG, "FIX solenoid on OUT%d", s_cfg.fix_ch);
    }
    if (s_cfg.clamp_ch < 0) {
        ESP_LOGI(TAG, "CLAMP solenoid not wired ('mio clamp <n>' if the fixture has one)");
    } else {
        ESP_LOGI(TAG, "CLAMP solenoid on OUT%d", s_cfg.clamp_ch);
    }
    return ESP_OK;
}
