/*
 * Operator panel (panel.h): buttons in, lamps and vacuum out, on GPIOs of header P6.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "inspect.h"
#include "panel.h"
#include "sdkconfig.h"
#if CONFIG_APP_ECAT_CONSOLE
#include "esp_console.h"
#endif

static const char *TAG = "panel";

#define POLL_MS       10
#define DEBOUNCE      3     /* equal samples in a row: 30 ms */
#define TWO_HAND_US   500000
#define SLOW_BLINK_US 500000
#define FAST_BLINK_US 150000
#define TASK_STACK    3072
#define TASK_PRIO     5

static const gpio_num_t s_in_gpio[PANEL_IN_COUNT] = {
    BOARD_IN_START1_GPIO, BOARD_IN_START2_GPIO, BOARD_IN_STOP_GPIO, BOARD_IN_EMG_GPIO,
};
/* NC contacts: open (pin pulled high) means active, so a broken wire stops the machine. */
static const bool s_in_nc[PANEL_IN_COUNT] = {false, false, true, true};
static const gpio_num_t s_out_gpio[PANEL_OUT_COUNT] = {
    BOARD_OUT_START1_LAMP_GPIO, BOARD_OUT_START2_LAMP_GPIO, BOARD_OUT_STOP_LAMP_GPIO, BOARD_OUT_VACUUM_GPIO,
};
static const uint8_t s_in_pin[PANEL_IN_COUNT] = {
    BOARD_IN_START1_PIN, BOARD_IN_START2_PIN, BOARD_IN_STOP_PIN, BOARD_IN_EMG_PIN,
};
static const uint8_t s_out_pin[PANEL_OUT_COUNT] = {
    BOARD_OUT_START1_LAMP_PIN, BOARD_OUT_START2_LAMP_PIN, BOARD_OUT_STOP_LAMP_PIN, BOARD_OUT_VACUUM_PIN,
};

static struct {
    bool active[PANEL_IN_COUNT];
    uint8_t count[PANEL_IN_COUNT];
    bool out[PANEL_OUT_COUNT];
    int64_t pressed_at[2]; /* START 1 / 2 */
    bool armed;            /* both STARTs were released since the last two-hand start */
    int64_t test_until;
    bool force;            /* outputs follow forced[] (IO monitor) */
    bool forced[PANEL_OUT_COUNT];
} s_p;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_task;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;

static bool raw_active(int i)
{
    const bool low = gpio_get_level(s_in_gpio[i]) == 0;
    return s_in_nc[i] ? !low : low;
}

static void set_out(int o, bool on)
{
    if (s_p.out[o] != on) {
        gpio_set_level(s_out_gpio[o], on);
        s_p.out[o] = on;
    }
}

static bool all_homed(void)
{
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (!s_v.ax[i].present || !s_v.ax[i].homed) {
            return false;
        }
    }
    return true;
}

static void on_edge(int i, bool active)
{
    ESP_LOGI(TAG, "%s %s", panel_in_name(i), active ? (s_in_nc[i] ? "OPEN" : "pressed") : "released");
    if (i == PANEL_IN_EMG) {
        inspect_emergency(active);
    } else if (i == PANEL_IN_STOP && active) {
        inspect_view(&s_v);
        if (s_v.seq.busy) {
            inspect_stop();
        } else if (inspect_vacuum(false) == ESP_OK && s_v.seq.vacuum) {
            ESP_LOGI(TAG, "vacuum released");
        }
    } else if (i <= PANEL_IN_START2 && active) {
        s_p.pressed_at[i] = esp_timer_get_time();
    }
}

static void two_hand(void)
{
    const bool a = s_p.active[PANEL_IN_START1], b = s_p.active[PANEL_IN_START2];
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
        ESP_LOGW(TAG, "two-hand start refused: %lld ms between START 1 and START 2 (max %d)", gap / 1000,
                 TWO_HAND_US / 1000);
        return;
    }
    if (s_p.active[PANEL_IN_STOP] || s_p.active[PANEL_IN_EMG]) {
        ESP_LOGW(TAG, "start refused: STOP or EMG STOP is open");
        return;
    }
    if (s_p.force) {
        ESP_LOGW(TAG, "start refused: outputs are forced (IO monitor)");
        return;
    }
    const inspect_request_t rq = {.run = INSPECT_RUN_CYCLE, .point = -1};
    const char *why = "";
    const inspect_err_t err = inspect_run(&rq, &why);
    if (err != INSPECT_ERR_NONE) {
        ESP_LOGW(TAG, "start refused: %s%s%s", inspect_err_text(err), *why ? ": " : "", why);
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
    const bool ready = !st->busy && !error && s_v.bus_ok && all_homed() && !s_p.active[PANEL_IN_STOP];
    const bool slow = (now / SLOW_BLINK_US) % 2 == 0;
    const bool fast = (now / FAST_BLINK_US) % 2 == 0;
    bool start_lamp = running || (ready && slow);
    bool stop_lamp = error ? fast : !st->busy;
    if (now < s_p.test_until) {
        start_lamp = stop_lamp = true;
    }
    taskENTER_CRITICAL(&s_mux);
    if (s_p.force && st->busy) {
        s_p.force = false; /* a run started (console): the machine owns the outputs again */
    }
    if (s_p.force) {
        for (int o = 0; o < PANEL_OUT_COUNT; o++) {
            set_out(o, s_p.forced[o]);
        }
    } else {
        set_out(PANEL_OUT_START1_LAMP, start_lamp);
        set_out(PANEL_OUT_START2_LAMP, start_lamp);
        set_out(PANEL_OUT_STOP_LAMP, stop_lamp);
        set_out(PANEL_OUT_VACUUM, st->vacuum);
    }
    taskEXIT_CRITICAL(&s_mux);
}

static void panel_task(void *arg)
{
    (void)arg;
    /* Start from the inputs as they are: an open E-stop at power-up is an emergency at once. */
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        s_p.active[i] = raw_active(i);
    }
    s_p.armed = !s_p.active[PANEL_IN_START1] && !s_p.active[PANEL_IN_START2];
    inspect_emergency(s_p.active[PANEL_IN_EMG]);
    if (s_p.active[PANEL_IN_EMG] || s_p.active[PANEL_IN_STOP]) {
        const char *what = s_p.active[PANEL_IN_EMG] && s_p.active[PANEL_IN_STOP] ? "EMG STOP and STOP"
                           : s_p.active[PANEL_IN_EMG]                            ? "EMG STOP"
                                                                                 : "STOP";
        ESP_LOGW(TAG, "%s open at start-up (NC contacts: not wired reads as open; on the bench link GPIO%d and "
                 "GPIO%d to GND)", what, BOARD_IN_STOP_GPIO, BOARD_IN_EMG_GPIO);
    }
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));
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
        two_hand();
        outputs(esp_timer_get_time());
    }
}

/* ---- API ---- */

void panel_status(panel_status_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    memcpy(out->active, s_p.active, sizeof(out->active));
    memcpy(out->out, s_p.out, sizeof(out->out));
    out->force = s_p.force;
    taskEXIT_CRITICAL(&s_mux);
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        out->closed[i] = s_in_nc[i] ? !out->active[i] : out->active[i];
    }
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
    return i < PANEL_IN_COUNT ? (panel_io_info_t){.gpio = s_in_gpio[i], .pin = s_in_pin[i], .nc = s_in_nc[i]}
                              : (panel_io_info_t){.gpio = -1};
}

panel_io_info_t panel_out_info(panel_out_t o)
{
    return o < PANEL_OUT_COUNT ? (panel_io_info_t){.gpio = s_out_gpio[o], .pin = s_out_pin[o]}
                               : (panel_io_info_t){.gpio = -1};
}

void panel_lamp_test(unsigned ms)
{
    s_p.test_until = esp_timer_get_time() + (int64_t)ms * 1000;
}

const char *panel_in_name(panel_in_t i)
{
    static const char *const n[PANEL_IN_COUNT] = {"START 1", "START 2", "STOP", "EMG STOP"};
    return i < PANEL_IN_COUNT ? n[i] : "?";
}

const char *panel_out_name(panel_out_t o)
{
    static const char *const n[PANEL_OUT_COUNT] = {"START 1 lamp", "START 2 lamp", "STOP lamp", "VACUUM"};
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
    if (argc == 3 && strcmp(argv[1], "vac") == 0 && (strcmp(argv[2], "on") == 0 || strcmp(argv[2], "off") == 0)) {
        if (inspect_vacuum(strcmp(argv[2], "on") == 0) != ESP_OK) {
            printf("Not while a run is in progress.\n");
            return 1;
        }
        return 0;
    }
    if (argc != 1) {
        printf("Use: mio | mio lamps <s> | mio vac on|off\n");
        return 1;
    }
    panel_status_t p;
    panel_status(&p);
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        printf("  in  GPIO%-2d %-9s %s (pin %s)\n", s_in_gpio[i], panel_in_name(i),
               p.active[i] ? (s_in_nc[i] ? "OPEN" : "pressed") : (s_in_nc[i] ? "closed" : "-"),
               gpio_get_level(s_in_gpio[i]) ? "high" : "low");
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        printf("  out GPIO%-2d %-12s %s\n", s_out_gpio[o], panel_out_name(o), p.out[o] ? "ON" : "off");
    }
    return 0;
}

static void console_register(void)
{
    static const esp_console_cmd_t cmd = {
        .command = "mio",
        .help = "Machine IO (operator panel): buttons and outputs; 'mio lamps 5' lights every lamp 5 s; "
                "'mio vac on|off'",
        .func = cmd_mio,
    };
    (void)esp_console_cmd_register(&cmd);
}
#endif

esp_err_t panel_start(void)
{
    ESP_RETURN_ON_FALSE(s_task == NULL, ESP_ERR_INVALID_STATE, TAG, "already started");
    uint64_t out_mask = 0, in_mask = 0;
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        gpio_set_level(s_out_gpio[o], 0); /* off from the moment the pin becomes an output */
        out_mask |= 1ULL << s_out_gpio[o];
    }
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        in_mask |= 1ULL << s_in_gpio[i];
    }
    const gpio_config_t out = {.pin_bit_mask = out_mask, .mode = GPIO_MODE_OUTPUT};
    ESP_RETURN_ON_ERROR(gpio_config(&out), TAG, "outputs");
    const gpio_config_t in = {.pin_bit_mask = in_mask, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    ESP_RETURN_ON_ERROR(gpio_config(&in), TAG, "inputs");
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        gpio_set_level(s_out_gpio[o], 0);
    }
    if (xTaskCreatePinnedToCore(panel_task, "panel", TASK_STACK, NULL, TASK_PRIO, &s_task, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
#if CONFIG_APP_ECAT_CONSOLE
    console_register();
#endif
    ESP_LOGI(TAG, "inputs START1 GPIO%d, START2 GPIO%d, STOP GPIO%d (NC), EMG GPIO%d (NC); outputs lamps GPIO%d/%d/%d, "
             "vacuum GPIO%d", BOARD_IN_START1_GPIO, BOARD_IN_START2_GPIO, BOARD_IN_STOP_GPIO, BOARD_IN_EMG_GPIO,
             BOARD_OUT_START1_LAMP_GPIO, BOARD_OUT_START2_LAMP_GPIO, BOARD_OUT_STOP_LAMP_GPIO, BOARD_OUT_VACUUM_GPIO);
    return ESP_OK;
}
