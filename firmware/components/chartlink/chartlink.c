/*
 * Chart link: see chartlink.h. Every POLL_MS the task reads the sequence, the recipe and the curves of
 * the enabled points, and sends a point again when its line has changed (while it is being pressed at
 * most every LIVE_MS, so the page follows the press) or REPEAT_MS after it was last sent (a page started
 * later gets everything). The hb line goes every HB_MS. A full UART buffer only slows this task down.
 */

#include "chartlink.h"

#include <string.h>
#include "board_pins.h"
#include "chartlink_fmt.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "inspect.h"

static const char *TAG = "chartlink";

#define POLL_MS    100
#define LIVE_MS    200
#define REPEAT_MS  3000
#define HB_MS      500
#define TX_BUF     (2 * CHARTLINK_LINE_MAX)
#define TASK_STACK 4096
#define TASK_PRIO  2

static char s_line[CHARTLINK_LINE_MAX];
static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;
static EXT_RAM_BSS_ATTR inspect_curve_t s_c;
static uint32_t s_crc[INSPECT_MAX_POINTS];
static uint32_t s_sent_ms[INSPECT_MAX_POINTS];
static bool s_sent[INSPECT_MAX_POINTS];

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void send(size_t len)
{
    if (len) {
        uart_write_bytes(BOARD_CHART_UART_PORT, s_line, len);
    }
}

static void chartlink_task(void *arg)
{
    (void)arg;
    uint32_t hb_ms = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        inspect_view(&s_v);
        inspect_recipe_get(&s_r);
        const uint32_t t = now_ms();
        if (t - hb_ms >= HB_MS) {
            hb_ms = t;
            send(chartlink_hb_line(s_line, sizeof(s_line), t, &s_v.seq, &s_r));
        }
        for (int i = 0; i < s_r.n_points && i < INSPECT_MAX_POINTS; i++) {
            if (!s_r.pt[i].enabled || !inspect_curve(i, &s_c)) {
                continue;
            }
            const size_t len = chartlink_pt_line(s_line, sizeof(s_line), i, &s_r, &s_v.seq, &s_c);
            if (!len) {
                continue;
            }
            const uint32_t crc = esp_rom_crc32_le(0, (const uint8_t *)s_line, (uint32_t)len);
            const uint32_t age = t - s_sent_ms[i];
            if (!s_sent[i] || age >= REPEAT_MS || (crc != s_crc[i] && age >= LIVE_MS)) {
                send(len);
                s_crc[i] = crc;
                s_sent_ms[i] = t;
                s_sent[i] = true;
            }
        }
    }
}

esp_err_t chartlink_start(void)
{
    const uart_config_t cfg = {
        .baud_rate = CHARTLINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    /* The driver wants an RX buffer; nothing is read */
    ESP_RETURN_ON_ERROR(uart_driver_install(BOARD_CHART_UART_PORT, 256, TX_BUF, 0, NULL, 0), TAG, "UART");
    ESP_RETURN_ON_ERROR(uart_param_config(BOARD_CHART_UART_PORT, &cfg), TAG, "UART");
    ESP_RETURN_ON_ERROR(uart_set_pin(BOARD_CHART_UART_PORT, BOARD_CHART_TX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE), TAG, "UART pins");
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(chartlink_task, "chartlink", TASK_STACK, NULL, TASK_PRIO, NULL, 0) ==
                            pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    ESP_LOGI(TAG, "curves on UART%d TX GPIO%d (JP1 pin %d), %d baud", BOARD_CHART_UART_PORT, BOARD_CHART_TX_GPIO,
             BOARD_CHART_TX_PIN, CHARTLINK_BAUD);
    return ESP_OK;
}
