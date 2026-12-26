/*
 * Watch button inspection machine: the EtherCAT HMI core of the EthercatHMI project (app_core:
 * EtherCAT master, axes, HMI, alarms, console) on the Guition JC1060P470C with its 7" 1024 x 600
 * display (components/board, components/hmi; the Waveshare DEV-KIT + 4" until 2026-12-13), plus the load cell (components/loadcell), the
 * inspection sequence (components/inspect), the operator panel, buzzer and fixture solenoids
 * (components/panel), the results: QR scanner, counter, USB flash disk (components/result), and the
 * curves for the web page on a PC (components/chartlink).
 */

#include "app_core.h"
#include "sdkconfig.h"
#if !CONFIG_BOARD_LUCKFOX_LUME /* no chart link there (user, 2026-12-23) */
#include "chartlink.h"
#endif
#include "esp_err.h"
#include "esp_log.h"
#include "inspect.h"
#include "loadcell.h"
#include "panel.h"
#include "result.h"

static const char *TAG = "main";

static bool force_read(void *ctx, float *gf)
{
    (void)ctx;
    return loadcell_read_gf(gf);
}

static void force_tare(void *ctx)
{
    (void)ctx;
    loadcell_tare();
}

static int force_samples(void *ctx, inspect_sample_t *out, int max)
{
    (void)ctx;
    static uint32_t next;
    loadcell_sample_t buf[16];
    int n = 0;
    while (n < max) {
        const int want = max - n < 16 ? max - n : 16;
        const int got = loadcell_samples(&next, buf, want);
        for (int i = 0; i < got; i++) {
            out[n + i] = (inspect_sample_t){.t_us = buf[i].t_us, .gf = buf[i].gf};
        }
        n += got;
        if (got < want) {
            break;
        }
    }
    return n;
}

void app_main(void)
{
    app_core_start();
    ESP_ERROR_CHECK(inspect_start());
    /* Buttons, lamps, buzzer, clamp and fix; reads the E-stop at once. */
    ESP_ERROR_CHECK(panel_start());
    /* Without the USB host or the scanner the machine still runs. The history in flash erases only
     * while the bus has no process data (start-up). */
    result_flash_guard(app_flash_erase_begin, app_flash_erase_end, app_bus_pdo);
    const esp_err_t res = result_start();
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "results not started completely (%s)", esp_err_to_name(res));
    }
#if !CONFIG_BOARD_LUCKFOX_LUME
    /* The curves for the web page on a PC; nothing depends on it. */
    const esp_err_t chart = chartlink_start();
    if (chart != ESP_OK) {
        ESP_LOGE(TAG, "chart link not started (%s)", esp_err_to_name(chart));
    }
#endif
    /* Without the ADC the machine still homes, jogs and runs dry; only measuring is refused. */
    const esp_err_t err = loadcell_start();
    if (err == ESP_OK) {
        static const inspect_force_source_t src = {.read = force_read, .tare = force_tare, .samples = force_samples};
        inspect_force_register(&src);
    } else {
        ESP_LOGE(TAG, "load cell not started (%s): measuring cycles are refused", esp_err_to_name(err));
    }
}
