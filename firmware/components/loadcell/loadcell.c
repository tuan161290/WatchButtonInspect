/*
 * ADS1220 load-cell driver (loadcell.h).
 *
 * ADS1220 facts used here (TI datasheet SBAS501C, sections 8.5 and 8.6):
 *   - SPI mode 1 (CPOL 0, CPHA 1), SCLK period >= 150 ns; CS low for a whole command;
 *   - commands: RESET 0x06, START/SYNC 0x08, RDATA 0x10, RREG 0x20 | reg << 2 | (n - 1),
 *     WREG 0x40 | reg << 2 | (n - 1);
 *   - register 0: MUX[7:4], GAIN[3:1], PGA_BYPASS[0];
 *     register 1: DR[7:5], MODE[4:3] (00 normal, 10 turbo), CM[2] (1 continuous), TS[1], BCS[0];
 *     register 2: VREF[7:6], 50/60[5:4], PSW[3], IDAC[2:0];
 *     register 3: I1MUX[7:5], I2MUX[4:2], DRDYM[1], reserved[0] = 0;
 *   - in continuous mode DRDY falls when a result is ready; the 24-bit two's-complement result is
 *     clocked out MSB first with DIN held low, no RDATA needed;
 *   - after RESET wait 50 us + 32 modulator clocks before the next command;
 *   - one false edge on SCLK shifts every bit after it. CS going high ends that; with CS not connected
 *     only the chip's SPI time-out does (about 55 ms without SCLK), which reading every 1 ms never gives.
 * The register values come from Kconfig (menu "Load cell (ADS1220)").
 *
 * Threads: the DRDY interrupt wakes the task; the task reads the sample with a polling SPI
 * transfer (the bus is acquired once, it is the only device) and updates the state under a
 * spinlock. Readers copy the state under the same lock.
 *
 * Link check (2026-12-29: the bits had slipped by 7, the force jumped by thousands of gf for minutes and
 * was taken for real; then the converter lost its supply and all zeros read as 0.00 gf): the registers are
 * read back every CHECK_EVERY samples, at once when a sample moves by LOOK_COUNTS or stays the same, and before a
 * tare or measurement is taken. If they are not what was written, the force is "no reading" until the converter,
 * left alone for QUIET_MS and set up again, answers.
 * One bad look is not enough (2026-12-29: 18 in a day, each with a right sample before it, and three cycles stopped by
 * them): the next samples are looked at too, DOUBT_MAX in a row. Until then a sample close to the one before is taken
 * (slipped bits would have moved it), any other is left out.
 */

#include <inttypes.h>
#include <math.h>
#include <string.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "loadcell.h"
#include "machine_store.h"
#include "sdkconfig.h"

static const char *TAG = "loadcell";

#define CMD_RESET      0x06
#define CMD_START      0x08
#define CMD_RREG(r, n) (0x20 | ((r) << 2) | ((n) - 1))
#define CMD_WREG(r, n) (0x40 | ((r) << 2) | ((n) - 1))

#define TASK_STACK     3072
#define TASK_PRIO      8      /* above the inspection task (6) and LVGL (4), core 0 */
#define WAIT_MS        10     /* no DRDY for this long: the converter stopped */
#define LATE_MAX       3      /* so many of them in a row: it has stopped */
#define QUIET_MS       70     /* no SCLK for longer than the SPI time-out before it is set up again */
#define RETRY_MS       500    /* between two attempts when the first did not help */
#define CHECK_EVERY    32     /* samples between two looks at the registers */
#define LOOK_COUNTS    5000   /* from one sample to the next (13 gf; the noise is 300): look at the registers at once.
                                 Slipped bits can stay below JUMP_COUNTS for some samples */
#define DOUBT_MAX      5      /* samples in a row with registers that read back wrong: now it is true */
#define JUMP_COUNTS    100000 /* from one sample to the next: no force does that (260 gf in 1 ms) */
#define SAME_MAX       8      /* the same count so often: no converter behind it (its noise is 300 counts) */
#define NOISE_BLOCK    512
#define FILTER_MAX     64
#define RAW_LIMIT      8388000 /* an average beyond it: the input is outside the ADC's range */
#define CAL_KEY        "lc_cal"
#define CAL_VERSION    2 /* 2 (2026-11-27): the cell's capacity and rated output added; 1 still loads */

/* The load cell fitted (user, 2026-12-03): K101-5-20, 20 N = 2039.4 gf, 2.0 mV/V +-10 %. Only the starting values of the
 * Settings > Load cell page; what the operator enters there is stored. */
#define SHEET_CAPACITY_GF 2039.4f
#define SHEET_MV_PER_V    2.0f

typedef struct {
    uint16_t version;
    uint16_t filter_n; /* moving average of the live force, 0 = Kconfig (was reserved, still version 2) */
    float counts_per_gf;
    int32_t zero;
    float capacity_gf; /* version 2 */
    float mv_per_v;
} cal_blob_t;

#define CAL_V1_SIZE 12 /* version, filter_n (0), counts_per_gf, zero */

typedef enum { ACC_NONE, ACC_TARE, ACC_MEASURE } acc_kind_t;

static spi_device_handle_t s_spi;
static TaskHandle_t s_task;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_measured;

/* Guarded by s_mux. */
static loadcell_status_t s_st;
static int64_t s_last_us;
static int32_t s_ring[FILTER_MAX];
static int s_ring_n, s_ring_i;
static int64_t s_ring_sum;
static acc_kind_t s_acc;
static int s_acc_n, s_acc_count;
static int64_t s_acc_sum;
static int32_t s_acc_result;
static bool s_acc_done;   /* s_acc_result is new and not yet taken by loadcell_measure_poll() */
static float s_capacity_gf = SHEET_CAPACITY_GF;
static float s_mv_per_v = SHEET_MV_PER_V;
static int s_filter_n = CONFIG_LOADCELL_FILTER_SAMPLES;
#define HIST 256 /* recent samples for loadcell_samples(), a power of 2: 256 ms at 1000 SPS */
static struct {
    uint32_t t_us;
    int32_t raw;
    int32_t avg; /* the moving average after this sample */
} s_hist[HIST];
static uint32_t s_hist_n; /* samples written into s_hist since start-up */
static int32_t *s_cap_buf; /* loadcell_capture(): raw samples go here until s_cap_i reaches s_cap_n */
static int s_cap_n, s_cap_i;

static SemaphoreHandle_t s_diag_done;
static loadcell_diag_t s_diag;
static esp_err_t s_diag_err;
static volatile bool s_diag_req;

/* Task only. */
static uint32_t s_rate_count;
static int64_t s_rate_t0;
static double s_noise_sum, s_noise_sq, s_noise_avg_sum, s_noise_avg_sq;
static int s_noise_n;

/* ---- Register values from Kconfig ---- */

static uint8_t reg0(void)
{
    return (uint8_t)((CONFIG_LOADCELL_MUX << 4) | (CONFIG_LOADCELL_GAIN_CODE << 1));
}

#if CONFIG_LOADCELL_TURBO
#define MODE_BITS 0x10 /* turbo */
#else
#define MODE_BITS 0x00 /* normal */
#endif

static uint8_t reg1(void)
{
    /* DR, MODE, continuous conversion; temperature sensor and burn-out sources off. */
    return (uint8_t)((CONFIG_LOADCELL_DR << 5) | MODE_BITS | 0x04);
}

static uint8_t reg2(void)
{
    /* VREF; no 50/60 Hz filter (only effective at 20 SPS), low-side switch open, IDACs off. */
    return (uint8_t)(CONFIG_LOADCELL_VREF << 6);
}

static uint8_t reg3(void)
{
    return 0x00; /* IDACs disconnected, result ready on DRDY only */
}

/* ---- SPI ---- */

static esp_err_t xfer(const uint8_t *tx, uint8_t *rx, size_t n)
{
    spi_transaction_t t = {
        .length = n * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_polling_transmit(s_spi, &t);
}

static esp_err_t command(uint8_t cmd)
{
    return xfer(&cmd, NULL, 1);
}

/* Reset, write the registers, read them back, start converting. `verbose`: log a mismatch. */
static esp_err_t configure(bool verbose)
{
    const uint8_t cfg[4] = {reg0(), reg1(), reg2(), reg3()};
    esp_err_t err = command(CMD_RESET);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
    const uint8_t wr[5] = {CMD_WREG(0, 4), cfg[0], cfg[1], cfg[2], cfg[3]};
    uint8_t rd_tx[5] = {CMD_RREG(0, 4), 0, 0, 0, 0}, rd_rx[5] = {0};
    if ((err = xfer(wr, NULL, sizeof(wr))) != ESP_OK || (err = xfer(rd_tx, rd_rx, sizeof(rd_tx))) != ESP_OK) {
        return err;
    }
    if (memcmp(&rd_rx[1], cfg, sizeof(cfg)) != 0) {
        if (verbose) {
            ESP_LOGE(TAG, "ADS1220 not answering: wrote %02X %02X %02X %02X, read %02X %02X %02X %02X (check the "
                     "wiring and its 3.3 V supply)", cfg[0], cfg[1], cfg[2], cfg[3], rd_rx[1], rd_rx[2], rd_rx[3],
                     rd_rx[4]);
        }
        return ESP_ERR_NOT_FOUND;
    }
    return command(CMD_START);
}

/* ---- Diagnosis (task only) ---- */

#define R0_SINGLE(ain) (uint8_t)((0x8 + (ain)) << 4 | 0x01) /* AINn to AVSS, PGA bypassed, gain 1 */
#define R0_PAIR        (uint8_t)(CONFIG_LOADCELL_MUX << 4 | 0x01)
#define R0_AVDD        0xD1 /* (AVDD - AVSS) / 4, PGA bypassed */
#define R0_SHORT       (uint8_t)(0xE << 4 | CONFIG_LOADCELL_GAIN_CODE << 1) /* inputs at (AVDD + AVSS) / 2 */
#define R2_INTERNAL    0x00 /* 2.048 V */
#define R2_AVDD        0xC0

/* One input with other settings: average of 16 results as a fraction of full scale. */
static esp_err_t diag_read(uint8_t r0, bool burnout, uint8_t r2, float *out)
{
    const uint8_t wr[5] = {CMD_WREG(0, 4), r0, (uint8_t)(6 << 5 | 0x04 | (burnout ? 1 : 0)), r2, 0x00};
    esp_err_t err = xfer(wr, NULL, sizeof(wr)); /* writing registers restarts the conversion */
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10)); /* reference and input settle */
    (void)ulTaskNotifyTake(pdTRUE, 0);
    int64_t sum = 0;
    for (int i = 0; i < 18; i++) {
        static const uint8_t zeros[3] = {0, 0, 0};
        uint8_t rx[3];
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)) == 0) {
            return ESP_ERR_TIMEOUT;
        }
        if ((err = xfer(zeros, rx, sizeof(rx))) != ESP_OK) {
            return err;
        }
        int32_t raw = (int32_t)((uint32_t)rx[0] << 16 | (uint32_t)rx[1] << 8 | rx[2]);
        raw -= raw & 0x800000 ? 0x1000000 : 0;
        sum += i >= 2 ? raw : 0;
    }
    *out = (float)((double)sum / 16 / 8388608.0);
    return ESP_OK;
}

static esp_err_t diag_run(loadcell_diag_t *d)
{
    float v, off, on;
    esp_err_t err;
    if ((err = diag_read(R0_AVDD, false, R2_INTERNAL, &v)) != ESP_OK) {
        return err;
    }
    d->avdd = v * 2.048f * 4.0f;
    const uint8_t p = CONFIG_LOADCELL_MUX == 3 ? 1 : CONFIG_LOADCELL_MUX == 5 ? 2 : 0; /* positive input */
    if ((err = diag_read(R0_SINGLE(p), false, R2_AVDD, &v)) != ESP_OK) {
        return err;
    }
    d->ain0 = v * d->avdd;
    if ((err = diag_read(R0_SINGLE(p + 1), false, R2_AVDD, &v)) != ESP_OK) {
        return err;
    }
    d->ain1 = v * d->avdd;
    if ((err = diag_read(R0_PAIR, false, R2_AVDD, &off)) != ESP_OK ||
        (err = diag_read(R0_PAIR, true, R2_AVDD, &on)) != ESP_OK) {
        return err;
    }
    d->source_ohm = fabsf(on - off) * d->avdd / 10e-6f;
    if ((err = diag_read(R0_SHORT, false, R2_AVDD, &v)) != ESP_OK) {
        return err;
    }
    d->short_uv = v * d->avdd / (float)(1u << CONFIG_LOADCELL_GAIN_CODE) * 1e6f;
    return ESP_OK;
}

/* ---- Samples ---- */

static void IRAM_ATTR drdy_isr(void *arg)
{
    (void)arg;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &woken);
    portYIELD_FROM_ISR(woken);
}

static void take_sample(int32_t raw, int64_t now)
{
    bool measured = false;
    taskENTER_CRITICAL(&s_mux);
    s_st.raw = raw;
    s_st.samples++;
    s_last_us = now;
    const int n = s_filter_n;
    if (s_cap_buf != NULL && s_cap_i < s_cap_n) {
        s_cap_buf[s_cap_i++] = raw;
    }
    if (s_ring_n == n) {
        s_ring_sum -= s_ring[s_ring_i];
    } else {
        s_ring_n++;
    }
    s_ring[s_ring_i] = raw;
    s_ring_sum += raw;
    s_ring_i = (s_ring_i + 1) % n;
    s_st.average = (int32_t)(s_ring_sum / s_ring_n);
    s_hist[s_hist_n % HIST].t_us = (uint32_t)now;
    s_hist[s_hist_n % HIST].raw = raw;
    s_hist[s_hist_n % HIST].avg = s_st.average;
    s_hist_n++;
    if (s_acc != ACC_NONE) {
        s_acc_sum += raw;
        if (++s_acc_count >= s_acc_n) {
            const int32_t avg = (int32_t)(s_acc_sum / s_acc_count);
            if (s_acc == ACC_TARE) {
                if (avg < RAW_LIMIT && avg > -RAW_LIMIT) { /* never zero away a missing signal */
                    s_st.zero = avg;
                }
                s_st.taring = false;
            } else {
                s_acc_result = avg;
                s_acc_done = true;
                measured = true;
            }
            s_acc = ACC_NONE;
        }
    }
    s_st.saturated = s_st.average >= RAW_LIMIT || s_st.average <= -RAW_LIMIT;
    s_st.gf = s_st.counts_per_gf != 0.0f ? (float)(s_st.average - s_st.zero) / s_st.counts_per_gf : 0.0f;
    taskEXIT_CRITICAL(&s_mux);
    if (measured) {
        xSemaphoreGive(s_measured);
    }

    /* Rate and noise, task only. */
    s_rate_count++;
    if (now - s_rate_t0 >= 1000000) {
        taskENTER_CRITICAL(&s_mux);
        s_st.rate_sps = s_rate_count;
        taskEXIT_CRITICAL(&s_mux);
        s_rate_count = 0;
        s_rate_t0 = now;
    }
    const double avg = s_st.average; /* written by this task only */
    s_noise_sum += raw;
    s_noise_sq += (double)raw * raw;
    s_noise_avg_sum += avg;
    s_noise_avg_sq += avg * avg;
    if (++s_noise_n == NOISE_BLOCK) {
        const double mean = s_noise_sum / s_noise_n;
        const double var = s_noise_sq / s_noise_n - mean * mean;
        const double mean_avg = s_noise_avg_sum / s_noise_n;
        const double var_avg = s_noise_avg_sq / s_noise_n - mean_avg * mean_avg;
        taskENTER_CRITICAL(&s_mux);
        s_st.noise_counts = var > 0 ? (float)sqrt(var) : 0.0f;
        s_st.noise_avg_counts = var_avg > 0 ? (float)sqrt(var_avg) : 0.0f;
        taskEXIT_CRITICAL(&s_mux);
        s_noise_sum = s_noise_sq = s_noise_avg_sum = s_noise_avg_sq = 0;
        s_noise_n = 0;
    }
}

/* The registers read back as written: the bits are in step and the converter has its supply. Twice, for
 * one disturbed transfer. If not, `got` (may be NULL) is what came back last. */
static bool link_ok(uint8_t got[4])
{
    const uint8_t cfg[4] = {reg0(), reg1(), reg2(), reg3()};
    const uint8_t tx[5] = {CMD_RREG(0, 4), 0, 0, 0, 0};
    for (int i = 0; i < 2; i++) {
        uint8_t rx[5] = {0};
        if (xfer(tx, rx, sizeof(rx)) == ESP_OK && memcmp(&rx[1], cfg, sizeof(cfg)) == 0) {
            return true;
        }
        if (got) {
            memcpy(got, &rx[1], sizeof(cfg));
        }
    }
    return false;
}

/* `found` with what depends on it: the average and a tare or measurement under way start over, without
 * the samples from before. */
static void link_set(bool ok)
{
    taskENTER_CRITICAL(&s_mux);
    s_st.found = ok;
    s_st.link_errors += !ok;
    s_ring_n = 0;
    s_ring_i = 0;
    s_ring_sum = 0;
    s_acc_count = 0;
    s_acc_sum = 0;
    taskEXIT_CRITICAL(&s_mux);
}

static void loadcell_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(spi_device_acquire_bus(s_spi, portMAX_DELAY));
    s_rate_t0 = esp_timer_get_time();
    int32_t prev = 0;
    int same = 0, check = 0, late = 0, doubt = 0;
    uint8_t got[4] = {0}; /* the registers as they came back when in doubt */
    bool fresh = true;    /* no sample yet since it was set up: nothing to compare the next one with */
    bool dropped = false; /* the sample before was left out */
    bool told = !s_st.found; /* the log has it already */
    int64_t up_since = 0;
    for (;;) {
        if (s_diag_req) {
            s_diag_req = false;
            s_diag_err = diag_run(&s_diag);
            if (configure(false) != ESP_OK) {
                link_set(false);
            }
            fresh = true;
            (void)ulTaskNotifyTake(pdTRUE, 0); /* a result of the other settings */
            xSemaphoreGive(s_diag_done);
        }
        if (!s_st.found) { /* written by this task only */
            const bool again = esp_timer_get_time() - up_since < RETRY_MS * 1000; /* it did not last */
            vTaskDelay(pdMS_TO_TICKS(told || again ? RETRY_MS : QUIET_MS));
            if (configure(false) == ESP_OK) {
                (void)ulTaskNotifyTake(pdTRUE, 0);
                fresh = true;
                doubt = 0;
                told = false;
                up_since = esp_timer_get_time();
                link_set(true);
                ESP_LOGW(TAG, "ADS1220 answers, converting");
            } else {
                told = true;
            }
            continue;
        }
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(WAIT_MS)) == 0) {
            /* No result for a while, whatever level DRDY is at: unplugged, brown-out, no supply. Once or
             * twice with a converter that still answers: this program was late, not the converter. */
            if (++late < LATE_MAX && link_ok(NULL)) {
                continue;
            }
            late = 0;
            ESP_LOGW(TAG, "ADS1220 stopped converting: no force until it answers (check its supply and wires)");
            link_set(false);
            continue;
        }
        late = 0;
        static const uint8_t zeros[3] = {0, 0, 0};
        uint8_t rx[3];
        if (xfer(zeros, rx, sizeof(rx)) != ESP_OK) {
            taskENTER_CRITICAL(&s_mux);
            s_st.read_errors++;
            taskEXIT_CRITICAL(&s_mux);
            continue;
        }
        int32_t raw = (int32_t)((uint32_t)rx[0] << 16 | (uint32_t)rx[1] << 8 | rx[2]);
        if (raw & 0x800000) {
            raw -= 0x1000000; /* sign of the 24-bit result */
        }
        const int64_t now = esp_timer_get_time();
        const int32_t moved = raw > prev ? raw - prev : prev - raw;
        const bool jump = !fresh && moved > JUMP_COUNTS;
        same = !fresh && raw == prev ? same + 1 : 0;
        taskENTER_CRITICAL(&s_mux);
        const bool zeroes = s_acc != ACC_NONE && s_acc_count + 1 >= s_acc_n; /* a slip stays: all its samples */
        taskEXIT_CRITICAL(&s_mux);
        if (fresh || moved > LOOK_COUNTS || zeroes || same >= SAME_MAX || doubt || ++check >= CHECK_EVERY) {
            check = 0;
            if (!link_ok(got)) {
                const bool close = !fresh && moved <= LOOK_COUNTS && same < SAME_MAX;
                if (++doubt >= DOUBT_MAX) {
                    ESP_LOGW(TAG, "ADS1220 out of step (sample %" PRId32 " after %" PRId32 ", registers %02X %02X %02X "
                             "%02X): no force until it is set up again (check CS, SCLK, 3.3 V, and AGND to DGND)", raw,
                             prev, got[0], got[1], got[2], got[3]);
                    link_set(false);
                    continue;
                }
                if (!close || zeroes) {
                    continue; /* not taken before a look that is right */
                }
            } else {
                if (doubt) {
                    ESP_LOGW(TAG, "ADS1220 registers read back wrong %d time(s), %02X %02X %02X %02X, the samples stayed "
                             "right (%" PRId32 "): force kept", doubt, got[0], got[1], got[2], got[3], raw);
                    taskENTER_CRITICAL(&s_mux);
                    s_st.link_doubts++;
                    taskEXIT_CRITICAL(&s_mux);
                }
                doubt = 0;
                same = 0;
            }
        }
        if (jump && !dropped) {
            dropped = true; /* one disturbed transfer; a force that is really there is in the next one too */
            continue;
        }
        dropped = false;
        fresh = false;
        prev = raw;
        take_sample(raw, now);
    }
}

/* ---- API ---- */

void loadcell_status(loadcell_status_t *out)
{
    const int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_mux);
    *out = s_st;
    const int64_t age = s_last_us ? (now - s_last_us) / 1000 : INT32_MAX;
    taskEXIT_CRITICAL(&s_mux);
    out->age_ms = age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
    out->running = out->found && out->samples > 0 && out->age_ms < LOADCELL_STALE_MS;
    out->calibrated = out->counts_per_gf != 0.0f;
}

bool loadcell_read_gf(float *gf)
{
    const int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_mux);
    const bool ok = s_st.found && s_ring_n > 0 && s_st.counts_per_gf != 0.0f && !s_st.saturated && s_last_us &&
                    now - s_last_us < LOADCELL_STALE_MS * 1000;
    *gf = s_st.gf;
    taskEXIT_CRITICAL(&s_mux);
    return ok;
}

esp_err_t loadcell_diagnose(loadcell_diag_t *out, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(s_diag_done, ESP_ERR_INVALID_STATE, TAG, "not started");
    (void)xSemaphoreTake(s_diag_done, 0);
    s_diag_req = true;
    if (xSemaphoreTake(s_diag_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    *out = s_diag;
    return s_diag_err;
}

void loadcell_tare(void)
{
    taskENTER_CRITICAL(&s_mux);
    if (s_acc != ACC_MEASURE) {
        s_acc = ACC_TARE;
        s_acc_n = CONFIG_LOADCELL_TARE_SAMPLES;
        s_acc_count = 0;
        s_acc_sum = 0;
        s_st.taring = true;
    }
    taskEXIT_CRITICAL(&s_mux);
}

esp_err_t loadcell_average(int n, uint32_t timeout_ms, int32_t *out)
{
    ESP_RETURN_ON_FALSE(n > 0 && out, ESP_ERR_INVALID_ARG, TAG, "bad argument");
    ESP_RETURN_ON_FALSE(s_measured, ESP_ERR_INVALID_STATE, TAG, "not started");
    (void)xSemaphoreTake(s_measured, 0); /* drop a result nobody waited for */
    taskENTER_CRITICAL(&s_mux);
    const bool busy = s_acc == ACC_MEASURE; /* a tare in progress is cancelled */
    if (!busy) {
        s_st.taring = false;
        s_acc = ACC_MEASURE;
        s_acc_n = n;
        s_acc_count = 0;
        s_acc_sum = 0;
    }
    taskEXIT_CRITICAL(&s_mux);
    ESP_RETURN_ON_FALSE(!busy, ESP_ERR_INVALID_STATE, TAG, "a tare or measurement is running");
    if (xSemaphoreTake(s_measured, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        taskENTER_CRITICAL(&s_mux);
        if (s_acc == ACC_MEASURE) {
            s_acc = ACC_NONE;
        }
        taskEXIT_CRITICAL(&s_mux);
        return ESP_ERR_TIMEOUT;
    }
    taskENTER_CRITICAL(&s_mux);
    *out = s_acc_result;
    taskEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

esp_err_t loadcell_measure_begin(int n)
{
    ESP_RETURN_ON_FALSE(n > 0, ESP_ERR_INVALID_ARG, TAG, "bad argument");
    taskENTER_CRITICAL(&s_mux);
    const bool busy = s_acc == ACC_MEASURE;
    if (!busy) {
        s_st.taring = false; /* a tare in progress is cancelled */
        s_acc = ACC_MEASURE;
        s_acc_n = n;
        s_acc_count = 0;
        s_acc_sum = 0;
        s_acc_done = false;
    }
    taskEXIT_CRITICAL(&s_mux);
    return busy ? ESP_ERR_INVALID_STATE : ESP_OK;
}

bool loadcell_measure_poll(int32_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    const bool done = s_acc_done;
    if (done) {
        *out = s_acc_result;
        s_acc_done = false;
    }
    taskEXIT_CRITICAL(&s_mux);
    return done;
}

float loadcell_scale_from_sheet(float capacity_gf, float mv_per_v)
{
    if (!(capacity_gf > 0.0f) || !(mv_per_v > 0.0f)) {
        return 0.0f;
    }
    /* code = Vin / Vref * gain * 2^23, Vin = rated output * excitation * F / capacity. Ratiometric
     * (the bridge fed from the reference): excitation = Vref. Internal 2.048 V reference: the bridge
     * is assumed on the 3.3 V supply. */
#if CONFIG_LOADCELL_VREF == 0
    const double exc_per_ref = 3.3 / 2.048;
#else
    const double exc_per_ref = 1.0;
#endif
    const double gain = (double)(1u << CONFIG_LOADCELL_GAIN_CODE);
    return (float)(mv_per_v * 1e-3 * exc_per_ref * gain * 8388608.0 / capacity_gf);
}

static esp_err_t cal_save(void);

int loadcell_samples(uint32_t *next, loadcell_sample_t *out, int max)
{
    int n = 0;
    taskENTER_CRITICAL(&s_mux);
    const float scale = s_st.counts_per_gf;
    const int32_t zero = s_st.zero;
    if (s_hist_n - *next > HIST) {
        *next = s_hist_n - HIST;
    }
    while (*next != s_hist_n && n < max) {
        const uint32_t k = *next % HIST;
        out[n].t_us = s_hist[k].t_us;
        out[n].gf = scale != 0.0f ? (float)(s_hist[k].raw - zero) / scale : 0.0f;
        out[n].avg_gf = scale != 0.0f ? (float)(s_hist[k].avg - zero) / scale : 0.0f;
        n++;
        (*next)++;
    }
    taskEXIT_CRITICAL(&s_mux);
    return scale != 0.0f ? n : 0;
}

esp_err_t loadcell_set_filter(int n)
{
    ESP_RETURN_ON_FALSE(n >= 1 && n <= FILTER_MAX, ESP_ERR_INVALID_ARG, TAG, "filter 1..%d", FILTER_MAX);
    taskENTER_CRITICAL(&s_mux);
    s_filter_n = n;
    s_ring_n = 0; /* refill from the next sample */
    s_ring_i = 0;
    s_ring_sum = 0;
    taskEXIT_CRITICAL(&s_mux);
    return cal_save();
}

int loadcell_filter(void)
{
    return s_filter_n;
}

esp_err_t loadcell_capture(int32_t *buf, int n, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(buf != NULL && n > 0, ESP_ERR_INVALID_ARG, TAG, "bad argument");
    taskENTER_CRITICAL(&s_mux);
    s_cap_i = 0;
    s_cap_n = n;
    s_cap_buf = buf;
    taskEXIT_CRITICAL(&s_mux);
    const int64_t end = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    int got;
    do {
        vTaskDelay(pdMS_TO_TICKS(20));
        taskENTER_CRITICAL(&s_mux);
        got = s_cap_i;
        taskEXIT_CRITICAL(&s_mux);
    } while (got < n && esp_timer_get_time() < end);
    taskENTER_CRITICAL(&s_mux);
    s_cap_buf = NULL;
    taskEXIT_CRITICAL(&s_mux);
    return got < n ? ESP_ERR_TIMEOUT : ESP_OK;
}

void loadcell_sheet(float *capacity_gf, float *mv_per_v)
{
    taskENTER_CRITICAL(&s_mux);
    *capacity_gf = s_capacity_gf;
    *mv_per_v = s_mv_per_v;
    taskEXIT_CRITICAL(&s_mux);
}

static esp_err_t cal_save(void)
{
    cal_blob_t b = {.version = CAL_VERSION};
    taskENTER_CRITICAL(&s_mux);
    b.filter_n = (uint16_t)s_filter_n;
    b.counts_per_gf = s_st.counts_per_gf;
    b.zero = s_st.zero;
    b.capacity_gf = s_capacity_gf;
    b.mv_per_v = s_mv_per_v;
    taskEXIT_CRITICAL(&s_mux);
    return machine_store_save(CAL_KEY, &b, sizeof(b));
}

esp_err_t loadcell_set_calibration(float counts_per_gf, int32_t zero)
{
    ESP_RETURN_ON_FALSE(counts_per_gf != 0.0f && isfinite(counts_per_gf), ESP_ERR_INVALID_ARG, TAG, "scale 0");
    taskENTER_CRITICAL(&s_mux);
    s_st.counts_per_gf = counts_per_gf;
    s_st.zero = zero;
    taskEXIT_CRITICAL(&s_mux);
    return cal_save();
}

esp_err_t loadcell_calibrate_sheet(float capacity_gf, float mv_per_v, bool negative)
{
    const float scale = loadcell_scale_from_sheet(capacity_gf, mv_per_v);
    ESP_RETURN_ON_FALSE(scale > 0.0f && isfinite(scale), ESP_ERR_INVALID_ARG, TAG, "capacity or rated output");
    taskENTER_CRITICAL(&s_mux);
    if (s_st.saturated) {
        taskEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_capacity_gf = capacity_gf;
    s_mv_per_v = mv_per_v;
    s_st.counts_per_gf = negative ? -scale : scale;
    if (s_ring_n) {
        s_st.zero = s_st.average; /* no load on the probe now; the cycle tares before every press anyway */
    }
    taskEXIT_CRITICAL(&s_mux);
    return cal_save();
}

esp_err_t loadcell_start(void)
{
    ESP_RETURN_ON_FALSE(s_task == NULL, ESP_ERR_INVALID_STATE, TAG, "already started");
    s_measured = xSemaphoreCreateBinary();
    s_diag_done = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_measured && s_diag_done, ESP_ERR_NO_MEM, TAG, "semaphore");

    cal_blob_t b = {0};
    if (machine_store_load(CAL_KEY, &b, sizeof(b)) == ESP_OK && b.version == CAL_VERSION && isfinite(b.counts_per_gf)) {
        s_st.counts_per_gf = b.counts_per_gf;
        s_st.zero = b.zero;
        if (b.capacity_gf > 0.0f && b.mv_per_v > 0.0f) {
            s_capacity_gf = b.capacity_gf;
            s_mv_per_v = b.mv_per_v;
        }
        if (b.filter_n >= 1 && b.filter_n <= FILTER_MAX) {
            s_filter_n = b.filter_n;
        }
    } else if (machine_store_load(CAL_KEY, &b, CAL_V1_SIZE) == ESP_OK && b.version == 1 && isfinite(b.counts_per_gf)) {
        s_st.counts_per_gf = b.counts_per_gf;
        s_st.zero = b.zero;
    }

    const spi_bus_config_t bus = {
        .sclk_io_num = BOARD_ADC_SCLK_GPIO,
        .mosi_io_num = BOARD_ADC_MOSI_GPIO,
        .miso_io_num = BOARD_ADC_MISO_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(BOARD_ADC_SPI_HOST, &bus, SPI_DMA_DISABLED), TAG, "SPI bus");
    const spi_device_interface_config_t dev = {
        .mode = 1,
        .clock_speed_hz = CONFIG_LOADCELL_SPI_HZ,
        .spics_io_num = BOARD_ADC_CS_GPIO,
        .queue_size = 1,
        .cs_ena_pretrans = 1, /* t_CSSC >= 50 ns before the first SCLK */
        .cs_ena_posttrans = 1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(BOARD_ADC_SPI_HOST, &dev, &s_spi), TAG, "SPI device");

    esp_err_t err = configure(true);
    taskENTER_CRITICAL(&s_mux);
    s_st.found = err == ESP_OK;
    taskEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "ADS1220 %s: registers %02X %02X %02X %02X, SPI %d Hz, %s", err == ESP_OK ? "running" : "NOT FOUND",
             reg0(), reg1(), reg2(), reg3(), CONFIG_LOADCELL_SPI_HZ,
             s_st.counts_per_gf != 0.0f ? "calibrated" : "not calibrated ('lc' on the console)");

    const gpio_config_t drdy = {
        .pin_bit_mask = 1ULL << BOARD_ADC_DRDY_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, /* DRDY is push-pull; the pull-up keeps it high when unplugged */
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&drdy), TAG, "DRDY pin");
    err = gpio_install_isr_service(0);
    ESP_RETURN_ON_FALSE(err == ESP_OK || err == ESP_ERR_INVALID_STATE, err, TAG, "GPIO ISR service");
    /* Core 0: the interrupt is installed on the calling core (app_main), never on EtherCAT's. */
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(loadcell_task, "loadcell", TASK_STACK, NULL, TASK_PRIO, &s_task, 0) ==
                            pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(BOARD_ADC_DRDY_GPIO, drdy_isr, NULL), TAG, "DRDY interrupt");
#if CONFIG_APP_ECAT_CONSOLE
    ESP_RETURN_ON_ERROR(loadcell_console_register(), TAG, "console");
#endif
    return ESP_OK;
}
