/*
 * Load cell on an ADS1220 24-bit ADC (SPI, DRDY interrupt), pins in board_pins.h.
 *
 * The ADC converts continuously (Kconfig: input pair, gain, rate, reference). A task on core 0
 * reads every sample when DRDY falls, keeps a short moving average, and turns it into gram-force
 * with the stored calibration:
 *     gf = (average - zero) / counts_per_gf
 * `zero` is set by a tare (the inspection cycle tares before every press) and starts from the
 * zero stored with the calibration. counts_per_gf may be negative: the sign makes a push positive.
 *
 * Calibration (console 'lc'): with no load 'lc zero', then with a known force 'lc cal <gf>'.
 * Without a calibration loadcell_read_gf() says "no reading", so the measuring cycle is refused.
 *
 * Core 0 only (console, HMI, the inspection task). Never from the EtherCAT cycle task.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool found;            /*!< The ADS1220 reads back its configuration (looked at all the time) */
    bool running;          /*!< Found, and a sample arrived within the last LOADCELL_STALE_MS */
    bool calibrated;       /*!< counts_per_gf is set */
    bool taring;           /*!< A tare is collecting samples */
    bool saturated;        /*!< `average` is at the ADC's limit: no bridge signal (open or wrong wire), no force */
    int32_t raw;           /*!< Last sample, ADC counts (24-bit, signed) */
    int32_t average;       /*!< Moving average of the last CONFIG_LOADCELL_FILTER_SAMPLES samples */
    int32_t zero;          /*!< Counts at zero force */
    float counts_per_gf;   /*!< Calibration, 0 = none */
    float gf;              /*!< Force from `average`, 0 without a calibration */
    float noise_counts;    /*!< Standard deviation of the samples over the last block (~0.5 s) */
    float noise_avg_counts; /*!< The same of `average`: the noise left in the force */
    uint32_t samples;      /*!< Since start-up */
    uint32_t rate_sps;     /*!< Samples in the last full second */
    uint32_t age_ms;       /*!< Since the last sample */
    uint32_t read_errors;  /*!< SPI transfers that failed */
    uint32_t link_errors;  /*!< Times the ADS1220 stopped or lost step since start-up, and was set up again */
    uint32_t link_doubts;  /*!< Times its registers read back wrong and then right again: the force was kept */
} loadcell_status_t;

#define LOADCELL_STALE_MS 20 /*!< No sample for this long: the reading is not valid */

/** Set up SPI, configure and start the ADS1220, start the task. Call once from core 0. */
esp_err_t loadcell_start(void);

void loadcell_status(loadcell_status_t *out);

/** Force since the last tare. @return false if the ADS1220 does not answer or has lost step, or the reading
 *  is stale, saturated or not calibrated */
bool loadcell_read_gf(float *gf);

/** Zero the reading with the next CONFIG_LOADCELL_TARE_SAMPLES samples (returns at once). A
 *  saturated average is not taken: the zero stays as it was. */
void loadcell_tare(void);

/**
 * Average of the next `n` samples (blocks up to `timeout_ms`), in counts.
 * @return ESP_ERR_TIMEOUT if the samples did not come, ESP_ERR_INVALID_STATE if not running
 */
esp_err_t loadcell_average(int n, uint32_t timeout_ms, int32_t *out);

/**
 * Set and store the calibration: `counts_per_gf` (non-zero) and the counts at zero force.
 * The zero becomes the current zero too.
 */
esp_err_t loadcell_set_calibration(float counts_per_gf, int32_t zero);

/** Start averaging the next `n` samples without waiting (HMI). ESP_ERR_INVALID_STATE if one runs. */
esp_err_t loadcell_measure_begin(int n);
/** @return true once, with the average of loadcell_measure_begin() in `out` */
bool loadcell_measure_poll(int32_t *out);

/**
 * Scale in counts/gf from the load cell's data: capacity (gf) and rated output (mV/V), for the
 * ADS1220 gain and reference of Kconfig (ratiometric). Good to the tolerance of the rated output
 * (the value printed on the cell is usually its own, measured) and of the ADC gain.
 * @return 0 if an argument is not above 0
 */
float loadcell_scale_from_sheet(float capacity_gf, float mv_per_v);

/**
 * Calibrate without a weight: scale from the data (negative: a push lowers the counts), zero =
 * the reading now (no load on the probe). Capacity and rated output are stored with it.
 * @return ESP_ERR_INVALID_STATE (nothing changed) while the ADC is saturated
 */
esp_err_t loadcell_calibrate_sheet(float capacity_gf, float mv_per_v, bool negative);

/** A raw sample with its time, in gf since the last tare (unfiltered). */
typedef struct {
    uint32_t t_us; /*!< esp_timer time when it was read, us (wraps) */
    float gf;      /*!< This sample alone */
    float avg_gf;  /*!< The live force after it (moving average, loadcell_filter()) */
} loadcell_sample_t;

/**
 * The samples after `*next` (a counter the caller keeps, start at 0), oldest first, at most `max`.
 * The last 256 are kept: a caller that falls further behind skips the older ones.
 * @return how many, 0 when not calibrated
 */
int loadcell_samples(uint32_t *next, loadcell_sample_t *out, int max);

/** Moving-average length of the live force, 1..64 samples, stored with the calibration (until
 *  set: CONFIG_LOADCELL_FILTER_SAMPLES). ESP_ERR_INVALID_ARG out of range; else the store result. */
esp_err_t loadcell_set_filter(int n);
int loadcell_filter(void);

/** Copy the next `n` raw samples into `buf` (blocks up to `timeout_ms`): noise analysis. */
esp_err_t loadcell_capture(int32_t *buf, int n, uint32_t timeout_ms);

/** Voltages at the ADS1220's pins, to find a wrong or open load-cell wire. */
typedef struct {
    float avdd;       /*!< AVDD - AVSS, V (internal reference) */
    float ain0, ain1; /*!< To AVSS, V. Both about avdd / 2 with a bridge wired right */
    float source_ohm; /*!< Between AIN0 and AIN1 as the 10 uA burn-out sources see it; >= 1e5: open */
    float short_uv;   /*!< Inputs shorted inside the chip, gain of Kconfig: the ADC's own offset, uV */
} loadcell_diag_t;

/** Measure them: the force reading stops for about 0.2 s (no valid reading), so not during a cycle. */
esp_err_t loadcell_diagnose(loadcell_diag_t *out, uint32_t timeout_ms);

/** Capacity (gf) and rated output (mV/V) last stored, or those of the fitted cell. */
void loadcell_sheet(float *capacity_gf, float *mv_per_v);

/** Register the console command 'lc'. loadcell_start() does it when the console is built in. */
esp_err_t loadcell_console_register(void);

#ifdef __cplusplus
}
#endif
