/*
 * Console command 'lc': load-cell status, tare and calibration (console task, core 0).
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_console.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "loadcell.h"

#define CAL_SAMPLES 500 /* about 0.5 s at 1000 SPS */

static void usage(void)
{
    printf("lc                     status: raw counts, force, rate, noise, calibration\n"
           "lc watch [s]           print the force 10 times a second (default 5 s)\n"
           "lc diag                voltages at the ADC pins: finds a wrong or open load-cell wire\n"
           "lc tare                zero the force now\n"
           "lc filter [n]          moving average of the live force, 1..64 samples (stored)\n"
           "lc dump [n]            print n raw samples, one per line (default 2048, max 8192)\n"
           "lc zero                no load on the probe: measure and store the zero\n"
           "lc cal <gf>            a known force <gf> on the probe: compute and store the scale\n"
           "lc scale <counts/gf>   set the scale by hand (keeps the zero)\n"
           "lc sheet <gf> <mV/V>   no weight: scale from the cell's capacity and rated output, zero now\n"
           "                       (e.g. lc sheet 2039.4 2.0); a negative mV/V flips the sign\n");
}

static void print_status(void)
{
    loadcell_status_t s;
    loadcell_status(&s);
    printf("ADS1220 %s | %s | %" PRIu32 " SPS | %" PRIu32 " samples, last %" PRIu32 " ms ago, %" PRIu32 " SPI errors, "
           "lost %" PRIu32 " times, in doubt %" PRIu32 " times\n",
           s.found ? "found" : "NOT FOUND", s.running ? "running" : "NO SAMPLES", s.rate_sps, s.samples, s.age_ms,
           s.read_errors, s.link_errors, s.link_doubts);
    printf("raw %" PRId32 ", average %" PRId32 " (%d samples), zero %" PRId32 ", noise %.1f counts rms per sample, "
           "%.1f in the average\n",
           s.raw, s.average, loadcell_filter(), s.zero, (double)s.noise_counts, (double)s.noise_avg_counts);
    if (s.saturated) {
        printf("NO BRIDGE SIGNAL: the ADC is at its limit (open or wrong load-cell wire). Type 'lc diag'.\n");
    } else if (s.calibrated) {
        printf("force %.2f gf (scale %.4f counts/gf, noise %.3f gf rms, %.3f per sample)%s\n", (double)s.gf,
               (double)s.counts_per_gf, (double)fabsf(s.noise_avg_counts / s.counts_per_gf),
               (double)fabsf(s.noise_counts / s.counts_per_gf), s.taring ? ", taring" : "");
    } else {
        printf("NOT CALIBRATED: 'lc zero' with no load, then 'lc cal <gf>' with a known force.\n");
    }
}

static int diag(void)
{
    loadcell_diag_t d;
    const esp_err_t err = loadcell_diagnose(&d, 1000);
    if (err != ESP_OK) {
        printf("Diagnosis failed (%s).\n", esp_err_to_name(err));
        return 1;
    }
    const double a = d.avdd > 0.1f ? d.ain0 / d.avdd : 0, b = d.avdd > 0.1f ? d.ain1 / d.avdd : 0;
    printf("AVDD %.3f V | AIN0 %.3f V (%.0f %% of AVDD) | AIN1 %.3f V (%.0f %%) | right: both about 50 %%\n",
           (double)d.avdd, (double)d.ain0, a * 100, (double)d.ain1, b * 100);
    if (d.source_ohm >= 1e5f) {
        printf("AIN0 to AIN1: OPEN\n");
    } else {
        printf("AIN0 to AIN1: about %.0f ohm\n", (double)d.source_ohm);
    }
    printf("ADC offset with shorted inputs %.1f uV\n", (double)d.short_uv);
    return 0;
}

static int cmd_lc(int argc, char **argv)
{
    if (argc == 1) {
        print_status();
        return 0;
    }
    const char *op = argv[1];
    loadcell_status_t s;
    loadcell_status(&s);

    if (strcmp(op, "watch") == 0 && argc <= 3) {
        const int secs = argc == 3 ? atoi(argv[2]) : 5;
        for (int i = 0; i < (secs > 0 && secs <= 600 ? secs : 5) * 10; i++) {
            loadcell_status(&s);
            if (s.calibrated) {
                printf("%8.2f gf   raw %" PRId32 "\n", (double)s.gf, s.average);
            } else {
                printf("raw %" PRId32 "\n", s.average);
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        return 0;
    }
    if (strcmp(op, "filter") == 0 && argc <= 3) {
        if (argc == 3) {
            const esp_err_t err = loadcell_set_filter(atoi(argv[2]));
            if (err == ESP_ERR_INVALID_ARG) {
                usage();
                return 1;
            }
            if (err != ESP_OK) {
                printf("set, but not stored (%s)\n", esp_err_to_name(err));
            }
        }
        printf("filter %d samples\n", loadcell_filter());
        return 0;
    }
    if (strcmp(op, "dump") == 0 && argc <= 3) {
        const int n = argc == 3 ? atoi(argv[2]) : 2048;
        if (n < 1 || n > 8192) {
            usage();
            return 1;
        }
        int32_t *buf = malloc((size_t)n * sizeof(int32_t));
        if (buf == NULL) {
            printf("no memory\n");
            return 1;
        }
        const esp_err_t err = loadcell_capture(buf, n, (uint32_t)n * 2 + 500);
        loadcell_status(&s);
        printf("DUMP %d %" PRIu32 "\n", n, s.rate_sps);
        for (int i = 0; i < n; i++) {
            printf("%" PRId32 "\n", buf[i]);
        }
        printf("END %s\n", esp_err_to_name(err));
        free(buf);
        return 0;
    }
    if (strcmp(op, "diag") == 0 && argc == 2) {
        return diag();
    }
    if (s.saturated && (strcmp(op, "tare") == 0 || strcmp(op, "zero") == 0 || strcmp(op, "cal") == 0 ||
                        strcmp(op, "sheet") == 0)) {
        printf("Refused: the ADC is at its limit, there is no bridge signal. Type 'lc diag'.\n");
        return 1;
    }
    if (strcmp(op, "tare") == 0 && argc == 2) {
        loadcell_tare();
        vTaskDelay(pdMS_TO_TICKS(100));
        print_status();
        return 0;
    }
    if (strcmp(op, "zero") == 0 && argc == 2) {
        int32_t zero;
        esp_err_t err = loadcell_average(CAL_SAMPLES, 3000, &zero);
        if (err != ESP_OK) {
            printf("No samples (%s).\n", esp_err_to_name(err));
            return 1;
        }
        /* Keep the scale; with none yet, store only the zero in RAM until 'lc cal'. */
        if (s.calibrated) {
            err = loadcell_set_calibration(s.counts_per_gf, zero);
            printf("Zero %" PRId32 " stored%s.\n", zero, err == ESP_OK ? "" : " in RAM only (store full)");
        } else {
            loadcell_tare();
            printf("Zero %" PRId32 " measured. Now put a known force on the probe and type 'lc cal <gf>'.\n", zero);
        }
        return 0;
    }
    if (strcmp(op, "cal") == 0 && argc == 3) {
        const double gf = strtod(argv[2], NULL);
        if (!(fabs(gf) >= 1.0)) {
            printf("Give the known force in gf (at least 1).\n");
            return 1;
        }
        int32_t loaded;
        esp_err_t err = loadcell_average(CAL_SAMPLES, 3000, &loaded);
        if (err != ESP_OK) {
            printf("No samples (%s).\n", esp_err_to_name(err));
            return 1;
        }
        loadcell_status(&s);
        const double scale = (double)(loaded - s.zero) / gf;
        if (fabs(scale) < 1e-3) {
            printf("The reading did not change (%" PRId32 " counts at zero, %" PRId32 " now): is the force on the "
                   "probe?\n", s.zero, loaded);
            return 1;
        }
        err = loadcell_set_calibration((float)scale, s.zero);
        printf("Scale %.4f counts/gf %s.\n", scale, err == ESP_OK ? "stored" : "set, but not stored");
        print_status();
        return 0;
    }
    if (strcmp(op, "sheet") == 0 && argc == 4) {
        const double cap = strtod(argv[2], NULL), mv = strtod(argv[3], NULL);
        const esp_err_t err = loadcell_calibrate_sheet((float)cap, (float)fabs(mv), mv < 0);
        if (err == ESP_ERR_INVALID_ARG) {
            usage();
            return 1;
        }
        printf("Scale %.4f counts/gf from %.0f gf, %.4f mV/V %s.\n", (double)loadcell_scale_from_sheet((float)cap,
               (float)fabs(mv)) * (mv < 0 ? -1 : 1), cap, fabs(mv), err == ESP_OK ? "stored" : "set, but not stored");
        print_status();
        return 0;
    }
    if (strcmp(op, "scale") == 0 && argc == 3) {
        const double scale = strtod(argv[2], NULL);
        if (!(fabs(scale) > 0.0) || !isfinite(scale)) {
            usage();
            return 1;
        }
        esp_err_t err = loadcell_set_calibration((float)scale, s.zero);
        printf("Scale %.4f counts/gf %s.\n", scale, err == ESP_OK ? "stored" : "set, but not stored");
        return 0;
    }
    usage();
    return 1;
}

esp_err_t loadcell_console_register(void)
{
    static const esp_console_cmd_t cmd = {
        .command = "lc",
        .help = "Load cell (ADS1220): 'lc' status, 'lc watch [s]', 'lc tare', 'lc zero', 'lc cal <gf>', "
                "'lc scale <counts/gf>'",
        .func = cmd_lc,
    };
    return esp_console_cmd_register(&cmd);
}
