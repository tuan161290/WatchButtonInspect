/*
 * Test of components/loadcell/loadcell.c against a simulated ADS1220 that follows SCLK bit by bit: false clock
 * edges with and without a working CS, loss of the supply, one disturbed sample. About 12 s. Linux only; with the
 * cross compiler of the Lume build and qemu (luckfox/test/loadcell_test.sh runs it):
 *
 *     exit code 0 when every check passes
 */

#define _GNU_SOURCE
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "loadcell.h"
#include "machine_store.h"

#define SCALE 378.3151f
#define ZERO  (-800)

/* ---- The converter ---- */

static pthread_mutex_t g_mx = PTHREAD_MUTEX_INITIALIZER;
static struct {
    bool power, cs_works, converting;
    uint8_t reg[4];
    uint32_t in;       /* bits of the command or register byte so far */
    int in_n;
    int wr_n, wr_reg;  /* register bytes still to come */
    uint64_t out;      /* next bit out: bit 63 */
    int left;          /* bits of `out` still to come; the newest result follows only then, so a slip stays */
    uint32_t result;
    int64_t last_sclk; /* us */
    double gf;
    int spike;         /* counts added to one sample */
    int bad_looks;     /* so many reads of the registers come back wrong, the samples do not */
} g = {.power = true, .cs_works = true};
static gpio_isr_t g_isr;
static void *g_isr_arg;

static void byte_in(uint8_t b)
{
    if (g.wr_n > 0) {
        g.reg[g.wr_reg++ & 3] = b;
        g.wr_n--;
    } else if ((b & 0xFE) == 0x06) {
        memset(g.reg, 0, sizeof(g.reg));
        g.converting = false;
    } else if ((b & 0xFE) == 0x08) {
        g.converting = true;
    } else if ((b & 0xF0) == 0x20) {
        g.out = 0;
        for (int i = 0; i <= (b & 3); i++) {
            g.out |= (uint64_t)g.reg[((b >> 2) + i) & 3] << (56 - 8 * i);
        }
        g.left = 8 * ((b & 3) + 1);
        if (g.bad_looks > 0) {
            g.bad_looks--;
            g.out = g.out >> 3 | (uint64_t)5 << 61;
        }
        return;
    } else if ((b & 0xF0) == 0x40) {
        g.wr_n = (b & 3) + 1;
        g.wr_reg = (b >> 2) & 3;
    } else {
        return; /* no command */
    }
    g.left = 0;
}

static int sclk(int din)
{
    if (g.left == 0) {
        g.out = (uint64_t)g.result << 40;
        g.left = 24;
    }
    const int out = (int)(g.out >> 63);
    g.out <<= 1;
    g.left--;
    g.in = (g.in << 1 | (uint32_t)din) & 0xFF;
    if (++g.in_n == 8) {
        g.in_n = 0;
        byte_in((uint8_t)g.in);
    }
    return out;
}

static void link_reset(void)
{
    g.in_n = 0;
    g.wr_n = 0;
    g.left = 0;
}

esp_err_t spi_bus_initialize(spi_host_device_t h, const spi_bus_config_t *c, int d) { (void)h; (void)c; (void)d; return ESP_OK; }
esp_err_t spi_bus_add_device(spi_host_device_t h, const spi_device_interface_config_t *c, spi_device_handle_t *out)
{
    (void)h; (void)c;
    *out = (spi_device_handle_t)&g;
    return ESP_OK;
}
esp_err_t spi_device_polling_transmit(spi_device_handle_t dev, spi_transaction_t *t)
{
    (void)dev;
    pthread_mutex_lock(&g_mx);
    const int64_t now = esp_timer_get_time();
    if (g.cs_works || now - g.last_sclk > 55000) {
        link_reset();
    }
    g.last_sclk = now;
    const uint8_t *tx = t->tx_buffer;
    uint8_t *rx = t->rx_buffer;
    for (size_t i = 0; i < t->length / 8; i++) {
        uint8_t r = 0;
        for (int b = 7; b >= 0; b--) {
            r = (uint8_t)(r << 1 | (g.power ? sclk(tx ? tx[i] >> b & 1 : 0) : 0));
        }
        if (rx) {
            rx[i] = r;
        }
    }
    pthread_mutex_unlock(&g_mx);
    return ESP_OK;
}

static void *convert(void *arg)
{
    (void)arg;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    uint32_t rng = 1;
    for (;;) {
        next.tv_nsec += 1000000;
        if (next.tv_nsec >= 1000000000) {
            next.tv_nsec -= 1000000000;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        pthread_mutex_lock(&g_mx);
        const bool on = g.power && g.converting;
        if (on) {
            double u = 0;
            for (int i = 0; i < 6; i++) {
                rng = rng * 1103515245u + 12345u;
                u += (rng >> 8) / 16777216.0 - 0.5;
            }
            const int32_t raw = ZERO + (int32_t)(g.gf * SCALE + u * 400) + g.spike;
            g.spike = 0;
            g.result = (uint32_t)raw & 0xFFFFFF;
        }
        pthread_mutex_unlock(&g_mx);
        if (on && g_isr) {
            g_isr(g_isr_arg);
        }
    }
    return NULL;
}

esp_err_t gpio_config(const gpio_config_t *c) { (void)c; return ESP_OK; }
esp_err_t gpio_install_isr_service(int f) { (void)f; return ESP_OK; }
esp_err_t gpio_isr_handler_add(gpio_num_t p, gpio_isr_t fn, void *arg) { (void)p; g_isr_arg = arg; g_isr = fn; return ESP_OK; }
int gpio_get_level(gpio_num_t p) { (void)p; return g.power; } /* without supply the pin is held low */

esp_err_t machine_store_load(const char *key, void *buf, size_t len) { (void)key; (void)buf; (void)len; return ESP_ERR_NOT_FOUND; }
esp_err_t machine_store_save(const char *key, const void *buf, size_t len) { (void)key; (void)buf; (void)len; return ESP_OK; }
esp_err_t loadcell_console_register(void) { return ESP_OK; }

void esp_log_write(esp_log_level_t level, const char *tag, const char *format, ...)
{
    (void)level; (void)tag;
    va_list ap;
    va_start(ap, format);
    printf("      log: ");
    vprintf(format, ap);
    printf("\n");
    va_end(ap);
}
int lume_rt_cpu(void) { return -1; }

/* ---- Checks ---- */

static int s_bad, s_n;
static void check(bool ok, const char *what)
{
    s_n++;
    s_bad += !ok;
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
}

typedef struct {
    int valid, wrong, tail_valid; /* readings; valid but off by more than 25 gf; valid in the last 100 ms */
    int none;                     /* no reading */
    double last;
} watch_t;

static watch_t watch(int ms, double want)
{
    watch_t w = {0};
    const int64_t t0 = esp_timer_get_time();
    for (int64_t t; (t = esp_timer_get_time() - t0) < ms * 1000LL; usleep(1000)) {
        float gf;
        if (loadcell_read_gf(&gf)) {
            w.valid++;
            w.wrong += fabs(gf - want) > 25;
            w.tail_valid += t > (ms - 100) * 1000LL;
            w.last = gf;
        } else {
            w.none++;
        }
    }
    printf("    %d valid readings, %d of them wrong, last %.1f gf; %d times none\n", w.valid, w.wrong, w.last, w.none);
    return w;
}

static void slip(int clocks)
{
    pthread_mutex_lock(&g_mx);
    while (clocks--) {
        sclk(0);
    }
    pthread_mutex_unlock(&g_mx);
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    pthread_t th;
    pthread_create(&th, NULL, convert, NULL);
    check(loadcell_start() == ESP_OK && loadcell_set_calibration(SCALE, ZERO) == ESP_OK, "started");
    usleep(100000);
    watch_t w = watch(400, 0);
    check(w.tail_valid > 50 && w.wrong == 0, "reads 0 gf");
    g.gf = 350;
    usleep(20000);
    w = watch(200, 350);
    check(w.tail_valid > 50 && w.wrong == 0, "a step to 350 gf is followed: not taken for a fault");
    g.gf = 0;
    usleep(20000);

    printf("One disturbed sample\n");
    g.spike = 3000000;
    w = watch(200, 0);
    check(w.wrong == 0 && w.tail_valid > 50, "left out");

    printf("CS works, one false clock edge\n");
    slip(1);
    w = watch(200, 0);
    check(w.wrong == 0 && w.tail_valid > 50, "no wrong force");

    loadcell_status_t before, after;
    for (int looks = 1; looks <= 8; looks++) {
        printf("The registers read back wrong %d time(s) in a row, the samples are right\n", looks);
        g.gf = 40 * looks;
        usleep(20000);
        loadcell_status(&before);
        g.bad_looks = looks;
        w = watch(100, 40 * looks);
        loadcell_status(&after);
        check(w.wrong == 0 && w.none == 0 && after.link_errors == before.link_errors, "the force is kept");
        check(after.link_doubts == before.link_doubts + (looks >= 2), "told once it stayed so for a whole look");
    }
    printf("The registers read back wrong while the force rises, and in a tare\n");
    g.gf = 0;
    usleep(40000); /* the moving average follows */
    loadcell_status(&before);
    for (int i = 0; i < 40; i++) {
        g.gf = 10 * i;
        g.bad_looks = i % 4 == 0 ? 3 : g.bad_looks;
        usleep(5000);
        float gf;
        if (!loadcell_read_gf(&gf) || fabs(gf - g.gf) > 25) {
            s_bad++;
            printf("  FAIL at %.0f gf\n", g.gf);
        }
    }
    g.gf = 0;
    usleep(20000);
    g.bad_looks = 0;
    loadcell_tare();
    for (int i = 0; i < 60; i++) {
        g.bad_looks = i < 50 ? 2 : 0;
        usleep(3000);
    }
    usleep(150000);
    loadcell_status(&after);
    check(!after.taring && abs(after.zero - ZERO) < 400, "zeroed right");
    check(after.link_errors <= before.link_errors + 1, "not lost again and again");
    printf("The registers stay wrong, the samples look right\n");
    loadcell_status(&before);
    g.bad_looks = 1000000;
    usleep(60000);
    w = watch(200, 0);
    loadcell_status(&after);
    check(w.valid == 0 && !after.found && after.link_errors == before.link_errors + 1, "no reading");
    g.bad_looks = 0;
    usleep(700000);
    w = watch(200, 0);
    check(w.tail_valid > 50 && w.wrong == 0, "back by itself");

    g.cs_works = false;
    static const int clocks[] = {1, 3, 5, 7, 7, 7, 7};
    for (int i = 0; i < (int)(sizeof(clocks) / sizeof(clocks[0])); i++) {
        printf("CS not connected, the bits slipped by %d\n", clocks[i]);
        slip(clocks[i]);
        loadcell_tare(); /* as INIT may in that moment */
        w = watch(900, 0);
        check(w.wrong == 0, "no wrong force");
        check(w.tail_valid > 50, "in step again by itself");
        loadcell_status_t s;
        loadcell_status(&s);
        check(!s.taring && abs(s.zero - ZERO) < 400, "zeroed on good samples only");
    }

    printf("Supply lost (DRDY and DOUT low)\n");
    g.gf = 300;
    usleep(30000);
    pthread_mutex_lock(&g_mx);
    g.power = false;
    memset(g.reg, 0, sizeof(g.reg));
    g.converting = false;
    pthread_mutex_unlock(&g_mx);
    usleep(40000);
    w = watch(500, 300);
    check(w.valid == 0, "no reading, not 0.00 gf");
    loadcell_status_t s;
    loadcell_status(&s);
    check(!s.found && !s.running, "status: not found, not running");
    g.power = true;
    usleep(700000);
    w = watch(200, 300);
    check(w.tail_valid > 50 && w.wrong == 0, "back by itself with the supply");

    printf("\n%d checks, %d failed\n", s_n, s_bad);
    fflush(stdout);
    _exit(s_bad != 0);
}
