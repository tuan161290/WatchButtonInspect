/*
 * Test of machine_clock.c with luckfox/port/clock_log_lume.c: the RTC keeps or loses the time over a power-off,
 * the time is set by hand, the program is only restarted. The RTC, the system clock and the uptime are made up
 * here (--wrap). Run by clock_test.sh.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "board_rtc.h"
#include "machine_clock.h"
#include "machine_store.h"

static int s_n, s_bad;
static time_t s_sys, s_rtc;
static char s_dir[128], s_up[160];

#define CHECK(c, what)                                                                                                 \
    do {                                                                                                               \
        s_n++;                                                                                                         \
        const bool ok_ = (c);                                                                                          \
        s_bad += !ok_;                                                                                                 \
        printf("  %s  %s\n", ok_ ? "ok  " : "FAIL", what);                                                             \
    } while (0)

time_t __wrap_time(time_t *t)
{
    if (t) {
        *t = s_sys;
    }
    return s_sys;
}

int __wrap_settimeofday(const struct timeval *tv, const void *tz)
{
    (void)tz;
    s_sys = tv->tv_sec;
    return 0;
}

esp_err_t board_rtc_init(void)
{
    return ESP_OK;
}

esp_err_t board_rtc_read(struct tm *out, bool *valid)
{
    gmtime_r(&s_rtc, out);
    *valid = out->tm_year >= 100;
    return ESP_OK;
}

esp_err_t board_rtc_write(const struct tm *tm)
{
    struct tm t = *tm;
    s_rtc = timegm(&t);
    return ESP_OK;
}

esp_err_t machine_store_load(const char *key, void *out, size_t len)
{
    (void)key, (void)out, (void)len;
    return ESP_ERR_NOT_FOUND;
}

static void uptime(double s)
{
    FILE *f = fopen(s_up, "w");
    fprintf(f, "%.2f 0.00\n", s);
    fclose(f);
}

static char *journal(void)
{
    static char t[8192];
    char p[160];
    snprintf(p, sizeof(p), "%s/clock.log", s_dir);
    FILE *f = fopen(p, "r");
    const size_t n = f ? fread(t, 1, sizeof(t) - 1, f) : 0;
    t[n] = 0;
    if (f) {
        fclose(f);
    }
    return t;
}

/* The last line */
static const char *last_line(void)
{
    char *t = journal();
    size_t n = strlen(t);
    if (n && t[n - 1] == '\n') {
        t[n - 1] = 0;
    }
    char *p = strrchr(t, '\n');
    return p ? p + 1 : t;
}

/* Every power-on in a process of its own, as on the board: what is kept is only on the disk */
static void power_on(void (*run)(void), time_t rtc, double up)
{
    fflush(stdout);
    const pid_t c = fork();
    if (c == 0) {
        s_n = s_bad = 0;
        s_rtc = rtc;
        s_sys = rtc; /* as the kernel does */
        uptime(up);
        (void)machine_clock_init();
        run();
        fflush(stdout);
        _exit(s_bad > 50 ? 50 : s_bad);
    }
    int st = 0;
    waitpid(c, &st, 0);
    s_n++;
    s_bad += !(WIFEXITED(st) && WEXITSTATUS(st) == 0);
}

/* 2026-12-28 17:05:00 local (UTC+7) */
#define T0 1798452300
#define DAY 86400

static struct tm local(int d, int h, int mi)
{
    return (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = d, .tm_hour = h, .tm_min = mi};
}

static void first(void)
{
    struct tm t;
    CHECK(!machine_clock_valid() && !machine_clock_last(&t), "never set: not valid, no last time");
    CHECK(strcmp(last_line(), "Power on: the RTC LOST its time. Last known: never set") == 0, "journal: lost, never set");
    machine_clock_tick();
    t = local(28, 17, 0);
    CHECK(machine_clock_set_local(&t) == ESP_OK && s_sys == T0 - 300 && s_rtc == T0 - 300 && machine_clock_valid(),
          "set by hand: system clock and RTC hold UTC");
    CHECK(strcmp(last_line(), "Set to 2026-12-28 17:00:00 by hand") == 0, "journal: set");
    s_sys += 100, uptime(110);
    machine_clock_tick(); /* too soon */
    s_sys = T0, uptime(320);
    machine_clock_tick(); /* kept */
    s_sys += 200, uptime(520);
    machine_clock_tick(); /* too soon */
}

static void kept(void)
{
    struct tm t;
    CHECK(machine_clock_valid() && s_sys == T0 + 420, "a short power-off: the RTC kept the time");
    CHECK(machine_clock_last(&t) && t.tm_hour == 17 && t.tm_min == 5, "last known: the note of 17:05");
    CHECK(strcmp(last_line(), "Power on: 2026-12-28 17:12:00 from the RTC, time kept. Last known: 2026-12-28 17:05:00 "
                              "(off for 7 min at most)") == 0, "journal: kept, off for 7 min at most");
    machine_clock_tick(); /* the first one is kept at once */
}

static void restarted(void)
{
    CHECK(machine_clock_valid() && strstr(last_line(), "17:12:00") != NULL, "only the program restarted: no line");
}

static void lost(void)
{
    struct tm t;
    CHECK(!machine_clock_valid(), "a night without power: the RTC starts at 1970");
    CHECK(machine_clock_last(&t) && t.tm_mday == 28 && t.tm_hour == 17 && t.tm_min == 12, "last known: 28/12 17:12");
    CHECK(strcmp(last_line(), "Power on: the RTC LOST its time. Last known: 2026-12-28 17:12:00") == 0, "journal: lost");
    machine_clock_tick();
    uptime(540);
    t = local(29, 9, 56);
    CHECK(machine_clock_set_local(&t) == ESP_OK, "set by hand");
    CHECK(strcmp(last_line(), "Set to 2026-12-29 09:56:00 by hand. Last known before: 2026-12-28 17:12:00 (off for "
                              "16 h 35 min at most)") == 0, "journal: how long the power was off");
    t = local(29, 9, 58);
    CHECK(machine_clock_set_local(&t) == ESP_OK &&
          strcmp(last_line(), "Set to 2026-12-29 09:58:00 by hand, it was 2026-12-29 09:56:00") == 0, "journal: corrected");
    t = local(1, 0, 0);
    t.tm_year = 120;
    CHECK(machine_clock_set_local(&t) != ESP_OK && s_sys > T0, "2020 is refused, the clock stays");
}

static void after(void)
{
    struct tm t;
    CHECK(machine_clock_valid() && machine_clock_last(&t) && t.tm_mday == 29 && t.tm_min == 58, "kept again");
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        return 2;
    }
    snprintf(s_dir, sizeof(s_dir), "%s", argv[1]);
    snprintf(s_up, sizeof(s_up), "%s.uptime", argv[1]);
    setenv("EHMI_DATA", s_dir, 1);
    setenv("EHMI_UPTIME", s_up, 1);
    power_on(first, 4, 10);
    power_on(kept, T0 + 420, 12);
    power_on(restarted, T0 + 600, 700);
    power_on(lost, 4, 10);
    power_on(after, T0 + DAY, 11);
    printf("%s", journal());
    /* a full journal goes on in a new file */
    char p[180];
    snprintf(p, sizeof(p), "%s/clock.log", s_dir);
    FILE *f = fopen(p, "w");
    for (int i = 0; i < 1500; i++) {
        fprintf(f, "%s\n", "................................................");
    }
    fclose(f);
    power_on(after, T0 + DAY + 60, 11);
    CHECK(strchr(journal(), '\n') == strrchr(journal(), '\n'), "a full journal: a new file with one line");
    strcat(p, ".1");
    CHECK(access(p, F_OK) == 0, "the old one is clock.log.1");
    printf("\nclock_test: %d checks, %d failed\n", s_n, s_bad);
    return s_bad ? 1 : 0;
}
