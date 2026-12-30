/*
 * Small ESP-IDF services on Linux (Luckfox Lume): log, error names, heap sizes, system information,
 * CRC, and the port's helpers (lume_port.h).
 */

#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/reboot.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system_lume.h"
#include "esp_timer.h"
#include "lume_port.h"

#ifndef EHMI_VERSION
#define EHMI_VERSION "dev"
#endif

/* ---- helpers ---- */

const char *lume_env(const char *name, const char *def)
{
    const char *v = getenv(name);
    return (v && *v) ? v : def;
}

int lume_rt_cpu(void)
{
    static int cpu = -1;
    if (cpu < 0) {
        cpu = atoi(lume_env("EHMI_RT_CPU", "-1"));
        if (cpu < 0) {
            cpu = LUME_RT_CPU;
        }
    }
    return cpu;
}

bool lume_mkdirs(const char *path)
{
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s", path);
    for (char *p = tmp + 1; *p; p++) {
        if (*p == '/') {
            *p = 0;
            if (mkdir(tmp, 0755) != 0 && errno != EEXIST) {
                return false;
            }
            *p = '/';
        }
    }
    return mkdir(tmp, 0755) == 0 || errno == EEXIST;
}

const char *lume_data_dir(void)
{
    static const char *dir;
    if (dir == NULL) {
        dir = lume_env("EHMI_DATA", LUME_DATA_DIR);
        if (!lume_mkdirs(dir)) {
            fprintf(stderr, "cannot create %s: %s\n", dir, strerror(errno));
        }
    }
    return dir;
}

bool lume_read_text(const char *path, char *buf, size_t len)
{
    FILE *f = fopen(path, "r");
    if (f == NULL) {
        return false;
    }
    bool ok = fgets(buf, (int)len, f) != NULL;
    fclose(f);
    if (ok) {
        buf[strcspn(buf, "\r\n")] = 0;
    }
    return ok;
}

bool lume_write_text(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");
    if (f == NULL) {
        return false;
    }
    bool ok = fputs(text, f) >= 0;
    return fclose(f) == 0 && ok;
}

/* ---- log ---- */

static esp_log_level_t s_level = ESP_LOG_INFO;
static pthread_mutex_t s_log_lock = PTHREAD_MUTEX_INITIALIZER;

uint32_t esp_log_timestamp(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void esp_log_level_set(const char *tag, esp_log_level_t level)
{
    if (tag == NULL || strcmp(tag, "*") == 0) {
        s_level = level;
    }
}

void esp_log_write(esp_log_level_t level, const char *tag, const char *fmt, ...)
{
    if (level > s_level) {
        return;
    }
    static const char letter[] = "NEWIDV";
    char msg[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    pthread_mutex_lock(&s_log_lock);
    /* stdout, as on the boards' console, so command output and log stay in order */
    printf("%c (%u) %s: %s\n", letter[level], (unsigned)esp_log_timestamp(), tag, msg);
    fflush(stdout);
    pthread_mutex_unlock(&s_log_lock);
}

/* ---- errors ---- */

const char *esp_err_to_name(esp_err_t code)
{
    switch (code) {
    case ESP_OK: return "ESP_OK";
    case ESP_FAIL: return "ESP_FAIL";
    case ESP_ERR_NO_MEM: return "ESP_ERR_NO_MEM";
    case ESP_ERR_INVALID_ARG: return "ESP_ERR_INVALID_ARG";
    case ESP_ERR_INVALID_STATE: return "ESP_ERR_INVALID_STATE";
    case ESP_ERR_INVALID_SIZE: return "ESP_ERR_INVALID_SIZE";
    case ESP_ERR_NOT_FOUND: return "ESP_ERR_NOT_FOUND";
    case ESP_ERR_NOT_SUPPORTED: return "ESP_ERR_NOT_SUPPORTED";
    case ESP_ERR_TIMEOUT: return "ESP_ERR_TIMEOUT";
    case ESP_ERR_INVALID_RESPONSE: return "ESP_ERR_INVALID_RESPONSE";
    case ESP_ERR_INVALID_CRC: return "ESP_ERR_INVALID_CRC";
    case ESP_ERR_INVALID_VERSION: return "ESP_ERR_INVALID_VERSION";
    case ESP_ERR_NOT_FINISHED: return "ESP_ERR_NOT_FINISHED";
    case ESP_ERR_NOT_ALLOWED: return "ESP_ERR_NOT_ALLOWED";
    case ESP_ERR_NVS_NOT_INITIALIZED: return "ESP_ERR_NVS_NOT_INITIALIZED";
    case ESP_ERR_NVS_NOT_FOUND: return "ESP_ERR_NVS_NOT_FOUND";
    case ESP_ERR_NVS_TYPE_MISMATCH: return "ESP_ERR_NVS_TYPE_MISMATCH";
    case ESP_ERR_NVS_READ_ONLY: return "ESP_ERR_NVS_READ_ONLY";
    case ESP_ERR_NVS_NOT_ENOUGH_SPACE: return "ESP_ERR_NVS_NOT_ENOUGH_SPACE";
    case ESP_ERR_NVS_INVALID_NAME: return "ESP_ERR_NVS_INVALID_NAME";
    case ESP_ERR_NVS_INVALID_HANDLE: return "ESP_ERR_NVS_INVALID_HANDLE";
    case ESP_ERR_NVS_KEY_TOO_LONG: return "ESP_ERR_NVS_KEY_TOO_LONG";
    case ESP_ERR_NVS_INVALID_LENGTH: return "ESP_ERR_NVS_INVALID_LENGTH";
    default: return "UNKNOWN ERROR";
    }
}

void esp_port_error_check_failed(esp_err_t rc, const char *file, int line, const char *expr)
{
    fprintf(stderr, "ESP_ERROR_CHECK failed: esp_err_t 0x%x (%s) at %s:%d\nexpression: %s\n", rc,
            esp_err_to_name(rc), file, line, expr);
    fflush(stderr);
    abort();
}

/* ---- heap: the system's memory (/proc/meminfo) ---- */

static size_t meminfo(const char *key)
{
    FILE *f = fopen("/proc/meminfo", "r");
    if (f == NULL) {
        return 0;
    }
    char line[128];
    size_t kb = 0;
    const size_t n = strlen(key);
    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, key, n) == 0 && line[n] == ':') {
            kb = strtoul(line + n + 1, NULL, 10);
            break;
        }
    }
    fclose(f);
    return kb * 1024;
}

static atomic_size_t s_min_free = SIZE_MAX;

size_t heap_caps_get_free_size(uint32_t caps)
{
    (void)caps;
    size_t v = meminfo("MemAvailable");
    size_t m = atomic_load(&s_min_free);
    while (v < m && !atomic_compare_exchange_weak(&s_min_free, &m, v)) {
    }
    return v;
}

size_t heap_caps_get_total_size(uint32_t caps)
{
    (void)caps;
    return meminfo("MemTotal");
}

size_t heap_caps_get_minimum_free_size(uint32_t caps)
{
    size_t now = heap_caps_get_free_size(caps);
    size_t m = atomic_load(&s_min_free);
    return m < now ? m : now;
}

size_t heap_caps_get_largest_free_block(uint32_t caps)
{
    return heap_caps_get_free_size(caps); /* virtual memory: no fragmentation limit worth showing */
}

void heap_caps_get_info(multi_heap_info_t *info, uint32_t caps)
{
    memset(info, 0, sizeof(*info));
    info->total_free_bytes = heap_caps_get_free_size(caps);
    info->largest_free_block = info->total_free_bytes;
    info->minimum_free_bytes = heap_caps_get_minimum_free_size(caps);
    size_t total = heap_caps_get_total_size(caps);
    info->total_allocated_bytes = total > info->total_free_bytes ? total - info->total_free_bytes : 0;
}

void *heap_caps_aligned_alloc(size_t alignment, size_t size, uint32_t caps)
{
    (void)caps;
    void *p = NULL;
    if (alignment < sizeof(void *)) {
        alignment = sizeof(void *);
    }
    return posix_memalign(&p, alignment, size) == 0 ? p : NULL;
}

/* ---- system information ---- */

void esp_chip_info(esp_chip_info_t *out)
{
    memset(out, 0, sizeof(*out));
    out->cores = (uint8_t)sysconf(_SC_NPROCESSORS_ONLN);
}

const esp_app_desc_t *esp_app_get_description(void)
{
    static esp_app_desc_t d;
    if (d.version[0] == 0) {
        snprintf(d.version, sizeof(d.version), "%s", EHMI_VERSION);
        snprintf(d.project_name, sizeof(d.project_name), "phone_button_inspect");
        snprintf(d.date, sizeof(d.date), "%s", __DATE__);
        snprintf(d.time, sizeof(d.time), "%s", __TIME__);
        snprintf(d.idf_ver, sizeof(d.idf_ver), "Linux");
    }
    return &d;
}

const char *esp_get_idf_version(void)
{
    static char v[64];
    if (v[0] == 0) {
        char rel[48] = "";
        if (!lume_read_text("/proc/sys/kernel/osrelease", rel, sizeof(rel))) {
            snprintf(rel, sizeof(rel), "?");
        }
        snprintf(v, sizeof(v), "Linux %s", rel);
    }
    return v;
}

esp_err_t esp_efuse_mac_get_default(uint8_t mac[6])
{
    char t[32];
    unsigned m[6];
    if (!lume_read_text("/sys/class/net/eth0/address", t, sizeof(t)) ||
        sscanf(t, "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) {
        memset(mac, 0, 6);
        return ESP_FAIL;
    }
    for (int i = 0; i < 6; i++) {
        mac[i] = (uint8_t)m[i];
    }
    return ESP_OK;
}

esp_err_t esp_read_mac(uint8_t mac[6], int type)
{
    (void)type;
    return esp_efuse_mac_get_default(mac);
}

size_t esp_psram_get_size(void)
{
    return meminfo("MemTotal");
}

esp_err_t esp_flash_get_size(void *chip, uint32_t *out_size)
{
    (void)chip;
    /* SPI NAND (256 MB on the Lume): the sum of the MTD devices. */
    FILE *f = fopen("/proc/mtd", "r");
    uint64_t total = 0;
    if (f) {
        char line[128];
        unsigned long long sz;
        while (fgets(line, sizeof(line), f)) {
            if (sscanf(line, "mtd%*d: %llx", &sz) == 1) {
                total += sz;
            }
        }
        fclose(f);
    }
    *out_size = (uint32_t)(total > 0xFFFFFFFFu ? 0xFFFFFFFFu : total);
    return total ? ESP_OK : ESP_ERR_NOT_FOUND;
}

void esp_port_delay_us(uint32_t us)
{
    struct timespec ts = {.tv_sec = us / 1000000, .tv_nsec = (long)(us % 1000000) * 1000};
    while (clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, &ts) == EINTR) {
    }
}

/* zlib's CRC-32 (reflected 0xEDB88320, inverted in and out), as the ESP ROM's crc32_le. */
uint32_t esp_rom_crc32_le(uint32_t crc, const uint8_t *buf, uint32_t len)
{
    static uint32_t table[256];
    if (table[1] == 0) {
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++) {
                c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            }
            table[i] = c;
        }
    }
    crc = ~crc;
    while (len--) {
        crc = table[(crc ^ *buf++) & 0xFF] ^ (crc >> 8);
    }
    return ~crc;
}

/* newlib has these, glibc only since 2.38 (lume_compat.h) */
__attribute__((weak)) size_t strlcpy(char *dst, const char *src, size_t size)
{
    const size_t n = strlen(src);
    if (size) {
        const size_t c = n < size - 1 ? n : size - 1;
        memcpy(dst, src, c);
        dst[c] = 0;
    }
    return n;
}

__attribute__((weak)) size_t strlcat(char *dst, const char *src, size_t size)
{
    const size_t d = strnlen(dst, size);
    return d == size ? size + strlen(src) : d + strlcpy(dst + d, src, size - d);
}

void esp_restart(void)
{
    sync();
    reboot(RB_AUTOBOOT);
    abort();
}
