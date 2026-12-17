/*
 * Results of the tested watches (result.h).
 *
 * Tasks, all on core 0: "result" owns the disk (mount, write, eject), the history in flash
 * (result_log.h: append, erase, copy to the disk), the stored counter and the alarms; "res_usb" runs the USB Host Library and the driver's own "USB MSC" task its transfers;
 * "res_qr" reads the scanner. The hooks run in the inspection task and only copy.
 */

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "board_pins.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_console.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "inspect.h"
#include "machine_alarm.h"
#include "machine_clock.h"
#include "machine_store.h"
#include "result.h"
#include "result_log.h"
#include "sdkconfig.h"
#include "usb/msc_host.h"
#include "usb/msc_host_vfs.h"
#include "usb/usb_host.h"

static const char *TAG = "result";

#define KEY_CFG        "res_cfg"
#define KEY_CNT        "res_cnt"
#define CFG_VERSION    1
#define CNT_VERSION    1
#define MNT            "/usb"
#define TICK_MS        500
#define RETRY_US       5000000   /* after a failed write */
#define NO_DISK_US     10000000  /* a disk plugged in at start-up is mounted well before */
#define CNT_SLOW_US    300000000 /* log nearly full: store the counter every 5 min only */
#define FREE_EVERY     20        /* lines between two looks at the free space */
#define QR_GAP_MS      500       /* bytes without LF are dropped after this pause */
#define KEY_CPOS       "res_cpos" /* where "Copy new" goes on */
#define CPOS_VERSION   1
#define LOG_SUBTYPE    0x41      /* partitions.csv: reslog */
#define LOG_FREE       128       /* sectors kept erased ahead (512 KB, about 4000 watches) */
#define LOG_ERASE_PASS 16        /* sector erases in one pass of the task (about 50 ms each) */
#define LOG_PACE_MS    2         /* pause after each page program while the bus has process data */
#define LOG_PAGE       256
#define HIST_DIR       MNT "/HISTORY"
#define COPY_FILES     128       /* files a "Copy all" writes anew; more are appended to */
#define COPY_STEP      50        /* watches between two progress reports */

typedef struct {
    uint16_t version;
    uint8_t save_usb, need_qr;
    uint32_t baud;
} cfg_blob_t;

typedef struct {
    uint16_t version, reserved;
    uint32_t total, ok, ng;
} cnt_blob_t;

typedef struct {
    enum { EV_CONNECT, EV_GONE, EV_EJECT, EV_WAKE, EV_COPY_NEW, EV_COPY_ALL, EV_FORMAT } id;
    uint8_t addr;
    msc_host_device_handle_t dev;
} event_t;

static QueueHandle_t s_q;
static SemaphoreHandle_t s_lock;
/* Guarded by s_lock */
static result_cfg_t s_cfg = {.baud = 9600};
static EXT_RAM_BSS_ATTR result_status_t s_st;
static EXT_RAM_BSS_ATTR result_rec_t s_wait[RESULT_WAIT_MAX];
static EXT_RAM_BSS_ATTR result_rec_t s_hist[RESULT_HIST_MAX]; /* watch seq at [(seq - 1) % MAX] */
static uint32_t s_hist_seq;
static uint32_t s_head;    /* oldest line waiting */
static uint32_t s_qr_seq;  /* +1 with every code */
static uint32_t s_run_seq; /* the code the running cycle started with */
static char s_run_qr[RESULT_QR_LEN];
static bool s_cnt_dirty;
static EXT_RAM_BSS_ATTR result_rec_t s_logq[RESULT_WAIT_MAX]; /* waiting for the history in flash */
static uint32_t s_lhead;
static bool (*s_erase_begin)(void);
static void (*s_erase_end)(void);
static bool (*s_pdo)(void);

/* Task "result" only */
static msc_host_device_handle_t s_dev;
static msc_host_vfs_handle_t s_vfs;
static EXT_RAM_BSS_ATTR result_rec_t s_rec;
static EXT_RAM_BSS_ATTR char s_line[2 * RESULT_LINE_MAX];
static char s_path[64];      /* file whose header was looked at since the mount */
static char s_hdr[128];      /* last header in it */
static bool s_cut;           /* its last line has no end (power cut while writing) */
static int64_t s_retry_at;
static int64_t s_cnt_saved;
/* History in flash: task "result" only, after result_start() */
static const esp_partition_t *s_part;
static const uint8_t *s_map;
static esp_partition_mmap_handle_t s_map_h;
static EXT_RAM_BSS_ATTR result_log_t s_log;
static uint32_t *s_lseq;
static uint16_t *s_lcnt;
static result_log_pos_t s_cpos; /* the first watch not copied yet */
static bool s_lsum;             /* the summary in s_st is to be made again */
static EXT_RAM_BSS_ATTR uint8_t s_pay[RESULT_LOG_PAYLOAD_MAX];
static EXT_RAM_BSS_ATTR result_rec_t s_lrec;
static FILE *s_cf;              /* copy: the file being written */
static char s_cpath[80], s_chdr[128];
static bool s_ccut;
static EXT_RAM_BSS_ATTR char s_cnew[COPY_FILES][80]; /* copy all: files written anew so far */
static int s_n_cnew;

static void lock(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
}

static void unlock(void)
{
    xSemaphoreGive(s_lock);
}

static void wake(void)
{
    const event_t e = {.id = EV_WAKE};
    (void)xQueueSend(s_q, &e, 0); /* full: the task is awake anyway */
}

/* ---- Hooks of the inspection ---- */

static bool may_start(void *ctx, const char **why)
{
    (void)ctx;
    lock();
    const bool ok = !s_cfg.need_qr || s_st.qr[0] != '\0';
    memcpy(s_run_qr, s_st.qr, sizeof(s_run_qr));
    s_run_seq = s_qr_seq;
    unlock();
    *why = "";
    return ok;
}

static void finished(void *ctx, const inspect_recipe_t *recipe, const inspect_status_t *st)
{
    (void)ctx;
    lock();
    s_st.total++;
    s_st.ok += st->verdict == INSPECT_V_OK;
    s_st.ng += st->verdict == INSPECT_V_NG;
    s_cnt_dirty = true;
    result_rec_t *r = &s_hist[s_hist_seq % RESULT_HIST_MAX];
    memset(r, 0, sizeof(*r));
    if (machine_clock_valid()) {
        const time_t t = time(NULL);
        localtime_r(&t, &r->local);
    }
    memcpy(r->qr, s_run_qr, sizeof(r->qr));
    result_rec_points(r, recipe, st);
    r->counter = s_st.total;
    r->seq = ++s_hist_seq;
    if (s_st.hist_ok) {
        if (s_st.hist_waiting == RESULT_WAIT_MAX) {
            s_lhead = (s_lhead + 1) % RESULT_WAIT_MAX;
            s_st.hist_waiting--;
            s_st.hist_lost++;
        }
        s_logq[(s_lhead + s_st.hist_waiting) % RESULT_WAIT_MAX] = *r;
        s_st.hist_waiting++;
    }
    if (s_cfg.save_usb) {
        if (s_st.waiting == RESULT_WAIT_MAX) {
            s_head = (s_head + 1) % RESULT_WAIT_MAX;
            s_st.waiting--;
            s_st.lost++;
        }
        s_wait[(s_head + s_st.waiting) % RESULT_WAIT_MAX] = *r;
        s_st.waiting++;
    }
    if (s_run_seq == s_qr_seq) {
        s_st.qr[0] = '\0'; /* used; a code scanned during the cycle is for the next watch */
    }
    unlock();
    wake();
}

/* ---- Scanner ---- */

void result_qr_set(const char *qr)
{
    lock();
    snprintf(s_st.qr, sizeof(s_st.qr), "%s", qr);
    s_qr_seq++;
    unlock();
}

static void qr_task(void *arg)
{
    (void)arg;
    static char buf[RESULT_QR_LEN];
    size_t n = 0;
    uint8_t c;
    for (;;) {
        const int got = uart_read_bytes(BOARD_QR_UART_PORT, &c, 1, pdMS_TO_TICKS(QR_GAP_MS));
        if (got <= 0) {
            if (n > 0) {
                ESP_LOGW(TAG, "scanner: %u byte(s) without LF dropped (baud, or the scanner's suffix?)", (unsigned)n);
            }
            n = 0;
        } else if (result_scan_byte(buf, &n, c)) {
            result_qr_set(buf);
            ESP_LOGI(TAG, "QR \"%s\"", buf);
        }
    }
}

static esp_err_t scanner_start(void)
{
    const uart_config_t cfg = {
        .baud_rate = (int)s_cfg.baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(BOARD_QR_UART_PORT, 512, 0, 0, NULL, 0), TAG, "UART");
    ESP_RETURN_ON_ERROR(uart_param_config(BOARD_QR_UART_PORT, &cfg), TAG, "UART");
    ESP_RETURN_ON_ERROR(uart_set_pin(BOARD_QR_UART_PORT, BOARD_QR_TX_GPIO, BOARD_QR_RX_GPIO, UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE), TAG, "UART pins");
    /* Nothing connected must read as an idle line */
    ESP_RETURN_ON_ERROR(gpio_set_pull_mode(BOARD_QR_RX_GPIO, GPIO_PULLUP_ONLY), TAG, "RX pull-up");
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(qr_task, "res_qr", 3072, NULL, 3, NULL, 0) == pdPASS, ESP_ERR_NO_MEM,
                        TAG, "task");
    return ESP_OK;
}

/* ---- USB host ---- */

static void msc_event(const msc_host_event_t *ev, void *arg)
{
    (void)arg;
    event_t e = {0};
    if (ev->event == MSC_DEVICE_CONNECTED) {
        e.id = EV_CONNECT;
        e.addr = ev->device.address;
    } else if (ev->event == MSC_DEVICE_DISCONNECTED) {
        e.id = EV_GONE;
        e.dev = ev->device.handle;
    } else {
        return;
    }
    (void)xQueueSend(s_q, &e, portMAX_DELAY);
}

/* Installs the host here, so its interrupt is on core 0 and never on EtherCAT's core. */
static void usb_task(void *arg)
{
    (void)arg;
    const usb_host_config_t host = {.intr_flags = ESP_INTR_FLAG_LOWMED};
    esp_err_t err = usb_host_install(&host);
    if (err == ESP_OK) {
        const msc_host_driver_config_t msc = {
            .create_backround_task = true, .task_priority = 4, .stack_size = 4096, .core_id = 0, .callback = msc_event,
        };
        err = msc_host_install(&msc);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB host not started: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
    }
    for (;;) {
        uint32_t flags = 0;
        (void)usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            (void)usb_host_device_free_all();
        }
    }
}

/* ---- Disk (task "result") ---- */

static void disk_free_space(void)
{
    uint64_t total = 0, avail = 0;
    if (esp_vfs_fat_info(MNT, &total, &avail) == ESP_OK) {
        lock();
        s_st.total_mb = (uint32_t)(total >> 20);
        s_st.free_mb = (uint32_t)(avail >> 20);
        unlock();
    }
}

static void disk_release(uint8_t state)
{
    if (s_vfs) {
        (void)msc_host_vfs_unregister(s_vfs);
        s_vfs = NULL;
    }
    if (s_dev) {
        const esp_err_t err = msc_host_uninstall_device(s_dev);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "releasing the disk: %s", esp_err_to_name(err));
        }
        s_dev = NULL;
    }
    s_path[0] = '\0';
    lock();
    s_st.disk = state;
    s_st.write_error = false;
    s_st.total_mb = s_st.free_mb = 0;
    s_st.format = RESULT_COPY_IDLE; /* a failed format is about this disk only */
    s_st.format_why[0] = '\0';
    unlock();
}

static void disk_mount(uint8_t addr)
{
    if (s_dev) {
        ESP_LOGW(TAG, "a second USB disk is ignored");
        return;
    }
    esp_err_t err = msc_host_install_device(addr, &s_dev);
    if (err == ESP_OK) {
        const esp_vfs_fat_mount_config_t mount = {.format_if_mount_failed = false, .max_files = 2};
        err = msc_host_vfs_register(s_dev, MNT, &mount, &s_vfs);
    } else {
        s_dev = NULL;
    }
    if (err != ESP_OK) {
        s_vfs = NULL;
        ESP_LOGE(TAG, "USB disk not usable: %s (it must be FAT32)", esp_err_to_name(err));
        lock();
        s_st.disk = RESULT_DISK_BAD; /* s_dev stays open, so that unplugging is reported */
        unlock();
        return;
    }
    s_path[0] = '\0';
    s_retry_at = 0;
    lock();
    s_st.disk = RESULT_DISK_OK;
    s_st.write_error = false;
    unlock();
    disk_free_space();
    ESP_LOGI(TAG, "USB disk ready: %" PRIu32 " MB free of %" PRIu32 " MB", s_st.free_mb, s_st.total_mb);
}

static void format_status(uint8_t state, const char *why)
{
    lock();
    s_st.format = state;
    snprintf(s_st.format_why, sizeof(s_st.format_why), "%s", why ? why : "");
    unlock();
}

/*
 * Formats the disk in the port (user, 2026-12-17, as on the vertical machine). Clusters of 32 KB: FatFs
 * makes FAT32 from 2 GB on (FAT16 below), and the FAT of a 64 GB disk is 8 MB, written in seconds.
 * A readable disk is formatted through its mount; one that is not (exFAT, NTFS, blank) is mounted with
 * formatting on, which FatFs does when it finds no FAT on it. Then mounted anew.
 */
#define FORMAT_AU (32 * 1024)

static void format_run(void)
{
    if (s_dev == NULL) {
        format_status(RESULT_COPY_FAILED, s_st.disk == RESULT_DISK_EJECTED ? "Ejected: plug it in again"
                                                                           : "No flash disk");
        return;
    }
    format_status(RESULT_COPY_RUNNING, NULL);
    ESP_LOGW(TAG, "formatting the USB disk (FAT)");
    const int64_t t0 = esp_timer_get_time();
    const esp_vfs_fat_mount_config_t plain = {.format_if_mount_failed = false, .max_files = 2};
    const esp_vfs_fat_mount_config_t fmt = {
        .format_if_mount_failed = true, .max_files = 2, .allocation_unit_size = FORMAT_AU,
    };
    esp_err_t err = ESP_OK;
    bool fresh = false; /* formatted while it was mounted */
    if (s_vfs == NULL && msc_host_vfs_register(s_dev, MNT, &plain, &s_vfs) != ESP_OK) {
        s_vfs = NULL;
        err = msc_host_vfs_register(s_dev, MNT, &fmt, &s_vfs);
        fresh = err == ESP_OK;
        if (err != ESP_OK) {
            s_vfs = NULL;
        }
    }
    if (s_vfs != NULL && !fresh) {
        err = msc_host_vfs_format(s_dev, &fmt, s_vfs);
        /* Mounted anew: FatFs reads the new volume and its free space */
        (void)msc_host_vfs_unregister(s_vfs);
        s_vfs = NULL;
        const esp_err_t m = msc_host_vfs_register(s_dev, MNT, &plain, &s_vfs);
        if (m != ESP_OK) {
            s_vfs = NULL;
            err = err == ESP_OK ? m : err;
        }
    }
    s_path[0] = '\0';
    s_retry_at = 0;
    lock();
    s_st.disk = s_vfs != NULL ? RESULT_DISK_OK : RESULT_DISK_BAD;
    s_st.write_error = false;
    s_st.total_mb = s_st.free_mb = 0;
    if (err == ESP_OK) {
        s_st.file[0] = '\0'; /* erased */
    }
    unlock();
    if (s_vfs != NULL) {
        disk_free_space();
    }
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "USB disk formatted in %lld ms: %" PRIu32 " MB free of %" PRIu32 " MB",
                 (long long)((esp_timer_get_time() - t0) / 1000), s_st.free_mb, s_st.total_mb);
        format_status(RESULT_COPY_DONE, NULL);
    } else {
        ESP_LOGE(TAG, "formatting the USB disk failed: %s", esp_err_to_name(err));
        format_status(RESULT_COPY_FAILED, "Format failed: try another disk");
    }
}

/* What stands in the file already: its header, and whether its last line is complete. */
static void file_look(const char *path)
{
    snprintf(s_path, sizeof(s_path), "%s", path);
    s_hdr[0] = '\0';
    s_cut = false;
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        return; /* a new file */
    }
    if (fgets(s_hdr, sizeof(s_hdr), f) == NULL) {
        s_hdr[0] = '\0';
    }
    if (fseek(f, -1, SEEK_END) == 0) {
        s_cut = fgetc(f) != '\n';
    }
    fclose(f);
}

static bool line_write(const result_rec_t *r)
{
    char path[64] = MNT "/", hdr[128];
    const size_t at = strlen(path);
    if (result_csv_name(r, path + at, sizeof(path) - at) == 0 || result_csv_header(r, hdr, sizeof(hdr)) == 0) {
        return false;
    }
    if (strcmp(path, s_path) != 0) {
        file_look(path);
    }
    size_t n = 0;
    if (s_cut) {
        n += (size_t)snprintf(s_line, sizeof(s_line), "\r\n");
    }
    if (strcmp(hdr, s_hdr) != 0) { /* new file, or other points than before */
        n += (size_t)snprintf(s_line + n, sizeof(s_line) - n, "%s", hdr);
    }
    const size_t len = result_csv_line(r, s_line + n, sizeof(s_line) - n);
    if (len == 0) {
        return false;
    }
    n += len;
    FILE *f = fopen(path, "ab");
    if (f == NULL) {
        ESP_LOGE(TAG, "open %s: %s", path, strerror(errno));
        s_path[0] = '\0';
        return false;
    }
    bool ok = fwrite(s_line, 1, n, f) == n;
    ok = fflush(f) == 0 && ok;
    ok = fsync(fileno(f)) == 0 && ok;
    ok = fclose(f) == 0 && ok;
    if (!ok) {
        ESP_LOGE(TAG, "write %s: %s", path, strerror(errno));
        s_path[0] = '\0'; /* look at the file again: part of the line may be there */
        return false;
    }
    s_cut = false;
    memcpy(s_hdr, hdr, sizeof(s_hdr));
    lock();
    snprintf(s_st.file, sizeof(s_st.file), "%s", path + at);
    unlock();
    return true;
}

static void write_waiting(void)
{
    while (s_vfs != NULL && esp_timer_get_time() >= s_retry_at) {
        lock();
        const bool any = s_st.waiting > 0 && s_st.disk == RESULT_DISK_OK;
        const uint32_t lost = s_st.lost;
        if (any) {
            s_rec = s_wait[s_head];
        }
        unlock();
        if (!any) {
            return;
        }
        const bool ok = line_write(&s_rec);
        lock();
        s_st.write_error = !ok;
        uint32_t written = 0;
        if (ok) {
            written = ++s_st.written;
            if (lost == s_st.lost) { /* else the oldest one, this one, was dropped meanwhile */
                s_head = (s_head + 1) % RESULT_WAIT_MAX;
                s_st.waiting--;
            }
        }
        unlock();
        if (!ok) {
            s_retry_at = esp_timer_get_time() + RETRY_US;
            disk_free_space();
            return;
        }
        if (written % FREE_EVERY == 1) {
            disk_free_space();
        }
        if (uxQueueMessagesWaiting(s_q)) {
            return; /* the disk may be gone */
        }
    }
}

/* ---- History in flash (task "result") ---- */

static bool log_read(void *ctx, uint32_t off, void *buf, uint32_t len)
{
    (void)ctx;
    if (s_map) {
        memcpy(buf, s_map + off, len);
        return true;
    }
    return esp_partition_read(s_part, off, buf, len) == ESP_OK;
}

/* One flash page per program; while the bus has process data a pause after each, so that the 1 ms
 * cycle runs between the stalls (as machine_store.c) */
static bool log_write(void *ctx, uint32_t off, const void *buf, uint32_t len)
{
    (void)ctx;
    const uint8_t *p = buf;
    while (len > 0) {
        uint32_t n = LOG_PAGE - off % LOG_PAGE;
        n = n > len ? len : n;
        if (esp_partition_write(s_part, off, p, n) != ESP_OK) {
            return false;
        }
        off += n;
        p += n;
        len -= n;
        if (s_pdo == NULL || s_pdo()) {
            vTaskDelay(pdMS_TO_TICKS(LOG_PACE_MS));
        }
    }
    return true;
}

static bool log_erase(void *ctx, uint32_t off)
{
    (void)ctx;
    return esp_partition_erase_range(s_part, off, RESULT_LOG_SECTOR) == ESP_OK;
}

static void cpos_save(void)
{
    const uint32_t b[3] = {CPOS_VERSION, s_cpos.seq, s_cpos.off};
    (void)machine_store_save(KEY_CPOS, b, sizeof(b));
}

/* The newest record: the last one of the sector being written */
static bool log_last(result_rec_t *out)
{
    if (s_log.cur == s_log.n_sec) {
        return false;
    }
    result_log_pos_t pos = {.seq = s_log.seq[s_log.cur], .off = RESULT_LOG_HDR};
    bool any = false;
    uint32_t n;
    while ((n = result_log_next(&s_log, &pos, NULL, s_pay, sizeof(s_pay))) != 0) {
        any = result_log_decode(s_pay, n, out) || any;
    }
    return any;
}

/* Count, not copied yet, room, oldest and newest into s_st */
static void log_summary(void)
{
    s_lsum = false;
    uint32_t used = 0;
    for (uint32_t i = 0; i < s_log.n_sec; i++) {
        used += s_lseq[i] != 0;
    }
    const uint32_t fresh = result_log_count_from(&s_log, s_cpos);
    struct tm first = {0}, last = {0};
    result_log_pos_t pos;
    uint32_t n;
    if (result_log_first(&s_log, &pos) && (n = result_log_next(&s_log, &pos, NULL, s_pay, sizeof(s_pay))) != 0 &&
        result_log_decode(s_pay, n, &s_lrec)) {
        first = s_lrec.local;
    }
    if (log_last(&s_lrec)) {
        last = s_lrec.local;
    }
    lock();
    s_st.hist_count = s_log.records;
    s_st.hist_new = fresh;
    s_st.hist_used_pct = (uint8_t)(used * 100u / s_log.n_sec);
    s_st.hist_first = first;
    s_st.hist_last = last;
    unlock();
}

/* The newest RESULT_HIST_MAX watches of the history: the Results page after a start-up */
static void log_load_recent(void)
{
    if (s_log.cur == s_log.n_sec) {
        return;
    }
    uint32_t seq = s_log.seq[s_log.cur], have = s_log.count[s_log.cur];
    while (have < RESULT_HIST_MAX) { /* sector by sector back */
        uint32_t best = s_log.n_sec;
        for (uint32_t i = 0; i < s_log.n_sec; i++) {
            const uint32_t q = s_lseq[i];
            if (q != 0 && q != RESULT_LOG_DIRTY && q < seq && (best == s_log.n_sec || q > s_lseq[best])) {
                best = i;
            }
        }
        if (best == s_log.n_sec) {
            break;
        }
        seq = s_lseq[best];
        have += s_lcnt[best];
    }
    result_log_pos_t pos = {.seq = seq, .off = RESULT_LOG_HDR};
    uint32_t n;
    while ((n = result_log_next(&s_log, &pos, NULL, s_pay, sizeof(s_pay))) != 0) {
        if (result_log_decode(s_pay, n, &s_lrec)) {
            lock();
            s_lrec.seq = ++s_hist_seq;
            s_hist[(s_lrec.seq - 1) % RESULT_HIST_MAX] = s_lrec;
            unlock();
        }
    }
}

static void log_open(void)
{
    s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)LOG_SUBTYPE, "reslog");
    if (s_part == NULL) {
        ESP_LOGW(TAG, "no partition \"reslog\": no history in flash (flash the partition table)");
        return;
    }
    const uint32_t n_sec = (uint32_t)(s_part->size / RESULT_LOG_SECTOR);
    s_lseq = heap_caps_calloc(n_sec, sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    s_lcnt = heap_caps_calloc(n_sec, sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (s_lseq == NULL || s_lcnt == NULL) {
        ESP_LOGE(TAG, "history: no memory");
        return;
    }
    const void *map = NULL;
    if (esp_partition_mmap(s_part, 0, s_part->size, ESP_PARTITION_MMAP_DATA, &map, &s_map_h) == ESP_OK) {
        s_map = map;
    } else {
        ESP_LOGW(TAG, "history: not mapped, read through the flash driver");
    }
    const int64_t t0 = esp_timer_get_time();
    static const result_log_io_t io = {.read = log_read, .write = log_write, .erase = log_erase};
    result_log_init(&s_log, &io, n_sec, s_lseq, s_lcnt);
    uint32_t b[3];
    if (machine_store_load(KEY_CPOS, b, sizeof(b)) == ESP_OK && b[0] == CPOS_VERSION) {
        s_cpos = (result_log_pos_t){.seq = b[1], .off = b[2]};
    } else {
        s_cpos = (result_log_pos_t){.seq = 0, .off = RESULT_LOG_HDR}; /* nothing copied yet */
    }
    log_load_recent();
    lock();
    s_st.hist_ok = true;
    unlock();
    log_summary();
    ESP_LOGI(TAG, "history: %" PRIu32 " watches, %" PRIu32 " not copied, %u %% used, %" PRIu32
             " sectors erased ahead (%" PRId64 " ms)", s_log.records, s_st.hist_new, s_st.hist_used_pct,
             result_log_free_ahead(&s_log), (esp_timer_get_time() - t0) / 1000);
}

/* What waits in memory into the flash */
static void log_write_waiting(void)
{
    for (;;) {
        lock();
        const bool any = s_st.hist_ok && s_st.hist_waiting > 0;
        const uint32_t lost = s_st.hist_lost;
        if (any) {
            s_lrec = s_logq[s_lhead];
        }
        unlock();
        if (!any) {
            return;
        }
        const uint32_t n = result_log_encode(&s_lrec, s_pay, sizeof(s_pay));
        const result_log_err_t e = n ? result_log_append(&s_log, s_pay, n) : RESULT_LOG_BIG;
        lock();
        s_st.hist_full = e == RESULT_LOG_FULL;
        if ((e == RESULT_LOG_OK || e == RESULT_LOG_BIG) && lost == s_st.hist_lost) {
            s_lhead = (s_lhead + 1) % RESULT_WAIT_MAX;
            s_st.hist_waiting--;
        }
        if (e == RESULT_LOG_OK) {
            s_st.hist_count = s_log.records;
            s_st.hist_new++;
            s_st.hist_last = s_lrec.local;
            if (s_st.hist_first.tm_year == 0 && s_log.records == 1) {
                s_st.hist_first = s_lrec.local;
            }
        }
        unlock();
        if (e == RESULT_LOG_BIG) {
            ESP_LOGE(TAG, "history: a watch did not fit a record; dropped");
        } else if (e != RESULT_LOG_OK) {
            if (e == RESULT_LOG_IO) {
                ESP_LOGE(TAG, "history: flash write failed; the next sector is tried");
            }
            return;
        }
    }
}

/* Erase old sectors while the bus has no process data (start-up): never in SAFE-OP or OP */
static void log_erase_ahead(void)
{
    if (s_erase_begin == NULL || s_erase_end == NULL) {
        return;
    }
    for (int i = 0; i < LOG_ERASE_PASS; i++) {
        if (result_log_free_ahead(&s_log) >= LOG_FREE || !s_erase_begin()) {
            return;
        }
        const bool did = result_log_erase_next(&s_log, LOG_FREE);
        s_erase_end();
        if (!did) {
            return;
        }
        s_lsum = true;
    }
}

static void copy_status(uint8_t state, uint32_t done, uint32_t total, const char *why)
{
    lock();
    s_st.copy = state;
    s_st.copy_done = done;
    s_st.copy_total = total;
    snprintf(s_st.copy_why, sizeof(s_st.copy_why), "%s", why ? why : "");
    unlock();
}

static bool copy_close(void)
{
    if (s_cf == NULL) {
        return true;
    }
    bool ok = fflush(s_cf) == 0;
    ok = fsync(fileno(s_cf)) == 0 && ok;
    ok = fclose(s_cf) == 0 && ok;
    s_cf = NULL;
    return ok;
}

/* Open `path` to go on writing: anew the first time a "Copy all" comes to it, else appended */
static bool copy_open(const char *path, bool all)
{
    bool fresh = false;
    if (all) {
        const char *name = path + strlen(HIST_DIR) + 1;
        int i = 0;
        while (i < s_n_cnew && strcmp(s_cnew[i], name) != 0) {
            i++;
        }
        if (i == s_n_cnew && s_n_cnew < COPY_FILES) {
            snprintf(s_cnew[s_n_cnew++], sizeof(s_cnew[0]), "%s", name);
            fresh = true;
        }
    }
    s_chdr[0] = '\0';
    s_ccut = false;
    if (!fresh) {
        FILE *f = fopen(path, "rb");
        if (f) {
            if (fgets(s_chdr, sizeof(s_chdr), f) == NULL) {
                s_chdr[0] = '\0';
            }
            if (fseek(f, -1, SEEK_END) == 0) {
                s_ccut = fgetc(f) != '\n';
            }
            fclose(f);
        }
    }
    s_cf = fopen(path, fresh ? "wb" : "ab");
    snprintf(s_cpath, sizeof(s_cpath), "%s", s_cf ? path : "");
    return s_cf != NULL;
}

/* The history into the folder HISTORY of the flash disk, one file per day and model as on the disk */
static void copy_run(bool all)
{
    lock();
    s_st.copy_all = all;
    unlock();
    if (!s_st.hist_ok) {
        copy_status(RESULT_COPY_FAILED, 0, 0, "No history on this machine");
        return;
    }
    if (s_vfs == NULL) {
        copy_status(RESULT_COPY_FAILED, 0, 0, "No flash disk");
        return;
    }
    log_write_waiting();
    const result_log_pos_t from = all ? (result_log_pos_t){.seq = 0, .off = RESULT_LOG_HDR} : s_cpos;
    const result_log_pos_t stop = result_log_end(&s_log);
    const uint32_t total = result_log_count_from(&s_log, from);
    copy_status(RESULT_COPY_RUNNING, 0, total, NULL);
    if (mkdir(HIST_DIR, 0777) != 0 && errno != EEXIST) {
        ESP_LOGE(TAG, "copy: mkdir %s: %s", HIST_DIR, strerror(errno));
        copy_status(RESULT_COPY_FAILED, 0, total, "Cannot make the folder HISTORY (write protected?)");
        return;
    }
    ESP_LOGI(TAG, "copy %s: %" PRIu32 " watches to %s", all ? "all" : "new", total, HIST_DIR);
    s_n_cnew = 0;
    s_cpath[0] = '\0';
    result_log_pos_t pos = from;
    uint32_t done = 0, n;
    const char *why = NULL;
    for (;;) {
        const result_log_pos_t here = pos;
        n = result_log_next(&s_log, &pos, &stop, s_pay, sizeof(s_pay));
        if (n == 0) {
            break;
        }
        if (!result_log_decode(s_pay, n, &s_lrec)) {
            continue;
        }
        char path[80] = HIST_DIR "/", hdr[128];
        const size_t at = strlen(path);
        if (result_csv_name(&s_lrec, path + at, sizeof(path) - at) == 0 ||
            result_csv_header(&s_lrec, hdr, sizeof(hdr)) == 0) {
            continue;
        }
        if (strcmp(path, s_cpath) != 0) {
            const bool had = s_cpath[0] != '\0';
            if (!copy_close()) {
                why = "Writing to the flash disk failed (full, or pulled out?)";
                break;
            }
            if (had && !all) {
                s_cpos = here; /* what is closed is on the disk */
                cpos_save();
            }
            if (!copy_open(path, all)) {
                ESP_LOGE(TAG, "copy: open %s: %s", path, strerror(errno));
                why = "Cannot write a file on the flash disk";
                break;
            }
        }
        size_t k = 0;
        if (s_ccut) {
            k += (size_t)snprintf(s_line, sizeof(s_line), "\r\n");
        }
        if (strcmp(hdr, s_chdr) != 0) {
            k += (size_t)snprintf(s_line + k, sizeof(s_line) - k, "%s", hdr);
        }
        const size_t len = result_csv_line(&s_lrec, s_line + k, sizeof(s_line) - k);
        if (len == 0 || fwrite(s_line, 1, k + len, s_cf) != k + len) {
            why = "Writing to the flash disk failed (full, or pulled out?)";
            break;
        }
        s_ccut = false;
        snprintf(s_chdr, sizeof(s_chdr), "%s", hdr);
        if (++done % COPY_STEP == 0) {
            copy_status(RESULT_COPY_RUNNING, done, total, NULL);
            log_write_waiting(); /* watches tested meanwhile */
        }
    }
    if (!copy_close() && why == NULL) {
        why = "Writing to the flash disk failed (full, or pulled out?)";
    }
    if (why == NULL) {
        s_cpos = stop;
        cpos_save();
    }
    s_cpath[0] = '\0';
    s_path[0] = '\0'; /* the disk changed under the live file's look */
    disk_free_space();
    log_summary();
    copy_status(why ? RESULT_COPY_FAILED : RESULT_COPY_DONE, done, total, why);
    ESP_LOGI(TAG, "copy: %" PRIu32 " of %" PRIu32 " watches%s%s", done, total, why ? ": " : "", why ? why : "");
}

/* ---- Counter and alarms (task "result") ---- */

/* Every save appends 64 bytes to the machine store, whose flash is only erased while EtherCAT is
 * not in OP. So that the counter never fills it: once it is 3/4 full, store every 5 minutes only. */
static void counter_store(void)
{
    machine_store_info_t info;
    machine_store_info(&info);
    const int64_t now = esp_timer_get_time();
    lock();
    const bool due = s_cnt_dirty && (info.used < info.size / 4 * 3 || now - s_cnt_saved > CNT_SLOW_US);
    const cnt_blob_t b = {.version = CNT_VERSION, .total = s_st.total, .ok = s_st.ok, .ng = s_st.ng};
    if (due) {
        s_cnt_dirty = false;
    }
    unlock();
    if (due) {
        s_cnt_saved = now;
        (void)machine_store_save(KEY_CNT, &b, sizeof(b));
    }
}

bool result_disk_missing(const result_cfg_t *cfg, const result_status_t *st)
{
    return cfg->save_usb && (st->disk != RESULT_DISK_OK || st->write_error);
}

static void alarms(void)
{
    static EXT_RAM_BSS_ATTR result_status_t st;
    result_cfg_t cfg;
    result_status(&st);
    result_cfg_get(&cfg);
    const bool settled = esp_timer_get_time() > NO_DISK_US;
    char cause[MACHINE_ALARM_CAUSE_LEN];
    snprintf(cause, sizeof(cause), "%s. %" PRIu32 " result(s) wait in memory and are lost at power off.",
             st.disk == RESULT_DISK_BAD       ? "The flash disk is not readable (FAT32 needed)"
             : st.disk == RESULT_DISK_EJECTED ? "The flash disk was ejected"
             : st.write_error                 ? "Writing to the flash disk failed (full or write protected?)"
                                              : "No flash disk in the USB port", st.waiting);
    const machine_alarm_spec_t disk = {
        .code = "W301", .sev = MACHINE_ALARM_WARNING, .title = "Results are not saved to USB", .source = "USB flash disk",
        .cause = cause, .remedy = "Plug in a FAT32 flash disk: the waiting results are written at once. A disk that is "
                                  "not FAT32 can be formatted in Settings > Results and USB (Format; it erases the "
                                  "disk). Or switch saving off there.",
    };
    machine_alarm_update(&disk, settled && result_disk_missing(&cfg, &st));
    const machine_alarm_spec_t lost = {
        .code = "W302", .sev = MACHINE_ALARM_WARNING, .title = "Results were lost", .source = "USB flash disk",
        .cause = "More results waited for a flash disk than fit in memory; the oldest were dropped.",
        .remedy = "Plug in a flash disk. The lost results cannot be recovered.",
    };
    machine_alarm_update(&lost, st.lost > 0);
    const machine_alarm_spec_t clock = {
        .code = "W303", .sev = MACHINE_ALARM_WARNING, .title = "Clock not set", .source = "Results",
        .cause = "The results are saved without date and time.",
        .remedy = "Set the clock in Settings > Results and USB.",
    };
    machine_alarm_update(&clock, cfg.save_usb && !machine_clock_valid());
    char hcause[MACHINE_ALARM_CAUSE_LEN];
    snprintf(hcause, sizeof(hcause), "No erased room left in the machine's history. %" PRIu32
             " result(s) wait in memory and are lost at power off.", st.hist_waiting);
    const machine_alarm_spec_t full = {
        .code = "W304", .sev = MACHINE_ALARM_WARNING, .title = "History is full", .source = "History",
        .cause = hcause, .remedy = "Copy the history to a flash disk (Settings > Results and USB), then switch the "
                                   "machine off and on: the oldest watches are erased at start-up.",
    };
    machine_alarm_update(&full, st.hist_ok && st.hist_full);
    const machine_alarm_spec_t hlost = {
        .code = "W305", .sev = MACHINE_ALARM_WARNING, .title = "Results missing in the history", .source = "History",
        .cause = "More results waited for room in the history than fit in memory; the oldest were dropped.",
        .remedy = "Switch the machine off and on to free room. The dropped results cannot be recovered.",
    };
    machine_alarm_update(&hlost, st.hist_lost > 0);
}

static void result_task(void *arg)
{
    (void)arg;
    log_open();
    for (;;) {
        event_t e = {.id = EV_WAKE};
        (void)xQueueReceive(s_q, &e, pdMS_TO_TICKS(TICK_MS));
        if (e.id == EV_CONNECT) {
            disk_mount(e.addr);
        } else if (e.id == EV_GONE && e.dev == s_dev) {
            ESP_LOGW(TAG, "USB disk removed");
            disk_release(RESULT_DISK_NONE);
        } else if (e.id == EV_EJECT && s_dev) {
            write_waiting();
            disk_release(RESULT_DISK_EJECTED);
            ESP_LOGI(TAG, "USB disk ejected");
        } else if (e.id == EV_COPY_NEW || e.id == EV_COPY_ALL) {
            copy_run(e.id == EV_COPY_ALL);
        } else if (e.id == EV_FORMAT) {
            format_run();
        }
        if (s_st.hist_ok) {
            log_erase_ahead();
            log_write_waiting();
            if (s_lsum) {
                log_summary();
            }
        }
        write_waiting();
        counter_store();
        alarms();
    }
}

/* ---- API ---- */

void result_status(result_status_t *out)
{
    if (s_lock == NULL) {
        memset(out, 0, sizeof(*out)); /* the HMI polls before result_start() */
        return;
    }
    lock();
    *out = s_st;
    unlock();
}

void result_cfg_get(result_cfg_t *out)
{
    if (s_lock == NULL) {
        *out = s_cfg;
        return;
    }
    lock();
    *out = s_cfg;
    unlock();
}

esp_err_t result_cfg_set(const result_cfg_t *cfg)
{
    ESP_RETURN_ON_FALSE(cfg->baud >= 1200 && cfg->baud <= 115200, ESP_ERR_INVALID_ARG, TAG, "baud");
    ESP_RETURN_ON_FALSE(s_lock, ESP_ERR_INVALID_STATE, TAG, "not started");
    lock();
    const bool baud = cfg->baud != s_cfg.baud;
    s_cfg = *cfg;
    unlock();
    if (baud) {
        (void)uart_set_baudrate(BOARD_QR_UART_PORT, cfg->baud);
    }
    const cfg_blob_t b = {.version = CFG_VERSION, .save_usb = cfg->save_usb, .need_qr = cfg->need_qr, .baud = cfg->baud};
    wake();
    return machine_store_save(KEY_CFG, &b, sizeof(b));
}

void result_eject(void)
{
    const event_t e = {.id = EV_EJECT};
    if (s_q) {
        (void)xQueueSend(s_q, &e, 0);
    }
}

void result_copy(bool all)
{
    const event_t e = {.id = all ? EV_COPY_ALL : EV_COPY_NEW};
    if (s_q && xQueueSend(s_q, &e, 0) == pdTRUE) {
        copy_status(RESULT_COPY_RUNNING, 0, 0, NULL); /* shown at once; the task counts */
    }
}

void result_format(void)
{
    const event_t e = {.id = EV_FORMAT};
    if (s_q && xQueueSend(s_q, &e, 0) == pdTRUE) {
        format_status(RESULT_COPY_RUNNING, NULL); /* shown at once */
    }
}

void result_flash_guard(bool (*erase_begin)(void), void (*erase_end)(void), bool (*pdo)(void))
{
    s_erase_begin = erase_begin;
    s_erase_end = erase_end;
    s_pdo = pdo;
}

void result_counter_reset(void)
{
    lock();
    s_st.total = s_st.ok = s_st.ng = 0;
    s_cnt_dirty = true;
    unlock();
    wake();
}

uint32_t result_hist_seq(void)
{
    if (s_lock == NULL) {
        return 0;
    }
    lock();
    const uint32_t seq = s_hist_seq;
    unlock();
    return seq;
}

bool result_hist_get(uint32_t i, result_rec_t *out)
{
    if (s_lock == NULL) {
        return false;
    }
    lock();
    const bool ok = i < s_hist_seq && i < RESULT_HIST_MAX;
    if (ok) {
        *out = s_hist[(s_hist_seq - 1 - i) % RESULT_HIST_MAX];
    }
    unlock();
    return ok;
}

/* ---- Console ---- */

#if CONFIG_APP_ECAT_CONSOLE
static int cmd_res(int argc, char **argv)
{
    static EXT_RAM_BSS_ATTR result_status_t st;
    result_cfg_t cfg;
    result_cfg_get(&cfg);
    int y, mo, d, h, mi, s = 0;
    const char *op = argc > 1 ? argv[1] : "";
    const bool on = argc == 3 && strcmp(argv[2], "on") == 0, off = argc == 3 && strcmp(argv[2], "off") == 0;
    if ((strcmp(op, "save") == 0 || strcmp(op, "needqr") == 0) && (on || off)) {
        *(op[0] == 's' ? &cfg.save_usb : &cfg.need_qr) = on;
        ESP_ERROR_CHECK_WITHOUT_ABORT(result_cfg_set(&cfg));
    } else if (strcmp(op, "baud") == 0 && argc == 3) {
        cfg.baud = (uint32_t)strtoul(argv[2], NULL, 10);
        ESP_ERROR_CHECK_WITHOUT_ABORT(result_cfg_set(&cfg));
    } else if (strcmp(op, "qr") == 0 && argc <= 3) {
        result_qr_set(argc == 3 ? argv[2] : "");
    } else if (strcmp(op, "eject") == 0) {
        result_eject();
        vTaskDelay(pdMS_TO_TICKS(1000));
    } else if (strcmp(op, "reset") == 0) {
        result_counter_reset();
    } else if (strcmp(op, "format") == 0 && argc == 3 && strcmp(argv[2], "yes") == 0) {
        result_format();
        for (int i = 0; i < 600; i++) { /* up to a minute */
            vTaskDelay(pdMS_TO_TICKS(100));
            result_status(&st);
            if (st.format != RESULT_COPY_RUNNING) {
                break;
            }
        }
    } else if (strcmp(op, "copy") == 0 && argc == 3 && (strcmp(argv[2], "new") == 0 || strcmp(argv[2], "all") == 0)) {
        result_copy(argv[2][0] == 'a');
        vTaskDelay(pdMS_TO_TICKS(500));
    } else if (strcmp(op, "clock") == 0 && argc == 4 && sscanf(argv[2], "%d-%d-%d", &y, &mo, &d) == 3 &&
               sscanf(argv[3], "%d:%d:%d", &h, &mi, &s) >= 2) {
        const struct tm tm = {.tm_year = y - 1900, .tm_mon = mo - 1, .tm_mday = d, .tm_hour = h, .tm_min = mi, .tm_sec = s};
        ESP_ERROR_CHECK_WITHOUT_ABORT(machine_clock_set_local(&tm));
    } else if (strcmp(op, "test") == 0) { /* a made-up line, to check the disk without the machine; not counted */
        static EXT_RAM_BSS_ATTR inspect_status_t is;
        static EXT_RAM_BSS_ATTR inspect_recipe_t ir;
        memset(&is, 0, sizeof(is));
        inspect_recipe_init(&ir, "TEST");
        ir.n_points = 2;
        is.verdict = INSPECT_V_NG;
        is.res[0] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_NG, .mode = INSPECT_MODE_CLICK,
                                       .click = true, .click_a_gf = 180.0f, .click_b_gf = 108.0f, .click_pct = 40.0f};
        is.res[1] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_MEASURED,
                                       .mode = INSPECT_MODE_LINEAR, .peak_gf = 605.0f, .travel_mm = 1.0f};
        lock();
        if (s_st.waiting < RESULT_WAIT_MAX) {
            result_rec_t *r = &s_wait[(s_head + s_st.waiting) % RESULT_WAIT_MAX];
            memset(r, 0, sizeof(*r));
            if (machine_clock_valid()) {
                const time_t t = time(NULL);
                localtime_r(&t, &r->local);
            }
            memcpy(r->qr, s_st.qr, sizeof(r->qr));
            result_rec_points(r, &ir, &is);
            r->counter = s_st.total;
            s_st.waiting++;
        }
        unlock();
        wake();
        vTaskDelay(pdMS_TO_TICKS(1500));
    } else if (argc > 1) {
        printf("res                          status\n"
               "res save|needqr <on|off>     write results to the USB disk | no cycle without a QR code\n"
               "res baud <n>                 scanner baud rate\n"
               "res qr [text]                code for the next cycle, as if scanned (none: clear it)\n"
               "res test                     write a made-up line (TEST) to the disk\n"
               "res eject | reset            release the disk | counter to 0\n"
               "res copy new|all             the history in flash to the disk, folder HISTORY\n"
               "res format yes               format the disk as FAT32 (everything on it is erased)\n"
               "res clock YYYY-MM-DD HH:MM[:SS]\n");
        return 1;
    }
    result_status(&st);
    result_cfg_get(&cfg);
    static const char *const disk[] = {"none", "ready", "NOT READABLE (FAT32 needed)", "ejected"};
    printf("Save %s, QR %s, scanner %" PRIu32 " baud, code \"%s\"\n", cfg.save_usb ? "on" : "off",
           cfg.need_qr ? "required" : "optional", cfg.baud, st.qr);
    printf("USB disk %s%s, %" PRIu32 " of %" PRIu32 " MB free | file \"%s\", %" PRIu32 " written, %" PRIu32 " waiting, %" PRIu32
           " lost\n", disk[st.disk & 3], st.write_error ? ", WRITE ERROR" : "", st.free_mb, st.total_mb, st.file, st.written,
           st.waiting, st.lost);
    char t[32] = "not set";
    if (machine_clock_valid()) {
        const time_t now = time(NULL);
        struct tm tm;
        localtime_r(&now, &tm);
        strftime(t, sizeof(t), "%Y-%m-%d %H:%M:%S", &tm);
    }
    printf("Counter %" PRIu32 " (OK %" PRIu32 ", NG %" PRIu32 ") | clock %s\n", st.total, st.ok, st.ng, t);
    if (!st.hist_ok) {
        printf("History: none (no partition \"reslog\")\n");
    } else {
        printf("History: %" PRIu32 " watches, %" PRIu32 " not copied, %u %% used, %" PRIu32 " waiting, %" PRIu32
               " lost%s | %04d-%02d-%02d .. %04d-%02d-%02d\n", st.hist_count, st.hist_new, st.hist_used_pct,
               st.hist_waiting, st.hist_lost, st.hist_full ? ", FULL" : "", st.hist_first.tm_year + 1900,
               st.hist_first.tm_mon + 1, st.hist_first.tm_mday, st.hist_last.tm_year + 1900, st.hist_last.tm_mon + 1,
               st.hist_last.tm_mday);
    }
    static const char *const copy[] = {"idle", "running", "done", "FAILED"};
    printf("Copy (%s): %s, %" PRIu32 " of %" PRIu32 "%s%s\n", st.copy_all ? "all" : "new", copy[st.copy & 3],
           st.copy_done, st.copy_total, st.copy_why[0] ? ": " : "", st.copy_why);
    if (st.format != RESULT_COPY_IDLE) {
        printf("Format: %s%s%s\n", copy[st.format & 3], st.format_why[0] ? ": " : "", st.format_why);
    }
    return 0;
}
#endif

esp_err_t result_start(void)
{
    ESP_RETURN_ON_FALSE(s_lock == NULL, ESP_ERR_INVALID_STATE, TAG, "already started");
    (void)machine_clock_init(); /* it logs; without a clock the lines have no date */
    cfg_blob_t c;
    if (machine_store_load(KEY_CFG, &c, sizeof(c)) == ESP_OK && c.version == CFG_VERSION && c.baud >= 1200 &&
        c.baud <= 115200) {
        s_cfg = (result_cfg_t){.save_usb = c.save_usb, .need_qr = c.need_qr, .baud = c.baud};
    }
    cnt_blob_t n;
    if (machine_store_load(KEY_CNT, &n, sizeof(n)) == ESP_OK && n.version == CNT_VERSION) {
        s_st.total = n.total;
        s_st.ok = n.ok;
        s_st.ng = n.ng;
    }
    s_q = xQueueCreate(8, sizeof(event_t));
    s_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_q && s_lock, ESP_ERR_NO_MEM, TAG, "queue");
    static const inspect_hooks_t hooks = {.may_start = may_start, .finished = finished};
    inspect_hooks_register(&hooks);
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(result_task, "result", 8192, NULL, 3, NULL, 0) == pdPASS, ESP_ERR_NO_MEM,
                        TAG, "task");
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(usb_task, "res_usb", 4096, NULL, 4, NULL, 0) == pdPASS, ESP_ERR_NO_MEM,
                        TAG, "task");
    ESP_RETURN_ON_ERROR(scanner_start(), TAG, "scanner");
#if CONFIG_APP_ECAT_CONSOLE
    static const esp_console_cmd_t cmd = {
        .command = "res", .help = "Results: USB flash disk, QR scanner, counter, clock; 'res help' lists everything", .func = cmd_res,
    };
    return esp_console_cmd_register(&cmd);
#else
    return ESP_OK;
#endif
}
