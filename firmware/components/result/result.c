/*
 * Results of the tested watches (result.h).
 *
 * Tasks, all on core 0: "result" owns the disk (mount, write, eject), the history in flash
 * (result_log.h: append, erase, copy to the disk), the memory card (fed from that history), the stored
 * counter and the alarms; "res_usb" runs the USB Host Library and the driver's own "USB MSC" task its transfers;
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
#include "machine_lock.h"
#include "machine_store.h"
#include "result.h"
#ifdef __linux__
#include "result_xlsx.h"
#endif
#include "result_log.h"
#include "sdkconfig.h"
#if CONFIG_RESULT_CARD
#include "lume_card.h"
#include "nvs.h"
#include "result_files.h"
#endif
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
#define KEY_CARD       "res_card"
#define CARD_VERSION   1
#define CARD_MNT       "/card"
#define CARD_DIR       CARD_MNT "/RESULTS"
#define CARD_COPY_DIR  MNT "/RESULTS"
#define CARD_BATCH     50        /* watches written before they are made sure of; the queue is looked at between */
#define CARD_SETTLE_US 1000000   /* a new card is given to list its partitions */
#define CARD_RETRY_US  30000000  /* after a second failed write in a row (the first: RETRY_US) */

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
    uint16_t version;
    uint8_t save, reserved;
} card_blob_t;

typedef struct {
    enum { EV_CONNECT, EV_GONE, EV_EJECT, EV_WAKE, EV_COPY_NEW, EV_COPY_ALL, EV_COPY_CARD, EV_CARD_EJECT, EV_CARD_TEST } id;
    uint8_t addr;
    msc_host_device_handle_t dev;
} event_t;

static QueueHandle_t s_q;
static SemaphoreHandle_t s_lock;
static UBaseType_t s_lock_own; /* machine_lock.h */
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
static char s_hdr[RESULT_HDR_MAX]; /* last header in it */
static bool s_cut;           /* its last line has no end (power cut while writing) */
static int64_t s_retry_at;
#ifdef __linux__
static char s_xl_path[64];   /* file with lines that its workbook does not have yet */
#endif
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
static char s_cpath[80], s_chdr[RESULT_HDR_MAX];
static bool s_ccut;
static EXT_RAM_BSS_ATTR char s_cnew[COPY_FILES][80]; /* copy all: files written anew so far */
static int s_n_cnew;
#if CONFIG_RESULT_CARD
/* Memory card: task "result" only */
static uint32_t s_card_id;      /* the card that was mounted (or could not be), 0 none */
static uint32_t s_card_seen;    /* a new one, waiting for CARD_SETTLE_US since s_card_seen_at */
static int64_t s_card_seen_at;
static bool s_card_on;          /* mounted */
static bool s_card_look;        /* what was written last is not known: look for the lines in the file first */
static int64_t s_card_retry_at; /* after a failure */
static uint32_t s_card_fails;   /* in a row */
static result_log_pos_t s_card_pos; /* the first watch of the history not on the card yet */
static result_file_t s_card_file;
#endif

/* The inspection task (a run finished) and the LVGL task take it: whoever holds it runs at a fixed
 * priority (machine_lock.h, 2026-12-14). */
static void lock(void)
{
    machine_lock_take(s_lock, &s_lock_own);
}

static void unlock(void)
{
    machine_lock_give(s_lock, s_lock_own);
}

static void wake(void)
{
    const event_t e = {.id = EV_WAKE};
    (void)xQueueSend(s_q, &e, 0); /* full: the task is awake anyway */
}

/* ---- Hooks of the inspection ---- */

static inspect_err_t may_start(void *ctx, const char **why)
{
    (void)ctx;
    *why = "";
    /* Without a clock the cycle runs too, its result has no date: the HMI warns in red (user, 2026-12-29) */
    lock();
    const bool ok = !s_cfg.need_qr || s_st.qr[0] != '\0';
    memcpy(s_run_qr, s_st.qr, sizeof(s_run_qr));
    s_run_seq = s_qr_seq;
    unlock();
    return ok ? INSPECT_ERR_NONE : INSPECT_ERR_NO_CODE;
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
#ifdef __linux__
    s_xl_path[0] = '\0';
#endif
    lock();
    s_st.disk = state;
    s_st.write_error = false;
    s_st.total_mb = s_st.free_mb = 0;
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

/* What stands in the file already: its last header, and whether its last line is complete. */
static void file_look(const char *path)
{
    snprintf(s_path, sizeof(s_path), "%s", path);
    s_hdr[0] = '\0';
    s_cut = false;
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        return; /* a new file */
    }
    result_csv_look(f, s_hdr, &s_cut);
    fclose(f);
}

/* The Excel workbook beside a result file (result_xlsx.h; the Lume only: the ESP32's disk holds two open files
 * and no rename over an old one). Its failure is no write error: the CSV file has every line, and the next watch
 * makes the workbook anew. */
static void workbook(const char *csv)
{
#ifdef __linux__
    const int64_t t0 = esp_timer_get_time();
    if (!result_xlsx_make(csv)) {
        ESP_LOGW(TAG, "Excel file of %s: %s", csv, strerror(errno));
    } else {
        ESP_LOGI(TAG, "Excel file of %s made in %lld ms", csv, (long long)((esp_timer_get_time() - t0) / 1000));
    }
#else
    (void)csv;
#endif
}

static void workbook_live(void)
{
#ifdef __linux__
    if (s_xl_path[0] != '\0') {
        workbook(s_xl_path);
        s_xl_path[0] = '\0';
    }
#endif
}

static bool line_write(const result_rec_t *r)
{
    static char hdr[RESULT_HDR_MAX];
    char path[64] = MNT "/";
    const size_t at = strlen(path);
    if (result_csv_name(r, path + at, sizeof(path) - at) == 0 || result_csv_header(r, hdr, sizeof(hdr)) == 0) {
        return false;
    }
    if (strcmp(path, s_path) != 0) {
        workbook_live(); /* of the file before this one */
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
#ifdef __linux__
    memcpy(s_xl_path, path, sizeof(s_xl_path));
#endif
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
            workbook_live(); /* once, after the last line */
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

#if CONFIG_APP_ECAT_CONSOLE || CONFIG_RESULT_CARD
/* The made-up watch of 'res test' */
static void test_record(result_rec_t *r)
{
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
    if (machine_clock_valid()) {
        const time_t t = time(NULL);
        localtime_r(&t, &r->local);
    }
    result_rec_points(r, &ir, &is);
    r->counter = s_st.total;
}
#endif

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
#if CONFIG_RESULT_CARD
    const uint32_t card = result_log_count_from(&s_log, s_card_pos);
#else
    const uint32_t card = 0;
#endif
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
    s_st.card_waiting = card;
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

#if CONFIG_RESULT_CARD
static void card_pos_load(void);
#endif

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
#if CONFIG_RESULT_CARD
    card_pos_load();
#endif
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
            s_st.card_waiting += s_st.card_fitted;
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
    if (ok) {
        workbook(s_cpath);
    }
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
            result_csv_look(f, s_chdr, &s_ccut);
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
    s_st.copy_card = false;
    unlock();
    if (!s_st.hist_ok) {
        copy_status(RESULT_COPY_FAILED, 0, 0, "No history on this machine");
        return;
    }
    if (s_vfs == NULL) {
        copy_status(RESULT_COPY_FAILED, 0, 0, "No USB disk");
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
        static char hdr[RESULT_HDR_MAX];
        char path[80] = HIST_DIR "/";
        const size_t at = strlen(path);
        if (result_csv_name(&s_lrec, path + at, sizeof(path) - at) == 0 ||
            result_csv_header(&s_lrec, hdr, sizeof(hdr)) == 0) {
            continue;
        }
        if (strcmp(path, s_cpath) != 0) {
            const bool had = s_cpath[0] != '\0';
            if (!copy_close()) {
                why = "Writing to the USB disk failed (full, or pulled out?)";
                break;
            }
            if (had && !all) {
                s_cpos = here; /* what is closed is on the disk */
                cpos_save();
            }
            if (!copy_open(path, all)) {
                ESP_LOGE(TAG, "copy: open %s: %s", path, strerror(errno));
                why = "Cannot write a file on the USB disk";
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
            why = "Writing to the USB disk failed (full, or pulled out?)";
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
        why = "Writing to the USB disk failed (full, or pulled out?)";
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

/* ---- Memory card (task "result") ---- */

#if CONFIG_RESULT_CARD
/*
 * The card gets its lines out of the history in flash, from s_card_pos on: what was tested without a card (or
 * while it failed) follows when there is one again, also after a power off. The place is stored after the
 * lines are on the card, so a power cut in between can only make a line come twice, and s_card_look sees that.
 */

/* In a file of its own (NVS of the Lume), not in the machine store: it changes with every phone */
static void card_pos_load(void)
{
    nvs_handle_t h;
    uint32_t b[3] = {0};
    size_t n = sizeof(b);
    s_card_pos = (result_log_pos_t){.seq = 0, .off = RESULT_LOG_HDR}; /* nothing written yet */
    if (nvs_open("result", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    const result_log_pos_t end = result_log_end(&s_log);
    if (nvs_get_blob(h, "card_pos", b, &n) == ESP_OK && n == sizeof(b) && b[0] == CARD_VERSION) {
        const result_log_pos_t p = {.seq = b[1], .off = b[2]};
        if (!result_log_pos_before(end, p)) { /* else the history is another one: begin again */
            s_card_pos = p;
        }
    }
    nvs_close(h);
}

static bool card_pos_save(void)
{
    nvs_handle_t h;
    if (nvs_open("result", NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    const uint32_t b[3] = {CARD_VERSION, s_card_pos.seq, s_card_pos.off};
    const bool ok = nvs_set_blob(h, "card_pos", b, sizeof(b)) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

static void card_free_space(void)
{
    uint64_t total = 0, avail = 0;
    if (esp_vfs_fat_info(CARD_MNT, &total, &avail) == ESP_OK) {
        lock();
        s_st.card_total_mb = (uint32_t)(total >> 20);
        s_st.card_free_mb = (uint32_t)(avail >> 20);
        unlock();
    }
}

static void card_release(uint8_t state)
{
    result_file_reset(&s_card_file);
    if (s_card_on) {
        lume_card_unmount(CARD_MNT);
        s_card_on = false;
    }
    s_card_fails = 0;
    lock();
    s_st.card = state;
    s_st.card_error = s_st.card_full = false;
    s_st.card_total_mb = s_st.card_free_mb = 0;
    unlock();
}

static bool card_mount(void)
{
    s_card_on = lume_card_mount(CARD_MNT) == ESP_OK;
    s_card_look = true;
    return s_card_on;
}

static void card_failed(int err)
{
    ESP_LOGE(TAG, "memory card: %s", strerror(err));
    result_file_drop(&s_card_file);
    s_card_look = true;
    s_card_retry_at = esp_timer_get_time() + (s_card_fails++ ? CARD_RETRY_US : RETRY_US);
    lock();
    s_st.card_error = true;
    s_st.card_full = err == ENOSPC;
    unlock();
}

/* A card was put in or taken out */
static void card_poll(void)
{
    const uint32_t id = lume_card_id();
    const int64_t now = esp_timer_get_time();
    if (s_card_id != 0 && id != s_card_id) {
        ESP_LOGW(TAG, "memory card removed");
        card_release(RESULT_DISK_NONE);
        s_card_id = 0;
    }
    if (id == 0 || s_card_id != 0) {
        s_card_seen = 0;
        return;
    }
    if (id != s_card_seen) {
        s_card_seen = id;
        s_card_seen_at = now;
    }
    if (now - s_card_seen_at < CARD_SETTLE_US) {
        return;
    }
    s_card_id = id;
    s_card_retry_at = 0;
    const bool ok = card_mount();
    lock();
    s_st.card = ok ? RESULT_DISK_OK : RESULT_DISK_BAD;
    unlock();
    if (ok) {
        card_free_space();
        ESP_LOGI(TAG, "memory card ready: %" PRIu32 " MB free of %" PRIu32 " MB, %" PRIu32 " watches to write",
                 s_st.card_free_mb, s_st.card_total_mb, s_st.card_waiting);
    }
}

/* Mounted and usable. After a failure the card is mounted anew: Linux makes it read-only on some errors. */
static bool card_ready(void)
{
    if (s_card_id == 0 || s_st.card != RESULT_DISK_OK || esp_timer_get_time() < s_card_retry_at) {
        return false;
    }
    if (s_card_fails > 0) {
        if (s_card_on) {
            lume_card_unmount(CARD_MNT);
        }
        if (!card_mount()) {
            card_failed(EIO);
            return false;
        }
    }
    if (mkdir(CARD_DIR, 0777) != 0 && errno != EEXIST) {
        card_failed(errno);
        return false;
    }
    return true;
}

/* What the card does not have yet, up to CARD_BATCH watches */
static void card_write(void)
{
    lock();
    const bool any = s_cfg.save_card && s_st.hist_ok && s_st.card_waiting > 0;
    unlock();
    if (!any || !card_ready()) {
        return;
    }
    const result_log_pos_t stop = result_log_end(&s_log);
    result_log_pos_t pos = s_card_pos;
    uint32_t done = 0, n;
    while (done < CARD_BATCH && (n = result_log_next(&s_log, &pos, &stop, s_pay, sizeof(s_pay))) != 0) {
        done++;
        if (result_log_decode(s_pay, n, &s_lrec) && !result_file_add(&s_card_file, CARD_DIR, &s_lrec, s_card_look)) {
            card_failed(s_card_file.err);
            return;
        }
    }
    char file[sizeof(s_st.card_file)];
    const char *slash = strrchr(s_card_file.path, '/');
    snprintf(file, sizeof(file), "%s", slash ? slash + 1 : "");
    if (!result_file_close(&s_card_file)) {
        card_failed(s_card_file.err);
        return;
    }
    s_card_pos = done < CARD_BATCH ? stop : pos;
    if (!card_pos_save()) {
        ESP_LOGE(TAG, "memory card: the place in the history is not stored"); /* at worst lines twice after a restart */
    }
    if (s_card_look) { /* from now on it is known what stands in the file */
        s_card_look = false;
        result_file_drop(&s_card_file);
    }
    s_card_fails = 0;
    const uint32_t left = result_log_count_from(&s_log, s_card_pos);
    lock();
    const uint32_t before = s_st.card_written;
    s_st.card_written += done;
    s_st.card_waiting = left;
    s_st.card_error = s_st.card_full = false;
    if (file[0]) {
        snprintf(s_st.card_file, sizeof(s_st.card_file), "%s", file);
    }
    unlock();
    if (before == 0 || before / FREE_EVERY != (before + done) / FREE_EVERY) {
        card_free_space();
    }
    if (left > 0) {
        wake();
    }
}

static void card_copy_step(const result_dir_copy_t *c)
{
    copy_status(RESULT_COPY_RUNNING, c->done, c->total, NULL);
    log_write_waiting(); /* watches tested meanwhile */
}

/* The card's files to the flash disk, folder RESULTS */
static void card_copy(void)
{
    lock();
    s_st.copy_card = true;
    unlock();
    if (s_vfs == NULL) {
        copy_status(RESULT_COPY_FAILED, 0, 0, "No USB disk");
        return;
    }
    if (!s_card_on) {
        copy_status(RESULT_COPY_FAILED, 0, 0, "No memory card");
        return;
    }
    copy_status(RESULT_COPY_RUNNING, 0, 0, NULL);
    result_dir_copy_t c;
    const bool ok = result_dir_copy(CARD_DIR, CARD_COPY_DIR, card_copy_step, &c);
    lock();
    s_st.copy_written = c.written;
    unlock();
    s_path[0] = '\0'; /* the disk changed under the live file's look */
    disk_free_space();
    copy_status(ok ? RESULT_COPY_DONE : RESULT_COPY_FAILED, c.done, c.total, c.why);
    ESP_LOGI(TAG, "copy: memory card, %" PRIu32 " of %" PRIu32 " files, %" PRIu32 " written%s%s", c.done, c.total,
             c.written, ok ? "" : ": ", ok ? "" : c.why);
}

/* A made-up line (TEST) to check the card without the machine; not in the history, not counted */
static void card_test(void)
{
    if (!card_ready()) {
        ESP_LOGW(TAG, "memory card: not ready");
        return;
    }
    memset(&s_lrec, 0, sizeof(s_lrec));
    test_record(&s_lrec);
    if (result_file_add(&s_card_file, CARD_DIR, &s_lrec, false) && result_file_close(&s_card_file)) {
        ESP_LOGI(TAG, "memory card: test line written to %s", s_card_file.path);
        s_card_fails = 0;
        lock();
        s_st.card_error = s_st.card_full = false;
        unlock();
    } else {
        card_failed(s_card_file.err);
    }
}
#endif /* CONFIG_RESULT_CARD */

bool result_card_missing(const result_cfg_t *cfg, const result_status_t *st)
{
    return st->card_fitted && cfg->save_card && (st->card != RESULT_DISK_OK || st->card_error);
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
             st.disk == RESULT_DISK_BAD       ? "The USB disk is not readable (FAT32 needed)"
             : st.disk == RESULT_DISK_EJECTED ? "The USB disk was ejected"
             : st.write_error                 ? "Writing to the USB disk failed (full or write protected?)"
                                              : "No USB disk in the USB port", st.waiting);
    const machine_alarm_spec_t disk = {
        .code = "W301", .sev = MACHINE_ALARM_WARNING, .title = "Results are not saved to USB", .source = "USB",
        .cause = cause, .remedy = "Plug in a FAT32 USB disk: the waiting results are written at once. Or switch "
                                  "saving off in Settings › Results and USB.",
    };
    machine_alarm_update(&disk, settled && result_disk_missing(&cfg, &st));
    const machine_alarm_spec_t lost = {
        .code = "W302", .sev = MACHINE_ALARM_WARNING, .title = "Results were lost", .source = "USB",
        .cause = "More results waited for a USB disk than fit in memory; the oldest were dropped.",
        .remedy = "Plug in a USB disk. The lost results cannot be recovered.",
    };
    machine_alarm_update(&lost, st.lost > 0);
    const machine_alarm_spec_t clock = {
        .code = "W303", .sev = MACHINE_ALARM_WARNING, .title = "Clock not set", .source = "Results",
        .cause = "The clock lost its time while the power was off. The results are saved without date and time.",
        .remedy = "Tap the clock at the top right and set date and time. If this comes back after a night without "
                  "power, change the clock battery on the controller board.",
    };
    machine_alarm_update(&clock, !machine_clock_valid());
    char hcause[MACHINE_ALARM_CAUSE_LEN];
    snprintf(hcause, sizeof(hcause), "No erased room left in the machine's history. %" PRIu32
             " result(s) wait in memory and are lost at power off.", st.hist_waiting);
    const machine_alarm_spec_t full = {
        .code = "W304", .sev = MACHINE_ALARM_WARNING, .title = "History is full", .source = "History",
        .cause = hcause, .remedy = "Copy the history to a USB disk (Settings › Results and USB), then switch the "
                                   "machine off and on: the oldest phones are erased at start-up.",
    };
    machine_alarm_update(&full, st.hist_ok && st.hist_full);
    const machine_alarm_spec_t hlost = {
        .code = "W305", .sev = MACHINE_ALARM_WARNING, .title = "Results missing in the history", .source = "History",
        .cause = "More results waited for room in the history than fit in memory; the oldest were dropped.",
        .remedy = "Switch the machine off and on to free room. The dropped results cannot be recovered.",
    };
    machine_alarm_update(&hlost, st.hist_lost > 0);
    char ccause[MACHINE_ALARM_CAUSE_LEN];
    snprintf(ccause, sizeof(ccause), "%s. %" PRIu32 " result(s) wait in the machine's history; they are not lost.",
             st.card == RESULT_DISK_BAD       ? "The memory card is not readable (FAT32 needed)"
             : st.card == RESULT_DISK_EJECTED ? "The memory card was ejected"
             : st.card_full                   ? "The memory card is full"
             : st.card_error                  ? "Writing to the memory card failed (write protected?)"
                                              : "No memory card in the slot", st.card_waiting);
    const machine_alarm_spec_t card = {
        .code = "W306", .sev = MACHINE_ALARM_WARNING, .title = "Results are not saved to the memory card",
        .source = "Memory card", .cause = ccause,
        .remedy = "Put in a FAT32 microSD card: the waiting results are written at once. Or switch saving off in "
                  "Settings › Results and USB.",
    };
    machine_alarm_update(&card, settled && result_card_missing(&cfg, &st));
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
        }
#if CONFIG_RESULT_CARD
        else if (e.id == EV_COPY_CARD) {
            log_write_waiting();
            card_write();
            card_copy();
        } else if (e.id == EV_CARD_EJECT && s_card_id != 0) {
            card_write();
            card_release(RESULT_DISK_EJECTED); /* until it is taken out */
            ESP_LOGI(TAG, "memory card ejected");
        } else if (e.id == EV_CARD_TEST) {
            card_test();
        }
#endif
        if (s_st.hist_ok) {
            log_erase_ahead();
            log_write_waiting();
            if (s_lsum) {
                log_summary();
            }
        }
        write_waiting();
#if CONFIG_RESULT_CARD
        card_poll();
        card_write();
#endif
        counter_store();
        machine_clock_tick();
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
    const bool baud = cfg->baud != s_cfg.baud, card = cfg->save_card != s_cfg.save_card;
    s_cfg = *cfg;
    unlock();
    if (baud) {
        (void)uart_set_baudrate(BOARD_QR_UART_PORT, cfg->baud);
    }
    const cfg_blob_t b = {.version = CFG_VERSION, .save_usb = cfg->save_usb, .need_qr = cfg->need_qr, .baud = cfg->baud};
    wake();
    if (card) {
        const card_blob_t k = {.version = CARD_VERSION, .save = cfg->save_card};
        ESP_RETURN_ON_ERROR(machine_store_save(KEY_CARD, &k, sizeof(k)), TAG, "store");
    }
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

void result_copy_card(void)
{
#if CONFIG_RESULT_CARD
    const event_t e = {.id = EV_COPY_CARD};
    if (s_q && xQueueSend(s_q, &e, 0) == pdTRUE) {
        lock();
        s_st.copy_card = true;
        unlock();
        copy_status(RESULT_COPY_RUNNING, 0, 0, NULL);
    }
#endif
}

void result_card_eject(void)
{
#if CONFIG_RESULT_CARD
    const event_t e = {.id = EV_CARD_EJECT};
    if (s_q) {
        (void)xQueueSend(s_q, &e, 0);
    }
#endif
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
#if CONFIG_RESULT_CARD
    } else if (strcmp(op, "card") == 0 && (on || off)) {
        cfg.save_card = on;
        ESP_ERROR_CHECK_WITHOUT_ABORT(result_cfg_set(&cfg));
    } else if (strcmp(op, "card") == 0 && argc == 3 && strcmp(argv[2], "eject") == 0) {
        result_card_eject();
        vTaskDelay(pdMS_TO_TICKS(1000));
    } else if (strcmp(op, "card") == 0 && argc == 3 && strcmp(argv[2], "copy") == 0) {
        result_copy_card();
        vTaskDelay(pdMS_TO_TICKS(500));
    } else if (strcmp(op, "card") == 0 && argc == 3 && strcmp(argv[2], "test") == 0) {
        const event_t e = {.id = EV_CARD_TEST};
        (void)xQueueSend(s_q, &e, 0);
        vTaskDelay(pdMS_TO_TICKS(1500));
#endif
    } else if (strcmp(op, "copy") == 0 && argc == 3 && (strcmp(argv[2], "new") == 0 || strcmp(argv[2], "all") == 0)) {
        result_copy(argv[2][0] == 'a');
        vTaskDelay(pdMS_TO_TICKS(500));
    } else if (strcmp(op, "clock") == 0 && argc == 4 && sscanf(argv[2], "%d-%d-%d", &y, &mo, &d) == 3 &&
               sscanf(argv[3], "%d:%d:%d", &h, &mi, &s) >= 2) {
        const struct tm tm = {.tm_year = y - 1900, .tm_mon = mo - 1, .tm_mday = d, .tm_hour = h, .tm_min = mi, .tm_sec = s};
        ESP_ERROR_CHECK_WITHOUT_ABORT(machine_clock_set_local(&tm));
    } else if (strcmp(op, "test") == 0) { /* a made-up line, to check the disk without the machine; not counted */
        lock();
        if (s_st.waiting < RESULT_WAIT_MAX) {
            result_rec_t *r = &s_wait[(s_head + s_st.waiting) % RESULT_WAIT_MAX];
            memset(r, 0, sizeof(*r));
            memcpy(r->qr, s_st.qr, sizeof(r->qr));
            test_record(r);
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
#if CONFIG_RESULT_CARD
               "res card on|off              write every result to the memory card\n"
               "res card copy|eject|test     its files to the USB disk, folder RESULTS | release it | a made-up line\n"
#endif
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
    if (st.card_fitted) {
        printf("Memory card: saving %s, %s%s, %" PRIu32 " of %" PRIu32 " MB free | file \"%s\", %" PRIu32 " written, %" PRIu32
               " waiting\n", cfg.save_card ? "on" : "off", disk[st.card & 3],
               st.card_full ? ", FULL" : st.card_error ? ", WRITE ERROR" : "", st.card_free_mb, st.card_total_mb,
               st.card_file, st.card_written, st.card_waiting);
    }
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
    printf("Copy (%s): %s, %" PRIu32 " of %" PRIu32 "%s%s\n", st.copy_card ? "card" : st.copy_all ? "all" : "new", copy[st.copy & 3],
           st.copy_done, st.copy_total, st.copy_why[0] ? ": " : "", st.copy_why);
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
#if CONFIG_RESULT_CARD
    card_blob_t k;
    s_cfg.save_card = machine_store_load(KEY_CARD, &k, sizeof(k)) != ESP_OK || k.version != CARD_VERSION || k.save;
    s_st.card_fitted = true;
#endif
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
