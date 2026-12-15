/*
 * Results of the tested watches (result.h).
 *
 * Tasks, all on core 0: "result" owns the disk (mount, write, eject), the stored counter and the
 * alarms; "res_usb" runs the USB Host Library and the driver's own "USB MSC" task its transfers;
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
    enum { EV_CONNECT, EV_GONE, EV_EJECT, EV_WAKE } id;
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
        .cause = cause, .remedy = "Plug in a FAT32 flash disk: the waiting results are written at once. Or switch saving "
                                  "off in Settings > Results and USB.",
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
}

static void result_task(void *arg)
{
    (void)arg;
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
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(result_task, "result", 6144, NULL, 3, NULL, 0) == pdPASS, ESP_ERR_NO_MEM,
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
