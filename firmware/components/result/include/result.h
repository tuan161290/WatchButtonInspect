/*
 * Results of the tested watches: QR code from the scanner, counters, and the file on a USB flash
 * disk (user, 2026-12-04).
 *
 * - The scanner sends the QR code over RS232 (a MAX3232 on UART2, board_pins.h), ended with LF. The
 *   code belongs to the next cycle over all points and is used up when that cycle has finished; a
 *   cycle that was stopped keeps it. With need_qr a cycle without a code is refused.
 * - A finished cycle over all points counts, and with save_usb its line (result_csv.h) goes into
 *   "<date>_<model>.csv" in the root of the flash disk (FAT32, any USB-A port of the board).
 *   Without a disk the machine keeps running: the lines wait in RAM (RESULT_WAIT_MAX, lost at
 *   power off) and are written when a disk is there; alarm W301 says so.
 * - The file is opened, written and closed for every line, so a disk pulled out between two watches
 *   has everything. Eject first all the same: it makes sure nothing is being written.
 *
 * Core 0 only. Nothing here blocks on the disk except the task of this component.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "result_csv.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RESULT_WAIT_MAX 500

typedef struct {
    bool save_usb;  /*!< Write the results to the flash disk */
    bool need_qr;   /*!< No cycle without a scanned code */
    uint32_t baud;  /*!< Scanner, 8N1 */
} result_cfg_t;

typedef enum {
    RESULT_DISK_NONE,
    RESULT_DISK_OK,
    RESULT_DISK_BAD,     /*!< Plugged in but not readable: not FAT32 */
    RESULT_DISK_EJECTED, /*!< May be pulled out */
} result_disk_t;

typedef struct {
    uint8_t disk;        /*!< result_disk_t */
    bool write_error;    /*!< The last write failed (full, write protected, pulled out): tried again */
    uint32_t total_mb, free_mb;
    char file[48];       /*!< Last file written, "" none */
    uint32_t written;    /*!< Lines since start-up */
    uint32_t waiting;    /*!< Lines in RAM */
    uint32_t lost;       /*!< Lines dropped since start-up: more than RESULT_WAIT_MAX were waiting */
    char qr[RESULT_QR_LEN]; /*!< Code for the next cycle, "" none */
    uint32_t total, ok, ng; /*!< Counter (stored): watches since it was reset. total has those without limits too */
} result_status_t;

/** Load the settings, register with inspect.h, start the scanner and the USB host. After inspect_start(). */
esp_err_t result_start(void);

void result_status(result_status_t *out);

void result_cfg_get(result_cfg_t *out);
/** Set and store. @return ESP_ERR_INVALID_ARG: baud not 1200..115200 */
esp_err_t result_cfg_set(const result_cfg_t *cfg);

/** The code for the next cycle, as if scanned ("": none). */
void result_qr_set(const char *qr);

/** Write what is waiting, then release the disk so that it can be pulled out. Returns at once. */
void result_eject(void);

void result_counter_reset(void);

/** Saving is on and there is no usable disk. */
bool result_disk_missing(const result_cfg_t *cfg, const result_status_t *st);

/*
 * History for the Results page (user, 2026-12-08): the last RESULT_HIST_MAX watches, also with
 * saving off. In RAM only: empty after a power off (the file on the disk keeps everything).
 */
#define RESULT_HIST_MAX 200

/** Watches since start-up: the seq of the newest one, 0 none. Changes with every watch. */
uint32_t result_hist_seq(void);

/** The i-th latest watch, 0 the newest. @return false: i is past the history */
bool result_hist_get(uint32_t i, result_rec_t *out);

#ifdef __cplusplus
}
#endif
