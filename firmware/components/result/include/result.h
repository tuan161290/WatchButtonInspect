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
 * - Every finished cycle over all points also goes into the history in the machine's flash
 *   (result_log.h, partition "reslog"), saving on or off. result_copy() writes it to the flash disk
 *   as the same files, in the folder HISTORY (user, 2026-12-15: the customer copies the history now
 *   and then). The newest RESULT_HIST_MAX of it are the Results page after a start-up.
 * - With save_card (boards with a memory card slot, card_fitted: the Luckfox Lume) every watch of that history
 *   also goes to "RESULTS/<date>_<model>.csv" on the card, by itself. Watches tested without a card follow when
 *   there is one, also after a power off. result_copy_card() copies the card's files to the flash disk, folder
 *   RESULTS (user, 2026-12-28).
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
    bool save_card; /*!< Write the results to the memory card (card_fitted) */
} result_cfg_t;

typedef enum {
    RESULT_DISK_NONE,
    RESULT_DISK_OK,
    RESULT_DISK_BAD,     /*!< Plugged in but not readable: not FAT32 */
    RESULT_DISK_EJECTED, /*!< May be pulled out */
} result_disk_t;

typedef enum {
    RESULT_COPY_IDLE,
    RESULT_COPY_RUNNING,
    RESULT_COPY_DONE,
    RESULT_COPY_FAILED,
} result_copy_t;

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
    /* History in the machine's flash */
    bool hist_ok;        /*!< The partition "reslog" is there and in use */
    bool hist_full;      /*!< No erased room: watches wait in memory, the oldest are erased at the next start-up */
    uint8_t hist_used_pct;
    uint32_t hist_count;   /*!< Watches in it */
    uint32_t hist_new;     /*!< Not copied to a flash disk yet ("Copy new") */
    uint32_t hist_waiting; /*!< In memory, not in it yet */
    uint32_t hist_lost;    /*!< Dropped since start-up: more waited than fit in memory */
    struct tm hist_first, hist_last; /*!< Its oldest and newest watch; tm_year 0: none, or no clock */
    uint8_t copy;          /*!< result_copy_t */
    bool copy_all;         /*!< The last copy was "all" */
    bool copy_card;        /*!< The last copy was of the memory card: copy_done and _total count files */
    uint32_t copy_done, copy_total;
    uint32_t copy_written; /*!< copy_card: files that were new on the disk, or longer */
    char copy_why[96];     /*!< RESULT_COPY_FAILED: why */
    /* Memory card */
    bool card_fitted;      /*!< This board has a slot for one */
    uint8_t card;          /*!< result_disk_t */
    bool card_error;       /*!< The last write failed: tried again */
    bool card_full;        /*!< ... because it is full */
    uint32_t card_total_mb, card_free_mb;
    char card_file[48];    /*!< Last file written since start-up, "" none */
    uint32_t card_written; /*!< Lines since start-up */
    uint32_t card_waiting; /*!< Watches of the history not on the card yet */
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

/**
 * Copy the history to the flash disk, folder HISTORY: `all` every watch in it (files written anew),
 * else those not copied yet (appended). Runs in the results task; result_status() shows how far.
 */
void result_copy(bool all);

/**
 * Copy the memory card's files to the flash disk, folder RESULTS: new files, and what was added to the others
 * since the last copy; nothing on the disk is overwritten. Runs in the results task, shown as result_copy().
 */
void result_copy_card(void);

/** Write what is waiting, then release the memory card so that it can be taken out. Returns at once. */
void result_card_eject(void);

/** Saving to the memory card is on and there is no usable card. */
bool result_card_missing(const result_cfg_t *cfg, const result_status_t *st);

/** Flash erases of the history: allowed only while erase_begin() says so (app_core.h); pdo(): pause
 *  between page programs. Before result_start(). NULL: never erased, always paced. */
void result_flash_guard(bool (*erase_begin)(void), void (*erase_end)(void), bool (*pdo)(void));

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
