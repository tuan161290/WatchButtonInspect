/*
 * History of the tested watches in the machine's own flash (user, 2026-12-15: the customer plugs in a
 * USB flash disk now and then and copies the test history to it).
 *
 * The partition "reslog" is a ring of 4 KB sectors. A sector starts with {RESULT_LOG_MAGIC, seq}, seq
 * counting up from 1 with every sector opened, then records: a word {len, crc16 of the payload} and
 * the payload, padded to 4 bytes. The payload is a watch (result_log_encode).
 *
 * Why not FAT on the flash: a flash erase stalls both cores for longer than the drives' 100 ms
 * watchdog, so nothing may be erased while EtherCAT exchanges process data (HANDOVER.md, section 10).
 * Here a record only programs erased flash; sectors are erased by result_log_erase_next(), which the
 * caller runs only while the bus is not in SAFE-OP or OP (in practice at start-up), and only so far
 * that RESULT_LOG_FREE_TARGET sectors ahead are erased: old records stay until the room is needed.
 *
 * Power cuts: the payload is programmed before its word, so a record without its word leaves flash
 * that is not erased after the last record: result_log_init() then closes that sector. A word whose
 * payload does not match its crc is skipped.
 *
 * Plain C without ESP-IDF: also built on the PC by firmware/test (result_test). Not thread safe: one
 * task (the results task) owns it.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "result_csv.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RESULT_LOG_SECTOR      4096u
#define RESULT_LOG_MAGIC       0x31474C52u /* "RLG1" */
#define RESULT_LOG_HDR         8u          /* sector header */
#define RESULT_LOG_PAYLOAD_MAX 1024u       /* a watch with 16 points and a long QR code: about 540 */
#define RESULT_LOG_DIRTY       UINT32_MAX  /* seq of a sector that must be erased before use */

typedef struct {
    void *ctx;
    /** Read `len` bytes at offset `off` of the partition. */
    bool (*read)(void *ctx, uint32_t off, void *buf, uint32_t len);
    /** Program erased flash at `off`. */
    bool (*write)(void *ctx, uint32_t off, const void *buf, uint32_t len);
    /** Erase the sector at `off`. */
    bool (*erase)(void *ctx, uint32_t off);
} result_log_io_t;

/** A place in the log: the sector by its seq and the offset of a record in it. */
typedef struct {
    uint32_t seq;
    uint32_t off;
} result_log_pos_t;

typedef struct {
    result_log_io_t io;
    uint32_t n_sec;
    uint32_t *seq;     /*!< Per sector: its seq; 0 erased; RESULT_LOG_DIRTY to be erased */
    uint16_t *count;   /*!< Per sector: its good records */
    uint32_t cur;      /*!< Sector being written; n_sec: none yet */
    uint32_t wr;       /*!< Offset of the next record in it */
    uint32_t next_seq; /*!< For the next sector opened */
    uint32_t records;  /*!< Good records in the log */
} result_log_t;

typedef enum {
    RESULT_LOG_OK,
    RESULT_LOG_FULL, /*!< No erased sector to go on with: result_log_erase_next() first */
    RESULT_LOG_IO,   /*!< The flash refused; the sector is closed */
    RESULT_LOG_BIG,  /*!< Payload too long */
} result_log_err_t;

/** Look at the partition (n_sec sectors); `seq` and `count` have n_sec entries. */
void result_log_init(result_log_t *l, const result_log_io_t *io, uint32_t n_sec, uint32_t *seq, uint16_t *count);

result_log_err_t result_log_append(result_log_t *l, const uint8_t *payload, uint32_t len);

/** Sectors erased in a row after the one being written. */
uint32_t result_log_free_ahead(const result_log_t *l);

/**
 * Erase one sector when fewer than `target` are erased ahead: the next after them, the oldest records
 * (or a sector to be erased). @return true if one was erased (call again), false: nothing to do or failed
 */
bool result_log_erase_next(result_log_t *l, uint32_t target);

/** The oldest record. @return false: the log is empty */
bool result_log_first(const result_log_t *l, result_log_pos_t *pos);

/** Where the next record will be: past the newest one. */
result_log_pos_t result_log_end(const result_log_t *l);

/**
 * Read the record at `pos` (or the next good one after it) into `buf` and move `pos` past it. A `pos`
 * whose sector is gone (erased) goes on with the oldest record after it; {0, RESULT_LOG_HDR} is before
 * every record.
 * `stop` (may be NULL): read nothing at or past it. @return its length, 0 when there are no more
 */
uint32_t result_log_next(const result_log_t *l, result_log_pos_t *pos, const result_log_pos_t *stop, uint8_t *buf,
                         uint32_t len);

/** Good records from `pos` up to the end. */
uint32_t result_log_count_from(const result_log_t *l, result_log_pos_t pos);

/** `a` before `b`. */
bool result_log_pos_before(result_log_pos_t a, result_log_pos_t b);

/** A watch as a payload. @return length, 0 if `out` is too small */
uint32_t result_log_encode(const result_rec_t *r, uint8_t *out, uint32_t len);
/** Back to a watch (seq 0). @return false: not a watch of this format */
bool result_log_decode(const uint8_t *in, uint32_t len, result_rec_t *r);

#ifdef __cplusplus
}
#endif
