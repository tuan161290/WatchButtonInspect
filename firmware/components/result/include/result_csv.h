/*
 * One line of the result file per tested watch (user, 2026-12-04):
 *
 *   Date,Time,QR,Model,Result,P1,P2,...,Counter
 *   2026-12-04,14:05:32,R9ABC123,Watch 7,NG,0.4-144.0-129.5-NG,0.6-151.2-160.8-OK,128
 *
 * P<n> is a point of the cycle: the force in gf at its three check positions and its result, joined
 * with '-'. A force below 0 (noise of a free probe) is written 0.0, so '-' is always the separator;
 * a force that was not measured is "x". Points left out of the cycle have no column.
 *
 * Portable C, no ESP-IDF: also built on the PC by firmware/test.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>
#include "inspect_seq.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RESULT_QR_LEN   128  /*!< With the end zero */
#define RESULT_LINE_MAX 1024 /*!< Enough for the longest line: 16 points and a QR full of quotes */

typedef struct {
    struct tm local;     /*!< When the cycle ended; tm_year 0: the clock was not set */
    char qr[RESULT_QR_LEN];
    char model[INSPECT_NAME_LEN];
    uint8_t verdict;     /*!< inspect_verdict_t */
    uint8_t n;           /*!< Points tested */
    uint32_t counter;    /*!< Counter of the machine after this watch */
    struct {
        uint8_t no;      /*!< Number in the recipe, from 1 */
        uint8_t verdict;
        uint8_t have;    /*!< Bit per check */
        float gf[INSPECT_CHECKS];
    } pt[INSPECT_MAX_POINTS];
} result_rec_t;

/** Fill the points and the verdict of `r` from a finished cycle. */
void result_rec_points(result_rec_t *r, const inspect_recipe_t *recipe, const inspect_status_t *st);

/** Both end with "\r\n". @return length, 0 if `out` is too small */
size_t result_csv_header(const result_rec_t *r, char *out, size_t len);
size_t result_csv_line(const result_rec_t *r, char *out, size_t len);

/** "20261204_Watch_7.csv": one file per day and model ("NODATE_..." without a clock). */
size_t result_csv_name(const result_rec_t *r, char *out, size_t len);

/**
 * Take one byte of the scanner into `buf` (RESULT_QR_LEN bytes), `n` the length so far.
 * A code ends with LF; CR and other control characters are dropped, spaces at the ends too.
 * @return true: a code is complete in `buf`. An empty line or one that is too long gives none.
 */
bool result_scan_byte(char *buf, size_t *n, uint8_t c);

#ifdef __cplusplus
}
#endif
