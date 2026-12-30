/*
 * One line of the result file per tested watch (user, 2026-12-04; the points as below since 2026-12-08):
 *
 *   Date,Time,QR,Model,Result,P1,P2,...,Counter,P1 Click Rate %,P2 Click Rate %,...
 *   2026-12-08,14:05:32,R9ABC123,Watch 7,OK,180.0-150.0-16.7-OK,605.0-1.000-MEAS,128,16.7,x
 *   2026-12-08,14:06:10,R9ABC124,Watch 7,NG,305.0-x-x-NG,598.2-1.000-MEAS,129,x,x
 *
 * P<n> is a point of the cycle, its values joined with '-' (user's choice, 2026-12-08: one column per
 * point, as before):
 *   - Click: A (the top of the click, gf), B (its bottom, gf), (A - B) / A in % and the result, OK or
 *     NG. Without a click B and the percent are "x" (A is then the highest force past the contact).
 *   - Linear: the highest force (gf), the travel past the contact (mm) and MEAS (measured, the customer
 *     judges); NG if the button was not touched or the limit force was reached.
 * A button that was not touched has "x" for every value. A value below 0 (noise of a free probe) is
 * written 0, so '-' is always the separator. Points left out of the cycle have no column. Result is OK,
 * NG, or MEAS when every point is Linear.
 *
 * P<n> Click Rate % (user, 2026-12-29) is the percent of that point once more, as a number of its own for
 * Excel; "x" where P<n> has none (no click, not touched, Linear). These columns stand behind Counter, so the
 * columns before them are where they always were. (Until 2026-12-08 a point held the force at each of its zones;
 * before 2026-12-06 at three positions.)
 *
 * Portable C, no ESP-IDF: also built on the PC by firmware/test.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>
#include "inspect_seq.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RESULT_QR_LEN   128  /*!< With the end zero */
#define RESULT_LINE_MAX 2048 /*!< Enough for the longest line: 16 points and a QR full of quotes */
#define RESULT_HDR_MAX  512  /*!< Enough for the header of 16 points */

typedef struct {
    uint8_t no;          /*!< Number in the recipe, from 1 */
    uint8_t verdict;     /*!< inspect_verdict_t */
    uint8_t mode;        /*!< inspect_mode_t */
    bool no_contact;     /*!< The contact force was not reached */
    bool click;          /*!< Click: the click was found */
    bool limit_hit;      /*!< The limit force was reached */
    float a_gf;          /*!< Click: A, the top of the click (without a click the highest force past the contact) */
    float b_gf;          /*!< Click: B, its bottom */
    float pct;           /*!< Click: (A - B) / A x 100 */
    float peak_gf;       /*!< Highest force of the press */
    float travel_mm;     /*!< Contact to where the press ended */
} result_pt_t;

typedef struct {
    struct tm local;     /*!< When the cycle ended; tm_year 0: the clock was not set */
    char qr[RESULT_QR_LEN];
    char model[INSPECT_NAME_LEN];
    uint8_t verdict;     /*!< inspect_verdict_t */
    uint8_t n;           /*!< Points tested */
    uint32_t counter;    /*!< Counter of the machine after this watch */
    uint32_t seq;        /*!< Watch since start-up, from 1 (result.h history) */
    uint32_t tact_ms;    /*!< Tact time of the cycle */
    result_pt_t pt[INSPECT_MAX_POINTS]; /*!< The tested ones, n of them */
} result_rec_t;

/** Fill the points, the verdict and the tact time of `r` from a finished cycle. */
void result_rec_points(result_rec_t *r, const inspect_recipe_t *recipe, const inspect_status_t *st);

/** Both end with "\r\n". @return length, 0 if `out` is too small */
size_t result_csv_header(const result_rec_t *r, char *out, size_t len);
size_t result_csv_line(const result_rec_t *r, char *out, size_t len);

/**
 * What stands in a file already, read to its end: `hdr` (RESULT_HDR_MAX bytes) gets its last header line, ""
 * if it has none; `cut`: its last line has no end (power cut while writing). Check ferror(in) after it.
 */
void result_csv_look(FILE *in, char *hdr, bool *cut);

/** "2026-12-04_Watch_7.csv": one file per day and model ("NODATE_...": measured while the clock was not set). */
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
