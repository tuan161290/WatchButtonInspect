/*
 * PC test of the watch history in flash (components/result/result_log.c): a flash of 16 sectors in
 * RAM that, like NOR flash, only clears bits when programmed and refuses nothing.
 */

#include <stdio.h>
#include <string.h>
#include "result_log.h"

#define N_SEC 16u

static uint8_t g_flash[N_SEC * RESULT_LOG_SECTOR];
static int g_checks, g_fail;
static uint32_t g_erases;
static int g_cut_after = -1; /* program calls until a power cut: the cut call writes only half */

static void check(bool ok, const char *what)
{
    g_checks++;
    g_fail += !ok;
    printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
}

static bool fl_read(void *ctx, uint32_t off, void *buf, uint32_t len)
{
    (void)ctx;
    memcpy(buf, g_flash + off, len);
    return true;
}

static bool fl_write(void *ctx, uint32_t off, const void *buf, uint32_t len)
{
    (void)ctx;
    const uint8_t *p = buf;
    uint32_t n = len;
    if (g_cut_after == 0) {
        n = len / 2;
    }
    for (uint32_t i = 0; i < n; i++) {
        g_flash[off + i] &= p[i]; /* NOR: programming only clears bits */
    }
    if (g_cut_after >= 0) {
        g_cut_after--;
    }
    return true;
}

static bool fl_erase(void *ctx, uint32_t off)
{
    (void)ctx;
    memset(g_flash + off, 0xFF, RESULT_LOG_SECTOR);
    g_erases++;
    return true;
}

static const result_log_io_t IO = {.read = fl_read, .write = fl_write, .erase = fl_erase};
static uint32_t g_seq[N_SEC];
static uint16_t g_count[N_SEC];

static void watch(result_rec_t *r, uint32_t counter, int points)
{
    memset(r, 0, sizeof(*r));
    r->local = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 15, .tm_hour = 9, .tm_min = 30, .tm_sec = 12};
    snprintf(r->qr, sizeof(r->qr), "R9ABC%06u", (unsigned)counter);
    snprintf(r->model, sizeof(r->model), "Model 1");
    r->verdict = counter % 3 ? INSPECT_V_OK : INSPECT_V_NG;
    r->n = (uint8_t)points;
    r->counter = counter;
    r->tact_ms = 23600;
    for (int i = 0; i < points; i++) {
        r->pt[i] = (result_pt_t){.no = (uint8_t)(i + 1), .verdict = INSPECT_V_OK, .mode = INSPECT_MODE_CLICK,
                                 .click = true, .a_gf = 431.0f + (float)i, .b_gf = 248.0f, .pct = 42.5f,
                                 .peak_gf = 433.0f, .travel_mm = 0.212f};
    }
}

static result_log_err_t add(result_log_t *l, uint32_t counter)
{
    result_rec_t r;
    uint8_t p[RESULT_LOG_PAYLOAD_MAX];
    watch(&r, counter, 3);
    const uint32_t n = result_log_encode(&r, p, sizeof(p));
    return n ? result_log_append(l, p, n) : RESULT_LOG_BIG;
}

/* Counters of the records in order, oldest first; @return how many */
static uint32_t read_all(const result_log_t *l, uint32_t *out, uint32_t max, bool *in_order)
{
    result_log_pos_t pos = {0, RESULT_LOG_HDR};
    uint8_t p[RESULT_LOG_PAYLOAD_MAX];
    uint32_t n = 0, len;
    *in_order = true;
    while ((len = result_log_next(l, &pos, NULL, p, sizeof(p))) != 0) {
        result_rec_t r;
        if (!result_log_decode(p, len, &r)) {
            *in_order = false;
            continue;
        }
        if (n > 0 && r.counter <= out[n - 1]) {
            *in_order = false;
        }
        if (n < max) {
            out[n] = r.counter;
        }
        n++;
    }
    return n;
}

int main(void)
{
    static result_log_t l;
    static uint32_t got[20000];
    bool order;

    printf("Watch record\n");
    {
        result_rec_t a, b;
        uint8_t p[RESULT_LOG_PAYLOAD_MAX];
        watch(&a, 128, 3);
        const uint32_t n = result_log_encode(&a, p, sizeof(p));
        check(n > 0 && n < 200, "a watch of 3 points takes under 200 bytes");
        check(result_log_decode(p, n, &b), "it reads back");
        char la[RESULT_LINE_MAX], lb[RESULT_LINE_MAX];
        result_csv_line(&a, la, sizeof(la));
        result_csv_line(&b, lb, sizeof(lb));
        check(strcmp(la, lb) == 0 && b.counter == 128 && strcmp(b.model, "Model 1") == 0, "same CSV line as written");
        a.local = (struct tm){0};
        result_log_decode(p, result_log_encode(&a, p, sizeof(p)), &b);
        check(b.local.tm_year == 0, "no clock stays no clock");
        check(!result_log_decode(p, n - 1, &b), "a cut payload is refused");
    }

    printf("Empty flash\n");
    memset(g_flash, 0xFF, sizeof(g_flash));
    result_log_init(&l, &IO, N_SEC, g_seq, g_count);
    check(l.records == 0 && result_log_free_ahead(&l) == N_SEC, "nothing stored, every sector erased");
    result_log_pos_t pos;
    check(!result_log_first(&l, &pos), "no first record");

    printf("Append and read back\n");
    for (uint32_t i = 1; i <= 100; i++) {
        add(&l, i);
    }
    check(l.records == 100, "100 records");
    check(read_all(&l, got, 20000, &order) == 100 && order && got[0] == 1 && got[99] == 100, "100 in order");
    result_log_init(&l, &IO, N_SEC, g_seq, g_count);
    check(l.records == 100, "100 after a restart");
    add(&l, 101);
    check(read_all(&l, got, 20000, &order) == 101 && order && got[100] == 101, "goes on after a restart");

    printf("Copy from a place, new records\n");
    const result_log_pos_t mark = result_log_end(&l);
    check(result_log_count_from(&l, mark) == 0, "nothing after the end");
    for (uint32_t i = 102; i <= 110; i++) {
        add(&l, i);
    }
    check(result_log_count_from(&l, mark) == 9, "9 new after the mark");
    pos = mark;
    uint8_t p[RESULT_LOG_PAYLOAD_MAX];
    result_rec_t r;
    uint32_t len = result_log_next(&l, &pos, NULL, p, sizeof(p));
    check(len && result_log_decode(p, len, &r) && r.counter == 102, "the first new one is 102");
    const result_log_pos_t stop = result_log_end(&l);
    add(&l, 111);
    uint32_t k = 1;
    while (result_log_next(&l, &pos, &stop, p, sizeof(p))) {
        k++;
    }
    check(k == 9, "reading stops at the end taken before 111 came");

    printf("Full ring\n");
    uint32_t c = 112;
    while (add(&l, c) == RESULT_LOG_OK) {
        c++;
    }
    check(result_log_free_ahead(&l) == 0, "full: no erased sector ahead");
    const uint32_t full = l.records;
    check(result_log_erase_next(&l, 2) && result_log_erase_next(&l, 2) && !result_log_erase_next(&l, 2),
          "two sectors erased to have two ahead, then no more");
    check(l.records < full && read_all(&l, got, 20000, &order) == l.records && order && got[0] > 1,
          "the oldest ones are gone, the rest in order");
    while (add(&l, c) == RESULT_LOG_OK) {
        c++;
    }
    result_log_init(&l, &IO, N_SEC, g_seq, g_count);
    check(read_all(&l, got, 20000, &order) == l.records && order && got[l.records - 1] == c - 1,
          "after wrapping and a restart the newest is last");
    for (int round = 0; round < 40; round++) { /* many turns of the ring */
        while (result_log_erase_next(&l, 3)) {
        }
        while (add(&l, c) == RESULT_LOG_OK) {
            c++;
        }
    }
    result_log_init(&l, &IO, N_SEC, g_seq, g_count);
    check(read_all(&l, got, 20000, &order) == l.records && order && got[l.records - 1] == c - 1,
          "40 turns of the ring: in order, newest last");
    pos = (result_log_pos_t){1, RESULT_LOG_HDR}; /* a mark whose sector was erased long ago */
    len = result_log_next(&l, &pos, NULL, p, sizeof(p));
    check(len && result_log_decode(p, len, &r) && r.counter == got[0], "a lost mark goes on with the oldest");

    printf("Power cuts\n");
    memset(g_flash, 0xFF, sizeof(g_flash));
    result_log_init(&l, &IO, N_SEC, g_seq, g_count);
    for (uint32_t i = 1; i <= 10; i++) {
        add(&l, i);
    }
    g_cut_after = 0; /* the payload of 11 half written, no word */
    add(&l, 11);
    g_cut_after = -1;
    result_log_init(&l, &IO, N_SEC, g_seq, g_count);
    check(l.records == 10, "a record without its word is not there");
    add(&l, 12);
    check(read_all(&l, got, 20000, &order) == 11 && order && got[10] == 12, "the next goes into a new sector, 1..10 kept");
    g_cut_after = 1; /* payload written, word half written */
    add(&l, 13);
    g_cut_after = -1;
    result_log_init(&l, &IO, N_SEC, g_seq, g_count);
    add(&l, 14);
    check(read_all(&l, got, 20000, &order) == 12 && order && got[11] == 14, "a half word: skipped, 14 after 12");

    printf("Partition with other data\n");
    memset(g_flash, 0x5A, sizeof(g_flash));
    result_log_init(&l, &IO, N_SEC, g_seq, g_count);
    check(add(&l, 1) == RESULT_LOG_FULL, "nothing written on foreign data");
    g_erases = 0;
    while (result_log_erase_next(&l, 4)) {
    }
    check(g_erases == 4 && add(&l, 1) == RESULT_LOG_OK, "erased ahead as asked, then written");
    memset(g_flash + 9 * RESULT_LOG_SECTOR + 100, 0x00, 4); /* garbage in a sector with an erased header */
    for (c = 2; add(&l, c) == RESULT_LOG_OK; c++) {
    }
    check(g_seq[9] == RESULT_LOG_DIRTY || result_log_free_ahead(&l) == 0, "a sector not erased is not used");

    printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
