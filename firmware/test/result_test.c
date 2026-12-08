/*
 * PC test of the result file's text and of the scanner input (components/result/result_csv.c).
 */

#include <stdio.h>
#include <string.h>
#include "result_csv.h"

static int g_checks, g_fail;

static void check(bool ok, const char *what)
{
    g_checks++;
    g_fail += !ok;
    printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
}

static bool same(const char *got, const char *want)
{
    if (strcmp(got, want) != 0) {
        printf("    got  %s\n    want %s\n", got, want);
        return false;
    }
    return true;
}

static int scan(const char *in, char *last)
{
    static char buf[RESULT_QR_LEN];
    static size_t n;
    int codes = 0;
    for (; *in; in++) {
        if (result_scan_byte(buf, &n, (uint8_t)*in)) {
            codes++;
            strcpy(last, buf);
        }
    }
    return codes;
}

int main(void)
{
    static inspect_recipe_t r;
    static inspect_status_t st;
    static result_rec_t rec;
    char t[RESULT_LINE_MAX], last[RESULT_QR_LEN];

    printf("Result file\n");
    inspect_recipe_init(&r, "Watch 7");
    const int32_t pos[INSPECT_AX_COUNT] = {0};
    for (int i = 0; i < 3; i++) {
        inspect_recipe_add(&r, -1, NULL, pos);
    }
    st.verdict = INSPECT_V_NG;
    st.run_ms = 48312;
    st.res[0] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_NG, .n_zones = 3, .zone_have = 7,
                                   .zone_bad = 4, .peak_gf = 151.5f, .zone_gf = {0.4f, 144.0f, 129.5f}};
    st.res[1] = (inspect_result_t){.status = INSPECT_RES_NONE}; /* left out of the cycle */
    st.res[2] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_OK, .n_zones = 3, .zone_have = 7, .zone_gf = {-0.3f, 151.2f, 1300.04f}};
    rec.local = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 4, .tm_hour = 14, .tm_min = 5, .tm_sec = 32};
    strcpy(rec.qr, "R9ABC123");
    rec.counter = 128;
    result_rec_points(&rec, &r, &st);
    check(rec.n == 2 && rec.pt[0].no == 1 && rec.pt[1].no == 3 && rec.tact_ms == 48312 && rec.pt[0].bad == 4 &&
              rec.pt[0].peak_gf == 151.5f && rec.pt[1].bad == 0 && !rec.pt[1].no_contact,
          "record for the history: tested points, tact, bad zones and peak");
    check(result_csv_header(&rec, t, sizeof(t)) && same(t, "Date,Time,QR,Model,Result,P1,P3,Counter\r\n"), "header: a column per tested point");
    check(result_csv_line(&rec, t, sizeof(t)) &&
          same(t, "2026-12-04,14:05:32,R9ABC123,Watch 7,NG,0.4-144.0-129.5-NG,0.0-151.2-1300.0-OK,128\r\n"),
          "line: zone forces and result in one column, counter last, no negative force");
    check(result_csv_name(&rec, t, sizeof(t)) && same(t, "20261204_Watch_7.csv"), "file name: date and model");
    rec.pt[0].have = 1;
    rec.pt[1].verdict = INSPECT_V_MEASURED;
    strcpy(rec.qr, "A,B\"C");
    rec.local = (struct tm){0};
    check(result_csv_line(&rec, t, sizeof(t)) &&
          same(t, ",,\"A,B\"\"C\",Watch 7,NG,0.4-x-x-NG,0.0-151.2-1300.0-NOLIMIT,128\r\n"),
          "no clock, a QR with comma and quote, forces not measured, no limits");
    check(result_csv_name(&rec, t, sizeof(t)) && same(t, "NODATE_Watch_7.csv"), "file name without a clock");
    st.res[2] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_NG, .n_zones = 5, .zone_have = 0x17,
                                   .zone_gf = {12, 36.04f, 60, 0, 108}};
    result_rec_points(&rec, &r, &st);
    rec.local = (struct tm){0};
    check(result_csv_line(&rec, t, sizeof(t)) &&
          same(t, ",,\"A,B\"\"C\",Watch 7,NG,0.4-144.0-129.5-NG,12.0-36.0-60.0-x-108.0-NG,128\r\n"),
          "as many forces as the point has zones; a zone not measured is x");
    check(result_csv_line(&rec, t, 40) == 0 && result_csv_header(&rec, t, 10) == 0, "a buffer that is too small is refused");

    while (inspect_recipe_add(&r, -1, NULL, pos) >= 0) {
    }
    for (int i = 0; i < INSPECT_MAX_POINTS; i++) {
        st.res[i] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_MEASURED, .n_zones = INSPECT_ZONES_MAX,
                                       .zone_have = (1u << INSPECT_ZONES_MAX) - 1};
        for (int z = 0; z < INSPECT_ZONES_MAX; z++) {
            st.res[i].zone_gf[z] = 5000.0f;
        }
    }
    memset(rec.qr, '"', RESULT_QR_LEN - 1);
    rec.qr[RESULT_QR_LEN - 1] = '\0';
    rec.counter = 4000000000u;
    result_rec_points(&rec, &r, &st);
    check(result_csv_line(&rec, t, sizeof(t)) > 0 && result_csv_header(&rec, t, 128) > 0, "the longest line (16 points x 10 zones of 5000 gf) and header fit");

    printf("Scanner\n");
    check(scan("R9ABC123\n", last) == 1 && same(last, "R9ABC123"), "a code ends with LF");
    check(scan("R9ABC124\r\n", last) == 1 && same(last, "R9ABC124"), "CR LF: the CR is dropped");
    check(scan("\r\n\n  \n", last) == 0, "empty lines are no code");
    check(scan("R9A", last) == 0 && scan("BC\nX1\n", last) == 2 && same(last, "X1"), "in pieces, two at once: the last counts");
    check(scan("  A B \x1D\n", last) == 1 && same(last, "A B"), "spaces at the ends and control characters dropped");
    char big[300];
    memset(big, 'A', 127);
    strcpy(big + 127, "\n");
    check(scan(big, last) == 1 && strlen(last) == 127, "127 characters fit");
    memset(big, 'B', 290);
    strcpy(big + 290, "\n");
    check(scan(big, last) == 0 && scan("OK1\n", last) == 1 && same(last, "OK1"), "a longer line is dropped, the next code is fine");

    printf("\nresult_test: %d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
