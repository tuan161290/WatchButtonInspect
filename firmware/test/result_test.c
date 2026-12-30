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
    st.res[0] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_NG, .mode = INSPECT_MODE_CLICK,
                                   .click = true, .click_a_gf = 180.0f, .click_b_gf = 108.0f, .click_pct = 40.0f,
                                   .peak_gf = 181.5f, .travel_mm = 0.31f};
    st.res[1] = (inspect_result_t){.status = INSPECT_RES_NONE}; /* left out of the cycle */
    st.res[2] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_MEASURED, .mode = INSPECT_MODE_LINEAR,
                                   .peak_gf = 605.04f, .travel_mm = 1.0f};
    rec.local = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 4, .tm_hour = 14, .tm_min = 5, .tm_sec = 32};
    strcpy(rec.qr, "R9ABC123");
    rec.counter = 128;
    result_rec_points(&rec, &r, &st);
    check(rec.n == 2 && rec.pt[0].no == 1 && rec.pt[1].no == 3 && rec.tact_ms == 48312 && rec.pt[0].click &&
              rec.pt[0].peak_gf == 181.5f && rec.pt[1].mode == INSPECT_MODE_LINEAR && !rec.pt[1].no_contact,
          "record for the history: tested points, tact, the click and peak");
    check(result_csv_header(&rec, t, sizeof(t)) && same(t, "Date,Time,QR,Model,Result,P1,P3,Counter,P1 Click Rate %,P3 Click Rate %\r\n"),
          "header: a column per tested point, and one for its click rate");
    check(result_csv_line(&rec, t, sizeof(t)) &&
          same(t, "2026-12-04,14:05:32,R9ABC123,Watch 7,NG,180.0-108.0-40.0-NG,605.0-1.000-MEAS,128,40.0,x\r\n"),
          "line: Click A-B-%-result, Linear peak-travel-MEAS, counter, click rates");
    check(result_csv_name(&rec, t, sizeof(t)) && same(t, "2026-12-04_Watch_7.csv"), "file name: date and model");
    rec.pt[0].click = false;
    rec.pt[0].a_gf = 305.0f;
    rec.pt[1].peak_gf = -0.3f;
    strcpy(rec.qr, "A,B\"C");
    rec.local = (struct tm){0};
    check(result_csv_line(&rec, t, sizeof(t)) &&
          same(t, ",,\"A,B\"\"C\",Watch 7,NG,305.0-x-x-NG,0.0-1.000-MEAS,128,x,x\r\n"),
          "no clock, a QR with comma and quote, no click: x, no negative force");
    check(result_csv_name(&rec, t, sizeof(t)) && same(t, "NODATE_Watch_7.csv"), "file name without a clock");
    st.res[0] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_NG, .mode = INSPECT_MODE_CLICK,
                                   .no_contact = true};
    st.res[2] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_NG, .mode = INSPECT_MODE_LINEAR,
                                   .no_contact = true};
    st.verdict = INSPECT_V_NG;
    result_rec_points(&rec, &r, &st);
    rec.local = (struct tm){0};
    check(result_csv_line(&rec, t, sizeof(t)) &&
          same(t, ",,\"A,B\"\"C\",Watch 7,NG,x-x-x-NG,x-x-NG,128,x,x\r\n"),
          "not touched: x for every value, NG");
    st.res[0] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_MEASURED, .mode = INSPECT_MODE_LINEAR,
                                   .peak_gf = 598.2f, .travel_mm = 1.0f};
    st.res[2] = st.res[0];
    st.verdict = INSPECT_V_MEASURED;
    result_rec_points(&rec, &r, &st);
    check(result_csv_line(&rec, t, sizeof(t)) &&
          same(t, ",,\"A,B\"\"C\",Watch 7,MEAS,598.2-1.000-MEAS,598.2-1.000-MEAS,128,x,x\r\n"),
          "only Linear points: the watch is MEAS");
    check(result_csv_line(&rec, t, 40) == 0 && result_csv_header(&rec, t, 10) == 0, "a buffer that is too small is refused");

    while (inspect_recipe_add(&r, -1, NULL, pos) >= 0) {
    }
    for (int i = 0; i < INSPECT_MAX_POINTS; i++) {
        st.res[i] = (inspect_result_t){.status = INSPECT_RES_DONE, .verdict = INSPECT_V_NG, .mode = INSPECT_MODE_CLICK,
                                       .click = true, .click_a_gf = 99999.0f, .click_b_gf = 99999.0f,
                                       .click_pct = 100.0f};
    }
    memset(rec.qr, '"', RESULT_QR_LEN - 1);
    rec.qr[RESULT_QR_LEN - 1] = '\0';
    rec.counter = 4000000000u;
    result_rec_points(&rec, &r, &st);
    check(result_csv_line(&rec, t, sizeof(t)) > 0 && result_csv_header(&rec, t, RESULT_HDR_MAX) > 0,
          "the longest line (16 points of large values) and header fit");

    printf("What stands in a file\n");
    char hdr[RESULT_HDR_MAX], want[RESULT_HDR_MAX];
    bool cut = false;
    FILE *f = tmpfile();
    check(f != NULL, "a temporary file");
    if (f != NULL) {
        result_csv_header(&rec, want, sizeof(want));
        fputs("Date,Time,QR,Model,Result,P1,Counter\r\n2026-12-29,16:17:08,,Phone,OK,1.0-0.5-50.0-OK,1\r\n", f);
        fputs(want, f);
        result_csv_line(&rec, t, sizeof(t));
        fputs(t, f);
        rewind(f);
        result_csv_look(f, hdr, &cut);
        check(same(hdr, want) && !cut, "the last header counts, not the older one at the top: it is not written again");
        fseek(f, 0, SEEK_END);
        fputs("2026-12-29,16:1", f);
        rewind(f);
        result_csv_look(f, hdr, &cut);
        check(same(hdr, want) && cut, "a line without its end is seen");
        fclose(f);
    }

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
