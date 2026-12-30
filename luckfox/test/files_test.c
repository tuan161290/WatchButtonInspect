/*
 * Test of components/result/result_files.c (the files on the memory card, their copy to the USB disk). Linux
 * only; with the cross compiler of the Lume build and qemu:
 *
 *     arm-linux-gnueabihf-gcc -static -std=gnu17 -Wall -Wextra -I firmware/components/result/include
 *         -I firmware/components/inspect/include luckfox/test/files_test.c
 *         firmware/components/result/result_files.c firmware/components/result/result_csv.c
 *         firmware/components/inspect/inspect_recipe.c -lm -o files_test
 *     qemu-arm ./files_test <empty folder>       exit code 0 when every check passes
 */

#define _GNU_SOURCE
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <unistd.h>
#include "result_files.h"

static int s_bad, s_n;
static char s_card[128], s_usb[128];
static result_file_t s_f;

#define CHECK(c)                                                                                                       \
    do {                                                                                                               \
        s_n++;                                                                                                         \
        if (!(c)) {                                                                                                    \
            s_bad++;                                                                                                   \
            printf("FAILED line %d: %s\n", __LINE__, #c);                                                              \
        }                                                                                                              \
    } while (0)

static result_rec_t rec(uint32_t i, int points, int day)
{
    result_rec_t r = {.verdict = INSPECT_V_OK, .counter = i, .n = (uint8_t)points};
    r.local = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = day, .tm_hour = 8 + (int)(i / 3600 % 12),
                          .tm_min = (int)(i / 60 % 60), .tm_sec = (int)(i % 60)};
    snprintf(r.qr, sizeof(r.qr), "QR%06u", (unsigned)i);
    snprintf(r.model, sizeof(r.model), "Phone Frame");
    for (int p = 0; p < points; p++) {
        r.pt[p] = (result_pt_t){.no = (uint8_t)(p + 1), .verdict = INSPECT_V_OK, .mode = INSPECT_MODE_CLICK, .click = true,
                                .a_gf = 180.0f + (float)(i % 17), .b_gf = 90.0f, .pct = 50.0f};
    }
    return r;
}

static char *slurp(const char *dir, const char *name, size_t *len)
{
    char p[256];
    snprintf(p, sizeof(p), "%s/%s", dir, name);
    FILE *f = fopen(p, "rb");
    *len = 0;
    if (f == NULL) {
        return calloc(1, 1);
    }
    fseek(f, 0, SEEK_END);
    const long n = ftell(f);
    rewind(f);
    char *b = calloc(1, (size_t)n + 1);
    *len = fread(b, 1, (size_t)n, f);
    fclose(f);
    return b;
}

static int count(const char *dir, const char *name, const char *what)
{
    size_t n;
    char *b = slurp(dir, name, &n);
    int k = 0;
    for (const char *p = b; (p = strstr(p, what)) != NULL; p++) {
        k++;
    }
    free(b);
    return k;
}

static bool equal(const char *na, const char *nb)
{
    size_t a, b;
    char *x = slurp(s_card, na, &a), *y = slurp(s_usb, nb, &b);
    const bool same = a == b && a > 0 && memcmp(x, y, a) == 0;
    free(x);
    free(y);
    return same;
}

static bool there(const char *dir, const char *name)
{
    char p[256];
    snprintf(p, sizeof(p), "%s/%s", dir, name);
    return access(p, F_OK) == 0;
}

static void cut(const char *dir, const char *name, long by)
{
    char p[256];
    struct stat st;
    snprintf(p, sizeof(p), "%s/%s", dir, name);
    CHECK(stat(p, &st) == 0 && truncate(p, st.st_size - by) == 0);
}

static bool add(uint32_t from, uint32_t n, int points, int day, bool once)
{
    for (uint32_t i = from; i < from + n; i++) {
        const result_rec_t r = rec(i, points, day);
        if (!result_file_add(&s_f, s_card, &r, once)) {
            return false;
        }
    }
    return result_file_close(&s_f);
}

#define D1 "2026-12-01_Phone_Frame.csv"
#define D2 "2026-12-02_Phone_Frame.csv"

static void writing(void)
{
    CHECK(add(1, 3, 12, 1, false));
    CHECK(count(s_card, D1, "Date,Time") == 1 && count(s_card, D1, "\n") == 4);
    result_file_drop(&s_f); /* as after a restart */
    CHECK(add(4, 2, 12, 1, true));
    CHECK(count(s_card, D1, "Date,Time") == 1 && count(s_card, D1, "\n") == 6);

    /* the lines of a batch that was not made sure of come again: only the missing ones are added */
    CHECK(add(100, 600, 12, 1, false));
    size_t a, b;
    free(slurp(s_card, D1, &a));
    CHECK(a > RESULT_FILE_TAIL);
    result_file_drop(&s_f);
    CHECK(add(655, 45, 12, 1, true));
    free(slurp(s_card, D1, &b));
    CHECK(a == b);
    result_file_drop(&s_f);
    CHECK(add(680, 40, 12, 1, true));
    CHECK(count(s_card, D1, "QR000699") == 1 && count(s_card, D1, "QR000700") == 1 && count(s_card, D1, "QR000719") == 1);

    /* power cut in the middle of a line: it is ended, the watch written again */
    cut(s_card, D1, 110); /* into the points: the counter and the click rates behind it are gone */
    result_file_drop(&s_f);
    CHECK(add(719, 2, 12, 1, true));
    CHECK(count(s_card, D1, "QR000719") == 2 && count(s_card, D1, ",719,") == 1 && count(s_card, D1, ",720,") == 1);
    CHECK(count(s_card, D1, "Date,Time") == 1);

    /* other points: a header of their own, and the first one again when they come back, also after a restart */
    CHECK(add(800, 1, 5, 1, false) && add(801, 1, 5, 1, false));
    CHECK(count(s_card, D1, "Date,Time") == 2);
    result_file_drop(&s_f);
    CHECK(add(802, 1, 5, 1, true));
    CHECK(count(s_card, D1, "Date,Time") == 2);
    result_file_drop(&s_f);
    CHECK(add(803, 1, 12, 1, true));
    CHECK(count(s_card, D1, "Date,Time") == 3);

    /* two days in one batch, and a watch without a date */
    result_rec_t r = rec(900, 12, 1);
    CHECK(result_file_add(&s_f, s_card, &r, false));
    r = rec(901, 12, 2);
    CHECK(result_file_add(&s_f, s_card, &r, false));
    r.local = (struct tm){0};
    CHECK(result_file_add(&s_f, s_card, &r, false) && result_file_close(&s_f));
    CHECK(count(s_card, D1, ",900,") == 1 && count(s_card, D2, ",901,") == 1 &&
          count(s_card, "NODATE_Phone_Frame.csv", ",901,") == 1);

    /* the folder is not there: refused, and good again afterwards */
    result_file_drop(&s_f);
    char gone[160];
    snprintf(gone, sizeof(gone), "%s_gone", s_card);
    CHECK(rename(s_card, gone) == 0);
    CHECK(!add(902, 1, 12, 2, false) && s_f.err == ENOENT && s_f.f == NULL && s_f.path[0] == '\0');
    CHECK(rename(gone, s_card) == 0 && add(902, 1, 12, 2, false) && count(s_card, D2, ",902,") == 1);
}

static int s_steps;
static void step(const result_dir_copy_t *c)
{
    s_steps += c->done <= c->total;
}

static void copying(void)
{
    result_dir_copy_t c;
    FILE *f;
    char p[256];
    snprintf(p, sizeof(p), "%s/note.txt", s_card);
    CHECK((f = fopen(p, "w")) != NULL && fputs("x", f) >= 0 && fclose(f) == 0);

    CHECK(result_dir_copy(s_card, s_usb, step, &c) && c.total == 3 && c.done == 3 && c.written == 3 && s_steps > 3);
    CHECK(equal(D1, D1) && equal(D2, D2) && !there(s_usb, "note.txt"));
    CHECK(result_dir_copy(s_card, s_usb, NULL, &c) && c.done == 3 && c.written == 0);

    /* more watches: added to what is there */
    CHECK(add(1000, 80, 12, 2, false));
    CHECK(result_dir_copy(s_card, s_usb, NULL, &c) && c.written == 1 && equal(D2, D2));

    /* the disk was pulled out while copying: goes on */
    cut(s_usb, D1, 100001);
    cut(s_usb, D2, 3);
    CHECK(result_dir_copy(s_card, s_usb, NULL, &c) && c.written == 2 && equal(D1, D1) && equal(D2, D2));

    /* an empty file left by a cut */
    snprintf(p, sizeof(p), "%s/%s", s_usb, D2);
    CHECK(truncate(p, 0) == 0 && result_dir_copy(s_card, s_usb, NULL, &c) && c.written == 1 && equal(D2, D2));

    /* a second card of the same day: both stay, and grow apart */
    snprintf(p, sizeof(p), "%s/%s", s_card, D2);
    result_file_drop(&s_f);
    CHECK(unlink(p) == 0 && add(2000, 5, 12, 2, false));
    size_t before, after;
    free(slurp(s_usb, D2, &before));
    CHECK(result_dir_copy(s_card, s_usb, NULL, &c) && c.written == 1 && equal(D2, "2026-12-02_Phone_Frame_2.csv"));
    CHECK(add(2005, 5, 12, 2, false));
    CHECK(result_dir_copy(s_card, s_usb, NULL, &c) && c.written == 1 && equal(D2, "2026-12-02_Phone_Frame_2.csv"));
    CHECK(result_dir_copy(s_card, s_usb, NULL, &c) && c.written == 0 && !there(s_usb, "2026-12-02_Phone_Frame_3.csv"));
    free(slurp(s_usb, D2, &after));
    CHECK(before == after && before > 0);

    /* the disk has more than the card: left alone */
    cut(s_card, D2, 700);
    CHECK(result_dir_copy(s_card, s_usb, NULL, &c) && c.written == 0);

    /* nothing written yet, no folder on the disk's side */
    CHECK(result_dir_copy("/nowhere", s_usb, NULL, &c) && c.total == 0);
    CHECK(!result_dir_copy(s_card, "/nowhere/x", NULL, &c) && c.why != NULL && c.done == 0);

    /* full disk (as root): said so, and finished on a larger one */
    if (geteuid() == 0) {
        char small[160];
        snprintf(small, sizeof(small), "%s_small", s_usb);
        CHECK(mkdir(small, 0777) == 0 && mount("none", small, "tmpfs", 0, "size=128k") == 0);
        CHECK(!result_dir_copy(s_card, small, NULL, &c) && c.why != NULL && strstr(c.why, "full") != NULL);
        CHECK(mount("none", small, "tmpfs", MS_REMOUNT, "size=8m") == 0);
        CHECK(result_dir_copy(s_card, small, NULL, &c) && c.done == 3);
        size_t x, y;
        char *q = slurp(s_card, D1, &x), *w = slurp(small, D1, &y);
        CHECK(x == y && memcmp(q, w, x) == 0);
        free(q);
        free(w);
        CHECK(mount("none", small, "tmpfs", MS_REMOUNT | MS_RDONLY, NULL) == 0);
        CHECK(add(2100, 3, 12, 3, false));
        CHECK(!result_dir_copy(s_card, small, NULL, &c) && strstr(c.why, "protected") != NULL);
        CHECK(umount(small) == 0);
    }
}

int main(int argc, char **argv)
{
    if (argc != 2) {
        return 2;
    }
    snprintf(s_card, sizeof(s_card), "%s/card", argv[1]);
    snprintf(s_usb, sizeof(s_usb), "%s/usb", argv[1]);
    CHECK(mkdir(s_card, 0777) == 0);
    writing();
    copying();
    printf("files_test: %d checks, %d failed\n", s_n, s_bad);
    return s_bad != 0;
}
