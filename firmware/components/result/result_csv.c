/*
 * Text of the result file and of the scanner (result_csv.h). Portable C.
 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "result_csv.h"

typedef struct {
    char *out;
    size_t len, n;
    bool full;
} buf_t;

static void put(buf_t *b, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const int k = b->full ? 0 : vsnprintf(b->out + b->n, b->len - b->n, fmt, ap);
    va_end(ap);
    if (k < 0 || (size_t)k >= b->len - b->n) {
        b->full = true;
    } else {
        b->n += (size_t)k;
    }
}

/* A text field: quoted if it holds a comma, a quote or a space at an end (RFC 4180). */
static void put_text(buf_t *b, const char *s)
{
    const size_t n = strlen(s);
    const bool quote = strpbrk(s, ",\"\r\n") != NULL || (n > 0 && (s[0] == ' ' || s[n - 1] == ' '));
    if (!quote) {
        put(b, "%s", s);
        return;
    }
    put(b, "\"");
    for (; *s; s++) {
        put(b, *s == '"' ? "\"\"" : "%c", *s);
    }
    put(b, "\"");
}

static const char *verdict_text(uint8_t v)
{
    return v == INSPECT_V_OK ? "OK" : v == INSPECT_V_NG ? "NG" : "NOLIMIT";
}

void result_rec_points(result_rec_t *r, const inspect_recipe_t *recipe, const inspect_status_t *st)
{
    memcpy(r->model, recipe->name, sizeof(r->model));
    r->model[sizeof(r->model) - 1] = '\0';
    r->verdict = st->verdict;
    r->tact_ms = st->run_ms;
    r->n = 0;
    for (int i = 0; i < recipe->n_points && i < INSPECT_MAX_POINTS; i++) {
        const inspect_result_t *res = &st->res[i];
        if (res->status != INSPECT_RES_DONE) {
            continue;
        }
        r->pt[r->n].no = (uint8_t)(i + 1);
        r->pt[r->n].verdict = res->verdict;
        r->pt[r->n].n_zones = res->n_zones > INSPECT_ZONES_MAX ? INSPECT_ZONES_MAX : res->n_zones;
        r->pt[r->n].no_contact = res->no_contact;
        r->pt[r->n].have = res->zone_have;
        r->pt[r->n].bad = res->zone_bad;
        r->pt[r->n].peak_gf = res->peak_gf;
        memcpy(r->pt[r->n].gf, res->zone_gf, sizeof(r->pt[r->n].gf));
        r->n++;
    }
}

size_t result_csv_header(const result_rec_t *r, char *out, size_t len)
{
    buf_t b = {.out = out, .len = len};
    put(&b, "Date,Time,QR,Model,Result");
    for (int i = 0; i < r->n; i++) {
        put(&b, ",P%u", r->pt[i].no);
    }
    put(&b, ",Counter\r\n");
    return b.full ? 0 : b.n;
}

size_t result_csv_line(const result_rec_t *r, char *out, size_t len)
{
    buf_t b = {.out = out, .len = len};
    if (r->local.tm_year > 0) {
        put(&b, "%04d-%02d-%02d,%02d:%02d:%02d,", r->local.tm_year + 1900, r->local.tm_mon + 1, r->local.tm_mday,
            r->local.tm_hour, r->local.tm_min, r->local.tm_sec);
    } else {
        put(&b, ",,");
    }
    put_text(&b, r->qr);
    put(&b, ",");
    put_text(&b, r->model);
    put(&b, ",%s", verdict_text(r->verdict));
    for (int i = 0; i < r->n; i++) {
        put(&b, ",");
        for (int k = 0; k < r->pt[i].n_zones; k++) {
            if (r->pt[i].have & (1u << k)) {
                const double gf = r->pt[i].gf[k];
                put(&b, "%.1f-", gf > 0.0 ? gf : 0.0);
            } else {
                put(&b, "x-");
            }
        }
        put(&b, "%s", verdict_text(r->pt[i].verdict));
    }
    put(&b, ",%lu\r\n", (unsigned long)r->counter);
    return b.full ? 0 : b.n;
}

size_t result_csv_name(const result_rec_t *r, char *out, size_t len)
{
    buf_t b = {.out = out, .len = len};
    if (r->local.tm_year > 0) {
        put(&b, "%04d%02d%02d_", r->local.tm_year + 1900, r->local.tm_mon + 1, r->local.tm_mday);
    } else {
        put(&b, "NODATE_");
    }
    for (const char *s = r->model; *s; s++) { /* only what every file system takes */
        const bool ok = (*s >= '0' && *s <= '9') || (*s >= 'A' && *s <= 'Z') || (*s >= 'a' && *s <= 'z') || *s == '-';
        put(&b, "%c", ok ? *s : '_');
    }
    put(&b, ".csv");
    return b.full ? 0 : b.n;
}

bool result_scan_byte(char *buf, size_t *n, uint8_t c)
{
    if (c != '\n') {
        /* *n == RESULT_QR_LEN marks a line that is too long: dropped up to its LF. */
        if (c < 0x20 || c == 0x7F || *n >= RESULT_QR_LEN || (*n == 0 && c == ' ')) {
            return false;
        }
        if (*n == RESULT_QR_LEN - 1) {
            *n = RESULT_QR_LEN;
            return false;
        }
        buf[(*n)++] = (char)c;
        return false;
    }
    size_t len = *n;
    *n = 0;
    if (len >= RESULT_QR_LEN) {
        return false;
    }
    while (len > 0 && buf[len - 1] == ' ') {
        len--;
    }
    buf[len] = '\0';
    return len > 0;
}
