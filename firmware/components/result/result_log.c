/*
 * History of the tested watches in the machine's flash: the ring of sectors (result_log.h).
 */

#include "result_log.h"
#include <string.h>

#define WORD_FREE   0xFFFFFFFFu
#define PAYLOAD_VER 1u

static uint32_t pad4(uint32_t n)
{
    return (n + 3u) & ~3u;
}

static uint16_t crc16(const uint8_t *p, uint32_t n)
{
    uint16_t c = 0xFFFF; /* CCITT */
    for (uint32_t i = 0; i < n; i++) {
        c ^= (uint16_t)(p[i] << 8);
        for (int b = 0; b < 8; b++) {
            c = (uint16_t)(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1);
        }
    }
    return c;
}

static bool rd(const result_log_t *l, uint32_t off, void *buf, uint32_t len)
{
    return l->io.read(l->io.ctx, off, buf, len);
}

static uint32_t base(uint32_t sec)
{
    return sec * RESULT_LOG_SECTOR;
}

/* [from, RESULT_LOG_SECTOR) of sector `sec` reads as erased */
static bool erased_from(const result_log_t *l, uint32_t sec, uint32_t from)
{
    uint32_t buf[64];
    for (uint32_t o = from; o < RESULT_LOG_SECTOR;) {
        const uint32_t n = RESULT_LOG_SECTOR - o < sizeof(buf) ? RESULT_LOG_SECTOR - o : (uint32_t)sizeof(buf);
        if (!rd(l, base(sec) + o, buf, n)) {
            return false;
        }
        const uint8_t *b = (const uint8_t *)buf;
        for (uint32_t i = 0; i < n; i++) {
            if (b[i] != 0xFF) {
                return false;
            }
        }
        o += n;
    }
    return true;
}

/* The record word at `off` of `sec`: its payload length, 0 if there is none (erased or not a
 * record: the sector ends there). *good: its crc matches. */
static uint32_t record_at(const result_log_t *l, uint32_t sec, uint32_t off, bool *good, uint8_t *buf, uint32_t cap)
{
    uint32_t w;
    *good = false;
    if (off + 4u > RESULT_LOG_SECTOR || !rd(l, base(sec) + off, &w, 4) || w == WORD_FREE) {
        return 0;
    }
    const uint32_t len = w & 0xFFFFu;
    if (len == 0 || len > RESULT_LOG_PAYLOAD_MAX || off + 4u + pad4(len) > RESULT_LOG_SECTOR) {
        return 0;
    }
    static uint8_t tmp[RESULT_LOG_PAYLOAD_MAX]; /* one owner task, see the header */
    uint8_t *p = buf && cap >= len ? buf : tmp;
    if (rd(l, base(sec) + off + 4u, p, len)) {
        *good = crc16(p, len) == (uint16_t)(w >> 16);
    }
    return len;
}

/* Sector of `seq`, n_sec if there is none (0: none) */
static uint32_t sector_of(const result_log_t *l, uint32_t seq)
{
    for (uint32_t i = 0; seq != 0 && seq != RESULT_LOG_DIRTY && i < l->n_sec; i++) {
        if (l->seq[i] == seq) {
            return i;
        }
    }
    return l->n_sec;
}

/* The data sector with the smallest seq above `seq`, n_sec if none */
static uint32_t sector_after(const result_log_t *l, uint32_t seq)
{
    uint32_t best = l->n_sec;
    for (uint32_t i = 0; i < l->n_sec; i++) {
        const uint32_t s = l->seq[i];
        if (s != 0 && s != RESULT_LOG_DIRTY && s > seq && (best == l->n_sec || s < l->seq[best])) {
            best = i;
        }
    }
    return best;
}

void result_log_init(result_log_t *l, const result_log_io_t *io, uint32_t n_sec, uint32_t *seq, uint16_t *count)
{
    memset(l, 0, sizeof(*l));
    l->io = *io;
    l->n_sec = n_sec;
    l->seq = seq;
    l->count = count;
    l->cur = n_sec;
    l->next_seq = 1;
    for (uint32_t i = 0; i < n_sec; i++) {
        uint32_t h[2] = {WORD_FREE, WORD_FREE};
        count[i] = 0;
        if (!rd(l, base(i), h, sizeof(h))) {
            seq[i] = RESULT_LOG_DIRTY;
        } else if (h[0] == WORD_FREE && h[1] == WORD_FREE) {
            seq[i] = 0; /* looked at when it is opened */
        } else if (h[0] == RESULT_LOG_MAGIC && h[1] != 0 && h[1] != RESULT_LOG_DIRTY) {
            seq[i] = h[1];
            if (l->cur == n_sec || h[1] > seq[l->cur]) {
                l->cur = i;
            }
        } else {
            seq[i] = RESULT_LOG_DIRTY;
        }
    }
    for (uint32_t i = 0; i < n_sec; i++) {
        if (seq[i] == 0 || seq[i] == RESULT_LOG_DIRTY) {
            continue;
        }
        uint32_t off = RESULT_LOG_HDR;
        for (;;) {
            bool good;
            const uint32_t len = record_at(l, i, off, &good, NULL, 0);
            if (len == 0) {
                break;
            }
            count[i] += good;
            off += 4u + pad4(len);
        }
        l->records += count[i];
        if (i == l->cur) {
            /* go on after the last record, unless something was left there by a power cut */
            l->wr = erased_from(l, i, off) ? off : RESULT_LOG_SECTOR;
        }
    }
    if (l->cur != n_sec) {
        l->next_seq = seq[l->cur] + 1u;
    }
}

uint32_t result_log_free_ahead(const result_log_t *l)
{
    const uint32_t from = l->cur == l->n_sec ? 0 : l->cur + 1u;
    uint32_t n = 0;
    while (n < l->n_sec) {
        const uint32_t s = (from + n) % l->n_sec;
        if (s == l->cur || l->seq[s] != 0) {
            break;
        }
        n++;
    }
    return n;
}

/* Open the sector after the current one. @return false: it is not erased */
static result_log_err_t open_next(result_log_t *l)
{
    const uint32_t s = l->cur == l->n_sec ? 0 : (l->cur + 1u) % l->n_sec;
    if (s == l->cur || l->seq[s] != 0) {
        return RESULT_LOG_FULL;
    }
    if (!erased_from(l, s, 0)) {
        l->seq[s] = RESULT_LOG_DIRTY; /* left by something else: erased before use */
        return RESULT_LOG_FULL;
    }
    const uint32_t h[2] = {RESULT_LOG_MAGIC, l->next_seq};
    if (!l->io.write(l->io.ctx, base(s), h, sizeof(h))) {
        l->seq[s] = RESULT_LOG_DIRTY;
        return RESULT_LOG_IO;
    }
    l->seq[s] = l->next_seq++;
    l->count[s] = 0;
    l->cur = s;
    l->wr = RESULT_LOG_HDR;
    return RESULT_LOG_OK;
}

result_log_err_t result_log_append(result_log_t *l, const uint8_t *payload, uint32_t len)
{
    if (len == 0 || len > RESULT_LOG_PAYLOAD_MAX) {
        return RESULT_LOG_BIG;
    }
    const uint32_t need = 4u + pad4(len);
    if (l->cur == l->n_sec || l->wr + need > RESULT_LOG_SECTOR) {
        const result_log_err_t e = open_next(l);
        if (e != RESULT_LOG_OK) {
            return e;
        }
    }
    uint8_t buf[RESULT_LOG_PAYLOAD_MAX + 3u];
    memcpy(buf, payload, len);
    memset(buf + len, 0xFF, pad4(len) - len);
    const uint32_t at = base(l->cur) + l->wr;
    const uint32_t word = len | (uint32_t)crc16(payload, len) << 16;
    /* the payload first, its word last: a record without its word is no record */
    if (!l->io.write(l->io.ctx, at + 4u, buf, pad4(len)) || !l->io.write(l->io.ctx, at, &word, 4)) {
        l->wr = RESULT_LOG_SECTOR; /* the next record goes into a new sector */
        return RESULT_LOG_IO;
    }
    l->wr += need;
    l->count[l->cur]++;
    l->records++;
    return RESULT_LOG_OK;
}

bool result_log_erase_next(result_log_t *l, uint32_t target)
{
    const uint32_t ahead = result_log_free_ahead(l);
    if (ahead >= target || ahead >= l->n_sec) {
        return false;
    }
    const uint32_t from = l->cur == l->n_sec ? 0 : l->cur + 1u;
    const uint32_t s = (from + ahead) % l->n_sec;
    if (s == l->cur) {
        return false; /* every other sector is erased */
    }
    if (!l->io.erase(l->io.ctx, base(s))) {
        return false;
    }
    if (l->seq[s] != RESULT_LOG_DIRTY) {
        l->records -= l->count[s];
    }
    l->seq[s] = 0;
    l->count[s] = 0;
    return true;
}

bool result_log_first(const result_log_t *l, result_log_pos_t *pos)
{
    const uint32_t s = sector_after(l, 0);
    if (s == l->n_sec) {
        return false;
    }
    *pos = (result_log_pos_t){.seq = l->seq[s], .off = RESULT_LOG_HDR};
    return true;
}

result_log_pos_t result_log_end(const result_log_t *l)
{
    if (l->cur == l->n_sec) {
        return (result_log_pos_t){.seq = 0, .off = RESULT_LOG_HDR};
    }
    return (result_log_pos_t){.seq = l->seq[l->cur], .off = l->wr};
}

bool result_log_pos_before(result_log_pos_t a, result_log_pos_t b)
{
    return a.seq < b.seq || (a.seq == b.seq && a.off < b.off);
}

uint32_t result_log_next(const result_log_t *l, result_log_pos_t *pos, const result_log_pos_t *stop, uint8_t *buf,
                         uint32_t len)
{
    uint32_t s = sector_of(l, pos->seq);
    if (s == l->n_sec) { /* erased since, or none yet: the oldest after it */
        s = sector_after(l, pos->seq);
        if (s == l->n_sec) {
            return 0;
        }
        *pos = (result_log_pos_t){.seq = l->seq[s], .off = RESULT_LOG_HDR};
    }
    for (;;) {
        if (stop && !result_log_pos_before(*pos, *stop)) {
            return 0;
        }
        bool good;
        const uint32_t n = record_at(l, s, pos->off, &good, buf, len);
        if (n == 0) {
            if (s == l->cur) {
                return 0; /* the newest: more comes here */
            }
            s = sector_after(l, pos->seq);
            if (s == l->n_sec) {
                return 0;
            }
            *pos = (result_log_pos_t){.seq = l->seq[s], .off = RESULT_LOG_HDR};
            continue;
        }
        pos->off += 4u + pad4(n);
        if (good && n <= len) {
            return n;
        }
    }
}

uint32_t result_log_count_from(const result_log_t *l, result_log_pos_t pos)
{
    uint32_t s = sector_of(l, pos.seq), n = 0;
    if (s == l->n_sec) {
        s = sector_after(l, pos.seq);
        pos.off = RESULT_LOG_HDR;
    }
    if (s == l->n_sec) {
        return 0;
    }
    /* the rest of the first sector record by record, then whole sectors by their counts */
    for (uint32_t off = pos.off;;) {
        bool good;
        const uint32_t len = record_at(l, s, off, &good, NULL, 0);
        if (len == 0) {
            break;
        }
        n += good;
        off += 4u + pad4(len);
    }
    for (uint32_t i = 0; i < l->n_sec; i++) {
        if (l->seq[i] != 0 && l->seq[i] != RESULT_LOG_DIRTY && l->seq[i] > l->seq[s]) {
            n += l->count[i];
        }
    }
    return n;
}

/* ---- A watch as a payload: little endian, floats as stored ---- */

typedef struct {
    uint8_t *p;
    uint32_t n, cap;
    bool ok;
} wbuf_t;

static void put(wbuf_t *b, const void *v, uint32_t n)
{
    if (!b->ok || b->n + n > b->cap) {
        b->ok = false;
        return;
    }
    memcpy(b->p + b->n, v, n);
    b->n += n;
}

static void put8(wbuf_t *b, uint32_t v)
{
    const uint8_t x = (uint8_t)v;
    put(b, &x, 1);
}

static void put32(wbuf_t *b, uint32_t v)
{
    const uint8_t x[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    put(b, x, 4);
}

static void putf(wbuf_t *b, float f)
{
    uint32_t v;
    memcpy(&v, &f, 4);
    put32(b, v);
}

static void puts8(wbuf_t *b, const char *s, uint32_t max)
{
    uint32_t n = (uint32_t)strnlen(s, max);
    n = n > 255u ? 255u : n;
    put8(b, n);
    put(b, s, n);
}

uint32_t result_log_encode(const result_rec_t *r, uint8_t *out, uint32_t len)
{
    wbuf_t b = {.p = out, .cap = len, .ok = true};
    put8(&b, PAYLOAD_VER);
    const bool clock = r->local.tm_year != 0;
    put8(&b, clock ? (uint32_t)(r->local.tm_year - 100) : 0u); /* years from 2000 */
    put8(&b, clock ? (uint32_t)(r->local.tm_mon + 1) : 0u);
    put8(&b, (uint32_t)r->local.tm_mday);
    put8(&b, (uint32_t)r->local.tm_hour);
    put8(&b, (uint32_t)r->local.tm_min);
    put8(&b, (uint32_t)r->local.tm_sec);
    put8(&b, r->verdict);
    const uint32_t n = r->n > INSPECT_MAX_POINTS ? INSPECT_MAX_POINTS : r->n;
    put8(&b, n);
    put32(&b, r->counter);
    put32(&b, r->tact_ms);
    puts8(&b, r->qr, sizeof(r->qr) - 1u);
    puts8(&b, r->model, sizeof(r->model) - 1u);
    for (uint32_t i = 0; i < n; i++) {
        const result_pt_t *p = &r->pt[i];
        put8(&b, p->no);
        put8(&b, p->verdict);
        put8(&b, p->mode);
        put8(&b, (p->no_contact ? 1u : 0u) | (p->click ? 2u : 0u) | (p->limit_hit ? 4u : 0u));
        putf(&b, p->a_gf);
        putf(&b, p->b_gf);
        putf(&b, p->pct);
        putf(&b, p->peak_gf);
        putf(&b, p->travel_mm);
    }
    return b.ok ? b.n : 0u;
}

typedef struct {
    const uint8_t *p;
    uint32_t n, at;
    bool ok;
} rbuf_t;

static void get(rbuf_t *b, void *v, uint32_t n)
{
    if (!b->ok || b->at + n > b->n) {
        b->ok = false;
        memset(v, 0, n);
        return;
    }
    memcpy(v, b->p + b->at, n);
    b->at += n;
}

static uint32_t get8(rbuf_t *b)
{
    uint8_t x;
    get(b, &x, 1);
    return x;
}

static uint32_t get32(rbuf_t *b)
{
    uint8_t x[4];
    get(b, x, 4);
    return x[0] | (uint32_t)x[1] << 8 | (uint32_t)x[2] << 16 | (uint32_t)x[3] << 24;
}

static float getf(rbuf_t *b)
{
    const uint32_t v = get32(b);
    float f;
    memcpy(&f, &v, 4);
    return f;
}

static void gets8(rbuf_t *b, char *s, uint32_t size)
{
    const uint32_t n = get8(b);
    if (!b->ok || n >= size || b->at + n > b->n) {
        b->ok = false;
        s[0] = '\0';
        return;
    }
    memcpy(s, b->p + b->at, n);
    s[n] = '\0';
    b->at += n;
}

bool result_log_decode(const uint8_t *in, uint32_t len, result_rec_t *r)
{
    rbuf_t b = {.p = in, .n = len, .ok = true};
    memset(r, 0, sizeof(*r));
    if (get8(&b) != PAYLOAD_VER) {
        return false;
    }
    const uint32_t year = get8(&b), mon = get8(&b);
    r->local.tm_mday = (int)get8(&b);
    r->local.tm_hour = (int)get8(&b);
    r->local.tm_min = (int)get8(&b);
    r->local.tm_sec = (int)get8(&b);
    if (mon != 0) {
        r->local.tm_year = (int)year + 100;
        r->local.tm_mon = (int)mon - 1;
    } else {
        memset(&r->local, 0, sizeof(r->local)); /* no clock */
    }
    r->verdict = (uint8_t)get8(&b);
    const uint32_t n = get8(&b);
    if (n > INSPECT_MAX_POINTS) {
        return false;
    }
    r->n = (uint8_t)n;
    r->counter = get32(&b);
    r->tact_ms = get32(&b);
    gets8(&b, r->qr, sizeof(r->qr));
    gets8(&b, r->model, sizeof(r->model));
    for (uint32_t i = 0; i < n; i++) {
        result_pt_t *p = &r->pt[i];
        p->no = (uint8_t)get8(&b);
        p->verdict = (uint8_t)get8(&b);
        p->mode = (uint8_t)get8(&b);
        const uint32_t f = get8(&b);
        p->no_contact = (f & 1u) != 0;
        p->click = (f & 2u) != 0;
        p->limit_hit = (f & 4u) != 0;
        p->a_gf = getf(&b);
        p->b_gf = getf(&b);
        p->pct = getf(&b);
        p->peak_gf = getf(&b);
        p->travel_mm = getf(&b);
    }
    return b.ok && b.at == len;
}
