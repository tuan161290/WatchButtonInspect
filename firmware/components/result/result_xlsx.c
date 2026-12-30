/*
 * The workbook of a result file (result_xlsx.h).
 */

#include <errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "result_csv.h"
#include "result_xlsx.h"

#define HDR_START  "Date,Time,"
#define RATE       " Click Rate %"
#define COLS       64
#define LINE_MAX_  (2 * RESULT_LINE_MAX)
#define WIDTH_MAX  60u  /* characters: a long QR code does not push the rest out of sight */
#define N_FIXED    5    /* Date, Time, QR, Model, Result: stay in view beside the points */
#define FIXED_MAX  110u /* unless they fill the screen */
#define DAY_1900   25569L /* 1970-01-01 as Excel counts days */

/* cellXfs in STYLES */
enum { ST_NONE, ST_HEAD, ST_TEXT, ST_DATE, ST_TIME, ST_RATE, ST_INT, ST_OK, ST_NG };

/* ---- Zip file, stored ---- */

typedef struct {
    const char *name;
    uint32_t crc, size, at;
} part_t;

typedef struct {
    FILE *f;
    part_t part[6];
    int n;
    uint32_t crc_tab[256];
} zip_t;

static void le(uint8_t *p, uint32_t v, int n)
{
    for (int i = 0; i < n; i++) {
        p[i] = (uint8_t)(v >> (8 * i));
    }
}

static void out_n(zip_t *z, const char *s, size_t n)
{
    part_t *p = &z->part[z->n - 1];
    for (size_t i = 0; i < n; i++) {
        p->crc = (p->crc >> 8) ^ z->crc_tab[(p->crc ^ (uint8_t)s[i]) & 0xFFu];
    }
    p->size += (uint32_t)n;
    (void)fwrite(s, 1, n, z->f); /* ferror() at the end */
}

static void out(zip_t *z, const char *s)
{
    out_n(z, s, strlen(s));
}

static void outf(zip_t *z, const char *fmt, ...)
{
    char t[256];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(t, sizeof(t), fmt, ap);
    va_end(ap);
    out_n(z, t, n < (int)sizeof(t) ? (size_t)n : sizeof(t) - 1);
}

/* The fields both headers of a part share, from "version needed" on */
static void part_fields(uint8_t *h, const part_t *p)
{
    memset(h, 0, 26);
    le(h, 20, 2);
    le(h + 8, 0x21, 2); /* 1980-01-01 */
    le(h + 10, p->crc, 4);
    le(h + 14, p->size, 4);
    le(h + 18, p->size, 4);
    le(h + 22, (uint32_t)strlen(p->name), 2);
}

static void part_open(zip_t *z, const char *name)
{
    part_t *p = &z->part[z->n++];
    const uint8_t none[30] = {0};
    *p = (part_t){.name = name, .crc = 0xFFFFFFFFu, .at = (uint32_t)ftell(z->f)};
    (void)fwrite(none, 1, sizeof(none), z->f);
    (void)fwrite(name, 1, strlen(name), z->f);
}

static bool part_close(zip_t *z)
{
    part_t *p = &z->part[z->n - 1];
    uint8_t h[30] = {'P', 'K', 3, 4};
    p->crc = ~p->crc;
    part_fields(h + 4, p);
    return fseek(z->f, (long)p->at, SEEK_SET) == 0 && fwrite(h, 1, sizeof(h), z->f) == sizeof(h) &&
           fseek(z->f, 0, SEEK_END) == 0;
}

static bool part_text(zip_t *z, const char *name, const char *text)
{
    part_open(z, name);
    out(z, text);
    return part_close(z);
}

static void zip_end(zip_t *z)
{
    const uint32_t at = (uint32_t)ftell(z->f);
    for (int i = 0; i < z->n; i++) {
        uint8_t h[46] = {'P', 'K', 1, 2, 20, 0};
        part_fields(h + 6, &z->part[i]);
        le(h + 42, z->part[i].at, 4);
        (void)fwrite(h, 1, sizeof(h), z->f);
        (void)fwrite(z->part[i].name, 1, strlen(z->part[i].name), z->f);
    }
    uint8_t e[22] = {'P', 'K', 5, 6};
    le(e + 8, (uint32_t)z->n, 2);
    le(e + 10, (uint32_t)z->n, 2);
    le(e + 12, (uint32_t)ftell(z->f) - at, 4);
    le(e + 16, at, 4);
    (void)fwrite(e, 1, sizeof(e), z->f);
}

/* ---- Lines of the CSV file ---- */

typedef struct {
    char text[LINE_MAX_];
    char *col[COLS];
    int n; /* without the empty ones at the end */
} row_t;

typedef struct {
    row_t head, row;
    char wide[LINE_MAX_]; /* the header with the most columns, as it stands in the file */
    char line[LINE_MAX_];
    int wide_n;
    unsigned width[COLS];
    int n_cols;
    bool one_head; /* every header is the start of the widest: it stands for all of them */
    zip_t zip;
} work_t;

static void split(row_t *r, const char *line)
{
    char *w = r->text;
    const char *s = line;
    r->n = 0;
    for (bool more = true; more && r->n < COLS;) {
        r->col[r->n++] = w;
        bool quoted = *s == '"';
        s += quoted;
        for (;; s++) {
            if (*s == '\0' || (!quoted && (*s == '\r' || *s == '\n'))) {
                more = false;
                break;
            }
            if (quoted && *s == '"') {
                if (s[1] != '"') {
                    quoted = false;
                    continue;
                }
                s++;
            } else if (!quoted && *s == ',') {
                s++;
                break;
            }
            *w++ = *s;
        }
        *w++ = '\0';
    }
    while (r->n > 0 && r->col[r->n - 1][0] == '\0') {
        r->n--;
    }
}

/* The next line; the rest of one that is too long is dropped. @return false at the end */
static bool next_line(FILE *in, char *line)
{
    if (fgets(line, LINE_MAX_, in) == NULL) {
        return false;
    }
    for (int c = strchr(line, '\n') ? '\n' : 0; c != '\n' && c != EOF;) {
        c = fgetc(in);
    }
    return true;
}

static bool is_head(const char *line)
{
    return strncmp(line, HDR_START, sizeof(HDR_START) - 1) == 0;
}

static bool is_rate(const char *name)
{
    const size_t n = strlen(name), k = sizeof(RATE) - 1;
    return n > k && strcmp(name + n - k, RATE) == 0;
}

/* The text of cell `c`; a click rate that is missing (a line from before these columns) out of "A-B-rate-OK" */
static const char *cell(const work_t *w, int c, char *buf, size_t len)
{
    const char *have = c < w->row.n ? w->row.col[c] : "";
    if (have[0] != '\0' || c >= w->head.n || !is_rate(w->head.col[c])) {
        return have;
    }
    const size_t k = strlen(w->head.col[c]) - (sizeof(RATE) - 1);
    for (int i = 0; i < w->head.n && i < w->row.n; i++) {
        if (strncmp(w->head.col[i], w->head.col[c], k) == 0 && w->head.col[i][k] == '\0') {
            const char *a = strchr(w->row.col[i], '-'), *b = a ? strchr(a + 1, '-') : NULL, *e = b ? strchr(b + 1, '-') : NULL;
            if (e != NULL && (size_t)(e - b) <= len) { /* Linear has only two values: no e */
                memcpy(buf, b + 1, (size_t)(e - b - 1));
                buf[e - b - 1] = '\0';
                return buf;
            }
        }
    }
    return have;
}

/* ---- Sheet ---- */

static void put_xml(zip_t *z, const char *text)
{
    for (const uint8_t *s = (const uint8_t *)text; *s; s++) {
        if (*s == '&' || *s == '<' || *s == '>') {
            out(z, *s == '&' ? "&amp;" : *s == '<' ? "&lt;" : "&gt;");
        } else if (*s < 0x80) {
            const char c = *s < 0x20 ? '?' : (char)*s;
            out_n(z, &c, 1);
        } else { /* one bad byte of the scanner and Excel would refuse the whole file */
            const int more = *s >= 0xC2 && *s < 0xE0 ? 1 : *s >= 0xE1 && *s < 0xED ? 2 : 0;
            int k = 0;
            while (k < more && (s[k + 1] & 0xC0) == 0x80) {
                k++;
            }
            out_n(z, more && k == more ? (const char *)s : "?", more && k == more ? (size_t)more + 1 : 1);
            s += more && k == more ? more : 0;
        }
    }
}

static const char *col_name(int c, char *t)
{
    char *p = t;
    if (c >= 26) {
        *p++ = (char)('A' + c / 26 - 1);
    }
    *p++ = (char)('A' + c % 26);
    *p = '\0';
    return t;
}

static bool ends(const char *s, const char *end)
{
    const size_t n = strlen(s), k = strlen(end);
    return n >= k && strcmp(s + n - k, end) == 0;
}

/* Days since 1900 as Excel counts them */
static long day_number(int y, int m, int d)
{
    y -= m <= 2;
    const long era = y / 400, yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    return era * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468 + DAY_1900;
}

static void put_cell(zip_t *z, uint32_t row, int c, const char *name, const char *v)
{
    char at[4], *end = NULL;
    int a, b, d, n = 0, style = ST_TEXT;
    col_name(c, at);
    if (strcmp(name, "Date") == 0 && sscanf(v, "%4d-%2d-%2d%n", &a, &b, &d, &n) == 3 && v[n] == '\0' && a >= 1970) {
        outf(z, "<c r=\"%s%lu\" s=\"%d\"><v>%ld</v></c>", at, (unsigned long)row, ST_DATE, day_number(a, b, d));
        return;
    }
    if (strcmp(name, "Time") == 0 && sscanf(v, "%2d:%2d:%2d%n", &a, &b, &d, &n) == 3 && v[n] == '\0') {
        outf(z, "<c r=\"%s%lu\" s=\"%d\"><v>%.15f</v></c>", at, (unsigned long)row, ST_TIME,
             (a * 3600 + b * 60 + d) / 86400.0);
        return;
    }
    const bool rate = is_rate(name);
    if ((rate || strcmp(name, "Counter") == 0) && ((v[0] >= '0' && v[0] <= '9'))) {
        const double x = strtod(v, &end);
        if (*end == '\0') {
            outf(z, rate ? "<c r=\"%s%lu\" s=\"%d\"><v>%.1f</v></c>" : "<c r=\"%s%lu\" s=\"%d\"><v>%.0f</v></c>", at,
                 (unsigned long)row, rate ? ST_RATE : ST_INT, x);
            return;
        }
    }
    if (strcmp(name, "Result") == 0) {
        style = strcmp(v, "OK") == 0 ? ST_OK : strcmp(v, "NG") == 0 ? ST_NG : ST_TEXT;
    } else if (name[0] == 'P' && ends(v, "-NG")) {
        style = ST_NG;
    }
    if (v[0] == '\0') {
        outf(z, "<c r=\"%s%lu\" s=\"%d\"/>", at, (unsigned long)row, style);
        return;
    }
    outf(z, "<c r=\"%s%lu\" s=\"%d\" t=\"inlineStr\"><is><t xml:space=\"preserve\">", at, (unsigned long)row, style);
    put_xml(z, v);
    out(z, "</t></is></c>");
}

static void put_head(work_t *w, uint32_t row)
{
    char at[4];
    outf(&w->zip, "<row r=\"%lu\" ht=\"24\" customHeight=\"1\">", (unsigned long)row);
    for (int c = 0; c < w->head.n; c++) {
        outf(&w->zip, "<c r=\"%s%lu\" s=\"%d\" t=\"inlineStr\"><is><t>", col_name(c, at), (unsigned long)row, ST_HEAD);
        put_xml(&w->zip, w->head.col[c]);
        out(&w->zip, "</t></is></c>");
    }
    out(&w->zip, "</row>");
}

static void widen(work_t *w, int c, size_t chars)
{
    if (chars > w->width[c]) {
        w->width[c] = chars > WIDTH_MAX ? WIDTH_MAX : (unsigned)chars;
    }
}

/* The headers and the widths */
static void measure(work_t *w, FILE *in)
{
    char buf[32];
    w->one_head = true;
    while (next_line(in, w->line)) { /* the widest header first: it may stand below others */
        if (is_head(w->line)) {
            split(&w->row, w->line);
            if (w->row.n > w->wide_n) {
                w->wide_n = w->row.n;
                memcpy(w->wide, w->line, sizeof(w->wide));
            }
        }
    }
    split(&w->head, w->wide);
    rewind(in);
    while (next_line(in, w->line)) {
        if (is_head(w->line)) {
            split(&w->row, w->line);
            for (int c = 0; c < w->row.n; c++) {
                w->one_head = w->one_head && strcmp(w->row.col[c], w->head.col[c]) == 0;
            }
        }
    }
    rewind(in);
    while (next_line(in, w->line)) {
        const bool head = is_head(w->line);
        split(head && !w->one_head ? &w->head : &w->row, w->line);
        if (head) {
            for (int c = 0; c < w->head.n; c++) {
                widen(w, c, strlen(w->head.col[c]) + 4); /* bold, and the arrow of the filter */
            }
            w->n_cols = w->head.n > w->n_cols ? w->head.n : w->n_cols;
            continue;
        }
        const int n = w->row.n > w->head.n ? w->row.n : w->head.n;
        for (int c = 0; w->row.n > 0 && c < n; c++) {
            widen(w, c, strlen(cell(w, c, buf, sizeof(buf))) + 2);
        }
        w->n_cols = w->row.n > w->n_cols ? w->row.n : w->n_cols;
    }
    rewind(in);
}

static void sheet(work_t *w, FILE *in)
{
    zip_t *z = &w->zip;
    char at[4], buf[32];
    unsigned fixed = 0;
    for (int c = 0; c < N_FIXED; c++) {
        fixed += w->width[c];
    }
    out(z, "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
           "<worksheet xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\">"
           "<sheetViews><sheetView workbookViewId=\"0\">");
    if (fixed <= FIXED_MAX) {
        outf(z, "<pane xSplit=\"%d\" ySplit=\"1\" topLeftCell=\"%s2\" activePane=\"bottomRight\" state=\"frozen\"/>",
             N_FIXED, col_name(N_FIXED, at));
    } else {
        out(z, "<pane ySplit=\"1\" topLeftCell=\"A2\" activePane=\"bottomLeft\" state=\"frozen\"/>");
    }
    out(z, "</sheetView></sheetViews><sheetFormatPr defaultRowHeight=\"18\" customHeight=\"1\"/><cols>");
    for (int c = 0; c < w->n_cols; c++) {
        outf(z, "<col min=\"%d\" max=\"%d\" width=\"%u\" customWidth=\"1\"/>", c + 1, c + 1, w->width[c]);
    }
    out(z, "</cols><sheetData>");
    uint32_t row = 0;
    if (w->one_head) {
        split(&w->head, w->wide);
        put_head(w, ++row);
    }
    while (next_line(in, w->line)) {
        if (is_head(w->line)) {
            if (!w->one_head) {
                split(&w->head, w->line);
                put_head(w, ++row);
            }
            continue;
        }
        split(&w->row, w->line);
        if (w->row.n == 0) {
            continue; /* empty lines, as Excel leaves them in a file it saved */
        }
        const int n = w->row.n > w->head.n ? w->row.n : w->head.n;
        outf(z, "<row r=\"%lu\">", (unsigned long)++row);
        for (int c = 0; c < n; c++) {
            put_cell(z, row, c, c < w->head.n ? w->head.col[c] : "", cell(w, c, buf, sizeof(buf)));
        }
        out(z, "</row>");
    }
    out(z, "</sheetData>");
    if (w->one_head) {
        outf(z, "<autoFilter ref=\"A1:%s%lu\"/>", col_name(w->head.n - 1, at), (unsigned long)row);
    }
    out(z, "</worksheet>");
}

static const char TYPES[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
    "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">"
    "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>"
    "<Default Extension=\"xml\" ContentType=\"application/xml\"/>"
    "<Override PartName=\"/xl/workbook.xml\" "
    "ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml\"/>"
    "<Override PartName=\"/xl/worksheets/sheet1.xml\" "
    "ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml\"/>"
    "<Override PartName=\"/xl/styles.xml\" "
    "ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml\"/></Types>";
static const char RELS[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
    "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\"><Relationship Id=\"rId1\" "
    "Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument\" "
    "Target=\"xl/workbook.xml\"/></Relationships>";
static const char BOOK[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
    "<workbook xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\" "
    "xmlns:r=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships\">"
    "<sheets><sheet name=\"Results\" sheetId=\"1\" r:id=\"rId1\"/></sheets></workbook>";
static const char BOOK_RELS[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
    "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\"><Relationship Id=\"rId1\" "
    "Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet\" "
    "Target=\"worksheets/sheet1.xml\"/><Relationship Id=\"rId2\" "
    "Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles\" "
    "Target=\"styles.xml\"/></Relationships>";

#define FONT(more, rgb) "<font>" more "<sz val=\"11\"/><color rgb=\"FF" rgb "\"/><name val=\"Calibri\"/></font>"
#define FILL(rgb)       "<fill><patternFill patternType=\"solid\"><fgColor rgb=\"FF" rgb "\"/></patternFill></fill>"
#define SIDE(s)         "<" s " style=\"thin\"><color rgb=\"FFD0D7DE\"/></" s ">"
#define XF(fmt, font, fill)                                                                                   \
    "<xf numFmtId=\"" fmt "\" fontId=\"" font "\" fillId=\"" fill "\" borderId=\"1\" xfId=\"0\" "             \
    "applyNumberFormat=\"1\" applyFont=\"1\" applyFill=\"1\" applyBorder=\"1\" applyAlignment=\"1\">"         \
    "<alignment horizontal=\"center\" vertical=\"center\"/></xf>"
static const char STYLES[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
    "<styleSheet xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\"><numFmts count=\"3\">"
    "<numFmt numFmtId=\"164\" formatCode=\"yyyy\\-mm\\-dd\"/><numFmt numFmtId=\"165\" formatCode=\"hh:mm:ss\"/>"
    "<numFmt numFmtId=\"166\" formatCode=\"0.0\"/></numFmts>"
    "<fonts count=\"4\">" FONT("", "1B1B1B") FONT("<b/>", "FFFFFF") FONT("<b/>", "0B6A2B") FONT("<b/>", "B3261E") "</fonts>"
    "<fills count=\"5\"><fill><patternFill patternType=\"none\"/></fill>"
    "<fill><patternFill patternType=\"gray125\"/></fill>" FILL("1F4E79") FILL("DDF3E0") FILL("FBDDDB") "</fills>"
    "<borders count=\"2\"><border><left/><right/><top/><bottom/><diagonal/></border>"
    "<border>" SIDE("left") SIDE("right") SIDE("top") SIDE("bottom") "<diagonal/></border></borders>"
    "<cellStyleXfs count=\"1\"><xf numFmtId=\"0\" fontId=\"0\" fillId=\"0\" borderId=\"0\"/></cellStyleXfs>"
    "<cellXfs count=\"9\"><xf numFmtId=\"0\" fontId=\"0\" fillId=\"0\" borderId=\"0\" xfId=\"0\"/>"
    XF("0", "1", "2") XF("49", "0", "0") XF("164", "0", "0") XF("165", "0", "0") XF("166", "0", "0")
    XF("1", "0", "0") XF("49", "2", "3") XF("49", "3", "4") "</cellXfs>"
    "<cellStyles count=\"1\"><cellStyle name=\"Normal\" xfId=\"0\" builtinId=\"0\"/></cellStyles></styleSheet>";

bool result_xlsx_make(const char *csv)
{
    char path[256], tmp[256];
    const size_t n = strlen(csv);
    if (n < 5 || n + 2 > sizeof(path) || strcmp(csv + n - 4, ".csv") != 0) {
        errno = EINVAL;
        return false;
    }
    snprintf(path, sizeof(path), "%.*s.xlsx", (int)n - 4, csv);
    snprintf(tmp, sizeof(tmp), "%.*s.tmp", (int)n - 4, csv);
    FILE *in = fopen(csv, "rb");
    if (in == NULL) {
        return false;
    }
    work_t *w = calloc(1, sizeof(*w));
    zip_t *z = w ? &w->zip : NULL;
    if (z != NULL) {
        measure(w, in);
        if (w->n_cols > 0 && w->wide_n >= N_FIXED) {
            for (uint32_t i = 0; i < 256; i++) {
                uint32_t c = i;
                for (int k = 0; k < 8; k++) {
                    c = c & 1u ? (c >> 1) ^ 0xEDB88320u : c >> 1;
                }
                z->crc_tab[i] = c;
            }
            z->f = fopen(tmp, "wb");
        } else {
            errno = EINVAL; /* no header: not one of ours */
        }
    }
    bool ok = z != NULL && z->f != NULL;
    int err = errno;
    if (ok) {
        errno = 0;
        ok = part_text(z, "[Content_Types].xml", TYPES) && part_text(z, "_rels/.rels", RELS) &&
             part_text(z, "xl/workbook.xml", BOOK) && part_text(z, "xl/_rels/workbook.xml.rels", BOOK_RELS) &&
             part_text(z, "xl/styles.xml", STYLES);
        if (ok) {
            part_open(z, "xl/worksheets/sheet1.xml");
            sheet(w, in);
            ok = part_close(z);
            zip_end(z);
        }
        ok = ok && ferror(in) == 0 && ferror(z->f) == 0 && fflush(z->f) == 0 && fsync(fileno(z->f)) == 0;
        err = errno;
        if (fclose(z->f) != 0 && ok) {
            ok = false;
            err = errno;
        }
        if (ok && rename(tmp, path) != 0) {
            ok = false;
            err = errno;
        }
        if (!ok) {
            (void)remove(tmp);
        }
    }
    (void)fclose(in);
    free(w);
    errno = ok ? 0 : err ? err : EIO;
    return ok;
}
