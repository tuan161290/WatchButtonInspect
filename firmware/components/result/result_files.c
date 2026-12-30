/*
 * Result files on a memory card and their copy (result_files.h).
 */

#ifdef __linux__
#define _GNU_SOURCE /* syncfs */
#endif
#include <dirent.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "result_files.h"

#define BLOCK     16384u /* copy: bytes per read and write */
#define PROBE     4096u  /* copy: bytes compared at the start and at the end of what both files have */
#define NAMES     99     /* copy: <name>_2 ... <name>_99 */
#define BAD_K_MAX 9      /* writing: <name>_2 ... <name>_9 beside damaged files */

/* ---- Writing ---- */

void result_file_drop(result_file_t *f)
{
    if (f->f) {
        (void)fclose(f->f);
        f->f = NULL;
    }
    free(f->tail);
    f->tail = NULL;
    f->tail_n = 0;
    f->path[0] = '\0';
}

void result_file_reset(result_file_t *f)
{
    result_file_drop(f);
    f->bad[0] = '\0';
}

static bool failed(result_file_t *f)
{
    f->err = errno ? errno : EIO;
    result_file_drop(f);
    return false;
}

/* EIO in `path`: its watches go to another file from the next call on */
static void note_bad(result_file_t *f, const char *path)
{
    if (f->err != EIO) {
        return;
    }
    if (strcmp(f->bad, path) != 0) {
        snprintf(f->bad, sizeof(f->bad), "%s", path);
        f->bad_k = 2;
    } else if (f->bad_k < BAD_K_MAX) {
        f->bad_k++;
    }
}

bool result_file_close(result_file_t *f)
{
    if (f->f == NULL) {
        return true;
    }
    errno = 0;
    bool ok = fflush(f->f) == 0 && fsync(fileno(f->f)) == 0;
#ifdef __linux__
    ok = ok && (!f->fresh || syncfs(fileno(f->f)) == 0); /* the folder's entry of a new file too */
#endif
    const int err = errno;
    ok = fclose(f->f) == 0 && ok;
    f->f = NULL;
    if (!ok) {
        errno = err ? err : errno;
        (void)failed(f);
        note_bad(f, f->base);
        return false;
    }
    f->fresh = false;
    return true;
}

/* What stands in `path` already: the last header, whether the last line is complete, and its end for `once` */
static bool look(result_file_t *f, const char *path, bool once)
{
    result_file_drop(f);
    f->hdr[0] = '\0';
    f->cut = false;
    f->fresh = false;
    FILE *in = fopen(path, "rb");
    if (in == NULL) {
        if (errno != ENOENT) {
            return failed(f);
        }
        f->fresh = true;
    } else {
        result_csv_look(in, f->hdr, &f->cut);
        bool ok = ferror(in) == 0 && fseek(in, 0, SEEK_END) == 0;
        const long size = ok ? ftell(in) : -1;
        if (ok && once && size > 0) {
            const size_t want = size > (long)RESULT_FILE_TAIL ? RESULT_FILE_TAIL : (size_t)size;
            f->tail = malloc(want);
            ok = f->tail != NULL && fseek(in, size - (long)want, SEEK_SET) == 0 && fread(f->tail, 1, want, in) == want;
            f->tail_n = ok ? want : 0;
        }
        const int err = errno;
        (void)fclose(in);
        if (!ok || size < 0) {
            errno = err;
            return failed(f);
        }
    }
    snprintf(f->path, sizeof(f->path), "%s", path);
    return true;
}

/* The line stands in the end of the file, at the start of a line */
static bool in_tail(const result_file_t *f, size_t len)
{
    const char *p = f->tail, *end = f->tail + f->tail_n;
    while (p != NULL && (size_t)(end - p) >= len) {
        if (memcmp(p, f->line, len) == 0) {
            return true;
        }
        p = memchr(p, '\n', (size_t)(end - p));
        p = p ? p + 1 : NULL;
    }
    return false;
}

static bool file_add(result_file_t *f, const char *path, const char *hdr, size_t len, bool once);

bool result_file_add(result_file_t *f, const char *dir, const result_rec_t *r, bool once)
{
    char path[sizeof(f->base)], other[sizeof(f->path)], hdr[sizeof(f->hdr)];
    const int at = snprintf(path, sizeof(path), "%s/", dir);
    const size_t len = result_csv_line(r, f->line, sizeof(f->line));
    if (at < 0 || (size_t)at >= sizeof(path) || result_csv_name(r, path + at, sizeof(path) - (size_t)at) == 0 ||
        result_csv_header(r, hdr, sizeof(hdr)) == 0 || len == 0) {
        return true; /* no such watch exists (the buffers fit the longest); never stop at one */
    }
    const char *use = path;
    if (strcmp(path, f->bad) == 0) {
        snprintf(other, sizeof(other), "%.*s_%d.csv", (int)strlen(path) - 4, path, f->bad_k);
        use = other;
    }
    if (strcmp(use, f->path) != 0 && !result_file_close(f)) {
        return false; /* the file before this one */
    }
    if (file_add(f, use, hdr, len, once)) {
        snprintf(f->base, sizeof(f->base), "%s", path);
        return true;
    }
    note_bad(f, path);
    return false;
}

static bool file_add(result_file_t *f, const char *path, const char *hdr, size_t len, bool once)
{
    if (strcmp(path, f->path) != 0 && !look(f, path, once)) {
        return false;
    }
    if (once && in_tail(f, len)) {
        return true;
    }
    errno = 0;
    if (f->f == NULL && (f->f = fopen(path, "ab")) == NULL) {
        return failed(f);
    }
    if ((f->cut && fputs("\r\n", f->f) < 0) || (strcmp(hdr, f->hdr) != 0 && fputs(hdr, f->f) < 0) ||
        fwrite(f->line, 1, len, f->f) != len) {
        return failed(f);
    }
    f->cut = false;
    snprintf(f->hdr, sizeof(f->hdr), "%s", hdr);
    return true;
}

/* ---- Copy ---- */

static bool is_csv(const char *name)
{
    const size_t n = strlen(name);
    return n > 4 && n < 80 && name[0] != '.' && strcmp(name + n - 4, ".csv") == 0;
}

static long size_of(FILE *f)
{
    return fseek(f, 0, SEEK_END) == 0 ? ftell(f) : -1;
}

/* `n` bytes at `at` are the same in both. @return 1 yes, 0 no (or b cannot be read there), -1 a cannot be read */
static int same_at(FILE *a, FILE *b, long at, size_t n, char *buf)
{
    if (fseek(a, at, SEEK_SET) != 0 || fread(buf, 1, n, a) != n) {
        return -1;
    }
    return fseek(b, at, SEEK_SET) == 0 && fread(buf + PROBE, 1, n, b) == n && memcmp(buf, buf + PROBE, n) == 0;
}

static const char NO_READ[] = "Reading the memory card failed";
static const char NO_WRITE[] = "Writing to the USB disk failed (pulled out?)";

/* One file (result_dir_copy). @return NULL, or why not; *wrote: something was added */
static const char *copy_file(const char *src, const char *dst_dir, const char *name, char *buf, bool *wrote,
                             void (*step)(const result_dir_copy_t *), const result_dir_copy_t *st)
{
    char path[256];
    snprintf(path, sizeof(path), "%s/%s", src, name);
    FILE *in = fopen(path, "rb");
    const long size = in ? size_of(in) : -1;
    if (size < 0) {
        if (in) {
            (void)fclose(in);
        }
        return NO_READ;
    }
    const char *why = NULL;
    FILE *out = NULL;
    long at = -1;
    for (int k = 1; k <= NAMES && at < 0 && why == NULL; k++) {
        if (k == 1) {
            snprintf(path, sizeof(path), "%s/%s", dst_dir, name);
        } else {
            snprintf(path, sizeof(path), "%s/%.*s_%d.csv", dst_dir, (int)strlen(name) - 4, name, k);
        }
        FILE *old = fopen(path, "rb");
        if (old == NULL) {
            why = errno == ENOENT ? NULL : NO_WRITE;
            at = 0;
            break;
        }
        const long have = size_of(old), both = have < size ? have : size;
        const size_t n = both < (long)PROBE ? (size_t)both : PROBE;
        int same = have < 0 ? 0 : same_at(in, old, 0, n, buf);
        if (same == 1) {
            same = same_at(in, old, both - (long)n, n, buf);
        }
        (void)fclose(old);
        if (same < 0) {
            why = NO_READ;
        } else if (same == 1) {
            at = both; /* all of it when the copy is as long or longer */
        }
    }
    if (why == NULL && at < 0) {
        why = "Too many files of one name on the USB disk";
    }
    if (why == NULL && (at < size || size == 0)) {
        errno = 0;
        out = fopen(path, "ab");
        bool ok = out != NULL && fseek(in, at, SEEK_SET) == 0;
        while (ok && at < size) {
            const size_t want = size - at < (long)BLOCK ? (size_t)(size - at) : BLOCK;
            const size_t got = fread(buf, 1, want, in);
            ok = fwrite(buf, 1, got, out) == got;
            at += (long)got;
            if (got != want) { /* damaged: what could be read is copied */
                why = ok ? NO_READ : NULL;
                break;
            }
            if (step) {
                step(st);
            }
        }
        ok = ok && fflush(out) == 0 && fsync(fileno(out)) == 0;
        const int err = errno;
        if (out && fclose(out) != 0) {
            ok = false;
        }
        if (!ok && why == NULL) {
            why = err == ENOSPC ? "The USB disk is full" : err == EROFS ? "The USB disk is write protected" : NO_WRITE;
        }
        *wrote = true;
    }
    (void)fclose(in);
    return why;
}

bool result_dir_copy(const char *src, const char *dst, void (*step)(const result_dir_copy_t *out),
                     result_dir_copy_t *out)
{
    *out = (result_dir_copy_t){0};
    char *buf = malloc(BLOCK > 2 * PROBE ? BLOCK : 2 * PROBE);
    if (buf == NULL) {
        out->why = "No memory";
        return false;
    }
    DIR *d = opendir(src);
    const struct dirent *e;
    if (d == NULL) {
        out->why = errno == ENOENT ? NULL : NO_READ; /* no folder: nothing written yet */
        free(buf);
        return out->why == NULL;
    }
    while ((e = readdir(d)) != NULL) {
        out->total += is_csv(e->d_name);
    }
    rewinddir(d);
    if (out->total > 0 && mkdir(dst, 0777) != 0 && errno != EEXIST) {
        out->why = errno == EROFS ? "The USB disk is write protected" : "Cannot make the folder on the USB disk";
    }
    while (out->why == NULL && (e = readdir(d)) != NULL) {
        if (!is_csv(e->d_name)) {
            continue;
        }
        bool wrote = false;
        const char *why = copy_file(src, dst, e->d_name, buf, &wrote, step, out);
        if (why == NULL || why == NO_READ) { /* a damaged file (power cut) does not stop the others */
            out->done++;
            out->written += wrote;
            out->damaged += why != NULL;
        } else {
            out->why = why;
        }
        if (step) {
            step(out);
        }
    }
    (void)closedir(d);
#ifdef __linux__
    if (out->why == NULL && out->written > 0) { /* the folder's entries too */
        DIR *t = opendir(dst);
        if (t == NULL || syncfs(dirfd(t)) != 0) {
            out->why = NO_WRITE;
        }
        if (t) {
            (void)closedir(t);
        }
    }
#endif
    if (out->why == NULL && out->damaged > 0) {
        out->why = "Some files on the memory card are damaged; the others are copied";
    }
    free(buf);
    return out->why == NULL;
}
