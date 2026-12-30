/*
 * The result files on a memory card and their copy to a USB flash disk (user, 2026-12-28). Files with the
 * names and lines of result_csv.h that only ever grow: nothing here overwrites, renames or deletes one.
 *
 * Plain C and POSIX; also tested on the PC by luckfox/test/files_test.c. One task owns it.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "result_csv.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    char path[104]; /*!< The file looked at last, "" none */
    char hdr[RESULT_HDR_MAX]; /*!< The last header in it */
    bool cut;       /*!< Its last line has no end (power cut, or pulled out while writing) */
    bool fresh;     /*!< It was not there before */
    FILE *f;        /*!< Open for writing, or NULL */
    char *tail;     /*!< Its end when it was looked at, for `once`; NULL: not read */
    size_t tail_n;
    int err;        /*!< errno of the last failure */
    char base[96];  /*!< The name it should have: `path` unless that one is damaged */
    char bad[96];   /*!< A file that gave EIO: FAT left damaged by a power cut. Its watches go to <name>_<bad_k>.csv */
    int bad_k;
    char line[RESULT_LINE_MAX];
} result_file_t;

/**
 * Append the watch to <dir>/<date>_<model>.csv, with the header where it is missing or changed. The file
 * stays open until the next one or result_file_close(); only then is the line sure to be on the card.
 * `once`: leave the line out if the file ends with it already (the last RESULT_FILE_TAIL bytes): after a
 * power cut it is not known which lines had been written.
 * A failure closes and forgets the file; call it again with the same watch later. After an I/O error in one file
 * the next call goes on in another one, <name>_2.csv (_3 ...), until result_file_reset().
 */
bool result_file_add(result_file_t *f, const char *dir, const result_rec_t *r, bool once);

/** Write it out and close it. @return false: lines since the last close may be missing, look at it again */
bool result_file_close(result_file_t *f);

/** Close without caring, forget the file (something failed). */
void result_file_drop(result_file_t *f);

/** The same, and forget the damaged file too: another card. */
void result_file_reset(result_file_t *f);

#define RESULT_FILE_TAIL (128u * 1024u)

typedef struct {
    uint32_t total;   /*!< CSV files in the folder */
    uint32_t done;    /*!< of them looked at */
    uint32_t written; /*!< of them new or longer in the copy */
    uint32_t damaged; /*!< of them not readable to the end: copied as far as possible */
    const char *why;  /*!< NULL, or why it stopped */
} result_dir_copy_t;

/**
 * Copy every CSV file of `src` into the folder `dst` (made if missing). A file that is there already gets
 * what was added since; one of that name with other contents (another card or machine) is left alone and
 * the copy is called <name>_2.csv, _3 and so on. Cut off in the middle, the next run goes on. A file that
 * cannot be read to its end does not stop the others.
 * `step` (may be NULL) is called now and then with `out` as it stands. @return out->why == NULL
 */
bool result_dir_copy(const char *src, const char *dst, void (*step)(const result_dir_copy_t *out),
                     result_dir_copy_t *out);

#ifdef __cplusplus
}
#endif
