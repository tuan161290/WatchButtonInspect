/*
 * An Excel workbook (.xlsx) made out of a result file (result_csv.h), ready to read (user, 2026-12-29: no more
 * widening of the columns by hand): column widths that fit, a coloured header that stays in view, a filter, real
 * dates and numbers, OK green and NG red.
 *
 * The CSV file stays what the machine writes line by line; the workbook is made anew from all of it, beside it
 * under the name <name>.tmp, and takes its name only when it is complete. A power cut or a disk pulled out in
 * between costs the workbook its last lines, never the CSV file, and the next watch brings them back.
 *
 * Lines from before the click rate columns get theirs out of the P column. Portable C, no libraries: the
 * parts of the workbook are stored in the zip file without compression.
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** "<name>.csv" -> "<name>.xlsx" beside it. @return false: errno says why; an older workbook is still there */
bool result_xlsx_make(const char *csv);

#ifdef __cplusplus
}
#endif
