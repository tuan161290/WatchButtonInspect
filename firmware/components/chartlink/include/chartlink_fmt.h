/*
 * Lines of the chart link (components/chartlink): the force curves of the Main page, one JSON object
 * per line ("\n"), for the web page on a PC (tools/chart_web). Plain C, also built by test/run_test.py.
 *
 * {"t":"hb", ...}  every 0.5 s: the sequence (busy, the point being worked on) and the enabled points
 *                  in recipe order (the charts show three of them, like the Main page)
 * {"t":"pt", ...}  one point: its press settings (Click or Linear), its result and its force curve
 *                  (inspect_curve_t: times in ms from the start of the press, forces in gf, positions in mm
 *                  past the taught Start; null: none)
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include "inspect_seq.h"

/** Version of the lines, "v" in every hb line; the page warns when it does not know it. */
#define CHARTLINK_VERSION 3 /* 2: zones (zmin, zmax, zmm, zgf, zms ...), pos, stop, fc, sh, tmm;
                               3 (2026-12-08): Click and Linear in place of the zones: mode, stroke, limit, cmax,
                               cdrop, crise, rmode, ck, ca, cb, cpct, camm, cbmm, cams, cbms; no zone fields */

/** Room a line needs at most */
#define CHARTLINK_LINE_MAX 12288

/**
 * The hb line.
 * @param ms     time since start-up
 * @param st     sequence status
 * @param r      the active recipe (name and the enabled points)
 * @return length written (with the "\n"), 0 if `n` is too small
 */
size_t chartlink_hb_line(char *buf, size_t n, uint32_t ms, const inspect_status_t *st, const inspect_recipe_t *r);

/**
 * The pt line of point `i` of recipe `r`.
 * @return length written (with the "\n"), 0 if `n` is too small or `i` is out of range
 */
size_t chartlink_pt_line(char *buf, size_t n, int i, const inspect_recipe_t *r, const inspect_status_t *st,
                         const inspect_curve_t *c);
