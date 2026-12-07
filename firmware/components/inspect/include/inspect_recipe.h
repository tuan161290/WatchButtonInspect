/*
 * Inspection data: the measuring points of a watch model (recipe) and the machine setup.
 *
 * A recipe is a list of points, in the order they are measured. A point is one button: where X and
 * A put the watch, the taught Impact position Start (the probe just touches the button), and how the
 * button is pressed: from a little before Start (the standby, machine approach_mm in front of it) to
 * End, which is stroke_mm past Start, and back. The force is judged at n_zones positions (zones) along
 * that way in and out, each against a range of its own (user, 2026-12-06, "a hill": n odd, (n+1)/2
 * zones on the way in, equally spaced from Start and the last one at End, the others at the same
 * positions on the way back; 9 zones over 0.4 mm: 0.08 0.16 0.24 0.32 0.40 in, 0.32 0.24 0.16 0.08
 * out). The force of a zone is the average of the samples within INSPECT_ZONE_WIN_MM of its position,
 * on its way. (2026-12-05: equal parts of the way in, averaged over each; 12-04: three positions.)
 *
 * Two options of a press (user, 2026-12-07, after the force of one button ranged from 500 to 1800 gf
 * between watches: their buttons stick out by up to 0.37 mm more or less, and bottom out at different
 * depths, where 0.01 mm deeper is 20 to 60 gf more):
 *   - stop_gf: the press ends where the force reaches it (Impact stops there, dwells, backs off), or at
 *     End if it does not; every watch then gets at most that force. 0: off, the press goes to End.
 *   - from_contact: End and the zones are counted from where this watch's button was touched (the
 *     contact force), not from the taught Start. The button must be touched by stroke_mm past Start; the
 *     press then goes on at most stroke_mm past the contact (so never further than 2 x stroke_mm past
 *     Start).
 * Points are added, inserted, removed and reordered freely, up to INSPECT_MAX_POINTS; a 2-button
 * and a 4-button watch are two recipes.
 *
 * Positions are drive position units (0x6064), as the teach points of machine_params.h: teaching
 * copies the actual position. Distances and speeds of the press are mm and mm/s of the Impact
 * axis; forces are gram-force (gf), positive when the probe pushes on the button.
 *
 * No ESP-IDF here: this file and inspect_seq.h also build on the PC (firmware/test).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define INSPECT_MAX_POINTS    16
#define INSPECT_NAME_LEN      16
#define INSPECT_AXIS_NAME_LEN 8 /*!< Same as ECAT_TOPO_NAME_LEN */

/** Roles of the three axes; index into every pos[] and axis[] below. */
enum {
    INSPECT_AX_X,      /*!< Linear: moves the watch in front of the probe */
    INSPECT_AX_A,      /*!< Rotary: turns the watch so the button faces the probe */
    INSPECT_AX_IMPACT, /*!< Carries the load cell and presses the button */
    INSPECT_AX_COUNT,
};

#define INSPECT_ZONES_MAX     10    /*!< Room in the results and curves (a stored recipe of version 4 had 10
                                         zones; the 10th place now holds stop_gf and from_contact) */
#define INSPECT_ZONES_N_MAX   9     /*!< Most zones a press has: 5 in, 4 out */
#define INSPECT_ZONE_MM_MIN   0.01f /*!< Closest spacing of the zones */
#define INSPECT_ZONE_WIN_MM   0.01f /*!< The force of a zone: samples this close to it, or a quarter of the
                                         spacing if that is less */

/** Force wanted at one zone of the press: the average of the samples around its position. */
typedef struct {
    float min_gf;        /*!< 0: no lower limit */
    float max_gf;        /*!< 0: not set, the zone is measured but not judged */
} inspect_zone_t;

/** How one button is pressed (from standby to End and back) and judged. */
typedef struct {
    float press_mm_s;    /*!< Measuring speed, pressing and releasing */
    float contact_gf;    /*!< Force that counts as touching: the measured contact (travel 0) is there */
    float limit_gf;      /*!< Above this force the cycle stops with an error */
    float stroke_mm;     /*!< Start to End (from_contact: the contact to End) */
    uint16_t dwell_ms;   /*!< Hold at End */
    uint8_t repeat;      /*!< Presses per cycle, 1..INSPECT_REPEAT_MAX */
    uint8_t n_zones;     /*!< Zones, odd, 1..INSPECT_ZONES_N_MAX (inspect_zone_mm) */
    inspect_zone_t zone[INSPECT_ZONES_N_MAX]; /*!< In the order Impact passes them; past n_zones: zero */
    /* Version 5 kept a 10th zone here, always zero (never more than 9 zones): a stored recipe loads as it
       is, with both options off, and firmware without them reads it as before. */
    float stop_gf;       /*!< > 0: the press ends where the force reaches this (above contact_gf, below
                              limit_gf); 0: at End (see the top of this file) */
    uint8_t from_contact; /*!< 1: End and the zones from the contact of the press, not from Start */
    uint8_t reserved[3];
} inspect_press_t;

_Static_assert(sizeof(inspect_press_t) == 4 * 4 + 4 + 10 * sizeof(inspect_zone_t),
               "inspect_press_t keeps the layout of recipe version 5");

#define INSPECT_STROKE_MM_MAX 10.0f

#define INSPECT_REPEAT_MAX    10
#define INSPECT_SPEED_MM_S_MAX 10.0f
#define INSPECT_SPEED_MM_S_MIN 0.01f
#define INSPECT_FORCE_GF_MAX  5000.0f
#define INSPECT_DWELL_MS_MAX  5000

typedef struct {
    char name[INSPECT_NAME_LEN];
    uint8_t enabled;                /*!< 0: skipped by the cycle */
    uint8_t reserved[3];
    int32_t pos[INSPECT_AX_COUNT];  /*!< X, A, and Impact at Start (the probe just touches the button) */
    inspect_press_t press;
} inspect_point_t;

typedef struct {
    char name[INSPECT_NAME_LEN];    /*!< Watch model */
    uint8_t n_points;
    uint8_t reserved[3];
    inspect_point_t pt[INSPECT_MAX_POINTS];
} inspect_recipe_t;

/** What belongs to the machine, whatever the watch model. */
typedef struct {
    char axis[INSPECT_AX_COUNT][INSPECT_AXIS_NAME_LEN]; /*!< Axis names of the topology (AX1 ...) */
    int32_t safe_impact;   /*!< Impact fully back: X and A only move while Impact is here */
    int32_t load_pos[2];   /*!< X and A where the operator loads and unloads the watch */
    int8_t impact_dir;     /*!< +1 or -1: sign of the Impact position change towards the button */
    uint8_t rapid_pct[INSPECT_AX_COUNT]; /*!< Speed of the moves between points, % of the axis' Max speed */
    uint16_t settle_ms;    /*!< Wait after X/A arrive and after Impact reaches standby */
    uint16_t tare_ms;      /*!< Time the load cell needs to zero itself */
    float collision_gf;    /*!< Force on the probe outside the press that stops the cycle */
    float approach_mm;     /*!< Standby: Impact stops this far before Start; the measuring move starts there */
    uint16_t clamp_ms;     /*!< Wait after the clamp solenoid switches, on or off (was vacuum_ms) */
    uint16_t fix_ms;       /*!< The same for the fix solenoid (version 4) */
    uint8_t use_clamp;     /*!< 1: the clamp solenoid holds the watch too; 0 (default, user 2026-12-06):
                                only the fix solenoid does, the clamp output stays off (version 5) */
    uint8_t reserved[3];
} inspect_machine_t;

#define INSPECT_SETTLE_MS_MAX   5000
#define INSPECT_APPROACH_MM_MAX 5.0f

void inspect_press_defaults(inspect_press_t *p);
void inspect_machine_defaults(inspect_machine_t *m);

/** Empty recipe named `name` (NULL: "Model"). */
void inspect_recipe_init(inspect_recipe_t *r, const char *name);

/**
 * Add a point before index `at` (-1 or n_points: at the end). The press settings are copied from
 * the point that was last before it (the defaults for the first point), so a new button only
 * needs its positions and force limits (they are each button's own and start unset). pos[] is X, A
 * and Start.
 * @param name NULL: "P<n>"
 * @return its index, or -1 if the recipe is full or `at` is out of range
 */
int inspect_recipe_add(inspect_recipe_t *r, int at, const char *name, const int32_t pos[INSPECT_AX_COUNT]);

bool inspect_recipe_remove(inspect_recipe_t *r, int i);

/** Move point `from` so that it becomes point `to`; the others keep their order. */
bool inspect_recipe_move(inspect_recipe_t *r, int from, int to);

/** The force limits of a zone are set. */
bool inspect_zone_set(const inspect_zone_t *z);

/** Zones on the way in: (n_zones + 1) / 2; the last of them is at End. */
int inspect_zones_in(const inspect_press_t *q);

/** Distance between two zones on the same way: stroke_mm / inspect_zones_in(). */
float inspect_zone_step_mm(const inspect_press_t *q);

/** Position of zone `i`, mm from Start (from_contact: from the contact); `back` (may be NULL): it is on
 *  the way back. */
float inspect_zone_mm(const inspect_press_t *q, int i, bool *back);

/** Set the number of zones: odd (an even number goes one up), 1..INSPECT_ZONES_N_MAX; the limits of
 *  the zones that no longer exist are cleared, the others are kept. */
void inspect_press_set_zones(inspect_press_t *q, int n);

/** Bring every value of a stored recipe / machine setup into its range (after loading). */
void inspect_recipe_sanitize(inspect_recipe_t *r);
void inspect_machine_sanitize(inspect_machine_t *m);

/**
 * Check what a cycle needs. Disabled points are not checked.
 * @param only      -1: every enabled point; else this point alone, enabled or not
 * @param bad_point index of the point the message is about, or -1; may be NULL
 * @return NULL if the cycle may run, else the reason (English, for the HMI and the console)
 */
const char *inspect_recipe_check(const inspect_recipe_t *r, const inspect_machine_t *m, int only, int *bad_point);

#ifdef __cplusplus
}
#endif
