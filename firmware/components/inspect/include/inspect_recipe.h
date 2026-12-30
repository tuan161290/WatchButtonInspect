/*
 * Inspection data: the measuring points of a phone model (recipe) and the machine setup.
 *
 * Phone frame (user, 2026-12-27): four keys on its left side, VOL-UP, VOL-DOWN, POWER and FUNCTION, each
 * pressed at three places: points 1 to 12 in that order (inspect_recipe_phone()). Point i belongs to key
 * i / INSPECT_KEY_POINTS; the Home page draws its arrow, its curve and its row of the table from that.
 * (The code comes from the watch button machine: "watch" in the comments below is the phone here.)
 *
 * A recipe is a list of points, in the order they are measured. A point is one button: where Y (and
 * A) put the watch, the taught Impact position Start (the probe just touches the button), and how the
 * button is pressed and judged, by the customer's method (mode; user, 2026-12-08):
 *   - Click, a button with a click: from the standby (machine approach_mm before Start) slowly to the
 *     contact force (contact_gf), on slowly; the force rises to the top of the click A, falls at the
 *     click (by click_drop_gf at least) to its bottom B, and the press ends as soon as it rises
 *     click_rise_gf above B again (the button bottoms out); then Impact backs off fast (the speed
 *     between the points). OK when the click ratio (A - B) / A x 100 is click_min_pct (35 %) or more
 *     and the top A (the customer's "Max Force") lies within force_min_gf .. force_max_gf (customer's
 *     spec, user 2026-12-27: Volume key 300-380 gf, Power and Function key 330-410 gf, click rate 35 % up,
 *     the ranges of the Side and the Crown key of the watch, 2026-12-13; an upper limit of the ratio,
 *     click_max_pct, can be set too, user 2026-12-29; until 2026-12-13
 *     the ratio had to be below 35 % and A was not judged). No click within stroke_mm past the contact
 *     (0.5 mm), or the limit force (1000 gf) reached first: NG.
 *   - Linear: from the standby to the contact force, on stroke_mm past the contact (1 mm), dwell, and
 *     back to the standby at the measuring speed. Measured only: the customer judges the curve.
 * Both count from the contact of each watch, not from Start: the buttons of two watches stick out by up
 * to 0.37 mm more or less (2026-12-07). The press goes on from Start until the button is touched (user,
 * 2026-12-08: "go until it touches"), at most the machine's search_mm past Start (1 mm, set in Settings >
 * Impact press, user 2026-12-09); not touched by then: NG.
 * (Until 2026-12-08 the force was judged at zones along the way in and back, each against a range of
 * its own, with a stop force and "from the contact" as options; the user dropped them for the
 * customer's method.)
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
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define INSPECT_MAX_POINTS    16
#define INSPECT_NAME_LEN      16
#define INSPECT_AXIS_NAME_LEN 8 /*!< Same as ECAT_TOPO_NAME_LEN */

/*
 * Axes of the phone button machine (user, 2026-12-27): two servos, X presses the key (the Impact role) and
 * Y runs along the phone from point to point. There is no rotary axis: the role A has no axis name in the
 * machine setup, so it is "not fitted" (inspect_axis_fitted()): it is never enabled, homed, moved or
 * waited for, and its positions stay 0. The role stays in the code so that the stored recipes and the
 * machine setup keep their layout; `insp machine axis a AX3` would bring it back.
 */

/** Roles of the axes; index into every pos[] and axis[] below. */
enum {
    INSPECT_AX_Y,      /*!< Y, linear: from point to point along the phone */
    INSPECT_AX_A,      /*!< A, rotary: not fitted on this machine */
    INSPECT_AX_IMPACT, /*!< X: carries the load cell and presses the button */
    INSPECT_AX_COUNT,
};

/** How a point is pressed and judged (inspect_press_t.mode, see the top of this file). */
typedef enum {
    INSPECT_MODE_CLICK,  /*!< To the click and just past it: the click ratio (A - B) / A */
    INSPECT_MODE_LINEAR, /*!< stroke_mm past the contact and back: measured, not judged */
    INSPECT_MODE_COUNT,
} inspect_mode_t;

/* The customer's values (user, 2026-12-08): a new point, and a point switched to Click or Linear */
#define INSPECT_CLICK_STROKE_MM  0.5f    /*!< No click this far past the contact: NG */
#define INSPECT_CLICK_LIMIT_GF   1000.0f /*!< Limit force of Click and Linear */
#define INSPECT_CLICK_MIN_PCT    35.0f   /*!< OK at this click ratio or above ("35 % UP", 2026-12-13) */
#define INSPECT_CLICK_DROP_GF    10.0f   /*!< First guess until the logs of the customer's watches */
#define INSPECT_CLICK_RISE_GF    20.0f   /*!< Same */
#define INSPECT_LINEAR_STROKE_MM 1.0f

/* Range of the top A ("Max Force") per kind of button, customer's spec (user, 2026-12-27) */
#define INSPECT_VOLUME_MIN_GF    300.0f /* Volume key */
#define INSPECT_VOLUME_MAX_GF    380.0f
#define INSPECT_POWER_MIN_GF     330.0f /* Power and Function key */
#define INSPECT_POWER_MAX_GF     410.0f

/* The keys of the phone frame, from its top down, and the places each is pressed at */
#define INSPECT_KEYS             4
#define INSPECT_KEY_POINTS       3
#define INSPECT_PHONE_POINTS     (INSPECT_KEYS * INSPECT_KEY_POINTS)

/** How one button is pressed (from standby to End and back) and judged. */
/** inspect_machine_t.use_clamp */
#define INSPECT_HOLD_FIX      0 /*!< only the fix solenoid; the clamp output stays off */
#define INSPECT_HOLD_IN_TURN  1 /*!< clamp, then fix; released the other way round */
#define INSPECT_HOLD_TOGETHER 2 /*!< both at once (default of the phone machine: two solenoids, four cylinders
                                     that clamp together; user, 2026-12-28) */

typedef struct {
    float press_mm_s;    /*!< Measuring speed, pressing (and releasing, Linear) */
    float contact_gf;    /*!< Force that counts as touching: the measured contact (travel 0) is there */
    float limit_gf;      /*!< Reaching this force ends the press: NG */
    float stroke_mm;     /*!< Farthest past the contact (End); the contact is looked for up to search_mm past Start */
    uint16_t dwell_ms;   /*!< Linear: hold at End (Click backs off at once) */
    uint8_t repeat;      /*!< Presses per cycle, 1..INSPECT_REPEAT_MAX */
    uint8_t mode;        /*!< inspect_mode_t */
    float click_min_pct; /*!< Click: OK when (A - B) / A x 100 is this or more (recipe 6: OK below it) */
    float click_drop_gf; /*!< Click: the force must fall this far below its top A to be the click */
    float click_rise_gf; /*!< Click: after the click, the force rising this far above its bottom B ends the press */
    float force_min_gf;  /*!< Click: OK when the top A is this or more; 0: not judged (recipe 7) */
    float force_max_gf;  /*!< Click: OK when the top A is this or less; 0: not judged (recipe 7) */
    /* Below: not part of the stored recipe version 7, stored under a key of its own (inspect.c) */
    float click_max_pct; /*!< Click: OK when the click ratio is this or less; 0: no upper limit (user, 2026-12-29) */
} inspect_press_t;

/* The press of the stored recipe: inspect_press_t up to click_max_pct */
#define INSPECT_PRESS_V7_LEN offsetof(inspect_press_t, click_max_pct)
_Static_assert(INSPECT_PRESS_V7_LEN == 40, "the press of recipe version 7");

#define INSPECT_STROKE_MM_MAX 10.0f

#define INSPECT_REPEAT_MAX    10
#define INSPECT_SPEED_MM_S_MAX 10.0f
#define INSPECT_SPEED_MM_S_MIN 0.01f
#define INSPECT_FORCE_GF_MAX  5000.0f
#define INSPECT_DWELL_MS_MAX  5000

typedef struct {
    char name[INSPECT_NAME_LEN];
    uint8_t enabled;                /*!< 0: skipped by the cycle */
    uint8_t near_next;              /*!< 1: the move to the next point goes by Clear near (chosen by the user;
                                         was reserved, 0 in older recipes) */
    uint16_t near_key;              /*!< inspect_near_key() of that move when it was chosen: the choice holds only
                                         while Y and A of both points stay as they were (was reserved) */
    int32_t pos[INSPECT_AX_COUNT];  /*!< Y, A, and Impact at Start (the probe just touches the button) */
    inspect_press_t press;
} inspect_point_t;

typedef struct {
    char name[INSPECT_NAME_LEN];    /*!< Phone model */
    uint8_t n_points;
    uint8_t reserved[3];
    inspect_point_t pt[INSPECT_MAX_POINTS];
} inspect_recipe_t;

/* Recipe version 7 as it is stored: every point without click_max_pct, so that firmware from before that limit,
 * flashed back, still reads the recipe. */
typedef struct {
    uint8_t point[offsetof(inspect_point_t, press)]; /*!< name .. pos of inspect_point_t */
    uint8_t press[INSPECT_PRESS_V7_LEN];
} inspect_point_v7_t;

typedef struct {
    uint8_t head[offsetof(inspect_recipe_t, pt)];    /*!< name, n_points, reserved */
    inspect_point_v7_t pt[INSPECT_MAX_POINTS];
} inspect_recipe_v7_t;
_Static_assert(sizeof(inspect_recipe_v7_t) == 20 + 72 * INSPECT_MAX_POINTS, "recipe version 7 layout");

/**
 * What belongs to the machine, whatever the watch model.
 *
 * Clear far and Clear near (user, 2026-12-07 on the 4" board, again 2026-12-14 on the 7" one, for a
 * shorter tact time): two Impact positions in front of safe, both taught by the user, where Y and A may
 * move with Impact standing there.
 *
 * Clear far is for every move of a cycle or a dry run: from the load position to the first point,
 * between two points (a turn to the other side of the watch), and back to the load position. It is
 * taught where the probe touches neither the watch nor the fixture, whatever Y and A do. Impact goes
 * from safe to Clear far while Y and A go to the first point, and from Clear far back to safe while
 * they go to the load position.
 *
 * Clear near, in front of Clear far, is only for the moves the user chose: point i with near_next set
 * goes to point i + 1 with Impact backed off only to Clear near (a short turn between two buttons on
 * the same side). The choice holds only while Y and A of both points are what they were when it was
 * made (near_key), and only when point i + 1 is in the cycle; otherwise that move uses Clear far.
 *
 * A Clear not taught (use_clear, use_near 0) is not used: Clear far missing, Impact goes back to safe;
 * Clear near missing, Clear far serves. Go-to (teaching), homing, a Test and the recovery after an
 * error always use safe. inspect_clear_check() keeps both at least INSPECT_CLEAR_MARGIN_MM behind the
 * standby of every point they serve.
 */
typedef struct {
    char axis[INSPECT_AX_COUNT][INSPECT_AXIS_NAME_LEN]; /*!< Axis names of the topology (AX1 ...); A "": not fitted */
    int32_t safe_impact;   /*!< Impact fully back: the watch goes in and out with Impact here; Y and A move
                                with Impact here, or at a Clear (below) in a cycle or a dry run */
    int32_t load_pos[2];   /*!< Y and A where the operator loads and unloads the watch */
    int8_t impact_dir;     /*!< +1 or -1: sign of the Impact position change towards the button */
    uint8_t rapid_pct[INSPECT_AX_COUNT]; /*!< Speed of the moves between points, % of the axis' Max speed */
    uint16_t settle_ms;    /*!< Wait after Y/A arrive and after Impact reaches standby */
    uint16_t tare_ms;      /*!< Time the load cell needs to zero itself */
    float collision_gf;    /*!< Force on the probe outside the press that stops the cycle */
    float approach_mm;     /*!< Standby: Impact stops this far before Start; the measuring move starts there */
    uint16_t clamp_ms;     /*!< Wait after the clamp solenoid switches, on or off (was vacuum_ms) */
    uint16_t fix_ms;       /*!< The same for the fix solenoid (version 4) */
    uint8_t use_clamp;     /*!< INSPECT_HOLD_*: which solenoids hold the phone, and in which order (version 5) */
    uint8_t reserved[3];
    float search_mm;       /*!< The contact is looked for up to this far past Start (from the standby approach_mm
                                before it); not touched by then: NG, not touched. The probe stops at the limit
                                force on anything harder (user 2026-12-09: 1 mm, was fixed 2 mm; stored under
                                a key of its own, inspect.c) */
    /* Below: stored under a key of their own too (inspect.c) */
    uint8_t use_clear;     /*!< 1: clear_impact (Clear far) is taught and used */
    uint8_t use_near;      /*!< 1: near_impact (Clear near) is taught and used */
    uint8_t reserved2[2];
    int32_t clear_impact;  /*!< Clear far: Y and A may move with Impact here or behind it */
    int32_t near_impact;   /*!< Clear near: the moves the user chose (near_next) go with Impact here */
} inspect_machine_t;

#define INSPECT_SETTLE_MS_MAX   5000
#define INSPECT_APPROACH_MM_MAX 5.0f
#define INSPECT_SEARCH_MM_MAX   5.0f
#define INSPECT_SEARCH_MM_DEF   1.0f
#define INSPECT_CLEAR_MARGIN_MM 1.0f /*!< Least distance from a Clear to the standby of the points it serves */

/** A Click press with the customer's values. */
void inspect_press_defaults(inspect_press_t *p);
void inspect_machine_defaults(inspect_machine_t *m);

/** The machine has the axis of this role. Only A may be missing (no name): Y and Impact always count as
 *  fitted, so that a missing name there is an error. */
bool inspect_axis_fitted(const inspect_machine_t *m, int role);

/** Empty recipe named `name` (NULL: "Model"). */
void inspect_recipe_init(inspect_recipe_t *r, const char *name);

/**
 * Add a point before index `at` (-1 or n_points: at the end). The press settings are copied from
 * the point that was last before it (the defaults for the first point), so a new button only
 * needs its positions. pos[] is Y, A and Start.
 * @param name NULL: "P<n>"
 * @return its index, or -1 if the recipe is full or `at` is out of range
 */
int inspect_recipe_add(inspect_recipe_t *r, int at, const char *name, const int32_t pos[INSPECT_AX_COUNT]);

bool inspect_recipe_remove(inspect_recipe_t *r, int i);

/** Move point `from` so that it becomes point `to`; the others keep their order. */
bool inspect_recipe_move(inspect_recipe_t *r, int from, int to);

/** Switch the method of a press. It takes the customer's values of that method (INSPECT_CLICK_* and
 *  INSPECT_LINEAR_STROKE_MM: the press distance, the limit force, the click settings). An unknown mode,
 *  or the one it has, changes nothing. */
void inspect_press_set_mode(inspect_press_t *q, int mode);

/** "VOL-UP", "VOL-DOWN", "POWER", "FUNCTION" for key 0..INSPECT_KEYS - 1, else "" */
const char *inspect_key_name(int key);

/** The recipe of a phone frame named `name` (NULL: "Model"): its INSPECT_PHONE_POINTS points "VOL-UP 1" to
 *  "FUNCTION 12", each a Click press with the Max Force range of its key, none of them taught yet
 *  (inspect_point_taught()). */
void inspect_recipe_phone(inspect_recipe_t *r, const char *name);

/** The positions of a point were taught: not Y, A and Start all 0, as inspect_recipe_phone() leaves them. */
bool inspect_point_taught(const inspect_point_t *p);

/** Set the range of the top A for a kind of button: 'v' Volume key, 'p' Power and Function key, 'n' not judged.
 *  @return false for another letter */
bool inspect_press_set_key(inspect_press_t *q, char kind);

/** "Volume key", "Power/Function key", "" (another range), "-" (not judged), from the range of the top A */
const char *inspect_press_key_text(const inspect_press_t *q);

/** The click ratio `pct` lies within click_min_pct .. click_max_pct (0: no upper limit); false for NAN. */
bool inspect_press_rate_ok(const inspect_press_t *q, float pct);

/** The range of the click ratio: "OK from 35 %" or "OK 40-75 %" */
void inspect_press_rate_text(const inspect_press_t *q, char *buf, size_t n);

/** To and from the stored form; click_max_pct is 0 after inspect_recipe_from_v7(). */
void inspect_recipe_to_v7(const inspect_recipe_t *r, inspect_recipe_v7_t *o);
void inspect_recipe_from_v7(const inspect_recipe_v7_t *o, inspect_recipe_t *r);

/** "Click", "Linear" */
const char *inspect_mode_text(int mode);

/** Impact position `b` lies further towards the button than `a` (in the machine's press direction). */
bool inspect_impact_past(const inspect_machine_t *m, int32_t a, int32_t b);

/** Key of the move from point i to point i + 1: Y and A of both points, never 0; 0 if either point is
 *  missing. */
uint16_t inspect_near_key(const inspect_recipe_t *r, int i);

/** Clear near is chosen for the move from point i to point i + 1, and Y and A of both are unchanged
 *  since. */
bool inspect_near_valid(const inspect_recipe_t *r, int i);

/** A cycle of every point moves from point i to point i + 1 by Clear near (chosen, still valid, both
 *  points in the cycle); the machine must have Clear near taught too. */
bool inspect_near_used(const inspect_recipe_t *r, int i);

/** Choose Clear near (on) or Clear far (off) for the move from point i to point i + 1, for Y and A as
 *  they are now. @return false (nothing changed) if point i, or for `on` point i + 1, does not exist */
bool inspect_near_set(inspect_recipe_t *r, int i, bool on);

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

/**
 * The checks of Clear far and Clear near that need millimetres: each must lie at least
 * approach_mm + INSPECT_CLEAR_MARGIN_MM behind Start of every point it serves (Clear far: every point
 * the run visits; Clear near: both points of each move that uses it, in a cycle of every point). Call it
 * after inspect_recipe_check() found nothing.
 * @param impact_units_per_mm drive units per mm of Impact; 0 or less: nothing is checked
 * @return NULL, or the reason, as inspect_recipe_check()
 */
const char *inspect_clear_check(const inspect_recipe_t *r, const inspect_machine_t *m, double impact_units_per_mm,
                                int only, int *bad_point);

#ifdef __cplusplus
}
#endif
