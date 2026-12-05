/*
 * Inspection data: the measuring points of a watch model (recipe) and the machine setup.
 *
 * A recipe is a list of points, in the order they are measured. A point is one button: where X and
 * A put the watch, the taught Impact position Start (the probe just touches the button), and how the
 * button is pressed: from a little before Start (the standby, machine approach_mm in front of it) to
 * End, which is stroke_mm past Start. The force is taken at INSPECT_CHECKS positions given from
 * Start and judged against a range of its own at each (user, 2026-12-04).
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

#define INSPECT_CHECKS 3

/** Force wanted at one position of the press. */
typedef struct {
    float at_mm;         /*!< From Start, 0..stroke_mm */
    float min_gf;        /*!< 0: no lower limit */
    float max_gf;        /*!< min and max both 0: not set, the force is measured but not judged */
} inspect_check_t;

/** How one button is pressed (from standby to End and back) and judged. */
typedef struct {
    float press_mm_s;    /*!< Measuring speed, pressing and releasing */
    float contact_gf;    /*!< Force that counts as touching: the measured contact (travel 0) is there */
    float limit_gf;      /*!< Above this force the cycle stops with an error */
    float stroke_mm;     /*!< Start to End */
    uint16_t dwell_ms;   /*!< Hold at End */
    uint16_t stop_ms;    /*!< With `stop`: wait at each check position before its force is read */
    uint8_t repeat;      /*!< Presses per cycle, 1..INSPECT_REPEAT_MAX */
    uint8_t stop;        /*!< 1: stop at each check position; 0: press in one move, read in passing */
    uint8_t reserved[2];
    inspect_check_t chk[INSPECT_CHECKS]; /*!< In the order of the press (at_mm rising) */
} inspect_press_t;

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

/** The force limits of a check are set. */
bool inspect_check_set(const inspect_check_t *c);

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
