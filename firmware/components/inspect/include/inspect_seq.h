/*
 * Inspection sequence: homing of the three axes and the measuring cycle over the points of a
 * recipe. Portable C, one caller: inspect_seq_step() is called every 1-2 ms with the inputs of
 * that moment and sends axis commands through the port. inspect.c runs it on the board against
 * ecat_axis.h; firmware/test runs it on the PC against simulated axes.
 *
 * Homing (encoders are incremental, so nothing moves before it):
 *   servo on -> home Impact -> Impact to the safe position -> home Y and A together
 *   -> Y and A to the load position.
 *
 * Cycle: the fixture holds the watch - clamp solenoid on, wait machine.clamp_ms, fix solenoid on, wait
 * machine.fix_ms (user's two solenoids, 2026-12-05; the order is ours) - then for every enabled point in
 * recipe order:
 *   Impact back (to Clear far or near, see below; else to safe) -> Y and A to the point -> settle, Y and A
 *   exactly on it -> Impact to standby
 *   (approach_mm before the taught Start) -> settle, tare -> press at measuring speed from standby to
 *   End (Click: just past the click; Linear: stroke_mm past the contact) -> Linear: dwell at End ->
 *   release to standby (Click fast, Linear at measuring speed) -> [next press of the same point from
 *   there]
 *
 * Clear far and Clear near (machine.use_clear, use_near; user 2026-12-07, again 2026-12-14;
 * inspect_recipe.h): in a cycle or a dry run Impact backs off only to Clear far between two points, and
 * Y and A move while it stands there; a move the user chose for Clear near (point i to point i + 1,
 * inspect_near_used) backs off only to Clear near, and only if Y and A stand on point i. While Y and A
 * go from the load position to the first point Impact goes from safe to Clear far at the same time;
 * after the last point Impact backs off to Clear far, then goes on to safe while Y and A go to the load
 * position. This only when Y and A start from the load position or from a point of the run (within
 * YA_KNOWN_UNITS): from anywhere else (moved by hand) Impact goes back to safe first and stays there
 * while they move. Without Clear far taught, safe takes its place; without Clear near, Clear far does.
 * A Test ends with Impact at safe; go-to, homing and the recovery after an error use safe only.
 *
 * Y and A on the point (user, 2026-12-06: A once stood 3 units short of its angle through a whole press
 * although the drive said it had arrived): in a cycle, after the settle time both should be within
 * YA_EXACT_UNITS of the point before Impact leaves safe. The drives report the move done while the axis
 * still lags (A: 4 to 11 units short), and they creep it on in the next few hundred ms; so the axes get
 * YA_EXACT_WAIT_MS more. A drive may stop correcting a few units short (A: 2 to 4); an axis that is
 * then within YA_NEAR_UNITS (the drives' position window 0x6067) is left there. A move sent to it again
 * would make the drive drop its correction: the axis falls back first, then creeps on again (A from -1
 * to -8, 2026-12-06; from -2 to -7 and from +3 to +8, 2026-12-08: the jerk back the user saw from Ready
 * to P1, which they do not want). Only an axis farther off is sent to the point again, with the settle
 * time and the wait again, at most YA_EXACT_TRIES times (ya_tries); still farther off:
 * INSPECT_ERR_YA_OFF.
 *
 * Judgement (press.mode, inspect_recipe.h; the customer's method, user 2026-12-08): both modes count
 * from the contact the step saw (the filtered force reaching contact_gf): the press is sent
 * search_mm (machine) + stroke_mm past Start and stopped stroke_mm past the contact, or search_mm
 * past Start if nothing was touched by then (NG, not touched; user 2026-12-08: it goes on until it
 * touches, until then it stopped stroke_mm past Start). Click follows the filtered force from the contact on: its top A,
 * then, once it fell click_drop_gf below A (the click), its bottom B; when it rises click_rise_gf above B
 * again Impact is stopped there and, without a dwell, backs off to the standby at the speed between the
 * points. The trace then gives A and B again on the smoothed force (the same rule), and the point is OK
 * when (A - B) / A x 100 is click_min_pct or more and A lies within force_min_gf .. force_max_gf
 * (user 2026-12-13; until then: ratio below 35 %, A not judged); no click: NG. Linear presses stroke_mm past the
 * contact, dwells, releases at the measuring speed, and is measured only (INSPECT_V_MEASURED). The point
 * is judged when the release ends; an NG point does not stop the cycle. With several presses the first
 * NG one is kept. The cycle is NG if any point is, else OK if any Click point is, else Measured (Linear
 * points only). Reaching limit_gf while pressing stops that press as in a Test (below): the point is NG
 * and the cycle goes on with the next one (user, 2026-12-07: P1 on a hard spot must not keep P2 and P3
 * from being measured). Above 1.5 x limit_gf too (user, 2026-12-29: the cycle runs to its end); only a force
 * that does not fall within 0.5 s although Impact backs off stops the cycle with an overload error. If Impact runs
 * into the key on the fast way to the point, at most 2 mm before the taught Start, the point is NG without a press
 * (HIT: limit_hit with presses 0), Impact goes back to safe and the next point follows (user, 2026-12-29); any other
 * force above collision_gf outside the press stops the cycle (INSPECT_ERR_COLLISION). The contact of the
 * result comes from the smoothed trace, a few um from the one the press was counted from.
 * (Until 2026-12-08 the force was judged at zones along the way in and back.)
 * The cycle ends with Impact to safe (by way of Clear far) and Y/A to the load position, fix off, clamp off. After a stop or
 * an error the watch stays held until inspect_seq_hold(false).
 *
 * Holding by hand (inspect_seq_hold, for teaching with the watch held; user, 2026-12-06): the same
 * order as the cycle - clamp on, machine.clamp_ms later fix on; released fix off, machine.fix_ms later
 * clamp off. It is done by inspect_seq_step while idle and stays until released (by hand or at the end
 * of a cycle); while it switches no run starts (INSPECT_ERR_BUSY).
 *
 * Test (inspect_request_t.test, the Test button of a chart on the Main page; user, 2026-12-06): a
 * cycle of one point for teaching it. It runs as that point does in a cycle, on a phone held already: it is
 * refused otherwise (INSPECT_ERR_NOT_HELD, inspect_seq_held()),
 * but at the end only Impact goes back to safe: Y and A stay on the point, so the point can be
 * corrected and tested again. The phone stays held (user, 2026-12-28; from 2026-12-07 until then the Test
 * held and released it itself). Reaching limit_gf stops the press instead of an error:
 * Impact halts, backs off to standby at measuring speed (result limit_hit, limit_mm) and the curve
 * stays; in a Test 1.5 x limit_gf is still an overload error. Only that point's result and curve are
 * cleared, and a test is not counted.
 *
 * With machine.use_clamp INSPECT_HOLD_TOGETHER (the phone machine) both switch at once, in the cycle and by hand,
 * and the longer of the two waits follows; with sensors (inspect_grip_t.used) the run also waits until they see
 * both clamps closed or open, at most GRIP_MAX_MS more, and stops if a clamp opens during the cycle. inspect_seq_valve() switches one alone, to test it.
 * Without the clamp (machine.use_clamp 0, the default since 2026-12-06: the fixture holds the watch
 * with the fix solenoid only) the clamp output stays off: the cycle starts with fix on and its wait,
 * ends with fix off, and holding by hand only switches fix.
 *
 * Measuring (inspect_seq_set_trace): during the press and the dwell every load-cell sample is kept
 * with the Impact position at its time (interpolated between the steps). When the dwell ends the
 * trace is smoothed with a centred Savitzky-Golay filter (no lag, peaks kept) and the contact,
 * travel and peak are taken from it. Without a trace (no buffer, no samples, buffer
 * full) they stay those seen step by step on the filtered force.
 *
 * Emergency stop (inspect_seq_emergency): the axes halt, no recovery move, then ERROR with
 * INSPECT_ERR_EMERGENCY; the caller switches the servos off and refuses runs until it is released.
 *
 * Find contact and Back (INSPECT_RUN_TOUCH, _BACK; the guided teaching of the phone machine, user
 * 2026-12-27): Y and A stay where the user jogged them. The phone is held as for a cycle, Impact backs
 * off TOUCH_BACK_MM (it may stand on the key), the force is zeroed, then Impact goes in at TOUCH_MM_S
 * until the force reaches the contact force of the point (TOUCH_MIN_GF at least) and stays there with
 * status.touch set: its position is the Start to save. Nothing touched within TOUCH_MAX_MM: Impact goes
 * back to safe and the run ends without touch. The phone stays held after both. Back brings Impact to
 * safe, so that Y may move on to the next point.
 *
 * Init (INSPECT_RUN_INIT; user 2026-12-28: after a STOP the machine stood with Y at a point and the phone
 * clamped, and RESET only clears errors): from any standstill, also from ERROR, back to where a cycle
 * starts. Errors and drive faults are cleared, servos that are off switched on, the axes homed if one is
 * not; then Impact goes to safe, the force is zeroed (as after homing; user, 2026-12-29), Y and A go to the
 * load position, and the phone is released. The results on the screen are cleared, the counters stay.
 *
 * Rules the sequence keeps:
 *   - every change of point starts with Impact back at Clear far, Clear near or safe (also a go-to,
 *     even to the point Y and A already stand on), and Y and A are only commanded while Impact stands
 *     between safe and there (only between safe and Clear far does Impact move while Y and A move);
 *   - Impact only goes in front of that while Y and A stand at the point, and they are watched while
 *     the probe is on the button;
 *   - the force is watched in every state after the first tare: collision_gf during the moves,
 *     the point's limit_gf while searching and pressing;
 *   - every step has a time-out;
 *   - after an error the axes are stopped and, if they can still move, Impact goes back to safe.
 *     The sequence then waits in ERROR for inspect_seq_reset() or an Init.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "inspect_recipe.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Inputs, read by the caller before every step ---- */

typedef struct {
    bool present;   /*!< The axis of that name exists and is usable */
    bool enabled;   /*!< Operation enabled */
    bool homed;
    bool busy;      /*!< A motion or a stop is running */
    bool fault;     /*!< Drive fault */
    uint8_t error;  /*!< Error of the last command or event of the axis layer, 0 = none */
    int32_t pos;    /*!< Actual position, drive units */
    uint32_t moves; /*!< Moves the axis layer has started (it counts every move it takes; wraps): a
                         move sent is taken once this differs from its value when it was sent */
} inspect_axis_in_t;

/** One load-cell sample, unfiltered. */
typedef struct {
    uint32_t t_us;  /*!< When it was taken, us (same clock as inspect_in_t.t_us, wraps) */
    float gf;       /*!< Force since the last tare */
} inspect_sample_t;

/** Sensors of the two clamps, [0] the clamp solenoid's, [1] the fix solenoid's. */
typedef struct {
    bool used;      /*!< false: the machine has none; only the waits count */
    bool closed[2]; /*!< The cylinders stand at the phone */
    bool open[2];   /*!< The cylinders are back */
} inspect_grip_t;

typedef struct {
    bool bus_ok;    /*!< EtherCAT in OP with good working counters */
    inspect_grip_t grip;
    inspect_axis_in_t ax[INSPECT_AX_COUNT];
    bool force_ok;  /*!< The load cell is there and its reading is valid */
    float force_gf; /*!< Force since the last tare, positive when pushing on the button */
    uint32_t t_us;  /*!< When the axis positions were read, us (wraps) */
    const inspect_sample_t *samples; /*!< Load-cell samples since the last step, oldest first, all
                                          taken before t_us; may be none */
    uint16_t n_samples;
} inspect_in_t;

/* ---- What the sequence needs to know about the axes, taken when a run starts ---- */

typedef struct {
    uint32_t vel;   /*!< Speed of the moves between points, drive units/s */
    uint32_t acc;   /*!< Units/s^2 */
    uint32_t dec;
    int32_t inpos;  /*!< "At the target" window, units */
} inspect_axis_scale_t;

typedef struct {
    inspect_axis_scale_t ax[INSPECT_AX_COUNT];
    double impact_units_per_mm; /*!< 0: unknown, then only homing may run */
} inspect_scale_t;

/* ---- Commands to the axes. Each returns false if the command could not be queued. ---- */

typedef struct {
    void *ctx;
    bool (*enable)(void *ctx, int ax);
    bool (*clear)(void *ctx, int ax); /*!< Clear the last error; in a drive fault also fault reset */
    bool (*home)(void *ctx, int ax);
    bool (*move)(void *ctx, int ax, int32_t pos, uint32_t vel, uint32_t acc, uint32_t dec);
    bool (*stop)(void *ctx, int ax);
    void (*tare)(void *ctx);          /*!< Zero the force; done within machine.tare_ms */
} inspect_port_t;

/* ---- Status ---- */

typedef enum {
    INSPECT_RUN_NONE,
    INSPECT_RUN_HOME,  /*!< Servo on and home all three axes */
    INSPECT_RUN_CYCLE, /*!< Measure the points */
    INSPECT_RUN_DRY,   /*!< Visit the points up to standby, never touching: checks the teaching */
    INSPECT_RUN_GOTO,  /*!< Go to one point (or the load position) and stay there, for teaching */
    INSPECT_RUN_TOUCH, /*!< Teaching: Impact slowly towards the phone until it touches, and stays there */
    INSPECT_RUN_BACK,  /*!< Teaching: Impact back to safe, Y and A stay */
    INSPECT_RUN_INIT,  /*!< Back to where a cycle starts: errors cleared, load position, phone released */
} inspect_run_t;

typedef enum {
    INSPECT_ST_IDLE,
    INSPECT_ST_ERROR,          /*!< Stopped by an error, waits for a reset */
    INSPECT_ST_PREPARE,        /*!< Clearing old axis errors, servo on (homing) */
    INSPECT_ST_CLAMP,          /*!< Cycle: clamp on, wait machine.clamp_ms */
    INSPECT_ST_FIX,            /*!< Fix on, wait machine.fix_ms */
    INSPECT_ST_HOME_IMPACT,
    INSPECT_ST_HOME_IMPACT_SAFE,
    INSPECT_ST_HOME_YA,
    INSPECT_ST_HOME_LOAD,
    INSPECT_ST_FIRST_TARE,     /*!< Zero the force before anything moves */
    INSPECT_ST_RETRACT,        /*!< Impact back to Clear far or near (cycle, dry run) or safe */
    INSPECT_ST_MOVE_YA,
    INSPECT_ST_YA_SETTLE,
    INSPECT_ST_APPROACH,       /*!< Impact to standby */
    INSPECT_ST_TARE,           /*!< Settle at standby, then zero the force */
    INSPECT_ST_PRESS,          /*!< Standby to End at measuring speed */
    INSPECT_ST_DWELL,          /*!< Hold at End */
    INSPECT_ST_RELEASE,        /*!< End back to standby at measuring speed */
    INSPECT_ST_END_RETRACT,    /*!< After the last point: Impact back to Clear far (a Test: to safe) */
    INSPECT_ST_UNLOAD,         /*!< Y and A to the load position (Impact from Clear far to safe meanwhile) */
    INSPECT_ST_UNFIX,          /*!< Cycle: fix off, wait machine.fix_ms */
    INSPECT_ST_UNCLAMP,        /*!< Clamp off, wait machine.clamp_ms */
    INSPECT_ST_STOPPING,       /*!< Stop asked or an error: waiting for the axes to stand */
    INSPECT_ST_RECOVER,        /*!< Impact back to safe after a stop or an error */
    INSPECT_ST_TOUCH_BACK,     /*!< Find contact: Impact off the key first, it may stand on it */
    INSPECT_ST_TOUCH_ZERO,     /*!< Find contact: settle, then zero the force */
    INSPECT_ST_TOUCH,          /*!< Find contact: Impact slowly in until the force says it touches */
    INSPECT_ST_HIT,            /*!< Cycle: Impact ran into the key before the press; back to safe, then the next point */
    INSPECT_ST_COUNT,
} inspect_state_t;

typedef enum {
    INSPECT_ERR_NONE,
    INSPECT_ERR_BUS,          /*!< EtherCAT not in OP or working counter errors */
    INSPECT_ERR_AXIS_MISSING, /*!< No usable axis of that name */
    INSPECT_ERR_AXIS_FAULT,
    INSPECT_ERR_AXIS_OFF,     /*!< Servo off */
    INSPECT_ERR_AXIS_ERROR,   /*!< The axis layer refused or aborted a command (see its own error) */
    INSPECT_ERR_NOT_HOMED,
    INSPECT_ERR_COMMAND,      /*!< Command queue full, or the axis layer did not take a move */
    INSPECT_ERR_TIMEOUT,
    INSPECT_ERR_INTERRUPTED,  /*!< An axis stopped away from its target */
    INSPECT_ERR_RECIPE,       /*!< Recipe or machine setup not valid (text in inspect_recipe_check) */
    INSPECT_ERR_SCALE,        /*!< Impact axis has no mm scale */
    INSPECT_ERR_NO_FORCE,     /*!< No load cell reading */
    INSPECT_ERR_COLLISION,    /*!< Force on the probe during a move */
    INSPECT_ERR_NO_CONTACT,   /*!< Not raised since 2026-12-04: no contact by End is an NG point */
    INSPECT_ERR_OVERLOAD,     /*!< Force above the point's limit */
    INSPECT_ERR_YA_MOVED,     /*!< Y or A left the point while the probe was on the button */
    INSPECT_ERR_BUSY,         /*!< A run was asked while another runs or an error waits for reset */
    INSPECT_ERR_EMERGENCY,    /*!< Emergency stop pressed */
    INSPECT_ERR_NO_CODE,      /*!< A QR code is required and none was scanned (inspect_run only) */
    INSPECT_ERR_NO_WATCH,     /*!< The sensor sees no watch in the fixture (inspect_run only) */
    INSPECT_ERR_YA_OFF,       /*!< Y or A stood more than a few units from the point, also after moves sent again */
    INSPECT_ERR_STOP_ON,      /*!< STOP of the panel on: pressed, or its NC contact open (inspect_run only) */
    INSPECT_ERR_MANUAL,       /*!< The machine is in MANUAL: START is locked (inspect_run only) */
    INSPECT_ERR_CLAMP,        /*!< A clamp did not reach its sensor, or left it during a cycle (inspect_status_t.grip_*) */
    INSPECT_ERR_NOT_HELD,     /*!< A Test was asked, and the phone is not clamped (inspect_seq_held()) */
    INSPECT_ERR_COUNT,
} inspect_err_t;

typedef enum {
    INSPECT_RES_NONE,     /*!< Not measured in this cycle */
    INSPECT_RES_DONE,
    INSPECT_RES_FAILED,   /*!< The cycle stopped at this point */
} inspect_res_status_t;

typedef enum {
    INSPECT_V_NONE,       /*!< Not judged yet */
    INSPECT_V_OK,
    INSPECT_V_NG,
    INSPECT_V_MEASURED,   /*!< Measured, not judged (Linear: the customer judges) */
} inspect_verdict_t;

/** Result of the last press of a point (of the first NG press, if there was one). */
typedef struct {
    uint8_t status;      /*!< inspect_res_status_t */
    uint8_t presses;     /*!< Presses done */
    uint8_t verdict;     /*!< inspect_verdict_t */
    bool no_contact;     /*!< The contact force was not reached by stroke_mm past Start */
    bool limit_hit;      /*!< limit_gf was reached and the press stopped there (NG); with `presses` 0: the key was hit before
                              the press, at limit_mm */
    uint8_t mode;        /*!< inspect_mode_t the point was measured with ... */
    uint8_t reserved[2];
    float stroke_mm;     /*!< ... and its press distance past the contact */
    int32_t contact_pos; /*!< Impact position where the contact force was reached */
    float contact_mm;    /*!< Contact minus the taught Start, + = deeper (the button sits lower) */
    float travel_mm;     /*!< Contact to where the press ended (End, or past the click) */
    float peak_gf;       /*!< Highest force of the press */
    float limit_mm;      /*!< Test, limit_hit: where Impact was, minus the taught Start */
    /* Click (mode INSPECT_MODE_CLICK) */
    bool click;          /*!< The click was found: the force fell click_drop_gf below its top */
    float click_a_gf;    /*!< A: the top before the click (click: false, the highest force past the contact) */
    float click_b_gf;    /*!< B: the bottom after the click */
    float click_pct;     /*!< (A - B) / A x 100 */
    float click_a_mm;    /*!< Where A and B were, mm past the taught Start, + = deeper */
    float click_b_mm;
    uint32_t ms;         /*!< Time on the point (user, 2026-12-14: tact time of each point): from the move to it
                              (after the point before, or the first tare) to its last press back at standby;
                              counts while the point is worked on */
} inspect_result_t;

#define INSPECT_CURVE_BINS 256

/**
 * Force against time for the last press of a point (user, 2026-12-07: the boss wants the force over
 * time). Time 0 is when the press starts from the standby; the curve goes on through the dwell at End
 * and the release back to the standby. Every bin is bin_ms long and holds the average of the load-cell
 * samples in it; NAN: none. The bins are sized for a press that touches near Start; a press that goes
 * on past them (a late contact) makes every two bins one, at twice bin_ms. A bin is in press[] while
 * Impact goes in or stands at End, in release[] once it backs off. end_ms is the end of the release: expected from the speed until the release
 * starts, then from where it goes, and at least the last sample.
 * The Main page draws the part around the contact (from the point's Contact force on).
 */
typedef struct {
    float bin_ms;        /*!< Length of one bin, ms */
    float end_ms;        /*!< End of the release (see above), ms */
    float at_end_ms;     /*!< Impact reached End (the dwell starts), ms; NAN: not yet */
    float back_ms;       /*!< Impact starts backing off, ms; NAN: not yet */
    float click_ms[2];   /*!< Click: when A and B were, ms; NAN: none */
    float press[INSPECT_CURVE_BINS];   /*!< Force on the way in and at End, gf */
    float release[INSPECT_CURVE_BINS]; /*!< Force on the way back, gf */
    float pos[INSPECT_CURVE_BINS];     /*!< Impact position of the samples in the bin (in or back), mm past the
                                            taught Start, + = deeper (user, 2026-12-07: the chart on the PC) */
    uint32_t seq;        /*!< Changes with every sample (redraw when it changes) */
} inspect_curve_t;

typedef struct {
    uint8_t state;       /*!< inspect_state_t */
    uint8_t run;         /*!< inspect_run_t of the running or last run */
    uint8_t error;       /*!< inspect_err_t of the last run */
    int8_t err_axis;     /*!< Role the error is about, or -1 */
    uint8_t axis_error;  /*!< Axis layer error behind INSPECT_ERR_AXIS_ERROR */
    uint8_t grip_bad;    /*!< Behind INSPECT_ERR_CLAMP: bit 0 clamp 1, bit 1 clamp 2 */
    bool grip_on;        /*!<   they should have been closed (else open) */
    int8_t point;        /*!< Point being worked on, or -1 */
    uint8_t press;       /*!< Press of that point, from 1 */
    bool busy;           /*!< A run is in progress */
    bool done;           /*!< The last run reached its end */
    bool clamp;          /*!< Clamp solenoid wanted on (the caller drives the output) */
    bool fix;            /*!< Fix solenoid wanted on */
    bool test;           /*!< The running or last run is a Test of one point (inspect_request_t.test) */
    bool touch;          /*!< The last Find contact ended with Impact on the key; another run clears it */
    uint8_t verdict;     /*!< inspect_verdict_t of the last run, if it was a finished cycle */
    uint32_t cycles;     /*!< Completed measuring cycles */
    uint32_t n_ok;       /*!< Cycles over all points that ended OK / NG, since start-up */
    uint32_t n_ng;
    uint32_t run_ms;     /*!< Duration of the running or last run */
    uint32_t tact_ms;    /*!< Tact time: run_ms of the last cycle over all points that reached its end
                              (Start to the watch released at the load position); 0: none since start-up */
    inspect_result_t res[INSPECT_MAX_POINTS];
} inspect_status_t;

typedef struct {
    uint8_t run;         /*!< inspect_run_t */
    int8_t point;        /*!< CYCLE/DRY: -1 = every enabled point, else that point only.
                              GOTO: the point, or -1 = the load position
                              TOUCH: the point being taught (it need not be taught yet) */
    bool standby;        /*!< GOTO: also bring Impact to the point's standby (approach_mm before Start) */
    bool test;           /*!< CYCLE of one point (point >= 0): a Test - see the comment at the top */
} inspect_request_t;

/* ---- The sequence ---- */

/** A point of the press trace: one load-cell sample. */
typedef struct {
    int32_t pos;    /*!< Impact position at the sample, units */
    float gf;       /*!< Force as sampled */
    float sm;       /*!< Smoothed (filled by the analysis) */
    float ms;       /*!< Time of the sample on the curve (inspect_curve_t), ms */
} inspect_trace_pt_t;

/** Half width of the Savitzky-Golay smoothing (quadratic), samples: 7 = 15 samples, 15 ms at
 *  1000 SPS, 12 um at 0.8 mm/s. White noise drops to 0.39 of a sample's. */
#define INSPECT_TRACE_HALF 7

#define INSPECT_HIST_LEN 8 /*!< inspect_seq_t.hist: states entered between two looks of the run log */

typedef struct {
    bool active;
    bool taken;          /*!< The axis layer took it (its move count went on) */
    int32_t target;
    uint32_t moves;      /*!< inspect_axis_in_t.moves when it was sent */
    uint32_t t_sent;
    uint32_t timeout_ms;
} inspect_move_t;

typedef struct {
    inspect_port_t port;
    inspect_machine_t m;
    inspect_recipe_t r;
    inspect_scale_t sc;
    inspect_status_t st;
    inspect_request_t rq;
    inspect_move_t mv[INSPECT_AX_COUNT];
    uint32_t now;
    uint32_t t_state;
    uint32_t t_run;
    uint32_t t_point;    /* the point being worked on became current (inspect_result_t.ms) */
    bool entered;        /*!< Entry action of the state done */
    bool switched_on;    /*!< PREPARE of a homing or an Init switched a servo on: wait HOME_SERVO_MS (.c) */
    bool clearing;       /*!< PREPARE of an Init: waiting for the drive faults to go, the servos come after */
    bool homes;          /*!< This run homes the axes: a homing, or an Init that found one not homed */
    bool stop_req;
    bool tared;          /*!< The force was zeroed in this run: the collision check is live */
    bool sent_tare;
    bool recover;        /*!< After STOPPING: bring Impact back to safe */
    bool clear_ok;       /*!< This run may move Y and A with Impact at Clear far or near (cycle, dry run) */
    bool ya_known;       /*!< Set when Impact backs off: Y and A stand at the load position or a point of
                              the run, so they may move with Impact at a Clear */
    bool near;           /*!< Set when Impact backs off: this move goes by Clear near */
    int8_t near_from;    /*!< The point the coming move may leave by Clear near (chosen for it), else -1 */
    uint8_t pending_err; /*!< Error to report once the axes stand and the recovery ended */
    int8_t pending_axis;
    uint8_t pending_axis_error;
    uint8_t pending_state; /*!< State the run was in when pending_err happened (the run log) */
    bool contact;        /*!< The contact force was reached in this press */
    int32_t contact_pos;
    float peak_gf;
    bool press_halt;     /*!< PRESS: Impact was told to stop short of its target (End counted from the
                              contact, or past the click) */
    /* Click of the press in progress (inspect_press_t.mode CLICK): live on the filtered force, then
       again on the smoothed trace (trace_analyze) */
    uint8_t ck_phase;    /*!< CK_RISE to the top A, CK_FALL past the click to the bottom B, CK_DONE risen again */
    float ck_a, ck_b;    /*!< gf */
    int32_t ck_a_pos, ck_b_pos;
    float ck_a_ms, ck_b_ms; /*!< Curve time, ms */
    uint32_t t_halt;
    uint32_t curve_t0;   /*!< inspect_in_t.t_us when the press started: time 0 of the curve */
    uint16_t curve_n[INSPECT_CURVE_BINS]; /*!< Samples averaged into each bin of the press in progress */
    uint8_t curve_back[INSPECT_CURVE_BINS]; /*!< curve_n counts the samples of release[] (else press[]) */
    uint16_t curve_pn[INSPECT_CURVE_BINS]; /*!< Samples averaged into pos[] of each bin */
    inspect_curve_t curve[INSPECT_MAX_POINTS]; /*!< Cleared when a cycle starts */
    inspect_trace_pt_t *trace; /*!< inspect_seq_set_trace(); NULL: none */
    uint32_t trace_cap;
    uint32_t trace_n;
    bool trace_on;       /*!< Recording the press in progress */
    bool trace_full;     /*!< More samples than trace_cap: the trace is not used */
    uint32_t tr_t;       /*!< Time and Impact position of the last step, for the interpolation (also
                              without a trace: the curve needs it) */
    int32_t tr_pos;
    /* Hold or release by hand under way (inspect_seq_hold): the second solenoid switches hand_ms
       after hand_t */
    bool halt_first;     /*!< RELEASE: halt Impact before it backs off (Test, limit reached) */
    uint8_t hit_phase;   /*!< HIT: 0 Impact halts, 1 back to safe, 2 the force is checked */
    bool high;           /*!< The force stands above 1.5 x limit_gf of the point being pressed */
    uint32_t t_high;     /*!< Since when */
    uint8_t ya_phase;    /*!< YA_SETTLE: 0 settle time, 1 waiting for Y and A to be exact, 2 the move
                              sent again runs */
    uint8_t ya_tries;    /*!< YA_SETTLE: how often an axis was sent to the point again */
    uint8_t ya_sent;     /*!< YA_SETTLE: the axes sent the last time, bit (1 << role) */
    bool gripped;        /*!< The sensors saw both clamps closed in this run: losing one stops it */
    uint32_t t_grip;     /*!< When they saw it last */
    bool hand;
    bool hand_on;        /*!< Holding (then fix on) or releasing (then clamp off) */
    uint16_t hand_ms;
    uint32_t hand_t;
    /* States entered since the run log last took them (it empties the list after every step; up to
       4 states can follow each other in one step). Full: later ones are not listed. */
    uint8_t hist_n;
    uint8_t hist[INSPECT_HIST_LEN];
    uint32_t hist_t[INSPECT_HIST_LEN];
} inspect_seq_t;

void inspect_seq_init(inspect_seq_t *s, const inspect_port_t *port);

/** Give the sequence a buffer for the press trace (after inspect_seq_init). `cap` samples must
 *  hold a press and its dwell: 1000 per second at 1000 SPS. */
void inspect_seq_set_trace(inspect_seq_t *s, inspect_trace_pt_t *buf, uint32_t cap);

/**
 * Start a run. The recipe, machine setup and scale are copied: later edits do not change a run in
 * progress.
 * @return INSPECT_ERR_NONE if started, else why not (the status keeps the last run's result)
 */
inspect_err_t inspect_seq_start(inspect_seq_t *s, const inspect_request_t *rq, const inspect_machine_t *m,
                                const inspect_recipe_t *r, const inspect_scale_t *sc, const inspect_in_t *in,
                                uint32_t now_ms);

/** Stop the run: the axes halt, Impact goes back to safe, then IDLE. */
void inspect_seq_stop(inspect_seq_t *s);

/** Emergency stop: halt the axes without a recovery move and end in ERROR (also when idle). */
void inspect_seq_emergency(inspect_seq_t *s, const inspect_in_t *in);

/** Hold (clamp, then fix on; both at once with INSPECT_HOLD_TOGETHER) or release (fix, then clamp off) by hand; the waits between
 *  are m->clamp_ms and m->fix_ms, and inspect_seq_step does the second half. @return false while a
 *  run is in progress */
bool inspect_seq_hold(inspect_seq_t *s, bool on, const inspect_machine_t *m);

/** The phone is held: the solenoids the machine uses are on, none is switching, and the sensors (if used) see both
 *  clamps closed */
bool inspect_seq_held(const inspect_seq_t *s, const inspect_machine_t *m, const inspect_in_t *in);

/** One solenoid alone by hand, to test it: `fix` the fix solenoid, else the clamp. The next cycle switches both
 *  as always. @return false while a run is in progress */
bool inspect_seq_valve(inspect_seq_t *s, bool fix, bool on);

/** Leave ERROR (also clears the errors and drive faults of the three axes). */
void inspect_seq_reset(inspect_seq_t *s, const inspect_in_t *in);

void inspect_seq_step(inspect_seq_t *s, const inspect_in_t *in, uint32_t now_ms);

const char *inspect_state_text(uint8_t state);
const char *inspect_err_text(uint8_t err);
const char *inspect_run_text(uint8_t run);
const char *inspect_verdict_text(uint8_t verdict); /*!< "" for none */
const char *inspect_axis_role_text(int role);
/** Why a point is NG, short English ("A 404 gf > 380, click 30.1 % < 35"); "" when it is not NG.
 *  q: the press of the point. Returns buf. */
const char *inspect_result_why(const inspect_press_t *q, const inspect_result_t *r, char *buf, size_t n);

#ifdef __cplusplus
}
#endif
