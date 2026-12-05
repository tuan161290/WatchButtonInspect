/*
 * Inspection sequence: homing of the three axes and the measuring cycle over the points of a
 * recipe. Portable C, one caller: inspect_seq_step() is called every 1-2 ms with the inputs of
 * that moment and sends axis commands through the port. inspect.c runs it on the board against
 * ecat_axis.h; firmware/test runs it on the PC against simulated axes.
 *
 * Homing (encoders are incremental, so nothing moves before it):
 *   servo on -> home Impact -> Impact to the safe position -> home X and A together
 *   -> X and A to the load position.
 *
 * Cycle: the fixture holds the watch - clamp solenoid on, wait machine.clamp_ms, fix solenoid on, wait
 * machine.fix_ms (user's two solenoids, 2026-12-05; the order is ours) - then for every enabled point in
 * recipe order:
 *   Impact to safe -> X and A to the point -> settle -> Impact to standby (approach_mm before the
 *   taught Start) -> settle, tare -> press at measuring speed from standby to End (stroke_mm past
 *   Start) -> dwell at End -> release to standby at measuring speed -> [next press of the same point
 *   from there]
 *
 * Judgement (user, 2026-12-04): the force at each of the INSPECT_CHECKS positions, given from the
 * taught Start (not from where the probe touched), must lie in that position's own range. Two ways,
 * per point:
 *   press.stop = 0  one move to End; the forces are read from the press trace in passing;
 *   press.stop = 1  Impact stops at each position, waits stop_ms, and the force is the average of the
 *                   next INSPECT_STOP_READ_MS; then it goes on to the next one and to End.
 * A point out of range is NG and the cycle goes on with the next one; so does a button that was never
 * touched (contact_gf not reached by End: NG). With several presses the first NG one is kept.
 * The cycle is NG if any point is. A point with a check whose limits are not set is only measured.
 * Force above limit_gf is not a judgement: it still stops the cycle with an error.
 * then Impact to safe and X/A to the load position, fix off, clamp off. After a stop or an error the
 * watch stays held until inspect_seq_hold(false).
 *
 * Measuring (inspect_seq_set_trace): during the press and the dwell every load-cell sample is kept
 * with the Impact position at its time (interpolated between the steps). When the dwell ends the
 * trace is smoothed with a centred Savitzky-Golay filter (no lag, peaks kept) and the contact,
 * travel, peak and press curve are taken from it. Without a trace (no buffer, no samples, buffer
 * full) they stay those seen step by step on the filtered force.
 *
 * Emergency stop (inspect_seq_emergency): the axes halt, no recovery move, then ERROR with
 * INSPECT_ERR_EMERGENCY; the caller switches the servos off and refuses runs until it is released.
 *
 * Rules the sequence keeps:
 *   - every change of point starts with Impact back at safe (also a go-to, even to the point X and
 *     A already stand on), and X and A are only commanded while Impact stands there;
 *   - Impact only leaves safe while X and A stand at the point, and they are watched while the
 *     probe is on the button;
 *   - the force is watched in every state after the first tare: collision_gf during the moves,
 *     the point's limit_gf while searching and pressing;
 *   - every step has a time-out;
 *   - after an error the axes are stopped and, if they can still move, Impact goes back to safe.
 *     The sequence then waits in ERROR for inspect_seq_reset().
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
} inspect_axis_in_t;

/** One load-cell sample, unfiltered. */
typedef struct {
    uint32_t t_us;  /*!< When it was taken, us (same clock as inspect_in_t.t_us, wraps) */
    float gf;       /*!< Force since the last tare */
} inspect_sample_t;

typedef struct {
    bool bus_ok;    /*!< EtherCAT in OP with good working counters */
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
} inspect_run_t;

typedef enum {
    INSPECT_ST_IDLE,
    INSPECT_ST_ERROR,          /*!< Stopped by an error, waits for a reset */
    INSPECT_ST_PREPARE,        /*!< Clearing old axis errors, servo on (homing) */
    INSPECT_ST_CLAMP,          /*!< Cycle: clamp on, wait machine.clamp_ms */
    INSPECT_ST_FIX,            /*!< Fix on, wait machine.fix_ms */
    INSPECT_ST_HOME_IMPACT,
    INSPECT_ST_HOME_IMPACT_SAFE,
    INSPECT_ST_HOME_XA,
    INSPECT_ST_HOME_LOAD,
    INSPECT_ST_FIRST_TARE,     /*!< Zero the force before anything moves */
    INSPECT_ST_RETRACT,        /*!< Impact to safe */
    INSPECT_ST_MOVE_XA,
    INSPECT_ST_XA_SETTLE,
    INSPECT_ST_APPROACH,       /*!< Impact to standby */
    INSPECT_ST_TARE,           /*!< Settle at standby, then zero the force */
    INSPECT_ST_PRESS,          /*!< Standby to End at measuring speed (or to the next check position) */
    INSPECT_ST_CHECK,          /*!< press.stop: standing at a check position, reading the force */
    INSPECT_ST_DWELL,          /*!< Hold at End */
    INSPECT_ST_RELEASE,        /*!< End back to standby at measuring speed */
    INSPECT_ST_END_RETRACT,
    INSPECT_ST_UNLOAD,         /*!< X and A to the load position */
    INSPECT_ST_UNFIX,          /*!< Cycle: fix off, wait machine.fix_ms */
    INSPECT_ST_UNCLAMP,        /*!< Clamp off, wait machine.clamp_ms */
    INSPECT_ST_STOPPING,       /*!< Stop asked or an error: waiting for the axes to stand */
    INSPECT_ST_RECOVER,        /*!< Impact back to safe after a stop or an error */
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
    INSPECT_ERR_COMMAND,      /*!< Command queue full */
    INSPECT_ERR_TIMEOUT,
    INSPECT_ERR_INTERRUPTED,  /*!< An axis stopped away from its target */
    INSPECT_ERR_RECIPE,       /*!< Recipe or machine setup not valid (text in inspect_recipe_check) */
    INSPECT_ERR_SCALE,        /*!< Impact axis has no mm scale */
    INSPECT_ERR_NO_FORCE,     /*!< No load cell reading */
    INSPECT_ERR_COLLISION,    /*!< Force on the probe during a move */
    INSPECT_ERR_NO_CONTACT,   /*!< Not raised since 2026-12-04: no contact by End is an NG point */
    INSPECT_ERR_OVERLOAD,     /*!< Force above the point's limit */
    INSPECT_ERR_XA_MOVED,     /*!< X or A left the point while the probe was on the button */
    INSPECT_ERR_BUSY,         /*!< A run was asked while another runs or an error waits for reset */
    INSPECT_ERR_EMERGENCY,    /*!< Emergency stop pressed */
    INSPECT_ERR_NO_CODE,      /*!< A QR code is required and none was scanned (inspect_run only) */
    INSPECT_ERR_NO_WATCH,     /*!< The sensor sees no watch in the fixture (inspect_run only) */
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
    INSPECT_V_MEASURED,   /*!< Measured and nothing out of range, but not every limit is set */
} inspect_verdict_t;

#define INSPECT_STOP_READ_MS 20 /*!< Force average at a stop: one period of 50 Hz */

/** Result of the last press of a point (chk_*: of the first NG press, if there was one). */
typedef struct {
    uint8_t status;      /*!< inspect_res_status_t */
    uint8_t presses;     /*!< Presses done */
    uint8_t verdict;     /*!< inspect_verdict_t */
    bool no_contact;     /*!< The contact force was not reached by End */
    uint8_t chk_have;    /*!< Bit per check: chk_gf is measured */
    uint8_t chk_bad;     /*!< Bit per check: out of its range (or not measured although limits are set) */
    uint8_t reserved[2];
    float chk_gf[INSPECT_CHECKS]; /*!< Force at the check positions */
    float chk_mm[INSPECT_CHECKS]; /*!< Where it was taken, from Start (a stop: the actual position) */
    int32_t contact_pos; /*!< Impact position where the contact force was reached */
    float contact_mm;    /*!< Contact minus the taught Start, + = deeper (the button sits lower) */
    float travel_mm;     /*!< Contact to End */
    float peak_gf;       /*!< Highest force of the press */
} inspect_result_t;

#define INSPECT_CURVE_BINS 128

/**
 * Force against the Impact position for the last press of a point. The bins are equally spaced
 * from the standby (bin 0) to End (bin INSPECT_CURVE_BINS - 1); NAN: no sample in that bin.
 */
typedef struct {
    float x0_mm;         /*!< Bin 0 relative to Start, mm (negative: the approach) */
    float x1_mm;         /*!< Last bin relative to Start, mm (the stroke) */
    float press[INSPECT_CURVE_BINS];   /*!< Highest force in the bin on the way to End (from the
                                            smoothed trace once the press is analysed) */
    float release[INSPECT_CURVE_BINS]; /*!< Force in the bin on the way back */
    uint32_t seq;        /*!< Changes with every sample (redraw when it changes) */
} inspect_curve_t;

typedef struct {
    uint8_t state;       /*!< inspect_state_t */
    uint8_t run;         /*!< inspect_run_t of the running or last run */
    uint8_t error;       /*!< inspect_err_t of the last run */
    int8_t err_axis;     /*!< Role the error is about, or -1 */
    uint8_t axis_error;  /*!< Axis layer error behind INSPECT_ERR_AXIS_ERROR */
    int8_t point;        /*!< Point being worked on, or -1 */
    uint8_t press;       /*!< Press of that point, from 1 */
    bool busy;           /*!< A run is in progress */
    bool done;           /*!< The last run reached its end */
    bool clamp;          /*!< Clamp solenoid wanted on (the caller drives the output) */
    bool fix;            /*!< Fix solenoid wanted on */
    uint8_t verdict;     /*!< inspect_verdict_t of the last run, if it was a finished cycle */
    uint32_t cycles;     /*!< Completed measuring cycles */
    uint32_t n_ok;       /*!< Cycles over all points that ended OK / NG, since start-up */
    uint32_t n_ng;
    uint32_t run_ms;     /*!< Duration of the running or last run */
    inspect_result_t res[INSPECT_MAX_POINTS];
} inspect_status_t;

typedef struct {
    uint8_t run;         /*!< inspect_run_t */
    int8_t point;        /*!< CYCLE/DRY: -1 = every enabled point, else that point only.
                              GOTO: the point, or -1 = the load position */
    bool standby;        /*!< GOTO: also bring Impact to the point's standby (approach_mm before Start) */
} inspect_request_t;

/* ---- The sequence ---- */

/** A point of the press trace: one load-cell sample. */
typedef struct {
    int32_t pos;    /*!< Impact position at the sample, units */
    float gf;       /*!< Force as sampled */
    float sm;       /*!< Smoothed (filled by the analysis) */
} inspect_trace_pt_t;

/** Half width of the Savitzky-Golay smoothing (quadratic), samples: 7 = 15 samples, 15 ms at
 *  1000 SPS, 12 um at 0.8 mm/s. White noise drops to 0.39 of a sample's. */
#define INSPECT_TRACE_HALF 7

typedef struct {
    bool active;
    int32_t target;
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
    bool entered;        /*!< Entry action of the state done */
    bool stop_req;
    bool tared;          /*!< The force was zeroed in this run: the collision check is live */
    bool sent_tare;
    bool recover;        /*!< After STOPPING: bring Impact back to safe */
    uint8_t pending_err; /*!< Error to report once the axes stand and the recovery ended */
    int8_t pending_axis;
    uint8_t pending_axis_error;
    bool contact;        /*!< The contact force was reached in this press */
    int32_t contact_pos;
    float peak_gf;
    bool press_on;       /*!< The press has begun (PRESS is entered again after every stop) */
    uint8_t leg;         /*!< press.stop: check position Impact goes to; INSPECT_CHECKS: End */
    uint8_t ck_have;     /*!< Checks of the press in progress: as in inspect_result_t */
    float ck_gf[INSPECT_CHECKS];
    float ck_mm[INSPECT_CHECKS];
    double ck_sum;       /*!< Average at a stop */
    uint32_t ck_n;
    int32_t curve_from;  /*!< Impact position of bin 0 (standby) and of the last bin (End) */
    int32_t curve_to;
    inspect_curve_t curve[INSPECT_MAX_POINTS]; /*!< Cleared when a cycle starts */
    inspect_trace_pt_t *trace; /*!< inspect_seq_set_trace(); NULL: none */
    uint32_t trace_cap;
    uint32_t trace_n;
    bool trace_on;       /*!< Recording the press in progress */
    bool trace_full;     /*!< More samples than trace_cap: the trace is not used */
    uint32_t tr_t;       /*!< Time and Impact position of the last step, for the interpolation */
    int32_t tr_pos;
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

/** Hold (clamp and fix on) or release the watch by hand. @return false while a run is in progress */
bool inspect_seq_hold(inspect_seq_t *s, bool on);

/** Leave ERROR (also clears the errors and drive faults of the three axes). */
void inspect_seq_reset(inspect_seq_t *s, const inspect_in_t *in);

void inspect_seq_step(inspect_seq_t *s, const inspect_in_t *in, uint32_t now_ms);

const char *inspect_state_text(uint8_t state);
const char *inspect_err_text(uint8_t err);
const char *inspect_run_text(uint8_t run);
const char *inspect_verdict_text(uint8_t verdict); /*!< "" for none */
const char *inspect_axis_role_text(int role);

#ifdef __cplusplus
}
#endif
