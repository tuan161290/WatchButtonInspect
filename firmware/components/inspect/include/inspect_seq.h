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
 *   Impact to safe -> X and A to the point -> settle, X and A exactly on it -> Impact to standby
 *   (approach_mm before the taught Start) -> settle, tare -> press at measuring speed from standby to
 *   End (stroke_mm past Start) -> dwell at End -> release to standby at measuring speed -> [next press
 *   of the same point from there]
 *
 * X and A on the point (user, 2026-12-06: A once stood 3 units short of its angle through a whole press
 * although the drive said it had arrived): in a cycle, after the settle time both should be within
 * XA_EXACT_UNITS of the point before Impact leaves safe. The drives report the move done while the axis
 * still lags (A: 4 to 11 units short), and they creep it on in the next few hundred ms; so the axes get
 * XA_EXACT_WAIT_MS more. A drive may stop correcting a few units short (A: 2 to 4); an axis that is
 * then within XA_NEAR_UNITS (the drives' position window 0x6067) is left there. A move sent to it again
 * would make the drive drop its correction: the axis falls back first, then creeps on again (A from -1
 * to -8, 2026-12-06; from -2 to -7 and from +3 to +8, 2026-12-08: the jerk back the user saw from Ready
 * to P1, which they do not want). Only an axis farther off is sent to the point again, with the settle
 * time and the wait again, at most XA_EXACT_TRIES times (xa_tries); still farther off:
 * INSPECT_ERR_XA_OFF.
 *
 * Judgement (user, 2026-12-06, "a hill"): the force is judged at press.n_zones positions counted from
 * the taught Start (not from where the probe touched): (n+1)/2 on the way in, equally spaced, the last
 * at End, the others at the same positions on the way back (inspect_zone_mm). Impact still presses and
 * releases in one move each; the force of a zone is the average of the load-cell samples within
 * INSPECT_ZONE_WIN_MM of its position on its way (the release for the zones on the way back), and must
 * lie in that zone's own range. A zone Impact never came near (it halted short of End) is not measured,
 * and NG if it has limits. The point is judged when the release ends. A point out of range is NG and
 * the cycle goes on with the next one; so does a button that was never touched (contact_gf not reached
 * by End: NG). With several presses the first NG one is kept. The cycle is NG if any point is. A point
 * with a zone whose limits are not set is only measured. Reaching limit_gf while pressing stops that
 * press as in a Test (below): the point is NG and the cycle goes on with the next one (user,
 * 2026-12-07: P1 on a hard spot must not keep P2 and P3 from being measured). Only 1.5 x limit_gf
 * stops the cycle with an overload error.
 * Options of a press (inspect_recipe.h, 2026-12-07): with stop_gf the press ends where the force reaches
 * it - Impact is told to stop and stands where it stopped, which is the End of that press (dwell there,
 * then the release); the zones it never came to are not measured. With from_contact the zones and End
 * are counted from the contact the step saw (the filtered force reaching contact_gf): the press is sent
 * 2 x stroke_mm past Start and stopped stroke_mm past the contact, or stroke_mm past Start if nothing was
 * touched by then (NG, not touched). The contact of the result comes from the smoothed trace, a few um
 * from the one the zones were placed from.
 * (2026-12-05: equal zones of the way in, each averaged over its distance; 12-04 .. 12-05 the force at
 * three positions, optionally standing at each.)
 * then Impact to safe and X/A to the load position, fix off, clamp off. After a stop or an error the
 * watch stays held until inspect_seq_hold(false).
 *
 * Holding by hand (inspect_seq_hold, for teaching with the watch held; user, 2026-12-06): the same
 * order as the cycle - clamp on, machine.clamp_ms later fix on; released fix off, machine.fix_ms later
 * clamp off. It is done by inspect_seq_step while idle and stays until released (by hand or at the end
 * of a cycle); while it switches no run starts (INSPECT_ERR_BUSY).
 *
 * Test (inspect_request_t.test, the Test button of a chart on the Main page; user, 2026-12-06): a
 * cycle of one point for teaching it. It runs as that point does in a cycle (the watch held first),
 * but at the end only Impact goes back to safe: X and A stay on the point, so the point can be
 * corrected and tested again. Then the watch is released, fix off and clamp off as at the end of a
 * cycle (user, 2026-12-07; until then it stayed held). Reaching limit_gf stops the press instead of an error:
 * Impact halts, backs off to standby at measuring speed (result limit_hit, limit_mm) and the curve
 * stays; only 1.5 x limit_gf is still an overload error. Only that point's result and curve are
 * cleared, and a test is not counted.
 *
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
    uint32_t moves; /*!< Moves the axis layer has started (it counts every move it takes; wraps): a
                         move sent is taken once this differs from its value when it was sent */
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
    INSPECT_ST_PRESS,          /*!< Standby to End at measuring speed */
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
    INSPECT_ERR_COMMAND,      /*!< Command queue full, or the axis layer did not take a move */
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
    INSPECT_ERR_XA_OFF,       /*!< X or A stood more than a few units from the point, also after moves sent again */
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

/** Result of the last press of a point (zone_*: of the first NG press, if there was one). */
typedef struct {
    uint8_t status;      /*!< inspect_res_status_t */
    uint8_t presses;     /*!< Presses done */
    uint8_t verdict;     /*!< inspect_verdict_t */
    bool no_contact;     /*!< The contact force was not reached by End */
    uint8_t n_zones;     /*!< Zones of the press it was measured with ... */
    bool limit_hit;      /*!< limit_gf was reached and the press stopped there (NG) */
    bool stop_hit;       /*!< The press ended at the stop force (press.stop_gf), not at End */
    uint8_t reserved[1];
    float stroke_mm;     /*!< ... and its press distance (the zones lie where inspect_zone_mm says) */
    uint16_t zone_have;  /*!< Bit per zone: zone_gf is measured */
    uint16_t zone_bad;   /*!< Bit per zone: out of its range (or not measured although limits are set) */
    float zone_gf[INSPECT_ZONES_MAX]; /*!< Force at each zone: the average of the samples around it */
    int32_t contact_pos; /*!< Impact position where the contact force was reached */
    float contact_mm;    /*!< Contact minus the taught Start, + = deeper (the button sits lower) */
    float travel_mm;     /*!< Contact to where the press ended (End, or the stop force) */
    float peak_gf;       /*!< Highest force of the press */
    float limit_mm;      /*!< Test, limit_hit: where Impact was, minus the taught Start */
} inspect_result_t;

#define INSPECT_CURVE_BINS 256

/**
 * Force against time for the last press of a point (user, 2026-12-07: the boss wants the force over
 * time). Time 0 is when the press starts from the standby; the curve goes on through the dwell at End
 * and the release back to the standby. Every bin is bin_ms long and holds the average of the load-cell
 * samples in it; NAN: none. A bin is in press[] while Impact goes in or stands at End, in release[]
 * once it backs off. end_ms is the end of the release: expected from the speed until the release
 * starts, then from where it goes, and at least the last sample. zone_ms[] is when Impact passes each
 * zone: expected from the speed, then the average time of the samples that went into the zone.
 * The Main page draws the part around the contact (from the point's Contact force on).
 */
typedef struct {
    float bin_ms;        /*!< Length of one bin, ms */
    float end_ms;        /*!< End of the release (see above), ms */
    float at_end_ms;     /*!< Impact reached End (the dwell starts), ms; NAN: not yet */
    float back_ms;       /*!< Impact starts backing off, ms; NAN: not yet */
    float zone_ms[INSPECT_ZONES_MAX]; /*!< When Impact passes each zone, ms */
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
    int8_t point;        /*!< Point being worked on, or -1 */
    uint8_t press;       /*!< Press of that point, from 1 */
    bool busy;           /*!< A run is in progress */
    bool done;           /*!< The last run reached its end */
    bool clamp;          /*!< Clamp solenoid wanted on (the caller drives the output) */
    bool fix;            /*!< Fix solenoid wanted on */
    bool test;           /*!< The running or last run is a Test of one point (inspect_request_t.test) */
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
                              GOTO: the point, or -1 = the load position */
    bool standby;        /*!< GOTO: also bring Impact to the point's standby (approach_mm before Start) */
    bool test;           /*!< CYCLE of one point (point >= 0): a Test - see the comment at the top */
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
    bool entered;        /*!< Entry action of the state done */
    bool stop_req;
    bool tared;          /*!< The force was zeroed in this run: the collision check is live */
    bool sent_tare;
    bool recover;        /*!< After STOPPING: bring Impact back to safe */
    uint8_t pending_err; /*!< Error to report once the axes stand and the recovery ended */
    int8_t pending_axis;
    uint8_t pending_axis_error;
    uint8_t pending_state; /*!< State the run was in when pending_err happened (the run log) */
    bool contact;        /*!< The contact force was reached in this press */
    int32_t contact_pos;
    float peak_gf;
    bool zn_ready;       /*!< The zones have their positions (from_contact: once the button is touched) */
    uint16_t zn_off;     /*!< Bit per zone: the press ended before it, it is not measured */
    bool press_halt;     /*!< PRESS: Impact was told to stop short of its target (stop force, or End
                              counted from the contact) */
    uint32_t t_halt;
    /* Zones of the press in progress */
    double zn_sum[INSPECT_ZONES_MAX];  /*!< Sum of the samples near the zone on its way, gf */
    uint32_t zn_n[INSPECT_ZONES_MAX];  /*!< How many */
    int32_t zn_pos[INSPECT_ZONES_MAX]; /*!< Impact position of the zone */
    int32_t zn_win;      /*!< A sample counts this close to it, units */
    uint32_t curve_t0;   /*!< inspect_in_t.t_us when the press started: time 0 of the curve */
    uint16_t curve_n[INSPECT_CURVE_BINS]; /*!< Samples averaged into each bin of the press in progress */
    uint8_t curve_back[INSPECT_CURVE_BINS]; /*!< curve_n counts the samples of release[] (else press[]) */
    uint16_t curve_pn[INSPECT_CURVE_BINS]; /*!< Samples averaged into pos[] of each bin */
    double zn_tsum[INSPECT_ZONES_MAX]; /*!< Sum of the times of the samples in the zone, ms */
    inspect_curve_t curve[INSPECT_MAX_POINTS]; /*!< Cleared when a cycle starts */
    inspect_trace_pt_t *trace; /*!< inspect_seq_set_trace(); NULL: none */
    uint32_t trace_cap;
    uint32_t trace_n;
    bool trace_on;       /*!< Recording the press in progress */
    bool trace_full;     /*!< More samples than trace_cap: the trace is not used */
    uint32_t tr_t;       /*!< Time and Impact position of the last step, for the interpolation (also
                              without a trace: the zones need it) */
    int32_t tr_pos;
    /* Hold or release by hand under way (inspect_seq_hold): the second solenoid switches hand_ms
       after hand_t */
    bool halt_first;     /*!< RELEASE: halt Impact before it backs off (Test, limit reached) */
    uint8_t xa_phase;    /*!< XA_SETTLE: 0 settle time, 1 waiting for X and A to be exact, 2 the move
                              sent again runs */
    uint8_t xa_tries;    /*!< XA_SETTLE: how often an axis was sent to the point again */
    uint8_t xa_sent;     /*!< XA_SETTLE: the axes sent the last time, bit (1 << role) */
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

/** Hold (clamp, then fix on) or release (fix, then clamp off) the watch by hand; the waits between
 *  are m->clamp_ms and m->fix_ms, and inspect_seq_step does the second half. @return false while a
 *  run is in progress */
bool inspect_seq_hold(inspect_seq_t *s, bool on, const inspect_machine_t *m);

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
