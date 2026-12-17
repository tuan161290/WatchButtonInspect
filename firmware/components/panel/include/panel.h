/*
 * Operator panel of the watch button machine on the IO board (an STM32F100C8T6 board, firmware in
 * stm32/io_board; channels in board_pins.h, given by the user on 2026-12-05): START left and right
 * (two-hand start), STOP, RESET, EMG STOP, the watch sensor; lamps, buzzer and the two solenoids of
 * the fixture (console 'mio').
 *
 * A task on core 1 (CONFIG_PANEL_TASK_CORE; on core 0 until 2026-12-15, where the screen's redraws could
 * hold it off past the board's watchdog) talks to the board every 10 ms as Modbus RTU master on UART1:
 * one FC 23 request writes the outputs and reads the inputs (mb_master.h). It debounces the inputs and drives the
 * outputs from the state of the inspection sequence (inspect.h):
 *
 *   START left + right  both pressed within 0.5 s of each other, after both were released: start a
 *                       cycle. Holding one and pressing the other later does nothing.
 *   STOP                stop the run; when nothing runs, release the watch (fix and clamp off).
 *   RESET               clear an error, as Reset on the Main page; silences the buzzer.
 *   EMG STOP (NC)       opened: inspect_emergency(true) (quick stop, servos off, runs refused);
 *                       closed again: inspect_emergency(false), then Reset and ORG.
 *   WATCH               no cycle starts without a watch in the fixture (switchable, panel_cfg_t).
 *   OK / NG lamp        result of the last cycle, until the next run starts.
 *   START lamp          on while a cycle runs, off otherwise (no "ready" blinking: user, 2026-12-06).
 *   STOP lamp           on while nothing runs, blinking fast on an error or the emergency stop.
 *   RESET lamp          blinking fast when an error waits for Reset (not while EMG STOP is open).
 *   BUZZER              OK: one short beep; NG: three beeps; error: beeps for 5 s or until RESET/STOP.
 *   CLAMP, FIX          follow the sequence (inspect_seq.h) and STOP.
 *
 * IO board lost (CONFIG_PANEL_IOB_FAIL_LIMIT requests in a row without a valid reply): every input
 * reads as open, so EMG STOP and STOP are active: the machine is in emergency stop until the board
 * answers again (alarm M201). The board switches its outputs off by itself after
 * CONFIG_PANEL_IOB_WDT_MS without requests.
 *
 * An NC input reads as pressed when not wired: on the bench, wire 24 V to IN0 (EMG STOP) and, if STOP
 * is set to NC, to IN10, or the machine stays stopped.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { /* in the order of the channels */
    PANEL_IN_EMG,
    PANEL_IN_START_L,
    PANEL_IN_START_R,
    PANEL_IN_STOP,
    PANEL_IN_RESET,
    PANEL_IN_WATCH,
    PANEL_IN_COUNT,
} panel_in_t;

typedef enum {
    PANEL_OUT_OK,
    PANEL_OUT_NG,
    PANEL_OUT_START_LAMP,
    PANEL_OUT_STOP_LAMP,
    PANEL_OUT_RESET_LAMP,
    PANEL_OUT_BUZZER,
    PANEL_OUT_CLAMP,
    PANEL_OUT_FIX,
    PANEL_OUT_COUNT,
} panel_out_t;

/** Stored settings of the panel. */
typedef struct {
    bool stop_nc;    /*!< STOP is a normally closed contact (default: a broken wire stops the machine) */
    bool use_watch;  /*!< No cycle without a watch on the sensor (default) */
    bool buzzer;     /*!< Default on */
} panel_cfg_t;

typedef struct {
    bool active[PANEL_IN_COUNT]; /*!< Debounced: the button pressed / the NC contact open */
    bool closed[PANEL_IN_COUNT]; /*!< Debounced contact state: pin at GND (the optocoupler conducts) */
    bool out[PANEL_OUT_COUNT];   /*!< Level written to each output */
    bool force;                  /*!< Outputs forced from the IO monitor */
    bool link_ok;                /*!< The IO board answers */
} panel_status_t;

/** IO board channel (terminal INn / OUTn) of an input or output; nc: normally closed contact. */
typedef struct {
    int ch;
    bool nc;
} panel_io_info_t;

/** Link to the IO board. */
typedef struct {
    bool ok;               /*!< Valid replies coming (not lost) */
    uint16_t inputs;       /*!< IN0..IN15 of the last valid reply, bit n = INn on */
    uint16_t outputs;      /*!< OUT0..OUT15 written by the last request */
    uint16_t version;      /*!< Board registers of the last valid reply: firmware 0xMMmm */
    uint16_t wdt_trips;    /*!<   times its watchdog switched the outputs off */
    uint16_t frames;       /*!<   valid requests it received (wraps) */
    uint16_t errors;       /*!<   frames it dropped (bad CRC) */
    uint32_t requests;     /*!< This side: requests sent */
    uint32_t failures;     /*!<   requests without a valid reply */
    uint32_t losses;       /*!<   times the board was declared lost */
    uint32_t gap_max_us;   /*!<   longest time between the ends of two requests, us, since the last 'mio' */
    uint32_t gaps_late;    /*!<   times that time passed 60 ms (each one logged), since start-up */
    const char *last_error; /*!< Static text of the last failure, "" if none */
} panel_link_t;

/** Set up UART1 and start the task. Call after inspect_start(). */
esp_err_t panel_start(void);

void panel_status(panel_status_t *out);
void panel_link(panel_link_t *out);

void panel_cfg_get(panel_cfg_t *out);
/** Set and store. ESP_ERR_INVALID_STATE while a run is in progress. */
esp_err_t panel_cfg_set(const panel_cfg_t *cfg);

/** Why the START buttons last started nothing (the user, 2026-12-14: the HMI says what is missing). */
typedef enum {
    PANEL_REFUSED_NONE,
    PANEL_REFUSED_TWO_HAND, /*!< the two START buttons not pressed together */
    PANEL_REFUSED_STOP,     /*!< STOP or EMG STOP active */
    PANEL_REFUSED_FORCED,   /*!< outputs forced from the IO monitor */
    PANEL_REFUSED_RUN,      /*!< inspect_run() refused the cycle: `err`, `why` */
} panel_refused_t;

typedef struct {
    uint32_t seq; /*!< counts the refusals since start-up, 0: none */
    uint8_t kind; /*!< panel_refused_t */
    uint8_t err;  /*!< inspect_err_t of PANEL_REFUSED_RUN */
    char why[96]; /*!< inspect_run()'s detail, "" if none */
} panel_refusal_t;

/** The last start the START buttons refused. */
void panel_last_refusal(panel_refusal_t *out);

/** Every lamp on for `ms` (wiring check); buzzer and solenoids are not touched. */
void panel_lamp_test(unsigned ms);

/**
 * Force mode for wiring checks (IO monitor): the outputs keep their level and then follow
 * panel_force_set() instead of the machine, and the START buttons start nothing. Refused while a
 * run is in progress (ESP_ERR_INVALID_STATE); ends by itself if a run starts anyway (console).
 * Switched off, the outputs go back to the machine at once.
 */
esp_err_t panel_force_mode(bool on);
/** Set a forced output. ESP_ERR_INVALID_STATE when force mode is off. */
esp_err_t panel_force_set(panel_out_t o, bool on);

const char *panel_in_name(panel_in_t i);
const char *panel_out_name(panel_out_t o);
panel_io_info_t panel_in_info(panel_in_t i);
panel_io_info_t panel_out_info(panel_out_t o);

#ifdef __cplusplus
}
#endif
