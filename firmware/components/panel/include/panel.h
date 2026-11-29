/*
 * Operator panel of the watch button machine on GPIOs of header P6 (pins in board_pins.h):
 * START 1 and START 2 (two-hand start), STOP, EMG STOP, the lamps of the three buttons and the
 * vacuum solenoid (console 'mio'). A task on core 0 reads the buttons every 10 ms and drives the
 * outputs from the state of the inspection sequence (inspect.h):
 *
 *   START 1 + START 2  both pressed within 0.5 s of each other, after both were released: start a
 *                      cycle. Holding one and pressing the other later does nothing.
 *   STOP (NC)          opened: stop the run; when nothing runs, release the vacuum.
 *   EMG STOP (NC)      opened: inspect_emergency(true) (quick stop, servos off, runs refused);
 *                      closed again: inspect_emergency(false), then Reset and ORG on the HMI.
 *   START lamps        on while a cycle runs, blinking slowly when the machine is ready to start.
 *   STOP lamp          on while nothing runs, blinking fast on an error or the emergency stop.
 *   VACUUM             follows the sequence (on through the cycle, off at its end) and STOP.
 *
 * NC inputs read as pressed when not wired: on the bench, link GPIO26 and GPIO27 to GND, or the
 * machine stays in emergency stop.
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PANEL_IN_START1,
    PANEL_IN_START2,
    PANEL_IN_STOP,
    PANEL_IN_EMG,
    PANEL_IN_COUNT,
} panel_in_t;

typedef enum {
    PANEL_OUT_START1_LAMP,
    PANEL_OUT_START2_LAMP,
    PANEL_OUT_STOP_LAMP,
    PANEL_OUT_VACUUM,
    PANEL_OUT_COUNT,
} panel_out_t;

typedef struct {
    bool active[PANEL_IN_COUNT]; /*!< Debounced: the button pressed / the NC contact open */
    bool closed[PANEL_IN_COUNT]; /*!< Debounced contact state: pin at GND (the optocoupler conducts) */
    bool out[PANEL_OUT_COUNT];   /*!< Level written to each output */
    bool force;                  /*!< Outputs forced from the IO monitor */
} panel_status_t;

/** GPIO and header P6 pin of an input or output; nc: the input is a normally closed contact. */
typedef struct {
    int gpio;
    int pin;
    bool nc;
} panel_io_info_t;

/** Set up the GPIOs (outputs off) and start the task. Call after inspect_start(). */
esp_err_t panel_start(void);

void panel_status(panel_status_t *out);

/** Every lamp on for `ms` (wiring check); the vacuum is not touched. */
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
