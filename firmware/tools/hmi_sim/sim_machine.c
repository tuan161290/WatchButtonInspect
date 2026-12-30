/*
 * HMI simulator: the machine as the pages see it. Two servos in OP (phone button
 * machine, user 2026-12-27): AX1 = X, the press, and AX2 = Y, along the phone; a few alarms. Catalog, topology rules, parameters and alarms are the firmware's
 * own code (sim_build.py REAL); the machine store keeps values in RAM.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "lvgl.h"
#include "ecat_axis.h"
#include "ecat_busview.h"
#include "ecat_catalog.h"
#include "ecat_drive.h"
#include "ecat_sdo_service.h"
#include "hmi.h"
#include "machine_alarm.h"
#include "machine_clock.h"
#include "machine_params.h"
#include "machine_store.h"

/* ---- Machine store: RAM only ---- */

#define STORE_KEYS 32

static struct {
    char key[16];
    void *data;
    size_t len;
} s_store[STORE_KEYS];

esp_err_t machine_store_load(const char *key, void *buf, size_t len)
{
    for (int i = 0; i < STORE_KEYS; i++) {
        if (s_store[i].data && strcmp(s_store[i].key, key) == 0) {
            if (s_store[i].len != len) {
                return ESP_ERR_INVALID_SIZE;
            }
            memcpy(buf, s_store[i].data, len);
            return ESP_OK;
        }
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t machine_store_save(const char *key, const void *buf, size_t len)
{
    int slot = -1;
    for (int i = 0; i < STORE_KEYS; i++) {
        if (s_store[i].data && strcmp(s_store[i].key, key) == 0) {
            free(s_store[i].data);
            s_store[i].data = NULL;
        }
        if (s_store[i].data == NULL && slot < 0) {
            slot = i;
        }
    }
    if (slot < 0) {
        return ESP_ERR_NO_MEM;
    }
    strlcpy(s_store[slot].key, key, sizeof(s_store[slot].key));
    s_store[slot].data = malloc(len);
    memcpy(s_store[slot].data, buf, len);
    s_store[slot].len = len;
    return ESP_OK;
}

bool machine_store_pending(void)
{
    return false;
}

void machine_store_info(machine_store_info_t *out)
{
    int keys = 0;
    uint32_t used = 64;
    for (int i = 0; i < STORE_KEYS; i++) {
        if (s_store[i].data) {
            keys++;
            used += (uint32_t)(36 + (s_store[i].len + 15) / 16 * 16);
        }
    }
    *out = (machine_store_info_t){.ok = true, .used = used, .size = 256 * 1024, .keys = (uint8_t)keys};
}

bool machine_store_key_pending(const char *key)
{
    (void)key;
    return false;
}

/* ---- Clock ---- */

bool machine_clock_valid(void)
{
    return getenv("SIM_CLOCK_UNSET") == NULL; /* SIM_CLOCK_UNSET: the RTC lost its time (W001) */
}

esp_err_t machine_clock_set_local(const struct tm *local)
{
    (void)local;
    return ESP_OK;
}

bool machine_clock_last(struct tm *local)
{
    *local = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 28, .tm_hour = 17, .tm_min = 5};
    return true;
}

/* ---- EtherCAT ---- */

#define VENDOR_LEADSHINE 0x00004321u
#define PRODUCT_L5N      0x000000F0u
#define SIM_AXES         2
#define SIM_X_UNITS      11214 /* where X and Y stand, as sim_inspect.c says too (P5, pressing) */
#define SIM_Y_UNITS      38500

static ecat_topology_t s_topo;

static void topo_build(void)
{
    ecat_topology_t *t = &s_topo;
    memset(t, 0, sizeof(*t));
    for (int i = 0; i < SIM_AXES; i++) {
        ecat_topo_slave_t *s = &t->slave[i];
        s->position = (uint16_t)(i + 1);
        s->vendor = VENDOR_LEADSHINE;
        s->product = PRODUCT_L5N;
        s->revision = 1;
        s->kind = ECAT_KIND_SERVO;
        s->rack = ECAT_TOPO_NO_RACK;
    }
    t->n_slaves = SIM_AXES;
    ecat_topology_assign_names(t, NULL, NULL);
}

uint32_t ecat_busview_gen(void)
{
    return 1;
}

void ecat_busview_read(ecat_busview_t *out)
{
    memset(out, 0, sizeof(*out));
    out->gen = 1;
    out->scan_gen = 1;
    out->phase = ECAT_BUS_PHASE_OP;
    out->have_saved = true;
    out->cmp_valid = true;
    out->meta.saved_at = (int64_t)time(NULL) - 3 * 3600;
    strlcpy(out->meta.saved_by, "HMI", sizeof(out->meta.saved_by));
    out->saved = s_topo;
    out->bus = s_topo;
    ecat_topology_compare(&out->saved, &out->bus, &out->cmp);
}

/* ---- Axes: both servos on; SIM_FAULT=1: AX1 in fault ---- */

static struct {
    bool init, off, fault;
} s_drv[SIM_AXES];

static const int32_t s_pos[SIM_AXES] = {SIM_X_UNITS, SIM_Y_UNITS}; /* as inspect_view() */

void ecat_axes_read(ecat_axes_status_t *out)
{
    memset(out, 0, sizeof(*out));
    if (getenv("SIM_NOBUS")) {
        return;
    }
    out->in_op = true;
    out->bus_ok = true;
    out->n_axes = SIM_AXES;
    if (!s_drv[0].init) {
        s_drv[0].init = true;
        s_drv[0].fault = getenv("SIM_FAULT") != NULL;
        s_drv[0].off = s_drv[1].off = getenv("SIM_OFF") != NULL;
    }
    for (int i = 0; i < SIM_AXES; i++) {
        ecat_axis_status_t *a = &out->axis[i];
        strlcpy(a->name, s_topo.slave[i].name, sizeof(a->name));
        a->slave = (uint16_t)(i + 1);
        a->kind = s_topo.slave[i].kind;
        a->available = true;
        a->enabled = !s_drv[i].off && !s_drv[i].fault;
        a->homed = getenv("SIM_UNHOMED") == NULL;
        a->cia_state = s_drv[i].fault ? ECAT_CIA_FAULT : a->enabled ? ECAT_CIA_OP_ENABLED : ECAT_CIA_READY;
        a->error = s_drv[i].fault ? ECAT_AXERR_FAULT : ECAT_AXERR_NONE;
        a->error_code = s_drv[i].fault ? 0x821B : 0;
        a->job = ECAT_JOB_IDLE;
        a->mode_display = 1;
        a->statusword = 0x1637;
        a->controlword = 0x000F;
        a->position = s_pos[i];
        a->units_per_rev = 10000;
        const char *di = getenv(i ? "SIM_DI2" : "SIM_DI1"); /* 0x60FD */
        a->digital_inputs = di ? strtoul(di, NULL, 0) : 0x03000000;
        a->home_method = 23;
        a->home_method_valid = true;
    }
}

const char *ecat_axis_error_text(uint8_t err)
{
    static const char *const t[] = {"No error",     "Not available",          "EtherCAT errors",
                                    "Drive fault",  "Enable timed out",       "Servo is off",
                                    "Busy",         "Mode change timed out",  "Set-point not acknowledged",
                                    "Homing error", "Homing timed out",       "Reset failed",
                                    "Jog dead-man time-out", "Left Operation enabled"};
    return err < sizeof(t) / sizeof(t[0]) ? t[err] : "?";
}

const char *ecat_cia_state_text(uint8_t state)
{
    static const char *const t[] = {"Not ready",         "Switch on disabled", "Ready to switch on", "Switched on",
                                    "Operation enabled", "Quick stop",         "Fault reaction",     "Fault"};
    return state < 8 ? t[state] : "?";
}

const char *ecat_axis_job_text(uint8_t job)
{
    static const char *const t[] = {"Idle",     "Enabling", "Resetting",  "Moving",       "Jogging",
                                    "Homing",   "Stopping", "Quick stop"};
    return job < 8 ? t[job] : "?";
}

bool ecat_axis_command(const ecat_axis_cmd_t *cmd)
{
    if (cmd->axis < SIM_AXES && cmd->code != ECAT_AXIS_SET_SCALE) {
        const char *t = cmd->code == ECAT_AXIS_ENABLE    ? "ENABLE"
                        : cmd->code == ECAT_AXIS_DISABLE ? "DISABLE"
                        : cmd->code == ECAT_AXIS_RESET   ? "RESET"
                        : cmd->code == ECAT_AXIS_HOME    ? "HOME"
                        : cmd->code == ECAT_AXIS_STOP    ? "STOP"
                                                         : "MOVE";
        fprintf(stderr, "axis %d: %s\n", cmd->axis + 1, t);
        s_drv[cmd->axis].off = cmd->code == ECAT_AXIS_DISABLE || (cmd->code != ECAT_AXIS_ENABLE && s_drv[cmd->axis].off) ||
                               (cmd->code == ECAT_AXIS_RESET && s_drv[cmd->axis].fault);
        s_drv[cmd->axis].fault = s_drv[cmd->axis].fault && cmd->code != ECAT_AXIS_RESET;
    }
    return true;
}

uint32_t ecat_drive_units_per_rev(const ecat_drive_info_t *d)
{
    (void)d;
    return 10000;
}

static ecat_sdo_job_t s_job;

bool ecat_sdo_submit(const ecat_sdo_job_t *job, uint32_t *ticket)
{
    s_job = *job;
    for (int i = 0; i < s_job.n; i++) {
        ecat_sdo_item_t *it = &s_job.item[i];
        it->ok = true;
        if (!it->write) {
            static const int32_t din[] = {0, 23, 24, 22, 1, 2, 25};
            it->value = it->index == 0x6092 && it->sub == 1 ? 10000
                        : it->index == 0x2152               ? din[it->sub]
                        : it->index == 0x6098               ? (s_job.slave == 1 ? 17 : 27)
                                                            : 1000;
        }
    }
    *ticket = 1;
    return true;
}

ecat_sdo_state_t ecat_sdo_poll(uint32_t ticket, ecat_sdo_job_t *out)
{
    (void)ticket;
    *out = s_job;
    return ECAT_SDO_DONE;
}

bool hmi_bus_request(hmi_bus_req_t req)
{
    (void)req;
    return true;
}

bool hmi_bus_status_read(hmi_bus_status_t *out)
{
    *out = (hmi_bus_status_t){.state = HMI_BUS_OP, .slaves = SIM_AXES, .cycle_us = 1000, .jitter_us = 1,
                              .rtt_avg_us = 125, .rtt_max_us = 141};
    return true;
}

/* ---- Start-up ---- */

void sim_fake_init(void)
{
    /* As app_alarms.c and result.c raise them */
    static const char todo[] = "Look up the code in the drive manual and remove the cause. Then press Reset, then ORG.";
    static const machine_alarm_spec_t a101 = {
        "A101", MACHINE_ALARM_ERROR, "Servo AX1 drive fault", "Device 1 · AX1 · drive error 0x821B",
        "The drive reports error 0x821B (vendor code 0x081B).", todo};
    static const machine_alarm_spec_t a102 = {
        "A102", MACHINE_ALARM_ERROR, "Servo AX2 drive fault", "Device 2 · AX2 · drive error 0x821B",
        "The drive reports error 0x821B (vendor code 0x081B).", todo};
    static const machine_alarm_spec_t w001 = {"W303", MACHINE_ALARM_WARNING, "Clock not set", "Results",
                                              "The clock lost its time while the power was off. "
                                              "The results are saved without date and time.",
                                              "Tap the clock at the top right and set date and time."};
    topo_build();
    for (int i = 0; i < SIM_AXES; i++) { /* 10 mm a turn: 1000 units a mm */
        machine_axis_cfg_t cfg;
        machine_axis_get(s_topo.slave[i].name, &cfg);
        cfg.unit = MACHINE_UNIT_MM;
        cfg.dist_per_rev = 10.0f;
        (void)machine_axis_set(s_topo.slave[i].name, &cfg);
    }
    machine_alarm_init();
    machine_alarm_update(&a101, true);
    machine_alarm_update(&a102, true);
    machine_alarm_update(&w001, true);
}
