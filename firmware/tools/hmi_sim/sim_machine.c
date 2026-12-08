/*
 * HMI simulator: the machine as the pages see it. The bench bus of 2026-10-11 (7x L5N,
 * 2x CL3B-EC507, one R1EC with 2x SC-3200-1 + SC-0032-N-1) in OP, AX1 enabled and homed, a few
 * alarms. Catalog, topology rules, parameters and alarms are the firmware's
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

/* ---- EtherCAT ---- */

#define VENDOR_LEADSHINE 0x00004321u
#define PRODUCT_L5N      0x000000F0u
#define PRODUCT_CL3B     0x00000800u
#define PRODUCT_R1EC     0x61400015u

static const uint32_t s_rack[] = {0x71101045u, 0x71101045u, 0x71101405u};
static ecat_topology_t s_topo;

static void topo_build(void)
{
    ecat_topology_t *t = &s_topo;
    memset(t, 0, sizeof(*t));
    for (int i = 0; i < 10; i++) {
        ecat_topo_slave_t *s = &t->slave[i];
        s->position = (uint16_t)(i + 1);
        s->vendor = VENDOR_LEADSHINE;
        s->product = i < 7 ? PRODUCT_L5N : i < 9 ? PRODUCT_CL3B : PRODUCT_R1EC;
        s->revision = i < 9 ? 1 : 0x22092010u;
        s->kind = i < 7 ? ECAT_KIND_SERVO : i < 9 ? ECAT_KIND_STEPPER : ECAT_KIND_COUPLER;
        s->rack = i < 9 ? ECAT_TOPO_NO_RACK : 0;
    }
    t->n_slaves = 10;
    t->n_racks = 1;
    t->rack[0].n_modules = 3;
    memcpy(t->rack[0].ident, s_rack, sizeof(s_rack));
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

/* ---- Axes: AX1 and AX2 servo on ---- */

static const int32_t s_pos[2] = {-154220, -28790}; /* AX1, AX2 */

void ecat_axes_read(ecat_axes_status_t *out)
{
    memset(out, 0, sizeof(*out));
    out->in_op = true;
    out->bus_ok = true;
    out->n_axes = 9;
    for (int i = 0; i < 9; i++) {
        ecat_axis_status_t *a = &out->axis[i];
        const bool on = i < 2;
        strlcpy(a->name, s_topo.slave[i].name, sizeof(a->name));
        a->slave = (uint16_t)(i + 1);
        a->kind = s_topo.slave[i].kind;
        a->available = true;
        a->enabled = on;
        a->homed = i == 0;
        a->cia_state = on ? ECAT_CIA_OP_ENABLED : ECAT_CIA_READY;
        a->job = ECAT_JOB_IDLE;
        a->mode_display = 1;
        a->statusword = on ? 0x1637 : 0x0631;
        a->controlword = on ? 0x000F : 0x0006;
        a->position = on ? s_pos[i] : (int32_t)(i * 125430 - 154220);
        a->units_per_rev = 10000;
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
    (void)cmd;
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
            it->value = it->index == 0x6092 && it->sub == 1 ? 10000 : 1000;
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
    *out = (hmi_bus_status_t){.state = HMI_BUS_OP, .slaves = 10, .cycle_us = 1000, .jitter_us = 1,
                              .rtt_avg_us = 125, .rtt_max_us = 141};
    return true;
}

/* ---- Start-up ---- */

void sim_fake_init(void)
{
    static const machine_alarm_spec_t a101 = {
        "A101", MACHINE_ALARM_ERROR, "Servo AX1 drive fault", "Slave 1 \xC2\xB7 AX1 \xC2\xB7 drive error 0x821B",
        "The drive reports error 0x821B (vendor code 0x081B).", "Remove the cause, then press Reset."};
    static const machine_alarm_spec_t a108 = {
        "A108", MACHINE_ALARM_ERROR, "Servo AX8 drive fault", "Slave 8 \xC2\xB7 AX8 \xC2\xB7 drive error 0x821B",
        "The drive reports error 0x821B.", "Remove the cause, then press Reset."};
    static const machine_alarm_spec_t w001 = {"W001", MACHINE_ALARM_WARNING, "Clock not set", "RTC RX8025T",
                                              "The RTC lost its time (backup cell empty or removed).",
                                              "Set the clock in Settings \xE2\x80\xBA Results and USB."};
    topo_build();
    machine_alarm_init();
    machine_alarm_update(&a101, true);
    machine_alarm_update(&a108, true);
    machine_alarm_update(&w001, true);
}
