/*
 * Axis settings of the HMI (machine_params.h).
 *
 * The LVGL task, the console and (later) the machine logic all run on core 0; s_lock keeps the
 * tables consistent between them.
 */

#include <string.h>
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "machine_lock.h"
#include "machine_params.h"
#include "machine_store.h"

static const char *TAG = "machine";

#define AXES_VERSION 3 /* 2: ramp times, max speed and distance per revolution; 3: unit */
#define MAX_AXES     16

static SemaphoreHandle_t s_lock;
static UBaseType_t s_lock_own; /* machine_lock.h */

/* The LVGL task reads these, and the inspection lock's holder too (inspect_run(), at that lock's
 * priority): whoever holds this one runs at the same fixed priority (machine_lock.h, 2026-12-14). */
static void lock(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        configASSERT(s_lock);
    }
    machine_lock_take(s_lock, &s_lock_own);
}

static void unlock(void)
{
    machine_lock_give(s_lock, s_lock_own);
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

/* ---- Axis settings ---- */

typedef struct {
    char name[MACHINE_AXIS_NAME_LEN];
    machine_axis_cfg_t cfg;
} axis_entry_t;

typedef struct {
    uint16_t version;
    uint16_t n;
    axis_entry_t e[MAX_AXES];
} axes_blob_t;

/* Version 2, read once to keep the settings made before the unit existed. */
typedef struct {
    char name[MACHINE_AXIS_NAME_LEN];
    float max_rpm, acc_ms, dec_ms, jog_high_rpm, dist_per_rev;
} axis_entry_v2_t;

typedef struct {
    uint16_t version;
    uint16_t n;
    axis_entry_v2_t e[MAX_AXES];
} axes_blob_v2_t;

static EXT_RAM_BSS_ATTR axes_blob_t s_axes; /* loaded on first use */
static bool s_axes_loaded;

void machine_axis_defaults(machine_axis_cfg_t *out)
{
    out->max_rpm = 1000.0f;
    out->acc_ms = 1000.0f; /* 1000 rpm/s: 300 rpm in 0.3 s */
    out->dec_ms = 1000.0f;
    out->jog_high_rpm = 300.0f;
    out->dist_per_rev = 0.0f;
    out->unit = MACHINE_UNIT_REV;
}

/* Settings of version 2: a Distance/Rev meant mm. @return true if there were any */
static bool axes_load_v2_locked(void)
{
    axes_blob_v2_t *old = heap_caps_malloc(sizeof(*old), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    bool ok = old && machine_store_load("axes", old, sizeof(*old)) == ESP_OK && old->version == 2 &&
              old->n <= MAX_AXES;
    if (ok) {
        memset(&s_axes, 0, sizeof(s_axes));
        s_axes.version = AXES_VERSION;
        s_axes.n = old->n;
        for (int i = 0; i < old->n; i++) {
            const axis_entry_v2_t *o = &old->e[i];
            axis_entry_t *e = &s_axes.e[i];
            memcpy(e->name, o->name, sizeof(e->name));
            e->cfg = (machine_axis_cfg_t){
                .max_rpm = o->max_rpm,
                .acc_ms = o->acc_ms,
                .dec_ms = o->dec_ms,
                .jog_high_rpm = o->jog_high_rpm,
                .dist_per_rev = o->dist_per_rev,
                .unit = o->dist_per_rev > 0.0f ? MACHINE_UNIT_MM : MACHINE_UNIT_REV,
            };
        }
        ESP_LOGI(TAG, "axis settings of %d axes taken over from version 2", old->n);
    }
    heap_caps_free(old);
    return ok;
}

static void axes_load_locked(void)
{
    if (s_axes_loaded) {
        return;
    }
    s_axes_loaded = true;
    if (machine_store_load("axes", &s_axes, sizeof(s_axes)) != ESP_OK || s_axes.version != AXES_VERSION ||
        s_axes.n > MAX_AXES) {
        if (!axes_load_v2_locked()) {
            memset(&s_axes, 0, sizeof(s_axes)); /* nothing usable: start from the defaults */
            s_axes.version = AXES_VERSION;
        }
    }
}

void machine_axis_get(const char *name, machine_axis_cfg_t *out)
{
    machine_axis_defaults(out);
    lock();
    axes_load_locked();
    for (int i = 0; i < s_axes.n; i++) {
        if (strncmp(s_axes.e[i].name, name, MACHINE_AXIS_NAME_LEN) == 0) {
            *out = s_axes.e[i].cfg;
            break;
        }
    }
    unlock();
}

esp_err_t machine_axis_set(const char *name, const machine_axis_cfg_t *cfg)
{
    machine_axis_cfg_t c = {
        .max_rpm = clampf(cfg->max_rpm, 1.0f, MACHINE_MAX_RPM_MAX),
        .acc_ms = clampf(cfg->acc_ms, MACHINE_RAMP_MS_MIN, MACHINE_RAMP_MS_MAX),
        .dec_ms = clampf(cfg->dec_ms, MACHINE_RAMP_MS_MIN, MACHINE_RAMP_MS_MAX),
        .jog_high_rpm = clampf(cfg->jog_high_rpm, 1.0f, MACHINE_MAX_RPM_MAX),
        .dist_per_rev = clampf(cfg->dist_per_rev, 0.0f, MACHINE_DIST_MAX),
        .unit = cfg->unit < MACHINE_UNIT_COUNT ? cfg->unit : MACHINE_UNIT_REV,
    };
    lock();
    axes_load_locked();
    int k = -1;
    for (int i = 0; i < s_axes.n && k < 0; i++) {
        if (strncmp(s_axes.e[i].name, name, MACHINE_AXIS_NAME_LEN) == 0) {
            k = i;
        }
    }
    if (k < 0) {
        if (s_axes.n >= MAX_AXES) {
            /* Full: drop the oldest entry (an axis of an earlier topology, most likely). */
            memmove(&s_axes.e[0], &s_axes.e[1], sizeof(s_axes.e[0]) * (MAX_AXES - 1));
            s_axes.n = MAX_AXES - 1;
        }
        k = s_axes.n++;
        memset(&s_axes.e[k], 0, sizeof(s_axes.e[k]));
        strlcpy(s_axes.e[k].name, name, sizeof(s_axes.e[k].name));
    }
    s_axes.e[k].cfg = c;
    axes_blob_t copy = s_axes;
    unlock();
    return machine_store_save("axes", &copy, sizeof(copy));
}
