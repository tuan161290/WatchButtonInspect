/*
 * USB flash disks for result.c (include/usb/msc_host.h): a thread looks at /sys/block for a disk on the USB
 * bus twice a second and reports it as ESP-IDF's driver does. result.c, in its own task, then mounts it (the
 * first partition that holds a FAT, else the whole disk) and unmounts it. Nothing is ever formatted.
 */

#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <time.h>
#include <unistd.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lume_port.h"
#include "usb/msc_host_vfs.h"

static const char *TAG = "usb_disk";

#define POLL_MS  500
#define SETTLE   2 /* polls a new disk is given to list its partitions */
#define ADDRESS  1

struct lume_usb_disk {
    char name[16];     /* "sda" */
    unsigned long seq; /* insertion: the same name can come back as another disk */
};
struct lume_usb_vfs {
    char path[32];
};

static msc_host_driver_config_t s_cfg;
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static struct lume_usb_disk s_now;                      /* plugged in, name "" = none; under s_lock */
static struct lume_usb_disk *s_open;                    /* handle result.c holds; under s_lock */
static struct lume_usb_vfs s_vfs;

/* The first USB disk with a medium. *id: its number in the kernel, new with every insertion. */
static bool find_disk(char *name, size_t len, unsigned long *id)
{
    DIR *d = opendir("/sys/block");
    if (d == NULL) {
        return false;
    }
    bool found = false;
    struct dirent *e;
    while (!found && (e = readdir(d)) != NULL) {
        if (strncmp(e->d_name, "sd", 2) != 0 || strlen(e->d_name) >= len) {
            continue;
        }
        char p[64], real[PATH_MAX], t[32];
        snprintf(p, sizeof(p), "/sys/block/%.15s", e->d_name);
        if (realpath(p, real) == NULL || strstr(real, "/usb") == NULL) {
            continue;
        }
        snprintf(p, sizeof(p), "/sys/block/%.15s/size", e->d_name);
        if (!lume_read_text(p, t, sizeof(t)) || strtoull(t, NULL, 10) == 0) {
            continue; /* a card reader without a card */
        }
        *id = 1; /* the USB device's number: a new one at every insertion */
        for (char *s; (s = strrchr(real, '/')) != NULL && s != real;) {
            *s = 0;
            char f[PATH_MAX + 8];
            snprintf(f, sizeof(f), "%s/devnum", real);
            if (lume_read_text(f, t, sizeof(t))) {
                *id = strtoul(t, NULL, 10) + 1;
                break;
            }
        }
        snprintf(name, len, "%s", e->d_name);
        found = true;
    }
    closedir(d);
    return found;
}

static void watch_task(void *arg)
{
    (void)arg;
    int settle = 0;
    unsigned long cand = 0;
    for (;;) {
        char name[16] = "";
        unsigned long id = 0;
        const bool there = find_disk(name, sizeof(name), &id);
        pthread_mutex_lock(&s_lock);
        const bool had = s_now.name[0] != 0;
        const bool same = had && there && id == s_now.seq && strcmp(name, s_now.name) == 0;
        struct lume_usb_disk *gone = NULL;
        bool came = false;
        if (had && !same) {
            s_now.name[0] = 0;
            gone = s_open;
        } else if (!had && there) {
            settle = id == cand ? settle + 1 : 0;
            cand = id;
            if (settle >= SETTLE) {
                snprintf(s_now.name, sizeof(s_now.name), "%s", name);
                s_now.seq = id;
                came = true;
            }
        }
        if (!there) {
            cand = 0;
        }
        pthread_mutex_unlock(&s_lock);
        if (gone) {
            const msc_host_event_t ev = {.event = MSC_DEVICE_DISCONNECTED, .device.handle = gone};
            s_cfg.callback(&ev, s_cfg.callback_arg);
        }
        if (came) {
            ESP_LOGI(TAG, "disk %s plugged in", name);
            const msc_host_event_t ev = {.event = MSC_DEVICE_CONNECTED, .device.address = ADDRESS};
            s_cfg.callback(&ev, s_cfg.callback_arg);
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

esp_err_t msc_host_install(const msc_host_driver_config_t *cfg)
{
    s_cfg = *cfg;
    return xTaskCreatePinnedToCore(watch_task, "usb_disk", 4096, NULL, 2, NULL, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t msc_host_install_device(uint8_t address, msc_host_device_handle_t *out)
{
    (void)address;
    struct lume_usb_disk *d = calloc(1, sizeof(*d));
    if (d == NULL) {
        return ESP_ERR_NO_MEM;
    }
    pthread_mutex_lock(&s_lock);
    *d = s_now;
    const bool ok = d->name[0] != 0 && s_open == NULL;
    if (ok) {
        s_open = d;
    }
    pthread_mutex_unlock(&s_lock);
    if (!ok) {
        free(d);
        return ESP_ERR_NOT_FOUND;
    }
    *out = d;
    return ESP_OK;
}

esp_err_t msc_host_uninstall_device(msc_host_device_handle_t dev)
{
    pthread_mutex_lock(&s_lock);
    if (s_open == dev) {
        s_open = NULL;
    }
    pthread_mutex_unlock(&s_lock);
    free(dev);
    return ESP_OK;
}

esp_err_t msc_host_vfs_register(msc_host_device_handle_t dev, const char *base_path,
                                const esp_vfs_fat_mount_config_t *cfg, msc_host_vfs_handle_t *out)
{
    (void)cfg;
    if (!lume_mkdirs(base_path)) {
        ESP_LOGE(TAG, "%s: %s", base_path, strerror(errno));
        return ESP_FAIL;
    }
    (void)umount2(base_path, MNT_DETACH); /* left by a run that did not end properly */
    /* As card_lume.c: the files' times in local time, and a damaged file does not make the disk read-only */
    const time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    char opt[96];
    snprintf(opt, sizeof(opt), "iocharset=iso8859-1,shortname=mixed,errors=continue,time_offset=%ld", tm.tm_gmtoff / 60);
    int last = 0;
    for (int part = 1; part <= 5; part++) { /* 5: the whole disk, without a partition table */
        char node[32];
        if (part < 5) {
            snprintf(node, sizeof(node), "/dev/%s%d", dev->name, part);
        } else {
            snprintf(node, sizeof(node), "/dev/%s", dev->name);
        }
        if (access(node, F_OK) != 0) {
            continue;
        }
        if (mount(node, base_path, "vfat", MS_NOATIME | MS_NOEXEC | MS_NOSUID | MS_NODEV, opt) == 0) {
            snprintf(s_vfs.path, sizeof(s_vfs.path), "%s", base_path);
            *out = &s_vfs;
            ESP_LOGI(TAG, "%s on %s", node, base_path);
            return ESP_OK;
        }
        last = errno;
    }
    ESP_LOGE(TAG, "%s: no FAT file system (%s)", dev->name, strerror(last ? last : ENODEV));
    return ESP_FAIL;
}

esp_err_t msc_host_vfs_unregister(msc_host_vfs_handle_t vfs)
{
    if (umount(vfs->path) == 0) {
        return ESP_OK;
    }
    /* pulled out, or a file still open: let go of it anyway */
    return umount2(vfs->path, MNT_DETACH) == 0 ? ESP_OK : ESP_FAIL;
}

esp_err_t esp_vfs_fat_info(const char *base_path, uint64_t *out_total, uint64_t *out_free)
{
    struct statvfs s;
    if (statvfs(base_path, &s) != 0) {
        return ESP_FAIL;
    }
    *out_total = (uint64_t)s.f_blocks * s.f_frsize;
    *out_free = (uint64_t)s.f_bavail * s.f_frsize;
    return ESP_OK;
}
