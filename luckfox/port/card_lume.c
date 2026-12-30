/*
 * The microSD slot of the Lume (lume_card.h): the T153's SDC0, /dev/mmcblk0, whose card-detect contact the
 * kernel watches (seen on the board 2026-12-28 with the slot empty). Nothing is ever formatted. A card the
 * system itself runs from (the _sdboot image, luckfox/README.md) is not used for results.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <time.h>
#include <unistd.h>
#include "esp_log.h"
#include "lume_card.h"
#include "lume_port.h"

static const char *TAG = "card";

#define MMC_MAJOR 179

/* The kernel's name of the card, "" none */
static uint32_t find(char *name, size_t len)
{
    struct stat st;
    char p[64], t[32];
    name[0] = '\0';
    const char *other = lume_env("EHMI_CARD", ""); /* another block device, by its name in /dev */
    if (other[0] != '\0') {
        snprintf(p, sizeof(p), "/dev/%.15s", other);
        if (lstat(p, &st) != 0) {
            return 0;
        }
        snprintf(name, len, "%.15s", other);
        return st.st_ino ? (uint32_t)st.st_ino : 1u;
    }
    for (int i = 0; i < 4; i++) {
        snprintf(p, sizeof(p), "/sys/block/mmcblk%d/device/type", i);
        if (!lume_read_text(p, t, sizeof(t)) || strncmp(t, "SD", 2) != 0) {
            continue; /* nothing there, or an eMMC */
        }
        snprintf(p, sizeof(p), "/sys/block/mmcblk%d/size", i);
        if (!lume_read_text(p, t, sizeof(t)) || strtoull(t, NULL, 10) == 0) {
            continue;
        }
        if (stat("/", &st) == 0 && major(st.st_dev) == MMC_MAJOR) {
            return 0; /* the system runs from it */
        }
        snprintf(p, sizeof(p), "/sys/block/mmcblk%d/", i);
        if (stat(p, &st) != 0) {
            continue;
        }
        snprintf(name, len, "mmcblk%d", i);
        return st.st_ino ? (uint32_t)st.st_ino : 1u; /* sysfs gives every insertion a new inode */
    }
    return 0;
}

uint32_t lume_card_id(void)
{
    char name[16];
    return find(name, sizeof(name));
}

esp_err_t lume_card_mount(const char *dir)
{
    char name[16];
    if (find(name, sizeof(name)) == 0) {
        return ESP_ERR_NOT_FOUND;
    }
    if (!lume_mkdirs(dir)) {
        ESP_LOGE(TAG, "%s: %s", dir, strerror(errno));
        return ESP_FAIL;
    }
    (void)umount2(dir, MNT_DETACH); /* left by a run that did not end properly */
    /* time_offset: FAT keeps local time; without it Windows shows the files' times 7 hours early.
     * errors=continue: a file damaged by a power cut gives EIO and result_files.c goes on in another one;
     * remount-ro would stop everything until the card is repaired on a PC. */
    const time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    char opt[2][96];
    snprintf(opt[0], sizeof(opt[0]), "iocharset=iso8859-1,shortname=mixed,errors=continue,time_offset=%ld",
             tm.tm_gmtoff / 60);
    snprintf(opt[1], sizeof(opt[1]), "errors=continue,time_offset=%ld", tm.tm_gmtoff / 60);
    static const char *const type[] = {"vfat", "exfat"};
    int last = 0;
    for (int part = 1; part <= 5; part++) { /* 5: the whole card, without a partition table */
        char node[40];
        if (part < 5) {
            snprintf(node, sizeof(node), "/dev/%sp%d", name, part);
        } else {
            snprintf(node, sizeof(node), "/dev/%s", name);
        }
        if (access(node, F_OK) != 0) {
            continue;
        }
        for (int k = 0; k < 2; k++) {
            const unsigned long flags = MS_NOATIME | MS_NOEXEC | MS_NOSUID | MS_NODEV;
            bool ro = false;
            int r = mount(node, dir, type[k], flags, opt[k]);
            if (r != 0 && (errno == EACCES || errno == EROFS)) { /* a worn-out card that only reads: to be copied */
                ro = true;
                r = mount(node, dir, type[k], flags | MS_RDONLY, opt[k]);
            }
            if (r == 0) {
                ESP_LOGI(TAG, "%s (%s%s) on %s", node, type[k], ro ? ", read-only" : "", dir);
                return ESP_OK;
            }
            last = k == 0 || errno != ENODEV ? errno : last; /* ENODEV: a kernel without exFAT */
        }
    }
    ESP_LOGE(TAG, "%s: no FAT32 or exFAT file system (%s)", name, strerror(last ? last : ENODEV));
    return ESP_FAIL;
}

void lume_card_unmount(const char *dir)
{
    if (umount(dir) != 0) { /* pulled out: let go of it anyway */
        (void)umount2(dir, MNT_DETACH);
    }
}
