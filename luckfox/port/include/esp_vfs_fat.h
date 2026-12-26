#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
typedef struct {
    bool format_if_mount_failed; /* ignored: a disk is never formatted here */
    int max_files;
    size_t allocation_unit_size;
} esp_vfs_fat_mount_config_t;
/** Size and free space of the mounted disk (statvfs). */
esp_err_t esp_vfs_fat_info(const char *base_path, uint64_t *out_total, uint64_t *out_free);
