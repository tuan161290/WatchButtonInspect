#pragma once
#include "esp_vfs_fat.h"
#include "usb/msc_host.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct lume_usb_vfs *msc_host_vfs_handle_t;
/** Mount the disk's first FAT partition (or the whole disk) at base_path. */
esp_err_t msc_host_vfs_register(msc_host_device_handle_t dev, const char *base_path,
                                const esp_vfs_fat_mount_config_t *cfg, msc_host_vfs_handle_t *out);
esp_err_t msc_host_vfs_unregister(msc_host_vfs_handle_t vfs);
#ifdef __cplusplus
}
#endif
