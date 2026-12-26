/* USB flash disks as Linux block devices (luckfox/port/usb_disk_lume.c) behind the API of ESP-IDF's
 * usb_host_msc: plugging a disk in or out calls the callback, result.c then mounts or lets go. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct lume_usb_disk *msc_host_device_handle_t;
typedef struct {
    enum { MSC_DEVICE_CONNECTED, MSC_DEVICE_DISCONNECTED } event;
    union {
        uint8_t address;                 /* MSC_DEVICE_CONNECTED */
        msc_host_device_handle_t handle; /* MSC_DEVICE_DISCONNECTED */
    } device;
} msc_host_event_t;
typedef void (*msc_host_event_cb_t)(const msc_host_event_t *event, void *arg);
typedef struct {
    bool create_backround_task;
    size_t task_priority, stack_size;
    int core_id;
    msc_host_event_cb_t callback;
    void *callback_arg;
} msc_host_driver_config_t;
esp_err_t msc_host_install(const msc_host_driver_config_t *cfg);
esp_err_t msc_host_install_device(uint8_t address, msc_host_device_handle_t *out);
esp_err_t msc_host_uninstall_device(msc_host_device_handle_t dev);
#ifdef __cplusplus
}
#endif
