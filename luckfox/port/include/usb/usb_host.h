/* The USB Host Library's names for result.c. Linux runs the bus; usb_disk_lume.c only watches for disks. */
#pragma once
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
typedef struct {
    int intr_flags;
} usb_host_config_t;
#define USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS 0x01
static inline esp_err_t usb_host_install(const usb_host_config_t *cfg) { (void)cfg; return ESP_OK; }
static inline esp_err_t usb_host_lib_handle_events(TickType_t ticks, uint32_t *flags)
{
    *flags = 0;
    vTaskDelay(ticks > 3600000 ? 3600000 : ticks); /* nothing to handle */
    return ESP_OK;
}
static inline esp_err_t usb_host_device_free_all(void) { return ESP_OK; }
