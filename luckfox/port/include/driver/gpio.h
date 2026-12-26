/* GPIO inputs with an edge interrupt on Linux (luckfox/port/driver_gpio_lume.c): one GPIO character device
 * line per input, a thread per handler. Only what loadcell.c, panel.c and result.c use. */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int gpio_num_t;
typedef enum { GPIO_MODE_DISABLE, GPIO_MODE_INPUT, GPIO_MODE_OUTPUT } gpio_mode_t;
typedef enum { GPIO_PULLUP_DISABLE, GPIO_PULLUP_ENABLE } gpio_pullup_t;
typedef enum { GPIO_PULLDOWN_DISABLE, GPIO_PULLDOWN_ENABLE } gpio_pulldown_t;
typedef enum { GPIO_INTR_DISABLE, GPIO_INTR_POSEDGE, GPIO_INTR_NEGEDGE, GPIO_INTR_ANYEDGE } gpio_int_type_t;
typedef enum { GPIO_PULLUP_ONLY, GPIO_PULLDOWN_ONLY, GPIO_PULLUP_PULLDOWN, GPIO_FLOATING } gpio_pull_mode_t;

typedef struct {
    uint64_t pin_bit_mask; /* pins as numbers of the 40-pin header (driver_gpio_lume.c) */
    gpio_mode_t mode;
    gpio_pullup_t pull_up_en;
    gpio_pulldown_t pull_down_en;
    gpio_int_type_t intr_type;
} gpio_config_t;

typedef void (*gpio_isr_t)(void *arg);

esp_err_t gpio_config(const gpio_config_t *cfg);
esp_err_t gpio_install_isr_service(int flags);
/** Run fn(arg) in a SCHED_FIFO thread at every edge of the line. */
esp_err_t gpio_isr_handler_add(gpio_num_t pin, gpio_isr_t fn, void *arg);
/** Level of a configured input; 1 (idle) if the line is not open. */
int gpio_get_level(gpio_num_t pin);
/** Pulls of the UART pins belong to the device tree (luckfox/image). */
static inline esp_err_t gpio_set_pull_mode(gpio_num_t pin, gpio_pull_mode_t mode)
{
    (void)pin; (void)mode;
    return ESP_OK;
}

#ifdef __cplusplus
}
#endif
