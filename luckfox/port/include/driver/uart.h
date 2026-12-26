/* ESP-IDF's UART driver on Linux serial ports (luckfox/port/driver_uart_lume.c). UART n of the T153 is
 * /dev/ttyASn; an environment variable can name another device (a USB adapter). Only the calls the shared
 * code makes. A port whose device is missing accepts every call and stays silent (reads time out), and is
 * tried again: the machine then says "IO board not answering" instead of not starting. */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int uart_port_t;
typedef enum { UART_DATA_8_BITS = 3 } uart_word_length_t;
typedef enum { UART_PARITY_DISABLE = 0, UART_PARITY_EVEN = 2, UART_PARITY_ODD = 3 } uart_parity_t;
typedef enum { UART_STOP_BITS_1 = 1, UART_STOP_BITS_2 = 3 } uart_stop_bits_t;
typedef enum { UART_HW_FLOWCTRL_DISABLE = 0 } uart_hw_flowcontrol_t;
typedef enum { UART_SCLK_DEFAULT = 0 } uart_sclk_t;
#define UART_PIN_NO_CHANGE (-1)

typedef struct {
    int baud_rate;
    uart_word_length_t data_bits;
    uart_parity_t parity;
    uart_stop_bits_t stop_bits;
    uart_hw_flowcontrol_t flow_ctrl;
    uint8_t rx_flow_ctrl_thresh;
    uart_sclk_t source_clk;
} uart_config_t;

esp_err_t uart_driver_install(uart_port_t port, int rx_buf, int tx_buf, int queue_size, void *queue, int intr_flags);
esp_err_t uart_param_config(uart_port_t port, const uart_config_t *cfg);
esp_err_t uart_set_baudrate(uart_port_t port, uint32_t baud);
esp_err_t uart_flush_input(uart_port_t port);
/** Up to `len` bytes: returns when all are in or after `ticks`. @return bytes read, 0 on timeout */
int uart_read_bytes(uart_port_t port, void *buf, uint32_t len, TickType_t ticks);
/** @return bytes taken by the port, `len` also for a port without a device */
int uart_write_bytes(uart_port_t port, const void *src, size_t len);

/** Pins are the device tree's. */
static inline esp_err_t uart_set_pin(uart_port_t port, int tx, int rx, int rts, int cts)
{
    (void)port; (void)tx; (void)rx; (void)rts; (void)cts;
    return ESP_OK;
}
static inline esp_err_t uart_set_rx_timeout(uart_port_t port, uint8_t symbols)
{
    (void)port; (void)symbols; /* the read returns as soon as its bytes are in */
    return ESP_OK;
}

#ifdef __cplusplus
}
#endif
