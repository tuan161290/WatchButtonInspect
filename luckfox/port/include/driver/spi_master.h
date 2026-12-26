/* ESP-IDF's SPI master on spidev (luckfox/port/driver_spi_lume.c), for the ADS1220 (loadcell.c). */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int spi_host_device_t;
typedef struct lume_spi_dev *spi_device_handle_t;
#define SPI_DMA_DISABLED 0
#define SPI_DMA_CH_AUTO  3

typedef struct {
    int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num;
    int max_transfer_sz;
    uint32_t flags;
} spi_bus_config_t;

typedef struct {
    uint8_t mode;
    int clock_speed_hz;
    int spics_io_num;
    uint16_t cs_ena_pretrans, cs_ena_posttrans;
    uint32_t flags;
    int queue_size;
} spi_device_interface_config_t;

typedef struct {
    size_t length; /* bits */
    const void *tx_buffer;
    void *rx_buffer;
} spi_transaction_t;

esp_err_t spi_bus_initialize(spi_host_device_t host, const spi_bus_config_t *cfg, int dma);
/** Opens /dev/spidev<host>.0, or env EHMI_ADC_SPI. */
esp_err_t spi_bus_add_device(spi_host_device_t host, const spi_device_interface_config_t *cfg, spi_device_handle_t *out);
esp_err_t spi_device_polling_transmit(spi_device_handle_t dev, spi_transaction_t *t);
static inline esp_err_t spi_device_acquire_bus(spi_device_handle_t dev, TickType_t ticks)
{
    (void)dev; (void)ticks; /* one device on the bus */
    return ESP_OK;
}

#ifdef __cplusplus
}
#endif
