/* SPI master API on spidev (include/driver/spi_master.h). */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include "driver/spi_master.h"
#include "esp_log.h"
#include "lume_port.h"

static const char *TAG = "spi";

struct lume_spi_dev {
    int fd;
    uint32_t hz;
};

esp_err_t spi_bus_initialize(spi_host_device_t host, const spi_bus_config_t *cfg, int dma)
{
    (void)host; (void)cfg; (void)dma; /* pins and controller: the device tree */
    return ESP_OK;
}

esp_err_t spi_bus_add_device(spi_host_device_t host, const spi_device_interface_config_t *cfg, spi_device_handle_t *out)
{
    char def[24];
    snprintf(def, sizeof(def), "/dev/spidev%d.0", host);
    const char *dev = lume_env("EHMI_ADC_SPI", def);
    const int fd = open(dev, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        ESP_LOGE(TAG, "%s: %s (SPI%d enabled in the device tree?)", dev, strerror(errno), host);
        return ESP_ERR_NOT_FOUND;
    }
    uint8_t mode = cfg->mode, bits = 8;
    uint32_t hz = (uint32_t)cfg->clock_speed_hz;
    struct lume_spi_dev *d = malloc(sizeof(*d));
    if (d == NULL || ioctl(fd, SPI_IOC_WR_MODE, &mode) != 0 || ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) != 0 ||
        ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &hz) != 0) {
        ESP_LOGE(TAG, "%s: mode %u, %u Hz refused: %s", dev, mode, (unsigned)hz, strerror(errno));
        free(d);
        close(fd);
        return ESP_FAIL;
    }
    d->fd = fd;
    d->hz = hz;
    *out = d;
    ESP_LOGI(TAG, "%s: mode %u, %u Hz", dev, mode, (unsigned)hz);
    return ESP_OK;
}

esp_err_t spi_device_polling_transmit(spi_device_handle_t dev, spi_transaction_t *t)
{
    const struct spi_ioc_transfer x = {
        .tx_buf = (uintptr_t)t->tx_buffer,
        .rx_buf = (uintptr_t)t->rx_buffer,
        .len = (uint32_t)(t->length / 8),
        .speed_hz = dev->hz,
        .bits_per_word = 8,
    };
    return ioctl(dev->fd, SPI_IOC_MESSAGE(1), &x) >= 0 ? ESP_OK : ESP_FAIL;
}
