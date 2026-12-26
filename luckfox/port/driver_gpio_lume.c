/*
 * GPIO inputs with an edge interrupt (include/driver/gpio.h) on the GPIO character device, version 1 of its
 * interface (Linux 5.10, CONFIG_GPIO_CDEV_V1). The kernel stamps and queues the edges; a SCHED_FIFO thread
 * above every task that waits for them calls the handler.
 *
 * The shared code gives a pin as a bit of a 64-bit mask, and the T153's lines go beyond 63: a pin here is the
 * number of the 40-pin header, looked up in s_lines.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lume_port.h"

/* Linux 5.5 and later; the compiler's kernel headers are older. */
#ifndef GPIOHANDLE_REQUEST_BIAS_PULL_UP
#define GPIOHANDLE_REQUEST_BIAS_PULL_UP   (1UL << 5)
#define GPIOHANDLE_REQUEST_BIAS_PULL_DOWN (1UL << 6)
#endif

static const char *TAG = "gpio";

#define ISR_PRIO  10 /* ESP priority: above the load cell task (8), below the EtherCAT cycle (19) */
#define N_PINS    64

/* Header pin -> line of the T153's pin controller (bank * 32 + pin), and its override. */
static const struct {
    int pin, line;
    const char *env;
} s_lines[] = {
    {BOARD_ADC_DRDY_GPIO, BOARD_ADC_DRDY_LINE, "EHMI_ADC_DRDY"},
};

static struct {
    int fd; /* of the line event, 0 = not open */
    gpio_isr_t fn;
    void *arg;
} s_pin[N_PINS];

static int open_line(int pin, const gpio_config_t *cfg)
{
    int line = -1;
    for (size_t i = 0; i < sizeof(s_lines) / sizeof(s_lines[0]); i++) {
        if (s_lines[i].pin == pin) {
            char def[12];
            snprintf(def, sizeof(def), "%d", s_lines[i].line);
            line = atoi(lume_env(s_lines[i].env, def));
        }
    }
    const char *chip = lume_env("EHMI_GPIOCHIP", "/dev/gpiochip0"); /* the pin controller &pio */
    const int fd = open(chip, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        ESP_LOGE(TAG, "%s: %s", chip, strerror(errno));
        return -1;
    }
    struct gpioevent_request rq = {
        .lineoffset = (uint32_t)line,
        .handleflags = GPIOHANDLE_REQUEST_INPUT,
        .eventflags = cfg->intr_type == GPIO_INTR_NEGEDGE   ? GPIOEVENT_REQUEST_FALLING_EDGE
                      : cfg->intr_type == GPIO_INTR_POSEDGE ? GPIOEVENT_REQUEST_RISING_EDGE
                                                            : GPIOEVENT_REQUEST_BOTH_EDGES,
        .consumer_label = "ehmi",
    };
    const uint32_t bias = cfg->pull_up_en     ? GPIOHANDLE_REQUEST_BIAS_PULL_UP
                          : cfg->pull_down_en ? GPIOHANDLE_REQUEST_BIAS_PULL_DOWN
                                              : 0;
    rq.handleflags |= bias;
    int r = ioctl(fd, GPIO_GET_LINEEVENT_IOCTL, &rq);
    if (r != 0 && bias) {
        ESP_LOGW(TAG, "%s line %d: no pull resistor (%s)", chip, line, strerror(errno));
        rq.handleflags &= ~bias;
        r = ioctl(fd, GPIO_GET_LINEEVENT_IOCTL, &rq);
    }
    if (r != 0) {
        ESP_LOGE(TAG, "%s line %d (header pin %d): %s", chip, line, pin, strerror(errno));
    } else {
        ESP_LOGI(TAG, "header pin %d = %s line %d", pin, chip, line);
    }
    close(fd);
    return r == 0 ? rq.fd : -1;
}

esp_err_t gpio_config(const gpio_config_t *cfg)
{
    for (int pin = 0; pin < N_PINS; pin++) {
        if (!(cfg->pin_bit_mask >> pin & 1)) {
            continue;
        }
        const int fd = open_line(pin, cfg);
        if (fd < 0) {
            return ESP_FAIL;
        }
        s_pin[pin].fd = fd;
    }
    return ESP_OK;
}

esp_err_t gpio_install_isr_service(int flags)
{
    (void)flags;
    return ESP_OK;
}

static void isr_task(void *arg)
{
    const int pin = (int)(intptr_t)arg;
    struct gpioevent_data ev[16];
    for (;;) {
        const ssize_t n = read(s_pin[pin].fd, ev, sizeof(ev)); /* blocks; edges that queued up count once */
        if (n > 0) {
            s_pin[pin].fn(s_pin[pin].arg);
        } else if (n < 0 && errno != EINTR) {
            ESP_LOGE(TAG, "header pin %d: %s: no more interrupts", pin, strerror(errno));
            vTaskDelete(NULL);
        }
    }
}

esp_err_t gpio_isr_handler_add(gpio_num_t pin, gpio_isr_t fn, void *arg)
{
    if (pin < 0 || pin >= N_PINS || s_pin[pin].fd <= 0 || fn == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_pin[pin].fn = fn;
    s_pin[pin].arg = arg;
    return xTaskCreatePinnedToCore(isr_task, "gpio_isr", 4096, (void *)(intptr_t)pin, ISR_PRIO, NULL, 0) == pdPASS
               ? ESP_OK
               : ESP_ERR_NO_MEM;
}

int gpio_get_level(gpio_num_t pin)
{
    struct gpiohandle_data d = {{0}};
    if (pin < 0 || pin >= N_PINS || s_pin[pin].fd <= 0 ||
        ioctl(s_pin[pin].fd, GPIOHANDLE_GET_LINE_VALUES_IOCTL, &d) != 0) {
        return 1;
    }
    return d.values[0] ? 1 : 0;
}
