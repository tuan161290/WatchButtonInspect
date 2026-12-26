/* UART driver API on Linux serial ports (include/driver/uart.h). */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include "board_pins.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "lume_port.h"

static const char *TAG = "uart";

#define MAX_PORTS 10
#define REOPEN_US 2000000 /* a missing device is looked for again this often */

typedef struct {
    pthread_mutex_t lock; /* fd, baud, cfg: opening and changing the baud */
    int fd;
    bool used, warned;
    int64_t retry_at;
    int baud;
    uart_parity_t parity;
    uart_stop_bits_t stop;
} port_t;

static port_t s_port[MAX_PORTS] = {[0 ... MAX_PORTS - 1] = {.lock = PTHREAD_MUTEX_INITIALIZER, .fd = -1}};

static port_t *get(uart_port_t port)
{
    return port >= 0 && port < MAX_PORTS && s_port[port].used ? &s_port[port] : NULL;
}

static void device_name(uart_port_t port, char *buf, size_t len)
{
    const char *env = port == BOARD_IOB_UART_PORT     ? "EHMI_IOB_TTY"
                      : port == BOARD_QR_UART_PORT    ? "EHMI_QR_TTY"
                                                      : "";
    char def[24];
    snprintf(def, sizeof(def), "/dev/ttyAS%d", port);
    snprintf(buf, len, "%s", lume_env(env, def));
}

static speed_t speed(int baud)
{
    static const struct {
        int baud;
        speed_t s;
    } t[] = {{1200, B1200},     {2400, B2400},     {4800, B4800},     {9600, B9600},     {19200, B19200},
             {38400, B38400},   {57600, B57600},   {115200, B115200}, {230400, B230400}, {460800, B460800},
             {500000, B500000}, {921600, B921600}, {1000000, B1000000}, {1500000, B1500000}};
    for (size_t i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
        if (t[i].baud == baud) {
            return t[i].s;
        }
    }
    return B0;
}

static bool apply(const port_t *p, int fd)
{
    struct termios t;
    const speed_t s = speed(p->baud);
    if (s == B0 || tcgetattr(fd, &t) != 0) {
        return false;
    }
    cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~(CRTSCTS | CSTOPB | PARENB | PARODD);
    if (p->stop == UART_STOP_BITS_2) {
        t.c_cflag |= CSTOPB;
    }
    if (p->parity != UART_PARITY_DISABLE) {
        t.c_cflag |= PARENB | (p->parity == UART_PARITY_ODD ? PARODD : 0);
    }
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    cfsetispeed(&t, s);
    cfsetospeed(&t, s);
    return tcsetattr(fd, TCSANOW, &t) == 0;
}

/* The port's descriptor, opened now if it is time to; -1 without a device. */
static int port_fd(uart_port_t port, port_t *p)
{
    pthread_mutex_lock(&p->lock);
    if (p->fd < 0 && p->baud && esp_timer_get_time() >= p->retry_at) {
        char dev[64];
        device_name(port, dev, sizeof(dev));
        const int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd >= 0 && apply(p, fd)) {
            p->fd = fd;
            p->warned = false;
            ESP_LOGI(TAG, "UART%d = %s, %d baud", port, dev, p->baud);
        } else {
            if (!p->warned) {
                ESP_LOGE(TAG, "UART%d = %s: %s (enabled in the device tree? tried again every %d s)", port, dev,
                         fd < 0 ? strerror(errno) : "settings refused", REOPEN_US / 1000000);
                p->warned = true;
            }
            if (fd >= 0) {
                close(fd);
            }
            p->retry_at = esp_timer_get_time() + REOPEN_US;
        }
    }
    const int fd = p->fd;
    pthread_mutex_unlock(&p->lock);
    return fd;
}

/* The device went away (a USB adapter was unplugged): look for it again later. */
static void port_lost(uart_port_t port, port_t *p, int fd)
{
    pthread_mutex_lock(&p->lock);
    if (p->fd == fd) {
        ESP_LOGE(TAG, "UART%d: device lost (%s)", port, strerror(errno));
        close(fd);
        p->fd = -1;
        p->retry_at = esp_timer_get_time() + REOPEN_US;
    }
    pthread_mutex_unlock(&p->lock);
}

esp_err_t uart_driver_install(uart_port_t port, int rx_buf, int tx_buf, int queue_size, void *queue, int intr_flags)
{
    (void)rx_buf; (void)tx_buf; (void)queue_size; (void)queue; (void)intr_flags;
    if (port < 0 || port >= MAX_PORTS) {
        return ESP_ERR_INVALID_ARG;
    }
    s_port[port].used = true;
    return ESP_OK;
}

esp_err_t uart_param_config(uart_port_t port, const uart_config_t *cfg)
{
    port_t *p = get(port);
    if (p == NULL || cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&p->lock);
    p->parity = cfg->parity;
    p->stop = cfg->stop_bits;
    pthread_mutex_unlock(&p->lock);
    return uart_set_baudrate(port, (uint32_t)cfg->baud_rate);
}

esp_err_t uart_set_baudrate(uart_port_t port, uint32_t baud)
{
    port_t *p = get(port);
    if (p == NULL || speed((int)baud) == B0) {
        ESP_LOGE(TAG, "UART%d: %u baud not possible", port, (unsigned)baud);
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&p->lock);
    p->baud = (int)baud;
    const bool ok = p->fd < 0 || apply(p, p->fd);
    pthread_mutex_unlock(&p->lock);
    (void)port_fd(port, p); /* opens it, or logs why not */
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t uart_flush_input(uart_port_t port)
{
    port_t *p = get(port);
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const int fd = port_fd(port, p);
    if (fd >= 0) {
        tcflush(fd, TCIFLUSH);
    }
    return ESP_OK;
}

int uart_read_bytes(uart_port_t port, void *buf, uint32_t len, TickType_t ticks)
{
    port_t *p = get(port);
    if (p == NULL) {
        return -1;
    }
    const int64_t end = ticks == portMAX_DELAY ? INT64_MAX : esp_timer_get_time() + (int64_t)pdTICKS_TO_MS(ticks) * 1000;
    uint32_t got = 0;
    while (got < len) {
        const int64_t left = end - esp_timer_get_time();
        const int fd = port_fd(port, p);
        if (fd < 0) { /* no device: a silent line */
            if (left <= 0) {
                break;
            }
            const int64_t ms = left / 1000 + 1;
            vTaskDelay(pdMS_TO_TICKS(ms > 100 ? 100 : ms));
            continue;
        }
        const ssize_t n = read(fd, (uint8_t *)buf + got, len - got);
        if (n > 0) {
            got += (uint32_t)n;
            continue;
        }
        if (n < 0 && errno != EAGAIN && errno != EINTR) {
            port_lost(port, p, fd);
            continue;
        }
        if (left <= 0) {
            break;
        }
        struct pollfd pf = {.fd = fd, .events = POLLIN};
        const int64_t us = left > 1000000 ? 1000000 : left;
        const struct timespec ts = {.tv_sec = us / 1000000, .tv_nsec = (long)(us % 1000000) * 1000};
        if (ppoll(&pf, 1, &ts, NULL) > 0 && (pf.revents & (POLLERR | POLLHUP | POLLNVAL))) {
            errno = EIO;
            port_lost(port, p, fd);
        }
    }
    return (int)got;
}

int uart_write_bytes(uart_port_t port, const void *src, size_t len)
{
    port_t *p = get(port);
    if (p == NULL) {
        return -1;
    }
    const int fd = port_fd(port, p);
    if (fd < 0) {
        return (int)len;
    }
    size_t done = 0;
    while (done < len) {
        const ssize_t n = write(fd, (const uint8_t *)src + done, len - done);
        if (n > 0) {
            done += (size_t)n;
        } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
            port_lost(port, p, fd);
            break;
        } else {
            struct pollfd pf = {.fd = fd, .events = POLLOUT};
            if (poll(&pf, 1, 1000) == 0) {
                break; /* nothing leaves the port */
            }
        }
    }
    return (int)done;
}
