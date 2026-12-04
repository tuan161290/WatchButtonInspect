/*
 * Real-time clock behind the board_rtc.h API (machine_clock.c uses it). It holds UTC.
 *
 * The DEV-KIT has no RTC chip. A DS3231 module on the shared I2C bus (header P6: pin 4 SDA, pin 6
 * SCL, 3.3 V, GND; user, 2026-12-04) is used when it answers at start-up. Without it the chip's own
 * clock serves: it runs on through a reset but not through a power cut, unless a cell is fitted to
 * the "RTC BAT" connector H6 (VBAT; SCH, RTC BAT: D2 B5819WS), and then from the RC oscillator,
 * which may drift by minutes a day.
 *
 * DS3231 registers from its datasheet (Maxim 19-5170): 00h..06h seconds, minutes, hours (bit 6 = 0:
 * 24 h), day of week, date, month (bit 7 century), year, all BCD; 0Fh status, bit 7 OSF = the
 * oscillator stopped, the time is not valid. UNVERIFIED on the machine: the module is not there yet.
 */

#include <string.h>
#include <sys/time.h>
#include "board_i2c.h"
#include "board_rtc.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "board_rtc";

#define VALID_FROM  1735689600 /* 2025-01-01 00:00 UTC: anything earlier was never set */
#define DS3231_ADDR 0x68
#define REG_TIME    0x00
#define REG_STATUS  0x0F
#define STATUS_OSF  0x80
#define I2C_MS      50

static i2c_master_dev_handle_t s_ds; /* NULL: no DS3231 */

static uint8_t bcd(int v)
{
    return (uint8_t)(v / 10 << 4 | v % 10);
}

static int unbcd(uint8_t v)
{
    return (v >> 4) * 10 + (v & 0x0F);
}

static esp_err_t ds_read(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(s_ds, &reg, 1, buf, n, I2C_MS);
}

esp_err_t board_rtc_init(void)
{
    i2c_master_bus_handle_t bus;
    if (board_i2c_bus(&bus) == ESP_OK && i2c_master_probe(bus, DS3231_ADDR, I2C_MS) == ESP_OK) {
        const i2c_device_config_t dev = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = DS3231_ADDR, .scl_speed_hz = 100000,
        };
        ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev, &s_ds), TAG, "DS3231");
        ESP_LOGI(TAG, "DS3231 found");
    } else {
        ESP_LOGW(TAG, "no DS3231 on the I2C bus: the clock is lost at power off");
    }
    return ESP_OK;
}

esp_err_t board_rtc_read(struct tm *out, bool *valid)
{
    ESP_RETURN_ON_FALSE(out && valid, ESP_ERR_INVALID_ARG, TAG, "no output");
    if (s_ds == NULL) {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        const time_t t = tv.tv_sec;
        gmtime_r(&t, out);
        *valid = t >= VALID_FROM;
        return ESP_OK;
    }
    uint8_t r[7], st;
    ESP_RETURN_ON_ERROR(ds_read(REG_TIME, r, sizeof(r)), TAG, "DS3231 time");
    ESP_RETURN_ON_ERROR(ds_read(REG_STATUS, &st, 1), TAG, "DS3231 status");
    memset(out, 0, sizeof(*out));
    out->tm_sec = unbcd(r[0] & 0x7F);
    out->tm_min = unbcd(r[1] & 0x7F);
    out->tm_hour = unbcd(r[2] & 0x3F);
    out->tm_mday = unbcd(r[4] & 0x3F);
    out->tm_mon = unbcd(r[5] & 0x1F) - 1;
    out->tm_year = unbcd(r[6]) + 100;
    *valid = !(st & STATUS_OSF) && !(r[2] & 0x40) && out->tm_sec < 60 && out->tm_min < 60 && out->tm_hour < 24 &&
             out->tm_mday >= 1 && out->tm_mday <= 31 && out->tm_mon >= 0 && out->tm_mon < 12 && out->tm_year >= 125;
    return ESP_OK;
}

esp_err_t board_rtc_write(const struct tm *tm)
{
    ESP_RETURN_ON_FALSE(tm, ESP_ERR_INVALID_ARG, TAG, "no time");
    ESP_RETURN_ON_FALSE(tm->tm_year >= 100 && tm->tm_year < 200, ESP_ERR_INVALID_ARG, TAG, "year");
    if (s_ds == NULL) {
        return ESP_OK; /* machine_clock sets the system clock before it calls this, and that is the RTC here */
    }
    const uint8_t w[8] = {REG_TIME, bcd(tm->tm_sec), bcd(tm->tm_min), bcd(tm->tm_hour), (uint8_t)(tm->tm_wday + 1),
                          bcd(tm->tm_mday), bcd(tm->tm_mon + 1), bcd(tm->tm_year - 100)};
    ESP_RETURN_ON_ERROR(i2c_master_transmit(s_ds, w, sizeof(w), I2C_MS), TAG, "DS3231 time");
    uint8_t st;
    ESP_RETURN_ON_ERROR(ds_read(REG_STATUS, &st, 1), TAG, "DS3231 status");
    const uint8_t c[2] = {REG_STATUS, (uint8_t)(st & ~STATUS_OSF)};
    ESP_RETURN_ON_ERROR(i2c_master_transmit(s_ds, c, sizeof(c), I2C_MS), TAG, "DS3231 status");
    return ESP_OK;
}
