/*
 * Real-time clock behind the board_rtc.h API (machine_clock.c uses it). It holds UTC.
 *
 * The JC1060P470C has an RX8025T on the shared I2C bus (address 0x32) with a CR1220 cell, so no
 * DS3231 module is needed (user, 2026-12-13). If it does not answer at start-up, the chip's own clock
 * serves: it runs on through a reset but not through a power cut.
 *
 * Register map from the Epson RX-8025T application manual (as in EthercatHMI board_rtc.c, which runs
 * on this board): 0x00 SEC, 0x01 MIN, 0x02 HOUR (24 h), 0x03 WEEK (one bit per day, bit 0 =
 * Sunday), 0x04 DAY, 0x05 MONTH, 0x06 YEAR (00..99), all BCD; 0x0D extension (bit 7 TEST must stay
 * 0), 0x0E flags (bit 1 VLF: the oscillator stopped or the supply was too low, the time is not
 * valid; bit 0 VDET), 0x0F control. Reads and writes auto-increment the register address.
 * Seen on the machine's board on 2026-12-13 (tools/pin_probe 'rtc'): it answered, VLF clear.
 */

#include <string.h>
#include <sys/time.h>
#include "board_i2c.h"
#include "board_rtc.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "board_rtc";

#define VALID_FROM 1735689600 /* 2025-01-01 00:00 UTC: anything earlier was never set */
#define RTC_ADDR   0x32
#define REG_SEC    0x00
#define REG_EXT    0x0D
#define REG_FLAG   0x0E
#define FLAG_VLF   0x02
#define I2C_MS     50

static i2c_master_dev_handle_t s_rtc; /* NULL: no RX8025T */

static uint8_t bcd(int v)
{
    return (uint8_t)(v / 10 << 4 | v % 10);
}

static int unbcd(uint8_t v)
{
    return (v >> 4) * 10 + (v & 0x0F);
}

static esp_err_t rd(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(s_rtc, &reg, 1, buf, n, I2C_MS);
}

esp_err_t board_rtc_init(void)
{
    i2c_master_bus_handle_t bus;
    if (board_i2c_bus(&bus) == ESP_OK && i2c_master_probe(bus, RTC_ADDR, I2C_MS) == ESP_OK) {
        const i2c_device_config_t dev = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = RTC_ADDR, .scl_speed_hz = 100000,
        };
        ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev, &s_rtc), TAG, "RX8025T");
        ESP_LOGI(TAG, "RX8025T found");
    } else {
        ESP_LOGW(TAG, "no RX8025T on the I2C bus: the clock is lost at power off");
    }
    return ESP_OK;
}

esp_err_t board_rtc_read(struct tm *out, bool *valid)
{
    ESP_RETURN_ON_FALSE(out && valid, ESP_ERR_INVALID_ARG, TAG, "no output");
    if (s_rtc == NULL) {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        const time_t t = tv.tv_sec;
        gmtime_r(&t, out);
        *valid = t >= VALID_FROM;
        return ESP_OK;
    }
    uint8_t r[7], flag;
    ESP_RETURN_ON_ERROR(rd(REG_SEC, r, sizeof(r)), TAG, "RX8025T time");
    ESP_RETURN_ON_ERROR(rd(REG_FLAG, &flag, 1), TAG, "RX8025T flags");
    memset(out, 0, sizeof(*out));
    out->tm_sec = unbcd(r[0] & 0x7F);
    out->tm_min = unbcd(r[1] & 0x7F);
    out->tm_hour = unbcd(r[2] & 0x3F);
    out->tm_mday = unbcd(r[4] & 0x3F);
    out->tm_mon = unbcd(r[5] & 0x1F) - 1;
    out->tm_year = unbcd(r[6]) + 100;
    *valid = !(flag & FLAG_VLF) && out->tm_sec < 60 && out->tm_min < 60 && out->tm_hour < 24 && out->tm_mday >= 1 &&
             out->tm_mday <= 31 && out->tm_mon >= 0 && out->tm_mon < 12 && out->tm_year >= 125;
    return ESP_OK;
}

esp_err_t board_rtc_write(const struct tm *tm)
{
    ESP_RETURN_ON_FALSE(tm, ESP_ERR_INVALID_ARG, TAG, "no time");
    ESP_RETURN_ON_FALSE(tm->tm_year >= 100 && tm->tm_year < 200, ESP_ERR_INVALID_ARG, TAG, "year");
    if (s_rtc == NULL) {
        return ESP_OK; /* machine_clock sets the system clock before it calls this, and that is the RTC here */
    }
    const uint8_t w[8] = {REG_SEC, bcd(tm->tm_sec), bcd(tm->tm_min), bcd(tm->tm_hour), (uint8_t)(1u << (tm->tm_wday % 7)),
                          bcd(tm->tm_mday), bcd(tm->tm_mon + 1), bcd(tm->tm_year - 100)};
    ESP_RETURN_ON_ERROR(i2c_master_transmit(s_rtc, w, sizeof(w), I2C_MS), TAG, "RX8025T time");
    /* Clear VLF/VDET and the alarm/timer flags; in the extension register the TEST bit stays 0. */
    uint8_t ext;
    ESP_RETURN_ON_ERROR(rd(REG_EXT, &ext, 1), TAG, "RX8025T extension");
    const uint8_t c[3] = {REG_EXT, (uint8_t)(ext & 0x7F), 0x00};
    ESP_RETURN_ON_ERROR(i2c_master_transmit(s_rtc, c, sizeof(c), I2C_MS), TAG, "RX8025T flags");
    return ESP_OK;
}
