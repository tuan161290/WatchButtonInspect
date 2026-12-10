/*
 * Real-time clock behind the board_rtc.h API (machine_clock.c uses it). It holds UTC.
 *
 * The JC1060P470C has an RX8025T on the I2C bus (0x32, CR1220 cell holder). It is used when it
 * answers at start-up; else a DS3231 module on the same bus (0x68; JP1 pin 23 SDA, pin 25 SCL; the
 * DEV-KIT of the machine until 2026-12-10 had no RTC chip and was to get one); else the chip's own
 * clock, which runs on through a reset but not through a power cut.
 *
 * Both chips: 00h..06h seconds, minutes, hours (24 h), day of week, date, month, year 00..99, BCD,
 * auto-incremented register address.
 *   RX8025T (Epson RX-8025T application manual, as the EthercatHMI project used it on this board):
 *     day of week one bit per day (bit 0 = Sunday); 0Dh extension (bit 7 TEST must stay 0), 0Eh
 *     flags, bit 1 VLF = the oscillator stopped or the supply was too low: the time is not valid.
 *   DS3231 (Maxim 19-5170): day of week 1..7, hours bit 6 = 12 h mode, month bit 7 century; 0Fh
 *     status, bit 7 OSF = the oscillator stopped.
 * UNVERIFIED on this machine (the board is new): EthercatHMI read the RX8025T at 0x32 on its own
 * JC1060 (2026-10-10), with VLF set at the first start; whether the cell keeps the time through a
 * power cut was not tried.
 */

#include <string.h>
#include <sys/time.h>
#include "board_i2c.h"
#include "board_rtc.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "board_rtc";

#define VALID_FROM   1735689600 /* 2025-01-01 00:00 UTC: anything earlier was never set */
#define I2C_MS       50
#define REG_TIME     0x00
#define RX8025_ADDR  0x32
#define RX_REG_EXT   0x0D
#define RX_REG_FLAG  0x0E
#define RX_FLAG_VLF  0x02
#define DS3231_ADDR  0x68
#define DS_REG_STAT  0x0F
#define DS_STAT_OSF  0x80

typedef enum { RTC_NONE, RTC_RX8025T, RTC_DS3231 } rtc_chip_t;

static rtc_chip_t s_chip;
static i2c_master_dev_handle_t s_dev;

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
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, n, I2C_MS);
}

static esp_err_t wr2(uint8_t reg, uint8_t a, uint8_t b, size_t n)
{
    const uint8_t tx[3] = {reg, a, b};
    return i2c_master_transmit(s_dev, tx, n + 1, I2C_MS);
}

static bool attach(i2c_master_bus_handle_t bus, uint8_t addr)
{
    if (i2c_master_probe(bus, addr, I2C_MS) != ESP_OK) {
        return false;
    }
    const i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = 100000,
    };
    return i2c_master_bus_add_device(bus, &dev, &s_dev) == ESP_OK;
}

esp_err_t board_rtc_init(void)
{
    if (s_chip != RTC_NONE) {
        return ESP_OK;
    }
    i2c_master_bus_handle_t bus;
    if (board_i2c_bus(&bus) == ESP_OK) {
        if (attach(bus, RX8025_ADDR)) {
            s_chip = RTC_RX8025T;
            ESP_LOGI(TAG, "RX8025T found");
        } else if (attach(bus, DS3231_ADDR)) {
            s_chip = RTC_DS3231;
            ESP_LOGI(TAG, "DS3231 found");
        }
    }
    if (s_chip == RTC_NONE) {
        ESP_LOGW(TAG, "no RTC chip on the I2C bus: the clock is lost at power off");
    }
    return ESP_OK;
}

esp_err_t board_rtc_read(struct tm *out, bool *valid)
{
    ESP_RETURN_ON_FALSE(out && valid, ESP_ERR_INVALID_ARG, TAG, "no output");
    if (s_chip == RTC_NONE) {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        const time_t t = tv.tv_sec;
        gmtime_r(&t, out);
        *valid = t >= VALID_FROM;
        return ESP_OK;
    }
    uint8_t r[7], st;
    ESP_RETURN_ON_ERROR(rd(REG_TIME, r, sizeof(r)), TAG, "read time");
    const bool rx = s_chip == RTC_RX8025T;
    ESP_RETURN_ON_ERROR(rd(rx ? RX_REG_FLAG : DS_REG_STAT, &st, 1), TAG, "read flags");
    memset(out, 0, sizeof(*out));
    out->tm_sec = unbcd(r[0] & 0x7F);
    out->tm_min = unbcd(r[1] & 0x7F);
    out->tm_hour = unbcd(r[2] & 0x3F);
    out->tm_mday = unbcd(r[4] & 0x3F);
    out->tm_mon = unbcd(r[5] & 0x1F) - 1;
    out->tm_year = unbcd(r[6]) + 100;
    const bool stopped = rx ? (st & RX_FLAG_VLF) : (st & DS_STAT_OSF) || (r[2] & 0x40);
    *valid = !stopped && out->tm_sec < 60 && out->tm_min < 60 && out->tm_hour < 24 && out->tm_mday >= 1 &&
             out->tm_mday <= 31 && out->tm_mon >= 0 && out->tm_mon < 12 && out->tm_year >= 125;
    return ESP_OK;
}

esp_err_t board_rtc_write(const struct tm *tm)
{
    ESP_RETURN_ON_FALSE(tm, ESP_ERR_INVALID_ARG, TAG, "no time");
    ESP_RETURN_ON_FALSE(tm->tm_year >= 100 && tm->tm_year < 200, ESP_ERR_INVALID_ARG, TAG, "year");
    if (s_chip == RTC_NONE) {
        return ESP_OK; /* machine_clock sets the system clock before it calls this, and that is the RTC here */
    }
    const bool rx = s_chip == RTC_RX8025T;
    const uint8_t w[8] = {REG_TIME,
                          bcd(tm->tm_sec),
                          bcd(tm->tm_min),
                          bcd(tm->tm_hour),
                          rx ? (uint8_t)(1u << (tm->tm_wday % 7)) : (uint8_t)(tm->tm_wday + 1),
                          bcd(tm->tm_mday),
                          bcd(tm->tm_mon + 1),
                          bcd(tm->tm_year - 100)};
    ESP_RETURN_ON_ERROR(i2c_master_transmit(s_dev, w, sizeof(w), I2C_MS), TAG, "write time");
    if (rx) {
        /* Clear VLF, VDET and the alarm/timer flags; in the extension register TEST must stay 0. */
        uint8_t ext;
        ESP_RETURN_ON_ERROR(rd(RX_REG_EXT, &ext, 1), TAG, "read ext");
        ESP_RETURN_ON_ERROR(wr2(RX_REG_EXT, ext & 0x7F, 0x00, 2), TAG, "clear flags");
    } else {
        uint8_t st;
        ESP_RETURN_ON_ERROR(rd(DS_REG_STAT, &st, 1), TAG, "read status");
        ESP_RETURN_ON_ERROR(wr2(DS_REG_STAT, (uint8_t)(st & ~DS_STAT_OSF), 0, 1), TAG, "clear OSF");
    }
    return ESP_OK;
}
