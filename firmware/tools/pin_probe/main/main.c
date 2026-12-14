/*
 * Pin probe for the Guition JC1060P470C (ESP32-P4 silicon v1.x): finds out what is wired to the
 * free pins of header JP1, and to J5 (UART1 / RS485) and CN2 (UART0), before the machine firmware
 * is set up for the board. Commands on the USB-Serial-JTAG console:
 *
 *   levels      every pin read with the internal pull-up, then with the pull-down:
 *               "free" follows the pulls (nothing, or a device input), "held HIGH" / "held LOW"
 *               (a device output, or a strong pull resistor), "toggling"
 *   iob [all]   looks for the IO board (Modbus RTU address 1, 115200 8N1): a FC 3 read of
 *               registers 2..4 on every TX/RX pair (TX on a free pin, RX on a held-high pin; with
 *               "all", TX on any pin that is not held low). Reads only, never writes the outputs.
 *   ads [all]   looks for the ADS1220: bit-banged SPI mode 1 on every SCLK/DIN/DOUT/CS order of the
 *               free header pins (with "all", the held-high ones too), register 0 written and read
 *               back twice; then DRDY. Runs "iob" first, so the IO board's pins are left alone.
 *   drdy [g]    after "ads": continuous conversions for 1 s, counts the falls of GPIO g (20 for DRDY)
 *   i2c         scans the I2C bus (GPIO7 SDA, GPIO8 SCL)
 *   rtc         time and flags of the board's RX8025T (0x32)
 *   watch [s]   counts the edges on every pin for s seconds (scan a QR code meanwhile)
 *
 * A probe drives only with the weakest drive strength (about 5 mA), and by default only pins that
 * "levels" found free, so a wrong guess does not fight a device output.
 */

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_console.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef struct {
    int gpio;
    const char *where;
    bool header; /* on JP1: the SPI search may drive it */
} pin_t;

static const pin_t PINS[] = {
    {1, "JP1-7", true},
    {2, "JP1-9", true},
    {3, "JP1-11", true},
    {4, "JP1-13", true},
    {5, "JP1-15", true},
    {20, "JP1-17", true},
    {32, "JP1-19", true},
    {33, "JP1-21", true},
    {45, "JP1-14", true},
    {46, "JP1-12", true},
    {47, "JP1-10", true},
    {26, "J5-2 TX1 (MAX485 DI)", false},
    {27, "J5-3 RX1 (MAX485 RO)", false},
    {37, "CN2 UART0 TX", false},
    {38, "CN2 UART0 RX", false},
};
#define N_PINS ((int)(sizeof(PINS) / sizeof(PINS[0])))

typedef enum { CLS_UNKNOWN, CLS_FREE, CLS_HIGH, CLS_LOW, CLS_TOGGLE, CLS_ODD } cls_t;

static const char *const CLS_TEXT[] = {
    "?", "free", "held HIGH", "held LOW", "toggling", "odd (low with pull-up, high with pull-down)",
};

#define IOB_ID      1
#define IOB_UART    UART_NUM_1
#define SAMPLES     50
#define I2C_SDA     7
#define I2C_SCL     8
#define RTC_ADDR    0x32

static cls_t s_cls[N_PINS];
static bool s_levels_done;
static bool s_iob_done;
static int s_iob_tx = -1, s_iob_rx = -1;
static i2c_master_bus_handle_t s_i2c;
static volatile uint32_t s_edges[N_PINS];

static const char *where(int gpio)
{
    for (int i = 0; i < N_PINS; i++) {
        if (PINS[i].gpio == gpio) {
            return PINS[i].where;
        }
    }
    return "?";
}

static void pin_input(int gpio, bool pull_up)
{
    gpio_set_direction(gpio, GPIO_MODE_INPUT);
    gpio_set_pull_mode(gpio, pull_up ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
}

static void pin_output(int gpio, int level)
{
    gpio_set_drive_capability(gpio, GPIO_DRIVE_CAP_0);
    gpio_set_pull_mode(gpio, GPIO_FLOATING);
    gpio_set_level(gpio, level);
    gpio_set_direction(gpio, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_drive_capability(gpio, GPIO_DRIVE_CAP_0);
}

static int count_high(int gpio)
{
    int hi = 0;
    for (int i = 0; i < SAMPLES; i++) {
        hi += gpio_get_level(gpio);
        esp_rom_delay_us(100);
    }
    return hi;
}

/* ---------------------------------------------------------------- levels */

static void levels(bool print)
{
    for (int i = 0; i < N_PINS; i++) {
        const int g = PINS[i].gpio;
        pin_input(g, true);
        vTaskDelay(pdMS_TO_TICKS(3));
        const int up = count_high(g);
        pin_input(g, false);
        vTaskDelay(pdMS_TO_TICKS(3));
        const int dn = count_high(g);
        pin_input(g, true);
        cls_t c;
        if (up == SAMPLES && dn == 0) {
            c = CLS_FREE;
        } else if (up == SAMPLES && dn == SAMPLES) {
            c = CLS_HIGH;
        } else if (up == 0 && dn == 0) {
            c = CLS_LOW;
        } else if (up == 0 && dn == SAMPLES) {
            c = CLS_ODD;
        } else {
            c = CLS_TOGGLE;
        }
        s_cls[i] = c;
        if (print) {
            printf("GPIO%-2d %-22s pull-up %2d/%d high, pull-down %2d/%d high: %s\n", g, PINS[i].where, up, SAMPLES,
                   dn, SAMPLES, CLS_TEXT[c]);
        }
    }
    s_levels_done = true;
}

static void need_levels(void)
{
    if (!s_levels_done) {
        levels(false);
    }
}

static int cmd_levels(int argc, char **argv)
{
    levels(true);
    return 0;
}

/* ---------------------------------------------------------------- IO board */

static uint16_t crc16(const uint8_t *p, int n)
{
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < n; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static bool iob_try(int tx, int rx, uint16_t regs[3])
{
    gpio_set_drive_capability(tx, GPIO_DRIVE_CAP_0);
    uart_set_pin(IOB_UART, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    gpio_set_drive_capability(tx, GPIO_DRIVE_CAP_0);
    vTaskDelay(pdMS_TO_TICKS(3));
    uart_flush_input(IOB_UART);
    uint8_t req[8] = {IOB_ID, 3, 0, 2, 0, 3}; /* FC 3: registers 2..4 (inputs, watchdog trips, version) */
    const uint16_t c = crc16(req, 6);
    req[6] = (uint8_t)(c & 0xFF);
    req[7] = (uint8_t)(c >> 8);
    uart_write_bytes(IOB_UART, req, sizeof(req));
    uart_wait_tx_done(IOB_UART, pdMS_TO_TICKS(20));
    uint8_t rsp[16];
    const int n = uart_read_bytes(IOB_UART, rsp, 11, pdMS_TO_TICKS(40));
    pin_input(tx, true); /* off the UART again: the next pair may use another TX pin */
    if (n != 11 || rsp[0] != IOB_ID || rsp[1] != 3 || rsp[2] != 6 ||
        crc16(rsp, 9) != (uint16_t)(rsp[9] | rsp[10] << 8)) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        regs[i] = (uint16_t)(rsp[3 + 2 * i] << 8 | rsp[4 + 2 * i]);
    }
    return true;
}

static void iob(bool all, bool print)
{
    need_levels();
    s_iob_tx = s_iob_rx = -1;
    int tries = 0;
    for (int r = 0; r < N_PINS && s_iob_tx < 0; r++) {
        if (s_cls[r] != CLS_HIGH && !(all && s_cls[r] != CLS_LOW)) {
            continue; /* the board's TX idles high */
        }
        for (int t = 0; t < N_PINS && s_iob_tx < 0; t++) {
            if (t == r || PINS[t].gpio == 27 || PINS[t].gpio == 38) {
                continue; /* 27 and 38 are inputs of the board's own MAX485 / UART0 wiring */
            }
            if (s_cls[t] != CLS_FREE && !(all && s_cls[t] != CLS_LOW && s_cls[t] != CLS_TOGGLE)) {
                continue;
            }
            uint16_t regs[3];
            tries++;
            if (iob_try(PINS[t].gpio, PINS[r].gpio, regs)) {
                s_iob_tx = PINS[t].gpio;
                s_iob_rx = PINS[r].gpio;
                if (print) {
                    printf("IO board ANSWERS: ESP TX GPIO%d (%s) -> board RX, ESP RX GPIO%d (%s) <- board TX\n",
                           s_iob_tx, where(s_iob_tx), s_iob_rx, where(s_iob_rx));
                    printf("  inputs 0x%04X, watchdog trips %u, version 0x%04X\n", regs[0], regs[1], regs[2]);
                    printf("  IN0 EMG %d, IN2 START L %d, IN4 START R %d, IN10 STOP %d, IN12 RESET %d, IN14 WATCH %d\n",
                           regs[0] >> 0 & 1, regs[0] >> 2 & 1, regs[0] >> 4 & 1, regs[0] >> 10 & 1, regs[0] >> 12 & 1,
                           regs[0] >> 14 & 1);
                }
            }
        }
    }
    s_iob_done = true;
    if (print && s_iob_tx < 0) {
        printf("IO board: no answer (%d TX/RX pairs tried)%s\n", tries, all ? "" : "; 'iob all' tries more pairs");
    }
}

static int cmd_iob(int argc, char **argv)
{
    iob(argc > 1 && strcmp(argv[1], "all") == 0, true);
    return 0;
}

/* ---------------------------------------------------------------- ADS1220 */

static int s_sclk, s_din, s_dout, s_cs;
static int s_ads[4] = {-1, -1, -1, -1}; /* SCLK, DIN, DOUT, CS of the last 'ads' that answered */

static uint8_t spi_byte(uint8_t v)
{
    /* Mode 1: the ADS1220 shifts DOUT out on the rising edge and latches DIN on the falling edge. */
    uint8_t r = 0;
    for (int b = 7; b >= 0; b--) {
        gpio_set_level(s_sclk, 1);
        gpio_set_level(s_din, (v >> b) & 1);
        esp_rom_delay_us(2);
        r = (uint8_t)(r << 1 | gpio_get_level(s_dout));
        gpio_set_level(s_sclk, 0);
        esp_rom_delay_us(2);
    }
    return r;
}

static void cs_level(int level)
{
    gpio_set_level(s_cs, level);
    esp_rom_delay_us(2);
}

static void ads_pins_on(void)
{
    pin_output(s_cs, 1);
    pin_output(s_sclk, 0);
    pin_output(s_din, 0);
    pin_input(s_dout, false); /* pull-down: nothing there reads 0x00 */
    esp_rom_delay_us(20);
}

static void ads_pins_off(void)
{
    pin_input(s_cs, true);
    pin_input(s_sclk, true);
    pin_input(s_din, true);
    pin_input(s_dout, true);
}

static void ads_reset(void)
{
    cs_level(0);
    spi_byte(0x06);
    cs_level(1);
    esp_rom_delay_us(300); /* 50 us + 32 clocks of the 4.096 MHz oscillator */
}

static bool ads_try(void)
{
    ads_pins_on();
    ads_reset();
    static const uint8_t pat[2] = {0x5A, 0xA4};
    bool ok = true;
    for (int k = 0; k < 2 && ok; k++) {
        cs_level(0);
        spi_byte(0x40); /* WREG register 0, one byte */
        spi_byte(pat[k]);
        cs_level(1);
        cs_level(0);
        spi_byte(0x20); /* RREG register 0, one byte */
        const uint8_t r = spi_byte(0x00);
        cs_level(1);
        ok = r == pat[k];
    }
    ads_reset(); /* back to the power-up registers */
    ads_pins_off();
    return ok;
}

static int cmd_ads(int argc, char **argv)
{
    const bool all = argc > 1 && strcmp(argv[1], "all") == 0;
    need_levels();
    if (!s_iob_done) {
        iob(false, true);
    }
    int cand[N_PINS], n = 0;
    for (int i = 0; i < N_PINS; i++) {
        const int g = PINS[i].gpio;
        if (!PINS[i].header || g == s_iob_tx || g == s_iob_rx) {
            continue;
        }
        if (s_cls[i] == CLS_FREE || (all && s_cls[i] == CLS_HIGH)) {
            cand[n++] = g;
        }
    }
    printf("ADS1220: trying every SCLK/DIN/DOUT/CS order of %d pin(s):", n);
    for (int i = 0; i < n; i++) {
        printf(" %d", cand[i]);
    }
    printf("\n");
    int found = 0, tries = 0;
    int f_sclk = -1, f_din = -1, f_dout = -1, f_cs = -1;
    for (int a = 0; a < n; a++) {
        for (int b = 0; b < n; b++) {
            for (int c = 0; c < n; c++) {
                for (int d = 0; d < n; d++) {
                    if (a == b || a == c || a == d || b == c || b == d || c == d) {
                        continue;
                    }
                    s_sclk = cand[a];
                    s_din = cand[b];
                    s_dout = cand[c];
                    s_cs = cand[d];
                    if (++tries % 64 == 0) {
                        vTaskDelay(1);
                    }
                    if (ads_try()) {
                        if (found < 8) {
                            printf("  ANSWERS: SCLK GPIO%d (%s), DIN GPIO%d (%s), DOUT GPIO%d (%s), CS GPIO%d (%s)\n", s_sclk,
                                   where(s_sclk), s_din, where(s_din), s_dout, where(s_dout), s_cs, where(s_cs));
                        }
                        if (found++ == 0) {
                            f_sclk = s_sclk;
                            f_din = s_din;
                            f_dout = s_dout;
                            f_cs = s_cs;
                        }
                    }
                }
            }
        }
    }
    if (found == 0) {
        printf("ADS1220: no answer (%d orders tried)%s\n", tries, all ? "" : "; 'ads all' tries the held-high pins too");
        return 0;
    }
    if (found > 1) {
        printf("ADS1220: %d orders answer; more than one CS means CS is tied low on the module\n", found);
    }
    /* DRDY: a single conversion (20 SPS, about 50 ms), then which other pin goes low */
    s_sclk = f_sclk;
    s_din = f_din;
    s_dout = f_dout;
    s_cs = f_cs;
    ads_pins_on();
    ads_reset();
    int seen_low[N_PINS] = {0};
    cs_level(0);
    spi_byte(0x08); /* START/SYNC */
    cs_level(1);
    for (int ms = 0; ms < 200; ms++) {
        for (int i = 0; i < N_PINS; i++) {
            const int g = PINS[i].gpio;
            if (g == f_sclk || g == f_din || g == f_dout || g == f_cs || g == s_iob_tx || g == s_iob_rx) {
                continue;
            }
            if (s_cls[i] == CLS_HIGH && gpio_get_level(g) == 0) {
                seen_low[i]++;
            }
        }
        esp_rom_delay_us(1000);
    }
    ads_reset();
    ads_pins_off();
    bool drdy = false;
    for (int i = 0; i < N_PINS; i++) {
        if (seen_low[i]) {
            printf("  DRDY: GPIO%d (%s) went low after the conversion (%d ms of 200)\n", PINS[i].gpio, PINS[i].where,
                   seen_low[i]);
            drdy = true;
        }
    }
    if (!drdy) {
        printf("  DRDY: no held-high pin went low after a conversion; try 'drdy <gpio>'\n");
    }
    s_ads[0] = f_sclk;
    s_ads[1] = f_din;
    s_ads[2] = f_dout;
    s_ads[3] = f_cs;
    return 0;
}

/* Continuous conversions at 20 SPS for one second: a DRDY pin falls about 20 times, once per result. */
static int cmd_drdy(int argc, char **argv)
{
    const int g = argc > 1 ? atoi(argv[1]) : 20;
    if (s_ads[0] < 0) {
        printf("run 'ads' first\n");
        return 1;
    }
    s_sclk = s_ads[0];
    s_din = s_ads[1];
    s_dout = s_ads[2];
    s_cs = s_ads[3];
    ads_pins_on();
    pin_input(g, true);
    ads_reset();
    printf("GPIO%d (%s) after RESET: %d\n", g, where(g), gpio_get_level(g));
    cs_level(0);
    spi_byte(0x44); /* WREG register 1: 20 SPS, normal mode, continuous */
    spi_byte(0x04);
    cs_level(1);
    cs_level(0);
    spi_byte(0x08); /* START/SYNC */
    cs_level(1);
    int falls = 0, prev = gpio_get_level(g);
    int32_t first = 0, last = 0;
    for (int t = 0; t < 10000; t++) { /* 1 s in 100 us steps */
        const int v = gpio_get_level(g);
        if (prev == 1 && v == 0) {
            falls++;
            cs_level(0);
            spi_byte(0x10); /* RDATA: reading the result lets DRDY go high again */
            int32_t x = spi_byte(0) << 16;
            x |= spi_byte(0) << 8;
            x |= spi_byte(0);
            cs_level(1);
            if (x & 0x800000) {
                x -= 0x1000000;
            }
            if (falls == 1) {
                first = x;
            }
            last = x;
        }
        prev = gpio_get_level(g);
        esp_rom_delay_us(100);
    }
    ads_reset();
    ads_pins_off();
    pin_input(g, true);
    printf("GPIO%d fell %d time(s) in 1 s (20 expected for DRDY); first result %ld, last %ld\n", g, falls, (long)first,
           (long)last);
    return 0;
}

/* ---------------------------------------------------------------- I2C, RTC */

static bool i2c_bus(void)
{
    if (s_i2c) {
        return true;
    }
    const i2c_master_bus_config_t cfg = {
        .i2c_port = -1,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false, /* the board has 5.1 k / 2.2 k pull-ups */
    };
    if (i2c_new_master_bus(&cfg, &s_i2c) != ESP_OK) {
        printf("I2C bus: could not be set up\n");
        return false;
    }
    return true;
}

static const char *i2c_name(int a)
{
    switch (a) {
    case 0x14:
    case 0x5D: return "GT911 touch";
    case 0x18: return "ES8311 audio codec";
    case 0x32: return "RX8025T clock (on the board)";
    case 0x36: return "OV02C10 camera";
    case 0x57: return "AT24C32 EEPROM (DS3231 module)";
    case 0x68: return "DS3231 clock module";
    default: return "";
    }
}

static int cmd_i2c(int argc, char **argv)
{
    if (!i2c_bus()) {
        return 1;
    }
    int n = 0;
    for (int a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(s_i2c, (uint16_t)a, 20) == ESP_OK) {
            printf("  0x%02X %s\n", a, i2c_name(a));
            n++;
        }
    }
    printf("I2C: %d device(s)\n", n);
    return 0;
}

static int cmd_rtc(int argc, char **argv)
{
    if (!i2c_bus()) {
        return 1;
    }
    static i2c_master_dev_handle_t dev;
    if (!dev) {
        const i2c_device_config_t dc = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = RTC_ADDR,
            .scl_speed_hz = 100000,
        };
        if (i2c_master_bus_add_device(s_i2c, &dc, &dev) != ESP_OK) {
            printf("RTC: could not add the device\n");
            return 1;
        }
    }
    uint8_t reg = 0x00, t[7], f[3];
    if (i2c_master_transmit_receive(dev, &reg, 1, t, sizeof(t), 50) != ESP_OK) {
        printf("RTC: no answer at 0x%02X\n", RTC_ADDR);
        return 1;
    }
    reg = 0x0D;
    if (i2c_master_transmit_receive(dev, &reg, 1, f, sizeof(f), 50) != ESP_OK) {
        printf("RTC: flags not read\n");
        return 1;
    }
    printf("RTC: 20%02x-%02x-%02x %02x:%02x:%02x; extension 0x%02X, flags 0x%02X (VLF %d: clock stopped or battery low "
           "since the flag was last cleared; VDET %d), control 0x%02X\n",
           t[6], t[5] & 0x1F, t[4] & 0x3F, t[2] & 0x3F, t[1] & 0x7F, t[0] & 0x7F, f[0], f[1], (f[1] >> 1) & 1, f[1] & 1,
           f[2]);
    return 0;
}

/* ---------------------------------------------------------------- watch */

static void IRAM_ATTR edge_isr(void *arg)
{
    s_edges[(int)arg]++;
}

static int cmd_watch(int argc, char **argv)
{
    int s = argc > 1 ? atoi(argv[1]) : 10;
    if (s < 1 || s > 120) {
        s = 10;
    }
    static bool isr_service;
    if (!isr_service) {
        gpio_install_isr_service(0);
        isr_service = true;
    }
    for (int i = 0; i < N_PINS; i++) {
        s_edges[i] = 0;
        pin_input(PINS[i].gpio, true);
        gpio_set_intr_type(PINS[i].gpio, GPIO_INTR_ANYEDGE);
        gpio_isr_handler_add(PINS[i].gpio, edge_isr, (void *)i);
        gpio_intr_enable(PINS[i].gpio);
    }
    printf("Watching %d s (pull-ups on)...\n", s);
    vTaskDelay(pdMS_TO_TICKS(s * 1000));
    int n = 0;
    for (int i = 0; i < N_PINS; i++) {
        gpio_intr_disable(PINS[i].gpio);
        gpio_isr_handler_remove(PINS[i].gpio);
        gpio_set_intr_type(PINS[i].gpio, GPIO_INTR_DISABLE);
        if (s_edges[i]) {
            printf("  GPIO%-2d %-22s %lu edge(s)\n", PINS[i].gpio, PINS[i].where, (unsigned long)s_edges[i]);
            n++;
        }
    }
    printf("Watch: %d pin(s) moved\n", n);
    return 0;
}

/* ---------------------------------------------------------------- main */

static void reg(const char *name, const char *help, esp_console_cmd_func_t f)
{
    const esp_console_cmd_t c = {.command = name, .help = help, .func = f};
    ESP_ERROR_CHECK(esp_console_cmd_register(&c));
}

void app_main(void)
{
    esp_log_level_set("gpio", ESP_LOG_WARN);
    for (int i = 0; i < N_PINS; i++) {
        gpio_reset_pin(PINS[i].gpio);
        pin_input(PINS[i].gpio, true);
    }
    const uart_config_t uc = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(IOB_UART, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(IOB_UART, &uc));

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t rc = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    rc.prompt = "probe>";
    rc.task_stack_size = 8192;
    esp_console_dev_usb_serial_jtag_config_t jc = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&jc, &rc, &repl));
    ESP_ERROR_CHECK(esp_console_register_help_command());
    reg("levels", "Each free pin read with the pull-up, then the pull-down", cmd_levels);
    reg("iob", "Look for the IO board (Modbus read only): 'iob' or 'iob all'", cmd_iob);
    reg("ads", "Look for the ADS1220 (runs 'iob' first): 'ads' or 'ads all'", cmd_ads);
    reg("drdy", "Continuous conversions for 1 s, count the falls of a pin: 'drdy 20'", cmd_drdy);
    reg("i2c", "Scan the I2C bus (GPIO7/8)", cmd_i2c);
    reg("rtc", "Time and flags of the RX8025T", cmd_rtc);
    reg("watch", "Count the edges on every pin: 'watch 10' (seconds)", cmd_watch);
    printf("\nJC1060P470C pin probe. Commands: levels, iob, ads, i2c, rtc, watch\n");
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
