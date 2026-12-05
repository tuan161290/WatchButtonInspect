/*
 * Modbus RTU slave of the IO board (STM32F100C8T6), protocol only: plain C, no HAL, so the PC test
 * (firmware/test/mb_test.c) runs it against the master of the ESP32-P4 (firmware/components/panel).
 *
 * Serial line: USART1 (PA9 TX, PA10 RX), 115200 baud, 8 data bits, no parity, 1 stop bit; slave
 * address 1 (modbus.h). Addresses below are the protocol addresses, from 0.
 *
 * Coils (FC 1 read, FC 5 write one, FC 15 write several):
 *   0..15   OUT0..OUT15, 1 = output on (13 and 15 do nothing: TX and RX activity, modbus.h)
 * Discrete inputs (FC 2):
 *   0..15   IN0..IN15 pin level, 1 = pin high = the input is on (24 V on the terminal; from the
 *           press firmware of this board, e.g. PressBodyV5.2: EMG_BUTTON == ON is the closed NC
 *           contact; not measured on this board yet). IN6 and IN8 do not exist (their pins are
 *           USART1) and read 0.
 * Registers (FC 3 and FC 4 read the same table; FC 6, FC 16 and FC 23 write the R/W ones):
 *   0  OUTPUTS    R/W  bit n = OUTn
 *   1  WDT_MS     R/W  communication watchdog: no valid request for this long (ms) switches every
 *                      output off once; 0 = off (the power-up value). The master writes it in every
 *                      request, so it is back on at once if the board resets.
 *   2  INPUTS     R    bit n = INn, as the discrete inputs
 *   3  WDT_TRIPS  R    times the watchdog switched the outputs off since power-up
 *   4  VERSION    R    firmware version, 0xMMmm
 *   5  FRAMES     R    valid requests received (addressed to this slave or broadcast), wraps
 *   6  ERRORS     R    frames dropped for a bad CRC or a length under 4 bytes, wraps
 *
 * FC 23 (read/write multiple registers) writes first, then reads: one request per cycle sets the
 * outputs and returns the inputs. Exceptions: 1 illegal function, 2 illegal data address (range
 * outside the table, or a write to a read-only register), 3 illegal data value (quantity, byte
 * count or frame length). Broadcast (address 0): writes are done, nothing is answered.
 */

#ifndef MB_SLAVE_H
#define MB_SLAVE_H

#include <stdbool.h>
#include <stdint.h>

#define MB_FRAME_MAX 256

#define MB_REG_OUTPUTS   0
#define MB_REG_WDT_MS    1
#define MB_REG_INPUTS    2
#define MB_REG_WDT_TRIPS 3
#define MB_REG_VERSION   4
#define MB_REG_FRAMES    5
#define MB_REG_ERRORS    6
#define MB_REG_COUNT     7
#define MB_REG_WRITABLE  2 /* registers 0 and 1 */
#define MB_BITS          16

#define MB_IO_BOARD_VERSION 0x0101 /* 1.01 (2026-12-05): OUT13 / OUT15 = TX / RX activity */

typedef struct {
    uint8_t id;                          /*!< Slave address, 1..247 */
    uint16_t (*read_inputs)(void);       /*!< IN0..IN15 pin levels */
    void (*write_outputs)(uint16_t bits); /*!< Drive OUT0..OUT15 */
    /* State, owned by mb_slave.c (read by the HAL side) */
    uint16_t outputs;
    uint16_t wdt_ms;
    uint16_t wdt_trips;
    uint16_t frames;
    uint16_t errors;
} mb_slave_t;

/** Power-up state: outputs off, watchdog off, counters 0. Fill id and the callbacks first. */
void mb_slave_init(mb_slave_t *s);

/**
 * Handle one received frame (address, function, data, CRC).
 * @param valid set true when the frame was for this slave (or broadcast) with a good CRC: the
 *              watchdog counts from there
 * @return length of the reply written to `resp` (MB_FRAME_MAX bytes), 0 for no reply
 */
int mb_slave_frame(mb_slave_t *s, const uint8_t *req, int len, uint8_t *resp, bool *valid);

/** Watchdog expiry (HAL side): every output off, WDT_TRIPS + 1. */
void mb_slave_wdt_trip(mb_slave_t *s);

uint16_t mb_crc16(const uint8_t *p, int n);

#endif /* MB_SLAVE_H */
