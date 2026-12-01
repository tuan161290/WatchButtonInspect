/*
 * Modbus RTU slave of the IO board: the register map of mb_slave.h. Plain C, no HAL.
 */

#include "mb_slave.h"
#include <string.h>

#define EX_FUNCTION 1
#define EX_ADDRESS  2
#define EX_VALUE    3

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((p[0] << 8) | p[1]);
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

uint16_t mb_crc16(const uint8_t *p, int n)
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

void mb_slave_init(mb_slave_t *s)
{
    s->outputs = 0;
    s->wdt_ms = 0;
    s->wdt_trips = 0;
    s->frames = 0;
    s->errors = 0;
    s->write_outputs(0);
}

static void set_outputs(mb_slave_t *s, uint16_t bits)
{
    s->outputs = bits;
    s->write_outputs(bits);
}

void mb_slave_wdt_trip(mb_slave_t *s)
{
    set_outputs(s, 0);
    s->wdt_trips++;
}

static uint16_t reg_read(mb_slave_t *s, uint16_t a)
{
    switch (a) {
    case MB_REG_OUTPUTS:   return s->outputs;
    case MB_REG_WDT_MS:    return s->wdt_ms;
    case MB_REG_INPUTS:    return s->read_inputs();
    case MB_REG_WDT_TRIPS: return s->wdt_trips;
    case MB_REG_VERSION:   return MB_IO_BOARD_VERSION;
    case MB_REG_FRAMES:    return s->frames;
    case MB_REG_ERRORS:    return s->errors;
    default:               return 0;
    }
}

/* Writes registers [a, a + n) from big-endian data; the range was checked. */
static void reg_write(mb_slave_t *s, uint16_t a, uint16_t n, const uint8_t *data)
{
    for (uint16_t i = 0; i < n; i++) {
        const uint16_t v = get16(data + 2 * i);
        if (a + i == MB_REG_OUTPUTS) {
            set_outputs(s, v);
        } else if (a + i == MB_REG_WDT_MS) {
            s->wdt_ms = v;
        }
    }
}

static int exception(uint8_t *resp, uint8_t fc, uint8_t code)
{
    resp[1] = (uint8_t)(fc | 0x80);
    resp[2] = code;
    return 3;
}

/* Bits [a, a + n) of `word` packed LSB first into resp[3..]; returns the PDU length. */
static int bits_reply(uint8_t *resp, uint16_t word, uint16_t a, uint16_t n)
{
    const uint8_t bytes = (uint8_t)((n + 7) / 8);
    resp[2] = bytes;
    memset(resp + 3, 0, bytes);
    for (uint16_t i = 0; i < n; i++) {
        if ((word >> (a + i)) & 1) {
            resp[3 + i / 8] |= (uint8_t)(1 << (i % 8));
        }
    }
    return 3 + bytes;
}

static int regs_reply(mb_slave_t *s, uint8_t *resp, uint16_t a, uint16_t n)
{
    resp[2] = (uint8_t)(2 * n);
    for (uint16_t i = 0; i < n; i++) {
        put16(resp + 3 + 2 * i, reg_read(s, (uint16_t)(a + i)));
    }
    return 3 + 2 * n;
}

/* PDU handling: `req` holds address and function, `len` excludes the CRC. Returns the reply
 * length without CRC (resp[0] and resp[1] are set by the caller), 0 for no reply. */
static int handle(mb_slave_t *s, const uint8_t *req, int len, uint8_t *resp)
{
    const uint8_t fc = req[1];
    const uint16_t a = len >= 4 ? get16(req + 2) : 0;
    const uint16_t n = len >= 6 ? get16(req + 4) : 0;

    switch (fc) {
    case 1:  /* read coils */
    case 2:  /* read discrete inputs */
        if (len != 6 || n < 1 || n > 2000) {
            return exception(resp, fc, EX_VALUE);
        }
        if (a + n > MB_BITS) {
            return exception(resp, fc, EX_ADDRESS);
        }
        return bits_reply(resp, fc == 1 ? s->outputs : s->read_inputs(), a, n);

    case 3:  /* read holding registers */
    case 4:  /* read input registers: the same table */
        if (len != 6 || n < 1 || n > 125) {
            return exception(resp, fc, EX_VALUE);
        }
        if (a + n > MB_REG_COUNT) {
            return exception(resp, fc, EX_ADDRESS);
        }
        return regs_reply(s, resp, a, n);

    case 5:  /* write single coil: value 0xFF00 or 0x0000 */
        if (len != 6 || (n != 0xFF00 && n != 0x0000)) {
            return exception(resp, fc, EX_VALUE);
        }
        if (a >= MB_BITS) {
            return exception(resp, fc, EX_ADDRESS);
        }
        set_outputs(s, n ? (uint16_t)(s->outputs | (1u << a)) : (uint16_t)(s->outputs & ~(1u << a)));
        memcpy(resp + 2, req + 2, 4);
        return 6;

    case 6:  /* write single register */
        if (len != 6) {
            return exception(resp, fc, EX_VALUE);
        }
        if (a >= MB_REG_WRITABLE) {
            return exception(resp, fc, EX_ADDRESS);
        }
        reg_write(s, a, 1, req + 4);
        memcpy(resp + 2, req + 2, 4);
        return 6;

    case 15: { /* write multiple coils */
        if (len < 7 || n < 1 || n > 1968 || req[6] != (n + 7) / 8 || len != 7 + req[6]) {
            return exception(resp, fc, EX_VALUE);
        }
        if (a + n > MB_BITS) {
            return exception(resp, fc, EX_ADDRESS);
        }
        uint16_t out = s->outputs;
        for (uint16_t i = 0; i < n; i++) {
            const uint16_t m = (uint16_t)(1u << (a + i));
            out = ((req[7 + i / 8] >> (i % 8)) & 1) ? (uint16_t)(out | m) : (uint16_t)(out & ~m);
        }
        set_outputs(s, out);
        memcpy(resp + 2, req + 2, 4);
        return 6;
    }

    case 16: /* write multiple registers */
        if (len < 7 || n < 1 || n > 123 || req[6] != 2 * n || len != 7 + req[6]) {
            return exception(resp, fc, EX_VALUE);
        }
        if (a + n > MB_REG_WRITABLE) {
            return exception(resp, fc, EX_ADDRESS);
        }
        reg_write(s, a, n, req + 7);
        memcpy(resp + 2, req + 2, 4);
        return 6;

    case 23: { /* read/write multiple registers: write first, then read */
        if (len < 11) {
            return exception(resp, fc, EX_VALUE);
        }
        const uint16_t wa = get16(req + 6), wn = get16(req + 8);
        if (n < 1 || n > 125 || wn < 1 || wn > 121 || req[10] != 2 * wn || len != 11 + req[10]) {
            return exception(resp, fc, EX_VALUE);
        }
        if (a + n > MB_REG_COUNT || wa + wn > MB_REG_WRITABLE) {
            return exception(resp, fc, EX_ADDRESS);
        }
        reg_write(s, wa, wn, req + 11);
        return regs_reply(s, resp, a, n);
    }

    default:
        return exception(resp, fc, EX_FUNCTION);
    }
}

int mb_slave_frame(mb_slave_t *s, const uint8_t *req, int len, uint8_t *resp, bool *valid)
{
    *valid = false;
    if (len < 4 || len > MB_FRAME_MAX) {
        s->errors++;
        return 0;
    }
    if (mb_crc16(req, len - 2) != (uint16_t)(req[len - 2] | (req[len - 1] << 8))) {
        s->errors++;
        return 0;
    }
    const uint8_t addr = req[0];
    if (addr != s->id && addr != 0) {
        return 0; /* another slave's frame */
    }
    *valid = true;
    s->frames++;
    const uint8_t fc = req[1];
    if (addr == 0 && fc != 5 && fc != 6 && fc != 15 && fc != 16) {
        return 0; /* broadcast: only writes, never a reply */
    }
    resp[0] = s->id;
    resp[1] = fc;
    const int n = handle(s, req, len - 2, resp);
    if (addr == 0 || n == 0) {
        return 0;
    }
    const uint16_t crc = mb_crc16(resp, n);
    resp[n] = (uint8_t)crc;
    resp[n + 1] = (uint8_t)(crc >> 8);
    return n + 2;
}
