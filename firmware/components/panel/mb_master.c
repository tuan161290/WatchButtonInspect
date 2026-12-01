/*
 * Modbus RTU master, protocol only (mb_master.h).
 */

#include "mb_master.h"

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static int add_crc(uint8_t *buf, int n)
{
    const uint16_t crc = mbm_crc16(buf, n);
    buf[n] = (uint8_t)crc;
    buf[n + 1] = (uint8_t)(crc >> 8);
    return n + 2;
}

uint16_t mbm_crc16(const uint8_t *p, int n)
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

int mbm_req_read_regs(uint8_t *buf, uint8_t id, uint16_t addr, uint16_t n)
{
    buf[0] = id;
    buf[1] = 3;
    put16(buf + 2, addr);
    put16(buf + 4, n);
    return add_crc(buf, 6);
}

int mbm_req_rw_regs(uint8_t *buf, uint8_t id, uint16_t rd_addr, uint16_t rd_n, uint16_t wr_addr, uint16_t wr_n,
                    const uint16_t *wr)
{
    buf[0] = id;
    buf[1] = 23;
    put16(buf + 2, rd_addr);
    put16(buf + 4, rd_n);
    put16(buf + 6, wr_addr);
    put16(buf + 8, wr_n);
    buf[10] = (uint8_t)(2 * wr_n);
    for (int i = 0; i < wr_n; i++) {
        put16(buf + 11 + 2 * i, wr[i]);
    }
    return add_crc(buf, 11 + 2 * wr_n);
}

int mbm_reply_len(const uint8_t *buf, int len)
{
    if (len < 3) {
        return 3;
    }
    return (buf[1] & 0x80) ? 5 : 5 + buf[2];
}

mbm_result_t mbm_parse_regs(const uint8_t *buf, int len, uint8_t id, uint8_t fc, uint16_t n, uint16_t *out,
                            uint8_t *exc)
{
    if (len < mbm_reply_len(buf, len)) {
        return MBM_INCOMPLETE;
    }
    if (len != mbm_reply_len(buf, len)) {
        return MBM_ERR_FRAME;
    }
    if (mbm_crc16(buf, len - 2) != (uint16_t)(buf[len - 2] | (buf[len - 1] << 8))) {
        return MBM_ERR_CRC;
    }
    if (buf[0] != id) {
        return MBM_ERR_FRAME;
    }
    if (buf[1] == (uint8_t)(fc | 0x80)) {
        if (exc) {
            *exc = buf[2];
        }
        return MBM_ERR_EXCEPTION;
    }
    if (buf[1] != fc || buf[2] != 2 * n) {
        return MBM_ERR_FRAME;
    }
    for (int i = 0; i < n; i++) {
        out[i] = (uint16_t)((buf[3 + 2 * i] << 8) | buf[4 + 2 * i]);
    }
    return MBM_OK;
}

const char *mbm_result_text(mbm_result_t r)
{
    switch (r) {
    case MBM_OK:            return "ok";
    case MBM_INCOMPLETE:    return "incomplete";
    case MBM_ERR_CRC:       return "bad CRC";
    case MBM_ERR_FRAME:     return "malformed reply";
    case MBM_ERR_EXCEPTION: return "exception";
    case MBM_ERR_TIMEOUT:   return "no reply";
    default:                return "?";
    }
}
