/*
 * PC test of the Modbus link between the module and the IO board: the master of
 * components/panel/mb_master.c against the slave of stm32/io_board/Src/mb_slave.c, frame by
 * frame, with no UART. Built and run by run_test.py.
 */

#include <stdio.h>
#include <string.h>
#include "mb_master.h"
#include "mb_slave.h"

static int s_checks, s_fails;

#define CHECK(cond)                                                                                                    \
    do {                                                                                                               \
        s_checks++;                                                                                                    \
        if (!(cond)) {                                                                                                 \
            s_fails++;                                                                                                 \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                                     \
        }                                                                                                              \
    } while (0)

/* ---- Fake board pins ---- */

static uint16_t s_pins_in;
static uint16_t s_pins_out;
static int s_out_writes;

static uint16_t fake_inputs(void)
{
    return s_pins_in;
}

static void fake_outputs(uint16_t b)
{
    s_pins_out = b;
    s_out_writes++;
}

static mb_slave_t s_sl;

static void slave_reset(void)
{
    memset(&s_sl, 0, sizeof(s_sl));
    s_sl.id = 1;
    s_sl.read_inputs = fake_inputs;
    s_sl.write_outputs = fake_outputs;
    mb_slave_init(&s_sl);
}

/* Sends a frame (CRC appended here) to the slave; returns the reply length. */
static int xfer_raw(const uint8_t *pdu, int n, uint8_t *resp, int *valid_out)
{
    uint8_t req[MB_FRAME_MAX];
    memcpy(req, pdu, (size_t)n);
    const uint16_t crc = mbm_crc16(req, n);
    req[n] = (uint8_t)crc;
    req[n + 1] = (uint8_t)(crc >> 8);
    bool valid = false;
    const int r = mb_slave_frame(&s_sl, req, n + 2, resp, &valid);
    if (valid_out) {
        *valid_out = valid;
    }
    return r;
}

/* The reply carries a valid CRC and is an exception `code` to function `fc`. */
static int is_exception(const uint8_t *resp, int len, uint8_t fc, uint8_t code)
{
    uint16_t dummy[1];
    uint8_t exc = 0;
    return mbm_parse_regs(resp, len, 1, fc, 1, dummy, &exc) == MBM_ERR_EXCEPTION && exc == code;
}

static void test_crc(void)
{
    /* Modbus spec example: 01 03 00 00 00 0A -> CRC C5 CD (low byte first) */
    const uint8_t f[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A};
    CHECK(mbm_crc16(f, 6) == 0xCDC5);
    CHECK(mb_crc16(f, 6) == 0xCDC5);
    uint8_t buf[16];
    CHECK(mbm_req_read_regs(buf, 1, 0, 10) == 8);
    CHECK(buf[6] == 0xC5 && buf[7] == 0xCD);
}

static void test_map_agrees(void)
{
    CHECK(IOB_REG_OUTPUTS == MB_REG_OUTPUTS);
    CHECK(IOB_REG_WDT_MS == MB_REG_WDT_MS);
    CHECK(IOB_REG_INPUTS == MB_REG_INPUTS);
    CHECK(IOB_REG_WDT_TRIPS == MB_REG_WDT_TRIPS);
    CHECK(IOB_REG_VERSION == MB_REG_VERSION);
    CHECK(IOB_REG_FRAMES == MB_REG_FRAMES);
    CHECK(IOB_REG_ERRORS == MB_REG_ERRORS);
    CHECK(IOB_REG_COUNT == MB_REG_COUNT);
    CHECK(IOB_BITS == MB_BITS);
}

/* The cycle of panel.c: FC 23 writes OUTPUTS and WDT_MS, reads INPUTS..ERRORS. */
static void test_cycle(void)
{
    slave_reset();
    CHECK(s_pins_out == 0 && s_sl.wdt_ms == 0);
    s_pins_in = 0x8421;
    uint8_t req[MBM_FRAME_MAX], resp[MB_FRAME_MAX];
    const uint16_t wr[2] = {0xA5A5, 200};
    const int n = mbm_req_rw_regs(req, 1, IOB_REG_INPUTS, 5, IOB_REG_OUTPUTS, 2, wr);
    CHECK(n == 17);
    bool valid = false;
    const int r = mb_slave_frame(&s_sl, req, n, resp, &valid);
    CHECK(valid);
    CHECK(r == 15);
    CHECK(mbm_reply_len(resp, r) == r);
    uint16_t regs[5] = {0};
    CHECK(mbm_parse_regs(resp, r, 1, 23, 5, regs, NULL) == MBM_OK);
    CHECK(regs[0] == 0x8421);
    CHECK(regs[1] == 0);
    CHECK(regs[2] == MB_IO_BOARD_VERSION);
    CHECK(regs[3] == 1); /* this request */
    CHECK(regs[4] == 0);
    CHECK(s_pins_out == 0xA5A5 && s_sl.wdt_ms == 200);

    /* the reply arrives in pieces, as from the UART */
    for (int got = 0; got < r; got++) {
        CHECK(mbm_parse_regs(resp, got, 1, 23, 5, regs, NULL) == MBM_INCOMPLETE);
    }
    /* a stray byte after the reply */
    resp[r] = 0x00;
    CHECK(mbm_parse_regs(resp, r + 1, 1, 23, 5, regs, NULL) == MBM_ERR_FRAME);
    /* reply of another slave, or to another function, or of another size */
    CHECK(mbm_parse_regs(resp, r, 2, 23, 5, regs, NULL) == MBM_ERR_FRAME);
    CHECK(mbm_parse_regs(resp, r, 1, 3, 5, regs, NULL) == MBM_ERR_FRAME);
    CHECK(mbm_parse_regs(resp, r, 1, 23, 4, regs, NULL) == MBM_ERR_FRAME);
    /* damaged on the line */
    resp[4] ^= 0x10;
    CHECK(mbm_parse_regs(resp, r, 1, 23, 5, regs, NULL) == MBM_ERR_CRC);
}

static void test_read_all(void)
{
    slave_reset();
    s_pins_in = 0x0F0F;
    uint8_t req[16], resp[MB_FRAME_MAX];
    const int n = mbm_req_read_regs(req, 1, 0, MB_REG_COUNT);
    bool valid;
    const int r = mb_slave_frame(&s_sl, req, n, resp, &valid);
    uint16_t regs[MB_REG_COUNT];
    CHECK(mbm_parse_regs(resp, r, 1, 3, MB_REG_COUNT, regs, NULL) == MBM_OK);
    CHECK(regs[MB_REG_OUTPUTS] == 0 && regs[MB_REG_WDT_MS] == 0 && regs[MB_REG_INPUTS] == 0x0F0F);
    CHECK(regs[MB_REG_VERSION] == MB_IO_BOARD_VERSION && regs[MB_REG_FRAMES] == 1);

    /* FC 4 reads the same table */
    const uint8_t fc4[] = {1, 4, 0, MB_REG_INPUTS, 0, 1};
    const int r4 = xfer_raw(fc4, 6, resp, NULL);
    CHECK(mbm_parse_regs(resp, r4, 1, 4, 1, regs, NULL) == MBM_OK && regs[0] == 0x0F0F);
}

static void test_bits(void)
{
    slave_reset();
    uint8_t resp[MB_FRAME_MAX];
    /* FC 5: OUT3 on, OUT15 on, OUT3 off */
    const uint8_t on3[] = {1, 5, 0, 3, 0xFF, 0x00};
    int r = xfer_raw(on3, 6, resp, NULL);
    CHECK(r == 8 && memcmp(resp, on3, 6) == 0 && s_pins_out == 0x0008);
    const uint8_t on15[] = {1, 5, 0, 15, 0xFF, 0x00};
    xfer_raw(on15, 6, resp, NULL);
    CHECK(s_pins_out == 0x8008);
    const uint8_t off3[] = {1, 5, 0, 3, 0x00, 0x00};
    xfer_raw(off3, 6, resp, NULL);
    CHECK(s_pins_out == 0x8000);
    /* FC 5: bad value, address 16 */
    const uint8_t badv[] = {1, 5, 0, 3, 0x12, 0x34};
    r = xfer_raw(badv, 6, resp, NULL);
    CHECK(is_exception(resp, r, 5, 3));
    const uint8_t bada[] = {1, 5, 0, 16, 0xFF, 0x00};
    r = xfer_raw(bada, 6, resp, NULL);
    CHECK(is_exception(resp, r, 5, 2));
    CHECK(s_pins_out == 0x8000);

    /* FC 1: coils 14..15 -> bit 1 set */
    const uint8_t rc[] = {1, 1, 0, 14, 0, 2};
    r = xfer_raw(rc, 6, resp, NULL);
    CHECK(r == 6 && resp[2] == 1 && resp[3] == 0x02);
    /* FC 2: inputs 0..15 */
    s_pins_in = 0x81C3;
    const uint8_t ri[] = {1, 2, 0, 0, 0, 16};
    r = xfer_raw(ri, 6, resp, NULL);
    CHECK(r == 7 && resp[2] == 2 && resp[3] == 0xC3 && resp[4] == 0x81);
    /* FC 2 past the end */
    const uint8_t rie[] = {1, 2, 0, 8, 0, 9};
    r = xfer_raw(rie, 6, resp, NULL);
    CHECK(is_exception(resp, r, 2, 2));

    /* FC 15: OUT4..OUT13 = 10 bits 1010101010 (LSB first: 0x55, 0x02) */
    const uint8_t wc[] = {1, 15, 0, 4, 0, 10, 2, 0x55, 0x02};
    r = xfer_raw(wc, 9, resp, NULL);
    CHECK(r == 8 && resp[1] == 15 && resp[5] == 10);
    CHECK(s_pins_out == (0x8000 | (0x0255u << 4)));
    /* FC 15: byte count does not match the quantity */
    const uint8_t wcb[] = {1, 15, 0, 4, 0, 10, 1, 0x55};
    r = xfer_raw(wcb, 8, resp, NULL);
    CHECK(is_exception(resp, r, 15, 3));
}

static void test_registers_write(void)
{
    slave_reset();
    uint8_t resp[MB_FRAME_MAX];
    /* FC 6 OUTPUTS, FC 6 WDT_MS */
    const uint8_t w0[] = {1, 6, 0, 0, 0x12, 0x34};
    int r = xfer_raw(w0, 6, resp, NULL);
    CHECK(r == 8 && memcmp(resp, w0, 6) == 0 && s_pins_out == 0x1234);
    const uint8_t w1[] = {1, 6, 0, 1, 0x01, 0xF4};
    xfer_raw(w1, 6, resp, NULL);
    CHECK(s_sl.wdt_ms == 500);
    /* FC 6 to a read-only register */
    const uint8_t w2[] = {1, 6, 0, 2, 0, 1};
    r = xfer_raw(w2, 6, resp, NULL);
    CHECK(is_exception(resp, r, 6, 2));
    /* FC 16 both */
    const uint8_t w16[] = {1, 16, 0, 0, 0, 2, 4, 0x00, 0x0F, 0x00, 0x64};
    r = xfer_raw(w16, 11, resp, NULL);
    CHECK(r == 8 && resp[5] == 2 && s_pins_out == 0x000F && s_sl.wdt_ms == 100);
    /* FC 16 into INPUTS */
    const uint8_t w16e[] = {1, 16, 0, 1, 0, 2, 4, 0, 1, 0, 2};
    r = xfer_raw(w16e, 11, resp, NULL);
    CHECK(is_exception(resp, r, 16, 2));
    CHECK(s_sl.wdt_ms == 100);
    /* FC 23 writing INPUTS: refused before anything is written */
    uint8_t req[MBM_FRAME_MAX];
    const uint16_t wr[2] = {0xFFFF, 0xFFFF};
    int n = mbm_req_rw_regs(req, 1, 0, 1, 1, 2, wr);
    bool valid;
    r = mb_slave_frame(&s_sl, req, n, resp, &valid);
    CHECK(is_exception(resp, r, 23, 2));
    CHECK(s_pins_out == 0x000F && s_sl.wdt_ms == 100);
    /* FC 23 reading past the end */
    n = mbm_req_rw_regs(req, 1, 5, 3, 0, 1, wr);
    r = mb_slave_frame(&s_sl, req, n, resp, &valid);
    CHECK(is_exception(resp, r, 23, 2));
    CHECK(s_pins_out == 0x000F);
}

static void test_errors(void)
{
    slave_reset();
    uint8_t resp[MB_FRAME_MAX];
    int valid;
    /* unknown function */
    const uint8_t f43[] = {1, 43, 14, 1, 0};
    int r = xfer_raw(f43, 5, resp, &valid);
    CHECK(valid && is_exception(resp, r, 43, 1));
    /* FC 3 quantity 0, range past the end */
    const uint8_t q0[] = {1, 3, 0, 0, 0, 0};
    r = xfer_raw(q0, 6, resp, NULL);
    CHECK(is_exception(resp, r, 3, 3));
    const uint8_t past[] = {1, 3, 0, 5, 0, 3};
    r = xfer_raw(past, 6, resp, NULL);
    CHECK(is_exception(resp, r, 3, 2));
    /* FC 3 with a byte too many (good CRC) */
    const uint8_t longer[] = {1, 3, 0, 0, 0, 1, 0};
    r = xfer_raw(longer, 7, resp, NULL);
    CHECK(is_exception(resp, r, 3, 3));
    /* FC 23 cut short */
    const uint8_t short23[] = {1, 23, 0, 2, 0, 1, 0, 0, 0, 1};
    r = xfer_raw(short23, 10, resp, NULL);
    CHECK(is_exception(resp, r, 23, 3));
    const uint16_t frames = s_sl.frames;

    /* bad CRC: no reply, counted, the watchdog is not fed */
    uint8_t req[16];
    int n = mbm_req_read_regs(req, 1, 0, 1);
    req[3] ^= 1;
    bool v = true;
    r = mb_slave_frame(&s_sl, req, n, resp, &v);
    CHECK(r == 0 && !v && s_sl.errors == 1 && s_sl.frames == frames);
    /* noise shorter than a frame */
    r = mb_slave_frame(&s_sl, req, 3, resp, &v);
    CHECK(r == 0 && !v && s_sl.errors == 2);
    /* another slave: no reply, not an error */
    n = mbm_req_read_regs(req, 7, 0, 1);
    r = mb_slave_frame(&s_sl, req, n, resp, &v);
    CHECK(r == 0 && !v && s_sl.errors == 2 && s_sl.frames == frames);
}

static void test_broadcast(void)
{
    slave_reset();
    uint8_t resp[MB_FRAME_MAX];
    int valid;
    const uint8_t w[] = {0, 6, 0, 0, 0x00, 0x81};
    int r = xfer_raw(w, 6, resp, &valid);
    CHECK(r == 0 && valid && s_pins_out == 0x0081);
    const uint8_t rd[] = {0, 3, 0, 0, 0, 1};
    r = xfer_raw(rd, 6, resp, &valid);
    CHECK(r == 0);
    const uint8_t bad[] = {0, 6, 0, 2, 0, 1}; /* would be an exception: still silent */
    r = xfer_raw(bad, 6, resp, &valid);
    CHECK(r == 0);
}

static void test_watchdog(void)
{
    slave_reset();
    uint8_t resp[MB_FRAME_MAX];
    const uint8_t w[] = {1, 6, 0, 0, 0xFF, 0xFF};
    xfer_raw(w, 6, resp, NULL);
    CHECK(s_pins_out == 0xFFFF);
    mb_slave_wdt_trip(&s_sl);
    CHECK(s_pins_out == 0 && s_sl.outputs == 0 && s_sl.wdt_trips == 1);
    const uint8_t rd[] = {1, 3, 0, MB_REG_OUTPUTS, 0, 4};
    const int r = xfer_raw(rd, 6, resp, NULL);
    uint16_t regs[4];
    CHECK(mbm_parse_regs(resp, r, 1, 3, 4, regs, NULL) == MBM_OK);
    CHECK(regs[0] == 0 && regs[3] == 1);
}

int main(void)
{
    test_crc();
    test_map_agrees();
    test_cycle();
    test_read_all();
    test_bits();
    test_registers_write();
    test_errors();
    test_broadcast();
    test_watchdog();
    printf("mb_test: %d checks, %d failed\n", s_checks, s_fails);
    return s_fails ? 1 : 0;
}
