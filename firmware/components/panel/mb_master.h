/*
 * Modbus RTU master, protocol only (plain C, no ESP-IDF): the requests the module sends to the IO
 * board (STM32F100C8T6, stm32/io_board) and the checks of its replies. panel.c does the UART.
 *
 * The register numbers repeat stm32/io_board/Inc/mb_slave.h, where the map is described; the PC
 * test (test/mb_test.c) builds both sides together and fails if they differ.
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MBM_FRAME_MAX 256

#define IOB_REG_OUTPUTS   0
#define IOB_REG_WDT_MS    1
#define IOB_REG_INPUTS    2
#define IOB_REG_WDT_TRIPS 3
#define IOB_REG_VERSION   4
#define IOB_REG_FRAMES    5
#define IOB_REG_ERRORS    6
#define IOB_REG_COUNT     7
#define IOB_BITS          16

typedef enum {
    MBM_OK = 0,
    MBM_INCOMPLETE,    /*!< more bytes needed: mbm_reply_len() tells how many in all */
    MBM_ERR_CRC,
    MBM_ERR_FRAME,     /*!< wrong address, function, byte count or length */
    MBM_ERR_EXCEPTION, /*!< the slave answered with an exception code */
    MBM_ERR_TIMEOUT,   /*!< no complete reply in time (set by the transport) */
} mbm_result_t;

uint16_t mbm_crc16(const uint8_t *p, int n);

/** FC 3 request: read `n` holding registers from `addr`. @return frame length with CRC */
int mbm_req_read_regs(uint8_t *buf, uint8_t id, uint16_t addr, uint16_t n);

/** FC 23 request: write `wr_n` registers at `wr_addr`, then read `rd_n` from `rd_addr`. */
int mbm_req_rw_regs(uint8_t *buf, uint8_t id, uint16_t rd_addr, uint16_t rd_n, uint16_t wr_addr, uint16_t wr_n,
                    const uint16_t *wr);

/**
 * Total length of the reply to a register read (FC 3, 4 or 23) whose first `len` bytes are in `buf`:
 * 3 while fewer than 3 bytes are in, then 5 for an exception or 5 + byte count.
 */
int mbm_reply_len(const uint8_t *buf, int len);

/**
 * Check the reply to a register read (FC 3, 4 or 23) of `n` registers and copy them to `out`.
 * @param exc the exception code when MBM_ERR_EXCEPTION, may be NULL
 */
mbm_result_t mbm_parse_regs(const uint8_t *buf, int len, uint8_t id, uint8_t fc, uint16_t n, uint16_t *out,
                            uint8_t *exc);

const char *mbm_result_text(mbm_result_t r);

#ifdef __cplusplus
}
#endif
