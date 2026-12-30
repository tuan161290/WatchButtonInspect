/*
 * The digital inputs IN1..IN6 of a Leadshine CL3B-EC drive, for the IO monitor (hmi_page_io.c): which input
 * is on, and whether the limit and home sensors are wired to the inputs the drive expects them on. Read only:
 * the wiring is made to fit the drive's default, the drive is not changed (user, 2026-12-28).
 *
 * The levels come from 0x60FD, which is in the cyclic data. 0x60FD has one bit per function, not per input,
 * so the function of each input (0x2152:1..6) is needed to say which input it is. Values and bits from the
 * Leadshine CS3E manual 4.3.1 and 4.3.2; the CL3B of this machine has the same defaults and was seen with
 * IN3 on bit 2 and IN2 on bit 27 (2026-12-28). Pure logic, tested on the PC (test/din_test.c).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ECAT_DIN_COUNT 6
#define ECAT_DIN_BIT(in) (1u << ((in) - 1)) /*!< Bit of input `in` (1..6) in the masks below */

/* Function of an input: 0x2152 without the polarity (0x80, normally closed) and the filter (0x100 and up) */
#define ECAT_DIN_LIMIT_POS 0x01
#define ECAT_DIN_LIMIT_NEG 0x02
#define ECAT_DIN_QUICKSTOP 0x14
#define ECAT_DIN_HOME      0x16
#define ECAT_DIN_PROBE1    0x17
#define ECAT_DIN_PROBE2    0x18
#define ECAT_DIN_GPIO      0x19

typedef enum {
    ECAT_DIN_NOT_DEFAULT, /*!< `pins`: inputs whose function or polarity is not the factory one */
    ECAT_DIN_WRONG,       /*!< `pins`: inputs with a signal that homing by this method does not use */
    ECAT_DIN_BOTH_ON,     /*!< Both limits on at once: normally closed sensors, or a wiring fault */
    ECAT_DIN_WAITING,     /*!< `pins`: limits (and home, if used) that did not come on yet */
    ECAT_DIN_OK,          /*!< Every one of them came on, and nothing else did */
} ecat_din_verdict_t;

/** The factory function of input `in` (1..6), which is also the whole factory value of 0x2152:in. */
uint8_t ecat_din_default(int in);

/** The inputs that are on, from 0x60FD and the six values of 0x2152. */
uint8_t ecat_din_levels(uint32_t di_60fd, const int32_t fn[ECAT_DIN_COUNT]);

/** The inputs, wired as by default, that homing by `method` (0x6098) looks at; 0: none, or unknown. */
uint8_t ecat_din_homing(int method);

/**
 * Judge the wiring.
 * @param fn   the six values of 0x2152
 * @param on   inputs on now
 * @param seen inputs that came on since the check began (`on` included)
 */
ecat_din_verdict_t ecat_din_check(const int32_t fn[ECAT_DIN_COUNT], int method, uint8_t on, uint8_t seen,
                                  uint8_t *pins);

#ifdef __cplusplus
}
#endif
