/* Digital inputs of a CL3B-EC drive (ecat_drive_in.h). */

#include "ecat_drive_in.h"

#define LIMITS (ECAT_DIN_BIT(4) | ECAT_DIN_BIT(5))

uint8_t ecat_din_default(int in)
{
    static const uint8_t fn[ECAT_DIN_COUNT] = {ECAT_DIN_PROBE1,    ECAT_DIN_PROBE2,    ECAT_DIN_HOME,
                                               ECAT_DIN_LIMIT_POS, ECAT_DIN_LIMIT_NEG, ECAT_DIN_GPIO};
    return in >= 1 && in <= ECAT_DIN_COUNT ? fn[in - 1] : 0;
}

uint8_t ecat_din_levels(uint32_t di, const int32_t fn[ECAT_DIN_COUNT])
{
    uint8_t on = 0;
    for (int in = 1; in <= ECAT_DIN_COUNT; in++) {
        int bit = -1;
        switch (fn[in - 1] & 0x7F) {
        case ECAT_DIN_LIMIT_NEG: bit = 0; break;
        case ECAT_DIN_LIMIT_POS: bit = 1; break;
        case ECAT_DIN_HOME:      bit = 2; break;
        case ECAT_DIN_QUICKSTOP: bit = 23; break;
        case ECAT_DIN_PROBE1:    bit = 26; break;
        case ECAT_DIN_PROBE2:    bit = 27; break;
        case ECAT_DIN_GPIO:      bit = 3 + in; break; /* IN1 is bit 4 */
        default: break;
        }
        if (bit >= 0 && (di >> bit & 1u)) {
            on |= ECAT_DIN_BIT(in);
        }
    }
    return on;
}

uint8_t ecat_din_homing(int method)
{
    const int m = method >= 17 && method <= 30 ? method - 16 : method; /* 17..30 are 1..14 without the index */
    if (m == 1) {
        return ECAT_DIN_BIT(5);
    }
    if (m == 2) {
        return ECAT_DIN_BIT(4);
    }
    if (m >= 3 && m <= 6) {
        return ECAT_DIN_BIT(3);
    }
    if (m >= 7 && m <= 10) {
        return ECAT_DIN_BIT(3) | ECAT_DIN_BIT(4);
    }
    if (m >= 11 && m <= 14) {
        return ECAT_DIN_BIT(3) | ECAT_DIN_BIT(5);
    }
    return 0;
}

ecat_din_verdict_t ecat_din_check(const int32_t fn[ECAT_DIN_COUNT], int method, uint8_t on, uint8_t seen,
                                  uint8_t *pins)
{
    uint8_t odd = 0;
    for (int in = 1; in <= ECAT_DIN_COUNT; in++) {
        if ((fn[in - 1] & 0xFF) != ecat_din_default(in)) {
            odd |= ECAT_DIN_BIT(in);
        }
    }
    const uint8_t used = LIMITS | ecat_din_homing(method);
    seen |= on;
    *pins = odd;
    if (odd) {
        return ECAT_DIN_NOT_DEFAULT;
    }
    *pins = seen & (uint8_t)~used;
    if (*pins) {
        return ECAT_DIN_WRONG;
    }
    if ((on & LIMITS) == LIMITS) {
        *pins = LIMITS;
        return ECAT_DIN_BOTH_ON;
    }
    *pins = used & (uint8_t)~seen;
    return *pins ? ECAT_DIN_WAITING : ECAT_DIN_OK;
}
