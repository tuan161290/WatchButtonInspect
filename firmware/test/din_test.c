/* PC test of the drive input check (components/ecat/ecat_drive_in.c). */

#include <stdio.h>
#include "ecat_drive_in.h"

static int s_n, s_bad;

static void check(bool ok, const char *what)
{
    s_n++;
    if (!ok) {
        s_bad++;
        printf("FAIL: %s\n", what);
    }
}

#define IN(n) ((uint8_t)ECAT_DIN_BIT(n))

int main(void)
{
    const int32_t def[6] = {23, 24, 22, 1, 2, 25};
    uint8_t p;
    for (int in = 1; in <= 6; in++) {
        check(ecat_din_default(in) == def[in - 1], "factory function");
    }
    /* 0x60FD as read from the machine, 2026-12-28 */
    check(ecat_din_levels(0x03000004, def) == IN(3), "X on its sensor: IN3");
    check(ecat_din_levels(0x0B000000, def) == IN(2), "Y: IN2");
    check(ecat_din_levels(0x03000000, def) == 0, "X between the sensors: none");
    check(ecat_din_levels(1u << 26, def) == IN(1), "IN1");
    check(ecat_din_levels(2, def) == IN(4), "Limit + is IN4");
    check(ecat_din_levels(1, def) == IN(5), "Limit - is IN5");
    check(ecat_din_levels(1u << 9, def) == IN(6), "IN6");
    const int32_t swapped[6] = {1, 24, 2 + 128 + 256, 23, 22, 25};
    check(ecat_din_levels(1, swapped) == IN(3), "function read with polarity and filter");
    const int32_t odd[6] = {0, 0, 0, 0, 0, 0};
    check(ecat_din_levels(0xFFFFFFFF, odd) == 0, "inputs without a function");

    check(ecat_din_homing(17) == IN(5) && ecat_din_homing(1) == IN(5), "method 17: Limit -");
    check(ecat_din_homing(18) == IN(4) && ecat_din_homing(2) == IN(4), "method 18: Limit +");
    check(ecat_din_homing(19) == IN(3) && ecat_din_homing(22) == IN(3), "methods 19 to 22: Home");
    check(ecat_din_homing(23) == (IN(3) | IN(4)) && ecat_din_homing(26) == (IN(3) | IN(4)), "23 to 26");
    check(ecat_din_homing(27) == (IN(3) | IN(5)) && ecat_din_homing(30) == (IN(3) | IN(5)), "27 to 30");
    check(!ecat_din_homing(0) && !ecat_din_homing(15) && !ecat_din_homing(16) && !ecat_din_homing(31) &&
              !ecat_din_homing(35) && !ecat_din_homing(-1),
          "the others use no switch");

    check(ecat_din_check(def, 17, 0, 0, &p) == ECAT_DIN_WAITING && p == (IN(4) | IN(5)), "nothing seen yet");
    check(ecat_din_check(def, 17, 0, IN(5), &p) == ECAT_DIN_WAITING && p == IN(4), "one limit seen");
    check(ecat_din_check(def, 17, 0, IN(1) | IN(3), &p) == ECAT_DIN_WRONG && p == (IN(1) | IN(3)),
          "this machine's X, 2026-12-28");
    check(ecat_din_check(def, 27, IN(2), 0, &p) == ECAT_DIN_WRONG && p == IN(2), "Y: on now counts as seen");
    check(ecat_din_check(def, 27, 0, IN(3) | IN(4) | IN(5), &p) == ECAT_DIN_OK && p == 0, "home used: IN3 is right");
    check(ecat_din_check(def, 17, IN(5), IN(4) | IN(5), &p) == ECAT_DIN_OK, "both limits seen, one on");
    check(ecat_din_check(def, 17, IN(4) | IN(5), 0, &p) == ECAT_DIN_BOTH_ON, "both limits on: NC sensors");
    check(ecat_din_check(swapped, 17, 0, 0, &p) == ECAT_DIN_NOT_DEFAULT && p == (IN(1) | IN(3) | IN(4) | IN(5)),
          "functions changed in the drive");
    const int32_t nc[6] = {23, 24, 22, 129, 130, 25};
    check(ecat_din_check(nc, 17, 0, 0, &p) == ECAT_DIN_NOT_DEFAULT && p == (IN(4) | IN(5)), "polarity changed");
    printf("din_test: %d/%d passed\n", s_n - s_bad, s_n);
    return s_bad != 0;
}
