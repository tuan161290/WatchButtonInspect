/*
 * Chart link (user, 2026-12-07: the charts of the Main page larger on a PC). The force curves of the
 * points go out on UART3, TX only, to a USB-UART adapter on the PC, where tools/chart_web shows them
 * on a web page. The lines: chartlink_fmt.h. Nothing comes back: the PC cannot change anything here.
 *
 *   JP1 pin 12  GPIO46  UART3 TX  -> adapter RXD (JC1060 board; board_pins.h)
 *   JP1 pin 16  GND               -- adapter GND
 */

#pragma once

#include "esp_err.h"

#define CHARTLINK_BAUD 460800

/** Start the link (its own low-priority task). Without it the machine runs the same. */
esp_err_t chartlink_start(void);
