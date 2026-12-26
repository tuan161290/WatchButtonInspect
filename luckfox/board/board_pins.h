/*
 * Wiring of the Luckfox Lume (Allwinner T153) for this machine: its 40-pin header (Raspberry Pi layout) in
 * the place of the JC1060's JP1. The channels of the IO board (BOARD_IOB_IN_*, BOARD_IOB_OUT_*) are the
 * machine's, not the module's: they come from firmware/components/board/include/board_pins.h unchanged.
 *
 * GPIO numbers are Linux's: bank * 32 + pin (PD16 = 3 * 32 + 16 = 112). The SPI and UART pins are chosen by
 * the device tree (luckfox/image); the numbers here are for messages, except the DRDY line, which
 * driver_gpio_lume.c opens. Nothing here has been tried on the board yet.
 *
 *   header pin   T153   signal
 *   1 or 17      3.3 V  ADS1220 supply
 *   19           PD12   SPI1 MOSI -> ADS1220 DIN
 *   21           PD13   SPI1 MISO <- ADS1220 DOUT
 *   23           PD11   SPI1 CLK  -> ADS1220 SCLK
 *   24           PD10   SPI1 CS0  -> ADS1220 CS
 *   11           PD16   GPIO      <- ADS1220 DRDY (active low)
 *   15           PD14   UART3 TX  -> IO board USART1 RX (PA10)
 *   13           PD15   UART3 RX  <- IO board USART1 TX (PA9)
 *   16           PC7    UART6 RX  <- MAX3232 R1OUT (QR scanner TXD -> R1IN)
 *   6, 9, 14, 20, 25, 30, 34, 39  GND
 *
 * Do not use: 32 (PC8) and 40 (PC11), the resets of the two Ethernet PHYs; 8 and 10, the Linux console.
 */
#pragma once
#include_next "board_pins.h"

#undef BOARD_ADC_SPI_HOST
#undef BOARD_ADC_SCLK_GPIO
#undef BOARD_ADC_MOSI_GPIO
#undef BOARD_ADC_MISO_GPIO
#undef BOARD_ADC_CS_GPIO
#undef BOARD_ADC_DRDY_GPIO
#define BOARD_ADC_SPI_HOST        1    /* SPI1: /dev/spidev1.0, env EHMI_ADC_SPI */
#define BOARD_ADC_SCLK_GPIO       107
#define BOARD_ADC_MOSI_GPIO       108
#define BOARD_ADC_MISO_GPIO       109
#define BOARD_ADC_CS_GPIO         106
#define BOARD_ADC_DRDY_GPIO       11   /* header pin: loadcell.c makes a 64-bit mask of it */
#define BOARD_ADC_DRDY_LINE       112  /* PD16, env EHMI_ADC_DRDY */

#undef BOARD_IOB_UART_PORT
#undef BOARD_IOB_TX_GPIO
#undef BOARD_IOB_RX_GPIO
#undef BOARD_IOB_TX_PIN
#undef BOARD_IOB_RX_PIN
#undef BOARD_IOB_UART_NAME
#undef BOARD_IOB_WIRES
#define BOARD_IOB_UART_PORT       3    /* /dev/ttyAS3, env EHMI_IOB_TTY */
#define BOARD_IOB_TX_GPIO         110
#define BOARD_IOB_RX_GPIO         111
#define BOARD_IOB_TX_PIN          15
#define BOARD_IOB_RX_PIN          13
#define BOARD_IOB_UART_NAME       "UART3"
#define BOARD_IOB_WIRES           "the 40-pin header (pins 15 and 13, TX to RX)"

#undef BOARD_QR_UART_PORT
#undef BOARD_QR_TX_GPIO
#undef BOARD_QR_RX_GPIO
#define BOARD_QR_UART_PORT        6    /* /dev/ttyAS6, env EHMI_QR_TTY */
#define BOARD_QR_TX_GPIO          (-1)
#define BOARD_QR_RX_GPIO          71

/* No chart link to a PC on this machine (user, 2026-12-23). */
#undef BOARD_CHART_UART_PORT
#undef BOARD_CHART_TX_GPIO
#undef BOARD_CHART_TX_PIN
