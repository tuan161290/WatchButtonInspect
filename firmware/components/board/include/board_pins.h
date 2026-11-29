/*
 * Waveshare ESP32-P4-Module-DEV-KIT pin map, with the Waveshare 4-DSI-TOUCH-A display (or the 4.3") on its
 * 15-pin DSI connector J3 and an ADS1220 load-cell ADC on the 40-pin header P6.
 *
 * Every GPIO number used by the firmware lives here. Sources:
 *   SCH = ESP32-P4-Module-DEV-KIT.pdf p.1 (files.waveshare.com/wiki/ESP32-P4-Module-DEV-KIT/,
 *         downloaded 2026-11-18)
 *   BSP = waveshare/esp32_p4_platform 2.0.1, include/bsp/esp32_p4_platform.h and
 *         esp32_p4_platform.c (github.com/waveshareteam/Waveshare-ESP32-components, commit bfeb6e6)
 *
 * The Ethernet and I2C pins are the same as on the Guition JC1060 board of the EthercatHMI project,
 * so board_eth.c is its unchanged copy.
 */

#pragma once

/* ---- Ethernet: IP101GRI (SCH U7), RMII ---- */
#define BOARD_ETH_MDC_GPIO        31   /* SCH U7 pin 22 */
#define BOARD_ETH_MDIO_GPIO       52   /* SCH U7 pin 23, R100 1.5k pull-up */
#define BOARD_ETH_PHY_RST_GPIO    51   /* SCH U7 pin 32 RESET */
#define BOARD_ETH_PHY_ADDR        1    /* SCH R40 5.1k pulls PHY_AD0 up, R34 pulls PHY_AD3 down */
#define BOARD_ETH_REF_CLK_GPIO    50   /* SCH U7 pin 12 50M_CLKO (25 MHz crystal) -> EMAC_CLK_EXT_IN */
#define BOARD_ETH_TX_EN_GPIO      49   /* SCH U7 pin 6 */
#define BOARD_ETH_TXD0_GPIO       34   /* SCH U7 pin 9 */
#define BOARD_ETH_TXD1_GPIO       35   /* SCH U7 pin 8; also the BOOT key (SCH Key2): do not press it at runtime */
#define BOARD_ETH_CRS_DV_GPIO     28   /* SCH U7 pin 20 */
#define BOARD_ETH_RXD0_GPIO       29   /* SCH U7 pin 19 */
#define BOARD_ETH_RXD1_GPIO       30   /* SCH U7 pin 18 */

/* ---- I2C bus: on the DSI connector (GT911 touch, panel controller 0x45), ES8311 codec, header ---- */
#define BOARD_I2C_SDA_GPIO        7    /* SCH "ESP_I2C_SDA": J3 pin 12, header P6 pin 4, R60 pull-up; BSP */
#define BOARD_I2C_SCL_GPIO        8    /* SCH "ESP_I2C_SCL": J3 pin 11, header P6 pin 6, R57 pull-up; BSP */
/* The display has no reset, backlight, touch reset or touch interrupt line on J3 (SCH: J3 carries
 * only the DSI lanes, I2C and 3.3 V). The panel controller at 0x45 does reset and backlight. */

/* ---- ADS1220 load-cell ADC on header P6 (our choice; free pins with no other use on the board) ----
 * One block of the header, rows 4 to 9:
 *   P6 pin  8  GPIO23  -> ADS1220 DIN  (MOSI)
 *   P6 pin 10  GND     -> ADS1220 DGND / AVSS
 *   P6 pin 11  GPIO22  <- ADS1220 DRDY (active low)
 *   P6 pin 12  GPIO21  -> ADS1220 CS   (active low)
 *   P6 pin 13  GND
 *   P6 pin 14  GPIO20  -> ADS1220 SCLK
 *   P6 pin 16  GPIO6   <- ADS1220 DOUT (MISO)
 *   P6 pin 18  3.3 V   -> ADS1220 DVDD (and AVDD if the module joins them)
 * None of them is a strapping pin, a JTAG pin (GPIO2-5) or a USB pin (GPIO24/25). */
#define BOARD_ADC_SPI_HOST        1    /* SPI2_HOST (spi_host_device_t 1); SPI1 belongs to the flash */
#define BOARD_ADC_SCLK_GPIO       20
#define BOARD_ADC_MOSI_GPIO       23
#define BOARD_ADC_MISO_GPIO       6
#define BOARD_ADC_CS_GPIO         21
#define BOARD_ADC_DRDY_GPIO       22

/* ---- Operator panel on header P6 (components/panel; user, 2026-11-26) ----
 * Netlist of the SCH (2026-11-26): these header pins go to the module and nowhere else, except
 * GPIO32/33, which also have the pull-ups R50/R49 to 3.3 V and go to the 4-pin connector J9.
 * Not used: GPIO36-38 and 34/35 (strapping; 37/38 also UART0 to the USB bridge), GPIO45 (Q1 on
 * the board), GPIO53 (R52, speaker amplifier in the BSP), GPIO54 (ESP32-C6 reset in the module),
 * GPIO2-5 (JTAG pads), GPIO0 kept spare.
 *
 * The GPIOs are 3.3 V logic and can drive nothing: 24 V buttons come in through optocouplers
 * that pull the pin to GND when their LED is lit, lamps and the solenoid go out through a driver
 * (MOSFET / relay module, input active high, with its own pull-down so the outputs stay off while
 * the ESP32-P4 boots).
 *
 * Inputs, active low (pin at GND = contact closed), internal pull-ups on:
 *   P6 pin 25  GPIO32  START 1   button, NO contact (two-hand start with START 2)
 *   P6 pin 30  GPIO33  START 2   button, NO contact
 *   P6 pin 32  GPIO26  STOP      button, NC contact: a broken wire reads as STOP
 *   P6 pin 37  GPIO27  EMG STOP  NC contact (an auxiliary contact of the E-stop; the E-stop itself
 *                                must cut the drives' power or STO in hardware)
 * Outputs, active high:
 *   P6 pin 35  GPIO46  START 1 lamp
 *   P6 pin 38  GPIO47  START 2 lamp
 *   P6 pin 34  GPIO48  STOP lamp
 *   P6 pin 21  GPIO1   VACUUM solenoid
 */
#define BOARD_IN_START1_GPIO      32
#define BOARD_IN_START2_GPIO      33
#define BOARD_IN_STOP_GPIO        26
#define BOARD_IN_EMG_GPIO         27
#define BOARD_OUT_START1_LAMP_GPIO 46
#define BOARD_OUT_START2_LAMP_GPIO 47
#define BOARD_OUT_STOP_LAMP_GPIO  48
#define BOARD_OUT_VACUUM_GPIO     1
/* Header P6 pin of each (shown on the IO monitor page) */
#define BOARD_IN_START1_PIN       25
#define BOARD_IN_START2_PIN       30
#define BOARD_IN_STOP_PIN         32
#define BOARD_IN_EMG_PIN          37
#define BOARD_OUT_START1_LAMP_PIN 35
#define BOARD_OUT_START2_LAMP_PIN 38
#define BOARD_OUT_STOP_LAMP_PIN   34
#define BOARD_OUT_VACUUM_PIN      21
