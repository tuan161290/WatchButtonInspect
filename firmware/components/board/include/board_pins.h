/*
 * Waveshare ESP32-P4-Module-DEV-KIT pin map, with the Waveshare 4-DSI-TOUCH-A display (or the 4.3") on its
 * 15-pin DSI connector J3, an ADS1220 load-cell ADC and the UART to the IO board (STM32) on the
 * 40-pin header P6.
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

/* ---- IO board on header P6 (components/panel, stm32/io_board; user, 2026-12-01) ----
 * Every input and output of the machine (operator panel buttons and lamps, E-stop contact,
 * fixture solenoids) is on the IO board, an STM32F100C8T6 board with 14 inputs and 16 outputs. The
 * module is the Modbus RTU master on UART1, 3.3 V TTL straight to the board's USART1 (short cable
 * in the cabinet; RS485 would need a transceiver at each end):
 *   P6 pin 25  GPIO32  UART1 TX  -> IO board USART1 RX (PA10)
 *   P6 pin 30  GPIO33  UART1 RX  <- IO board USART1 TX (PA9)
 *   GND                          -- IO board GND
 * GPIO32/33 also have the pull-ups R50/R49 to 3.3 V and go to the 4-pin connector J9 (SCH): the
 * idle level of a UART, and RX does not float with the board unplugged. Until 2026-12-01 the panel
 * sat on GPIOs (START 1/2 on GPIO32/33, STOP 26, EMG 27, lamps 46/47/48, vacuum 1); GPIO1, 46, 47
 * and 48 are free now (26 and 27: the scanner below).
 * Not used: GPIO36-38 and 34/35 (strapping; 37/38 also UART0 to the USB bridge), GPIO45 (Q1 on
 * the board), GPIO53 (R52, speaker amplifier in the BSP), GPIO54 (ESP32-C6 reset in the module),
 * GPIO2-5 (JTAG pads), GPIO0 kept spare.
 */
#define BOARD_IOB_UART_PORT       1    /* UART_NUM_1; UART0 belongs to the USB bridge */
#define BOARD_IOB_TX_GPIO         32
#define BOARD_IOB_RX_GPIO         33
#define BOARD_IOB_TX_PIN          25   /* header P6 pin, for the IO monitor page */
#define BOARD_IOB_RX_PIN          30
/*
 * Channels of the IO board (terminals INn / OUTn), given by the user on 2026-12-05. An input reads 1
 * with 24 V on its terminal (the contact closed); an output is 1 = on. IN6 and IN8 do not exist on
 * the board (their MCU pins are USART1).
 *   IN0   EMG STOP      NC contact (an auxiliary contact of the E-stop; the E-stop itself must cut the
 *                       drives' power or STO in hardware)
 *   IN2   START left    button, NO contact (two-hand start with START right)
 *   IN4   START right   button, NO contact
 *   IN10  STOP          button; NC or NO is a setting (panel.h)
 *   IN12  RESET         button, NO contact
 *   IN14  WATCH         sensor, on with a watch in the fixture
 *   OUT0  OK lamp       OUT2  NG lamp
 *   OUT4  START lamp    OUT6  STOP lamp     OUT8  RESET lamp
 *   OUT10 BUZZER
 *   OUT12 WATCH CLAMP solenoid    OUT14 WATCH FIX solenoid
 * This machine (the vertical one, user 2026-12-09): OUT14 is the relay of the Z axis' motor brake
 * (CONFIG_PANEL_BRAKE_OUT, drive CONFIG_PANEL_BRAKE_AXIS = AX3), the FIX solenoid is on OUT12 and there
 * is no CLAMP: 'mio clamp none', 'mio fix 12' (stored; BOARD_IOB_OUT_CLAMP and _FIX are only the first
 * machine's defaults).
 */
#define BOARD_IOB_IN_EMG          0
#define BOARD_IOB_IN_START_L      2
#define BOARD_IOB_IN_START_R      4
#define BOARD_IOB_IN_STOP         10
#define BOARD_IOB_IN_RESET        12
#define BOARD_IOB_IN_WATCH        14
#define BOARD_IOB_OUT_OK          0
#define BOARD_IOB_OUT_NG          2
#define BOARD_IOB_OUT_START_LAMP  4
#define BOARD_IOB_OUT_STOP_LAMP   6
#define BOARD_IOB_OUT_RESET_LAMP  8
#define BOARD_IOB_OUT_BUZZER      10
#define BOARD_IOB_OUT_CLAMP       12
#define BOARD_IOB_OUT_FIX         14

/* ---- QR code scanner (components/result; user, 2026-12-04) ----
 * RS232 scanner through a MAX3232 module (3.3 V supply) on UART2:
 *   P6 pin 37  GPIO27  UART2 RX  <- MAX3232 R1OUT  (scanner TXD -> R1IN)
 *   P6 pin 32  GPIO26  UART2 TX  -> MAX3232 T1IN   (T1OUT -> scanner RXD; not needed so far)
 * The DS3231 clock module goes to the I2C bus: P6 pin 4 SDA, pin 6 SCL (board_rtc.c). */
#define BOARD_QR_UART_PORT        2
#define BOARD_QR_TX_GPIO          26
#define BOARD_QR_RX_GPIO          27

/* ---- Chart link to a PC (components/chartlink; user, 2026-12-07) ----
 * The force curves for the web page on a PC, TX only, through a 3.3 V USB-UART adapter (CH340):
 *   P6 pin 21  GPIO1  UART3 TX  -> adapter RXD
 *   P6 pin 19  GND              -- adapter GND
 * GPIO1 is free: the RTC clock is the internal RC (CONFIG_RTC_CLK_SRC_INT_RC), no 32 kHz crystal. */
#define BOARD_CHART_UART_PORT     3
#define BOARD_CHART_TX_GPIO       1
#define BOARD_CHART_TX_PIN        21   /* header P6 pin */
