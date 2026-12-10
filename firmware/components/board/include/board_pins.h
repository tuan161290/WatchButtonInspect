/*
 * Guition JC1060P470C pin map (ESP32-P4 in module U3 "JC-ESP32P4-M3", 7" 1024x600 panel on the
 * board), with the ADS1220 load-cell ADC, the UART to the IO board (STM32) and the QR scanner on the
 * 26-pin header JP1, and the chart link on the 4-pin connector J5.
 *
 * Every GPIO number used by the firmware lives here. Sources: the board's schematic
 * JC1060P470C_I_W_Y-V1.0.pdf p.1 and the pin table reconciled from it in the EthercatHMI project
 * (docs/BOARD.md section 2, "Expand IO"; that project ran on this board).
 *
 * Until 2026-12-10 the machine had a Waveshare ESP32-P4-Module-DEV-KIT with a 4" display: its map
 * is in the git history (tag or branch devkit-4inch, KE_HOACH_JC1060P470C.md).
 *
 * JP1 as seen from the pin numbers (2 x 13, 2.54 mm; odd pins one row, even pins the other):
 *    1 3V3        2 VOUT-BAT (about 5 V, an OUTPUT of the battery charger: never feed it)
 *    3 3V3        4 VOUT-BAT
 *    5 GND        6 GND
 *    7 GPIO1      8 NC
 *    9 GPIO2     10 GPIO47 (VDD_IO_5, may be 1.8 V: not used)
 *   11 GPIO3     12 GPIO46 (VDD_IO_5: not used)
 *   13 GPIO4     14 GPIO45 (VDD_IO_5; the schematic is wrong at 14/16/18: not used)
 *   15 GPIO5     16 GND
 *   17 GPIO20    18 3V3
 *   19 GPIO32    20 ESP32-C6 UART0
 *   21 GPIO33    22 ESP32-C6 UART0
 *   23 I2C SDA   24 ESP32-C6 IO9
 *   25 I2C SCL   26 ESP32-C6 CHIP_PU
 * GPIO1-5, 20, 32 and 33 are the only free 3.3 V pins, none of them a strapping pin (those are
 * 34-38). GPIO2-5 are the JTAG pads, free while debugging goes through USB-Serial-JTAG.
 */

#pragma once

/* ---- Ethernet: IP101GR-class PHY, RMII (the same pins as on the DEV-KIT: board_eth.c unchanged) ---- */
#define BOARD_ETH_MDC_GPIO        31
#define BOARD_ETH_MDIO_GPIO       52   /* R41 1.5k pull-up */
#define BOARD_ETH_PHY_RST_GPIO    51
#define BOARD_ETH_PHY_ADDR        1    /* PHY_AD0 pulled up by R47 */
#define BOARD_ETH_REF_CLK_GPIO    50   /* 50 MHz from the PHY's 50M_CLKO (25 MHz crystal) -> EMAC_CLK_EXT_IN */
#define BOARD_ETH_TX_EN_GPIO      49
#define BOARD_ETH_TXD0_GPIO       34
#define BOARD_ETH_TXD1_GPIO       35   /* also the BOOT button (SW1): do not press it at runtime */
#define BOARD_ETH_CRS_DV_GPIO     28
#define BOARD_ETH_RXD0_GPIO       29
#define BOARD_ETH_RXD1_GPIO       30

/* ---- Display: 7" 1024x600 MIPI-DSI panel, JD9165 driver IC, on FPC1 ---- */
#define BOARD_LCD_RST_GPIO        0    /* FPC1 pin 4. Vendor Arduino/video demos use 5: wrong */
#define BOARD_LCD_BACKLIGHT_GPIO  23   /* MP3202 boost EN, LEDC PWM */

/* ---- I2C bus: GT911 touch (0x5D), ES8311 codec (0x18), RX8025T RTC (0x32), JP1 pins 23/25 ---- */
#define BOARD_I2C_SDA_GPIO        7
#define BOARD_I2C_SCL_GPIO        8
#define BOARD_TOUCH_INT_GPIO      21   /* FPC3 pin 2; the vendor BSP leaves it NC */
#define BOARD_TOUCH_RST_GPIO      22   /* FPC3 pin 3; the vendor BSP leaves it NC */

/* ---- ADS1220 load-cell ADC on JP1 (proposed 2026-12-10) ----
 *   JP1 pin  9  GPIO2   -> ADS1220 CS   (active low; weak pull-up after reset)
 *   JP1 pin 11  GPIO3   -> ADS1220 SCLK
 *   JP1 pin 13  GPIO4   -> ADS1220 DIN  (MOSI)
 *   JP1 pin 15  GPIO5   <- ADS1220 DOUT (MISO)
 *   JP1 pin 17  GPIO20  <- ADS1220 DRDY (active low)
 *   JP1 pin  3  3V3     -> ADS1220 DVDD (and AVDD if the module joins them)
 *   JP1 pin  5  GND     -- ADS1220 DGND / AVSS */
#define BOARD_ADC_SPI_HOST        1    /* SPI2_HOST (spi_host_device_t 1); SPI1 belongs to the flash */
#define BOARD_ADC_SCLK_GPIO       3
#define BOARD_ADC_MOSI_GPIO       4
#define BOARD_ADC_MISO_GPIO       5
#define BOARD_ADC_CS_GPIO         2
#define BOARD_ADC_DRDY_GPIO       20

/* ---- IO board on JP1 (components/panel, stm32/io_board; user, 2026-12-01) ----
 * Every input and output of the machine (operator panel buttons and lamps, E-stop contact,
 * fixture solenoids) is on the IO board, an STM32F100C8T6 board with 14 inputs and 16 outputs. The
 * module is the Modbus RTU master on UART1, 3.3 V TTL straight to the board's USART1 (short cable
 * in the cabinet):
 *   JP1 pin 19  GPIO32  UART1 TX  -> IO board USART1 RX (PA10)
 *   JP1 pin 21  GPIO33  UART1 RX  <- IO board USART1 TX (PA9)
 *   JP1 pin  6  GND               -- IO board GND
 * UART1's own pins GPIO26/27 go to the MAX485 (J4) and J5: not used for this link, GPIO27 is
 * driven by the MAX485's receiver output. */
#define BOARD_IOB_UART_PORT       1    /* UART_NUM_1; the console is USB-Serial-JTAG */
#define BOARD_IOB_TX_GPIO         32
#define BOARD_IOB_RX_GPIO         33
#define BOARD_IOB_WIRING          "header JP1 (pin 19 TX, pin 21 RX, pin 6 GND; TX to RX)"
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
 * RS232 scanner through a MAX3232 module (3.3 V supply) on UART2, receive only:
 *   JP1 pin 7  GPIO1  UART2 RX  <- MAX3232 R1OUT  (scanner TXD -> R1IN)
 *   JP1 pin 1  3V3, pin 5 GND for the module
 * GPIO1 is free: no 32 kHz crystal on the board, the RTC clock is the internal RC. No TX: nothing
 * is sent to the scanner. */
#define BOARD_QR_UART_PORT        2
#define BOARD_QR_TX_GPIO          (-1) /* UART_PIN_NO_CHANGE */
#define BOARD_QR_RX_GPIO          1

/* ---- Chart link to a PC (components/chartlink; user, 2026-12-07) ----
 * The force curves for the web page on a PC, TX only, through a 3.3 V USB-UART adapter (CH340), on
 * the 4-pin connector J5 "UART1" (1 = 5 V, 2 = TX1, 3 = RX1, 4 = GND):
 *   J5 pin 2  GPIO26  UART3 TX  -> adapter RXD
 *   J5 pin 4  GND               -- adapter GND
 * Leave J5 pin 1 (5 V) and pin 3 unconnected: pin 3 is driven by the MAX485 at 5 V. GPIO26 also
 * feeds the MAX485's DI, so the curves go out on RS-485 (J4) too; nothing is connected there.
 * JP1 has no free 3.3 V pin left for it. */
#define BOARD_CHART_UART_PORT     3
#define BOARD_CHART_TX_GPIO       26
#define BOARD_CHART_WIRING        "J5 pin 2"
