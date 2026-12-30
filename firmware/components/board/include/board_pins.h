/*
 * Guition JC1060P470C_I_W_Y pin map: ESP32-P4 (silicon v1.3 on this machine) in the module
 * JC-ESP32P4-M3 with the 7" 1024 x 600 display, its GT911 touch, an RX8025T clock, Ethernet, and the
 * 2 x 13 header JP1 for the machine's wiring (ADS1220 load-cell ADC, UART to the IO board).
 * The horizontal press moved to this board from the Waveshare DEV-KIT + 4" display on 2026-12-13.
 *
 * Every GPIO number used by the firmware lives here. Sources:
 *   BOARD = EthercatHMI docs/BOARD.md (the board's schematic JC1060P470C_I_W_Y-V1.0, the vendor
 *           BSP and demos, reconciled; clone in D:\esp\ref\EthercatHMI, branch idf6.1)
 *   PROBE = firmware/tools/pin_probe on the machine, 2026-12-13: what the wiring on JP1 answers
 *           (IO board Modbus reply, ADS1220 register read-back, DRDY falling 20 times a second)
 */

#pragma once

/* ---- Ethernet: IP101GR-class PHY (U4), RMII (BOARD 3.1; the same pins as on the DEV-KIT) ---- */
#define BOARD_ETH_MDC_GPIO        31
#define BOARD_ETH_MDIO_GPIO       52   /* R41 1.5k pull-up */
#define BOARD_ETH_PHY_RST_GPIO    51   /* no RC on the board; the IDF default (5) is wrong here */
#define BOARD_ETH_PHY_ADDR        1    /* PHY_AD0 pulled up by R47 */
#define BOARD_ETH_REF_CLK_GPIO    50   /* 50 MHz from the PHY's 50M_CLKO (25 MHz crystal) -> EMAC_CLK_EXT_IN */
#define BOARD_ETH_TX_EN_GPIO      49
#define BOARD_ETH_TXD0_GPIO       34
#define BOARD_ETH_TXD1_GPIO       35   /* also the BOOT button (SW1): do not press it at runtime */
#define BOARD_ETH_CRS_DV_GPIO     28
#define BOARD_ETH_RXD0_GPIO       29
#define BOARD_ETH_RXD1_GPIO       30

/* ---- Display: 7" 1024 x 600 MIPI-DSI panel, JD9165 driver IC, on FPC1 (BOARD 3.2) ----
 * The DSI lanes are dedicated pads, not GPIOs. */
#define BOARD_LCD_RST_GPIO        0    /* FPC1 pin 4 (the vendor Arduino demos use 5: wrong) */
#define BOARD_LCD_BACKLIGHT_GPIO  23   /* MP3202 boost EN, LEDC PWM */

/* ---- I2C bus: GT911 touch (0x5D), ES8311 codec (0x18), RX8025T clock (0x32), camera (0x36);
 * also on JP1-23 SDA / JP1-25 SCL. Pull-ups 5.1 k || 2.2 k on the board. ---- */
#define BOARD_I2C_SDA_GPIO        7
#define BOARD_I2C_SCL_GPIO        8
#define BOARD_TOUCH_INT_GPIO      21   /* FPC3 pin 2; driven at reset so the GT911 takes 0x5D */
#define BOARD_TOUCH_RST_GPIO      22   /* FPC3 pin 3 */

/* ---- ADS1220 load-cell ADC on header JP1 (as wired on the machine; PROBE) ----
 *   JP1-9   GPIO2   -> ADS1220 CS   (active low)
 *   JP1-11  GPIO3   -> ADS1220 SCLK
 *   JP1-13  GPIO4   -> ADS1220 DIN  (MOSI)
 *   JP1-15  GPIO5   <- ADS1220 DOUT (MISO)
 *   JP1-17  GPIO20  <- ADS1220 DRDY (active low)
 *   3.3 V on JP1-1, 3 or 18; GND on JP1-5, 6 or 16.
 * GPIO2-5 are the P4's JTAG pads, which take JTAG only with an eFuse burned (BOARD 4): plain GPIOs
 * here, debugging goes through the USB-Serial-JTAG port. */
#define BOARD_ADC_SPI_HOST        1    /* SPI2_HOST (spi_host_device_t 1); SPI1 belongs to the flash */
#define BOARD_ADC_SCLK_GPIO       3
#define BOARD_ADC_MOSI_GPIO       4
#define BOARD_ADC_MISO_GPIO       5
#define BOARD_ADC_CS_GPIO         2
#define BOARD_ADC_DRDY_GPIO       20

/* ---- IO board on header JP1 (components/panel, stm32/io_board; PROBE) ----
 * Every input and output of the machine (operator panel buttons and lamps, E-stop contact,
 * fixture solenoids) is on the IO board, an STM32F100C8T6 board with 14 inputs and 16 outputs. The
 * module is the Modbus RTU master on UART1, 3.3 V TTL straight to the board's USART1:
 *   JP1-21  GPIO33  UART1 TX  -> IO board USART1 RX (PA10)
 *   JP1-19  GPIO32  UART1 RX  <- IO board USART1 TX (PA9)
 *   GND                       -- IO board GND
 * The same two GPIOs as on the DEV-KIT, TX and RX the other way round. GPIO32/33 have no pull-ups
 * on this board: panel.c pulls RX up, so it does not float with the IO board unplugged.
 */
#define BOARD_IOB_UART_PORT       1    /* UART_NUM_1; UART0 is on the CN2 connector */
#define BOARD_IOB_TX_GPIO         33
#define BOARD_IOB_RX_GPIO         32
#define BOARD_IOB_TX_PIN          21   /* header JP1 pin, for the alarm text */
#define BOARD_IOB_RX_PIN          19
#define BOARD_IOB_UART_NAME       "UART1"
#define BOARD_IOB_WIRES           "header JP1 (pins 21 and 19, TX to RX)"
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
 *   IN9   WATCH         sensor, on with a phone in the fixture (user, 2026-12-28; the watch machines: IN14)
 *   OUT0  OK lamp       OUT2  NG lamp
 *   OUT4  START left lamp   OUT6  STOP lamp   OUT8  START right lamp (user, 2026-12-28; the watch machines: RESET lamp)
 *   OUT10 BUZZER
 *   OUT12 WATCH CLAMP solenoid    OUT14 WATCH FIX solenoid
 * The phone button machine (user, 2026-12-27) has no brake: CLAMP and FIX as in the list above until its
 * wiring says otherwise ('mio clamp', 'mio fix').
 * The vertical watch machine (user 2026-12-09): OUT14 is the relay of the Z axis' motor brake
 * (CONFIG_PANEL_BRAKE_OUT, drive CONFIG_PANEL_BRAKE_AXIS = AX3), the FIX solenoid is on OUT12 and there
 * is no CLAMP: 'mio clamp none', 'mio fix 12' (stored; BOARD_IOB_OUT_CLAMP and _FIX are only the first
 * machine's defaults).
 *   OUT13 and OUT15 are the board's own TX and RX lamps (its firmware 1.01): writing them does nothing.
 */
#define BOARD_IOB_IN_EMG          0
#define BOARD_IOB_IN_START_L      2
#define BOARD_IOB_IN_START_R      4
#define BOARD_IOB_IN_STOP         10
#define BOARD_IOB_IN_RESET        12
#define BOARD_IOB_IN_WATCH        9
/* Sensors of the phone machine's clamps (user, 2026-12-28): B1 clamp 1 closed, B2 open, B3 clamp 2 closed, B4 open */
#define BOARD_IOB_IN_B1           1
#define BOARD_IOB_IN_B2           3
#define BOARD_IOB_IN_B3           5
#define BOARD_IOB_IN_B4           7
#define BOARD_IOB_OUT_OK          0
#define BOARD_IOB_OUT_NG          2
#define BOARD_IOB_OUT_START_LAMP  4
#define BOARD_IOB_OUT_STOP_LAMP   6
#define BOARD_IOB_OUT_START_R_LAMP 8
#define BOARD_IOB_OUT_BUZZER      10
#define BOARD_IOB_OUT_CLAMP       12
#define BOARD_IOB_OUT_FIX         14
#define BOARD_IOB_OUT_LINK_TX     13   /* driven by the IO board itself */
#define BOARD_IOB_OUT_LINK_RX     15
#define BOARD_IOB_IN_NONE         ((1u << 6) | (1u << 8)) /* terminals the board does not have */

/* ---- QR code scanner (components/result; user, 2026-12-04) ----
 * RS232 scanner through a MAX3232 module (3.3 V supply) on UART2. Not wired to this board yet
 * (PROBE): the user chose these pins for later (2026-12-13):
 *   JP1-7   GPIO1   UART2 RX  <- MAX3232 R1OUT  (scanner TXD -> R1IN)
 * TX is not needed (the scanner only sends) and has no pin. GPIO1 is in the same 3.3 V domain as
 * the ADS1220's GPIO2-5. The clock is the board's RX8025T (board_rtc.c), no DS3231 module. */
#define BOARD_QR_UART_PORT        2
#define BOARD_QR_TX_GPIO          (-1) /* UART_PIN_NO_CHANGE */
#define BOARD_QR_RX_GPIO          1

/* ---- Chart link to a PC (components/chartlink; user, 2026-12-07) ----
 * The force curves for the web page on a PC, TX only, through a 3.3 V USB-UART adapter (CH340).
 * Not wired to this board yet (PROBE); the pin chosen for later (user, 2026-12-13):
 *   JP1-12  GPIO46  UART3 TX  -> adapter RXD
 *   JP1-16  GND              -- adapter GND
 * GPIO46 is in the VDD_IO_5 domain, whose voltage the board's papers do not give (BOARD 4): an
 * output only, so a lower level could at worst not be read by the adapter. */
#define BOARD_CHART_UART_PORT     3
#define BOARD_CHART_TX_GPIO       46
#define BOARD_CHART_TX_PIN        12   /* header JP1 pin */
