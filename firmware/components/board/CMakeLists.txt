# Board support for the Waveshare ESP32-P4-Module-DEV-KIT with the 4-DSI-TOUCH-A display (the
# 4.3-DSI-TOUCH-A in Kconfig BOARD_LCD_GLASS). Same API as the EthercatHMI `board` component
# (Guition JC1060, 7" panel), written anew for this board.

idf_component_register(
    SRCS "board_eth.c" "board_display.c" "board_i2c.c" "board_rtc.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_eth esp_event esp_lcd esp_driver_gpio
    PRIV_REQUIRES esp_driver_i2c esp_hw_support
)
