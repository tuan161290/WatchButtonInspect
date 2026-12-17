# Board support for the Guition JC1060P470C_I_W_Y (ESP32-P4 v1.x, 7" 1024 x 600 JD9165 display).
# Same API as the EthercatHMI `board` component; until 2026-12-13 this component served the Waveshare
# ESP32-P4-Module-DEV-KIT with the 4" display (branch hmi-v3).

idf_component_register(
    SRCS "board_eth.c" "board_display.c" "board_i2c.c" "board_rtc.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_eth esp_event esp_lcd esp_driver_gpio
    PRIV_REQUIRES esp_driver_ledc esp_driver_i2c esp_hw_support
)
