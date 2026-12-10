# Board support for the Guition JC1060P470C (7" 1024 x 600, since 2026-12-10). Same API as before
# (Waveshare ESP32-P4-Module-DEV-KIT with the 4-DSI-TOUCH-A until then), so the other components
# build unchanged.

idf_component_register(
    SRCS "board_eth.c" "board_display.c" "board_i2c.c" "board_rtc.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_eth esp_event esp_lcd esp_driver_gpio
    PRIV_REQUIRES esp_driver_i2c esp_driver_ledc esp_hw_support
)
