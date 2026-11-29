# Load cell on an ADS1220 (SPI + DRDY interrupt), calibration in the machine store, console 'lc'.

idf_component_register(
    SRCS "loadcell.c" "loadcell_console.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES board machine console esp_driver_spi esp_driver_gpio esp_timer freertos log
)
