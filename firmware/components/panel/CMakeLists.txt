# Operator panel: START 1/2 (two-hand start), STOP, EMG STOP in; button lamps and the vacuum
# solenoid out, on GPIOs of header P6 (board_pins.h). Console 'mio'.

idf_component_register(
    SRCS "panel.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES board inspect console esp_driver_gpio esp_timer freertos log
)
