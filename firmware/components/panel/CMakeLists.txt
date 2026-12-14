# Operator panel: START 1/2 (two-hand start), STOP, EMG STOP in; button lamps and the vacuum
# solenoid out, on the IO board (STM32, stm32/io_board) as Modbus RTU master on UART1
# (board_pins.h). Console 'mio'. mb_master.c is plain C, also built by test/run_test.py.

idf_component_register(
    SRCS "panel.c" "mb_master.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES board inspect machine console esp_driver_gpio esp_driver_uart esp_timer freertos log
)
