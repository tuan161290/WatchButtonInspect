# Chart link: the force curves out on UART3 for the web page on a PC (tools/chart_web).
# chartlink_fmt.c is plain C, also built by test/run_test.py.

idf_component_register(
    SRCS "chartlink.c" "chartlink_fmt.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common inspect
    PRIV_REQUIRES board esp_driver_uart esp_rom esp_timer freertos log
)
