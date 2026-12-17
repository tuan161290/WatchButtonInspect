# Results of the tested watches: QR scanner (UART2), counters, CSV file on a USB flash disk, the history in
# the partition "reslog" and its copy to the disk. Console 'res'. result_csv.c and result_log.c are plain C,
# also built by test/run_test.py.

idf_component_register(
    SRCS "result.c" "result_csv.c" "result_log.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common inspect
    PRIV_REQUIRES board machine console esp_driver_uart esp_driver_gpio esp_timer fatfs vfs freertos log esp_partition heap
)
