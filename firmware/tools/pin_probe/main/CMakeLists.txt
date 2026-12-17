idf_component_register(
    SRCS "main.c"
    PRIV_REQUIRES console esp_driver_gpio esp_driver_uart esp_driver_i2c esp_rom
)
