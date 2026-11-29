# Copy of the EthercatHMI `app_core` component (D:/Projects/EthercatHMI, as of 2026-11-26), changed
# for this machine; it replaces the shared one (same component name, project wins):
#   - no Wi-Fi and no internet time: `net` (esp_hosted to the ESP32-C6) is not built in, which
#     frees its tasks, buffers and lwIP (user, 2026-11-26: "toi uu bo nho, bo clock va wifi");
#   - no clock: machine_clock_init() is not called, no alarm W001 "Clock not set", no console
#     `clock`, `wifi`, `ntp`. Time stamps count from start-up (machine_alarm: -uptime).
# A fix in EthercatHMI's app_core does not reach this copy by itself: carry it over by hand.
#
# What every app does: machine data, the HMI, the EtherCAT master tasks (topology Scan -> Accept
# -> Save, OP, cyclic process data, slave recovery), alarms and the console. main calls
# app_core_start() (include/app_core.h).

idf_component_register(
    SRCS "app_core.c" "app_console.c" "app_alarms.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    PRIV_REQUIRES board hmi soem ecat machine esp_timer esp_eth nvs_flash console
)
