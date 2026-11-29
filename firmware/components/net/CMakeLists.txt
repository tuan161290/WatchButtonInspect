# Placeholder that replaces EthercatHMI's `net` component (same name, project wins) on this
# machine, which has no Wi-Fi (user, 2026-11-26: "toi uu bo nho, bo clock va wifi").
#
# Nothing here requires it, so MINIMAL_BUILD leaves it out. It exists only so that the shared
# net's idf_component.yml is not read: that manifest pulls esp_hosted and esp_wifi_remote, and
# esp_hosted is linked whole-archive and starts its SDIO/RPC tasks from a constructor even when
# net_start() is never called. To bring Wi-Fi back, delete this folder and the project's
# app_core and hmi changes that left it out (their CMakeLists.txt say what).
idf_component_register()
