# Copy of the EthercatHMI `hmi` component (D:/Projects/EthercatHMI, commit 85de0ae of 2026-11-03),
# changed for this machine:
#   - shell, tokens and every page sized for bare-handed use on the 4" screen (800x480; v3: 54 px
#     controls, 18 px body text; hmi_internal.h, hmi_shell.c, hmi_page_*.c, hmi_widgets.c dialogs);
#   - 2026-12-13: on the 7" JC1060P470C (1024x600, landscape, no rotation) every one of those sizes
#     goes through HMI_S() (hmi_internal.h), x 600/480 = 1.25: 68 px controls, 23 px body text;
#   - v3 (2026-12-08): Windows 11 Fluent look, Selawik text and Fluent UI System Icons from fonts
#     (hmi_theme.c, hmi_icon.c, tools/hmi_icons/make_fonts.py), shell as the canvas mockup "v3";
#   - rail Home, Results, Teaching, Manual, Alarms, Settings; the IO monitor is under Settings;
#   - no Wi-Fi (user, 2026-11-26, to save memory): no Settings > Time and > Network
#     (hmi_page_time.c, hmi_page_network.c left out), no Wi-Fi row in About; the project's app_core
#     does not start `net`. The clock is set in Settings > Results and USB;
#   - IO monitor = the operator panel on the IO board, components/panel (hmi_page_io.c rewritten);
#   - Settings > Load cell: live reading and calibration, with or without a weight (hmi_page_loadcell.c);
#   - no tearing: two frame buffers swapped at the frame boundary (hmi_flip.c, 2026-12-01);
#   - Settings > Results: USB flash disk, QR scanner, clock, counter (hmi_page_result.c);
#   - Settings > Impact press: standby and contact search of every point (hmi_page_press.c);
#   - Main = inspection page, Teaching = measuring points of the recipe
#     (hmi_page_main.c, hmi_page_teach.c, both rewritten).
# A fix in EthercatHMI's hmi does not reach this copy by itself: carry it over by hand.
# Check layout changes with tools/hmi_sim (python sim_build.py run).
idf_component_register(
    SRCS "hmi.c" "hmi_axis.c" "hmi_phone.c" "hmi_jog.c" "hmi_brake.c" "hmi_cpu.c" "hmi_display.c" "hmi_flip.c" "hmi_icon.c" "hmi_logo.c" "hmi_phone_img.c" "hmi_lv_mem.c"
         "hmi_page_alarms.c" "hmi_page_ethercat.c" "hmi_page_info.c" "hmi_page_io.c" "hmi_page_io_drives.c" "hmi_page_loadcell.c" "hmi_page_result.c" "hmi_page_main.c" "hmi_page_manual.c" "hmi_page_press.c" "hmi_page_results.c"
         "hmi_page_servo.c" "hmi_page_settings.c" "hmi_page_teach.c"
         "hmi_screenshot.c" "hmi_shell.c" "hmi_theme.c" "hmi_timers.c" "hmi_touchlog.c" "hmi_widgets.c"
    INCLUDE_DIRS "include"
    REQUIRES board
    PRIV_REQUIRES esp_driver_ppa esp_timer nvs_flash ecat machine inspect loadcell panel result esp_lcd esp_mm esp_app_format esp_psram spi_flash
    EMBED_FILES "fonts/Selawik-Regular.ttf" "fonts/Selawik-Semibold.ttf"
                "fonts/OpenSansExtra-Regular.ttf" "fonts/OpenSansExtra-SemiBold.ttf"
                "fonts/FluentIcons-Regular.ttf" "fonts/FluentIcons-Filled.ttf"
)

# LVGL calls these allocator hooks (CONFIG_LV_USE_CUSTOM_MALLOC); nothing else references the
# object file, so make the linker take it from this library.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u lv_malloc_core")
