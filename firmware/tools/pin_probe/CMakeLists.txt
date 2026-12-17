# Pin probe for the Guition JC1060P470C (ESP32-P4 silicon v1.x): finds out what is wired to the free
# pins of header JP1 (and to J5 / CN2) before the machine firmware is set up for the board.
# No display, no EtherCAT. Same partition table as the machine firmware.
#
# Build and flash from this folder:
#   idf.py -B D:\esp\build\pin_probe -p COM9 flash
# then type the commands on the USB-Serial-JTAG port (tools/serial_cmd.py COM9 3 "levels" ...).
cmake_minimum_required(VERSION 3.16)

if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(pin_probe)
