# Display bring-up test for the Waveshare ESP32-P4-Module-DEV-KIT with the 4-DSI-TOUCH-A (or 4.3"):
# the project's board component (firmware/components/board) and LVGL only, no EtherCAT.
# Same partition table as the machine firmware, so flashing one or the other keeps NVS and mstore.
#
# Build and flash from this folder:
#   idf.py -B D:\esp\build\watchbtn_disptest -p COM6 flash monitor
cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/board")
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(watchbtn_disptest)
