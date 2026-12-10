# Display bring-up test for the Guition JC1060P470C (7" 1024 x 600, JD9165, GT911): the project's
# board component (firmware/components/board) and LVGL only, no EtherCAT.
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
