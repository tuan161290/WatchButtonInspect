# Watch button inspection machine. Standalone ESP-IDF project (since 2026-11-29): every component
# is in components/. It started as a machine app of the EthercatHMI project; ecat, machine and soem
# are copies of EthercatHMI's at commit cf27007, app_core and hmi are copies changed for this
# machine (see their CMakeLists.txt). Fixes made there do not reach these copies by themselves.
cmake_minimum_required(VERSION 3.16)

# The configuration lives in the build folder, so builds with other options never share one.
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Only build what main actually depends on.
idf_build_set_property(MINIMAL_BUILD ON)
project(ehmi_watchbtn)
