# Watch button inspection machine. A machine app of the EthercatHMI project (its docs/SETUP.md 2c),
# kept in its own folder: the shared components (app_core, ecat, hmi, machine, board, net, soem)
# are taken from an EthercatHMI checkout, this folder adds main/ and components/inspect.
#
# EthercatHMI is looked for next to the customer folder (D:/Projects/EthercatHMI for
# D:/Projects/Mobase/WatchButtonInspect). Elsewhere: set the environment variable EHMI_DIR, or
# pass -D EHMI_DIR=<path> to idf.py / cmake.
#
# A component of the same name in this folder's components/ replaces the shared one (ESP-IDF takes
# the project's components last), e.g. a `board` for another display.
cmake_minimum_required(VERSION 3.16)

if(NOT DEFINED EHMI_DIR)
    if(DEFINED ENV{EHMI_DIR})
        set(EHMI_DIR "$ENV{EHMI_DIR}")
    else()
        get_filename_component(EHMI_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../EthercatHMI" ABSOLUTE)
    endif()
endif()
file(TO_CMAKE_PATH "${EHMI_DIR}" EHMI_DIR)
if(NOT EXISTS "${EHMI_DIR}/firmware/components/app_core/CMakeLists.txt")
    message(FATAL_ERROR "EthercatHMI not found at ${EHMI_DIR}: set EHMI_DIR to its checkout")
endif()

set(EXTRA_COMPONENT_DIRS "${EHMI_DIR}/firmware/components")
# Settings shared by every EthercatHMI app, then this machine's own, which win.
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "${EHMI_DIR}/firmware/sdkconfig.defaults;${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
endif()
# The configuration lives in the build folder, as for the EthercatHMI apps.
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Only build what main actually depends on.
idf_build_set_property(MINIMAL_BUILD ON)
project(ehmi_watchbtn)
