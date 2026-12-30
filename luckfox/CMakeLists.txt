# Watch button inspection machine for the Luckfox Lume (Allwinner T153, Linux): one executable, `ehmi`, built
# from the same sources as the ESP32-P4 firmware (firmware/components, firmware/main) plus the Linux port in
# this folder, which started as a copy of the EthercatHMI project's luckfox/. README.md explains it.
#
#   cmake -G Ninja -B build -DCMAKE_TOOLCHAIN_FILE=cmake/lume-toolchain.cmake -DLVGL_DIR=<lvgl 9.6>
#   ninja -C build
#
# LVGL_DIR defaults to firmware/managed_components/lvgl__lvgl (downloaded by the ESP-IDF build).

cmake_minimum_required(VERSION 3.16)
project(ehmi_lume C ASM)

set(FW ${CMAKE_CURRENT_LIST_DIR}/../firmware/components)
set(LUME ${CMAKE_CURRENT_LIST_DIR})
set(LVGL_DIR "${CMAKE_CURRENT_LIST_DIR}/../firmware/managed_components/lvgl__lvgl" CACHE PATH "LVGL 9.6 source")
if(NOT EXISTS "${LVGL_DIR}/lvgl.h")
    message(FATAL_ERROR "LVGL not found in ${LVGL_DIR}: pass -DLVGL_DIR=<LVGL 9.6 source>")
endif()

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

# EHMI_VERSION: from the caller (the sources in the container have no .git), else from git
if(NOT EHMI_VERSION)
    execute_process(COMMAND git describe --always --dirty --tags
                    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR} OUTPUT_VARIABLE EHMI_VERSION
                    OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
endif()
if(NOT EHMI_VERSION)
    set(EHMI_VERSION "lume-dev")
endif()

# ---- include paths: the Lume's stand-ins first (FreeRTOS, esp_*, driver/*, board_*.h, machine_lock.h) ----
set(INC
    ${LUME}/port/include
    ${LUME}/config              # sdkconfig.h, lume_config.h
    ${LUME}/board
    ${LUME}/soem                # Linux osal_defs.h, nicdrv.h, oshw.h, soem_lume.h
    ${FW}/soem/port/include     # soem/ec_options.h (sizes from sdkconfig), soem_esp.h
    ${FW}/soem/SOEM/include
    ${FW}/soem/SOEM/osal
    ${FW}/board/include
    ${FW}/ecat/include
    ${FW}/machine/include
    ${FW}/inspect/include
    ${FW}/loadcell/include
    ${FW}/panel/include
    ${FW}/result/include
    ${FW}/hmi/include
    ${FW}/hmi
    ${FW}/app_core/include
    ${FW}/app_core
    ${LVGL_DIR}
    ${LVGL_DIR}/src
)

add_compile_definitions(
    LV_CONF_KCONFIG_EXTERNAL_INCLUDE=<sdkconfig.h>
    _GNU_SOURCE=    # empty, as the files that #define it themselves (no redefinition warning)
    EHMI_VERSION="${EHMI_VERSION}"
)
# Same warnings as the ESP build tolerates; none are errors.
add_compile_options(-pthread
    "$<$<COMPILE_LANGUAGE:C>:-ffunction-sections;-fdata-sections;-Wall;-Wno-unused-parameter;-Wno-format-truncation;-Wno-missing-field-initializers;-Wno-unused-function;-include;${LUME}/port/include/lume_compat.h>")

# ---- LVGL ----
file(GLOB_RECURSE LVGL_SRC CONFIGURE_DEPENDS ${LVGL_DIR}/src/*.c)
add_library(lvgl STATIC ${LVGL_SRC})
target_include_directories(lvgl PUBLIC ${INC})
target_compile_options(lvgl PRIVATE -w -O3)

# ---- SOEM: upstream core + the shared PDO-layout patch + the Linux raw socket port ----
# port/ec_config.c and pdo_layout.c are compiled from copies: from their own folder a quoted
# "oshw.h"/"nicdrv.h" would find the ESP versions next to them.
foreach(f ec_config.c pdo_layout.c soem_port_hooks.h)
    configure_file(${FW}/soem/port/${f} ${CMAKE_BINARY_DIR}/soem_shared/${f} COPYONLY)
endforeach()

# ec_main.c with one fix (SOEM/ stays as upstream ships it): ecx_mbxreceive() drops its buffer after a mailbox
# error or an emergency and then reads the next mailbox into NULL, which ends a Linux process. The fix waits
# for the next mailbox and takes a new buffer.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${FW}/soem/SOEM/src/ec_main.c)
file(READ ${FW}/soem/SOEM/src/ec_main.c EC_MAIN)
set(EC_ANCHOR "            wkc = ecx_FPRD(&context->port, configadr, mbxro, mbxl, mbxin, EC_TIMEOUTRET); /* get mailbox */")
string(FIND "${EC_MAIN}" "${EC_ANCHOR}" EC_AT)
if(EC_AT EQUAL -1)
    message(FATAL_ERROR "SOEM/src/ec_main.c changed: look at the ecx_mbxreceive() fix in luckfox/CMakeLists.txt")
endif()
string(REPLACE "${EC_ANCHOR}" "            if (mbxin == NULL) /* luckfox: dropped below, the last one was an error or an emergency */
            {
               do
               {
                  SMstat = 0;
                  wkc = ecx_readmbxstatus(context, slave, &SMstat);
                  if (((SMstat & 0x08) == 0) && (timeout > EC_LOCALDELAY))
                  {
                     osal_usleep(EC_LOCALDELAY);
                  }
               } while (((wkc <= 0) || ((SMstat & 0x08) == 0)) && (osal_timer_is_expired(&timer) == FALSE));
               if ((wkc <= 0) || ((SMstat & 0x08) == 0))
               {
                  wkc = EC_TIMEOUT;
                  break;
               }
               mbxin = ecx_getmbx(context);
               if (mbxin == NULL)
               {
                  *mbx = NULL;
                  return 0;
               }
               mbxh = (ec_mbxheadert *)mbxin;
            }
${EC_ANCHOR}" EC_MAIN "${EC_MAIN}")
file(GENERATE OUTPUT ${CMAKE_BINARY_DIR}/soem_shared/ec_main.c CONTENT "${EC_MAIN}")

set(SOEM_SRC
    ${FW}/soem/SOEM/src/ec_base.c
    ${FW}/soem/SOEM/src/ec_coe.c
    ${FW}/soem/SOEM/src/ec_dc.c
    ${FW}/soem/SOEM/src/ec_eoe.c
    ${FW}/soem/SOEM/src/ec_foe.c
    ${FW}/soem/SOEM/src/ec_print.c
    ${FW}/soem/SOEM/src/ec_soe.c
    ${CMAKE_BINARY_DIR}/soem_shared/ec_main.c
    ${CMAKE_BINARY_DIR}/soem_shared/ec_config.c
    ${CMAKE_BINARY_DIR}/soem_shared/pdo_layout.c
    ${LUME}/soem/osal.c
    ${LUME}/soem/nicdrv.c
    ${LUME}/soem/oshw.c
    ${LUME}/soem/soem_lume.c
)
add_library(soem STATIC ${SOEM_SRC})
target_include_directories(soem PUBLIC ${INC})
target_compile_options(soem PRIVATE -Wno-format -Wno-unused-but-set-variable -Wno-stringop-truncation)

# ---- the shared firmware code ----
file(GLOB APP_SRC CONFIGURE_DEPENDS ${FW}/app_core/*.c ${FW}/ecat/*.c ${FW}/machine/*.c ${FW}/inspect/*.c
     ${FW}/loadcell/*.c ${FW}/panel/*.c ${FW}/result/*.c)
file(GLOB HMI_SRC CONFIGURE_DEPENDS ${FW}/hmi/*.c)
# ESP32-P4 only: CPU load from FreeRTOS run-time counters, PPA frame buffer swap (luckfox/hmi/hmi_lume.c)
list(REMOVE_ITEM HMI_SRC ${FW}/hmi/hmi_cpu.c ${FW}/hmi/hmi_flip.c)

# Fonts, embedded under the names ESP-IDF's EMBED_FILES gives them.
set(EMBED_S ${CMAKE_BINARY_DIR}/hmi_embed.S)
set(EMBED_TEXT "/* Generated by luckfox/CMakeLists.txt */\n    .section .rodata\n")
foreach(f Selawik-Regular Selawik-Semibold OpenSansExtra-Regular OpenSansExtra-SemiBold FluentIcons-Regular
        FluentIcons-Filled)
    string(REPLACE "-" "_" sym "${f}_ttf")
    string(APPEND EMBED_TEXT
         "    .balign 4\n    .global _binary_${sym}_start\n_binary_${sym}_start:\n"
         "    .incbin \"${FW}/hmi/fonts/${f}.ttf\"\n    .global _binary_${sym}_end\n_binary_${sym}_end:\n"
         "    .byte 0\n")
    set_property(SOURCE ${EMBED_S} APPEND PROPERTY OBJECT_DEPENDS ${FW}/hmi/fonts/${f}.ttf)
endforeach()
file(GENERATE OUTPUT ${EMBED_S} CONTENT "${EMBED_TEXT}")

file(GLOB PORT_SRC CONFIGURE_DEPENDS ${LUME}/port/*.c ${LUME}/board/*.c)

add_executable(ehmi
    ${LUME}/main/main.c ${LUME}/../firmware/main/main.c
    ${APP_SRC} ${HMI_SRC} ${EMBED_S} ${LUME}/hmi/hmi_lume.c ${LUME}/hmi/hmi_remote_lume.c ${PORT_SRC}
)
target_include_directories(ehmi PRIVATE ${INC})
target_link_libraries(ehmi PRIVATE soem lvgl m pthread)

# Every text is copied before a draw thread gets it: luckfox/port/label_copy_lume.c
target_link_options(ehmi PRIVATE -Wl,--wrap=lv_draw_label)
target_link_options(ehmi PRIVATE -Wl,--gc-sections -pthread)
# What the remote screen (VNC) may not do is refused in front of these: luckfox/hmi/hmi_remote_lume.c
foreach(f inspect_run inspect_reset inspect_hold inspect_valve inspect_auto_set ecat_axis_command panel_force_mode panel_force_set panel_force_ch
        panel_brake_hold panel_cfg_set hmi_axis_refusal hmi_confirm hmi_strip_say)
    target_link_options(ehmi PRIVATE -Wl,--wrap=${f})
endforeach()
install(TARGETS ehmi RUNTIME DESTINATION bin)
