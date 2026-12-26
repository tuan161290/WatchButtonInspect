# Cross toolchain of the Luckfox Lume SDK (Buildroot, ARMv7-A hard float, Cortex-A7).
# LUME_CROSS: compiler prefix with its path, e.g. /work/Lume-sdk/out/.../host/bin/arm-linux-gnueabihf-
# (tools/build_in_container.sh finds it). LUME_SYSROOT (optional): the target's staging folder.
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR arm)

if(NOT DEFINED LUME_CROSS)
    set(LUME_CROSS "$ENV{LUME_CROSS}")
endif()
if(NOT LUME_CROSS)
    message(FATAL_ERROR "Set LUME_CROSS to the SDK compiler prefix (…/bin/arm-…-linux-gnueabihf-)")
endif()
# try_compile() projects read this file again: hand the two variables down to them
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES LUME_CROSS LUME_SYSROOT)
if(CMAKE_HOST_WIN32)
    set(EXE .exe)
endif()
set(CMAKE_C_COMPILER "${LUME_CROSS}gcc${EXE}")
set(CMAKE_ASM_COMPILER "${LUME_CROSS}gcc${EXE}")
set(CMAKE_AR "${LUME_CROSS}ar${EXE}" CACHE FILEPATH "")
set(CMAKE_RANLIB "${LUME_CROSS}ranlib${EXE}" CACHE FILEPATH "")
set(CMAKE_STRIP "${LUME_CROSS}strip${EXE}" CACHE FILEPATH "")

if(NOT DEFINED LUME_SYSROOT)
    set(LUME_SYSROOT "$ENV{LUME_SYSROOT}")
endif()
if(LUME_SYSROOT)
    set(CMAKE_SYSROOT "${LUME_SYSROOT}")
endif()

set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
