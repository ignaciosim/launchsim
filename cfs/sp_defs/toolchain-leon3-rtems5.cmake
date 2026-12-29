# Cross toolchain for the processor-in-the-loop build (README chapter 19): a LEON3 (SPARC V8, big-endian) running
# RTEMS 5, built with Gaisler's RCC 1.3.3 (https://download.gaisler.com/anonftp/rcc/). Adapted from the autoland
# project's toolchain-leon3-rtems5.cmake, itself adapted from cFS's sample_defs/toolchain-leon3-gaisler-rtems5.cmake:
#  - one statically linked image (RTEMS_DYNAMIC_LOAD FALSE): cFE + apps + RTEMS;
#  - our own RTEMS configuration (drivers for the GRETH Ethernet controller).

set(CMAKE_SYSTEM_NAME       RTEMS)
set(CMAKE_SYSTEM_PROCESSOR  sparc)
set(CMAKE_SYSTEM_VERSION    5)
set(RTEMS_BSP               "leon3")

SET(CFE_SYSTEM_PSPNAME      pc-rtems)       # generic RTEMS PSP; nothing in it is PC specific
SET(OSAL_SYSTEM_BSPTYPE     generic-rtems)
SET(OSAL_SYSTEM_OSTYPE      rtems)
ADD_DEFINITIONS(-DOS_RTEMS_5)

set(RTEMS_DYNAMIC_LOAD      FALSE)
set(RTEMS_INCLUDE_TARFS     TRUE)           # /cf comes from a tar image in (emulated) PROM
set(RTEMS_NO_CMDLINE        TRUE)
set(RTEMS_NO_SHELL          TRUE)
ADD_DEFINITIONS(-DRTEMS_INCLUDE_TARFS)

# RTEMS configuration table (tasks, file systems, drivers) used by the OSAL BSP
set(BSP_RTEMS_CFGFILE_SRC_bsp_rtems_cfg "${CMAKE_CURRENT_LIST_DIR}/leon3_bsp_rtems_cfg.h")

# The /cf tar image is not linked in: it is written to PROM separately (see cfs/pil/),
# like a configuration EEPROM. These two symbols tell the OSAL BSP where it is.
set(SP_CF_IMAGE_ADDR "0x00100000")
set(SP_CF_IMAGE_SIZE "0x00100000")
set(CMAKE_EXE_LINKER_FLAGS_INIT "-Wl,--defsym=_binary_tarfile_start=${SP_CF_IMAGE_ADDR} -Wl,--defsym=_binary_tarfile_size=${SP_CF_IMAGE_SIZE}")

# Network addresses on the emulated link (target 10.0.2.2, simulator host 10.0.2.1)
ADD_DEFINITIONS(-DSP_HOST_IP=\"10.0.2.1\" -DSP_TARGET_IP=\"10.0.2.2\")

set(RTEMS_BSP_C_FLAGS       "-mcpu=leon3 -fno-common")
set(RTEMS_BSP_CXX_FLAGS     ${RTEMS_BSP_C_FLAGS})
set(RTEMS_BSP_SPECS_FLAGS   "-qbsp=leon3")
set(CMAKE_C_COMPILE_OPTIONS_PIC -fno-exceptions -fno-asynchronous-unwind-tables)

if (DEFINED ENV{RCC_DIR})
  set(RCC_DEFAULT "$ENV{RCC_DIR}")
else ()
  set(RCC_DEFAULT "$ENV{HOME}/vp/rcc-1.3.3-gcc")
endif ()
SET(RTEMS_TOOLS_PREFIX "${RCC_DEFAULT}" CACHE PATH "Location of the RCC cross toolchain")
SET(RTEMS_BSP_PREFIX   "${RTEMS_TOOLS_PREFIX}" CACHE PATH "RTEMS BSP install directory")

SET(SDKHOSTBINDIR               "${RTEMS_TOOLS_PREFIX}/bin")
set(TARGETPREFIX                "${CMAKE_SYSTEM_PROCESSOR}-gaisler-rtems${CMAKE_SYSTEM_VERSION}-")
SET(CMAKE_C_COMPILER            "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}gcc")
SET(CMAKE_CXX_COMPILER          "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}g++")
SET(CMAKE_LINKER                "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}ld")
SET(CMAKE_ASM_COMPILER          "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}as")
SET(CMAKE_STRIP                 "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}strip")
SET(CMAKE_NM                    "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}nm")
SET(CMAKE_AR                    "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}ar")
SET(CMAKE_OBJDUMP               "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}objdump")
SET(CMAKE_OBJCOPY               "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}objcopy")
SET(CMAKE_SIZE                  "${RTEMS_TOOLS_PREFIX}/bin/${TARGETPREFIX}size")

SET(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM   NEVER)
SET(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY   ONLY)
SET(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE   ONLY)
SET(CMAKE_PREFIX_PATH                   /)
