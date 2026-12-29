# pciusb.device (repository supusb.device) - USB host controller driver of the SpeedUP PPC 1200 for the Neptune USB stack.
# Builds alone or as a subdirectory of the SpeedUP PPC 1200 tree. Needs m68k-amigaos-gcc and two header sets:
#   NEPTUNE_INCLUDE  include directory of the Neptune USB stack (devices/usbhardware.h)
#   OPENPCI_INCLUDE  root of the openpci.library sources (libraries/openpci.h)
#   M68K_BIN         directory with m68k-amigaos-gcc (default /opt/amiga/bin)
#   SUPUSB_OUT       output directory (default <build>/out)
cmake_minimum_required(VERSION 3.16)
project(supusb NONE)

if(NOT M68K_BIN)
    set(M68K_BIN /opt/amiga/bin)
endif()
set(NEPTUNE_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../neptune-usb-stack/include" CACHE PATH "Neptune include directory")
set(OPENPCI_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../openpci.library" CACHE PATH "openpci.library source root")
if(NOT SUPUSB_OUT)
    set(SUPUSB_OUT "${CMAKE_CURRENT_BINARY_DIR}/out")
endif()
find_program(SUPUSB_CC m68k-amigaos-gcc HINTS "${M68K_BIN}")
if(NOT SUPUSB_CC)
    message(FATAL_ERROR "m68k-amigaos-gcc not found (set M68K_BIN)")
endif()
if(NOT EXISTS "${NEPTUNE_INCLUDE}/devices/usbhardware.h" OR NOT EXISTS "${OPENPCI_INCLUDE}/libraries/openpci.h")
    message(FATAL_ERROR "headers not found (set NEPTUNE_INCLUDE and OPENPCI_INCLUDE)")
endif()

set(S "${CMAKE_CURRENT_SOURCE_DIR}")
add_custom_command(
    OUTPUT "${SUPUSB_OUT}/pciusb.device"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${SUPUSB_OUT}"
    COMMAND ${CMAKE_COMMAND} -E env "PATH=${M68K_BIN}:$ENV{PATH}" "${SUPUSB_CC}" -m68020-60 -O1 -Wall -Wno-pointer-sign
            -fno-toplevel-reorder -nostartfiles -nostdlib "-I${NEPTUNE_INCLUDE}" "-I${OPENPCI_INCLUDE}"
            -o "${SUPUSB_OUT}/pciusb.device" "${S}/pciusb.c" -lgcc
    DEPENDS "${S}/pciusb.c"
    COMMENT "pciusb.device"
    VERBATIM)
add_custom_target(supusb ALL DEPENDS "${SUPUSB_OUT}/pciusb.device")
