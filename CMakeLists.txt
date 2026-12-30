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

# The full driver (OHCI, EHCI; from the AROS driver, see full/README.md): same name, higher version, kept in its
# own directory. It is the one for the installed system and replaces the smaller ROM driver above.
set(FULL "${S}/full")
set(FULL_SOURCES pciusb_dev.c pciusb_openpci.c uhwcmd.c buffer.c ohci/ohci_hcd.c ohci/ohci_hcport.c ohci/ohci_isoch.c
    ehci/ehci_hcd.c ehci/ehci_hcport.c ehci/ehci_isoch.c uhci/uhci_hcd.c uhci/uhci_hcport.c uhci/uhci_isoch.c)
file(GLOB_RECURSE FULL_HEADERS "${FULL}/*.h")
set(FULL_OBJ "${CMAKE_CURRENT_BINARY_DIR}/full")
set(FULL_OBJECTS "")
foreach(src ${FULL_SOURCES})
    string(REPLACE "/" "_" obj "${src}")
    string(REPLACE ".c" ".o" obj "${obj}")
    add_custom_command(
        OUTPUT "${FULL_OBJ}/${obj}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${FULL_OBJ}"
        COMMAND ${CMAKE_COMMAND} -E env "PATH=${M68K_BIN}:$ENV{PATH}" "${SUPUSB_CC}" -m68020-60 -O1 -Wall -Wno-pointer-sign
                -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unused-function -Wno-shift-count-overflow
                -fno-toplevel-reorder "-I${NEPTUNE_INCLUDE}" "-I${OPENPCI_INCLUDE}/gcc-include" "-I${OPENPCI_INCLUDE}"
                "-I${FULL}/compat" "-I${FULL}" -include "${FULL}/compat.h" -c "${FULL}/${src}" -o "${FULL_OBJ}/${obj}"
        DEPENDS "${FULL}/${src}" ${FULL_HEADERS}
        COMMENT "pciusb.device (full): ${src}"
        VERBATIM)
    list(APPEND FULL_OBJECTS "${FULL_OBJ}/${obj}")
endforeach()
add_custom_command(
    OUTPUT "${SUPUSB_OUT}/full/pciusb.device"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${SUPUSB_OUT}/full"
    COMMAND ${CMAKE_COMMAND} -E env "PATH=${M68K_BIN}:$ENV{PATH}" "${SUPUSB_CC}" -m68020-60 -nostartfiles -nostdlib
            -o "${SUPUSB_OUT}/full/pciusb.device" ${FULL_OBJECTS} -lgcc
    DEPENDS ${FULL_OBJECTS}
    COMMENT "pciusb.device (full)"
    VERBATIM)
add_custom_target(supusb_full ALL DEPENDS "${SUPUSB_OUT}/full/pciusb.device")
