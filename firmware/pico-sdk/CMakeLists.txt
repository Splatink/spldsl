cmake_minimum_required(VERSION 3.16)

set(PICO_BOARD pico2_w CACHE STRING "SPLDSL board")
if(NOT PICO_BOARD STREQUAL "pico2_w")
    message(FATAL_ERROR "SPLDSL requires a Pico 2 W (PICO_BOARD=pico2_w)")
endif()

set(SPLDSL_NODE_ROLE MASTER CACHE STRING "MASTER or SLAVE")
set_property(CACHE SPLDSL_NODE_ROLE PROPERTY STRINGS MASTER SLAVE)
if(SPLDSL_NODE_ROLE STREQUAL "MASTER")
    set(SPLDSL_NODE_SUFFIX "A")
    set(SPLDSL_IS_MASTER 1)
elseif(SPLDSL_NODE_ROLE STREQUAL "SLAVE")
    set(SPLDSL_NODE_SUFFIX "B")
    set(SPLDSL_IS_MASTER 0)
else()
    message(FATAL_ERROR "SPLDSL_NODE_ROLE must be MASTER or SLAVE")
endif()

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
include(../../cmake/Version.cmake)
project(spldsl_pico VERSION ${SPLDSL_VERSION} LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

pico_sdk_init()

if(NOT PICO_PLATFORM MATCHES "^rp2350-arm")
    message(FATAL_ERROR "SPLDSL requires the RP2350 Arm target")
endif()
set(SPLDSL_CPU_NAME "RP2350")
set(SPLDSL_NODE_NAME "SPLDSL-${SPLDSL_CPU_NAME}-${SPLDSL_NODE_SUFFIX}")

add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../../core" spldsl_core_build)
target_link_libraries(spldsl_core PRIVATE pico_platform)
target_compile_options(spldsl_core PRIVATE -fno-math-errno $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)

add_executable(spldsl_pico
    src/main.cpp
    src/flash_config.cpp
    src/modem_audio.cpp
    src/pico_fdd_hal.cpp
    src/pico_line_hal.cpp
    src/serial_console.cpp
    src/serial_cli.cpp
    src/usb_descriptors.c
)
if(SPLDSL_IS_MASTER)
    target_sources(spldsl_pico PRIVATE src/wifi_uplink.cpp)
else()
    target_sources(spldsl_pico PRIVATE
        src/usb_net.cpp
        src/wifi_ap.cpp
    )
endif()

pico_generate_pio_header(spldsl_pico "${CMAKE_CURRENT_LIST_DIR}/src/line_tx.pio")

target_compile_definitions(spldsl_pico PRIVATE
    # Core 1 uses g_core1_stack via multicore_launch_core1_with_stack.
    # Release the unused SDK stack in scratch X for the console pager.
    PICO_CORE1_STACK_SIZE=0
    SPLDSL_IS_MASTER=${SPLDSL_IS_MASTER}
    SPLDSL_NODE_NAME="${SPLDSL_NODE_NAME}"
    PICO_STDIO_USB_USE_DEFAULT_DESCRIPTORS=0
    PICO_USB_RESET_INTERFACE_SUPPORT_MS_OS_20_DESCRIPTOR=0
    PICO_ENABLE_USB_RESET_VIA_VENDOR_INTERFACE=0
)

target_include_directories(spldsl_pico BEFORE PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}"
    "${CMAKE_CURRENT_LIST_DIR}/src"
)

target_link_libraries(spldsl_pico
    spldsl_core
    pico_stdlib
    pico_multicore
    pico_sync
    pico_unique_id
    hardware_flash
    hardware_watchdog
    hardware_pio
    hardware_pwm
    hardware_adc
    hardware_dma
    tinyusb_device
)

if(PICO_CYW43_SUPPORTED)
    if(SPLDSL_IS_MASTER)
        target_link_libraries(spldsl_pico pico_cyw43_arch_lwip_poll)
    else()
        target_link_libraries(spldsl_pico pico_cyw43_arch_poll)
        target_compile_definitions(spldsl_pico PRIVATE CYW43_LWIP=0)
    endif()
endif()

spldsl_add_version(spldsl_pico)
pico_set_program_name(spldsl_pico "SPLDSL")
pico_set_program_version(spldsl_pico "${SPLDSL_VERSION}")
pico_enable_stdio_usb(spldsl_pico 0)
pico_enable_stdio_uart(spldsl_pico 0)
pico_add_extra_outputs(spldsl_pico)
