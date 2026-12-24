cmake_minimum_required(VERSION 3.16)

# Target board: pico_w (RP2040) or pico2_w (RP2350).
if(NOT DEFINED PICO_BOARD)
    set(PICO_BOARD pico2_w)
endif()

# Node role: MASTER (Node A) or SLAVE (Node B).
if(NOT DEFINED SPLDSL_NODE_ROLE)
    if(PICO_BOARD STREQUAL "pico_w")
        set(SPLDSL_NODE_ROLE "MASTER")
    else()
        set(SPLDSL_NODE_ROLE "SLAVE")
    endif()
endif()

if(SPLDSL_NODE_ROLE STREQUAL "MASTER")
    set(SPLDSL_BLE_NAME "SPLDSL-PICO-A")
    set(SPLDSL_IS_MASTER 1)
else()
    set(SPLDSL_BLE_NAME "SPLDSL-PICO-B")
    set(SPLDSL_IS_MASTER 0)
endif()

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(spldsl_pico C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

pico_sdk_init()

add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../../core" spldsl_core_build)

# Generate board-specific GATT file with the chosen BLE device name.
configure_file(
    "${CMAKE_CURRENT_LIST_DIR}/spldsl.gatt.in"
    "${CMAKE_CURRENT_BINARY_DIR}/spldsl.gatt"
    @ONLY
)

add_executable(spldsl_pico
    src/main.cpp
    src/pico_line_hal.cpp
    src/pico_ble_gatt.cpp
)

pico_generate_pio_header(spldsl_pico "${CMAKE_CURRENT_LIST_DIR}/src/line_tx.pio")
pico_btstack_make_gatt_header(spldsl_pico PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/spldsl.gatt")

target_compile_definitions(spldsl_pico PRIVATE
    SPLDSL_IS_MASTER=${SPLDSL_IS_MASTER}
    SPLDSL_BLE_NAME="${SPLDSL_BLE_NAME}"
)

target_include_directories(spldsl_pico PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}"
    "${CMAKE_CURRENT_LIST_DIR}/src"
)

target_link_libraries(spldsl_pico
    spldsl_core
    pico_stdlib
    pico_multicore
    pico_sync
    pico_cyw43_arch_none
    pico_btstack_ble
    pico_btstack_cyw43
    hardware_pio
    hardware_adc
    hardware_dma
)

pico_enable_stdio_usb(spldsl_pico 1)
pico_enable_stdio_uart(spldsl_pico 0)
pico_add_extra_outputs(spldsl_pico)
