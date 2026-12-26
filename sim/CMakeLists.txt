add_library(spldsl_sim STATIC
    channel_model.cpp
)
target_include_directories(spldsl_sim PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(spldsl_sim PUBLIC spldsl_core)

add_executable(test_phy_tiers tests/test_phy_tiers.cpp)
target_link_libraries(test_phy_tiers PRIVATE spldsl_sim)
add_test(NAME test_phy_tiers COMMAND test_phy_tiers)

add_executable(test_e2e_modem tests/test_e2e_modem.cpp)
target_link_libraries(test_e2e_modem PRIVATE spldsl_sim)
add_test(NAME test_e2e_modem COMMAND test_e2e_modem)

# Also exercise the RP2350 hardware-FPU float32 PHY path natively.
add_library(spldsl_core_fpu STATIC
    ../core/src/dsp_utils.cpp
    ../core/src/fec.cpp
    ../core/src/phy_dmt.cpp
    ../core/src/phy_css.cpp
    ../core/src/ble_protocol.cpp
    ../core/src/mac_tdd.cpp
    ../core/src/modem.cpp
    ../core/src/g994_1.cpp
    ../core/src/g992_2_phy.cpp
    ../core/src/g992_2_modem.cpp
)
target_include_directories(spldsl_core_fpu PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
target_compile_definitions(spldsl_core_fpu PUBLIC SPLDSL_USE_FPU_DSP=1)
target_compile_features(spldsl_core_fpu PUBLIC cxx_std_17)

add_library(spldsl_sim_fpu STATIC channel_model.cpp)
target_include_directories(spldsl_sim_fpu PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(spldsl_sim_fpu PUBLIC spldsl_core_fpu)

add_executable(test_phy_tiers_fpu tests/test_phy_tiers.cpp)
target_link_libraries(test_phy_tiers_fpu PRIVATE spldsl_sim_fpu)
add_test(NAME test_phy_tiers_fpu COMMAND test_phy_tiers_fpu)

add_executable(test_e2e_modem_fpu tests/test_e2e_modem.cpp)
target_link_libraries(test_e2e_modem_fpu PRIVATE spldsl_sim_fpu)
add_test(NAME test_e2e_modem_fpu COMMAND test_e2e_modem_fpu)

add_executable(test_mac tests/test_mac.cpp)
target_link_libraries(test_mac PRIVATE spldsl_core)
add_test(NAME test_mac COMMAND test_mac)

add_executable(test_g992_2 tests/test_g992_2.cpp)
target_link_libraries(test_g992_2 PRIVATE spldsl_core)
add_test(NAME test_g992_2 COMMAND test_g992_2)

add_executable(test_g992_2_fpu tests/test_g992_2.cpp)
target_link_libraries(test_g992_2_fpu PRIVATE spldsl_core_fpu)
add_test(NAME test_g992_2_fpu COMMAND test_g992_2_fpu)

add_executable(test_sigma_delta ../firmware/pico-sdk/tests/test_sigma_delta.cpp)
target_include_directories(test_sigma_delta PRIVATE ../firmware/pico-sdk/src)
target_link_libraries(test_sigma_delta PRIVATE spldsl_core)
add_test(NAME test_sigma_delta COMMAND test_sigma_delta)

add_executable(test_serial_console
    ../firmware/pico-sdk/tests/test_serial_console.cpp
    ../firmware/pico-sdk/src/modem_audio.cpp
    ../firmware/pico-sdk/src/serial_console.cpp
    ../firmware/pico-sdk/src/serial_cli.cpp
)
target_include_directories(test_serial_console PRIVATE ../firmware/pico-sdk/src)
spldsl_add_version(test_serial_console)
target_link_libraries(test_serial_console PRIVATE spldsl_core)
add_test(NAME test_serial_console COMMAND test_serial_console)

add_executable(pdm_sweep pdm_sweep.cpp)
target_include_directories(pdm_sweep PRIVATE ../firmware/pico-sdk/src)
target_link_libraries(pdm_sweep PRIVATE spldsl_core)

# These tests use assert for both checks and calls that exercise the code.
foreach(test_target test_phy_tiers test_e2e_modem test_phy_tiers_fpu test_e2e_modem_fpu test_mac test_g992_2 test_g992_2_fpu test_sigma_delta test_serial_console)
    if(MSVC)
        target_compile_options(${test_target} PRIVATE /UNDEBUG)
    else()
        target_compile_options(${test_target} PRIVATE -UNDEBUG)
    endif()
endforeach()
