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

add_executable(test_mac tests/test_mac.cpp)
target_link_libraries(test_mac PRIVATE spldsl_core)
add_test(NAME test_mac COMMAND test_mac)

add_executable(test_sigma_delta ../firmware/pico-sdk/tests/test_sigma_delta.cpp)
target_include_directories(test_sigma_delta PRIVATE ../firmware/pico-sdk/src)
target_link_libraries(test_sigma_delta PRIVATE spldsl_core)
add_test(NAME test_sigma_delta COMMAND test_sigma_delta)

add_executable(test_serial_console
    ../firmware/pico-sdk/tests/test_serial_console.cpp
    ../firmware/pico-sdk/src/modem_audio.cpp
    ../firmware/pico-sdk/src/serial_console.cpp
    ../firmware/pico-sdk/src/serial_cli.cpp
    ../firmware/pico-sdk/src/usb_net.cpp
)
target_include_directories(test_serial_console PRIVATE ../firmware/pico-sdk/src)
spldsl_add_version(test_serial_console)
target_link_libraries(test_serial_console PRIVATE spldsl_core)
add_test(NAME test_serial_console COMMAND test_serial_console)

add_executable(test_usb_net
    ../firmware/pico-sdk/tests/test_usb_net.cpp
    ../firmware/pico-sdk/src/usb_net.cpp
)
target_include_directories(test_usb_net PRIVATE ../firmware/pico-sdk/src)
target_link_libraries(test_usb_net PRIVATE spldsl_core)
add_test(NAME test_usb_net COMMAND test_usb_net)

add_executable(pdm_sweep pdm_sweep.cpp)
target_include_directories(pdm_sweep PRIVATE ../firmware/pico-sdk/src)
target_link_libraries(pdm_sweep PRIVATE spldsl_core)

# These tests use assert for both checks and calls that exercise the code.
foreach(test_target test_phy_tiers test_e2e_modem test_mac test_sigma_delta test_serial_console test_usb_net)
    if(MSVC)
        target_compile_options(${test_target} PRIVATE /UNDEBUG)
    else()
        target_compile_options(${test_target} PRIVATE -UNDEBUG)
    endif()
endforeach()
