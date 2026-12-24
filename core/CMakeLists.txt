cmake_minimum_required(VERSION 3.16)

set(SPLDSL_CORE_SOURCES
    src/dsp_utils.cpp
    src/fec.cpp
    src/phy_manchester.cpp
    src/phy_fsk.cpp
    src/phy_dsss.cpp
    src/ble_protocol.cpp
    src/mac_tdd.cpp
    src/modem.cpp
)

if(DEFINED ESP_PLATFORM)
    idf_component_register(
        SRCS ${SPLDSL_CORE_SOURCES}
        INCLUDE_DIRS "include"
    )
    target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
else()
    add_library(spldsl_core STATIC ${SPLDSL_CORE_SOURCES})
    target_include_directories(spldsl_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    target_compile_features(spldsl_core PUBLIC cxx_std_17)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(spldsl_core PRIVATE -Wall -Wextra -Wno-unused-parameter)
    endif()
endif()
