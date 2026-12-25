find_package(PkgConfig QUIET)
find_package(Threads REQUIRED)

add_library(spldsl_host_link STATIC
    common/serial_link.cpp
)
target_include_directories(spldsl_host_link PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(spldsl_host_link PUBLIC spldsl_core)

add_library(spldsl_file_transfer STATIC
    files/file_transfer.cpp
)
target_include_directories(spldsl_file_transfer PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(spldsl_file_transfer PUBLIC spldsl_core)

add_executable(test_file_transfer tests/test_file_transfer.cpp)
target_link_libraries(test_file_transfer PRIVATE spldsl_file_transfer)
add_test(NAME test_file_transfer COMMAND test_file_transfer)

if(PkgConfig_FOUND)
    pkg_check_modules(OPUS opus)
    pkg_check_modules(PIPEWIRE libpipewire-0.3)
    pkg_check_modules(ADWAITA libadwaita-1)
endif()

find_path(CODEC2_INCLUDE_DIR codec2/codec2.h)
find_library(CODEC2_LIBRARY codec2)

if(CODEC2_INCLUDE_DIR AND CODEC2_LIBRARY)
    set(SPLDSL_HAS_CODEC2 1)
    message(STATUS "spldsl: Codec2 enabled (${CODEC2_LIBRARY})")
else()
    set(SPLDSL_HAS_CODEC2 0)
    message(STATUS "spldsl: Codec2 not found (install codec2 for 2400/450 bps support)")
endif()

if(OPUS_FOUND)
    add_library(spldsl_voice_codec STATIC
        voice/voice_codec.cpp
    )
    target_include_directories(spldsl_voice_codec PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
        ${OPUS_INCLUDE_DIRS}
    )
    target_link_libraries(spldsl_voice_codec PUBLIC spldsl_core ${OPUS_LIBRARIES})
    target_compile_definitions(spldsl_voice_codec PUBLIC SPLDSL_HAS_CODEC2=${SPLDSL_HAS_CODEC2})
    if(SPLDSL_HAS_CODEC2)
        target_include_directories(spldsl_voice_codec PUBLIC "${CODEC2_INCLUDE_DIR}")
        target_link_libraries(spldsl_voice_codec PUBLIC "${CODEC2_LIBRARY}")
    endif()

    add_executable(test_voice_codec tests/test_voice_codec.cpp)
    target_link_libraries(test_voice_codec PRIVATE spldsl_voice_codec spldsl_host_link)
    add_test(NAME test_voice_codec COMMAND test_voice_codec)

    if(PIPEWIRE_FOUND AND ADWAITA_FOUND)
        add_executable(spldsl
            app/main.cpp
            audio/pw_audio.cpp
        )
        target_include_directories(spldsl PRIVATE
            ${PIPEWIRE_INCLUDE_DIRS}
            ${ADWAITA_INCLUDE_DIRS}
        )
        target_compile_options(spldsl PRIVATE
            ${PIPEWIRE_CFLAGS_OTHER}
            ${ADWAITA_CFLAGS_OTHER}
        )
        target_link_libraries(spldsl PRIVATE
            spldsl_host_link
            spldsl_file_transfer
            spldsl_voice_codec
            ${PIPEWIRE_LIBRARIES}
            ${ADWAITA_LIBRARIES}
            Threads::Threads
        )
    else()
        message(STATUS "spldsl: libpipewire-0.3 or libadwaita-1 not found; skipping spldsl GUI binary")
    endif()
else()
    message(STATUS "spldsl: libopus not found; skipping spldsl and test_voice_codec")
endif()
