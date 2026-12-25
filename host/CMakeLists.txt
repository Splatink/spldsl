find_package(PkgConfig QUIET)
find_package(Threads REQUIRED)

add_library(spldsl_host_link STATIC
    common/serial_link.cpp
)
target_include_directories(spldsl_host_link PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(spldsl_host_link PUBLIC spldsl_core)

if(PkgConfig_FOUND)
    pkg_check_modules(OPUS opus)
    pkg_check_modules(PORTAUDIO portaudio-2.0)
endif()

find_path(CODEC2_INCLUDE_DIR codec2/codec2.h)
find_library(CODEC2_LIBRARY codec2)

if(CODEC2_INCLUDE_DIR AND CODEC2_LIBRARY)
    set(SPLDSL_HAS_CODEC2 1)
    message(STATUS "spldsl_voice: Codec2 enabled (${CODEC2_LIBRARY})")
else()
    set(SPLDSL_HAS_CODEC2 0)
    message(STATUS "spldsl_voice: Codec2 not found (install codec2 for 2400/450 bps support)")
endif()

if(OPUS_FOUND)
    add_library(spldsl_voice_codec STATIC
        spldsl_voice/voice_codec.cpp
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

    add_executable(test_voice_codec spldsl_voice/test_voice_codec.cpp)
    target_link_libraries(test_voice_codec PRIVATE spldsl_voice_codec spldsl_host_link)
    add_test(NAME test_voice_codec COMMAND test_voice_codec)

    if(PORTAUDIO_FOUND)
        add_executable(spldsl_voice spldsl_voice/main.cpp)
        target_include_directories(spldsl_voice PRIVATE ${PORTAUDIO_INCLUDE_DIRS})
        target_link_libraries(spldsl_voice PRIVATE
            spldsl_host_link
            spldsl_voice_codec
            ${PORTAUDIO_LIBRARIES}
            Threads::Threads
        )
    else()
        message(STATUS "spldsl_voice: PortAudio not found; skipping spldsl_voice binary")
    endif()
else()
    message(STATUS "spldsl_voice: libopus not found; skipping voice client and test_voice_codec")
endif()
