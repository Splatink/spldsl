set(SPLDSL_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${SPLDSL_ROOT}/VERSION")
file(READ "${SPLDSL_ROOT}/VERSION" SPLDSL_VERSION)
string(STRIP "${SPLDSL_VERSION}" SPLDSL_VERSION)
if(NOT SPLDSL_VERSION MATCHES "^(0|[1-9][0-9]*)[.](0|[1-9][0-9]*)[.](0|[1-9][0-9]*)$")
    message(FATAL_ERROR "VERSION must contain MAJOR.MINOR.PATCH without leading zeros")
endif()

# Refresh Git metadata even when an incremental build skips CMake configuration.
function(spldsl_add_version target)
    set(output "${CMAKE_CURRENT_BINARY_DIR}/generated")
    add_custom_target(spldsl_version
        COMMAND "${CMAKE_COMMAND}" "-DVERSION=${SPLDSL_VERSION}" "-DOUTPUT=${output}"
                -P "${SPLDSL_ROOT}/cmake/BuildVersion.cmake"
        WORKING_DIRECTORY "${SPLDSL_ROOT}"
        BYPRODUCTS "${output}/spldsl/version.hpp"
        VERBATIM)
    add_dependencies(${target} spldsl_version)
    target_include_directories(${target} PRIVATE "${output}")
endfunction()
