# Source archives may lack Git or be unpacked inside another repository.
if(EXISTS ".git")
    execute_process(COMMAND git describe --always --abbrev=12 --dirty --match ""
        RESULT_VARIABLE status OUTPUT_VARIABLE revision OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
    if(status STREQUAL "0" AND revision MATCHES "^[0-9a-f]+(-dirty)?$")
        string(APPEND VERSION "+g${revision}")
    endif()
endif()
configure_file("${CMAKE_CURRENT_LIST_DIR}/version.hpp.in" "${OUTPUT}/spldsl/version.hpp" @ONLY)
