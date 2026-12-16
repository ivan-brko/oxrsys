# SPDX-License-Identifier: MPL-2.0
# Writes the source commit for the lab record headers, at every build and only when it changed.
# usage: cmake -DSOURCE_DIR=<repo> -DOUTPUT=<header> -P LabCommit.cmake

set(commit "unknown")
execute_process(COMMAND git -C "${SOURCE_DIR}" rev-parse HEAD
    OUTPUT_VARIABLE head RESULT_VARIABLE result OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(result EQUAL 0)
    set(commit "${head}")
    execute_process(COMMAND git --no-optional-locks -C "${SOURCE_DIR}" status --porcelain
        OUTPUT_VARIABLE changes RESULT_VARIABLE result ERROR_QUIET)
    if(NOT result EQUAL 0 OR NOT changes STREQUAL "")
        string(APPEND commit "-dirty")
    endif()
endif()
file(CONFIGURE OUTPUT "${OUTPUT}" CONTENT "#pragma once\n#define OXRSYS_LAB_COMMIT \"${commit}\"\n")
