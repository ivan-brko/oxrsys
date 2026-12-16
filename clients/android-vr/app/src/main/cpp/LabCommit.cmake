# SPDX-License-Identifier: MPL-2.0
# Runs in every lab build: writes the source commit for the record files, "-dirty" added if sources were changed.
execute_process(COMMAND git rev-parse HEAD
    WORKING_DIRECTORY "${SOURCE_DIR}" OUTPUT_VARIABLE COMMIT OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
execute_process(COMMAND git status --porcelain -- . :/common
        :/clients/android-vr/app/build.gradle.kts :/clients/android-vr/app/src
    WORKING_DIRECTORY "${SOURCE_DIR}" OUTPUT_VARIABLE CHANGES COMMAND_ERROR_IS_FATAL ANY)
if(NOT CHANGES STREQUAL "")
    string(APPEND COMMIT "-dirty")
endif()
set(TEXT "#pragma once\n#define OXRSYS_LAB_COMMIT \"${COMMIT}\"\n")
set(OLD "")
if(EXISTS "${OUTPUT}")
    file(READ "${OUTPUT}" OLD)
endif()
if(NOT OLD STREQUAL TEXT)
    file(WRITE "${OUTPUT}" "${TEXT}")
endif()
