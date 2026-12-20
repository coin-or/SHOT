# Writes the git hash of the source tree to a header at every build, so that the console header and the run record have
# the hash of the sources that were built and not only of those that were configured. The header is rewritten only when the hash
# changes, so that an unchanged tree is not recompiled.
#
# cmake -DGIT=<git> -DSOURCE_DIR=<source> -DOUTPUT=<header> -P SHOTGitHash.cmake

cmake_minimum_required(VERSION 3.20)

set(GITHASH_AT_BUILD "n/a")

if(GIT AND EXISTS "${SOURCE_DIR}/.git")
    execute_process(
        COMMAND "${GIT}" describe --always --dirty
        WORKING_DIRECTORY "${SOURCE_DIR}"
        OUTPUT_VARIABLE GIT_DESCRIBE_OUTPUT
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE GIT_DESCRIBE_RESULT
        ERROR_QUIET
    )

    if(GIT_DESCRIBE_RESULT EQUAL 0 AND NOT GIT_DESCRIBE_OUTPUT STREQUAL "")
        # As for the hash at configure time, the tag and the number of commits since it are removed
        string(REGEX REPLACE "^.*-g" "" GITHASH_AT_BUILD "${GIT_DESCRIBE_OUTPUT}")
    endif()
endif()

file(
    CONFIGURE OUTPUT "${OUTPUT}" CONTENT "#pragma once\n\n#define SHOT_GITHASH_AT_BUILD \"@GITHASH_AT_BUILD@\"\n" @ONLY
)
