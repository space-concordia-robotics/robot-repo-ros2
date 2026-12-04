cmake_minimum_required(VERSION 3.22)

function(run_git)
    execute_process(
            COMMAND "${GIT_EXECUTABLE}" ${ARGN}
            WORKING_DIRECTORY "${SOURCE_DIR}"
            RESULT_VARIABLE RESULT
            OUTPUT_VARIABLE OUTPUT
            ERROR_VARIABLE ERROR
    )

    if (NOT RESULT EQUAL 0)
        message(FATAL_ERROR
                "Git command failed:\n"
                "git ${ARGN}\n"
                "${OUTPUT}\n${ERROR}"
        )
    endif ()
endfunction()

# reset everything to unmodified state
run_git(submodule foreach --recursive "git reset --hard && git clean -fdx")

run_git(reset --hard HEAD)
run_git(clean -fdx)

# apply patch
run_git(apply "${PATCH_FILE}")
