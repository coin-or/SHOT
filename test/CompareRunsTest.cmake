string(
    RANDOM
    LENGTH 12
    ALPHABET 0123456789abcdef test_run
)
set(SHOT_TEST_DIR "${SHOT_TEST_DIR}/${test_run}")
file(MAKE_DIRECTORY "${SHOT_TEST_DIR}")

# Runs SHOT into a debug directory. The fixed-integer NLP problems are not called at a time frequency, so that the
# runs do not depend on the time.
function(run_shot directory)
    execute_process(
        COMMAND "${SHOT_EXECUTABLE}" "${SHOT_PROBLEM}" "--debug=${SHOT_TEST_DIR}/${directory}"
                Dual.MIP.NumberOfThreads=1 Primal.FixedInteger.Frequency.Time=1e6 Termination.TimeLimit=60 ${ARGN}
        WORKING_DIRECTORY "${SHOT_TEST_DIR}"
        RESULT_VARIABLE status
        OUTPUT_VARIABLE output
        ERROR_VARIABLE error
    )
    if(NOT status EQUAL 0)
        message(FATAL_ERROR "SHOT returned ${status}.\n${output}\n${error}")
    endif()
endfunction()

function(compare_runs expected_exit first second)
    execute_process(
        COMMAND "${PYTHON_EXECUTABLE}" "${COMPARE_RUNS}" "${first}" "${second}" ${ARGN}
        RESULT_VARIABLE status
        OUTPUT_VARIABLE output
        ERROR_VARIABLE error
    )
    if(NOT status STREQUAL "${expected_exit}")
        message(FATAL_ERROR "compare_runs.py returned ${status}, expected ${expected_exit}.\n${output}\n${error}")
    endif()
    set(output
        "${output}${error}"
        PARENT_SCOPE
    )
endfunction()

function(require_output pattern)
    if(NOT output MATCHES "${pattern}")
        message(FATAL_ERROR "Missing output matching '${pattern}':\n${output}")
    endif()
endfunction()

run_shot(first)
run_shot(second)
run_shot(cutting_planes Dual.CutStrategy=1)

compare_runs(0 "${SHOT_TEST_DIR}/first" "${SHOT_TEST_DIR}/second")
require_output("The runs agree")

# The run record itself can also be given
compare_runs(0 "${SHOT_TEST_DIR}/first/summary.json" "${SHOT_TEST_DIR}/second" --run 1)

# The times differ
compare_runs(1 "${SHOT_TEST_DIR}/first" "${SHOT_TEST_DIR}/second" --include-times)
require_output("timers[.]Total")

compare_runs(1 "${SHOT_TEST_DIR}/first" "${SHOT_TEST_DIR}/cutting_planes")
require_output("summary.json: [0-9]+ differences")
require_output("iterations.csv: first difference in line [0-9]+ vs [0-9]+")
require_output("cuts.csv: first difference")

compare_runs(2 "${SHOT_TEST_DIR}/first" "${SHOT_TEST_DIR}/missing")
require_output("Cannot read the runs")

file(REMOVE_RECURSE "${SHOT_TEST_DIR}")
