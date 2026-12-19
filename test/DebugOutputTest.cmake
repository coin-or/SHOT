string(
    RANDOM
    LENGTH 12
    ALPHABET 0123456789abcdef test_run
)
set(SHOT_TEST_DIR "${SHOT_TEST_DIR}/${test_run}")
file(MAKE_DIRECTORY "${SHOT_TEST_DIR}")
set(debug_dir "${SHOT_TEST_DIR}/debug")
file(MAKE_DIRECTORY "${debug_dir}")
file(WRITE "${debug_dir}/phases.log" "stale marker\n")
file(WRITE "${debug_dir}/dualiter42_problem.mps.gz" "stale model\n")
file(WRITE "${debug_dir}/notes.txt" "keep\n")

set(problem "${SHOT_TEST_DIR}/complementarity.osil")
file(
    WRITE "${problem}"
    [=[<osil><instanceHeader/><instanceData>
<variables numberOfVariables="2">
  <var name="x" type="C" lb="0" ub="2"/>
  <var name="y" type="C" lb="0" ub="2"/>
</variables>
<objectives numberOfObjectives="1">
  <obj name="obj" maxOrMin="min" numberOfObjCoef="1"><coef idx="0">1</coef></obj>
</objectives>
<constraints numberOfConstraints="2">
  <con name="product" lb="0" ub="0"/>
  <con name="limit" ub="1"/>
</constraints>
<linearConstraintCoefficients numberOfValues="1">
  <start><el>0</el><el>1</el><el>1</el></start>
  <rowIdx><el>1</el></rowIdx><value><el>1</el></value>
</linearConstraintCoefficients>
<quadraticCoefficients numberOfQuadraticTerms="1">
  <qTerm idx="0" idxOne="0" idxTwo="1" coef="1"/>
</quadraticCoefficients>
</instanceData></osil>
]=]
)

set(point "${SHOT_TEST_DIR}/point.txt")
set(osrl "${SHOT_TEST_DIR}/point.osrl")
set(result_file "${SHOT_TEST_DIR}/unexpected.osrl")
file(WRITE "${point}" "y 1\nx 1.5\n")
file(
    WRITE "${osrl}"
    [=[<osrl><optimization><solution><variables><values numberOfVar="2">
<var name="y" idx="1">0</var><var name="x" idx="0">0</var>
</values></variables></solution></optimization></osrl>
]=]
)

function(run_shot expected_exit point_file)
    execute_process(
        COMMAND
            "${SHOT_EXECUTABLE}" "${problem}" "--evaluate-point=${point_file}" "--osrl=${result_file}"
            Presolve.InitialPOA.Use=false Presolve.OptimalityBased.Use=false Presolve.DualReductions=0
            Model.Reformulation.Complementarity.Formulation=1 ${ARGN}
        WORKING_DIRECTORY "${SHOT_TEST_DIR}"
        RESULT_VARIABLE status
        OUTPUT_VARIABLE output
        ERROR_VARIABLE error
    )
    if(NOT status STREQUAL "${expected_exit}")
        message(FATAL_ERROR "SHOT returned ${status}, expected ${expected_exit}.\n${output}\n${error}")
    endif()
    if(EXISTS "${result_file}")
        message(FATAL_ERROR "Point evaluation wrote a solve result.")
    endif()
    set(output
        "${output}"
        PARENT_SCOPE
    )
endfunction()

function(require_output pattern)
    if(NOT output MATCHES "${pattern}")
        message(FATAL_ERROR "Missing '${pattern}' in output:\n${output}")
    endif()
endfunction()

run_shot(0 "${point}" "--debug=${debug_dir}" Output.Debug.FlushLog=true)
require_output("Point is complete and finite")
require_output("Original problem [(]input bounds[)]\nObjective value: 1.5")
require_output("Current bounds in the original problem\n  x: value 1.5, bounds [[]0, 1[]]")
require_output("Reformulated problem [(]current bounds[)]\nObjective value: 1.5")
require_output("constraint .*compl")

file(READ "${debug_dir}/phases.log" output)
require_output("Read problem")
require_output("Simplify model expressions")
require_output("Task FBBT")
require_output("Reformulate complementarity")
if(output MATCHES "stale marker"
   OR NOT EXISTS "${debug_dir}/dualiter42_problem.mps.gz"
   OR EXISTS "${debug_dir}.old1"
   OR NOT EXISTS "${debug_dir}/notes.txt"
)
    message(FATAL_ERROR "Debug directory rotation was not disabled by default.")
endif()

execute_process(
    COMMAND
        "${SHOT_EXECUTABLE}" "${problem}" "--debug=${debug_dir}" "--osrl=${SHOT_TEST_DIR}/solved.osrl"
        Presolve.InitialPOA.Use=false Presolve.OptimalityBased.Use=false Presolve.DualReductions=0
        Model.Reformulation.Complementarity.Formulation=1 Output.Debug.RotateDirectory=false
    WORKING_DIRECTORY "${SHOT_TEST_DIR}"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE output
    ERROR_VARIABLE error
)
if(NOT status STREQUAL "0")
    message(FATAL_ERROR "Normal solve returned ${status}.\n${output}\n${error}")
endif()
file(READ "${debug_dir}/phases.log" output)
require_output("Build MIP model")
require_output("Solve dual problem in iteration [0-9]+")

set(archive_dir "${SHOT_TEST_DIR}/rotate")
file(MAKE_DIRECTORY "${archive_dir}/nested")
file(WRITE "${archive_dir}/notes.txt" "previous notes\n")
file(WRITE "${archive_dir}/nested/previous.txt" "previous output\n")
file(MAKE_DIRECTORY "${archive_dir}.old1")
file(WRITE "${archive_dir}.old1/notes.txt" "oldest run\n")
run_shot(0 "${point}" "--debug=${archive_dir}/" Output.Debug.RotateDirectory=true)
file(READ "${archive_dir}.old2/notes.txt" archived_notes)
file(READ "${archive_dir}.old1/notes.txt" oldest_notes)
file(READ "${archive_dir}/phases.log" output)
require_output("Reformulate complementarity")
if(NOT oldest_notes STREQUAL "oldest run\n"
   OR NOT archived_notes STREQUAL "previous notes\n"
   OR NOT EXISTS "${archive_dir}.old2/nested/previous.txt"
   OR EXISTS "${archive_dir}/notes.txt"
   OR EXISTS "${archive_dir}/nested"
)
    message(FATAL_ERROR "Debug directory rotation did not archive the entire directory.")
endif()

set(first_dir "${SHOT_TEST_DIR}/first-run")
run_shot(0 "${point}" "--debug=${first_dir}" Output.Debug.RotateDirectory=true)
if(NOT EXISTS "${first_dir}/phases.log" OR EXISTS "${first_dir}.old1")
    message(FATAL_ERROR "Debug directory rotation created an archive on the first run.")
endif()

# Rotation would move the working directory, which also holds the problem, the point and the log file
set(cwd_dir "${SHOT_TEST_DIR}/cwd")
file(MAKE_DIRECTORY "${cwd_dir}")
file(COPY "${problem}" "${point}" DESTINATION "${cwd_dir}")
execute_process(
    COMMAND "${SHOT_EXECUTABLE}" complementarity.osil --evaluate-point=point.txt --debug=.
            Output.Debug.RotateDirectory=true
    WORKING_DIRECTORY "${cwd_dir}"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE output
    ERROR_VARIABLE error
)
string(APPEND output "${error}")
if(NOT status STREQUAL "2"
   OR EXISTS "${cwd_dir}.old1"
   OR NOT EXISTS "${cwd_dir}/complementarity.osil"
)
    message(FATAL_ERROR "Debug directory rotation moved the working directory (exit ${status}).\n${output}")
endif()
require_output("Output.Debug.RotateDirectory would move the working directory")

# Rotation would move the problem file, which is in the debug directory
set(input_dir "${SHOT_TEST_DIR}/inputs")
file(MAKE_DIRECTORY "${input_dir}")
file(COPY "${problem}" DESTINATION "${input_dir}")
set(saved_problem "${problem}")
set(problem "${input_dir}/complementarity.osil")
run_shot(2 "${point}" "--debug=${input_dir}" Output.Debug.RotateDirectory=true)
set(problem "${saved_problem}")
require_output("Output.Debug.RotateDirectory would move the problem file")
if(EXISTS "${input_dir}.old1" OR NOT EXISTS "${input_dir}/complementarity.osil")
    message(FATAL_ERROR "Debug directory rotation moved the problem file.")
endif()

run_shot(0 "${osrl}")
require_output("Auxiliary s_complb_[0-9]+: chose 1 at a selector tie")
require_output("Reformulated problem [(]current bounds[)]\nObjective value: 0")
require_output("Violations above tolerance: 0")

file(WRITE "${point}" "x 1\n")
run_shot(2 "${point}")
require_output("Point is incomplete. Missing values: y")
file(WRITE "${point}" "x 1\ny inf\n")
run_shot(2 "${point}")
require_output("Point is not finite: y")

set(problem "${SHOT_TEST_DIR}/substitution.osil")
file(
    WRITE "${problem}"
    [=[<osil><instanceHeader/><instanceData>
<variables numberOfVariables="2">
  <var name="x" type="C" lb="0" ub="2"/>
  <var name="y" type="C" lb="0" ub="2"/>
</variables>
<objectives numberOfObjectives="1">
  <obj name="obj" maxOrMin="min" numberOfObjCoef="1"><coef idx="0">1</coef></obj>
</objectives>
<constraints numberOfConstraints="1"><con name="equal" lb="0" ub="0"/></constraints>
<linearConstraintCoefficients numberOfValues="2">
  <start><el>0</el><el>1</el><el>2</el></start>
  <rowIdx><el>0</el><el>0</el></rowIdx><value><el>1</el><el>-1</el></value>
</linearConstraintCoefficients>
<quadraticCoefficients numberOfQuadraticTerms="1">
  <qTerm idx="-1" idxOne="0" idxTwo="0" coef="1"/>
</quadraticCoefficients>
</instanceData></osil>
]=]
)
run_shot(0 "${osrl}" Presolve.ProportionalVariables.Use=true)
require_output("Reformulated problem: inconclusive [(]no forward mapping after presolve substitutions[)]")

# Minimizing x fixes x at its lower bound by a dual reduction, so the feasible point with x = 1 violates the
# reformulated problem, and the report says why
set(problem "${SHOT_TEST_DIR}/monotone.osil")
file(
    WRITE "${problem}"
    [=[<osil><instanceHeader/><instanceData>
<variables numberOfVariables="2">
  <var name="x" type="C" lb="0" ub="2"/>
  <var name="y" type="C" lb="0" ub="2"/>
</variables>
<objectives numberOfObjectives="1">
  <obj name="obj" maxOrMin="min" numberOfObjCoef="1"><coef idx="0">1</coef></obj>
</objectives>
<constraints numberOfConstraints="1"><con name="limit" ub="3"/></constraints>
<linearConstraintCoefficients numberOfValues="2">
  <start><el>0</el><el>1</el><el>2</el></start>
  <rowIdx><el>0</el><el>0</el></rowIdx><value><el>1</el><el>1</el></value>
</linearConstraintCoefficients>
</instanceData></osil>
]=]
)
file(WRITE "${point}" "x 1\ny 1\n")
run_shot(0 "${point}" Presolve.DualReductions=2)
require_output("Original problem [(]input bounds[)]\nObjective value: 1\n.*Violations above tolerance: 0")
require_output("Note: presolve applied dual reductions")
require_output("Reformulated problem [(]current bounds[)].*upper bound x")
run_shot(0 "${point}")
if(output MATCHES "Note: presolve applied dual reductions")
    message(FATAL_ERROR "The dual reduction note is shown without dual reductions:\n${output}")
endif()
