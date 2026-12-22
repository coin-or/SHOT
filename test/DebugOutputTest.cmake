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

# Reads a value from the run record in a debug directory, e.g., read_record(dir value runs 0 state)
function(read_record directory result)
    file(READ "${directory}/summary.json" record)
    string(
        JSON
        value
        ERROR_VARIABLE
        json_error
        GET
        "${record}"
        ${ARGN}
    )
    if(json_error)
        message(FATAL_ERROR "No ${ARGN} in the run record of ${directory}: ${json_error}\n${record}")
    endif()
    set(${result}
        "${value}"
        PARENT_SCOPE
    )
endfunction()

# Requires the JSON type of a value in the run record to match a pattern, e.g., "^(STRING|NULL)$"
function(require_record_type directory pattern)
    file(READ "${directory}/summary.json" record)
    string(
        JSON
        type
        ERROR_VARIABLE
        json_error
        TYPE
        "${record}"
        ${ARGN}
    )
    if(json_error OR NOT type MATCHES "${pattern}")
        message(FATAL_ERROR "The run record has ${ARGN} of type '${type}', not ${pattern}: ${json_error}\n${record}")
    endif()
endfunction()

function(require_record directory expected)
    read_record("${directory}" value ${ARGN})
    if(NOT value STREQUAL "${expected}")
        message(FATAL_ERROR "The run record of ${directory} has ${ARGN} = '${value}' and not '${expected}'.")
    endif()
endfunction()

# Requires a path in the run record to match, after converting the native separators of Windows
function(require_record_path directory expected)
    read_record("${directory}" value ${ARGN})
    file(TO_CMAKE_PATH "${value}" value)
    if(NOT value STREQUAL "${expected}")
        message(FATAL_ERROR "The run record of ${directory} has the path ${ARGN} = '${value}' and not '${expected}'.")
    endif()
endfunction()

function(require_number_of_runs directory expected)
    file(READ "${directory}/summary.json" record)
    string(JSON number LENGTH "${record}" runs)
    if(NOT number EQUAL expected OR EXISTS "${directory}/summary.json.tmp")
        message(
            FATAL_ERROR "The run record of ${directory} has ${number} runs and not ${expected}, "
                        "or its temporary file was left.\n${record}"
        )
    endif()
endfunction()

# Reads the entry of a setting in the last run of the run record
function(read_record_setting directory name result)
    file(READ "${directory}/summary.json" record)
    string(JSON number_of_runs LENGTH "${record}" runs)
    math(EXPR last "${number_of_runs} - 1")
    string(
        JSON
        settings
        GET
        "${record}"
        runs
        ${last}
        settings
    )
    string(JSON number LENGTH "${settings}")
    math(EXPR end "${number} - 1")
    foreach(i RANGE ${end})
        string(JSON setting_name GET "${settings}" ${i} name)
        if(setting_name STREQUAL name)
            string(JSON setting GET "${settings}" ${i})
            set(${result}
                "${setting}"
                PARENT_SCOPE
            )
            return()
        endif()
    endforeach()
    message(FATAL_ERROR "No setting ${name} in the run record of ${directory}:\n${settings}")
endfunction()

function(require_setting directory name expected)
    read_record_setting("${directory}" "${name}" setting)
    string(JSON value GET "${setting}" ${ARGN})
    if(NOT value STREQUAL "${expected}")
        message(FATAL_ERROR "Setting ${name} has ${ARGN} = '${value}' and not '${expected}':\n${setting}")
    endif()
endfunction()

run_shot(0 "${point}" "--debug=${debug_dir}" Output.Debug.FlushLog=true)
require_output("Point is complete and finite")
require_output("Original problem [(]input bounds[)]\nObjective value: 1.5")
require_output("Current bounds in the original problem\n  x: value 1.5, bounds [[]0, 1[]]")
require_output("Reformulated problem [(]current bounds[)]\nObjective value: 1.5")
require_output("constraint .*compl")

# The same evaluation as a table, with the current bounds beside the input bounds
file(READ "${debug_dir}/point_evaluation.csv" output)
require_output("^problem,kind,name,value,lower,upper,violation\n")
require_output("\noriginal,objective,objective,1.5,,,0\n")
require_output("\noriginal,variable,x,1.5,0,2,0\n")
require_output("\noriginal,current bounds,x,1.5,0,1,0.5\n")
require_output("\noriginal,constraint,limit,1.5,-inf,1,0.5\n")
require_output("\nreformulated,variable,x,1.5,0,1,0.5\n")

file(READ "${debug_dir}/phases.log" output)
# Each line starts with the local time and the elapsed seconds
require_output(
    "^[0-9]+-[0-9]+-[0-9]+T[0-9][0-9]:[0-9][0-9]:[0-9][0-9][.][0-9][0-9][0-9][+-][0-9][0-9]:[0-9][0-9] +[0-9]+[.][0-9][0-9][0-9]  Read problem"
)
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

# The run record of the point evaluation, with the sources of the settings. The optimality-based bound tightening has
# a recommended value for the nonconvex problem and is turned off on the command line. The recommended value depends
# on whether the default MIP solver of the build solves the problem directly.
require_record("${debug_dir}" 1 schema_version)
require_record("${debug_dir}" "command line" process interface)
require_number_of_runs("${debug_dir}" 1)
require_record("${debug_dir}" finished runs 0 state)
require_record("${debug_dir}" "problem set" runs 0 phase)
require_record("${debug_dir}" "Point evaluated" runs 0 termination)
require_record_path("${debug_dir}" "${problem}" runs 0 problem file)
read_record("${debug_dir}" hash runs 0 problem file_hash_fnv1a64)
read_record("${debug_dir}" started runs 0 started)
if(NOT hash MATCHES "^[0-9a-f]+$" OR NOT started MATCHES "^[0-9]+-[0-9]+-[0-9]+T[0-9:.]+[+-][0-9][0-9]:[0-9][0-9]$")
    message(FATAL_ERROR "The run record has the problem hash '${hash}' and the start time '${started}'.")
endif()
require_setting("${debug_dir}" Output.Debug.FlushLog ON value)
require_setting("${debug_dir}" Output.Debug.FlushLog OFF default)
require_setting("${debug_dir}" Output.Debug.FlushLog "command line" source)
require_setting("${debug_dir}" Presolve.OptimalityBased.Use OFF value)
require_setting("${debug_dir}" Presolve.OptimalityBased.Use recommended sources 0 source)
require_setting("${debug_dir}" Presolve.OptimalityBased.Use "command line" sources 1 source)
require_record("${debug_dir}" ON runs 0 debug phase_log)

# The hash at build time is set by every build, and each compiled backend has a version, null when it is not known
read_record("${debug_dir}" hash_at_build build git_hash_at_build)
if(hash_at_build STREQUAL "")
    message(FATAL_ERROR "The run record has no git hash at build time.")
endif()
file(READ "${debug_dir}/summary.json" record)
string(JSON number_of_backends LENGTH "${record}" build backends)
if(number_of_backends EQUAL 0)
    message(FATAL_ERROR "The run record lists no compiled backends.")
endif()
math(EXPR last_backend "${number_of_backends} - 1")
foreach(index RANGE ${last_backend})
    string(
        JSON
        backend
        MEMBER
        "${record}"
        build
        backends
        ${index}
    )
    require_record_type("${debug_dir}" "^(STRING|NULL)$" build backends "${backend}" version)
    if(backend STREQUAL "Ipopt")
        require_record_type("${debug_dir}" "^(ARRAY|NULL)$" build backends Ipopt linear_solvers)
        require_record_type("${debug_dir}" "^(ARRAY|NULL)$" build backends Ipopt loadable_linear_solvers)
    endif()
endforeach()

execute_process(
    COMMAND
        "${SHOT_EXECUTABLE}" "${problem}" "--debug=${debug_dir}" "--osrl=${SHOT_TEST_DIR}/solved.osrl"
        Presolve.InitialPOA.Use=false Presolve.OptimalityBased.Use=false Presolve.DualReductions=0
        Model.Reformulation.Complementarity.Formulation=1 Output.Debug.RotateDirectory=false
        "Output.BoundHistory.Path=${SHOT_TEST_DIR}/bounds.csv" "Output.RunRecord.Path=${SHOT_TEST_DIR}/record.json"
        "Output.SolutionPoint.Path=${SHOT_TEST_DIR}/solution.txt"
    WORKING_DIRECTORY "${SHOT_TEST_DIR}"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE output
    ERROR_VARIABLE error
)
if(NOT status STREQUAL "0")
    message(FATAL_ERROR "Normal solve returned ${status}.\n${output}\n${error}")
endif()

# A new process replaces the run record, and its run ends when the problem is solved
require_number_of_runs("${debug_dir}" 1)
require_record("${debug_dir}" finished runs 0 state)
require_record("${debug_dir}" solving runs 0 phase)
read_record("${debug_dir}" termination runs 0 termination)
read_record("${debug_dir}" mip_solver runs 0 solvers mip)
read_record(
    "${debug_dir}"
    reformulated_variables
    runs
    0
    problem
    reformulated
    variables
)
if(termination STREQUAL ""
   OR mip_solver STREQUAL ""
   OR reformulated_variables LESS 2
)
    message(FATAL_ERROR "The finished run lacks its termination, MIP solver or reformulated problem.")
endif()
require_record_type("${debug_dir}" "^NUMBER$" runs 0 bounds primal)
require_record_type("${debug_dir}" "^NUMBER$" runs 0 bounds primal_dual_integral)
require_record_type("${debug_dir}" "^OBJECT$" runs 0 bounds primal_changes_by_source)
file(READ "${debug_dir}/phases.log" output)
require_output("Build MIP model")
require_output("Solve dual problem in iteration [0-9]+")

# The bound history is written to the debug directory and to Output.BoundHistory.Path
file(READ "${debug_dir}/bounds.csv" output)
require_output(
    "^time,primalBound,globalDualBound,currentDualBound,iteration,gap,integral,primalSource,primalGap,primalIntegral,dualGap,dualIntegral\n"
)
file(READ "${SHOT_TEST_DIR}/bounds.csv" bound_history)
if(NOT bound_history STREQUAL output)
    message(FATAL_ERROR "The bound history in Output.BoundHistory.Path differs from bounds.csv.")
endif()

# The primal solution is written to solution.txt in the debug directory and to Output.SolutionPoint.Path, as a point
# file that --evaluate-point reads back
file(READ "${debug_dir}/solution.txt" output)
require_output("^# The primal solution of [^\n]* by SHOT [^\n]*\n# Objective value: [^\n]*\n# Terminated [^\n]*\n")
require_output("\nx [-0-9.e]+\ny [-0-9.e]+\n$")
file(READ "${SHOT_TEST_DIR}/solution.txt" solution_point)
if(NOT solution_point STREQUAL output)
    message(FATAL_ERROR "The primal solution in Output.SolutionPoint.Path differs from solution.txt.")
endif()
run_shot(0 "${SHOT_TEST_DIR}/solution.txt")
require_output("Point is complete and finite")
require_output("Violations above tolerance: 0")

# The run record is written to the debug directory and to Output.RunRecord.Path, and without debug mode only to the
# latter, without the sections of the debug logs
file(READ "${debug_dir}/summary.json" output)
file(READ "${SHOT_TEST_DIR}/record.json" run_record)
if(NOT run_record STREQUAL output)
    message(FATAL_ERROR "The run record in Output.RunRecord.Path differs from summary.json.")
endif()

set(record_dir "${SHOT_TEST_DIR}/record-without-debug")
file(REMOVE_RECURSE "${record_dir}")
file(MAKE_DIRECTORY "${record_dir}")
execute_process(
    COMMAND "${SHOT_EXECUTABLE}" "${problem}" Presolve.InitialPOA.Use=false Presolve.OptimalityBased.Use=false
            "Output.RunRecord.Path=${record_dir}/summary.json"
    WORKING_DIRECTORY "${record_dir}"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE output
    ERROR_VARIABLE error
)
if(NOT status STREQUAL "0")
    message(FATAL_ERROR "Solve with Output.RunRecord.Path returned ${status}.\n${output}\n${error}")
endif()
require_number_of_runs("${record_dir}" 1)
require_record("${record_dir}" finished runs 0 state)
require_record_type("${record_dir}" "^STRING$" runs 0 result termination_reason)
require_record_type("${record_dir}" "^NUMBER$" runs 0 result iterations)
require_record_type("${record_dir}" "^OBJECT$" runs 0 timers)
foreach(
    section
    debug
    cuts
    nlp_calls
    primal_candidates
    bound_changes
    iteration_rows
    mip_solution_check
)
    require_record_type("${record_dir}" "^NULL$" runs 0 ${section})
endforeach()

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
# A variable that presolve substitutes keeps its value, so the point is also evaluated in the reformulated problem
set(substitution_dir "${SHOT_TEST_DIR}/substitution")
run_shot(0 "${osrl}" "--debug=${substitution_dir}" Presolve.ProportionalVariables.Use=true)
require_output("Proportional variables: +1 variable substituted")
require_output("Reformulated problem [(]current bounds[)]")
file(READ "${substitution_dir}/point_evaluation.csv" output)
require_output("\nreformulated,variable,y,")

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

# Settings from an options file
set(options_file "${SHOT_TEST_DIR}/run-record.opt")
file(WRITE "${options_file}" "Termination.TimeLimit = 100.0\n")
set(record_dir "${SHOT_TEST_DIR}/record")
run_shot(0 "${point}" "--debug=${record_dir}" "--opt=${options_file}")
require_record_path("${record_dir}" "${options_file}" process options_files 0)
require_setting("${record_dir}" Termination.TimeLimit "options file" source)

# A problem that cannot be read ends its run as failed, with the error
set(problem "${SHOT_TEST_DIR}/broken.osil")
file(WRITE "${problem}" "<osil><instanceData>\n")
run_shot(2 "${point}" "--debug=${record_dir}")
require_number_of_runs("${record_dir}" 1)
require_record("${record_dir}" failed runs 0 state)
read_record("${record_dir}" errors runs 0 messages errors)
if(errors LESS 1)
    message(FATAL_ERROR "The failed run has no errors in the run record.")
endif()
