# The name of the test executable file
set(TEST_EXE_NAME test_runner)
set(CMAKE_CXX_STANDARD 17)

# The main groups of tests, there should be a file matching the name +"test".cpp
# in the test directory
set(cpptests Model Settings MIPCapabilities PrimalNLP)
set(MIPCapabilities_parts
    1
    2
    3
    4
    5
    6
    7
    8
    9
)
set(PrimalNLP_parts 1 2 4 9 13)

if(HAS_IPOPT)
    list(
        APPEND
        PrimalNLP_parts
        3
        5
        6
        7
        8
        10
        11
        12
        14
        15
        16
        17
        18
        19
    )
endif()

add_test(
    NAME GurobiVersion
    COMMAND
        ${CMAKE_COMMAND} -DSHOT_SOURCE_DIR=${PROJECT_SOURCE_DIR}
        -DSHOT_TEST_DIR=${PROJECT_BINARY_DIR}/test/gurobi-version -P
        ${CMAKE_CURRENT_SOURCE_DIR}/GurobiVersionTest.cmake
)

set(Model_parts
    1
    2
    3
    4
    5
    6
    7
    8
    9
    10
    11
    12
    13
    14
    15
    16
    17
    18
    19
    20
    21
    22
    23
    24
    25
    26
    27
    28
    29
    31
    33
    34
    35
    36
    37
    38
    39
    40
    41
    42
    43
    44
    45
    46
    47
    49
    50
    51
    52
    53
    54
    55
    56
    57
    58
    59
    60
    61
    62
    63
    64
    65
    66
    67
    68
    69
    70
    71
    72
    73
    74
    75
    76
    77
    78
    79
    80
    81
    82
    83
    84
    85
    86
    87
    88
    89
    90
    91
    92
    93
    94
    95
    96
    97
    98
    99
    100
    101
    102
) # The different parts of each test (if any)

# Polishing needs an NLP solver that refines the solution beyond the outer approximation of SHOT
if(HAS_IPOPT)
    list(APPEND Model_parts 30)
endif()

set(Settings_parts
    1
    2
    3
    4
    5
    6
    7
    8
    9
    10
    11
    12
    13
    14
)

if(HAS_CBC)
    set(Cbc_parts 12)
    set(cpptests ${cpptests} Cbc)
endif()

if(HAS_CPLEX)
    set(Cplex_parts
        9
        10
        11
        12
        16
        17
        18
        19
        20
        21
        22
        23
        24
        25
        26
        27
        28
        29
        30
        31
        32
        33
    )
    set(cpptests ${cpptests} Cplex)
endif()

if(HAS_GUROBI)
    set(Gurobi_parts
        9
        10
        11
        12
        16
        17
        18
        19
        20
        21
        22
        23
        24
    )
    set(cpptests ${cpptests} Gurobi)
endif()

if(HAS_HIGHS)
    set(Highs_parts
        12
        13
        14
        15
        16
        17
        18
        19
    )
    set(cpptests ${cpptests} Highs)
endif()

if(HAS_SCIP)
    set(SCIP_parts
        11
        12
        13
        14
        15
        16
        17
        18
        19
        20
        21
    )
    set(cpptests ${cpptests} SCIP)
endif()

if(HAS_GAMS)
    set(GAMS_parts
        2
        3
        4
        5
        6
        7
        8
        9
        10
        11
        12
        13
        14
        15
        16
        17
        18
    )
    # HiGHS does not implement SHOT's SOS interface.
    if(NOT
       (HAS_CBC
        OR HAS_CPLEX
        OR HAS_GUROBI)
    )
        list(REMOVE_ITEM GAMS_parts 8 9 10)
    endif()
    set(cpptests ${cpptests} GAMS)
endif()

# The tests that do not depend on the MIP solver, which are run once for every compiled MIP solver
set(MIPSolver_parts
    1
    2
    3
    4
    5
    6
    7
    8
    9
    10
    11
    12
    13
    14
    15
)
set(cpptests ${cpptests} MIPSolver)
set(DualBound_parts
    1
    2
    3
    4
    5
    6
    7
    8
    9
    10
    11
    12
    13
    14
    15
    16
    17
    18
    19
    20
    21
    22
    23
    24
    25
    26
    27
    28
)
set(cpptests ${cpptests} DualBound)

set(OptimalityBasedBoundTightening_parts
    1
    2
    3
    4
    5
    6
    7
    8
    9
    10
    11
    12
    13
    14
    15
    16
    17
    18
    19
    20
    21
)
set(cpptests ${cpptests} OptimalityBasedBoundTightening)

set(Presolve_parts
    1
    2
    3
    4
    5
    6
    7
    8
    9
    10
    11
    12
    13
    14
    15
    16
    17
    18
    19
    20
    21
    22
    23
)
set(cpptests ${cpptests} Presolve)

set(Determinism_parts 1 2 3)
set(cpptests ${cpptests} Determinism)

set(Solver_parts
    1
    2
    3
    4
    5
    6
    7
    8
    9
    10
    12
    13
    15
    16
    17
    18
    19
    20
    21
    22
    23
    24
    25
    27
    29
    31
    32
    33
    34
    35
    36
    37
    38
    39
    40
    41
    42
    43
    44
    45
    50
    51
    54
    55
    56
    57
    59
    60
    61
    62
    63
    64
    65
    66
    67
    68
    69
    70
    71
    72
    73
    74
    75
    76
    78
    79
    80
    81
    82
    83
    84
    85
    86
    87
    88
    89
    90
    91
    93
    94
    95
    96
    97
    99
    100
)
# These need the solutions of nonconvex NLP problems, which SHOT itself does not find without an NLP solver
if(HAS_IPOPT)
    list(
        APPEND
        Solver_parts
        30
        46
        53
        77
        92
        98
    )
endif()
if(HAS_GUROBI)
    list(APPEND Solver_parts 52)
endif()
# These loop over the MIP solvers that have shown the problem, and check nothing without one of them
if(HAS_CBC
   OR HAS_CPLEX
   OR HAS_GUROBI
   OR HAS_HIGHS
)
    list(APPEND Solver_parts 47)
endif()
if(HAS_CPLEX OR HAS_HIGHS)
    list(APPEND Solver_parts 48)
endif()
if(HAS_CBC OR HAS_GUROBI)
    list(APPEND Solver_parts 49)
endif()
if(HAS_CBC OR HAS_HIGHS)
    list(APPEND Solver_parts 58)
endif()
set(cpptests ${cpptests} Solver)

set(StrategySelection_parts)
if(HAS_CBC)
    list(APPEND StrategySelection_parts 1)
endif()
if(HAS_HIGHS)
    list(APPEND StrategySelection_parts 2)
endif()
if(HAS_CPLEX)
    list(APPEND StrategySelection_parts 3)
endif()
if(HAS_GUROBI)
    list(APPEND StrategySelection_parts 4)
endif()
if(StrategySelection_parts)
    list(APPEND cpptests StrategySelection)
endif()

if(HAS_CONOPT)
    list(APPEND cpptests Conopt)
    set(Conopt_parts
        1
        2
        3
        4
        5
        6
        7
        8
        9
        10
        11
        12
        13
        14
        15
        16
    )
endif()

# Equality constraints and ranges in the original and the reformulated problem
set(EqualityConstraint_parts 1 2 3 4 5)

if(HAS_HIGHS)
    list(APPEND EqualityConstraint_parts 6)
endif()

if(HAS_CBC)
    list(APPEND EqualityConstraint_parts 7)
endif()

if(HAS_GUROBI)
    list(APPEND EqualityConstraint_parts 8)
endif()

if(HAS_CPLEX)
    list(APPEND EqualityConstraint_parts 9)
endif()

if(HAS_IPOPT)
    list(APPEND EqualityConstraint_parts 10)
endif()

if(HAS_UNO)
    list(APPEND EqualityConstraint_parts 11)
endif()

set(cpptests ${cpptests} EqualityConstraint)

# The exhaustive search in the fixed-integer primal strategy, which needs an NLP solver
if(HAS_HIGHS AND HAS_IPOPT)
    set(Enumeration_parts 1 2 3 4 5 7)

    # HiGHS has no single-tree strategy, which Gurobi and Cplex have
    if(HAS_GUROBI OR HAS_CPLEX)
        list(APPEND Enumeration_parts 6)
    endif()

    if(HAS_GUROBI)
        list(APPEND Enumeration_parts 8)
    endif()

    if(HAS_CPLEX)
        list(APPEND Enumeration_parts 9)
    endif()

    set(cpptests ${cpptests} Enumeration)
endif()

if(HAS_IPOPT)
    set(cpptests ${cpptests} Ipopt)
    set(Ipopt_parts 1 2 3 4 5)
endif()

if(HAS_UNO)
    set(cpptests ${cpptests} Uno)
    set(Uno_parts 1 2 3 4)
endif()

# Instance tests: one case per (MIP solver x NLP solver) combination
# Format support (.nl, .gms) is checked at runtime; guards here are MIP+NLP only
set(Instance_parts)
if(HAS_HIGHS AND HAS_CONOPT)
    list(APPEND Instance_parts 11)
endif()
if(HAS_HIGHS AND HAS_IPOPT)
    list(APPEND Instance_parts 1)
endif()
if(HAS_GUROBI AND HAS_IPOPT)
    list(APPEND Instance_parts 2)
endif()
if(HAS_CPLEX AND HAS_IPOPT)
    list(APPEND Instance_parts 3)
endif()
if(HAS_CBC AND HAS_IPOPT)
    list(APPEND Instance_parts 4)
endif()
if(HAS_HIGHS)
    list(APPEND Instance_parts 5)
endif()
if(HAS_GUROBI)
    list(APPEND Instance_parts 6)
endif()
if(HAS_CPLEX)
    list(APPEND Instance_parts 7)
endif()
if(HAS_CBC)
    list(APPEND Instance_parts 8)
endif()
if(HAS_SCIP AND HAS_IPOPT)
    list(APPEND Instance_parts 12)
endif()
if(HAS_SCIP)
    list(APPEND Instance_parts 13)
endif()
if(Instance_parts)
    set(cpptests ${cpptests} Instance)
endif()

# FullInstance tests: same (MIP solver x NLP solver) matrix as Instance, but scans the larger
# opt-in benchmark folders (MINLP-convex, MINLP-nonconvex, MIQCQP-convex) instead of the small
# "core" set (see test/InstanceTestCommon.h). Registered under the same guards as Instance, but
# each registered test is marked DISABLED unless ENABLE_FULL_INSTANCE_TESTS is ON, so a bare
# `ctest` run (as used in CI) never executes them. See docs/DebuggingSHOT.md.
option(
    ENABLE_FULL_INSTANCE_TESTS
    "Enable the FullInstance CTest group (large opt-in MINLP benchmark instance sets). When OFF \
(default), FullInstance_* tests are registered but DISABLED, so they are skipped by a plain 'ctest' \
run; reconfigure with this ON to run them via 'ctest -R FullInstance'."
    OFF
)

set(FullInstance_parts ${Instance_parts})
if(FullInstance_parts)
    set(cpptests ${cpptests} FullInstance)
endif()

# Adds a "1" to tests without parts
foreach(cpptest ${cpptests})
    if(NOT DEFINED "${cpptest}_parts")
        set(${cpptest}_parts "1")
    endif()
endforeach()

# Adds the source files for the tests
foreach(cpptest ${cpptests})
    set(cpptestsrc ${cpptestsrc} ${cpptest}Test.cpp)
endforeach()

set_property(GLOBAL PROPERTY FIND_LIBRARY_USE_LIB64_PATHS ON)
set(Boost_USE_STATIC_LIBS OFF)

# Creates the test executable
create_test_sourcelist(srclist test_runner.cpp ${cpptestsrc})
add_executable(${TEST_EXE_NAME} ${srclist})

if(MSVC AND HAS_GAMS)
    # Import the GAMS API function-pointer data from the solver DLL.
    file(READ "${GAMS_DIR}/apifiles/C/api/gmomcc.h" _gmo_import_header)
    string(
        REPLACE "extern NAME##_t NAME" "extern __declspec(dllimport) NAME##_t NAME" _gmo_import_header
                "${_gmo_import_header}"
    )
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/gmomcc-import.h" "${_gmo_import_header}")
    target_include_directories(${TEST_EXE_NAME} PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
endif()
target_link_libraries(${TEST_EXE_NAME} ${libs} SHOTBuildSettings)

target_include_directories(${TEST_EXE_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../ThirdParty)

target_link_libraries(${TEST_EXE_NAME} SHOTSolver)
if(WIN32)
    # Keep the runner beside the DLL, including after incremental DLL rebuilds.
    set_target_properties(${TEST_EXE_NAME} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
endif()
if(HAS_HIGHS)
    target_link_libraries(${TEST_EXE_NAME} highs::highs)
endif()
if(HAS_SCIP)
    target_link_libraries(${TEST_EXE_NAME} ${SCIP_LIBRARIES})
endif()
if(HAS_CBC)
    target_link_libraries(${TEST_EXE_NAME} CBC::CBC)
endif()
if(HAS_IPOPT)
    target_link_libraries(${TEST_EXE_NAME} IPOPT::IPOPT)
endif()

# Set rpath for finding dynamic libraries on macOS
if(APPLE)
    set(RPATH_DIRS "${CPPAD_LIB_DIR};${CONOPT_LIBRARY_DIR}")

    if(HAS_GUROBI AND GUROBI_FOUND)
        list(APPEND RPATH_DIRS "${GUROBI_LIB_DIR}")
    endif()

    set_target_properties(${TEST_EXE_NAME} PROPERTIES BUILD_RPATH "${RPATH_DIRS}" INSTALL_RPATH "${RPATH_DIRS}")
endif()

if(HAS_CPLEX)
    if(NOT (CPLEX_FOUND)
       OR NOT (CPLEX_CONCERT_FOUND)
       OR NOT (CPLEX_ILOCPLEX_FOUND)
    )
        message("-- CPLEX libraries could not be found!")
    else()

        message("-- CPLEX include files will be used from:")
        message("   ${CPLEX_INCLUDE_DIR}")
        message("   ${CPLEX_CONCERT_INCLUDE_DIR}")
        message("   ${CPLEX_ILOCPLEX_INCLUDE_DIR}")

        message("-- The following CPLEX libraries will be used:")
        if(CMAKE_BUILD_TYPE STREQUAL "Debug")
            message("   ${CPLEX_LIBRARY_DEBUG}")
            message("   ${CPLEX_ILOCPLEX_LIBRARY_DEBUG}")
            message("   ${CPLEX_CONCERT_LIBRARY_DEBUG}")

            target_link_libraries(${TEST_EXE_NAME} ${CPLEX_CONCERT_LIBRARY_DEBUG})
            target_link_libraries(${TEST_EXE_NAME} ${CPLEX_ILOCPLEX_LIBRARY_DEBUG})
            target_link_libraries(${TEST_EXE_NAME} ${CPLEX_LIBRARY_DEBUG})
        else()
            message("   ${CPLEX_LIBRARY}")
            message("   ${CPLEX_CONCERT_LIBRARY}")
            message("   ${CPLEX_ILOCPLEX_LIBRARY}")

            target_link_libraries(${TEST_EXE_NAME} ${CPLEX_CONCERT_LIBRARY})
            target_link_libraries(${TEST_EXE_NAME} ${CPLEX_ILOCPLEX_LIBRARY})
            target_link_libraries(${TEST_EXE_NAME} ${CPLEX_LIBRARY})
        endif()
    endif()
endif(HAS_CPLEX)

if(HAS_GUROBI)
    if(NOT (GUROBI_FOUND))
        message("-- Gurobi libraries could not be found!")
    else()
        message("-- Gurobi include files will be used from: ${GUROBI_INCLUDE_DIR}")

        message("-- The following Gurobi libraries will be used:")
        if(CMAKE_BUILD_TYPE STREQUAL "Debug")
            message("   ${GUROBI_LIBRARY_DEBUG}")
            message("   ${GUROBI_CPP_LIBRARY}")

            target_link_libraries(${TEST_EXE_NAME} ${GUROBI_CPP_LIBRARY})
            target_link_libraries(${TEST_EXE_NAME} ${GUROBI_LIBRARY_DEBUG})
        else()
            message("   ${GUROBI_LIBRARY}")
            message("   ${GUROBI_CPP_LIBRARY}")

            target_link_libraries(${TEST_EXE_NAME} ${GUROBI_CPP_LIBRARY})
            target_link_libraries(${TEST_EXE_NAME} ${GUROBI_LIBRARY})
        endif()
    endif()
endif(HAS_GUROBI)

if(NOT WIN32)
    target_link_libraries(${TEST_EXE_NAME} pthread m z lapack blas)
endif()

# Platform-specific libraries
if(UNIX AND NOT APPLE)
    target_link_libraries(${TEST_EXE_NAME} dl)
    target_link_libraries(${TEST_EXE_NAME} gomp)
endif()

if(HAS_GAMS)
    if(UNIX)
        if(APPLE)
            # Don't link libstdc++ on macOS - Clang uses libc++ and mixing them causes ABI issues
            # target_link_libraries(${TEST_EXE_NAME} ${GAMS_DIR}/libstdc++.6.dylib)
        else(APPLE)
            target_link_libraries(${TEST_EXE_NAME} ${GAMS_DIR}/libstdc++.so.6)
        endif(APPLE)
    endif(UNIX)
endif(HAS_GAMS)

target_link_libraries(${TEST_EXE_NAME} ${Boost_LIBRARIES})

# The tests that solve with the default MIP solver, which is the first one compiled in. Each is run once for every
# compiled MIP solver, as <test>_<solver> with the solver in SHOT_TEST_MIP_SOLVER (see test/TestSolverCommon.h), so
# that they do not only test the default one. Add a new test here when it does not select a MIP solver. Of the GAMS
# tests, only those that solve are here, since each start of GAMS takes about two seconds.
set(SHOT_TEST_MIP_SOLVER_TESTS
    MIPSolver_1
    MIPSolver_2
    MIPSolver_3
    MIPSolver_4
    MIPSolver_5
    MIPSolver_6
    MIPSolver_7
    MIPSolver_8
    MIPSolver_9
    MIPSolver_10
    MIPSolver_11
    MIPSolver_12
    MIPSolver_13
    MIPSolver_14
    MIPSolver_15
    DualBound_15
    GAMS_2
    GAMS_6
    GAMS_7
    GAMS_11
    GAMS_12
    GAMS_13
    GAMS_18
    Model_11
    Model_14
    Model_20
    Model_21
    Model_22
    Model_27
    Model_28
    Model_30
    Model_35
    Model_40
    Model_43
    Model_51
    Model_56
    Model_61
    Model_62
    Model_63
    Model_72
    Model_73
    Model_74
    Model_75
    Model_76
    Model_77
    Model_78
    Model_79
    Model_80
    Model_81
    Model_83
    Model_87
    Presolve_1
    Presolve_5
    Presolve_9
    Presolve_10
    Presolve_11
    Presolve_12
    Presolve_13
    Presolve_14
    Presolve_16
    Presolve_18
    Presolve_19
    Presolve_20
    Presolve_23
    PrimalNLP_1
    PrimalNLP_6
    PrimalNLP_7
    PrimalNLP_8
    PrimalNLP_10
    PrimalNLP_11
    PrimalNLP_12
    PrimalNLP_14
    PrimalNLP_15
    PrimalNLP_16
    PrimalNLP_17
    PrimalNLP_18
    PrimalNLP_19
    Settings_9
    Settings_12
    Solver_1
    Solver_2
    Solver_3
    Solver_4
    Solver_5
    Solver_6
    Solver_7
    Solver_8
    Solver_9
    Solver_10
    Solver_12
    Solver_13
    Solver_15
    Solver_16
    Solver_17
    Solver_18
    Solver_19
    Solver_20
    Solver_21
    Solver_22
    Solver_23
    Solver_24
    Solver_25
    Solver_27
    Solver_29
    Solver_30
    Solver_31
    Solver_32
    Solver_34
    Solver_35
    Solver_36
    Solver_37
    Solver_38
    Solver_39
    Solver_40
    Solver_41
    Solver_42
    Solver_43
    Solver_44
    Solver_45
    Solver_46
    Solver_50
    Solver_51
    Solver_53
    Solver_54
    Solver_55
    Solver_56
    Solver_59
    Solver_62
    Solver_63
    Solver_65
    Solver_66
    Solver_67
    Solver_69
    Solver_72
    Solver_74
    Solver_76
    Solver_77
    Solver_78
    Solver_79
    Solver_80
    Solver_81
    Solver_82
    Solver_83
    Solver_84
    Solver_85
    Solver_86
    Solver_88
    Solver_89
    Solver_90
    Solver_91
    Solver_92
    Solver_93
    Solver_97
    Solver_98
    Solver_99
    Solver_100
    Solver_94
)

# Combinations that are not run: integer cuts are added for the fixed-integer NLP problems of ex1252a that the NLP
# solver finds infeasible, which SHOT itself cannot do for these nonconvex NLP problems, and HiGHS does not find the
# infeasibility otherwise
set(SHOT_TEST_MIP_SOLVER_EXCLUDED)

if(NOT HAS_IPOPT)
    list(APPEND SHOT_TEST_MIP_SOLVER_EXCLUDED MIPSolver_11_Highs)
endif()

# These read AMPL .nl files and are not registered in a build without the AMPL interface
set(SHOT_TEST_AMPL_TESTS
    Cplex_24
    Cplex_25
    DualBound_16
    DualBound_17
    DualBound_19
    Gurobi_18
    Gurobi_19
    Gurobi_22
    MIPSolver_3
    MIPSolver_4
    MIPSolver_5
    MIPSolver_6
    Model_56
    Model_58
    Model_62
    Solver_2
    Solver_12
    Solver_13
    Solver_15
    Solver_17
)

set(SHOT_TEST_MIP_SOLVERS)

foreach(mip_solver Cbc Cplex Gurobi Highs SCIP)
    string(TOUPPER ${mip_solver} mip_solver_upper)

    if(HAS_${mip_solver_upper})
        list(APPEND SHOT_TEST_MIP_SOLVERS ${mip_solver})
    endif()
endforeach()

# The Ipopt package for Windows contains MKL, which SHOT cannot limit to one thread, since MKL is linked into the Ipopt
# DLL and not exported. With several threads, or on another processor, MKL rounds differently, so that Ipopt can follow
# another path on a badly scaled problem and a test passes only in some runs. One thread and the code path that every
# processor supports give the same results in each run.
set(SHOT_TEST_ENVIRONMENT)

if(WIN32 AND HAS_IPOPT)
    set(SHOT_TEST_ENVIRONMENT "MKL_CBWR=COMPATIBLE" "MKL_NUM_THREADS=1" "OMP_NUM_THREADS=1")
endif()

# Adds each test
foreach(cpptest ${cpptests})
    foreach(part ${${cpptest}_parts})
        if(NOT HAS_AMPL AND ${cpptest}_${part} IN_LIST SHOT_TEST_AMPL_TESTS)
            continue()
        endif()

        set(test_names ${cpptest}_${part})

        if(${cpptest}_${part} IN_LIST SHOT_TEST_MIP_SOLVER_TESTS AND SHOT_TEST_MIP_SOLVERS)
            set(test_names)

            foreach(mip_solver ${SHOT_TEST_MIP_SOLVERS})
                if(NOT ${cpptest}_${part}_${mip_solver} IN_LIST SHOT_TEST_MIP_SOLVER_EXCLUDED)
                    list(APPEND test_names ${cpptest}_${part}_${mip_solver})
                endif()
            endforeach()
        endif()

        foreach(test_name ${test_names})
            add_test(NAME ${test_name} COMMAND $<TARGET_FILE:${TEST_EXE_NAME}> ${cpptest}test ${part})
            set_tests_properties(${test_name} PROPERTIES FAIL_REGULAR_EXPRESSION "ERROR;FAIL;Test failed")
            set(test_environment ${SHOT_TEST_ENVIRONMENT})

            if(NOT test_name STREQUAL ${cpptest}_${part})
                string(REPLACE "${cpptest}_${part}_" "" mip_solver ${test_name})
                list(APPEND test_environment "SHOT_TEST_MIP_SOLVER=${mip_solver}")
                # The runs of a test with different MIP solvers write the same files, so they are not run in parallel
                set_tests_properties(${test_name} PROPERTIES RESOURCE_LOCK ${cpptest}_${part})
            endif()

            if(test_environment)
                set_tests_properties(${test_name} PROPERTIES ENVIRONMENT "${test_environment}")
            endif()

            if(cpptest STREQUAL "FullInstance" AND NOT ENABLE_FULL_INSTANCE_TESTS)
                set_tests_properties(${test_name} PROPERTIES DISABLED TRUE)
            endif()

            # HiGHS removes small coefficients of variables with large bounds, and then reports the problem as infeasible
            if(test_name STREQUAL "Highs_18")
                set_tests_properties(${test_name} PROPERTIES DISABLED TRUE)
            endif()
        endforeach()
    endforeach()
endforeach()

# The executable writes only its version with --version and -v
if(TARGET SHOT)
    add_test(NAME Executable_Version COMMAND $<TARGET_FILE:SHOT> --version)
    add_test(NAME Executable_VersionShort COMMAND $<TARGET_FILE:SHOT> -v)
    set_tests_properties(
        Executable_Version Executable_VersionShort PROPERTIES PASS_REGULAR_EXPRESSION
                                                              "^SHOT ${PROJECT_VERSION}${SHOT_VERSION_SUFFIX}\n$"
    )

    # A problem with a function that SHOT does not support is refused with the name of the function
    add_test(
        NAME Executable_UnsupportedFunction COMMAND $<TARGET_FILE:SHOT>
                                                    ${CMAKE_CURRENT_SOURCE_DIR}/data/unsupported_function.osil
    )
    set_tests_properties(
        Executable_UnsupportedFunction
        PROPERTIES PASS_REGULAR_EXPRESSION
                   "Error when parsing nonlinear expressions: unsupported OSiL function gammaFn"
    )

    add_test(
        NAME Executable_DebugOutput
        COMMAND
            ${CMAKE_COMMAND} -DSHOT_EXECUTABLE=$<TARGET_FILE:SHOT>
            -DSHOT_TEST_DIR=${CMAKE_CURRENT_BINARY_DIR}/debug-output -P
            ${CMAKE_CURRENT_SOURCE_DIR}/DebugOutputTest.cmake
    )

    # scripts/compare_runs.py finds no difference between two runs with the same settings, and the first one between
    # runs with different cut strategies
    find_package(Python3 COMPONENTS Interpreter)

    if(Python3_FOUND)
        add_test(
            NAME Executable_CompareRuns
            COMMAND
                ${CMAKE_COMMAND} -DSHOT_EXECUTABLE=$<TARGET_FILE:SHOT> -DPYTHON_EXECUTABLE=${Python3_EXECUTABLE}
                -DCOMPARE_RUNS=${PROJECT_SOURCE_DIR}/scripts/compare_runs.py
                -DSHOT_PROBLEM=${CMAKE_CURRENT_BINARY_DIR}/data/tls2.osil
                -DSHOT_TEST_DIR=${CMAKE_CURRENT_BINARY_DIR}/compare-runs -P
                ${CMAKE_CURRENT_SOURCE_DIR}/CompareRunsTest.cmake
        )
    endif()
endif()

# Copies the data files to the test directory
execute_process(
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/data ${CMAKE_CURRENT_BINARY_DIR}/data
)

# ===== Python API Tests =====
# Add Python tests if SHOTpy target exists (Python bindings are built)
if(TARGET SHOTpy)
    # Find Python interpreter
    find_package(Python3 COMPONENTS Interpreter)

    if(Python3_FOUND)
        # Check if pytest is available
        execute_process(
            COMMAND ${Python3_EXECUTABLE} -c "import pytest"
            RESULT_VARIABLE PYTEST_FOUND
            OUTPUT_QUIET ERROR_QUIET
        )

        if(PYTEST_FOUND EQUAL 0)
            message(STATUS "pytest found - Python API tests will be added")

            # Copy Python test files to build directory
            execute_process(
                COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/python
                        ${CMAKE_CURRENT_BINARY_DIR}/python
            )

            # One test per Python test file. The files are found rather than listed, so that a new file cannot be left out;
            # as the copy above, a new file is added when CMake configures again
            file(GLOB PYTHON_TEST_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/python/test_*.py)
            list(SORT PYTHON_TEST_PATHS)

            foreach(pytest_path ${PYTHON_TEST_PATHS})
                get_filename_component(pytest_file ${pytest_path} NAME_WE)
                set(pytest_selection)

                if(pytest_file STREQUAL "test_optimization_problems")
                    set(pytest_selection -k "not _gams")
                endif()

                add_test(
                    NAME Python_${pytest_file}
                    COMMAND ${Python3_EXECUTABLE} -m pytest ${CMAKE_CURRENT_BINARY_DIR}/python/${pytest_file}.py -v
                            --tb=short ${pytest_selection}
                    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                )
                # pytest returns 5 when no test was collected, e.g., when a file is skipped since it only applies to an
                # installed SHOTpy package
                set_tests_properties(
                    Python_${pytest_file}
                    PROPERTIES
                        ENVIRONMENT
                        "PYTHONPATH=${CMAKE_BINARY_DIR};SHOT_TUTORIAL_FOLDER=${PROJECT_SOURCE_DIR}/docs/tutorial"
                        FAIL_REGULAR_EXPRESSION
                        "FAILED;ERROR"
                        SKIP_RETURN_CODE
                        5
                        TIMEOUT
                        300
                )
            endforeach()

            # GAMS starts an external process for each NLP solve. Give each MIP backend its own CTest entry and timeout,
            # rather than making the entire backend matrix share one timeout.
            if(HAS_GAMS)
                foreach(mip_solver CBC CPLEX GUROBI HIGHS)
                    if(HAS_${mip_solver})
                        string(TOLOWER "${mip_solver}" mip_solver_name)
                        set(gams_test "Python_test_optimization_problems_GAMS_${mip_solver}")
                        add_test(
                            NAME ${gams_test}
                            COMMAND
                                ${Python3_EXECUTABLE} -m pytest
                                ${CMAKE_CURRENT_BINARY_DIR}/python/test_optimization_problems.py -v --tb=short -k
                                "_${mip_solver_name}_gams"
                            WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                        )
                        set_tests_properties(
                            ${gams_test}
                            PROPERTIES
                                ENVIRONMENT
                                "PYTHONPATH=${CMAKE_BINARY_DIR};SHOT_TUTORIAL_FOLDER=${PROJECT_SOURCE_DIR}/docs/tutorial"
                                FAIL_REGULAR_EXPRESSION
                                "FAILED;ERROR"
                                SKIP_RETURN_CODE
                                5
                                TIMEOUT
                                900
                        )
                    endif()
                endforeach()
            endif()

            set_tests_properties(Python_test_optimization_problems PROPERTIES TIMEOUT 900)

        else()
            message(STATUS "pytest not found - Python API tests will be skipped")
            message(STATUS "Install pytest with: pip install pytest")
        endif()
    else()
        message(STATUS "Python3 not found - Python API tests will be skipped")
    endif()
endif()
