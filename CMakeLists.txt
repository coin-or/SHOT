cmake_minimum_required(VERSION 3.20)
include(ExternalProject)

# Use ccache when it is installed and no other compiler launcher is given. The
# sloppiness lets ccache cache files compiled with a precompiled header.
find_program(CCACHE_PROGRAM ccache)
if(CCACHE_PROGRAM)
    foreach(_lang C CXX)
        if(NOT DEFINED CMAKE_${_lang}_COMPILER_LAUNCHER)
            set(CMAKE_${_lang}_COMPILER_LAUNCHER
                "${CMAKE_COMMAND}" -E env
                "CCACHE_SLOPPINESS=pch_defines,time_macros,include_file_mtime,include_file_ctime" "${CCACHE_PROGRAM}"
            )
        endif()
    endforeach()
endif()

# Keep the project/version prefix on one line for the package version readers.
# cmake-format: off
project(SHOT VERSION 2.0.0
                  DESCRIPTION "The Supporting Hyperplane Optimization Toolkit (SHOT) for Mixed-Integer Nonlinear Optimization"
                  LANGUAGES CXX C)
# cmake-format: on

# Pre-release suffix of the version (a<n>, b<n> or rc<n>), empty for a final release.
# A release tag v<version>[-<suffix>] must match the version and suffix here.
set(SHOT_VERSION_SUFFIX "")

include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Location of extra CMake scripts
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${PROJECT_SOURCE_DIR}/cmake")

# Find std::filesystem or std::experimental::filesystem
find_package(Filesystem REQUIRED)

if(NOT HAVE_STD_FILESYSTEM AND NOT HAVE_STD_EXPERIMENTAL_FILESYSTEM)
    message(SEND_ERROR "SHOT needs support for C++17 filesystem.")
endif()

# CMake's configuration-specific compiler flags define NDEBUG for optimized
# configurations. Do not set it directory-wide: multi-config generators also
# build Debug targets from this directory.

option(SHOT_WARNINGS_AS_ERRORS "Treat warnings in SHOT C++ code as errors" OFF)
option(SHOT_EXTRA_WARNINGS "Enable additional, potentially noisy conversion and shadowing diagnostics" OFF)
option(COMPILE_TESTS "Should the automated tests be compiled" OFF)
option(SIMPLE_OUTPUT_CHARS "Whether to avoid using special characters in the console output (for example on MinGW)" OFF)

# Activates extra functionality, note that corresponding libraries may be needed

# AMPL
option(HAS_AMPL "Should the AMPL .nl interface be build" ON)

# GAMS
option(HAS_GAMS "Is GAMS available" ON)
set(GAMS_DIR
    "/opt/gams"
    CACHE STRING "The base directory where GAMS is located (if available)"
)

# CPLEX
option(HAS_CPLEX "Is Cplex available" ON)
set(CPLEX_DIR
    "/opt/cplex"
    CACHE STRING "The base directory where CPLEX is located (if available)"
)

# Gurobi
option(HAS_GUROBI "Is Gurobi available" ON)
set(GUROBI_DIR
    "/opt/gurobi"
    CACHE STRING "The base directory where Gurobi is located (if available)"
)

# Cbc
option(HAS_CBC "Is Cbc available" ON)
if(DEFINED ENV{CBC_DIR} AND NOT "$ENV{CBC_DIR}" STREQUAL "")
    set(CBC_DEFAULT_DIR "$ENV{CBC_DIR}")
else()
    set(CBC_DEFAULT_DIR "/opt/cbc")
endif()
set(CBC_DIR
    "${CBC_DEFAULT_DIR}"
    CACHE STRING "The base directory where Cbc is located (if available)."
)

# Ipopt
option(HAS_IPOPT "Is Ipopt available" ON)
if(DEFINED ENV{IPOPT_DIR} AND NOT "$ENV{IPOPT_DIR}" STREQUAL "")
    set(IPOPT_DEFAULT_DIR "$ENV{IPOPT_DIR}")
else()
    set(IPOPT_DEFAULT_DIR "/opt/ipopt")
endif()
set(IPOPT_DIR
    "${IPOPT_DEFAULT_DIR}"
    CACHE STRING "The base directory where Ipopt is located (if available)."
)

option(HAS_UNO "Is Uno available" OFF)
set(UNO_DIR
    "/opt/uno"
    CACHE STRING "The base directory where Uno is located (if available)."
)

option(HAS_CONOPT "Enable the CONOPT primal NLP solver" OFF)
set(CONOPT_DIR
    "/opt/conopt"
    CACHE PATH "CONOPT SDK directory"
)

# Python
option(HAS_PYTHON "Is Python available" OFF)

# HiGHS
option(HAS_HIGHS "Is HiGHS available" ON)
option(USE_EXTERNAL_HIGHS "Use precompiled, external HiGHS libraries" OFF)

# CppAD
option(USE_EXTERNAL_CPPAD "Use a precompiled, external CppAD library instead of building the bundled submodule" OFF)

# SCIP
option(HAS_SCIP "Is SCIP available" OFF)
set(SCIP_DIR
    "/opt/scip"
    CACHE STRING "The base directory where SCIP is located (if available), or the directory of its scip-config.cmake"
)

# Precompile the third-party and standard headers that most SHOT files include
option(
    SHOT_PRECOMPILE_HEADERS "Precompile the third-party and standard headers to speed up compilation (not with MSVC)"
    ON
)

# Create also the executable
option(
    GENERATE_EXE "Should the SHOT executable be generated (requires at least that either OS or GAMS is available)" ON
)

# On Windows, copy the DLLs of Cbc, Ipopt and Uno beside SHOT and install them. Turn this off when the dependencies come
# from a shared prefix, e.g., MSYS2 or a package manager, since all the DLLs in its bin directory would be copied.
option(SHOT_INSTALL_RUNTIME_DLLS "Copy and install the DLLs of the external solvers beside SHOT on Windows" ON)

# External libraries; these are included in SHOT's source tree, and should not need to be modified
set(AMPL_DIR "ThirdParty/ampl")
set(ARGH_DIR "ThirdParty/argh")
set(BOOST_DIR "ThirdParty/boost")
set(CPPAD_SOURCE_SUBDIR "ThirdParty/CppAD")
set(EIGEN_DIR "ThirdParty/eigen")
set(HIGHS_DIR "ThirdParty/HiGHS")
set(MCPP_DIR "ThirdParty/mc++")
set(PYBIND11_DIR "ThirdParty/pybind11")
set(SPDLOG_DIR "ThirdParty/spdlog")
set(TINYXML2_DIR "ThirdParty/tinyxml2")

# Makes sure the provided directories are in CMake format
foreach(
    _directory
    AMPL_DIR
    BOOST_DIR
    CBC_DIR
    CPLEX_DIR
    GAMS_DIR
    GUROBI_DIR
    IPOPT_DIR
    UNO_DIR
)
    file(TO_CMAKE_PATH "${${_directory}}" ${_directory})
endforeach()

# Try to find Git (used to get the hash shown by the console program)
find_program(GIT git)

if((GIT) AND (EXISTS ${CMAKE_CURRENT_LIST_DIR}/.git))
    execute_process(
        COMMAND ${GIT} describe --always --dirty
        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
        OUTPUT_VARIABLE GITHASH
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE GIT_DESCRIBE_RESULT
        ERROR_QUIET
    )
    if(GIT_DESCRIBE_RESULT EQUAL 0 AND NOT GITHASH STREQUAL "")
        string(REGEX REPLACE "^.*-g" "" GITHASH "${GITHASH}")
    else()
        set(GITHASH "n/a")
    endif()
else()
    set(GITHASH "n/a")
endif()
message(STATUS "Git hash: " ${GITHASH})

mark_as_advanced(GITHASH)

configure_file("${PROJECT_SOURCE_DIR}/src/SHOTConfig.h.in" "${PROJECT_BINARY_DIR}/SHOTConfig.h")

# GITHASH above is set when CMake configures, so it is older after later commits without a new configure. The console
# header and the run record also write the hash at build time, which this target updates at every build
add_custom_target(
    SHOTGitHash
    COMMAND ${CMAKE_COMMAND} -DGIT=${GIT} -DSOURCE_DIR=${CMAKE_CURRENT_LIST_DIR}
            -DOUTPUT=${PROJECT_BINARY_DIR}/SHOTGitHash.h -P ${PROJECT_SOURCE_DIR}/cmake/SHOTGitHash.cmake
    BYPRODUCTS "${PROJECT_BINARY_DIR}/SHOTGitHash.h"
    COMMENT "Updating the git hash"
    VERBATIM
)

# Windows DLL clients must share SHOT's CppAD tape registry. Generate this
# public wrapper rather than keeping it in the source tree.
file(
    CONFIGURE
    OUTPUT
    "${PROJECT_BINARY_DIR}/CppAD.h"
    CONTENT
    [[
#pragma once

#include "cppad/cppad.hpp"

// Use the DLL's AD instantiations so client-created expressions are recorded
// on the same tape as expressions created inside SHOT.
#if defined(_MSC_VER) && !defined(SHOT_BUILDING_LIBRARY)
extern template class __declspec(dllimport) CppAD::AD<double>;
extern template class __declspec(dllimport) CppAD::ADFun<double>;
#endif
]]
    @ONLY
)

set_property(GLOBAL PROPERTY FIND_LIBRARY_USE_LIB64_PATHS ON)

# Adding header files
file(
    GLOB_RECURSE
    HEADERS
    "${PROJECT_SOURCE_DIR}/src/Enums.h"
    "${PROJECT_SOURCE_DIR}/src/Structs.h"
    "${PROJECT_SOURCE_DIR}/src/Environment.h"
    "${PROJECT_SOURCE_DIR}/src/Callback.h"
    "${PROJECT_SOURCE_DIR}/src/Model/Interval.h"
    "${PROJECT_SOURCE_DIR}/src/Model/IntervalDerivatives.h"
    "${PROJECT_SOURCE_DIR}/src/Model/Variables.h"
    "${PROJECT_SOURCE_DIR}/src/Model/Terms.h"
    "${PROJECT_SOURCE_DIR}/src/Model/AuxiliaryVariables.h"
    "${PROJECT_SOURCE_DIR}/src/Model/OptimalityBasedBoundTighteningRelaxation.h"
    "${PROJECT_SOURCE_DIR}/src/Model/ObjectiveFunction.h"
    "${PROJECT_SOURCE_DIR}/src/Model/NonlinearExpressions.h"
    "${PROJECT_SOURCE_DIR}/src/Model/Constraints.h"
    "${PROJECT_SOURCE_DIR}/src/Model/Problem.h"
    "${PROJECT_SOURCE_DIR}/src/Model/ScopedArtificialBoundRelaxation.h"
    "${PROJECT_SOURCE_DIR}/src/Model/PresolveEdit.h"
    "${PROJECT_SOURCE_DIR}/src/Report.h"
    "${PROJECT_SOURCE_DIR}/src/Iteration.h"
    "${PROJECT_SOURCE_DIR}/src/Timing.h"
    "${PROJECT_SOURCE_DIR}/src/Timer.h"
    "${PROJECT_SOURCE_DIR}/src/Output.h"
    "${PROJECT_SOURCE_DIR}/src/DualSolver.h"
    "${PROJECT_SOURCE_DIR}/src/PrimalSolver.h"
    "${PROJECT_SOURCE_DIR}/src/BoundHistory.h"
    "${PROJECT_SOURCE_DIR}/src/Results.h"
    "${PROJECT_SOURCE_DIR}/src/Solver.h"
    "${PROJECT_SOURCE_DIR}/src/TaskHandler.h"
    "${PROJECT_SOURCE_DIR}/src/Utilities.h"
    "${PROJECT_SOURCE_DIR}/src/ModelingSystem/IModelingSystem.h"
    "${PROJECT_SOURCE_DIR}/src/ModelingSystem/ModelingSystemOSiL.h"
    "${PROJECT_SOURCE_DIR}/src/RootsearchMethod/IRootsearchMethod.h"
    "${PROJECT_SOURCE_DIR}/src/RootsearchMethod/RootsearchMethodBoost.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/IMIPSolutionLimitStrategy.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/IMIPSolver.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/IRelaxationStrategy.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolutionLimitStrategyIncrease.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverBase.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCapabilities.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverFactory.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/RelaxationStrategyBase.h"
    "${PROJECT_SOURCE_DIR}/src/MIPSolver/RelaxationStrategyStandard.h"
    "${PROJECT_SOURCE_DIR}/src/NLPSolver/INLPSolver.h"
    "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverBase.h"
    "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverCuttingPlaneMinimax.h"
    "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverSHOT.h"
    "${PROJECT_SOURCE_DIR}/src/Primal/FeasibilityRestarts.h"
    "${PROJECT_SOURCE_DIR}/src/Primal/FeasibilitySubproblem.h"
    "${PROJECT_SOURCE_DIR}/src/SolutionStrategy/*.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskExecuteRelaxationStrategy.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskTerminate.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskReformulateProblem.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeIteration.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckAbsoluteGap.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckDualStagnation.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeRootsearch.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesObjectiveFunction.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskFindInteriorPoint.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalFixedNLPPointsFromSolutionPool.h"
    "${PROJECT_SOURCE_DIR}/src/Presolve/FeasibilityBasedBoundTightening.h"
    "${PROJECT_SOURCE_DIR}/src/Presolve/PresolveEditBuffer.h"
    "${PROJECT_SOURCE_DIR}/src/Presolve/PresolveRecord.h"
    "${PROJECT_SOURCE_DIR}/src/Presolve/PresolveStrategy.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskBoundTighteningCallback.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformFeasibilityBasedBoundTightening.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveFinalize.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveInitialPOA.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveApplyEdits.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveInitialize.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveFoldFixedVariables.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveRedundantConstraints.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveBigM.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveProbing.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveProportionalVariables.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveMonotonicity.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveSubstitution.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveDefinedExpressions.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveCallback.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveStartRound.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveOptimalityBasedBoundTighteningRound.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPushBoundsToDualProblem.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformOptimalityBasedBoundTightening.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddPrimalReductionCut.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrintIterationReport.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSolveIteration.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskBase.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckIterationLimit.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromSolutionPool.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddIntegerCuts.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskGoto.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCreateDualProblem.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskConditional.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskException.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddHyperplanes.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckMaxNumberOfPrimalReductionCuts.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesECP.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskUpdateInteriorPoint.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskExecuteSolutionLimitStrategy.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeDualSolver.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCalculateSolutionChangeNorm.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromNLP.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckTimeLimit.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskClearFixedPrimalCandidates.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskEnumerateFixedIntegerCombinations.h"
    "${PROJECT_SOURCE_DIR}/src/Primal/CenterCutMIP.h"
    "${PROJECT_SOURCE_DIR}/src/Primal/IntegerAssignmentSolver.h"
    "${PROJECT_SOURCE_DIR}/src/Primal/RINSNeighborhood.h"
    "${PROJECT_SOURCE_DIR}/src/Primal/RINSSubMIP.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskFeasibilityPump.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskNLPDiving.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrimalSearchCenterCut.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrimalSearchRINS.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesESH.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckUserTermination.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckPrimalStagnation.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromRootsearch.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckConstraintTolerance.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckRelativeGap.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSequential.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckIterationError.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskRepairInfeasibleDualProblem.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesExternal.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromExternalSource.h"
    "${PROJECT_SOURCE_DIR}/src/Tasks/TaskUpdateExternalDualBound.h"
    "${PROJECT_SOURCE_DIR}/src/Settings.h"
    "${TINYXML2_DIR}/tinyxml2.h"
)

# Cbc

if(HAS_CBC)
    find_package(CBC)

    if(NOT CBC_FOUND)
        message(WARNING "Cbc not found, setting HAS_CBC to OFF")
        set(HAS_CBC OFF)
    endif()

    if(CBC_FOUND)
        set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCbc.cpp")
        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCbc.h")
        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCallbackBase.h")
    endif(CBC_FOUND)
endif(HAS_CBC)

# Cplex

if(HAS_CPLEX)
    find_package(CPLEX)

    if(NOT CPLEX_FOUND)
        message(WARNING "CPLEX not found, setting HAS_CPLEX to OFF")
        set(HAS_CPLEX OFF)
    endif()

    if(CPLEX_FOUND)
        set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCplex.cpp")

        set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCplexSingleTree.cpp")
        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCplexSingleTree.h")

        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCallbackBase.h")
        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCplex.h")
    endif(CPLEX_FOUND)
endif(HAS_CPLEX)

# Gurobi

if(HAS_GUROBI)
    find_package(GUROBI 10.0)

    if(NOT GUROBI_FOUND)
        message(WARNING "Gurobi not found, setting HAS_GUROBI to OFF")
        set(HAS_GUROBI OFF)
    endif()

    if(GUROBI_FOUND)
        set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverGurobi.cpp")
        set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverGurobiSingleTree.cpp")
        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCallbackBase.h")
        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverGurobi.h")
        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverGurobiSingleTree.h")
    endif(GUROBI_FOUND)
endif(HAS_GUROBI)

# HiGHS

# Case 1: Use the HiGHS submodule
if(HAS_HIGHS AND NOT USE_EXTERNAL_HIGHS)
    if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${HIGHS_DIR}/CMakeLists.txt")
        message(
            FATAL_ERROR
                "HiGHS submodule not found in ${HIGHS_DIR}. "
                "Run 'git submodule update --init --recursive' to fetch it, "
                "or configure with -DUSE_EXTERNAL_HIGHS=on to use a precompiled HiGHS instead."
        )
    endif()

    set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverHighs.cpp")
    set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverHighs.h")

    add_subdirectory(${HIGHS_DIR})

    # Disable HiGHS assertions even in debug builds, since some of its internal consistency checks abort on badly
    # scaled problems that release builds get through
    target_compile_definitions(highs PRIVATE NDEBUG)
    # Keep third-party header diagnostics out of SHOT's warning policy (also on CMake 3.20).
    set_property(
        TARGET highs
        APPEND
        PROPERTY INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "$<TARGET_PROPERTY:highs,INTERFACE_INCLUDE_DIRECTORIES>"
    )
endif()

# Case 2: Use external HiGHS
if(HAS_HIGHS AND USE_EXTERNAL_HIGHS)
    find_package(Threads REQUIRED)
    find_package(highs)

    if(NOT highs_FOUND)
        message(WARNING "External HiGHS not found, setting HAS_HIGHS to OFF")
        set(HAS_HIGHS OFF)
    endif()

    if(highs_FOUND)
        set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverHighs.cpp")
        set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverHighs.h")
    endif()
endif()

# SCIP, found in SCIP_DIR by the CMake package configuration it installs, or by its header and library, and otherwise
# in the default locations
if(HAS_SCIP)
    set(_scip_root "${SCIP_DIR}")

    if(EXISTS "${_scip_root}")
        find_package(
            SCIP
            CONFIG
            QUIET
            PATHS
            "${_scip_root}"
            "${_scip_root}/lib/cmake/scip"
            NO_DEFAULT_PATH
        )

        # SCIP's package configuration also requires GMP and MPFR with their headers, which SHOT does not use and the
        # Windows packages of SCIP do not include
        if(NOT SCIP_FOUND)
            find_path(
                SCIP_HEADER_DIR scip/scip.h
                PATHS "${_scip_root}/include"
                NO_DEFAULT_PATH
            )
            find_library(
                SCIP_LIBRARY
                NAMES scip libscip
                PATHS "${_scip_root}/lib"
                NO_DEFAULT_PATH
            )

            if(SCIP_HEADER_DIR AND SCIP_LIBRARY)
                file(
                    STRINGS "${SCIP_HEADER_DIR}/scip/config.h" _scip_version_lines
                    REGEX "#define SCIP_VERSION_(MAJOR|MINOR|PATCH) "
                )
                string(
                    REGEX REPLACE ".*MAJOR ([0-9]+).*MINOR ([0-9]+).*PATCH ([0-9]+).*" "\\1.\\2.\\3" SCIP_VERSION
                                  "${_scip_version_lines}"
                )
                set(SCIP_INCLUDE_DIRS "${SCIP_HEADER_DIR}")
                set(SCIP_LIBRARIES "${SCIP_LIBRARY}")
                set(SCIP_FOUND TRUE)

                # A failed search for the package configuration replaces SCIP_DIR, which is kept for the next run
                set(SCIP_DIR
                    "${_scip_root}"
                    CACHE
                        STRING
                        "The base directory where SCIP is located (if available), or the directory of its scip-config.cmake"
                        FORCE
                )
            endif()
        endif()
    endif()

    if(NOT SCIP_FOUND)
        find_package(SCIP CONFIG QUIET)
    endif()

    if(SCIP_FOUND AND SCIP_VERSION VERSION_LESS 10)
        message(WARNING "SCIP ${SCIP_VERSION} found, but SHOT requires SCIP 10 or newer, setting HAS_SCIP to OFF.")
        set(HAS_SCIP OFF)
    elseif(NOT SCIP_FOUND)
        message(WARNING "SCIP not found, setting HAS_SCIP to OFF. Set SCIP_DIR to its installation directory.")
        set(HAS_SCIP OFF)
    endif()
endif()

if(HAS_SCIP)
    set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverSCIP.cpp")
    set(DUAL_SOURCES ${DUAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/MIPSolver/SCIPLPSolver.cpp")
    set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverSCIP.h")
    set(DUAL_HEADERS ${DUAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/MIPSolver/SCIPLPSolver.h")
endif()

# Check the backends that were actually found, after optional solvers may
# have been disabled by their discovery steps.
if(NOT
   (HAS_CPLEX
    OR HAS_GUROBI
    OR HAS_CBC
    OR HAS_HIGHS
    OR HAS_SCIP)
)
    message(FATAL_ERROR "No MIP solver available. Enable HiGHS or install Cbc, CPLEX, Gurobi, or SCIP.")
endif()

# Ipopt

if(HAS_IPOPT)
    find_package(IPOPT REQUIRED)

    set(PRIMAL_SOURCES "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverIpoptBase.cpp")
    set(PRIMAL_SOURCES ${PRIMAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverIpoptRelaxed.cpp")
    set(PRIMAL_HEADERS "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverIpoptBase.h")
    set(PRIMAL_HEADERS ${PRIMAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverIpoptRelaxed.h")
endif(HAS_IPOPT)

if(HAS_CONOPT)
    find_package(CONOPT QUIET)
    if(CONOPT_FOUND)
        list(APPEND PRIMAL_SOURCES "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverConopt.cpp")
        list(APPEND PRIMAL_HEADERS "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverConopt.h")
        get_filename_component(CONOPT_LIBRARY_DIR "${CONOPT_CPP_LIBRARY}" DIRECTORY)
        list(APPEND CMAKE_BUILD_RPATH "${CONOPT_LIBRARY_DIR}")
        list(APPEND CMAKE_INSTALL_RPATH "${CONOPT_LIBRARY_DIR}")
    else()
        message(WARNING "CONOPT C++ SDK not found; disabling HAS_CONOPT")
        set(HAS_CONOPT OFF)
    endif()
endif()

if(HAS_UNO)
    find_package(Uno)

    if(NOT UNO_FOUND)
        message(WARNING "Uno not found, setting HAS_UNO to OFF")
        set(HAS_UNO OFF)
    endif()

    if(UNO_FOUND)
        set(PRIMAL_SOURCES ${PRIMAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverUno.cpp")
        set(PRIMAL_HEADERS ${PRIMAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverUno.h")
    endif()
endif(HAS_UNO)

# AMPL interface

if(HAS_AMPL)
    list(APPEND MODELING_SOURCES "${PROJECT_SOURCE_DIR}/src/ModelingSystem/ModelingSystemAMPL.cpp")
    if(MSVC)
        # The templates of the AMPL .nl reader contain unreachable code (C4702), which MSVC reports where they are
        # instantiated, also when the header is included as a system header
        set_source_files_properties(
            "${PROJECT_SOURCE_DIR}/src/ModelingSystem/ModelingSystemAMPL.cpp" PROPERTIES COMPILE_OPTIONS "/wd4702"
        )
    elseif(MINGW)
        # Without the POSIX locales, which MinGW-w64 lacks, the AMPL .nl reader parses numbers with strtod in the
        # current locale, which SHOT does not change. It says so with a #warning, which GCC reports in system headers.
        set_source_files_properties(
            "${PROJECT_SOURCE_DIR}/src/ModelingSystem/ModelingSystemAMPL.cpp" PROPERTIES COMPILE_OPTIONS "-Wno-cpp"
        )
    endif()
    set(AMPL_SOURCES
        "${AMPL_DIR}/src/expr-info.cc"
        "${AMPL_DIR}/src/format.cc"
        "${AMPL_DIR}/src/expr.cc"
        "${AMPL_DIR}/src/nl-reader.cc"
        "${AMPL_DIR}/src/posix.cc"
        "${AMPL_DIR}/src/problem.cc"
        "${AMPL_DIR}/src/os.cc"
        "${AMPL_DIR}/src/sol.cc"
    )
    set(MODELING_HEADERS "${PROJECT_SOURCE_DIR}/src/ModelingSystem/ModelingSystemAMPL.h" "${AMPL_DIR}/include/mp/*.h")
endif(HAS_AMPL)

# GAMS interface

if(HAS_GAMS)
    set(PRIMAL_SOURCES ${PRIMAL_SOURCES} "${GAMS_DIR}/apifiles/C/api/gmomcc.c")
    set(PRIMAL_SOURCES ${PRIMAL_SOURCES} "${GAMS_DIR}/apifiles/C/api/gevmcc.c")
    set(PRIMAL_SOURCES ${PRIMAL_SOURCES} "${GAMS_DIR}/apifiles/C/api/palmcc.c")

    if(EXISTS ${GAMS_DIR}/apifiles/C/api/gcmt.c)
        set(PRIMAL_SOURCES ${PRIMAL_SOURCES} "${GAMS_DIR}/apifiles/C/api/gcmt.c")
        set(PRIMAL_HEADERS ${PRIMAL_HEADERS} "${GAMS_DIR}/apifiles/C/api/gcmt.h")
    endif()

    set(MODELING_SOURCES ${MODELING_SOURCES} "${PROJECT_SOURCE_DIR}/src/ModelingSystem/ModelingSystemGAMS.cpp")
    set(MODELING_SOURCES ${MODELING_SOURCES} "${PROJECT_SOURCE_DIR}/src/ModelingSystem/EntryPointsGAMS.cpp")
    set(PRIMAL_SOURCES ${PRIMAL_SOURCES} "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverGAMS.cpp")
    set(MODELING_HEADERS ${MODELING_HEADERS} "${PROJECT_SOURCE_DIR}/src/ModelingSystem/ModelingSystemGAMS.h")
    set(PRIMAL_HEADERS ${PRIMAL_HEADERS} "${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverGAMS.h")
    set(MODELING_HEADERS ${MODELING_HEADERS} "${PROJECT_SOURCE_DIR}/src/GAMS/GamsNLinstr.h")

endif(HAS_GAMS)

# Finding out link directories from header files

set(INCLUDE_DIRS "")
foreach(_headerFile ${HEADERS})
    get_filename_component(_dir ${_headerFile} PATH)
    file(TO_CMAKE_PATH "${_dir}" _dir)
    list(APPEND INCLUDE_DIRS ${_dir})
endforeach()

foreach(_headerFile ${DUAL_HEADERS})
    get_filename_component(_dir ${_headerFile} PATH)
    file(TO_CMAKE_PATH "${_dir}" _dir)
    list(APPEND INCLUDE_DIRS ${_dir})
endforeach()

foreach(_headerFile ${PRIMAL_HEADERS})
    get_filename_component(_dir ${_headerFile} PATH)
    file(TO_CMAKE_PATH "${_dir}" _dir)
    list(APPEND INCLUDE_DIRS ${_dir})
endforeach()

foreach(_headerFile ${MODELING_HEADERS})
    get_filename_component(_dir ${_headerFile} PATH)
    file(TO_CMAKE_PATH "${_dir}" _dir)
    list(APPEND INCLUDE_DIRS ${_dir})
endforeach()

list(REMOVE_DUPLICATES INCLUDE_DIRS)
# Shared usage requirements for SHOT-owned targets, including tests.
add_library(SHOTBuildSettings INTERFACE)
# Apply diagnostics to all SHOT targets, not bundled dependencies or consumers.
if(MSVC)
    target_compile_options(
        SHOTBuildSettings INTERFACE "$<$<COMPILE_LANGUAGE:CXX>:/W4;/permissive-;/Zc:__cplusplus;/utf-8>"
    )
    # The classes of SHOTSolver.dll have standard library members and bases (C4251,
    # C4275), so its users need the same compiler and runtime, as for every C++ DLL.
    # The NLP solvers inherit solveProblem() through virtual inheritance on purpose
    # (C4250), and CppAD declares a member of ADFun that it does not define (C4661).
    target_compile_options(SHOTBuildSettings INTERFACE "$<$<COMPILE_LANGUAGE:CXX>:/wd4251;/wd4275;/wd4250;/wd4661>")
    if(SHOT_WARNINGS_AS_ERRORS)
        target_compile_options(SHOTBuildSettings INTERFACE "$<$<COMPILE_LANGUAGE:CXX>:/WX>")
    endif()
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    if(SHOT_EXTRA_WARNINGS)
        target_compile_options(
            SHOTBuildSettings
            INTERFACE
                "$<$<COMPILE_LANGUAGE:CXX>:-Wconversion;-Wsign-conversion;-Wshadow;-Wnon-virtual-dtor;-Woverloaded-virtual>"
        )
    endif()
    target_compile_options(
        SHOTBuildSettings
        INTERFACE
            "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic;-pedantic-errors;-Wformat=2;-Wimplicit-fallthrough>"
    )
    if(SHOT_WARNINGS_AS_ERRORS)
        target_compile_options(SHOTBuildSettings INTERFACE "$<$<COMPILE_LANGUAGE:CXX>:-Werror>")
    endif()
endif()

target_include_directories(SHOTBuildSettings INTERFACE "${PROJECT_BINARY_DIR}" ${INCLUDE_DIRS})
target_include_directories(
    SHOTBuildSettings SYSTEM
    INTERFACE
        "${AMPL_DIR}/include"
        "${ARGH_DIR}"
        "${BOOST_DIR}"
        "${EIGEN_DIR}"
        "${MCPP_DIR}/include"
        "${PYBIND11_DIR}/include"
        "${SPDLOG_DIR}/include"
)

# Adding CppAD, either from the bundled submodule built as an external
# project, or from a precompiled, external installation. An external
# installation provides matching headers and library by construction, like
# the bundled build does; do not mix headers and library from different ones.
if(USE_EXTERNAL_CPPAD)
    # The version of the bundled submodule, the only one that SHOT is tested with
    find_package(CPPAD 20260000 REQUIRED)
    message(STATUS "Using external CppAD ${CPPAD_VERSION} from ${CPPAD_LIBRARY}")
    target_include_directories(SHOTBuildSettings SYSTEM INTERFACE ${CPPAD_INCLUDE_DIRS})

    # The directory of cppad_lib is added to the runtime search paths, like the one of the bundled build, unless the
    # dynamic linker searches it anyway
    set(CPPAD_LIB_DIR "${CPPAD_LIBRARY_DIRS}")
    if(CPPAD_LIB_DIR IN_LIST CMAKE_PLATFORM_IMPLICIT_LINK_DIRECTORIES)
        set(CPPAD_LIB_DIR "")
    endif()

    # The installation prefix, in which the installed CMake package configuration of SHOT searches CppAD first
    get_filename_component(SHOT_CPPAD_ROOT "${CPPAD_INCLUDE_DIR}" DIRECTORY)
else()
    if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${CPPAD_SOURCE_SUBDIR}/CMakeLists.txt")
        message(
            FATAL_ERROR
                "CppAD submodule not found in ${CPPAD_SOURCE_SUBDIR}. "
                "Run 'git submodule update --init --recursive' to fetch it, "
                "or configure with -DUSE_EXTERNAL_CPPAD=on to use a precompiled, external CppAD instead."
        )
    endif()
    target_include_directories(
        SHOTBuildSettings SYSTEM
        INTERFACE
            # Consume headers installed by the same ExternalProject as cppad_lib.
            # configure.hpp must match that library's build configuration.
            "${PROJECT_BINARY_DIR}/CppAD/include"
    )
endif()

foreach(
    _backend
    CBC
    CPLEX
    GUROBI
    HIGHS
    SCIP
    IPOPT
    UNO
    CONOPT
    AMPL
    GAMS
)
    if(HAS_${_backend})
        target_compile_definitions(SHOTBuildSettings INTERFACE HAS_${_backend})
    endif()
endforeach()
if(HAVE_STD_FILESYSTEM)
    target_compile_definitions(SHOTBuildSettings INTERFACE HAS_STD_FILESYSTEM)
else()
    target_compile_definitions(SHOTBuildSettings INTERFACE HAS_STD_EXPERIMENTAL_FILESYSTEM)
endif()
if(HAS_CPLEX)
    target_compile_definitions(SHOTBuildSettings INTERFACE IL_STD)
    target_include_directories(
        SHOTBuildSettings SYSTEM INTERFACE "${CPLEX_INCLUDE_DIR}" "${CPLEX_CONCERT_INCLUDE_DIR}"
                                           "${CPLEX_ILOCPLEX_INCLUDE_DIR}"
    )
endif()
if(HAS_GUROBI)
    target_include_directories(SHOTBuildSettings SYSTEM INTERFACE "${GUROBI_INCLUDE_DIR}")
endif()
if(HAS_CBC)
    target_include_directories(SHOTBuildSettings SYSTEM INTERFACE ${CBC_INCLUDE_DIRS})
    target_compile_options(SHOTBuildSettings INTERFACE ${CBC_CFLAGS_OTHER})
endif()
if(HAS_IPOPT)
    target_include_directories(SHOTBuildSettings SYSTEM INTERFACE ${IPOPT_INCLUDE_DIRS})
    target_compile_options(SHOTBuildSettings INTERFACE ${IPOPT_CFLAGS_OTHER})
endif()
if(HAS_UNO)
    target_include_directories(SHOTBuildSettings SYSTEM INTERFACE "${UNO_INCLUDE_DIR}")
endif()
if(HAS_SCIP)
    target_include_directories(SHOTBuildSettings SYSTEM INTERFACE ${SCIP_INCLUDE_DIRS})
endif()
if(HAS_GAMS)
    target_include_directories(SHOTBuildSettings SYSTEM INTERFACE "${GAMS_DIR}/apifiles/C/api")
    target_compile_definitions(SHOTBuildSettings INTERFACE "GAMSDIR=\"${GAMS_DIR}\"")
endif()
if(WIN32)
    target_compile_definitions(SHOTBuildSettings INTERFACE _USE_MATH_DEFINES NOMINMAX _CRT_SECURE_NO_WARNINGS)
endif()
if(SIMPLE_OUTPUT_CHARS
   OR MSVC
   OR MSYS
   OR MINGW
)
    target_compile_definitions(SHOTBuildSettings INTERFACE SIMPLE_OUTPUT_CHARS)
endif()

# Every SHOT target builds its own precompiled header with its own flags. It
# contains only third-party and standard headers, so changing a SHOT header
# does not rebuild it. Not with MSVC: SHOTSolver.dll exports all symbols of
# the object libraries, and the generated export list then also contains the
# internal symbol of the precompiled header, which cannot be linked.
if(SHOT_PRECOMPILE_HEADERS AND NOT MSVC)
    # Only for C++, since some targets also compile C files
    set(_pch_headers
        algorithm
        cmath
        functional
        limits
        map
        memory
        optional
        sstream
        string
        unordered_map
        vector
        Eigen/Eigenvalues
        Eigen/Sparse
        CppAD.h
        spdlog/spdlog.h
        spdlog/sinks/stdout_sinks.h
        spdlog/sinks/basic_file_sink.h
    )
    list(TRANSFORM _pch_headers REPLACE "(.+)" "$<$<COMPILE_LANGUAGE:CXX>:<\\1$<ANGLE-R>>")
    target_precompile_headers(SHOTBuildSettings INTERFACE ${_pch_headers})

    # ccache needs these to cache files compiled with a precompiled header.
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        target_compile_options(
            SHOTBuildSettings INTERFACE "$<$<COMPILE_LANGUAGE:CXX>:SHELL:-Xclang -fno-pch-timestamp>"
        )
    elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        target_compile_options(SHOTBuildSettings INTERFACE "$<$<COMPILE_LANGUAGE:CXX>:-fpch-preprocess>")
    endif()
endif()

# Make sure the source file lists are in the correct format
file(TO_CMAKE_PATH "${SOURCES}" SOURCES)
file(TO_CMAKE_PATH "${DUAL_SOURCES}" DUAL_SOURCES)
file(TO_CMAKE_PATH "${PRIMAL_SOURCES}" PRIMAL_SOURCES)
file(TO_CMAKE_PATH "${MODELING_SOURCES}" MODELING_SOURCES)
file(TO_CMAKE_PATH "${TASK_SOURCES}" TASK_SOURCES)

# Will use tinyxml2 as a static library
add_library(tinyxml2 STATIC ${TINYXML2_DIR}/tinyxml2.h ${TINYXML2_DIR}/tinyxml2.cpp)

# Adding spdlog using as an external project
set(SHOT_EXTERNAL_MSVC_ARGS "")
if(MSVC AND CMAKE_MSVC_RUNTIME_LIBRARY)
    # External projects have their own policy scopes; CMP0091 must be NEW for
    # CMAKE_MSVC_RUNTIME_LIBRARY to apply to dependencies with older CMake minima.
    list(
        APPEND SHOT_EXTERNAL_MSVC_ARGS -DCMAKE_POLICY_DEFAULT_CMP0091=NEW
        "-DCMAKE_MSVC_RUNTIME_LIBRARY=${CMAKE_MSVC_RUNTIME_LIBRARY}"
    )
endif()
ExternalProject_Add(
    spdlog
    PREFIX spdlog
    SOURCE_DIR ${PROJECT_SOURCE_DIR}/${SPDLOG_DIR}
    CMAKE_ARGS
        -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE} -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
        -DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE} -DCMAKE_INSTALL_PREFIX=${PROJECT_BINARY_DIR}/spdlog-install
        -DSPDLOG_BUILD_SHARED=OFF ${SHOT_EXTERNAL_MSVC_ARGS}
)

if(NOT USE_EXTERNAL_CPPAD)
    # Adding CppAD using as an external project
    # CppAD rejects RelWithDebInfo (its check compares a lowercased build type with
    # a mixed-case name), and only distinguishes Debug from optimized builds anyway.
    set(CPPAD_BUILD_TYPE "${CMAKE_BUILD_TYPE}")
    if(CMAKE_BUILD_TYPE AND NOT CMAKE_BUILD_TYPE STREQUAL "Debug")
        set(CPPAD_BUILD_TYPE Release)
    endif()
    # CppAD installs into cppad_prefix and overwrites CMAKE_INSTALL_PREFIX with it. CMAKE_INSTALL_PREFIX is passed too, since
    # newer CMake warns about a default configure command without it (policy CMP0225).
    set(CPPAD_INSTALL_DIR "${CMAKE_CURRENT_BINARY_DIR}/CppAD")
    set(CPPAD_CMAKE_ARGS
        -DCMAKE_BUILD_TYPE=${CPPAD_BUILD_TYPE}
        -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
        -DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE}
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5
        -DCMAKE_INSTALL_PREFIX=${CPPAD_INSTALL_DIR}
        -Dcppad_prefix=${CPPAD_INSTALL_DIR}
        -DCMAKE_CXX_STANDARD=17
        -DCMAKE_CXX_STANDARD_REQUIRED=ON
        ${SHOT_EXTERNAL_MSVC_ARGS}
    )

    set(CPPAD_SOURCE_DIR "${PROJECT_SOURCE_DIR}/${CPPAD_SOURCE_SUBDIR}")
    if(MSVC)
        # CppAD otherwise uses the first C compiler on PATH, and CMake does not
        # accept another C compiler than MSVC beside it. Only with MSVC, since a
        # changed compiler resets the cache of existing CppAD builds.
        list(APPEND CPPAD_CMAKE_ARGS "-DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}")
        list(APPEND CPPAD_CMAKE_ARGS "-Dcppad_cxx_flags=/std:c++17 /Zc:__cplusplus")
        # Upstream unconditionally requires pkg-config to discover optional Eigen.
        # SHOT uses Eigen independently of CppAD. Adapt a build-local source copy
        # rather than modifying the submodule or requiring Unix tools on Windows.
        set(CPPAD_SOURCE_DIR "${PROJECT_BINARY_DIR}/cppad-source")
        file(COPY "${PROJECT_SOURCE_DIR}/${CPPAD_SOURCE_SUBDIR}/" DESTINATION "${CPPAD_SOURCE_DIR}")
        file(
            WRITE "${CPPAD_SOURCE_DIR}/cmake/eigen_info.cmake"
            "macro(eigen_info)\n  set(cppad_has_eigen 0)\nendmacro()\n"
        )
    endif()

    # Add macOS-specific settings for proper @rpath usage
    if(APPLE)
        list(APPEND CPPAD_CMAKE_ARGS -DCMAKE_MACOSX_RPATH=ON -DCMAKE_INSTALL_NAME_DIR=@rpath)
    endif()

    # Set CppAD library path
    set(CPPAD_LIB_DIR "${CPPAD_INSTALL_DIR}/lib")
    if(WIN32 OR CYGWIN)
        # CppAD defaults to a static library on Windows (MSVC/MinGW/MSYS) and Cygwin, so use the platform's static
        # library naming instead of a shared one.
        set(CPPAD_LIBRARY "${CPPAD_LIB_DIR}/${CMAKE_STATIC_LIBRARY_PREFIX}cppad_lib${CMAKE_STATIC_LIBRARY_SUFFIX}")
    else()
        set(CPPAD_LIBRARY "${CPPAD_LIB_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}cppad_lib${CMAKE_SHARED_LIBRARY_SUFFIX}")
    endif()

    # cppad_lib is copied to CPPAD_LIBRARY by installation, not by compilation.
    # Associate it with that step so Ninja has a producer in a clean build.
    set(CPPAD_BYPRODUCT_ARGS BUILD_BYPRODUCTS "${CPPAD_LIBRARY}")
    if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.26)
        set(CPPAD_BYPRODUCT_ARGS INSTALL_BYPRODUCTS "${CPPAD_LIBRARY}")
    endif()
    ExternalProject_Add(
        cppad
        # Keep the external project's work directory distinct from the CppAD
        # installation directory on case-insensitive Windows filesystems.
        PREFIX cppad-project
        SOURCE_DIR ${CPPAD_SOURCE_DIR}
        CMAKE_ARGS ${CPPAD_CMAKE_ARGS} ${CPPAD_BYPRODUCT_ARGS}
    )
endif()

# Creates the helper library
set(SHOT_INTERNAL_LIBRARY_TYPE STATIC)
if(MSVC)
    # Include every component's objects in the DLL, so CMake can export the
    # complete C++ API, including functions without explicit export annotations.
    set(SHOT_INTERNAL_LIBRARY_TYPE OBJECT)
endif()
add_library(
    SHOTHelper
    ${SHOT_INTERNAL_LIBRARY_TYPE}
    ${PROJECT_SOURCE_DIR}/src/Enums.h
    ${PROJECT_SOURCE_DIR}/src/Structs.h
    ${PROJECT_SOURCE_DIR}/src/Settings.h
    ${PROJECT_SOURCE_DIR}/src/Settings.cpp
    ${PROJECT_SOURCE_DIR}/src/Output.h
    ${PROJECT_SOURCE_DIR}/src/Output.cpp
    ${PROJECT_SOURCE_DIR}/src/Utilities.h
    ${PROJECT_SOURCE_DIR}/src/Utilities.cpp
    ${PROJECT_SOURCE_DIR}/src/Callback.h
    ${PROJECT_SOURCE_DIR}/src/Callback.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskBase.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskBase.cpp
    ${PROJECT_SOURCE_DIR}/src/TaskHandler.h
    ${PROJECT_SOURCE_DIR}/src/TaskHandler.cpp
)
target_link_libraries(SHOTHelper tinyxml2 SHOTBuildSettings)

add_dependencies(SHOTHelper spdlog)
if(NOT USE_EXTERNAL_CPPAD)
    add_dependencies(SHOTHelper cppad)
endif()

# Creates the model library
add_library(
    SHOTModel
    ${SHOT_INTERNAL_LIBRARY_TYPE}
    ${PROJECT_SOURCE_DIR}/src/Model/Problem.h
    ${PROJECT_SOURCE_DIR}/src/Model/PresolveEdit.h
    ${PROJECT_SOURCE_DIR}/src/Model/Problem.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/ProblemEdits.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/ScopedArtificialBoundRelaxation.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/ScopedArtificialBoundRelaxation.h
    ${PROJECT_SOURCE_DIR}/src/Model/Constraints.h
    ${PROJECT_SOURCE_DIR}/src/Model/Constraints.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/ConvexityReason.h
    ${PROJECT_SOURCE_DIR}/src/Model/ConvexityReason.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/ObjectiveFunction.h
    ${PROJECT_SOURCE_DIR}/src/Model/ObjectiveFunction.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/Terms.h
    ${PROJECT_SOURCE_DIR}/src/Model/Terms.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/QuadraticTermsMatrixData.h
    ${PROJECT_SOURCE_DIR}/src/Model/NonlinearExpressions.h
    ${PROJECT_SOURCE_DIR}/src/Model/NonlinearExpressions.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/Interval.h
    ${PROJECT_SOURCE_DIR}/src/Model/IntervalDerivatives.h
    ${PROJECT_SOURCE_DIR}/src/Model/IntervalDerivatives.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/Variables.h
    ${PROJECT_SOURCE_DIR}/src/Model/Variables.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/AuxiliaryVariables.h
    ${PROJECT_SOURCE_DIR}/src/Model/AuxiliaryVariables.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/OptimalityBasedBoundTighteningRelaxation.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/OptimalityBasedBoundTighteningRelaxation.h
    ${PROJECT_SOURCE_DIR}/src/Model/OSiLWriter.h
    ${PROJECT_SOURCE_DIR}/src/Model/OSiLWriter.cpp
    ${PROJECT_SOURCE_DIR}/src/Model/Simplifications.h
    ${PROJECT_SOURCE_DIR}/src/Model/Simplifications.cpp
)
target_link_libraries(SHOTModel SHOTHelper SHOTBuildSettings)

# Creates the results library
add_library(
    SHOTResults
    ${SHOT_INTERNAL_LIBRARY_TYPE}
    ${PROJECT_SOURCE_DIR}/src/Results.h
    ${PROJECT_SOURCE_DIR}/src/Results.cpp
    ${PROJECT_SOURCE_DIR}/src/BoundHistory.h
    ${PROJECT_SOURCE_DIR}/src/BoundHistory.cpp
    ${PROJECT_SOURCE_DIR}/src/Iteration.h
    ${PROJECT_SOURCE_DIR}/src/Iteration.cpp
    ${PROJECT_SOURCE_DIR}/src/Timing.h
)
target_link_libraries(SHOTResults SHOTModel SHOTBuildSettings)

if(HAS_PYTHON)
    # Find Python before adding pybind11 to ensure correct paths are used
    find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
    # Force pybind11 to use modern FindPython3 instead of deprecated FindPythonLibs
    set(PYBIND11_FINDPYTHON
        ON
        CACHE BOOL "Force pybind11 to use FindPython3" FORCE
    )
    add_subdirectory(${PYBIND11_DIR})
    # pybind11 links the module with LTO unless CMAKE_INTERPROCEDURAL_OPTIMIZATION is defined. The bindings only call
    # libSHOTSolver, which is linked without it, and without LTO SHOTpy is relinked in seconds after each change in SHOT.
    if(DEFINED CMAKE_INTERPROCEDURAL_OPTIMIZATION)
        pybind11_add_module(SHOTpy src/SHOTpy.cpp)
    else()
        set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)
        pybind11_add_module(SHOTpy src/SHOTpy.cpp)
        unset(CMAKE_INTERPROCEDURAL_OPTIMIZATION)
    endif()
    if(NOT USE_EXTERNAL_CPPAD)
        add_dependencies(SHOTpy cppad)
        target_link_libraries(SHOTpy PRIVATE SHOTSolver SHOTBuildSettings ${CPPAD_LIBRARY})
    else()
        target_link_libraries(SHOTpy PRIVATE SHOTSolver SHOTBuildSettings CPPAD::CPPAD)
    endif()
    # pybind11 requires Python.h before the standard headers in the precompiled header.
    set_target_properties(SHOTpy PROPERTIES DISABLE_PRECOMPILE_HEADERS ON)

    # Set rpath for finding dynamic libraries. In the build directory they are found where they were built, which the
    # type stubs generated after the build rely on, and when installed, e.g., in a wheel, next to the module, where
    # auditwheel or delocate bundles the external solvers
    if(APPLE)
        set(SHOTPY_RPATH_DIRS "${CPPAD_LIB_DIR}")
        if(HAS_GUROBI AND GUROBI_FOUND)
            list(APPEND SHOTPY_RPATH_DIRS "${GUROBI_LIB_DIR}")
        endif()
        set_target_properties(SHOTpy PROPERTIES BUILD_RPATH "${SHOTPY_RPATH_DIRS}" INSTALL_RPATH "@loader_path")
    elseif(UNIX)
        set_target_properties(SHOTpy PROPERTIES INSTALL_RPATH "$ORIGIN")
    endif()

    # An external CppAD is not installed with the module, but found where it is installed
    if(USE_EXTERNAL_CPPAD
       AND UNIX
       AND CPPAD_LIB_DIR
    )
        set_property(
            TARGET SHOTpy
            APPEND
            PROPERTY INSTALL_RPATH "${CPPAD_LIB_DIR}"
        )
    endif()

    # The Python package, built by pip through scikit-build-core (see pyproject.toml), consists of the module, the SHOT
    # library, CppAD and the type stubs, installed in the component Python
    install(
        TARGETS SHOTpy
        LIBRARY DESTINATION . COMPONENT Python
        RUNTIME DESTINATION . COMPONENT Python
    )
    # The bundled CppAD library is installed into the wheel; an external one stays where it is installed.
    if(NOT USE_EXTERNAL_CPPAD)
        install(
            DIRECTORY ${CPPAD_LIB_DIR}/
            DESTINATION .
            COMPONENT Python
            FILES_MATCHING
            PATTERN "${CMAKE_SHARED_LIBRARY_PREFIX}cppad_lib*${CMAKE_SHARED_LIBRARY_SUFFIX}*"
        )
    endif()

    # Ensure CppAD symbols are shared between SHOTpy and SHOTSolver
    # This prevents ODR violations with CppAD's static local variables in templates
    # These linker flags are Linux-specific (GNU ld)
    if(UNIX AND NOT APPLE)
        target_link_options(SHOTpy PRIVATE "LINKER:--no-as-needed")
        target_link_options(SHOTpy PRIVATE "LINKER:--export-dynamic")
    endif()

    # Copy the SHOTpy tutorial notebooks and their data files to the directory of the SHOTpy module
    add_custom_command(
        TARGET SHOTpy
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_SOURCE_DIR}/docs/tutorial $<TARGET_FILE_DIR:SHOTpy>/tutorial
        COMMENT "Copying the SHOTpy tutorial to the module directory"
    )

    # Type stubs (SHOTpy.pyi) next to the module, so that editors and type checkers know the classes and signatures
    # of the compiled module. They are generated from the built module if pybind11-stubgen is installed, and a
    # signature that cannot be written as a Python type, e.g., one with a C++ type name, fails the build
    execute_process(
        COMMAND ${Python3_EXECUTABLE} -c "import pybind11_stubgen"
        RESULT_VARIABLE PYBIND11_STUBGEN_MISSING
        OUTPUT_QUIET ERROR_QUIET
    )

    if(NOT PYBIND11_STUBGEN_MISSING)
        add_custom_command(
            TARGET SHOTpy
            POST_BUILD
            COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/scripts/GenerateSHOTpyStubs.py"
                    "$<TARGET_FILE_DIR:SHOTpy>"
            COMMENT "Generating type stubs for SHOTpy"
        )

        # SHOTpy is a module, not a package, so the stubs are found next to it without a py.typed file
        install(
            FILES $<TARGET_FILE_DIR:SHOTpy>/SHOTpy.pyi
            DESTINATION .
            COMPONENT Python
        )
    else()
        message(STATUS "pybind11-stubgen not found - type stubs for SHOTpy will not be generated")
        message(STATUS "Install it with: pip install pybind11-stubgen")
    endif()
endif(HAS_PYTHON)

# Creates the primal strategy library
add_library(
    SHOTPrimalStrategy
    ${SHOT_INTERNAL_LIBRARY_TYPE}
    ${PRIMAL_SOURCES}
    ${PROJECT_SOURCE_DIR}/src/PrimalSolver.h
    ${PROJECT_SOURCE_DIR}/src/PrimalSolver.cpp
    ${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverBase.cpp
    ${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverCuttingPlaneMinimax.cpp
    ${PROJECT_SOURCE_DIR}/src/NLPSolver/NLPSolverSHOT.cpp
    ${PROJECT_SOURCE_DIR}/src/Primal/FeasibilityRestarts.h
    ${PROJECT_SOURCE_DIR}/src/Primal/FeasibilityRestarts.cpp
    ${PROJECT_SOURCE_DIR}/src/Primal/FeasibilitySubproblem.h
    ${PROJECT_SOURCE_DIR}/src/Primal/FeasibilitySubproblem.cpp
)
target_link_libraries(SHOTPrimalStrategy SHOTModel SHOTBuildSettings)
if(HAS_CONOPT)
    target_link_libraries(SHOTPrimalStrategy CONOPT::CONOPT)
    if(WIN32)
        # Delay-load CONOPT, which SHOT then loads from the SDK's lib directory (see NLPSolverConopt.cpp).
        get_filename_component(_conopt_cpp_dll "${CONOPT_CPP_LIBRARY}" NAME_WE)
        get_filename_component(_conopt_dll "${CONOPT_LIBRARY}" NAME_WE)
        target_compile_definitions(
            SHOTPrimalStrategy PRIVATE SHOT_CONOPT_DLL="${_conopt_cpp_dll}.dll"
                                       SHOT_CONOPT_LIBRARY_DIR="${CONOPT_LIBRARY_DIR}"
        )
        set_property(
            TARGET CONOPT::CONOPT
            APPEND
            PROPERTY INTERFACE_LINK_LIBRARIES delayimp
        )
        set_property(
            TARGET CONOPT::CONOPT
            APPEND
            PROPERTY INTERFACE_LINK_OPTIONS "/DELAYLOAD:${_conopt_cpp_dll}.dll" "/DELAYLOAD:${_conopt_dll}.dll"
        )
    endif()
endif()

# Creates the dual strategy library
add_library(
    SHOTDualStrategy
    ${SHOT_INTERNAL_LIBRARY_TYPE}
    ${DUAL_SOURCES}
    ${PROJECT_SOURCE_DIR}/src/DualSolver.h
    ${PROJECT_SOURCE_DIR}/src/DualSolver.cpp
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCallbackBase.cpp
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/IMIPSolutionLimitStrategy.h
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolutionLimitStrategyIncrease.h
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolutionLimitStrategyIncrease.cpp
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverBase.h
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverBase.cpp
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolutionCheck.h
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolutionCheck.cpp
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCapabilities.h
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverCapabilities.cpp
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverFactory.h
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/MIPSolverFactory.cpp
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/RelaxationStrategyBase.h
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/RelaxationStrategyBase.cpp
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/RelaxationStrategyStandard.h
    ${PROJECT_SOURCE_DIR}/src/MIPSolver/RelaxationStrategyStandard.cpp
)
target_link_libraries(SHOTDualStrategy SHOTModel SHOTBuildSettings)

# Creates the tasks library

add_library(
    SHOTTasks
    ${SHOT_INTERNAL_LIBRARY_TYPE}
    ${TASK_SOURCES}
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddHyperplanes.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddHyperplanes.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddIntegerCuts.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddIntegerCuts.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddPrimalReductionCut.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskAddPrimalReductionCut.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCalculateSolutionChangeNorm.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCalculateSolutionChangeNorm.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckAbsoluteGap.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckAbsoluteGap.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckConstraintTolerance.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckConstraintTolerance.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckDualStagnation.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckDualStagnation.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckIterationError.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckIterationError.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckIterationLimit.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckIterationLimit.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckMaxNumberOfPrimalReductionCuts.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckMaxNumberOfPrimalReductionCuts.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckPrimalStagnation.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckPrimalStagnation.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckRelativeGap.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckRelativeGap.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckTimeLimit.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckTimeLimit.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckUserTermination.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCheckUserTermination.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskClearFixedPrimalCandidates.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskClearFixedPrimalCandidates.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskConditional.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskConditional.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCreateDualProblem.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCreateDualProblem.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskEnumerateFixedIntegerCombinations.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskEnumerateFixedIntegerCombinations.h
    ${PROJECT_SOURCE_DIR}/src/Primal/CenterCutMIP.cpp
    ${PROJECT_SOURCE_DIR}/src/Primal/CenterCutMIP.h
    ${PROJECT_SOURCE_DIR}/src/Primal/IntegerAssignmentSolver.cpp
    ${PROJECT_SOURCE_DIR}/src/Primal/IntegerAssignmentSolver.h
    ${PROJECT_SOURCE_DIR}/src/Primal/RINSNeighborhood.cpp
    ${PROJECT_SOURCE_DIR}/src/Primal/RINSNeighborhood.h
    ${PROJECT_SOURCE_DIR}/src/Primal/RINSSubMIP.cpp
    ${PROJECT_SOURCE_DIR}/src/Primal/RINSSubMIP.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskFeasibilityPump.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskFeasibilityPump.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskNLPDiving.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskNLPDiving.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrimalSearchCenterCut.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrimalSearchCenterCut.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrimalSearchRINS.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrimalSearchRINS.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCreateMIPProblem.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskCreateMIPProblem.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskException.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskExecuteRelaxationStrategy.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskExecuteRelaxationStrategy.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskExecuteSolutionLimitStrategy.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskExecuteSolutionLimitStrategy.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskFindInteriorPoint.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskFindInteriorPoint.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskGoto.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskGoto.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeDualSolver.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeDualSolver.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeIteration.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeIteration.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeRootsearch.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskInitializeRootsearch.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskBoundTighteningCallback.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskBoundTighteningCallback.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformFeasibilityBasedBoundTightening.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformFeasibilityBasedBoundTightening.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveFinalize.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveFinalize.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveInitialPOA.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveInitialPOA.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveApplyEdits.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveApplyEdits.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveInitialize.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveInitialize.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveFoldFixedVariables.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveFoldFixedVariables.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveRedundantConstraints.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveRedundantConstraints.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveBigM.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveBigM.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveProbing.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveProbing.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveProportionalVariables.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveProportionalVariables.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveMonotonicity.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveMonotonicity.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveSubstitution.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveSubstitution.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveDefinedExpressions.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveDefinedExpressions.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveCallback.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveCallback.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveStartRound.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveStartRound.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveOptimalityBasedBoundTighteningRound.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPresolveOptimalityBasedBoundTighteningRound.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPushBoundsToDualProblem.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPushBoundsToDualProblem.h
    ${PROJECT_SOURCE_DIR}/src/Presolve/FeasibilityBasedBoundTightening.cpp
    ${PROJECT_SOURCE_DIR}/src/Presolve/FeasibilityBasedBoundTightening.h
    ${PROJECT_SOURCE_DIR}/src/Presolve/PresolveEditBuffer.h
    ${PROJECT_SOURCE_DIR}/src/Presolve/PresolveRecord.h
    ${PROJECT_SOURCE_DIR}/src/Presolve/PresolveStrategy.cpp
    ${PROJECT_SOURCE_DIR}/src/Presolve/PresolveStrategy.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformOptimalityBasedBoundTightening.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformOptimalityBasedBoundTightening.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformConvexBounding.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformConvexBounding.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformIncumbentOptimalityBasedBoundTightening.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPerformIncumbentOptimalityBasedBoundTightening.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrintIterationReport.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskPrintIterationReport.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskReformulateProblem.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskReformulateProblem.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskRepairInfeasibleDualProblem.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskRepairInfeasibleDualProblem.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesECP.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesECP.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesESH.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesESH.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesExternal.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesExternal.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesObjectiveFunction.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectHyperplanesObjectiveFunction.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromNLP.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromNLP.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromExternalSource.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromExternalSource.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromRootsearch.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromRootsearch.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromSolutionPool.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalCandidatesFromSolutionPool.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalFixedNLPPointsFromSolutionPool.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSelectPrimalFixedNLPPointsFromSolutionPool.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSequential.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSequential.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSolveIteration.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskSolveIteration.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskTerminate.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskTerminate.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskUpdateInteriorPoint.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskUpdateInteriorPoint.h
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskUpdateExternalDualBound.cpp
    ${PROJECT_SOURCE_DIR}/src/Tasks/TaskUpdateExternalDualBound.h
)

target_link_libraries(SHOTTasks SHOTPrimalStrategy SHOTBuildSettings)
target_link_libraries(SHOTTasks SHOTDualStrategy)

# Creates the solution strategies library
file(GLOB_RECURSE STRATEGIES_SOURCES "${PROJECT_SOURCE_DIR}/src/SolutionStrategy/*.cpp")
add_library(SHOTSolutionStrategies ${SHOT_INTERNAL_LIBRARY_TYPE} ${STRATEGIES_SOURCES})
target_link_libraries(SHOTSolutionStrategies SHOTTasks SHOTBuildSettings)

# Creates the modeling interfaces library
set(MODELING_SOURCES ${MODELING_SOURCES} ${PROJECT_SOURCE_DIR}/src/ModelingSystem/ModelingSystemOSiL.cpp)
add_library(SHOTModelingInterfaces ${SHOT_INTERNAL_LIBRARY_TYPE} ${MODELING_SOURCES})
target_link_libraries(SHOTModelingInterfaces SHOTModel SHOTBuildSettings)
if(HAS_AMPL)
    # Compile bundled AMPL code separately so it does not inherit SHOT warnings.
    # Embed its objects in the same archive to preserve whole-archive linking.
    add_library(SHOTAMPL OBJECT ${AMPL_SOURCES})
    target_include_directories(SHOTAMPL SYSTEM PRIVATE "${AMPL_DIR}/include")
    target_sources(SHOTModelingInterfaces PRIVATE $<TARGET_OBJECTS:SHOTAMPL>)
endif()

# Cplex linking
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

            target_link_libraries(SHOTDualStrategy ${CPLEX_CONCERT_LIBRARY_DEBUG})
            target_link_libraries(SHOTDualStrategy ${CPLEX_ILOCPLEX_LIBRARY_DEBUG})
            target_link_libraries(SHOTDualStrategy ${CPLEX_LIBRARY_DEBUG})
        else()
            message("   ${CPLEX_LIBRARY}")
            message("   ${CPLEX_CONCERT_LIBRARY}")
            message("   ${CPLEX_ILOCPLEX_LIBRARY}")

            target_link_libraries(SHOTDualStrategy ${CPLEX_CONCERT_LIBRARY})
            target_link_libraries(SHOTDualStrategy ${CPLEX_ILOCPLEX_LIBRARY})
            target_link_libraries(SHOTDualStrategy ${CPLEX_LIBRARY})
        endif()
    endif()
endif(HAS_CPLEX)

# Gurobi linking
if(HAS_GUROBI)
    if(NOT (GUROBI_FOUND))
        message("-- Gurobi libraries could not be found!")
    else()
        message("-- Gurobi include files will be used from: ${GUROBI_INCLUDE_DIR}")

        message("-- The following Gurobi libraries will be used:")
        if(CMAKE_BUILD_TYPE STREQUAL "Debug")
            message("   ${GUROBI_LIBRARY_DEBUG}")
            message("   ${GUROBI_CPP_LIBRARY}")

            target_link_libraries(SHOTDualStrategy ${GUROBI_CPP_LIBRARY})
            target_link_libraries(SHOTDualStrategy ${GUROBI_LIBRARY_DEBUG})
        else()
            message("   ${GUROBI_LIBRARY}")
            message("   ${GUROBI_CPP_LIBRARY}")

            target_link_libraries(SHOTDualStrategy ${GUROBI_CPP_LIBRARY})
            target_link_libraries(SHOTDualStrategy ${GUROBI_LIBRARY})
        endif()
    endif()
endif(HAS_GUROBI)

# Cbc linking
if(HAS_CBC)
    if(NOT (CBC_FOUND))
        message("-- Cbc libraries could not be found!")
    else()
        message("-- Cbc include files will be used from: ${CBC_INCLUDE_DIRS}")
        target_link_libraries(SHOTDualStrategy CBC::CBC)

        message("-- The following Cbc libraries will be used from: ${CBC_LIBRARY_DIRS}")
        message("   ${CBC_LIBRARIES}")
    endif()
endif(HAS_CBC)

# HiGHS linking
if(HAS_HIGHS)
    message("-- HiGHS include files will be used from: ${HIGHS_INCLUDE_DIRS}")
    add_dependencies(SHOTDualStrategy highs::highs)
    target_link_libraries(SHOTDualStrategy highs::highs)
    add_dependencies(SHOTPrimalStrategy highs::highs)
    target_link_libraries(SHOTPrimalStrategy highs::highs)
endif(HAS_HIGHS)

# SCIP linking
if(HAS_SCIP)
    message("-- SCIP ${SCIP_VERSION} will be used: ${SCIP_LIBRARIES} (headers in ${SCIP_INCLUDE_DIRS})")
    target_link_libraries(SHOTDualStrategy ${SCIP_LIBRARIES})
    target_link_libraries(SHOTPrimalStrategy ${SCIP_LIBRARIES})
endif(HAS_SCIP)

# Ipopt linking
if(HAS_IPOPT)
    message("-- Ipopt include files will be used from: ${IPOPT_INCLUDE_DIRS}")
    target_link_libraries(SHOTPrimalStrategy IPOPT::IPOPT)

    message("-- The following Ipopt libraries will be used from: ${IPOPT_LIBRARY_DIRS}")
    message("   ${IPOPT_LIBRARIES}")
endif(HAS_IPOPT)

# Uno linking
if(HAS_UNO)
    message("-- Uno include files will be used from: ${UNO_INCLUDE_DIR}")

    # The MUMPS libraries of Ipopt, e.g. Homebrew's, leave most of their symbols to be looked up in all loaded
    # libraries at runtime. A libuno with MUMPS linked into it exports its own MUMPS symbols, and since libuno is a
    # direct dependency it is searched before the MUMPS libraries Ipopt depends on, so Ipopt's MUMPS ended up calling
    # Uno's, which crashed in the analysis of large NLPs. Linking Ipopt's MUMPS libraries before libuno makes them be
    # found first. libuno binds its own MUMPS symbols directly, so Uno is not affected by the order.
    if(APPLE AND HAS_IPOPT)
        foreach(MUMPS_LIBRARY_NAME mumps_common mpiseq pord)
            find_library(
                IPOPT_${MUMPS_LIBRARY_NAME}_LIBRARY
                NAMES ${MUMPS_LIBRARY_NAME}
                PATHS ${IPOPT_LIBRARY_DIRS}
                NO_DEFAULT_PATH
            )

            if(IPOPT_${MUMPS_LIBRARY_NAME}_LIBRARY)
                target_link_libraries(SHOTPrimalStrategy ${IPOPT_${MUMPS_LIBRARY_NAME}_LIBRARY})
                message("-- Ipopt's MUMPS library is linked before Uno: ${IPOPT_${MUMPS_LIBRARY_NAME}_LIBRARY}")
            endif()
        endforeach()
    endif()

    target_link_libraries(SHOTPrimalStrategy ${UNO_LIBRARIES})
    target_include_directories(SHOTPrimalStrategy SYSTEM PUBLIC "${UNO_INCLUDE_DIR}")

    message("-- The following Uno libraries will be used:")
    message("   ${UNO_LIBRARIES}")
endif(HAS_UNO)

# GAMS linking
if(HAS_GAMS)
    message("-- GAMS include files will be used from: ${GAMS_DIR}/apifiles/C/api")
    target_compile_definitions(SHOTPrimalStrategy PRIVATE GC_NO_MUTEX)
endif(HAS_GAMS)

file(
    GLOB_RECURSE
    SOURCES
    "${PROJECT_SOURCE_DIR}/src/Report.cpp"
    "${PROJECT_SOURCE_DIR}/src/Solver.cpp"
    "${PROJECT_SOURCE_DIR}/src/SolverSettings.cpp"
    "${PROJECT_SOURCE_DIR}/src/Debug/PointEvaluation.cpp"
    "${PROJECT_SOURCE_DIR}/src/Debug/BoundChangeLog.cpp"
    "${PROJECT_SOURCE_DIR}/src/Debug/CutLog.cpp"
    "${PROJECT_SOURCE_DIR}/src/Debug/IterationLog.cpp"
    "${PROJECT_SOURCE_DIR}/src/Debug/NLPCallLog.cpp"
    "${PROJECT_SOURCE_DIR}/src/Debug/PrimalCandidateLog.cpp"
    "${PROJECT_SOURCE_DIR}/src/Debug/ReferenceSolution.cpp"
    "${PROJECT_SOURCE_DIR}/src/Debug/RunRecord.cpp"
    "${PROJECT_SOURCE_DIR}/src/RootsearchMethod/RootsearchMethodBoost.cpp"
)

# Creates the SHOT library that is linked to the executable
add_library(SHOTSolver SHARED ${SOURCES})
# The run record is written with the vendored JSON library
target_include_directories(SHOTSolver SYSTEM PRIVATE "${PROJECT_SOURCE_DIR}/ThirdParty")

if(WIN32 AND SHOT_INSTALL_RUNTIME_DLLS)
    # Copy the selected packages' DLLs, including their Fortran/math runtimes,
    # beside SHOT so running from the build tree needs no PATH modifications.
    set(SHOT_RUNTIME_DLLS "")
    foreach(_backend CBC IPOPT UNO)
        if(HAS_${_backend})
            set(_runtime_dirs "${${_backend}_DIR}/bin")
            if(_backend STREQUAL "UNO")
                list(APPEND _runtime_dirs "${UNO_DIR}/deps")
            endif()
            foreach(_libdir IN LISTS ${_backend}_LIBRARY_DIRS)
                list(APPEND _runtime_dirs "${_libdir}/../bin")
            endforeach()
            foreach(_runtime_dir IN LISTS _runtime_dirs)
                get_filename_component(_runtime_dir "${_runtime_dir}" ABSOLUTE)
                file(GLOB _runtime_dlls CONFIGURE_DEPENDS "${_runtime_dir}/*.dll")
                list(APPEND SHOT_RUNTIME_DLLS ${_runtime_dlls})
            endforeach()
        endif()
    endforeach()
    if(SHOT_RUNTIME_DLLS)
        list(REMOVE_DUPLICATES SHOT_RUNTIME_DLLS)
        add_custom_command(
            TARGET SHOTSolver
            POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different ${SHOT_RUNTIME_DLLS} $<TARGET_FILE_DIR:SHOTSolver>
            COMMAND_EXPAND_LISTS VERBATIM
        )
        install(
            FILES ${SHOT_RUNTIME_DLLS}
            DESTINATION "${CMAKE_INSTALL_BINDIR}"
            COMPONENT Runtime
        )
        if(HAS_PYTHON)
            install(
                FILES ${SHOT_RUNTIME_DLLS}
                DESTINATION .
                COMPONENT Python
            )
        endif()
    endif()
    # Also copy Gurobi's DLL, since Python does not search PATH for the dependencies of SHOTpy. It is not installed,
    # since Gurobi is licensed separately.
    if(HAS_GUROBI AND GUROBI_FOUND)
        # The DLL is named after the SDK version, e.g., gurobi130.dll for Gurobi 13.0, like its import library
        set(_gurobi_dll "${GUROBI_INSTALL_DIR}/bin/gurobi${GUROBI_VERSION_MAJOR}${GUROBI_VERSION_MINOR}.dll")
        if(EXISTS "${_gurobi_dll}")
            add_custom_command(
                TARGET SHOTSolver
                POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different "${_gurobi_dll}" $<TARGET_FILE_DIR:SHOTSolver>
                VERBATIM
            )
        else()
            message(WARNING "Gurobi's DLL ${_gurobi_dll} was not found; add its directory to PATH to run SHOT")
        endif()
    endif()
endif()

# Preserve external solver notices in wheels on every platform, including the
# standalone archives extracted from them by the release workflow.
if(HAS_PYTHON)
    set(_solver_license_dir "${CMAKE_INSTALL_DATADIR}/licenses/SHOT")
    if(SKBUILD_METADATA_DIR)
        set(_solver_license_dir "${SKBUILD_METADATA_DIR}/licenses/solvers")
    endif()
    foreach(_backend CBC IPOPT UNO)
        if(HAS_${_backend} AND ${_backend}_DIR)
            install(
                DIRECTORY "${${_backend}_DIR}/share/"
                DESTINATION "${_solver_license_dir}/${_backend}"
                COMPONENT Python
                OPTIONAL FILES_MATCHING
                PATTERN "LICENSE*"
                PATTERN "COPYING*"
                PATTERN "AUTHORS*"
            )
        endif()
    endforeach()
endif()
if(MSVC)
    set_target_properties(SHOTSolver PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
    if(HAS_AMPL)
        target_link_libraries(SHOTSolver PRIVATE SHOTAMPL)
    endif()
    foreach(
        _component
        SHOTHelper
        SHOTModel
        SHOTResults
        SHOTPrimalStrategy
        SHOTDualStrategy
        SHOTTasks
        SHOTSolutionStrategies
        SHOTModelingInterfaces
        SHOTSolver
    )
        target_compile_definitions(${_component} PRIVATE SHOT_BUILDING_LIBRARY)
    endforeach()
elseif(MINGW)
    # GNU ld exports only the DllExport symbols once there are any. Export all
    # symbols, as WINDOWS_EXPORT_ALL_SYMBOLS for MSVC, since the tests and
    # SHOTpy use the internal classes as well.
    target_link_options(SHOTSolver PRIVATE "-Wl,--export-all-symbols")
endif()
target_link_libraries(SHOTSolver PRIVATE SHOTBuildSettings)
target_compile_features(SHOTSolver PUBLIC cxx_std_17)

# SHOT's public headers use M_PI, which MSVC's headers define only with _USE_MATH_DEFINES, and include the bundled fmt,
# which requires UTF-8 string literals. Users of the library, also of the installed one, compile them with these
# settings. The option is given only to MSVC itself, since Clang uses UTF-8 by default and its GNU-like command line
# does not accept /utf-8.
if(MSVC)
    target_compile_definitions(SHOTSolver INTERFACE _USE_MATH_DEFINES)
    target_compile_options(SHOTSolver INTERFACE "$<$<COMPILE_LANG_AND_ID:CXX,MSVC>:/utf-8>")
endif()
target_include_directories(
    SHOTSolver
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src> $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/SHOT>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/SHOT/thirdparty>
)
add_dependencies(SHOTSolver SHOTGitHash)
if(NOT USE_EXTERNAL_CPPAD)
    add_dependencies(SHOTSolver cppad)
endif()

if(APPLE)
    set_target_properties(SHOTSolver PROPERTIES INSTALL_RPATH "@loader_path;${CONOPT_LIBRARY_DIR}")
elseif(UNIX)
    # The external solver libraries, e.g., Gurobi or Cbc in their own directories, are found where they were linked,
    # since on Linux they are referred to only by name. auditwheel removes these paths when it bundles the libraries
    set_target_properties(
        SHOTSolver PROPERTIES INSTALL_RPATH "$ORIGIN;${CONOPT_LIBRARY_DIR}" INSTALL_RPATH_USE_LINK_PATH ON
    )
endif()

# An external CppAD is not installed with SHOT, but found where it is installed. On Linux, the link path above already
# contains its directory.
if(USE_EXTERNAL_CPPAD
   AND APPLE
   AND CPPAD_LIB_DIR
)
    set_property(
        TARGET SHOTSolver
        APPEND
        PROPERTY INSTALL_RPATH "${CPPAD_LIB_DIR}"
    )
endif()

if(HAS_PYTHON)
    install(
        TARGETS SHOTSolver
        LIBRARY DESTINATION . COMPONENT Python
        RUNTIME DESTINATION . COMPONENT Python
    )
endif()

# Ensures class type checking works correctly between the executable and shared library
# Without this, the program can crash when checking object types at runtime
if(APPLE)
    # macOS needs this to avoid duplicate type information that breaks type checking
    # Linux handles this correctly by default
    target_link_options(SHOTSolver PRIVATE "-Wl,-flat_namespace")
elseif(UNIX)
    # Linux already uses flat namespace, but explicitly export symbols for robustness
    target_link_options(SHOTSolver PRIVATE "-Wl,--export-dynamic")
endif()

# List static libraries before their dependencies to avoid redundant archive
# entries (and duplicate-library warnings from Apple's linker).
target_link_libraries(
    SHOTSolver PRIVATE SHOTSolutionStrategies SHOTTasks SHOTDualStrategy SHOTPrimalStrategy SHOTResults
)

if(MSVC
   OR MSYS
   OR MINGW
)
    # MinGW cross compilation will not work if "-Wl,--whole-archive" is defined below
    target_link_libraries(SHOTSolver PRIVATE SHOTModelingInterfaces)
elseif(APPLE)
    # need these all-load flags to ensure that EntryPointGAMS symbols will be present in library
    target_link_libraries(SHOTSolver PRIVATE "-Wl,-all_load" SHOTModelingInterfaces)
else()
    # need these whole-archive flags to ensure that EntryPointGAMS symbols will be present in library
    target_link_libraries(SHOTSolver PRIVATE "-Wl,--whole-archive" SHOTModelingInterfaces "-Wl,--no-whole-archive")
endif()

target_link_libraries(SHOTSolver PRIVATE SHOTModel SHOTHelper)

# Link CppAD library. SHOT's public headers include CppAD's, so an external CppAD is a public dependency, which the
# installed CMake package configuration finds again. The bundled headers are installed with SHOT's instead.
if(USE_EXTERNAL_CPPAD)
    target_link_libraries(SHOTSolver PUBLIC CPPAD::CPPAD)
else()
    target_link_libraries(SHOTSolver PRIVATE ${CPPAD_LIBRARY})
endif()

# Link stdc++fs into SHOTSolver on toolchains that need it.
target_link_libraries(SHOTSolver PRIVATE CXX::Filesystem)

# dlsym, which limits the threads of the BLAS and OpenMP libraries of the NLP solvers, is in libdl on older Linux
target_link_libraries(SHOTSolver PUBLIC ${CMAKE_DL_LIBS})

# Generates the SHOT executable
if(GENERATE_EXE)
    add_executable(${PROJECT_NAME} "${PROJECT_SOURCE_DIR}/src/SHOT.cpp")
    target_link_libraries(${PROJECT_NAME} SHOTSolver SHOTBuildSettings)

    # Keep build-tree solver libraries discoverable while using the installed
    # lib directory after installation.
    if(APPLE)
        set(RPATH_DIRS "${CPPAD_LIB_DIR};${CONOPT_LIBRARY_DIR}")

        if(HAS_GUROBI AND GUROBI_FOUND)
            list(APPEND RPATH_DIRS "${GUROBI_LIB_DIR}")
        endif()

        set_target_properties(
            ${PROJECT_NAME} PROPERTIES BUILD_RPATH "${RPATH_DIRS}" INSTALL_RPATH
                                                                   "@loader_path/../${CMAKE_INSTALL_LIBDIR}"
        )
    elseif(UNIX)
        set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")
    endif()

    # In the Python package the executable is in the package SHOTpy_bin, and the libraries are one level up next to
    # the SHOTpy module (see the HAS_PYTHON block above)
    if(HAS_PYTHON AND SKBUILD)
        if(APPLE)
            set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "@loader_path/..")
        elseif(UNIX)
            set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN/..")
        endif()
    endif()

    # The executable links an external CppAD itself, since SHOTSolver's headers include CppAD's, and finds it where it
    # is installed
    if(USE_EXTERNAL_CPPAD
       AND UNIX
       AND CPPAD_LIB_DIR
    )
        set_property(
            TARGET ${PROJECT_NAME}
            APPEND
            PROPERTY INSTALL_RPATH "${CPPAD_LIB_DIR}"
        )
    endif()

    # Extra linking necessary for GAMS
    if(HAS_GAMS)
        if(UNIX)
            if(APPLE)
                # Don't link libstdc++ on macOS - Clang uses libc++ and mixing them causes ABI issues
                # target_link_libraries(${PROJECT_NAME} ${GAMS_DIR}/libstdc++.6.dylib)
            else(APPLE)
                target_link_libraries(${PROJECT_NAME} ${GAMS_DIR}/libstdc++.so.6)
            endif(APPLE)
        endif(UNIX)
    endif(HAS_GAMS)
endif(GENERATE_EXE)

# Install the command-line program, shared library, and CMake package.
include(CMakePackageConfigHelpers)
set(SHOT_CMAKE_INSTALL_DIR "${CMAKE_INSTALL_LIBDIR}/cmake/SHOT")
configure_package_config_file(
    "${PROJECT_SOURCE_DIR}/cmake/SHOTConfig.cmake.in" "${PROJECT_BINARY_DIR}/SHOTConfig.cmake"
    INSTALL_DESTINATION "${SHOT_CMAKE_INSTALL_DIR}"
)
write_basic_package_version_file(
    "${PROJECT_BINARY_DIR}/SHOTConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}"
    COMPATIBILITY SameMajorVersion
)

if(GENERATE_EXE)
    install(
        TARGETS ${PROJECT_NAME}
        EXPORT SHOTTargets
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT Runtime
    )

    # The Python package contains the executable, which is run by the console script SHOT in pyproject.toml through
    # the package SHOTpy_bin. On Windows, which has no rpath, it is next to the SHOT and solver DLLs instead
    if(HAS_PYTHON)
        if(WIN32)
            install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION . COMPONENT Python)
        else()
            install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION SHOTpy_bin COMPONENT Python)
        endif()
        install(
            FILES "${PROJECT_SOURCE_DIR}/src/SHOTpy_bin/__init__.py" "${PROJECT_SOURCE_DIR}/src/SHOTpy_bin/__main__.py"
            DESTINATION SHOTpy_bin
            COMPONENT Python
        )
    endif()
endif()

install(
    FILES ${CMAKE_CURRENT_SOURCE_DIR}/AUTHORS ${CMAKE_CURRENT_SOURCE_DIR}/INSTALL ${CMAKE_CURRENT_SOURCE_DIR}/LICENSE
          ${CMAKE_CURRENT_SOURCE_DIR}/README ${CMAKE_CURRENT_SOURCE_DIR}/README.md
    DESTINATION "${CMAKE_INSTALL_DOCDIR}"
    COMPONENT Runtime
)

install(
    TARGETS SHOTSolver
    EXPORT SHOTTargets
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT Runtime
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT Runtime
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT Development
)

# The bundled CppAD is built with ExternalProject, so it has no install target in this
# CMake tree. Install the versioned library and its symlinks together.
# An external CppAD stays where it is installed instead.
if(NOT USE_EXTERNAL_CPPAD)
    install(
        DIRECTORY "${CPPAD_LIB_DIR}/"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        COMPONENT Runtime
        FILES_MATCHING
        PATTERN "${CMAKE_SHARED_LIBRARY_PREFIX}cppad_lib*${CMAKE_SHARED_LIBRARY_SUFFIX}*"
    )
endif()

# HiGHS' FAST_BUILD target does not install its shared library itself.
if(HAS_HIGHS AND NOT USE_EXTERNAL_HIGHS)
    install(
        TARGETS highs
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT Runtime
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT Runtime
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT Development
    )
endif()

install(
    EXPORT SHOTTargets
    FILE SHOTTargets.cmake
    NAMESPACE SHOT::
    DESTINATION "${SHOT_CMAKE_INSTALL_DIR}"
    COMPONENT Development
)
install(
    FILES "${PROJECT_BINARY_DIR}/SHOTConfig.cmake" "${PROJECT_BINARY_DIR}/SHOTConfigVersion.cmake"
    DESTINATION "${SHOT_CMAKE_INSTALL_DIR}"
    COMPONENT Development
)
if(USE_EXTERNAL_CPPAD)
    # Consumers need CppAD's headers for SHOT's public headers, found through the bundled find module.
    install(
        FILES "${PROJECT_SOURCE_DIR}/cmake/FindCPPAD.cmake"
        DESTINATION "${SHOT_CMAKE_INSTALL_DIR}"
        COMPONENT Development
    )
endif()

# SHOT's headers have generic names, e.g., Solver.h, so they are installed in
# include/SHOT. Public headers refer to these bundled header-only dependencies.
# The CppAD headers come from its build output so configure.hpp matches
# cppad_lib.
install(
    DIRECTORY "${PROJECT_SOURCE_DIR}/src/"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/SHOT"
    COMPONENT Development
    FILES_MATCHING
    PATTERN "*.h"
    PATTERN "SHOTpy_bin" EXCLUDE
)
install(
    FILES "${PROJECT_BINARY_DIR}/SHOTConfig.h" "${PROJECT_BINARY_DIR}/CppAD.h"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/SHOT"
    COMPONENT Development
)
install(
    DIRECTORY "${PROJECT_SOURCE_DIR}/${BOOST_DIR}/boost" "${PROJECT_SOURCE_DIR}/${EIGEN_DIR}/Eigen"
              "${PROJECT_SOURCE_DIR}/${EIGEN_DIR}/unsupported" "${PROJECT_SOURCE_DIR}/${SPDLOG_DIR}/include/spdlog"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/SHOT/thirdparty"
    COMPONENT Development
)
if(NOT USE_EXTERNAL_CPPAD)
    install(
        DIRECTORY "${PROJECT_BINARY_DIR}/CppAD/include/cppad"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/SHOT/thirdparty"
        COMPONENT Development
    )
endif()
install(
    FILES "${PROJECT_SOURCE_DIR}/${TINYXML2_DIR}/tinyxml2.h"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/SHOT/thirdparty"
    COMPONENT Development
)
install(
    DIRECTORY "${PROJECT_SOURCE_DIR}/${MCPP_DIR}/include/"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/SHOT/thirdparty"
    COMPONENT Development
)

# Setting CPack metadata
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "Andreas Lundell")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "The Supporting Hyperplane Optimization Toolkit (SHOT)")
set(CPACK_PACKAGE_VENDOR "Åbo Akademi University")
set(CPACK_RESOURCE_FILE_README "${CMAKE_CURRENT_SOURCE_DIR}/README.md")
set(CPACK_PACKAGE_DESCRIPTION_FILE "${CMAKE_CURRENT_SOURCE_DIR}/INSTALL")
set(CPACK_RESOURCE_FILE_LICENSE "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE")
set(CPACK_GENERATOR "STGZ;ZIP")
# Name pre-release packages like their tags, e.g., 2.0.0-rc1
if(SHOT_VERSION_SUFFIX)
    set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}-${SHOT_VERSION_SUFFIX}")
endif()
include(CPack)

if(COMPILE_TESTS)
    # For performing automated tests
    enable_testing()
    add_subdirectory("${PROJECT_SOURCE_DIR}/test")
endif()
