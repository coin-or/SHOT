# Finds the headers and the library cppad_lib of an installed CppAD, and defines the imported target CPPAD::CPPAD
# and the variables CPPAD_FOUND, CPPAD_VERSION, CPPAD_INCLUDE_DIRS, CPPAD_LIBRARIES and CPPAD_LIBRARY_DIRS.
#
# CppAD installs a pkg-config file (cppad.pc), but no CMake package configuration. The installation is searched in
# CPPAD_ROOT first, then in CMAKE_PREFIX_PATH, then in the directories that pkg-config reports for cppad, and then in
# the default locations. Only these directories are taken from pkg-config: cppad.pc also requires Ipopt, Eigen and
# ColPack if CppAD was built with them, for its optional parts that SHOT does not use, and linking these could bring a
# second Ipopt beside SHOT's own.
include(FindPackageHandleStandardArgs)

find_package(PkgConfig QUIET)
if(PkgConfig_FOUND AND NOT MSVC)
    pkg_check_modules(PC_CPPAD QUIET cppad)
endif()

find_path(
    CPPAD_INCLUDE_DIR
    NAMES cppad/cppad.hpp
    HINTS ${CPPAD_ROOT} $ENV{CPPAD_ROOT} ${PC_CPPAD_INCLUDEDIR} ${PC_CPPAD_INCLUDE_DIRS}
    PATH_SUFFIXES include
)
find_library(
    CPPAD_LIBRARY
    NAMES cppad_lib
    HINTS ${CPPAD_ROOT} $ENV{CPPAD_ROOT} ${PC_CPPAD_LIBDIR} ${PC_CPPAD_LIBRARY_DIRS}
    PATH_SUFFIXES lib lib64
)
mark_as_advanced(CPPAD_INCLUDE_DIR CPPAD_LIBRARY)

# The version of the headers found, also without pkg-config, e.g., with MSVC
unset(CPPAD_VERSION)
if(CPPAD_INCLUDE_DIR AND EXISTS "${CPPAD_INCLUDE_DIR}/cppad/configure.hpp")
    file(
        STRINGS "${CPPAD_INCLUDE_DIR}/cppad/configure.hpp" _cppad_package_string
        REGEX "^# *define +CPPAD_PACKAGE_STRING +\"cppad-[0-9.]+\""
    )
    string(REGEX REPLACE ".*\"cppad-([0-9.]+)\".*" "\\1" CPPAD_VERSION "${_cppad_package_string}")
    unset(_cppad_package_string)
endif()

find_package_handle_standard_args(
    CPPAD
    REQUIRED_VARS CPPAD_LIBRARY CPPAD_INCLUDE_DIR
    VERSION_VAR CPPAD_VERSION
)

if(CPPAD_FOUND)
    set(CPPAD_INCLUDE_DIRS "${CPPAD_INCLUDE_DIR}")
    set(CPPAD_LIBRARIES "${CPPAD_LIBRARY}")
    get_filename_component(CPPAD_LIBRARY_DIRS "${CPPAD_LIBRARY}" DIRECTORY)

    if(NOT TARGET CPPAD::CPPAD)
        # cppad_lib is a shared library on Linux and macOS, and by default a static one on Windows. UNKNOWN takes
        # either, and with MSVC also the import library of a shared cppad_lib, whose DLL must then be on PATH.
        add_library(CPPAD::CPPAD UNKNOWN IMPORTED)
        set_target_properties(
            CPPAD::CPPAD PROPERTIES IMPORTED_LOCATION "${CPPAD_LIBRARY}" INTERFACE_INCLUDE_DIRECTORIES
                                                                         "${CPPAD_INCLUDE_DIR}"
        )
    endif()
endif()
