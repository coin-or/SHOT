include(FindPackageHandleStandardArgs)

# CppAD installs a pkg-config file (cppad.pc), but no CMake package
# configuration, so search with pkg-config first and fall back to looking for
# the headers and library in the default locations. Point PKG_CONFIG_PATH,
# CMAKE_PREFIX_PATH or CPPAD_ROOT at an installation in a custom location.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND AND NOT MSVC)
    pkg_search_module(CPPAD QUIET IMPORTED_TARGET cppad)
endif()

if(NOT CPPAD_FOUND)
    find_path(
        CPPAD_INCLUDE_DIR
        NAMES cppad/cppad.hpp
        PATH_SUFFIXES include
    )
    find_library(
        CPPAD_LIBRARY_FILE
        NAMES cppad_lib libcppad_lib
        PATH_SUFFIXES lib lib64
    )
    find_package_handle_standard_args(CPPAD REQUIRED_VARS CPPAD_INCLUDE_DIR CPPAD_LIBRARY_FILE)
    if(CPPAD_FOUND)
        set(CPPAD_INCLUDE_DIRS "${CPPAD_INCLUDE_DIR}")
        set(CPPAD_LIBRARIES "${CPPAD_LIBRARY_FILE}")
        get_filename_component(CPPAD_LIBRARY_DIRS "${CPPAD_LIBRARY_FILE}" DIRECTORY)
    endif()
    mark_as_advanced(CPPAD_INCLUDE_DIR CPPAD_LIBRARY_FILE)
endif()

if(CPPAD_FOUND AND NOT TARGET CPPAD::CPPAD)
    add_library(CPPAD::CPPAD INTERFACE IMPORTED)
    if(TARGET PkgConfig::CPPAD)
        target_link_libraries(CPPAD::CPPAD INTERFACE PkgConfig::CPPAD)
    else()
        set_target_properties(
            CPPAD::CPPAD PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "${CPPAD_INCLUDE_DIRS}" INTERFACE_LINK_LIBRARIES
                                                                                           "${CPPAD_LIBRARIES}"
        )
    endif()
endif()
