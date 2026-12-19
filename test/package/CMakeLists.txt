# A separate project that is built against an installed SHOT, to check its CMake package: configure it with
# -DCMAKE_PREFIX_PATH=<SHOT's installation prefix> and run shot_package_test with a problem file.
cmake_minimum_required(VERSION 3.20)
project(shot_package_test LANGUAGES CXX)

find_package(SHOT CONFIG REQUIRED)

add_executable(shot_package_test main.cpp)
target_link_libraries(shot_package_test PRIVATE SHOT::SHOTSolver)
