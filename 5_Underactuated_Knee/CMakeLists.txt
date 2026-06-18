cmake_minimum_required(VERSION 3.16)
project(walking_robot LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Eigen3 (required) ──────────────────────────────────────────────────
# Eigen3 is a header-only linear-algebra library.
#
# Installation examples:
#   Linux  : sudo apt install libeigen3-dev
#   macOS  : brew install eigen
#   Windows: vcpkg install eigen3
#            (and pass -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
message(STATUS "Eigen3 found: ${Eigen3_VERSION}")

# ── Boost (optional, header-only) ──────────────────────────────────────
find_package(Boost QUIET CONFIG)
if(Boost_FOUND)
    message(STATUS "Boost found: ${Boost_VERSION}")
else()
    message(STATUS "Boost not found -- Boost-dependent features disabled")
endif()

# ── Build target ───────────────────────────────────────────────────────
add_executable(walking_robot main.cpp)
target_link_libraries(walking_robot PRIVATE Eigen3::Eigen)

# Create the data/ directory for runtime output (the program writes a
# MATLAB-compatible MAT file to data/correct_result.mat).
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/data)

if(Boost_FOUND)
    target_link_libraries(walking_robot PRIVATE Boost::headers)
endif()

if(MSVC)
    target_compile_options(walking_robot PRIVATE /O2 /W3 /utf-8)
else()
    target_compile_options(walking_robot PRIVATE -O2 -Wall -Wextra -Wpedantic)
endif()
