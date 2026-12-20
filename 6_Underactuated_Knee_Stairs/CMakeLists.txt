cmake_minimum_required(VERSION 3.16)
project(stair_walker LANGUAGES CXX)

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

# ── Build target ───────────────────────────────────────────────────────
add_executable(stair_walker main.cpp)
target_link_libraries(stair_walker PRIVATE Eigen3::Eigen)

if(MSVC)
    target_compile_options(stair_walker PRIVATE /O2 /W3 /utf-8)
else()
    target_compile_options(stair_walker PRIVATE -O2 -Wall -Wextra -Wpedantic)
endif()
