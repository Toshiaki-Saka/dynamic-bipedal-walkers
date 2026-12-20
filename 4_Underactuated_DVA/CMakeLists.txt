cmake_minimum_required(VERSION 3.20)
project(dva_semicircular CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Eigen3 ─────────────────────────────────────────────────────────────
# Eigen3 is a header-only linear-algebra library.
#
# Installation examples:
#   Linux  : sudo apt install libeigen3-dev
#   macOS  : brew install eigen
#   Windows: vcpkg install eigen3
#            (and pass -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake)
# The version is checked separately: Eigen 5 rejects find_package(Eigen3 3.4)
# because of its different major version.
find_package(Eigen3 REQUIRED NO_MODULE)
if(Eigen3_VERSION VERSION_LESS 3.4)
    message(FATAL_ERROR "Eigen 3.4 or later is required (found ${Eigen3_VERSION})")
endif()
message(STATUS "Eigen3 found: ${Eigen3_VERSION}")

# ── Build target ───────────────────────────────────────────────────────
add_executable(dva_semicircular
    src/main.cpp
    src/ode45.cpp
)

target_include_directories(dva_semicircular PRIVATE src)
target_link_libraries(dva_semicircular PRIVATE Eigen3::Eigen)

# Create the data/ directory for runtime output (the program writes to
# ../data/output_cpp.csv when launched from the build/ directory).
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/data)

if(MSVC)
    target_compile_options(dva_semicircular PRIVATE /O2 /W3 /utf-8)
else()
    target_compile_options(dva_semicircular PRIVATE -O2 -Wall -Wextra)
endif()
