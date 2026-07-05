cmake_minimum_required(VERSION 3.16)
project(passive_walker CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Eigen3 はヘッダオンリーで配布 DLL を持たないため、vcpkg のポストビルドで
# 走る applocal.ps1 (依存 DLL コピー) は不要。有効なままだと空処理が
# "指定されたパスが見つかりません" (exit 3) で失敗するため無効化する。
set(VCPKG_APPLOCAL_DEPS OFF)

# ── Eigen3 ─────────────────────────────────────────────────────────────
# Eigen3 is a header-only linear-algebra library.
#
# Installation examples:
#   Linux  : sudo apt install libeigen3-dev
#   macOS  : brew install eigen
#   Windows: vcpkg install eigen3
#            (and pass -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
message(STATUS "Eigen3 found: ${Eigen3_VERSION}")

# ── Build targets ──────────────────────────────────────────────────────
add_executable(passive_walker main.cpp)
target_link_libraries(passive_walker PRIVATE Eigen3::Eigen)

# Impulse sign analysis sweep (§4.4): emits impulse_sweep.csv for impulse_analysis.py
add_executable(impulse_sweep impulse_sweep.cpp)
target_link_libraries(impulse_sweep PRIVATE Eigen3::Eigen)

if(MSVC)
    target_compile_options(passive_walker PRIVATE /O2 /W3 /utf-8)
    target_compile_options(impulse_sweep  PRIVATE /O2 /W3 /utf-8)
else()
    target_compile_options(passive_walker PRIVATE -O2 -Wall -Wextra)
    target_compile_options(impulse_sweep  PRIVATE -O2 -Wall -Wextra)
endif()
