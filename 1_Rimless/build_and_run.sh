#!/usr/bin/env bash
# build_and_run.sh — configure, build and run this model's simulation on
# Linux / macOS (the bash counterpart of build_and_run.ps1).
#
#   ./build_and_run.sh                 # build then run
#   ./build_and_run.sh --analyze       # then visualise with analyze.py
#   ./build_and_run.sh --config Debug --clean
#   ./build_and_run.sh --no-build --analyze
set -euo pipefail

EXE="rimless_wheel"     # simulation executable (see CMakeLists.txt)
RUNMODE="root"          # run the executable from the model dir ("build" for model 4)

CONFIG="Release"; CLEAN=0; NOBUILD=0; ANALYZE=0
while [ $# -gt 0 ]; do
  case "$1" in
    --config)  CONFIG="$2"; shift 2 ;;
    --clean)   CLEAN=1; shift ;;
    --no-build) NOBUILD=1; shift ;;
    --analyze) ANALYZE=1; shift ;;
    -h|--help) echo "usage: $0 [--config Release|Debug] [--clean] [--no-build] [--analyze]"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD="$DIR/build"

if [ "$NOBUILD" -eq 0 ]; then
  command -v cmake >/dev/null || { echo "cmake not found in PATH" >&2; exit 1; }
  [ "$CLEAN" -eq 1 ] && rm -rf "$BUILD"
  TOOLCHAIN=""
  if [ -n "${VCPKG_ROOT:-}" ] && [ -f "$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake" ]; then
    TOOLCHAIN="-DCMAKE_TOOLCHAIN_FILE=$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
  fi
  cmake -S "$DIR" -B "$BUILD" -DCMAKE_BUILD_TYPE="$CONFIG" $TOOLCHAIN
  cmake --build "$BUILD" --config "$CONFIG"
fi

# Locate the executable (single-config: build/<exe>; multi-config: build/<CONFIG>/<exe>).
EXEPATH=""
for p in "$BUILD/$EXE" "$BUILD/$CONFIG/$EXE" "$BUILD/$EXE.exe" "$BUILD/$CONFIG/$EXE.exe"; do
  [ -f "$p" ] && { EXEPATH="$p"; break; }
done
[ -n "$EXEPATH" ] || { echo "executable '$EXE' not found under $BUILD — build first" >&2; exit 1; }

if [ "$RUNMODE" = "build" ]; then RUNDIR="$BUILD"; else RUNDIR="$DIR"; fi
echo "[run] $EXEPATH  (cwd: $RUNDIR)"
( cd "$RUNDIR" && "$EXEPATH" )

if [ "$ANALYZE" -eq 1 ]; then
  command -v python3 >/dev/null && ( cd "$DIR" && python3 analyze.py ) \
    || echo "[run] python3 not found; skipping analyze.py"
fi
