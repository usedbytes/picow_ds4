#!/usr/bin/env bash
# Configure and build the picow_ds4 firmware.
#
# Usage: scripts/build.sh [extra cmake args...]
#   e.g. scripts/build.sh -DPICOW_DS4_WERROR=ON
#
# Environment:
#   PICO_SDK_PATH  pico-sdk checkout (default: ../pico-sdk next to this repo)
#   BUILD_DIR      build directory (default: <repo>/build)
#   BUILD_TYPE     CMake build type (default: RelWithDebInfo)
#   JOBS           parallel jobs (default: nproc)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$ROOT/build}"
BUILD_TYPE="${BUILD_TYPE:-RelWithDebInfo}"
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 4)}"

die() { echo "error: $*" >&2; exit 1; }

if [[ -z "${PICO_SDK_PATH:-}" ]]; then
	if [[ -d "$ROOT/../pico-sdk" ]]; then
		PICO_SDK_PATH="$(cd "$ROOT/../pico-sdk" && pwd)"
	else
		die "PICO_SDK_PATH is not set and ../pico-sdk does not exist"
	fi
fi
[[ -f "$PICO_SDK_PATH/pico_sdk_init.cmake" ]] || die "PICO_SDK_PATH=$PICO_SDK_PATH is not a pico-sdk checkout"
[[ -f "$PICO_SDK_PATH/lib/cyw43-driver/src/cyw43.h" ]] \
	|| die "pico-sdk submodule lib/cyw43-driver missing: run 'git -C $PICO_SDK_PATH submodule update --init lib/cyw43-driver'"
[[ -f "$ROOT/btstack/src/btstack.h" ]] \
	|| die "btstack submodule missing: run 'git submodule update --init --recursive'"

# pico-sdk 1.5.x builds host tools (pioasm, elf2uf2) whose CMakeLists ask for
# CMake < 3.5, which CMake 4 refuses. This keeps them configuring.
cmake_major="$(cmake --version | sed -n 's/^cmake version \([0-9]*\).*/\1/p')"
if [[ "${cmake_major:-0}" -ge 4 ]]; then
	export CMAKE_POLICY_VERSION_MINIMUM="${CMAKE_POLICY_VERSION_MINIMUM:-3.5}"
fi

sdk_ver="$(git -C "$PICO_SDK_PATH" describe --tags --always 2>/dev/null || echo unknown)"
echo "== pico-sdk: $PICO_SDK_PATH ($sdk_ver)"
echo "== build:    $BUILD_DIR ($BUILD_TYPE)"

cmake -S "$ROOT" -B "$BUILD_DIR" \
	-DPICO_BOARD=pico_w \
	-DPICO_SDK_PATH="$PICO_SDK_PATH" \
	-DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
	-DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
	"$@"
cmake --build "$BUILD_DIR" -j "$JOBS"

ELF="$BUILD_DIR/src/picow_ds4.elf"
UF2="$BUILD_DIR/src/picow_ds4.uf2"
[[ -f "$ELF" && -f "$UF2" ]] || die "build finished but $ELF / $UF2 not found"

arm-none-eabi-size "$ELF"
echo "== OK: $UF2"
