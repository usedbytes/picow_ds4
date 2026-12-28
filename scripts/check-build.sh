#!/usr/bin/env bash
# Clean, from-scratch build check (also what CI runs).
#
# Builds each combination of CONTROL_SOURCES and BUILD_TYPES in a fresh
# temporary directory with -Wall -Wextra -Werror on the project's own
# sources, then checks the outputs exist and the image fits in flash.
#
# Environment:
#   PICO_SDK_PATH    see scripts/build.sh
#   BUILD_TYPES      default: "Debug RelWithDebInfo"
#   CONTROL_SOURCES  default: "DS4 SBUS"
#   KEEP=1           keep the temporary build directories
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_TYPES="${BUILD_TYPES:-Debug RelWithDebInfo}"
CONTROL_SOURCES="${CONTROL_SOURCES:-DS4 SBUS}"
FLASH_BYTES=$((2 * 1024 * 1024))   # Pico W: 2 MiB QSPI flash

TMP="$(mktemp -d -t picow_ds4-check.XXXXXX)"
if [[ "${KEEP:-0}" != 1 ]]; then
	trap 'rm -rf "$TMP"' EXIT
fi

fail=0
for source in $CONTROL_SOURCES; do
	for type in $BUILD_TYPES; do
		dir="$TMP/$source-$type"
		log="$TMP/$source-$type.log"
		echo "==== $source $type"
		if ! BUILD_DIR="$dir" BUILD_TYPE="$type" "$ROOT/scripts/build.sh" -DCONTROL_SOURCE="$source" -DPICOW_DS4_WERROR=ON >"$log" 2>&1; then
			echo "FAIL: $source $type build failed, last lines of $log:"
			tail -n 40 "$log"
			fail=1
			continue
		fi
		read -r text data _ < <(arm-none-eabi-size "$dir/src/picow_ds4.elf" | tail -n 1)
		used=$((text + data))
		printf '  flash: %d / %d bytes (%d%%)\n' "$used" "$FLASH_BYTES" $((used * 100 / FLASH_BYTES))
		if [[ "$used" -gt "$FLASH_BYTES" ]]; then
			echo "FAIL: $source $type image does not fit in flash"
			fail=1
			continue
		fi
		echo "  OK"
	done
done

[[ "${KEEP:-0}" == 1 ]] && echo "build dirs kept in $TMP"
exit "$fail"
