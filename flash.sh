#! /bin/bash
# Program, verify and reset. Usage: flash.sh [file.elf] (default: build output)

DIR="${BASH_SOURCE%/*}"
ELF="${1:-${DIR}/build/src/picow_ds4.elf}"
[[ -f "$ELF" ]] || { echo "error: $ELF not found (build first: scripts/build.sh)" >&2; exit 1; }

"${DIR}/openocd.sh" -c "program ${ELF} verify reset exit"
