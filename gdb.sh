#! /bin/bash
# Usage: gdb.sh [file.elf] (default: build output). Needs openocd.sh running.

DIR="${BASH_SOURCE%/*}"
ELF="${1:-${DIR}/build/src/picow_ds4.elf}"

GDB="$(command -v arm-none-eabi-gdb || command -v gdb-multiarch)"
[[ -n "$GDB" ]] || { echo "error: neither arm-none-eabi-gdb nor gdb-multiarch found" >&2; exit 1; }

"$GDB" -x "${DIR}/cmds.gdb" "${ELF}"
