#! /bin/bash

DIR="${BASH_SOURCE%/*}"

nohup -- "${DIR}/openocd.sh" &

OPENOCD_PID=$!

# Wait for openocd to start
sleep 1

"${DIR}/gdb.sh" "$@"

# Terminate openocd
pkill -TERM -P ${OPENOCD_PID}
