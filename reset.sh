#! /bin/bash

DIR="${BASH_SOURCE%/*}"

"${DIR}/openocd.sh" -c "init; reset; exit"
