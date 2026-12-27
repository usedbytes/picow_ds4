#!/usr/bin/env bash
# Build and run the host tests (needs only a native C compiler).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TMP="$(mktemp -d -t picow_ds4-test.XXXXXX)"
trap 'rm -rf "$TMP"' EXIT

"${CC:-cc}" -std=c11 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
	-fno-sanitize-recover=all -I"$ROOT/src" -o "$TMP/test_sbus" \
	"$ROOT/tests/test_sbus.c" "$ROOT/src/sbus_frame.c" "$ROOT/src/sbus_link.c"
"$TMP/test_sbus"
