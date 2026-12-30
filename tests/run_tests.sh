#!/bin/sh
# Host tests; also the ARM build and the simulated camera under qemu-arm, if available.
set -e
cd "$(dirname "$0")"
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
SRC="arm_check.c ../pixshift/ps_core.c ../pixshift/ps_jpeg.c"
gcc -O2 -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover -o "$T/host" $SRC
"$T/host" > "$T/host.txt" || { cat "$T/host.txt"; exit 1; }
cat "$T/host.txt"
if command -v arm-none-eabi-gcc >/dev/null && command -v qemu-arm >/dev/null; then
    arm-none-eabi-gcc -Os -march=armv5te -ffast-math -specs=rdimon.specs -o "$T/arm" $SRC
    qemu-arm -cpu arm946 "$T/arm" > "$T/arm.txt" || true
    cmp "$T/host.txt" "$T/arm.txt"
    echo "ARM matches host"
    ./glue_build.sh "$T/glue" arm-none-eabi-gcc -O2 -march=armv5te -ffast-math -specs=rdimon.specs
    qemu-arm -cpu arm946 "$T/glue"
fi
[ "$1" = quick ] || python3 test_core.py
