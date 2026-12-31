#!/bin/sh
# Host tests; also the ARM build and the simulated camera under qemu-arm, if available.
set -e
cd "$(dirname "$0")"
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
P=../pixshift
SRC1="arm_check.c $P/ps_core.c $P/ps_jpeg.c"
SRC2="tiles_check.c $P/ps_core.c $P/ps_tiles.c $P/ps_jpeg.c"
for i in 1 2; do
    eval SRC=\$SRC$i
    gcc -O2 -fno-strict-aliasing -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover -o "$T/host$i" $SRC
    "$T/host$i" > "$T/host$i.txt" || { cat "$T/host$i.txt"; exit 1; }
    cat "$T/host$i.txt"
done
if command -v arm-none-eabi-gcc >/dev/null && command -v qemu-arm >/dev/null; then
    for i in 1 2; do
        eval SRC=\$SRC$i
        arm-none-eabi-gcc -Os -fno-strict-aliasing -march=armv5te -ffast-math -specs=rdimon.specs -o "$T/arm" $SRC
        qemu-arm -cpu arm946 "$T/arm" > "$T/arm$i.txt" || true
        cmp "$T/host$i.txt" "$T/arm$i.txt"
    done
    echo "ARM matches host"
    ./glue_build.sh "$T/glue" arm-none-eabi-gcc -O2 -fno-strict-aliasing -march=armv5te -ffast-math -specs=rdimon.specs
    qemu-arm -cpu arm946 "$T/glue"
    python3 test_burst.py "$T/glue"
fi
python3 test_cr2.py
python3 test_jpeg.py
[ "$1" = quick ] || { python3 test_hand.py; python3 test_align.py; python3 test_core.py; }
