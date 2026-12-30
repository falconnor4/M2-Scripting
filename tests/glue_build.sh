#!/bin/sh
# usage: glue_build.sh output compiler args...
set -e
cd "$(dirname "$0")"; out=$1; shift
inc=$(mktemp -d); trap 'rm -rf "$inc"' EXIT
for h in module dryos bmp menu config property raw shoot lens focus fps beep powersave fileprefix; do echo '#include "mock.h"' > "$inc/$h.h"; done
"$@" -std=gnu99 -I"$inc" -I. -I../pixshift -o "$out" test_glue.c hw_jpeg.c ../pixshift/burst.c ../pixshift/ps_core.c ../pixshift/ps_jpeg.c ../pixshift/ps_cr2.c ../pixshift/ps_tiles.c
