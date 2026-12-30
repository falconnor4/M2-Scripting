#!/bin/sh
# Usage: build.sh /path/to/magic-lantern-source [make arguments]
# Use the source your installed build was made from: modules share structures
# with the ML core, so one built from another tree may misbehave or crash.
set -e
[ -d "$1/modules" ] || { echo "Usage: $0 /path/to/magic-lantern-source"; exit 1; }
here=$(cd "$(dirname "$0")" && pwd)
dst="$1/modules/pixshift"; shift
mkdir -p "$dst"
cp "$here"/pixshift/* "$dst"/
make -C "$dst" "$@"
mkdir -p "$here/out"
find "$dst" -name pixshift.mo -exec cp {} "$here/out/" \;
ls -l "$here/out/pixshift.mo"
