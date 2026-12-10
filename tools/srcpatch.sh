#!/bin/bash
# srcpatch.sh <source dir under the project root> <patch name>
# The EMAS sources in emas2/ are never changed.  A few of them need small fixes to build and run on the emulator; those are kept as
# patches/<name>.patch.  This copies the source directory to build/src/<name>, applies the patch there, and prints the copy's path.
# The patch is applied again only when it or the sources are newer than the copy.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/$1"; NAME="$2"; PATCH="$ROOT/patches/$NAME.patch"; OUT="$ROOT/build/src/$NAME"
[ -d "$SRC" ] || { echo "srcpatch: no directory $SRC" >&2; exit 1; }
[ -f "$PATCH" ] || { echo "srcpatch: no patch $PATCH" >&2; exit 1; }
if [ ! -f "$OUT/.patched" ] || [ "$PATCH" -nt "$OUT/.patched" ] || [ -n "$(find "$SRC" -newer "$OUT/.patched" -print -quit)" ]; then
    rm -rf "$OUT"; mkdir -p "$OUT"
    cp -a "$SRC/." "$OUT/"
    ( cd "$OUT" && patch -p1 -s < "$PATCH" ) >&2
    touch "$OUT/.patched"
fi
echo "$OUT"
