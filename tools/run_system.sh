#!/bin/bash
# Boot the system built by tools/build_system.sh and type commands at it.  See BUILD.md.
#
#   tools/run_system.sh [-d outdir] [-s steps] [command-file]
#
# command-file: one operator console line each; a line starting '<' answers the prompt of a user process.  Without one
# you type those lines yourself as the machine runs, and stop it with Ctrl-C.  A copy of the disc is used, in outdir/run, so every run
# starts from the freshly built disc.  The full log is outdir/run/console.txt; printer output is run/LP_002.txt.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
VME_DIR="$ROOT/emulator"
OUT="$ROOT/build/system"
STEPS=""
while getopts d:s: o; do case $o in d) OUT="$OPTARG";; s) STEPS="$OPTARG";; *) exit 2;; esac; done
shift $((OPTIND - 1))
[ -s "$OUT/vol.img" ] || { echo "run_system: no $OUT/vol.img -- run tools/build_system.sh" >&2; exit 1; }
[ $# -le 1 ] && { [ $# -eq 0 ] || [ -r "$1" ]; } || { echo "usage: $0 [-d outdir] [-s steps] [command-file]" >&2; exit 2; }
OPS=""
[ $# -eq 1 ] && OPS="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"
rm -rf "$OUT/run" && mkdir -p "$OUT/run"
cp "$OUT/vol.img" "$OUT/ipl.hex" "$OUT/emas.conf" "$OUT/run/"
for t in "$OUT"/*.tap; do [ ! -f "$t" ] || cp "$t" "$OUT/run/"; done
[ ! -f "$OUT/cards.txt" ] || cp "$OUT/cards.txt" "$OUT/run/"
cd "$OUT/run"
# the operator console's input goes in this run's copy of the configuration
set_input() { sed -i "s|^type = terminal$|&\ninput = $1|" emas.conf; }
sed -i '/^input = /d' emas.conf
if [ -n "$OPS" ]; then
    set_input "$OPS"
    STEPS="${STEPS:-1500000000}"
else
    set_input stdin
    STEPS="${STEPS:-1000000000000}"              # in effect no limit: Ctrl-C ends the session
    echo "Booting.  Type once the system has started (about half a minute); Ctrl-C to stop."
fi
"$VME_DIR/vme" --config emas.conf --psd93 --run ipl.hex "$STEPS" 0 2>&1 | tee console.txt |
    python3 "$ROOT/tools/console.py" ||
    true                          # vme exits 1 when it reaches its step limit
