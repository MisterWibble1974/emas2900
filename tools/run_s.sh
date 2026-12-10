#!/bin/bash
# Run the S-series EMAS system (build/system-s, made by tools/build_s.sh) and type commands at it.
#   tools/run_s.sh [steps] [command-file]     with no command file the operator's input is this terminal
# A copy of the disc and of the tapes is used, so every run starts from the same state.  Terminals: tools/wsc.py 2901.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
B="$ROOT/build/emas-s"; S="$ROOT/build/system-s"
STEPS="${1:-3000000000}"; OPS="${2:-}"
[ -f "$S/vol.st" ] || { echo "run_s: no $S/vol.st -- run tools/build_s.sh first" >&2; exit 1; }
[ -n "$OPS" ] && OPS="$(cd "$(dirname "$OPS")" && pwd)/$(basename "$OPS")"
cp "$S/vol.st" "$S/vol.img"; cp "$S/utape.bak" "$S/utape.tap"; cp "$S/utape2.bak" "$S/utape2.tap"; cp "$B/tape.bak" "$B/tape.tap" 2>/dev/null || true
cd "$B"
sed '/^input = /d' emas-s.conf > emas-s.run.conf
if [ -n "$OPS" ]; then sed -i "s|^type = terminal\$|&\ninput = $OPS|" emas-s.run.conf; else sed -i "s|^type = terminal\$|&\ninput = stdin|" emas-s.run.conf; fi
export VME_MT_SWAP="0=$S/utape.tap,1=$S/utape2.tap"
exec "$ROOT/emulator/vme" --config emas-s.run.conf --psd93 --run emas-s-cfg.img.hex "$STEPS" 0
