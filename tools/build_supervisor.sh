#!/bin/bash
# Compile the ten EMAS supervisor modules (makechkd.txt) with the hosted imp8004.
#
#   tools/build_supervisor.sh [outdir]
#
# Each module is `ctopt + module` (ndiag07s has no ctopt), exactly as the OBEY
# file builds them.  The compiler is imp8004 built for x86 with the parameter
# bits the supervisor needs (IMP80_PARMBITS=0x1000A: free format, stack, nolist),
# so it is built into its own directory, separate from the CHOPSUPE one.
set -uo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$("$ROOT/tools/srcpatch.sh" emas2/emas2/supervisor supervisor)"
OUT="${1:-$ROOT/build/work/sup/build}"
CDIR="${IMP8004_SUP_DIR:-$ROOT/build/work/sup/x86}"
EXE="$CDIR/imp8004"
mkdir -p "$OUT"

if [ ! -x "$EXE" ]; then
  probe="$OUT/probe.imp"
  printf '%%BEGIN\n%%END\n%%ENDOFPROGRAM\n' > "$probe"
  IMP80_PARMBITS=0x1000A IMP8004_X86_DIR="$CDIR" \
    "$ROOT/tools/imp8004-x86.sh" "$probe" "$OUT/probe.obj" >/dev/null 2>&1
  [ -x "$EXE" ] || { echo "build_supervisor: could not build $EXE" >&2; exit 1; }
fi

MODULES="sup29gs com40s print11s oper38s enter18s gdc03s ndiag07s comms61s fast46s tape80s"
fail=0
for name in $MODULES; do
  src="$OUT/$name.src.imp"
  : > "$src"
  if [ "$name" != "ndiag07s" ]; then
    # the card reader driver is left out of the distributed options
    tr -d '\032\r' < "$SRC/ctopt.imp" | grep -v '^%ENDOFFILE' |
        sed -e 's/^%CONSTINTEGER CRFITTED=NO;/%CONSTINTEGER CRFITTED=YES;/' \
            -e "s/^%CONSTINTEGER SSERIES=NO;/%CONSTINTEGER SSERIES=${SSERIES:-NO};/" >> "$src"
  fi
  tr -d '\032\r' < "$SRC/$name.imp" >> "$src"
  ( cat "$src"; printf '\n%%END\n%%ENDOFPROGRAM\n' ) | "$EXE" "$OUT/$name.obj" > "$OUT/$name.log" 2>&1
  rc=$?
  faults="$(grep -c -E '^\*[ 0-9]' "$OUT/$name.log" || true)"
  if [ "$rc" -ne 0 ] || [ ! -s "$OUT/$name.obj" ] || [ "$faults" != "0" ]; then
    echo "FAIL $name (rc=$rc, faults=$faults)"; grep -E '^\*[ 0-9]' "$OUT/$name.log" | head -3
    fail=1
  else
    echo "compiled $name ($(stat -c %s "$OUT/$name.obj") bytes)"
  fi
done
exit $fail
