#!/bin/bash
# Build the S-series (SCU1/DCU1) EMAS system: the P-series build's programs on an S-series supervisor and CHOPSUPE.
#   tools/build_s.sh        needs build/system (tools/build_system.sh runs it if absent)
# Writes build/emas-s (CHOPSUPE image and configuration) and build/system-s (formatted vol.st, tapes).  Run it with tools/run_s.sh.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
W="$ROOT/build/work"; P="$ROOT/build/system"; S="$ROOT/build/system-s"; B="$ROOT/build/emas-s"; LOG="$S/log"
mkdir -p "$S" "$B" "$LOG"
step() { echo "== $*"; }
die()  { echo "build_s: $*" >&2; exit 1; }
run()  { local name="$1"; shift; "$@" > "$LOG/$name.log" 2>&1 || die "$name failed, see $LOG/$name.log"; }

[ -f "$P/vol.img" ] || { step "0/4 the P-series system (programs, compiler)"; tools/build_system.sh > "$LOG/p-series.log" 2>&1 || die "build_system failed, see $LOG/p-series.log"; }
export IMP8004_X86_DIR="$W/x86chop"

step "1/4 S-series CHOPSUPE and configuration"
mkdir -p "$S"; S_DISC="$S/vol.img" run compile_s tools/compile_s.sh

step "2/4 S-series supervisor"
SSERIES=YES run supervisor tools/build_supervisor.sh "$W/sup-s/build"
run supfix python3 tools/supfix.py "$W/sup-s/build" "$S/sup.bin"

step "3/4 format a new disc (boots the S machine once)"
python3 tools/make_disc.py "$S/vol.st" "$S/sup.bin" "$P/director.bin" > /dev/null
python3 tools/mktape.py TAPE01 "$S/utape.bak"; python3 tools/mktape.py TAPE02 "$S/utape2.bak"; python3 tools/mktape.py TAPE00 "$B/tape.bak"
printf 'D/CLEARFSYS 1\nD/EMPTYDVM\nD/DAY\n' > "$S/format-ops.txt"
rm -f "$S/format.console"
tools/run_s.sh 100000000000 "$S/format-ops.txt" > "$S/format.console" 2>&1 &
PID=$!
for i in $(seq 1 600); do grep -a -q 'cleared OK' "$S/format.console" 2>/dev/null && break; kill -0 $PID 2>/dev/null || break; sleep 1; done
grep -a -q 'cleared OK' "$S/format.console" || { kill $PID 2>/dev/null; die "D/CLEARFSYS did not report 'cleared OK' (see $S/format.console)"; }
sleep 5; pkill -P $PID 2>/dev/null || true; kill $PID 2>/dev/null || true; wait 2>/dev/null || true
cp "$S/vol.img" "$S/vol.st"

step "4/4 date stamp and programs"
python3 tools/stamp_disc.py "$S/vol.st" 23/11/86 0x800 > /dev/null
put() { dd if="$1" of="$S/vol.st" bs=4096 seek="$2" conv=notrunc status=none; }
put "$W/exec/volums/volums.bin"          768
put "$W/exec/mailer-cfg/mailer-cfg.bin"  832
put "$W/exec/subsys/subsys.bin"          896
put "$W/exec/spoolr-cfg/spoolr-cfg.bin" 1152
put "$W/exec/ftrans-cfg/ftrans-cfg.bin" 1216
echo "build_s: done -- $S/vol.st.  Run it with tools/run_s.sh"
