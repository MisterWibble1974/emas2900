#!/bin/bash
# Build the whole EMAS system from source and make a formatted system disc.  See BUILD.md.
#
#   tools/build_system.sh [outdir]        default: build/system
#
# Builds the emulator (emulator/) and the host compiler (compiler/) if need be.  Writes outdir/{vol.img,ipl.hex,emas.conf};
# vol.img is formatted and holds every program.  Intermediate files go under build/work.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
VME_DIR="$ROOT/emulator"
OUT="$(mkdir -p "${1:-$ROOT/build/system}" && cd "${1:-$ROOT/build/system}" && pwd)"
W="$ROOT/build/work"
LOG="$OUT/log"
mkdir -p "$W" "$LOG"
cd "$ROOT"

step() { echo "== $*"; }
die()  { echo "build_system: $*" >&2; exit 1; }
run()  { local name="$1"; shift; "$@" > "$LOG/$name.log" 2>&1 || die "$name failed, see $LOG/$name.log"; }


step "1/7 emulator and host compiler"
run emulator make -C "$VME_DIR"
run imp80c make -C "$ROOT/compiler"

step "2/7 boot loader (CHOPSUPE)"
if [ ! -x "$W/x86chop/imp8004" ]; then      # its own build of the compiler
    printf '%%BEGIN\n%%END\n%%ENDOFPROGRAM\n' > "$W/probe.imp"
    IMP8004_CHOP=1 IMP8004_X86_DIR="$W/x86chop" tools/imp8004-x86.sh "$W/probe.imp" "$W/probe.obj" \
        > "$LOG/x86chop.log" 2>&1 || true       # the empty probe program reports a fault; only the binary matters
    [ -x "$W/x86chop/imp8004" ] || die "could not build the CHOPSUPE compiler, see $LOG/x86chop.log"
fi
run chopsupe env IMP8004_X86_DIR="$W/x86chop" tools/build_boot.sh
cp "$W/emas.img.hex" "$OUT/ipl.hex"

step "3/7 supervisor (also builds the compiler the first time)"
run supervisor tools/build_supervisor.sh "$W/sup/build"
run supfix python3 tools/supfix.py "$W/sup/build" "$OUT/sup.bin"

step "4/7 Director"
run director tools/build_director.sh "$W/dir/build"
run dirfix python3 tools/dirfix.py "$W/dir/build" "$OUT/director.bin"

step "5/7 executive processes and subsystem"
run volums tools/build_exec.sh volums emas2/volumes vols20r
run spoolcfg python3 tools/spoolcfg.py "$W/exec/spoolr-cfg-src"
run spoolr tools/build_exec.sh spoolr-cfg "$W/exec/spoolr-cfg-src" start sp conf iocp ndiag spoolcfg
run ftcfg python3 tools/ftcfg.py "$W/exec/ftrans-cfg-src"
run ftrans tools/build_exec.sh ftrans-cfg "$W/exec/ftrans-cfg-src" ftstart ft12s ftconf ftiocp ftndiag ftcfg
run mailcfg python3 tools/mailcfg.py "$W/exec/mailer-cfg-src"
run mailer tools/build_exec.sh mailer-cfg "$W/exec/mailer-cfg-src" ssinit15 iocp8 mailer6a ndiag2 mailcfg ftcfg
run subsystem tools/build_ss.sh

step "6/7 format a new disc (boots EMAS once)"
rm -rf "$OUT/format" && mkdir -p "$OUT/format"
cp tools/emas.conf "$OUT/emas.conf"
cp "$OUT/emas.conf" "$OUT/ipl.hex" "$OUT/format/"
python3 tools/make_disc.py "$OUT/format/vol.img" "$OUT/sup.bin" "$OUT/director.bin" >/dev/null
printf 'D/CLEARFSYS 1\nD/EMPTYDVM\nD/DAY\n' > "$OUT/format/ops.txt"
sed -i 's/^type = terminal$/&\ninput = ops.txt/; /^listen = /d' "$OUT/format/emas.conf"   # no terminals while formatting
( cd "$OUT/format" && "$VME_DIR/vme" --config emas.conf --psd93 --run ipl.hex 900000000 0 > console.txt 2>&1 ) \
    || true             # vme exits 1 when it reaches its step limit; the check is what the console says
grep -a -q 'cleared OK' "$OUT/format/console.txt" || die "D/CLEARFSYS did not report 'cleared OK'"

step "7/7 date stamp and programs"
cp "$OUT/format/vol.img" "$OUT/vol.img"
python3 tools/mktape.py TAPE01 "$OUT/tape.tap"
python3 tools/mktape.py TAPE02 "$OUT/tape2.tap"
: > "$OUT/cards.txt"                  # an empty card hopper
python3 tools/stamp_disc.py "$OUT/vol.img" 23/11/86 0x800 >/dev/null
put() { dd if="$1" of="$OUT/vol.img" bs=4096 seek="$2" conv=notrunc status=none; }      # disc sites
put "$W/exec/volums/volums.bin"                 768    # X'300' VOLUMS
put "$W/exec/mailer-cfg/mailer-cfg.bin"  832    # X'340' MAILER
put "$W/exec/subsys/subsys.bin"          896    # X'380' the Edinburgh Subsystem (up to three sites)
put "$W/exec/spoolr-cfg/spoolr-cfg.bin" 1152    # X'480' SPOOLR
put "$W/exec/ftrans-cfg/ftrans-cfg.bin" 1216    # X'4C0' FTRANS
[ -s "$W/exec/volums/volums.bin" ] || die "no VOLUMS image"
echo "build_system: done -- $OUT/vol.img.  Run it with tools/run_system.sh"
