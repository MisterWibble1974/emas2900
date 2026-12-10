#!/bin/bash
# Build EMAS2 (CHOPSUPE, P-series) and link it into a bootable image, emas.img.
#
#   ./compile.sh
#
# Pipeline:
#   1. compile each CHOPSUPE module with the imp8004 compiler port (x86 build),
#      using the same header concatenation as makepchop.txt;
#   2. assemble dboot22s.asm with asm2900 -- this is the boot loader;
#   3. link the object modules and run the rebuilt CHOPFIX (tools/chopfix.py),
#      which writes the PSD 9.3 image dboot22s activates.
#
# Output: emas.img (binary memory image) and emas.img.hex (same words, for
# vme --run).  Run it with ./run.sh.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
VME="$ROOT/emulator"
SRC="$("$ROOT/tools/srcpatch.sh" emas2/emas2/chopsupe chopsupe)"
BUILD="$ROOT/build/emas-s"
OBJS="$BUILD/objs"

# The 1984 imp8004 compiler, built as an x86 host program by
# $VME/EMAS/scripts/imp8004-x86.sh.  Set IMP8004_X86_DIR/IMP8004_X86 to reuse
# a build outside this project.
X86_DIR="${IMP8004_X86_DIR:-$ROOT/build/work/x86chop}"
IMP8004="${IMP8004_X86:-$X86_DIR/imp8004}"
CHOPFIX="$ROOT/tools/chopfix.py"

fail=0
note() { printf '%s\n' "$*"; }
die() { printf 'compile.sh: %s\n' "$*" >&2; exit 1; }

[ -d "$SRC" ] || die "EMAS source tree not found at $SRC"
[ -x "$IMP8004" ] || die "imp8004 compiler not found at $IMP8004
  build it with tools/build_system.sh, or: IMP8004_CHOP=1 IMP8004_X86_DIR=$X86_DIR tools/imp8004-x86.sh <any.imp>"
[ -f "$CHOPFIX" ] || die "chopfix not found at $CHOPFIX"

mkdir -p "$OBJS"

# Compile one module: headers first, then the module, with the source-reader
# terminators the compiler needs.  %ENDOFFILE would stop the reader at the end
# of the first header, and the ^Z/CR bytes are tape artefacts.
compile_module() {
  local name="$1"; shift
  local src="$BUILD/$name.src.imp"
  local obj="$OBJS/$name.obj"
  local log="$BUILD/$name.log"
  : > "$src"
  # %ENDOFFILE ends the reader, so only the last file of a concatenation keeps
  # it; the terminators appended below are then never read.
  local n=$# i=0 f
  for f in "$@"; do
    i=$((i + 1))
    if [ "$i" -lt "$n" ]; then
      tr -d '\032\r' < "$f" | grep -v '^%ENDOFFILE' >> "$src"
    else
      tr -d '\032\r' < "$f" >> "$src"
    fi
  done
  ( cat "$src"; printf '\n%%END\n%%ENDOFPROGRAM\n' ) |
    "$IMP8004" "$obj" > "$log" 2>&1
  local rc=$?
  local faults
  faults="$(grep -c -E '^\*[ 0-9]' "$log" || true)"
  if [ "$rc" -ne 0 ] || [ ! -s "$obj" ] || [ "$faults" != "0" ]; then
    note "FAIL compile $name (rc=$rc, faults=$faults)"
    grep -E '^\*[ 0-9]' "$log" | head -3 || true
    fail=1
    return
  fi
  note "compiled $name ($(stat -c %s "$obj") bytes)"
}

# chop22bs.imp (the tape copy) carries its own %CONSTINTEGER SSERIES=NO on line 5, which would redefine the
# option chopts.imp sets; the S build drops that line.
python3 - "$SRC/chop22bs.imp" "$BUILD/chop22bs.s.imp" <<'PY'
import sys
t = open(sys.argv[1], encoding='latin1').read()
t = t.replace('%CONSTINTEGER SSERIES=NO\n', '', 1)
# commit c489d5f sized the comms segment from SFCK/SFCA, which only a P series declares.
old = "      %IF SFCK>0 %THEN %START\n      COM SEG SIZE=COM SEG SIZE+(INTEGER(SFCA)+1)*4\n      COM SEG SIZE=(COM SEG SIZE+31)&(-32)\n      %FINISH\n"
new = "      %IF SSERIES=NO %START\n" + old + "      %FINISH\n"
assert old in t.replace('\r\n', '\n')
t = t.replace('\r\n', '\n').replace(old, new, 1)
# The same commit's size sum leaves out the S series' own tables (the earlier J formula above it has them).
old2 = "      %IF SSERIES=NO %THEN COM SEG SIZE=COM SEG SIZE+NDISCS*DDTSIZE\n"
assert old2 in t
t = t.replace(old2, old2 + "      %IF SSERIES=YES %THEN COM SEG SIZE=COM SEG SIZE+(DCU TAB SIZE+31)&(-32)+CONF LENGTH+DCU2HWNL\n", 1)
open(sys.argv[2], 'w', encoding='latin1').write(t)
PY
compile_module chop22bs  "$SRC/chopts.imp"   "$BUILD/chop22bs.s.imp"
compile_module grope22s  "$SRC/chopts.imp"   "$SRC/grope22s.imp"
compile_module disc23s   "$SRC/chopts.imp"   "$SRC/disc23s.imp"
compile_module form17s   "$SRC/chopts.imp"   "$SRC/form17s.imp"
compile_module choper36s "$SRC/chopts.imp"   "$SRC/choper36s.imp"
compile_module mindiags  "$SRC/mindiags.imp"
compile_module tape80s   "$SRC/ctopt66.imp"  "$SRC/tape80s.imp"
compile_module gdc03s    "$SRC/ctopt66.imp"  "$SRC/gdc03s.imp"

[ "$fail" -eq 0 ] || die "one or more modules failed to compile"

# dboot22s.asm is the boot loader.  asm2900 refuses the LNB/XNB operands its
# descriptor fixups use, so it is assembled with the emulator's own assembler
# (emas_asm.py) and written out as a flat big-endian image.
EMAS_ASM="${EMAS_ASM:-$VME/tools/emas_asm.py}"
[ -f "$EMAS_ASM" ] || die "EMAS assembler not found at $EMAS_ASM"
# dboot22s's second move (LD X'18017000'/X'F000') copies only X'17000'
# bytes, so it ends at X'26000' -- 0x800 short of the GLA at X'26800'.  The
# result was that the GLA (and the top of the code) never landed in store:
# the LXN at 80B03B10 read the host-loaded image bytes instead of the GLA and
# loaded XNB with rubbish, and the LSS after it page-faulted.  Extending the
# move to X'1F000' covers the GLA and the UST that follows it.
note "assembling dboot22s.asm (GLA copy length X'1F000')"
sed "s/X'18017000'/X'1801F000'/" "$SRC/dboot22s.asm" > "$BUILD/dboot22s.asm"
python3 - "$EMAS_ASM" "$BUILD/dboot22s.asm" "$BUILD/dboot22s.bin" <<'PY'
import importlib.util, sys
spec = importlib.util.spec_from_file_location('emas_asm', sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
img, syms, diag, equs = mod.assemble(sys.argv[2])
errors = [d for d in diag if 'extent' not in d[1]]
for d in errors[:5]:
    print('%s:%s: %s' % (sys.argv[2], d[0], d[1]), file=sys.stderr)
if errors:
    sys.exit(1)
buf = bytearray(max(a + img.width[a] for a in img))
for a in img:
    buf[a:a + img.width[a]] = int(img[a]).to_bytes(img.width[a], 'big')
open(sys.argv[3], 'wb').write(buf)
PY
[ -s "$BUILD/dboot22s.bin" ] || die "dboot22s.asm did not assemble"
note "assembled dboot22s ($(stat -c %s "$BUILD/dboot22s.bin") bytes)"

note "linking and fixing CHOPSUPE into emas.img"
CHOPFIX_ORDER="chop22bs grope22s disc23s form17s choper36s mindiags tape80s gdc03s" python3 "$CHOPFIX" "$OBJS" "$BUILD/dboot22s.bin" "$ROOT/build/emas-s/emas-s.img" || die "CHOPFIX failed"

[ -s "$ROOT/build/emas-s/emas-s.img" ] || die "emas.img was not created"
note "wrote emas.img ($(stat -c %s "$ROOT/build/emas-s/emas-s.img") bytes)"

# The S-series run configuration (tools/emas-s.conf: an SCU1 2956 with a 4 MB store and the OCP on SCU port 3) and the
# configuration table S-series CHOPSUPE expects from its bootstrap (tools/make_sconfig.py).
sed "s#^file = vol.img#file = ${S_DISC:-$ROOT/build/system-s/vol.img}#" "$ROOT/tools/emas-s.conf" > "$ROOT/build/emas-s/emas-s.conf"
python3 "$ROOT/tools/make_sconfig.py" "$ROOT/build/emas-s/emas-s.conf" "$ROOT/build/emas-s/emas-s.img" \
    "$ROOT/build/emas-s/emas-s-cfg.img" "$ROOT/build/emas-s/emas-s-cfg.img.hex"
note "run: vme --config build/emas-s/emas-s.conf --psd93 --run build/emas-s/emas-s-cfg.img.hex 60000000 0"
