#!/bin/bash
# Build the P-series loader image from source in one run, and leave everything needed to test it:
#   out/<tag>/objs/        compiled module objects
#   out/<tag>/listings/    compiler logs (per module)
#   out/<tag>/manifest.txt source files, header set, compiler settings, module sizes, hashes
#   out/<tag>/image.hex / image_f2.bin   the boot images (via chopfix / mkboot)
# Usage: build_loader_image.sh <tag> [PARMBITS]
#   PARMBITS defaults to 0x1000A (the value this project has used).  It is written to the manifest.
set -uo pipefail
TAG="${1:?usage: $0 <tag> [PARMBITS]}"
PARMBITS="${2:-0x1000A}"
SRC=/home/andy/nr1/emas2/emas2/chopsupe
COMP=/home/andy/vme/emas2/emas2/compilers/imp80/imp8004.imp
X86=/home/andy/nr1/scratch/work/x86ign
OUT=/home/andy/vme/out/$TAG
mkdir -p "$OUT/objs" "$OUT/listings"
export COMPILER=$COMP IMP80_PARMBITS=$PARMBITS IMP8004_X86_DIR=$X86
unset IMP8004_X86
MAN="$OUT/manifest.txt"
{
  echo "tag: $TAG"; echo "built: $(date -u +%FT%TZ)"; echo "parmbits: $PARMBITS"
  echo "compiler: $COMP"; echo "source dir: $SRC"; echo
} > "$MAN"
fail=0
# module, header files (in order), each compiled as one concatenated source
build() {
  local name="$1"; shift
  local cat="$OUT/listings/$name.src.imp"
  # %ENDOFFILE ends the reader, so only the last file of a concatenation may keep it
  local n=$# i=0
  : > "$cat"
  for f in "$@"; do i=$((i+1))
    if [ "$i" -lt "$n" ]; then tr -d '\032\r' < "$f" | grep -v '^%ENDOFFILE' >> "$cat"
    else tr -d '\032\r' < "$f" >> "$cat"; fi
  done
  bash /home/andy/vme/emas2_bootstrap/scripts/imp8004-x86.sh "$cat" "$OUT/objs/$name.obj" < "$cat" > "$OUT/listings/$name.log" 2>&1
  local rc=$?
  local sz=$(stat -c %s "$OUT/objs/$name.obj" 2>/dev/null || echo 0)
  local faults=$(grep -a -c "^\*" "$OUT/listings/$name.log")
  printf "%-10s rc=%s faults=%s obj=%s headers=%s\n" "$name" "$rc" "$faults" "$sz" "$(basename -a "$@" | tr '\n' ' ')" | tee -a "$MAN"
  sha256sum "$@" | sed 's/^/    src /' >> "$MAN"
  if grep -a -q "salvaged" "$OUT/listings/$name.log"; then
    echo "    $name: compiler died (exit 141) and the object was salvaged -- treated as FAILED" | tee -a "$MAN"; fail=1
  fi
  [ "$rc" -eq 0 ] && [ "$sz" -gt 0 ] || fail=1
}
build chop22bs "$SRC/choptp.imp" "$SRC/chop22bs.imp"
build grope22s "$SRC/choptp.imp" "$SRC/grope22s.imp"
build disc23s  "$SRC/choptp.imp" "$SRC/disc23s.imp"
build form17s  "$SRC/choptp.imp" "$SRC/form17s.imp"
build choper36s "$SRC/choptp.imp" "$SRC/choper36s.imp"
build mindiags "$SRC/mindiags.imp"
build tape80s  "$SRC/ctopt60.imp" "$SRC/tape80s.imp"
# gdc03s without the grope22s duplicate: the linker binds the discovery exports to grope22s, and the
# GDC copy is reached only from reconfigure/reinit activities no loader source sends (see memory notes).
build gdc03s   "$SRC/ctopt60.imp" "$SRC/gdc03s.imp"
build gpc40s   "$SRC/ctopt60.imp" "$SRC/gpc40s.imp"
if [ "$fail" -ne 0 ]; then
  echo "BUILD FAILED: see $MAN and $OUT/listings/*.log" | tee -a "$MAN"; exit 1
fi
DBOOT=/home/andy/nr1/scratch/work/dboot/dboot22s.bin
echo "link and image (dboot: $DBOOT):" >> "$MAN"
python3 /home/andy/vme/tools/build_loader_link.py "$OUT/objs" "$OUT" "$DBOOT" 2>&1 | tee -a "$MAN"
if [ "${PIPESTATUS[0]}" -ne 0 ]; then echo "LINK/IMAGE FAILED" | tee -a "$MAN"; exit 1; fi
echo "BUILD OK: image in $OUT (image_f1.hex, image_f2.bin), link map linkmap.txt" | tee -a "$MAN"
