#!/bin/bash
# Build the Edinburgh Subsystem image for disc site X'380' (page 896, up to 192 pages, three segments), from emas2/emas2/subsystem.
#   tools/build_ss.sh          output: build/work/exec/subsys/subsys.bin
# tools/ssexecldr.imp stands in for ssld09s, tools/execfix.py with sspd.py for link.txt and MAKEBASEFILE.
# link.txt asks for ksetmode25; the tape has 24.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
EXE="$ROOT/build/work/sup/x86/imp8004"
SRC="$ROOT/emas2/emas2/subsystem"
[ -x "$EXE" ] || { echo "build_ss: run tools/build_supervisor.sh first (no $EXE)" >&2; exit 1; }
OUT="$ROOT/build/work/exec/subsys"
mkdir -p "$OUT"; cd "$OUT"

compile() {   # <label> <source file>
    python3 - "$2" "$SRC/ssownf.imp" "$1.src.imp" <<'P'
import re, sys
rd = lambda p: open(p, 'rb').read().replace(b'\r', b'').replace(b'\x1a', b'')
inc = re.sub(rb'(?im)^%endoffile.*$', b'', rd(sys.argv[2])).rstrip()
s = re.sub(rb'(?im)^%include *"[^"]*SSOWNF".*$', lambda m: inc, rd(sys.argv[1]))
# The loader's base directory is hard-wired as SUBSYS.SYSTEM_BASEDIR, a file this disc does not have; use the empty
# directory sspd.py puts in the basefile.
s = re.sub(rb'%CONSTSTRING\(2[13]\) *BASEDIR *= *"SUBSYS\.SYSTEM_BASEDIR"', b'%CONSTSTRING(23) BASEDIR = "S#DISC.SITEX380_SYSDIR"', s)
open(sys.argv[3], 'wb').write(s.rstrip(b'\n') + b'\n')
P
    python3 "$ROOT/tools/imp9rec.py" "$1.src.imp"
    rm -f "$1.obj"
    if ! "$EXE" "$1.obj" < "$1.src.imp" > "$1.log" 2>&1 || [ ! -s "$1.obj" ] || grep -qE '^\*[ 0-9]' "$1.log"; then
        echo "FAIL $1"; grep -E '^\*[ 0-9]|FAULT' "$1.log" | head -10; exit 1
    fi
}

compile execldr "$ROOT/tools/ssexecldr.imp"
objs=(execldr.obj)
for m in total0302ls load44cs seprtn14s fileop401s cli33s macr32s fdiag15s sstrace03s system/ksetmode24s; do
    n="$(basename "$m")"; compile "$n" "$SRC/$m.imp"; objs+=("$n.obj")
done
# TRANSFERS (DOCUMENTS with no queue calls it) came from the system library on a real system; link it in here.
compile transfer "$ROOT/emas2/ftrans/transfer.imp"
objs+=(transfer.obj)
# Likewise the editors EDIT (with LOOK, RECALL) and ECCE (with SHOW, RECAP), and the profile routines ECCE needs.
for m in system/edit34s system/ecce62jms system/profile/profile; do
    n="$(basename "$m")"; compile "$n" "$SRC/$m.imp"; objs+=("$n.obj")
done
# The IMP mathematical routines compiled programs call (SQRT is S#ISQRT, and so on).
compile airout02s "$SRC/system/airout02s.imp"
objs+=(airout02s.obj)
# The IMP80 compiler (command IMP80 loads entry ICL9CEZIMP80) and the object file writer it uses.
compile lput63s "$SRC/system/lput63s.imp"
objs+=(lput63s.obj)
python3 "$ROOT/tools/imp80src.py" "$ROOT/emas2/emas2/compilers/imp80/imp8004.imp" imp8004.src.imp
rm -f imp8004.obj
if ! "$EXE" imp8004.obj < imp8004.src.imp > imp8004.log 2>&1 || [ ! -s imp8004.obj ] || grep -qE '^\*[ 0-9]' imp8004.log; then
    echo "FAIL imp8004"; grep -E '^\*[ 0-9]|FAULT' imp8004.log | head -10; exit 1
fi
objs+=(imp8004.obj)
# Magnetic tape: DEFINEMT, OPENMT, READMT, WRITEMT and the rest (and S#MAGIO, S#NEWMTFILEOP).
# Its diagnostic lines are marked {!?n}, for stripping out; left in, they trace and prompt on every file opened.
sed '/^ *{!?[0-9]}/d' "$SRC/system/magsupp06s.imp" > magsupp.imp
compile magsupp06s "$OUT/magsupp.imp"
objs+=(magsupp06s.obj)
# OPENSQ, WRITESQ, READSQ, CLOSESQ: record by record files, which is how a program writes a labelled tape file
# (character output to a tape never returns: nothing empties the stream's buffer).
compile sqdasm19s "$SRC/system/sqdasm19s.imp"
objs+=(sqdasm19s.obj)
# The mail user interface (commands MAIL, COMPOSE and the rest); it talks to the MAILER process.
compile mail4cs "$ROOT/emas2/mailer/mail/mail4cs.imp"
objs+=(mail4cs.obj)
python3 "$ROOT/tools/execfix.py" --subsystem "$SRC/link.txt" subsys.bin "${objs[@]}"
