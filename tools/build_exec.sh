#!/bin/bash
# Build an executive process image for a disc site.
#
#   tools/build_exec.sh <name> <srcdir> <module>...
#
# e.g.  tools/build_exec.sh spoolr emas2/spooler start sp conf iocp ndiag
#
# Modules are compiled with the supervisor's hosted imp8004 (see build_supervisor.sh), with %INCLUDE "TARGET" pasted in and old record syntax rewritten (imp9rec.py),
# then linked behind tools/execldr.imp by tools/execfix.py.  Output: build/work/exec/<name>/<name>.bin, which goes on
# the volume at its site page * 4096 (VOLUMS X'300', MAILER X'340', SPOOLR X'480', FTRANS X'4C0').
set -euo pipefail
[ $# -ge 3 ] || { echo "usage: $0 <name> <srcdir> <module>..." >&2; exit 2; }
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
name="$1"; src="$(cd "$2" && pwd)"; shift 2
EXE="$ROOT/build/work/sup/x86/imp8004"
[ -x "$EXE" ] || { echo "build_exec: run tools/build_supervisor.sh first (no $EXE)" >&2; exit 1; }
OUT="$ROOT/build/work/exec/$name"
mkdir -p "$OUT"; cd "$OUT"

compile() {   # <label> <source file>
    python3 - "$1" "$2" "$src" <<'P'
import os, re, sys
label, path, srcdir = sys.argv[1:]
def rd(f):
    return open(f, 'rb').read().replace(b'\r', b'').replace(b'\x1a', b'')
def target(_):
    return re.sub(rb'(?im)^%endoffile.*$', b'', rd(os.path.join(srcdir, 'target.imp'))).rstrip()
s = re.sub(rb'(?im)^%include *"TARGET".*$', target, rd(path))
open(label + '.src.imp', 'wb').write(s.rstrip(b'\n') + b'\n')
P
    python3 "$ROOT/tools/imp9rec.py" "$1.src.imp"      # old-style record declarations (MAILER)
    rm -f "$1.obj"
    if ! "$EXE" "$1.obj" < "$1.src.imp" > "$1.log" 2>&1 || [ ! -s "$1.obj" ] || grep -qE '^\*[ 0-9]' "$1.log"; then
        echo "FAIL $1"; grep -E '^\*[ 0-9]|FAULT' "$1.log" | head -10; exit 1
    fi
    echo "compiled $1: $(grep -m1 '^TOTAL' "$1.log")"
}

compile execldr "$ROOT/tools/execldr.imp"
objs=(execldr.obj)
for m in "$@"; do compile "$m" "$src/$m.imp"; objs+=("$m.obj"); done
python3 "$ROOT/tools/execfix.py" "$name.bin" "${objs[@]}"
