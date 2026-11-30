#!/bin/bash
# Compile the five Director units (director/{cw,dw,pw,uw,xw}.txt) with the hosted imp8004.
#   tools/build_director.sh [outdir]
# %INCLUDE "PD22S_NAME" is expanded to director/name.imp (the tape member prefix PD22S_ is the file's directory).
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/emas2/emas2/director"
OUT="${1:-$ROOT/build/work/dir/build}"
EXE="${IMP8004_DIR_EXE:-$ROOT/build/work/sup/x86/imp8004}"
mkdir -p "$OUT"
[ -x "$EXE" ] || { echo "build_director: no compiler at $EXE (run tools/build_supervisor.sh first)" >&2; exit 1; }
fail=0
for pair in conny:b01conn directy:b02direct dapy:b12dap usery:b03user xopy:c04xop; do
  obj="${pair%%:*}"; main="${pair##*:}"
  src="$OUT/$main.src.imp"
  python3 - "$SRC" "$main" "$src" <<'PY'
import re, sys, os
src, main, out = sys.argv[1:4]
def expand(name, depth=0):
    p = os.path.join(src, name.lower() + '.imp')
    txt = open(p, 'rb').read().replace(b'\x1a', b'').replace(b'\r', b'').decode('latin1')
    lines = []
    for line in txt.split('\n'):
        m = re.match(r'\s*%include\s+"PD22S_(\w+)"', line, re.I)
        if m:
            lines.extend(expand(m.group(1), depth + 1))
        elif re.match(r'\s*%endoffile', line, re.I):
            if depth == 0: continue
        else:
            lines.append(line)
    return lines
def strip_curlies(line):
    # {...} comments (the message tables are annotated {.10}); the hosted compiler reads {.10} as a constant
    o = []; q = False; d = 0
    for ch in line:
        if ch == '"' and d == 0: q = not q
        if not q and ch == '{': d += 1; continue
        if not q and ch == '}' and d: d -= 1; continue
        if d == 0: o.append(ch)
    return ''.join(o)
lines = [strip_curlies(l) for l in expand(main)]
text = '\n'.join(lines) + '\n'
if main == 'c04xop':
    # The hosted compiler faults ("Invalid constant initialising") on a %CONSTSTRING(39)%ARRAY once the table is a
    # few dozen bytes long, so the message table becomes one constant per message and a function that picks it.
    m = re.search(r'%CONSTSTRING\(39\)%ARRAY MESSAGE\(0:TOPMESSAGE\) =\s*%C\n(.*?)\n(?=%OWNSTRING)', text, re.S)
    items = re.findall(r'"((?:[^"]|"")*)"', m.group(1))
    decl = ''.join('%%CONSTSTRING(39) MSGC%d = "%s"\n' % (i, t) for i, t in enumerate(items))
    fn = '%STRING(39)%FN MESSAGE(%INTEGER N)\n%SWITCH SW(0:' + str(len(items) - 1) + ')\n->SW(N)\n'
    fn += ''.join('SW(%d): %%RESULT = MSGC%d\n' % (i, i) for i in range(len(items))) + '%END\n'
    text = text[:m.start()] + decl + fn + text[m.end():]
    text = text.replace('MESSAGE(N)', 'MESSAGE(N)')
if main == 'b02direct':
    # A site-loaded base file may run on into a third segment (the Subsystem, with its compiler, X'380'-X'43F'; the
    # original connects two).  #BGLA follows whatever was connected, as BGLASEG = BASEFILESEG + GAP.
    old = re.search(r'(\n( *)J = DISCSEG CONNECT\(DIRDISC, SITE \+ X\'40\', WKSEG, [^\n]*\n *FAIL\(S, J\) %UNLESS J = 0\n)', text)
    new = old.group(1) + '''      %IF H_NEXTFREEBYTE > X'80000' %START
         WKSEG = WKSEG + 1
         GAP = GAP + 1
         J = DISCSEG CONNECT(DIRDISC, SITE + X'80', WKSEG, X'100' ! SSACR, 64,  K)
         FAIL(S, J) %UNLESS J = 0
      %FINISH
'''
    text = text[:old.start()] + new + text[old.end():]
open(out, 'w').write(text)
PY
  ( cat "$src"; printf '\n%%ENDOFPROGRAM\n' ) | "$EXE" "$OUT/$obj.obj" > "$OUT/$obj.log" 2>&1
  rc=$?
  faults="$(grep -a -c -E '^\*[ 0-9]' "$OUT/$obj.log" || true)"
  if [ "$rc" -ne 0 ] || [ ! -s "$OUT/$obj.obj" ] || [ "$faults" != "0" ]; then
    echo "FAIL $obj (rc=$rc, faults=$faults)"; grep -a -E '^\*[ 0-9]' "$OUT/$obj.log" | head -4; fail=1
  else echo "compiled $obj ($(stat -c %s "$OUT/$obj.obj") bytes)"; fi
done
exit $fail
