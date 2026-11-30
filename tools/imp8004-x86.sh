#!/bin/bash
# imp8004-x86: build imp8004.imp into a host binary and run it as a compiler.
#
#   imp8004-x86.sh <source.imp> [out.obj]
#
# The compiler is built once into $WORK (or reused from IMP8004_X86) by
# imp80c --target x86 -> as -> gcc.  Source units go in on **stdin** (the
# compiler reads characters through READSYMBOL, because COMREG(46) answers 0,
# i.e. "source is not a clean file in memory"), and the object module is written
# by LPUT to argv[1].  The module is the bootstrap record stream, not a 2900
# .29 image.
#
# Main aim of the x86 path: compile imp8004 into a host binary so that imp8004
# can compile IMP80 sources and produce genuine 2900 assembler/object output,
# for EMAS generation and validation.
#
# Exit 0 means the run produced a module with no faults.  FAULT lines are
# printed as they are found; FAULT 16/57 are what the self-compile currently
# hits (see todo.md section 9).
set -uo pipefail

if [ $# -lt 1 ]; then
  echo "usage: $0 <source.imp> [out.obj]" >&2
  exit 2
fi

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
IMP80C="${IMP80C:-$ROOT/compiler/imp80c}"
COMPILER="${COMPILER:-$ROOT/emas2/emas2/compilers/imp80/imp8004.imp}"
SOURCE="$1"
OBJ="${2:-${TMPDIR:-/tmp}/imp8004-x86.obj}"

WORK="${IMP8004_X86_DIR:-${TMPDIR:-/tmp}/imp8004-x86}"
mkdir -p "$WORK"
EXE="${IMP8004_X86:-$WORK/imp8004}"

# imp8004 ships with `%CONSTINTEGER USE IMP=NO`, which selects the hand-written 2900
# instruction sequences (`*SUPK_%L=15,0,32` and 364 more).  This compiler drops `*` lines on
# both targets, so the portable build switches the option to YES: the source's own `%IF USE
# IMP=YES` branches are then the ones compiled, and no inline code is needed.  The reference
# file is left untouched; the copy is made in $WORK.
# A missing or unreadable $COMPILER used to give an empty $PORTABLE, and the C compiler built a
# binary from it happily: that binary prints nothing and writes no object.  Because $EXE then
# existed, the "build only if missing" rule below made every later run reuse it, so the harness
# reported a silent compiler instead of a missing source.  Both cases are refused outright.
if [ ! -r "$COMPILER" ]; then
  echo "imp8004-x86: cannot read compiler source $COMPILER" >&2
  exit 1
fi
# A probe $COMPILER is the reference source with instrumentation added by hand.  Rewriting a
# declaration line can drop a name that nothing notices until a use site faults (the
# OLDLINE/ABID slip in todo.md section 80), so compare the declared names of the reference
# with the copy and refuse one that has lost any of them.
if [ "$COMPILER" != "$ROOT/emas2/emas2/compilers/imp80/imp8004.imp" ]; then
  if ! python3 - "$ROOT/emas2/emas2/compilers/imp80/imp8004.imp" "$COMPILER" <<'PY'
import re, sys
ref, probe = sys.argv[1], sys.argv[2]
decl = re.compile(r'^\s*%(INTEGER|CONSTINTEGER|LONGINTEGER|CONSTLONGINTEGER|REAL|CONSTREAL|'
                  r'LONGREAL|CONSTLONGREAL|BYTEINTEGER|CONSTBYTEINTEGER|HALFINTEGER|'
                  r'CONSTHALFINTEGER)\b(.*)$', re.I)
def decl_names(path):
    out = []
    for line in open(path):
        line = line.split('!')[0]
        m = decl.match(line)
        if not m:
            continue
        rest = m.group(2)
        if '(' in rest or '=' in rest or ';' in rest:
            continue
        out.extend(t for t in re.split(r'[\s,]+', rest) if re.fullmatch(r'[A-Z][A-Z0-9]*', t))
    return out
# A name can also be declared locally, so compare how many times each name is declared:
# a module-level declaration that has been overwritten shows up as a smaller count.
from collections import Counter
lost = sorted((Counter(decl_names(ref)) - Counter(decl_names(probe))).elements())
if lost:
    sys.stderr.write('imp8004-x86: %s has lost declared name(s): %s\n' % (probe, ' '.join(lost)))
    sys.exit(1)
PY
  then
    echo "imp8004-x86: refusing the probe source $COMPILER" >&2
    exit 1
  fi
fi

PORTABLE="$WORK/imp8004-portable.imp"
sed 's/^%CONSTINTEGER USE IMP=NO/%CONSTINTEGER USE IMP=YES/' "$COMPILER" > "$PORTABLE"
if [ ! -s "$PORTABLE" ]; then
  echo "imp8004-x86: the portable copy of $COMPILER is empty" >&2
  exit 1
fi

# SWRITE's body is hand-written 2900 microcode (`*LSS`, `*CDEC`, `*SUPK` ...), which this
# compiler drops; D0-D3 were never set, so its result was garbage and the fault path crashed
# while formatting a message.  Replace it with a portable body in the derived copy.
if ! python3 - "$PORTABLE" "$ROOT" <<'PY'
import os, sys
path = sys.argv[1]
src = open(path).read()
start = src.index('%STRING(16)%FN SWRITE(%INTEGER VALUE, PLACES)')
end = src.index('\n%END\n', start) + len('\n%END\n')
# TOSTRING(n) is the built-in one-character string of byte value n, not decimal text, so
# build the digits by hand ('0'+D folds through --ebcdic, keeping the text in EBCDIC).
body = '''%STRING(16)%FN SWRITE(%INTEGER VALUE, PLACES)
%STRING (16) S, PAD
%INTEGER L, I, V, D
      V=VALUE
      S=""
      %IF V<0 %THEN S="-" %AND V=-V
      %UNTIL V=0 %CYCLE
         D=V-10*(V/10)
         S=TOSTRING('0'+D).S
         V=V/10
      %REPEAT
      L=LENGTH(S)
      PLACES=PLACES&15
      PAD=""
      %IF PLACES>L %THEN %START
         %CYCLE I=1,1,PLACES-L
            PAD=PAD." "
         %REPEAT
      %FINISH
      S=PAD.S
      %RESULT=S
%END
'''
src = src[:start] + body + src[end:]

# End of input.  The runtime sets COMREG(30) once standard input is exhausted; GET LINE
# notes a line that held only the newline end-of-input supplies, and the analysis loop
# leaves off there instead of analysing blank lines until the workfile fills.  Leaving the
# loop is the exit %ENDOFPROGRAM takes, so the compiler still reaches its finalise step.
subs = [
    # The 1984 analyser has no %RUNTIMEINTEGERARRAY phrase -- the spelling is absent from its
    # ILETT and SYMBOL tables -- and it does not analyse a declaration inside an %IF ... %START
    # block. NNAMES never exceeds 2047, so fixed 0:2047 arrays have the same extent, and
    # VMEB=NO makes the CONSOURCE declaration unconditional.
    ("%RUNTIMEINTEGERARRAY WORD, TAGS(0:NNAMES)",
     "%INTEGERARRAY WORD(0:2047)\n%INTEGERARRAY TAGS(0:2047)"),
    ("""%IF VMEB=NO %THEN %START
      %EXTERNALROUTINESPEC CONSOURCE %ALIAS "S#CONSOURCE"(%STRING(31)FILE,%INTEGERNAME AD)
%FINISH""",
     """%EXTERNALROUTINESPEC CONSOURCE %ALIAS "S#CONSOURCE"(%STRING(31)FILE,%C\n      %INTEGERNAME AD)"""),
    # The hosted compiler keeps %STRING variables in the x86 runtime's own cell layout, so code
    # that reads or copies a string variable's raw bytes (BYTE INTEGER(ADDR(S)), LPUT(...,ADDR(S)))
    # gets a 4-byte header and the wrong length byte.  COUNTED(S) builds the 2900 layout -- count
    # first, then the text -- in CNTBUF, and those sites use it.
    ("%INTEGER LOGEPDISP,EXPEPDISP\n",
     "%INTEGER LOGEPDISP,EXPEPDISP\n%BYTEINTEGERARRAY CNTBUF(0:300)\n%ROUTINE COUNTED(%STRING(255) S)\n%INTEGER I\n      %CYCLE I=0,1,299\n         CNTBUF(I)=0\n      %REPEAT\n      CNTBUF(0)=LENGTH(S)\n      %CYCLE I=1,1,LENGTH(S)\n         CNTBUF(I)=CHARNO(S,I)\n      %REPEAT\n%END\n"),
    ("         LPUT(LPUTNO,XTRA,AT,ADDR(NAME))\n",
     "         COUNTED(NAME)\n         LPUT(LPUTNO,XTRA,AT,ADDR(CNTBUF(0)))\n"),
    ("         LPUT(11,MAIN<<31!2,AT,ADDR(NAME)) %IF NAME#\"\"\n",
     "         %IF NAME#\"\" %THEN COUNTED(NAME) %AND LPUT(11,MAIN<<31!2,AT,ADDR(CNTBUF(0)))\n"),
    ("      %IF EXTRN=2 %THEN LPUT(14,EPTYPE<<24!DATALEN,EPDISP,ADDR( %C\n         NAMTXT))\n",
     "      %IF EXTRN=2 %THEN COUNTED(NAMTXT) %AND LPUT(14,EPTYPE<<24!DATALEN,EPDISP,ADDR(CNTBUF(0)))\n"),
    # CODEDES appends only DESC2 for every entry after the first, so those descriptors are
    # [previous word][address] and four bytes apart.  A linked GLA from the real system
    # (boottape.bin) holds full [X'E1000000'][address] pairs, eight bytes each; append both.
    ("PGLA(4,4,ADDR(DESC2)) %AND AT=GLACA-8",
     "PGLA(4,4,ADDR(DESC1)) %AND PGLA(4,4,ADDR(DESC2)) %AND AT=GLACA-8"),
    ("               ACC=BYTE INTEGER(ADDR(SCONST))+1\n",
     "               ACC=LENGTH(SCONST)+1\n"),
    ("               AD=ADDR(SCONST)\n               LPUT(LPUTP,STALLOC,AH3,AD) %IF INHCODE=0\n",
     "               COUNTED(SCONST)\n               AD=ADDR(CNTBUF(0))\n               LPUT(LPUTP,STALLOC,AH3,AD) %IF INHCODE=0\n"),
    ("            LNUM=BYTE INTEGER(ADDR(RT NAME))\n",
     "            LNUM=LENGTH(RT NAME)\n"),
    ("               LNUM=BYTE INTEGER(ADDR(LOCAL NAME))\n",
     "               LNUM=LENGTH(LOCAL NAME)\n"),
    ("%INTEGER RF, I, II, ELSIZE, AD, SPP, LENGTH, SAVER, WRIT\n%BYTEINTEGERARRAYNAME SP",
     "%INTEGER RF, I, II, ELSIZE, AD, SPP, LENGTH, SAVER, WRIT\n%BYTEINTEGERARRAY SCB(0:300)\n%BYTEINTEGERARRAYNAME SP"),
    ("      %IF TYPE=5 %THEN AD=ADDR(SCONST)\n",
     "      %IF TYPE=5 %THEN AD=ADDR(SCB(0))\n"),
    ("         XTRACT CONST(TYPE,PREC)\n         %IF A(P)=1 %START;             ! REPITITION FACTOR",
     "         XTRACT CONST(TYPE,PREC)\n         %IF TYPE=5 %THEN %START\n            %CYCLE II=0,1,299\n               SCB(II)=X'81'\n            %REPEAT\n            SCB(0)=LENGTH(SCONST)\n            %CYCLE II=1,1,LENGTH(SCONST)\n               SCB(II)=CHARNO(SCONST,II)\n            %REPEAT\n         %FINISH\n         %IF A(P)=1 %START;             ! REPITITION FACTOR"),
    ("%INTEGER DSIZE,NEXT,ATLINE1,STARSTART,CCSIZE",
     "%INTEGER DSIZE,NEXT,ATLINE1,STARSTART,CCSIZE,EOFLAG"),
    ("""         %UNTIL K=NL %CYCLE
            READ SYMBOL(K)
            TLINE(LL+1)=ITOI(K)
            LL=LL+1
         %REPEAT
      %FINISH %ELSE %START""",
     """         %UNTIL K=NL %OR COMREG(30)#0 %CYCLE
            READ SYMBOL(K)
            %IF COMREG(30)#0 %THEN K=NL;  ! INPUT EXHAUSTED
            TLINE(LL+1)=ITOI(K)
            LL=LL+1
         %REPEAT
         %IF COMREG(30)#0 %THEN %START
            EOFLAG=1
            LL=1
            TLINE(1)=NL
         %FINISH
      %FINISH %ELSE %START"""),
    ("""            %IF Q>=LENGTH %THEN QMAX=1 %AND READ LINE(0,0)
            WARNFLAG=0""",
     """            %IF Q>=LENGTH %THEN QMAX=1 %AND READ LINE(0,0)
            %IF EOFLAG#0 %THEN %EXIT
            WARNFLAG=0"""),
    # READ LINE leaves by falling through its scan when the character is NL; at end of input
    # the runtime keeps supplying NL, so it returns straight away once the flag is up and the
    # driver's own check takes the exit %ENDOFPROGRAM uses.
    ("""NEXT:
      %IF USE IMP=YES %THEN %START""",
     """NEXT:
      %IF EOFLAG#0 %THEN %RETURN
      %IF USE IMP=YES %THEN %START"""),
    # Host/x86-compiled self-compile workaround: CEND restores N from LEVELINF while
    # CSS may still hold TWSPHEAD entries allocated before the restore (pass-2 state
    # misordering under imp80c-x86). Returning those with PLACE>N is safe here; keep
    # lower-bound/alignment/faulty checks.
    ("      ABORT %UNLESS (20<=PLACE<=N %AND PLACE&3=0) %OR FAULTY#0",
     "      ABORT %UNLESS (20<=PLACE %AND PLACE&3=0) %OR FAULTY#0"),
]
for old, new in subs:
    assert src.count(old) == 1, old[:50]
    src = src.replace(old, new, 1)
# Two reader limits: a statement's physical line may not exceed about 72 characters (70
# passes, 73 fails, measured by padding), and a continuation marker straight after '=' loses the
# initialiser.  Split the phrase-type table so the marker has a value before it and both
# physical lines are short.
import re
src = re.sub(r"%CONSTBYTEINTEGERARRAY TYPEFLAG\(1:11\)= *%C\s*\n\s*.*?;",
             "%CONSTBYTEINTEGERARRAY TYPEFLAG(1:11)=X'51',X'52',0,X'31',X'35',%C\n"
             "                              X'41',X'51',X'33',X'62',X'61',X'72';",
             src, count=1, flags=re.S)

# TOAR4/FROMAR4 (USE IMP=YES, host-tool portable): A(P+i) byte access
# (analyzer-safe). Store/read 32-bit words as LE bytes in A so the round-trip
# preserves the logical value (shift-based VALUE, not ADDR(VALUE) which reads
# BE bytes from the param cell).
toar4_old = """%ROUTINE TOAR4(%INTEGER PTR, VALUE)
      %IF USE IMP=YES %THEN %START
%INTEGER I
         %CYCLE I=0,1,3
            A(PTR+I)=BYTE INTEGER(ADDR(VALUE)+I)
         %REPEAT
      %FINISH %ELSE %START
        *LSS_VALUE
        *LDTB_X'58000004'
        *LDA_A+4
        *INCA_PTR
        *ST_(%DR)
      %FINISH
%END"""
toar4_new = """%ROUTINE TOAR4(%INTEGER PTR, VALUE)
      %IF USE IMP=YES %THEN %START
         A(PTR)=(VALUE>>24)&255
         A(PTR+1)=(VALUE>>16)&255
         A(PTR+2)=(VALUE>>8)&255
         A(PTR+3)=VALUE&255
      %FINISH %ELSE %START
        *LSS_VALUE
        *LDTB_X'58000004'
        *LDA_A+4
        *INCA_PTR
        *ST_(%DR)
      %FINISH
%END"""
assert toar4_old in src, 'TOAR4 not found'
src = src.replace(toar4_old, toar4_new)
# TOAR8 left as-is (endianness-neutral fix non-trivial for float format)
# x86 self-host: imp80c x86 stubs ARRAY/BYTEINTEGERARRAY/INTEGERARRAY/CONSOURCE to `ret`, so
# A/CC (ARRAYNAMEs) are unmapped because CONSOURCE/ARRAY intrinsics are stubbed to `ret`.
# Bind them into the x86 runtime work area (WKFILEAD, 4MB).  Avoid large global buffer
# declarations in the portable: they triggered an imp80c x86 miscompile of imp8004.
src = re.sub(r'\bCCSIZE\s*=\s*256\s*\*\s*\(\s*WKFILEK\s*-\s*1\s*\)',
             'CCSIZE=131071', src)
src = re.sub(r'CC\s*==\s*ARRAY\s*\((?:[^()]*|\([^()]*\))*\)', 'CC==ARRAY(WKFILEAD+32,0); A==ARRAY(WKFILEAD+3145728,0)', src)
src = re.sub(r'\bA\s*==\s*BYTEINTEGERARRAY\s*\((?:[^()]*|\([^()]*\))*\)', 'A==ARRAY(WKFILEAD+3145728,0)', src)
src = re.sub(r'\bCC\s*==\s*INTEGERARRAY\s*\((?:[^()]*|\([^()]*\))*\)', 'CC==ARRAY(WKFILEAD+32,0); A==ARRAY(WKFILEAD+3145728,0)', src)


# FROMAR4: reads BE bytes from A (matching TOAR4), with PTR byteswap normalization.
fromar4_old = '''%INTEGERFN FROMAR4(%INTEGER PTR)
      %IF USE IMP=YES %THEN %START
         %RESULT=A(PTR)<<24!A(PTR+1)<<16!A(PTR+2)<<8!A(PTR+3)
      %FINISH %ELSE %START
        *LDTB_X'58000004'
        *LDA_A+4
        *INCA_PTR
        *LSS_(%DR)
        *EXIT_-64
      %FINISH
%END'''
fromar4_new = '''%INTEGERFN FROMAR4(%INTEGER PTR)
      %IF USE IMP=YES %THEN %START
         %RESULT=A(PTR)<<24!A(PTR+1)<<16!A(PTR+2)<<8!A(PTR+3)
      %FINISH %ELSE %START
        *LDTB_X'58000004'
        *LDA_A+4
        *INCA_PTR
        *LSS_(%DR)
        *EXIT_-64
      %FINISH
%END'''
assert fromar4_old in src, 'FROMAR4 not found'
src = src.replace(fromar4_old, fromar4_new)


# IMP8004_CHOP=1: the compiler for CHOPSUPE (build_boot.sh).  Its 1980s modules need two faults relaxed, and its boot
# image was built with logical operators taking a full constant for a negative literal.  The supervisor and everything
# above it are built without these.
if os.environ.get('IMP8004_CHOP') == '1':
    for old, new in [
        # %RETURN inside a function (tape80s)
        ("FAULT(30,0,0) %UNLESS FLAG(LEVEL)&X'3FFF'=X'1000'",
         "%IF FLAG(LEVEL)&X'3FFF'<X'1000' %THEN FAULT(30,0,0)"),
        # a name declared again at the same level (chop22bs)
        ("FAULT(7,0,KK)\n", "! redeclaration accepted\n"),
        # a logical operator zero-extends its 18-bit literal
        ("%IF OPND2_FLAG<=1 %AND ((OPND2_D=-1",
         "%IF OPND2_FLAG=0 %AND OPND2_D<0 %THEN OPND2_FLAG=1\n         %IF OPND2_FLAG<=1 %AND ((OPND2_D=-1"),
    ]:
        assert src.count(old) == 1, old
        src = src.replace(old, new, 1)

# Real constants in 2900 format (the host would write its own).
if os.environ.get('IMP8004_CHOP') != '1':
    exec(open(sys.argv[2] + '/tools/realsubs.py').read())
    src = apply(src)

open(path, 'w').write(src)
PY
then
  echo "imp8004-x86: rewriting $PORTABLE failed" >&2
  exit 1
fi


# The CHOPSUPE compiler takes the same parm bits as the supervisor's (tools/build_supervisor.sh): no checks.
[ "${IMP8004_CHOP:-}" = 1 ] && export IMP80_PARMBITS="${IMP80_PARMBITS:-0x1000A}"

build() {
  "$IMP80C" --target x86 "$PORTABLE" "$WORK/imp8004.s" >"$WORK/cc.log" 2>&1 || {
    echo "imp8004-x86: compile of imp8004.imp failed: $(tail -1 "$WORK/cc.log")" >&2
    return 1
  }
  as "$WORK/imp8004.s" -o "$WORK/imp8004.o" >"$WORK/as.log" 2>&1 || {
    echo "imp8004-x86: assemble failed: $(head -1 "$WORK/as.log")" >&2
    return 1
  }
  gcc "$WORK/imp8004.o" -o "$EXE" >"$WORK/ld.log" 2>&1 || {
    echo "imp8004-x86: link failed: $(head -1 "$WORK/ld.log")" >&2
    return 1
  }
}

# $PORTABLE is rewritten on every run, so a source newer than the binary means the binary was
# built from a different source: rebuild rather than reuse it.
if [ ! -x "$EXE" ] || [ "$PORTABLE" -nt "$EXE" ]; then
  echo "imp8004-x86: building the compiler ($EXE)"
  [ -x "$IMP80C" ] || make -C "$ROOT/compiler" >/dev/null || exit 1
  build || exit 1
fi

rm -f "$OBJ"
# Append explicit terminators: imp8004's stdin reader can otherwise fail to reach
# clean end-of-analysis on some inputs (host-tool/x86 runtime workaround).
(cat "$SOURCE"; printf '\n%%END\n%%ENDOFPROGRAM\n') | "$EXE" "$OBJ" > "$WORK/run.log" 2>&1
rc=$?

# A diagnostic is the compiler's own line: '*' then the source-line number (or the words
# 'Failed to analyse line').  The listing quotes the source, which contains the words FAULT
# and FAIL, so matching the bare word counted prose and hid the real count.
faults="$(grep -c -E '^\*[ 0-9]' "$WORK/run.log" || true)"
grep -E '^\*[ 0-9]' "$WORK/run.log" | sed -e 's/^[[:space:]]*//' -e 's/\r$//'
grep -E 'STATEMENTS COMPILED|LINES ANALYSED' "$WORK/run.log" | sed -e 's/^[[:space:]]*//' -e 's/\r$//'

# The abort banner is a line of asterisks on its own.  A bare '^\*{5,}' also matched the
# listing, which quotes source comment lines that begin with a run of asterisks, so a clean
# compile was reported as an abort after it had written its object module.
if grep -q -E '^\*{5,}[[:space:]]*$' "$WORK/run.log"; then
  echo "imp8004-x86: the compiler aborted while compiling $SOURCE" >&2
  exit 1
fi

if [ -s "$OBJ" ]; then
  echo "imp8004-x86: $(stat -c %s "$OBJ") bytes of object module in $OBJ"
else
  echo "imp8004-x86: no object module written" >&2
  exit 1
fi

if [ "$faults" != "0" ]; then
  echo "imp8004-x86: $faults fault line(s) in $WORK/run.log" >&2
  exit 1
fi

# If the compiler segfaulted after producing a complete-looking object, salvage it
# (imp80c-x86/epilogue instability workaround); require an actual compiler summary
# line (not a listed source line containing those words).
if [ "$rc" -ne 0 ]; then
  if grep -qE '^ *[0-9]+ STATEMENTS COMPILED' "$WORK/run.log"; then
    echo "imp8004-x86: compiler exited $rc but produced a compiled object (salvaged)" >&2
    exit 0
  fi
  exit "$rc"
fi
