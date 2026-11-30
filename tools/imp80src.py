#!/usr/bin/env python3
"""Prepare compilers/imp80/imp8004.imp so that the hosted compiler can compile it for the 2900 (the IMP80 command in
the Subsystem).  Usage: imp80src.py <imp8004.imp> <out.imp>

The 1984 compiler has no %RUNTIMEINTEGERARRAY, and BINSERT, outside the code generating block, names two of that
block's arrays; both are moved to fixed arrays at the outer level."""
import sys
s = open(sys.argv[1], 'rb').read().replace(b'\r', b'').replace(b'\x1a', b'').decode('latin1')
for old, new in [
    ("%RUNTIMEINTEGERARRAY WORD, TAGS(0:NNAMES)",
     "%INTEGERARRAY WORD(0:2047)\n%INTEGERARRAY TAGS(0:2047)\n%INTEGERARRAY REGISTER, OLINK(0:7)"),
    ("%INTEGERARRAY REGISTER, GRUSE, GRAT, GRINF1, GRINF2, OLINK(0:7)",
     "%INTEGERARRAY GRUSE, GRAT, GRINF1, GRINF2(0:7)"),
    # CODEDES appends only the second word of the descriptor for every entry after the first, so a call to the second
    # routine of a separately compiled file went astray (the same change as tools/imp8004-x86.sh; the real system's
    # linked GLAs hold full pairs).
    ("PGLA(4,4,ADDR(DESC2)) %AND AT=GLACA-8", "PGLA(4,4,ADDR(DESC1)) %AND PGLA(4,4,ADDR(DESC2)) %AND AT=GLACA-8"),
    # The Subsystem keeps T#WRK between compilations and only rewrites its header; the compiler takes it to be clear.
    ("      WKFILEAD=COMREG(14)",
     "      WKFILEAD=COMREG(14)\n      %CYCLE I=WKFILEAD+32,4,WKFILEAD+INTEGER(WKFILEAD+8)-4\n"
     "         INTEGER(I)=0\n      %REPEAT"),
]:
    assert s.count(old) == 1, old
    s = s.replace(old, new)
open(sys.argv[2], 'w', encoding='latin1').write(s)
