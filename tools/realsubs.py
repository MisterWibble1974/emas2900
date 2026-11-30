# 2900 real constants.  The hosted compiler holds constant VALUES as host (little-endian IEEE) reals, but its
# internal stream A, the operand records and everything it writes must be in 2900 format: sign, 7-bit
# hexadecimal exponent biased by 64, fraction of 14 hex digits (a 128-bit constant's second half repeats the sign
# with the exponent less 14).  HEX constants (R'...') already arrive that way.
helpers = '''
%ROUTINE RTOBYTES(%LONGREAL V)
%INTEGER I, W0, W1, WL
      HTO2900(V,W0,W1)
      WL=LOWHEAD(W0)
      %CYCLE I=0,1,3
         RB(I)=(W0>>(24-8*I))&255
         RB(4+I)=(W1>>(24-8*I))&255
         RB(8+I)=(WL>>(24-8*I))&255
         RB(12+I)=0
      %REPEAT
%END
%ROUTINE HTO2900(%LONGREAL V, %INTEGERNAME W0, W1)
%INTEGER I, HI, LO, E, R, C, MH, ML
      HI=0;  LO=0
      %CYCLE I=7,-1,4
         HI=HI<<8!BYTE INTEGER(ADDR(V)+I)
      %REPEAT
      %CYCLE I=3,-1,0
         LO=LO<<8!BYTE INTEGER(ADDR(V)+I)
      %REPEAT
      W0=0;  W1=0
      E=(HI>>20)&2047
      %IF E=0 %THEN %RETURN
      MH=(HI&X'FFFFF')!X'100000'
      ML=LO
      E=E-1023
      R=(E+1024)&3
      C=(E-R)//4+65
      %IF C<0 %THEN %RETURN
      %IF C>127 %THEN C=127
      %IF R>0 %THEN MH=(MH<<R)!(ML>>(32-R)) %AND ML=ML<<R
      W0=(HI&X'80000000')!(C<<24)!MH
      W1=ML
%END
%ROUTINE TOHOST(%INTEGER W0, W1)
%INTEGER I, MH, ML, E, HI
      MH=W0&X'FFFFFF'
      ML=W1
      %IF MH=0=ML %THEN HI=0 %AND ->PUT
      E=4*((W0>>24)&127-64)-56+1075
      %WHILE MH>=X'200000' %CYCLE
         ML=(ML>>1)!(MH<<31)
         MH=MH>>1
         E=E+1
      %REPEAT
      %WHILE MH<X'100000' %CYCLE
         MH=(MH<<1)!(ML>>31)
         ML=ML<<1
         E=E-1
      %REPEAT
      HI=(W0&X'80000000')!(E<<20)!(MH&X'FFFFF')
PUT:  %IF HI=0 %THEN ML=0
      %CYCLE I=0,1,3
         BYTE INTEGER(ADDR(HR)+I)=(ML>>(8*I))&255
         BYTE INTEGER(ADDR(HR)+4+I)=(HI>>(8*I))&255
      %REPEAT
%END
%INTEGERFN LOWHEAD(%INTEGER W0)
      %IF W0=0 %THEN %RESULT=0
      %RESULT=(W0&X'80000000')!((((W0>>24)&127-14)&127)<<24)
%END
%INTEGERFN WORDAT(%INTEGER AD)
%INTEGER I, W
      W=0
      %CYCLE I=0,1,3
         W=W<<8!BYTE INTEGER(AD+I)
      %REPEAT
      %RESULT=W
%END
'''

def apply(src):
    def rep(old, new, count=1):
        nonlocal src
        assert src.count(old) == count, ('realsubs', src.count(old), old[:60])
        src = src.replace(old, new)
    i = src.index('%ROUTINE TOAR8(%INTEGER PTR, %LONGREAL VALUE)\n      %IF USE IMP')
    j = src.index('\n%END\n', i) + len('\n%END\n')
    src = src[:i] + '''%ROUTINE TOAR8(%INTEGER PTR, %LONGREAL VALUE)
%INTEGER W0, W1
      HTO2900(VALUE,W0,W1)
      TOAR4(PTR,W0)
      TOAR4(PTR+4,W1)
%END
''' + helpers.lstrip('\n') + src[j:]
    rep('%ROUTINESPEC TOAR8(%INTEGER PTR, %LONGREAL VALUE)\n',
        '%ROUTINESPEC TOAR8(%INTEGER PTR, %LONGREAL VALUE)\n'
        '%ROUTINESPEC HTO2900(%LONGREAL V, %INTEGERNAME W0, W1)\n'
        '%ROUTINESPEC RTOBYTES(%LONGREAL V)\n'
        '%ROUTINESPEC TOHOST(%INTEGER W0, W1)\n'
        '%INTEGERFNSPEC LOWHEAD(%INTEGER W0)\n'
        '%INTEGERFNSPEC WORDAT(%INTEGER AD)\n')
    rep('%BYTEINTEGERARRAY CNTBUF(0:300)\n', '%BYTEINTEGERARRAY CNTBUF(0:300)\n%BYTEINTEGERARRAY RB(0:15)\n%LONGREAL HR\n')
    # the second half of a 128-bit constant (the host value has no more digits than the first)
    rep('      %IF CPREC=7 %THEN TOAR8(R,LONGREAL(ADDR(CVALUE)+8)) %C\n         %AND R=R+8\n',
        '      %IF CPREC=7 %THEN %START\n         TOAR4(R,LOWHEAD(FROMAR4(R-8)));  TOAR4(R+4,0)\n'
        '         R=R+8\n      %FINISH\n')
    # constant expression result, read back as a host value
    rep('            RCONST=LONGREAL(CONSTP)\n', '            TOHOST(WORDAT(CONSTP),WORDAT(CONSTP+4))\n            RCONST=HR\n')
    i = src.index('            %IF CONPREC=7 %THEN %START; ! LONGLONGS UNALIGNED IN AR')
    j = src.index('            %FINISH\n', i) + len('            %FINISH\n')
    src = src[:i] + src[j:]
    # initialised data: write the 2900 form of RCONST (RB).  In a constant list each element is evaluated in turn.
    rep('               AD=ADDR(RCONST)\n', '               RTOBYTES(RCONST) %AND AD=ADDR(RB(0))\n')
    rep('      %IF TYPE=2 %THEN AD=ADDR(RCONST)\n', '      %IF TYPE=2 %THEN AD=ADDR(RB(0))\n')
    rep('         XTRACT CONST(TYPE,PREC)\n         %IF TYPE=5 %THEN %START\n',
        '         XTRACT CONST(TYPE,PREC)\n         %IF TYPE=2 %THEN RTOBYTES(RCONST)\n         %IF TYPE=5 %THEN %START\n')
    # FLOAT: an integer constant becomes a real one
    rep('            OPND_D=INTEGER(ADDR(CVALUE))\n            OPND_XTRA=INTEGER(ADDR(CVALUE)+4)\n',
        '            HTO2900(CVALUE,OPND_D,OPND_XTRA)\n')
    # LENGTHEN to 128 bits
    rep('                  TOAR8(R,LONGREAL(ADDR(OPND_D)))\n                  TOAR8(R+8,0)\n',
        '                  TOAR4(R,OPND_D);  TOAR4(R+4,OPND_XTRA)\n'
        '                  TOAR4(R+8,LOWHEAD(OPND_D));  TOAR4(R+12,0)\n')
    # EXTRACT: operand record or A bytes to a host value
    i = src.index('         %IF PREC=7 %THEN S=15 %AND AD=OPND_XTRA %C')
    j = src.index('         %REPEAT\n', i) + len('         %REPEAT\n')
    src = src[:i] + ('         %IF PREC=7 %THEN %START\n'
                     '            TOHOST(WORDAT(OPND_XTRA),WORDAT(OPND_XTRA+4))\n'
                     '         %FINISH %ELSE %IF PREC=6 %THEN TOHOST(OPND_D,OPND_XTRA) %C\n'
                     '         %ELSE TOHOST(OPND_D,0)\n'
                     '         RVAL=HR\n') + src[j:]
    # negation of a real constant: the hosted compiler gets `-RVAL1` wrong, so flip the sign bit
    rep('      RVAL1=-RVAL1; -> REAL END\n',
        '      BYTE INTEGER(ADDR(RVAL1)+7)=BYTE INTEGER(ADDR(RVAL1)+7)!!128\n      -> REAL END\n')
    # folding multiplied by an %own real ONE that the hosted build leaves at zero
    rep('      RVAL1=RVAL1*ONE;                  ! ENSURE SECOND EXPONENT ETC SET&NORMALISED\n', '')
    # real operands are fetched here: the hosted compiler loses values handed back through a %NAME parameter
    new = ''
    for n in '12':
        new += ('      %IF OPND#_PTYPE&15=2 %THEN %START\n'
                '         %IF OPND#_PTYPE>>4=7 %THEN %C\n'
                '            TOHOST(WORDAT(OPND#_XTRA),WORDAT(OPND#_XTRA+4)) %C\n'
                '         %ELSE %IF OPND#_PTYPE>>4=6 %THEN TOHOST(OPND#_D,OPND#_XTRA) %C\n'
                '         %ELSE TOHOST(OPND#_D,0)\n'
                '         RVAL#=HR\n'
                '      %FINISH %ELSE RVAL#=VAL#\n').replace('#', n)
    rep('      EXTRACT(OPND2,VAL2,RVAL2)\n', '      EXTRACT(OPND2,VAL2,RVAL2)\n' + new)
    # CTOP: result of a folded real expression
    rep('      OPND1_D=INTEGER(ADDR(RVAL1))\n      OPND1_XTRA=INTEGER(ADDR(RVAL1)+4)\n      %IF PRECP=7',
        '      HTO2900(RVAL1,OPND1_D,OPND1_XTRA)\n      %IF PRECP=7')
    rep('         %CYCLE K=0,1,15\n            A(R)=BYTEINTEGER(ADDR(RVAL1)+K)\n            R=R+1\n         %REPEAT\n',
        '         TOAR4(R,OPND1_D);  TOAR4(R+4,OPND1_XTRA)\n'
        '         TOAR4(R+8,LOWHEAD(OPND1_D));  TOAR4(R+12,0)\n'
        '         R=R+16\n')
    return src
