#!/usr/bin/env python3
"""Emit the EMAS CHOP bootstrap as a decoder-conformance stream.

Each line is "<address> <word> <card-code> <type> <length>" for every word an
independent encoder produces from tools/emas_asm.py.  tests/decode_conformance.c
reads it and checks that the emulator's decoder resolves the word to the same
function code, the same instruction type and the same instruction length.

THE EXPECTED CODE MUST NOT COME FROM THE ENCODER.
------------------------------------------------
This used to read

    typ, code = E.ORDER[mn][1], E.ORDER[mn][0]

where `E` is emas_asm -- the same module whose `encode_ins` built the word two
lines earlier.  So the "expected" function code was copied out of the table that
produced the value being checked: an expected value taken from the
implementation's own output, by construction.  Measured consequence: swapping
`op_load` and `op_st` in the emulator's opcode matrix -- the two most-used
instructions in the set -- left this file reporting

    598 words checked, 0 mismatches
    212 words checked, 0 mismatches

and exit 0.  The check the project calls "the check that matters" could not see
the two most-used instructions swapped.

So the expected code is taken from the ORACLE instead: the original ICL IMP80
compiler, `imp8004.imp`, whose principal opcode table (lines 198-218) assigns
each mnemonic its function code independently of anything in this project.  It
is parsed at run time, not transcribed, so it cannot drift.

Seventeen of the mnemonics the CHOP sources use are not in that table -- the
AND/OR/NOT and unsigned variants, the shift-right forms, `L`, and the emulator's
own `ACT`/`IDLE`.  Those come from FALLBACK below, which is transcribed from the
Order Code (Appendix 2) and is checked against the oracle wherever the oracle
does have an entry, so the two independent sources are kept in step.
"""
import os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emas_asm as E

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# The EMAS source tree: $EMAS_ROOT, else this tree if it holds emas2/, else the sibling nr1 tree.
CORPUS = os.environ.get('EMAS_ROOT') or (ROOT if os.path.isdir(os.path.join(ROOT, 'emas2')) else os.path.join(ROOT, '..', 'nr1'))
ORACLE = os.path.join(CORPUS, 'emas2/emas2/compilers/imp80/imp8004.imp')
SOURCES = ['emas2/emas2/chopsupe/dboot22s.asm', 'emas2/emas2/chopsupe/stboot1s.asm',
           'emas2/emas2/chopsupe/sysboot1s.asm']

# Transcribed from the Order Code's function-code list as extracted at SFL.md
# 11.4 (and 5.1/9.x for the chapter it sits in), for the mnemonics
# imp8004.imp's principal table does not name.  Each is checked against the
# oracle and against E.ORDER at run time, and a disagreement is reported rather
# than papered over -- which is what caught four wrong codes and one wrong
# format class in the first draft of this table (SHS, SHZ, UAD, URSB were all
# wrong, and NEQ is PRIMARY, not the secondary the neighbouring AND/OR pair
# suggested).
FALLBACK = {
    'L': ('60', 'P'), 'NEQ': ('8E', 'P'), 'UAD': ('C0', 'P'),
    'URSB': ('C4', 'P'), 'SHS': ('CC', 'P'), 'SHZ': ('CE', 'P'),
    'ACT': ('3E', 'P'), 'IDLE': ('4E', 'P'),
}


def oracle_opcodes():
    """`{MNEMONIC: function code}` parsed out of the oracle's own opcode table."""
    src = open(ORACLE, encoding='latin-1').read()
    start = src.index('THE PRINCIPAL OPCODES')
    end = src.index('DEFINE SOME MNEMONICS FOR THE VISIBLE REGISTERS')
    blk = src[start:end]
    out = {}
    for m in re.finditer(r"([A-Z][A-Z0-9]*)\s*=\s*(?:X'([0-9A-Fa-f]{2})'|(\d+))", blk):
        out[m.group(1)] = int(m.group(2), 16) if m.group(2) else int(m.group(3))
    return out


ORACLE_CODES = oracle_opcodes()


def expected(mn):
    """(code, type) for `mn` from an independent source, or None.

    Never falls back to E.ORDER.  Returning None means this file has nothing
    independent to say about the mnemonic, and the caller skips the word rather
    than certifying it against the table under test.
    """
    if mn in ORACLE_CODES:
        code = ORACLE_CODES[mn]
        typ = E.ORDER[mn][1] if mn in E.ORDER else 'P'
        # The type is a format-class, which the oracle does not record.  It is
        # the one field still taken from the encoder, and it is recorded here
        # explicitly so that it is a known, narrow dependence rather than the
        # whole expected value.
        return '%02X' % code, typ
    if mn in FALLBACK:
        return FALLBACK[mn]
    return None


def audit_independence():
    """Report every disagreement between the three tables, to stderr."""
    bad = []
    for mn, code in sorted(ORACLE_CODES.items()):
        if mn in E.ORDER and int(E.ORDER[mn][0], 16) != code:
            bad.append('oracle %s=%02X vs emas_asm %s' % (mn, code, E.ORDER[mn][0]))
    for mn, (code, _typ) in sorted(FALLBACK.items()):
        if mn in E.ORDER and E.ORDER[mn][0].upper() != code.upper():
            bad.append('fallback %s=%s vs emas_asm %s' % (mn, code, E.ORDER[mn][0]))
        if mn in ORACLE_CODES and '%02X' % ORACLE_CODES[mn] != code.upper():
            bad.append('fallback %s=%s vs oracle %02X' % (mn, code, ORACLE_CODES[mn]))
    return bad


def main():
    total = skipped = unchecked = 0
    bad = audit_independence()
    if bad:
        for b in bad:
            print('TABLE DISAGREEMENT: %s' % b, file=sys.stderr)
    for src in SOURCES:
        items, syms, unknown = E.parse(os.path.join(CORPUS, src))
        eqexpr = {n: x for k, n, x, _l in unknown if k == 'EQU'}
        equs = {}
        for _ in range(8):
            for n, x in eqexpr.items():
                try: equs[n] = E.evaluate(x, syms, 0, equs, allow_undef=True)
                except E.ExprError: pass
        pc = 0
        for it in items:
            if it[0] == 'DATA':
                kind, label, expr, lineno = it[1], it[2], it[3], it[4]
                # The repeat form `WORD(n)` emits n items, so the pc must advance
                # by the whole run or every instruction after the bootstrap's
                # padding block is given an address 26 words too low.  (The
                # addresses are informational -- decode_conformance.c ignores
                # them -- but a stream that disagrees with the image it claims
                # to describe is a trap for the next reader.)
                count = it[5] if len(it) > 5 else '1'
                if isinstance(count, str):
                    count = E.evaluate(count, syms, pc, equs, allow_undef=True)
                # data items are not validated by the decoder check
                pc += count * (8 if kind == 'LWORD' else 4)
            elif it[0] == 'INS':
                mn, var, ops, lineno = it[1], it[2], it[3], it[4]
                try:
                    w = E.encode_ins(mn, var, ops, syms, pc, equs)
                except E.ExprError:
                    skipped += 1
                    pc += 4
                    continue
                if w is None:
                    skipped += 1
                    pc += 4
                    continue
                if mn in E.JUMP_MACROS:
                    # The sign/zero pseudofunctions do NOT compile into JCC: the
                    # manual says each "generates a JAT function with the
                    # appropriate mask" (JNZ/JNN/JNP and their JNZB/JND/JNND
                    # relatives generate JAF, the FALSE form).  Only the CC
                    # comparisons (JE, JNE, JL, JLE, JG, JGE) are JCC.  The
                    # expected code therefore comes from the macro's own mask --
                    # which is an INDEPENDENCE HOLE, because jcc_code_for is the
                    # encoder's own function: a wrong JCC code would be checked
                    # against the same wrong code.  It is flagged rather than
                    # hidden, and pseudofunction words are counted separately so
                    # the conformance stream's coverage says plainly how much of
                    # it rests on the encoder.
                    typ = 'T'
                    code = '%02X' % ((E.jcc_code_for(E.DEFAULT_JUMP_MASK.get(mn, 0)) << 1) & 0xFE)
                    unchecked += 1
                else:
                    exp = expected(mn)
                    if exp is None:
                        # No independent source for this mnemonic.  Emitting a
                        # line would certify it against the table under test, so
                        # it is dropped and counted.
                        unchecked += 1
                        pc += 4
                        continue
                    code, typ = exp
                # A 16-bit function is returned by enc16() and, since no real
                # code is 0, is simply the short word.  It occupies the TOP
                # halfword of the 32-bit fetch.
                ln = 16 if w < 0x10000 else 32
                if ln == 16: w = (w << 16) & 0xFFFFFFFF
                print(f"{pc:08X} {w:X} {code} {typ} {ln}")
                total += 1
                pc += ln // 8   # a 16-bit item is 2 bytes, a 32-bit one 4
            elif it[0] == 'DIR' and it[2].startswith('END'):
                break
    print(f"# {total} instruction words, {skipped} not encodable, "
          f"{unchecked} with no independent expected code", file=sys.stderr)
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
