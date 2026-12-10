#!/usr/bin/env python3
"""Parser for the ICL 2900 order-code assembly dialect used by the EMAS
CHOP bootstrap sources.

It is not SFL and the Python SFL assembler in this repository does not read
it. This module exists to (a) inventory the corpus exactly, and (b) provide
an independent encoder so the emulator's decoder can be checked against real
code rather than against itself.

Everything here is derived from the sources themselves:

  DBOOT MODULE 0022      module name and number
  CHAPTER / SUBTITLE n / TITLE n / SUBR NAME / CODE / DATA / END
  LABEL WORD expr        a labelled data item
  LABEL WORD(n) expr     n such items -- the repeat form the bootstrap padding
                         uses, and NOT the same as a value of n (see below)
  LABEL LWORD expr       8 bytes
  LABEL BYTE expr        1 byte
  LABEL                  a bare label
  OP[.VARIANT] operands an instruction
  &SYM EQU expr          an equate
  X'hhhh'                a hexadecimal literal, 4 or 8 digits
  &SYM                   a symbol
  &'C'                   a character constant ('C' == 67)
  R'SYM                  a SYMBOL's word address relative to LNB
  SR n / SL n            shift right / left
  *                      comment to end of line
"""
import os
import re

DECL_WORDS = ('WORD', 'LWORD', 'BYTE', 'VECT', 'BIT', 'FIELD', 'ACODE', 'STRING')
DIRECTIVES = ('ORG', 'MODULE', 'CHAPTER', 'SUBTITLE', 'TITLE', 'SUBR', 'PROC', 'LPROC',
              'SUBRPROG', 'CODE', 'DATA', 'END', 'ENTRY', 'CONST', 'NEST',
              'ALIGN', 'NAME', 'HEXWORDS', 'DECWORDS', 'AOUT', 'ROUT', 'AIN',
              'AREA', 'STACK', 'MAP', 'LIST', 'OPT', 'PARM')
# Register names the dialect allows as operands
REGISTERS = ('A', 'B', 'ACC', 'ACC0', 'ACC1', 'ACC2', 'ACC3', 'DR', 'DR0', 'DR1',
             'PC', 'LNB', 'XNB', 'SF', 'SSN', 'ACR', 'CCR', 'PSW', 'IC', 'CR',
             'BR', 'XR', 'PR', 'AR', 'B1', 'B2', 'B3', 'SC', 'CC', 'T', 'TOS',
             'CTB', 'SIR', 'PSTB', 'SMADDR', 'RIPLC', 'OPMASK', 'IPCMASK',
             'P0', 'P1', 'P2', 'P3', 'P4')

# mnemonic -> (card value, type) for the 125 Order Code functions
ORDER = {
 'ACT':('3E','P'),'ADB':('20','P'),'AND':('8A','P'),'ANDS':('82','S'),
 'ASF':('6E','P'),'CALL':('1E','P'),'CBIN':('DE','P'),'CDEC':('EE','P'),
 'CHOV':('B4','S'),'CLR':('0C','P'),'COM':('B6','S'),'COMA':('98','P'),
 'CPB':('26','P'),'CPIB':('2E','P'),'CPS':('A4','S'),'CPSR':('34','P'),
 'CYD':('12','P'),'DAD':('D0','P'),'DCP':('D6','P'),'DDV':('9A','P'),
 'DEBJ':('24','P'),'DMDV':('9E','P'),'DMY':('DA','P'),'DMYD':('DC','P'),
 'DRDV':('9C','P'),'DRSB':('D4','P'),'DSB':('D2','P'),'DSH':('D8','P'),
 'ESEX':('3A','P'),'EXIT':('38','P'),'EXP':('96','S'),'EXPA':('88','P'),
 'FIX':('B8','P'),'FLT':('A8','P'),'IAD':('E0','P'),'ICP':('E6','P'),
 'IDLE':('4E','P'),'IDV':('AA','P'),'IMDV':('AE','P'),'IMY':('EA','P'),
 'IMYD':('EC','P'),'INCA':('14','P'),'INCT':('56','P'),'INS':('92','S'),
 'IRDV':('AC','P'),'IRSB':('E4','P'),'ISB':('E2','P'),'ISH':('E8','P'),
 'J':('1A','P'),'JAF':('06','T'),'JAT':('04','T'),'JCC':('02','T'),
 'JLK':('1C','P'),'L':('60','P'),'LB':('7A','P'),'LCT':('30','P'),
 'LD':('78','P'),'LDA':('72','P'),'LDB':('76','P'),'LDRL':('70','P'),
 'LDTB':('74','P'),'LLN':('7C','P'),'LSD':('64','P'),'LSQ':('66','P'),
 'LSS':('62','P'),'LUH':('6A','P'),'LXN':('7E','P'),'MODD':('16','P'),
 'MPSR':('32','P'),'MV':('B2','S'),'MVL':('B0','S'),'MYB':('2A','P'),
 'NEQ':('8E','P'),'NEQS':('86','S'),'OR':('8C','P'),'ORS':('84','S'),
 'OUT':('3C','P'),'PK':('90','S'),'PRCL':('18','P'),'RAD':('F0','P'),
 'RALN':('6C','P'),'RCP':('F6','P'),'RDV':('BA','P'),'RDVD':('BE','P'),
 'RMY':('FA','P'),'RMYD':('FC','P'),'ROT':('CA','P'),'RRDV':('BC','P'),
 'RRSB':('F4','P'),'RRTC':('68','P'),'RSB':('F2','P'),'RSC':('F8','P'),
 'SBB':('22','P'),'SET':('0E','P'),'SHS':('CC','P'),'SHZ':('CE','P'),
 'SIG':('28','P'),'SL':('40','P'),'SLB':('52','P'),'SLD':('50','P'),
 'SLSD':('44','P'),'SLSQ':('46','P'),'SLSS':('42','P'),'ST':('48','P'),
 'STB':('5A','P'),'STCT':('36','P'),'STD':('58','P'),'STLN':('5C','P'),
 'STSF':('5E','P'),'STUH':('4A','P'),'STXN':('4C','P'),'SUPK':('94','S'),
 'SWEQ':('A0','S'),'SWNE':('A2','S'),'TCH':('80','S'),'TDEC':('54','P'),
 'TEST':('08','P'),'TTR':('A6','S'),'UAD':('C0','P'),'UCP':('C6','P'),
 'URSB':('C4','P'),'USB':('C2','P'),'USH':('C8','P'),'VAL':('10','P'),
 'VMY':('2C','P'),
}
# the eight conditional-jump mnemonics EMAS's assembler adds as macros over
def jcc_code_for(mask):
    """Pick JCC / JAT / JAF from the condition mask range.

    imp8004.imp's ENTER JUMP selects the opcode by range and then places the
    mask unshifted at bits 21-24:
        %IF MASK>=16 %THEN JCODE=JAT
        %IF MASK>=32 %THEN JCODE=JAF
        INSTRN=JCODE<<24!(MASK&15)<<21
    Mask 15 is special-cased there to an unconditional JUNC (X'1B800000'), which
    is not a JCC at all, so it is left to the caller.
    """
    return CODE7[jcc_name_for(mask)]


def jcc_name_for(mask):
    """The mnemonic JCC / JAT / JAF that `mask` selects.

    The same range rule as jcc_code_for, but answering with the *name* rather
    than the 7-bit function code.  A caller that keeps the printed card code --
    as SFL.md section 11's order-code table does -- needs the
    name: the two tables are the same field in different encodings, `CODE7` being
    the printed value `>>1`, so a 7-bit code dropped into a printed-code field is
    half the correct value and encodes as a different instruction.
    """
    if mask >= 32:
        return 'JAF'
    if mask >= 16:
        return 'JAT'
    return 'JCC'


# JCC (SFL_card.pdf p.6 says they compile into JCC)
JUMP_MACROS = {'JZ','JNZ','JE','JNE','JN','JNN','JL','JLE','JG','JGE',
               'JNP','JNZP','JND','JNND','JNZB','JZB'}

# Default condition mask for the conditional-jump pseudofunctions, transcribed
# from the ICL 2900 SFL manual (Chapter 15), OCR pages 75-77:
#
#   "the four bits of the mask correspond to the four settings of CC.  If the
#    bits of the mask are m3 m2 m1 m0 then transfer of control will occur if mi
#    is set to one and CC = i.  Thus if bit 0 of the mask is set (X'8') the
#    jump will occur if CC = 0."
#
# So the mask stores the CC selection bit-reversed: m0 (CC 0) is the field's
# high bit 0x8, m1 (CC 1) is 0x4, m2 (CC 2) is 0x2, m3 (CC 3) is 0x1.  This is
# exactly the reversal imp8004.imp performs in REVERSE (XOR X'F' on the 4-bit
# field), and it is what makes "a mask of X'C' jump if CC is 0 or 1" come out
# right.  CC is a 2-bit PSR field (bits 28-29), so CC is 0..3, with CC = 3
# meaning unordered/address-error.
#
# The comparisons themselves set: CC 0 = equal, CC 1 = less, CC 2 = greater.
# That is SFL.md 9.14, and it is what the manual confirms for ICP and UCP.
JCC_PSEUDO_MASK = {
    'JE':  0x8,   # CC = 0            equal
    'JL':  0x4,   # CC = 1            less
    'JG':  0x2,   # CC = 2            greater
    'JNE': 0x6,   # CC = 1 or 2       not equal (deliberately excludes 3)
    'JGE': 0xA,   # CC = 0 or 2       greater or equal
    'JLE': 0xC,   # CC = 0 or 1       less or equal
}

# Aliases whose condition is a sign/zero test on ACC or B rather than a plain
# CC value.  These do NOT use the CC selector: each generates a JAT ("jump on
# arithmetic true") or JAF ("jump on arithmetic false") whose 4-bit mask selects
# a *register test* from the JAT/JAF table, transcribed from the ICL 2900 SFL
# manual Chapter 15 (OCR p. 71, confirmed at 600 dpi):
#
#   Mask  Condition                     Mask  Condition
#   0     ACC = 0   (floating point)    8     ACC = 0   (decimal)
#   1     ACC > 0                      9     ACC > 0
#   2     ACC < 0                      A     ACC < 0
#   3     Undefined                    B     DR length (bits 8-31) = 0
#   4     ACC = 0   (fixed point)      C     B = 0
#   5     ACC > 0                      D     B > 0
#   6     ACC < 0                      E     B < 0
#   7     Undefined                    F     OV set
#
# JAT jumps when the named test is TRUE and JAF when it is FALSE, which is what
# makes the complements expressible: JAT 4 is "ACC = 0" and JAF 4 is "ACC != 0".
#
# imp8004.imp's ENTER JUMP selects the opcode by mask range -- JCC for masks up
# to 15, JAT above that, JAF above 31 -- and then stores only the low four bits,
# so these are written here as the full value (0x10 + test for JAT, 0x20 + test
# for JAF) and enc_tertiary() keeps the low nibble.  FCOMP in imp8004.imp uses
# exactly this convention, with 16/17/18 and 32/33/34 being JAT/JAF masks 0,1,2
# for the string-exhaustion test in SCOMP.
JAT_PSEUDO_MASK = {
    # fixed-point ACC tests
    'JZ':  0x14,   # JAT 4  ACC = 0
    'JN':  0x16,   # JAT 6  ACC < 0
    'JNZ': 0x24,   # JAF 4  ACC != 0
    'JNN': 0x26,   # JAF 6  ACC >= 0
    'JNP': 0x25,   # JAF 5  ACC <= 0
    # B register tests
    'JZB': 0x1C,   # JAT C  B = 0
    'JNZB':0x2C,   # JAF C  B != 0
    # decimal ACC tests
    'JND': 0x1A,   # JAT A  ACC < 0 (decimal)
    'JNND':0x2A,   # JAF A  ACC >= 0 (decimal)
}

# JNZP is in JUMP_MACROS but appears nowhere in the manual and nowhere in the
# corpus, so no mask can be derived for it and none is guessed.
JUMP_MACROS_CC_UNKNOWN = JUMP_MACROS - set(JCC_PSEUDO_MASK) - set(JAT_PSEUDO_MASK)

DEFAULT_JUMP_MASK = dict(JCC_PSEUDO_MASK)
DEFAULT_JUMP_MASK.update(JAT_PSEUDO_MASK)


class Sym:
    __slots__ = ('name', 'addr', 'size', 'kind')
    def __init__(self, name, addr, size, kind):
        self.name, self.addr, self.size, self.kind = name, addr, size, kind


def tokenize_expr(s):
    """Split an expression into tokens, keeping X'..' literals intact."""
    out, i = [], 0
    while i < len(s):
        c = s[i]
        if c.isspace():
            i += 1; continue
        if c == "'":                       # a delimited character literal
            j = s.find("'", i + 1)
            if j < 0:
                raise ExprError("unterminated character literal")
            out.append(("LIT", ord(s[i + 1]))); i = j + 1; continue
        if c == 'X' and i + 1 < len(s) and s[i + 1] == "'":
            j = s.index("'", i + 2)
            out.append(("HEX", int(s[i + 2:j], 16))); i = j + 1; continue
        # R'name and &'C are OPEN-ENDED prefixes: there is no closing quote.
        # Only X'....' is delimited on both sides.
        if s.startswith("R'", i):
            m = re.match(r"[A-Za-z_][A-Za-z0-9_]*", s[i + 2:])
            if not m:
                raise ExprError("R' with no name")
            out.append(("REL", m.group(0))); i += 2 + m.end(); continue
        if c == '&':
            if i + 1 < len(s) and s[i + 1] == "'":
                # &'C  -- the character C, by its EBCDIC/ASCII value
                out.append(("LIT", ord(s[i + 2]))); i += 3; continue
            m = re.match(r"[A-Za-z_][A-Za-z0-9_]*", s[i + 1:])
            if m:
                out.append(("SYM", m.group(0))); i += 1 + m.end(); continue
        if c.isdigit():
            m = re.match(r'\d+', s[i:])
            out.append(("NUM", int(m.group(0)))); i += m.end(); continue
        if c.isalpha() or c == '_':
            m = re.match(r'[A-Za-z_][A-Za-z0-9_]*', s[i:])
            out.append(("ID", m.group(0))); i += m.end(); continue
        out.append(("OP", c)); i += 1
    return out


def parse(path):
    """Parse one source file.  Returns (items, symbols, unknowns)."""
    items, syms, unknown = [], {}, []
    lines = open(path, errors='replace').read().splitlines()
    for lineno, raw in enumerate(lines, 1):
        # A comment runs to end of line and may follow code.  Three characters
        # introduce one: `*`, `!` and `;`.
        #
        # `;` was missing.  The grammar note above lists only `*`, and this
        # function handled `*` and `!`, so a `;` was folded into the OPERAND:
        # `CLR R3; R3=CURRENT STREAM` parsed its operand as
        # "R3; R3=CURRENT STREAM" and then failed on the tail, which surfaced as
        # "unrecognised address expression" pointing at the comment rather than
        # at the real problem.
        #
        # The EMAS CHOP sources are unaffected -- they contain no `;` outside a
        # `*` comment -- so the 789-word decoder-conformance stream does not
        # change.  `emas2/emas2/deimos/new/perm2s.asm` uses it on almost every
        # line, which is how this showed up: all 19 of its instructions failed to
        # encode, and 3 of them for this reason alone rather than for the missing
        # register names the rest were failing on.
        cut = -1
        for ch in ('*', '!', ';'):
            x = raw.find(ch)
            if x >= 0 and (cut < 0 or x < cut):
                cut = x
        code = (raw[:cut] if cut >= 0 else raw).rstrip()
        if not code.strip():
            continue
        # a label is a token in column 1 that is not a directive or mnemonic
        lead = code[0]
        label = None
        if not lead.isspace() and not lead.isdigit() and lead not in "'&(":
            m = re.match(r'([A-Za-z_][A-Za-z0-9_]*)\s*', code)
            if m and m.group(1) not in DIRECTIVES and \
               m.group(1) not in DECL_WORDS and \
               m.group(1) not in ORDER and m.group(1) not in JUMP_MACROS:
                label = m.group(1); code = code[m.end():]
        toks = code.strip()
        if not toks:
            if label:
                syms[label] = Sym(label, len(items), 0, 'label')
            continue
        # &SYM EQU expr   (may appear with no leading space)
        m = re.match(r"&([A-Za-z0-9_]+)\s+EQU\s+(.*)$", toks)
        if m:
            unknown.append(('EQU', m.group(1), m.group(2), lineno))
            if label: syms[label] = Sym(label, len(items), 0, 'label')
            continue
        first = toks.split()[0].rstrip(',')
        if first in DIRECTIVES:
            items.append(('DIR', first, toks, lineno))
            if label: syms[label] = Sym(label, len(items), 0, 'label')
            continue
        # LABEL WORD expr -- and the REPEAT form `WORD(n) expr`, which emits n
        # items.
        #
        # THE COUNT IS NOT DECORATION, and reading it as part of the value was a
        # real defect.  stboot1s.asm and sysboot1s.asm use `WORD(4) 0` and
        # `WORD(24) X'FACEFACE'` to pad from word 4 up to word 32 -- which is
        # exactly where PSD 9.3 puts the initial register block, and where the
        # sources put their `*INITIAL REGISTER VALUES` comment.  With the count
        # taken as the value the image emitted ONE word of 4 and ONE word of 24,
        # so the register block landed at word 6, LSTB at word 23 instead of 49,
        # and every later label was 26 words early: the assembler reported
        # "0 errors" on an image that could not have booted.  (The trailing
        # `0` was swallowed by the old regex, so this was invisible in the
        # source and only showed up in the listing.)
        m = re.match(r'^(WORD|LWORD|BYTE|VECT|BIT|FIELD|ACODE|STRING)\b\s*'
                     r'(?:\(\s*([^()]+?)\s*\)(?=\s))?\s*(.*?)\s*$', toks)
        if m and (label or m.group(1) in DECL_WORDS):
            kind = m.group(1)
            count = m.group(2) or '1'
            expr = m.group(3)
            if label: syms[label] = Sym(label, len(items), 0, 'data')
            items.append(('DATA', kind, label, expr, lineno, count))
            continue
        # instruction
        m = re.match(r'([A-Z][A-Z0-9]*)(?:\.([A-Za-z]{1,3}))?\s*(.*)$', toks)
        if m and (m.group(1) in ORDER or m.group(1) in JUMP_MACROS):
            mn, var, rest = m.group(1), m.group(2), m.group(3)
            if label: syms[label] = Sym(label, len(items), 0, 'label')
            items.append(('INS', mn, var, rest, lineno))
            continue
        unknown.append(('LINE', toks, None, lineno))
        if label: syms[label] = Sym(label, len(items), 0, 'label')
    return items, syms, unknown


# ---------------------------------------------------------------------------
#  Encoder
# ---------------------------------------------------------------------------
# PSD 2.5.1 6.3.2 operand matrix, mapped to the assembler's variant letters.
# k" = the register/space the operand is reached through, k' = direct (0),
# indirect via DR (1), indirect via a descriptor in store (2), or that
# modified by B (3).
# k" by register, from the row labels of the matrix at SFL.md 5.3.  Kept apart
# from VARIANT because the `.I<reg>` aliases need the register's row, and
# VARIANT is keyed by spelling.
_REG_KDOUBLE = {'L': 2, 'X': 3, 'P': 4, 'C': 5, 'T': 6, 'B': 7}
VARIANT = {
    None:  (0, 0), '.D':  (0, 1), '.G':  (0, 2), '.GB': (0, 3),
    '.L':  (2, 0), '.DL': (2, 1), '.I':  (2, 2), '.MI': (2, 3),
    '.X':  (3, 0), '.DX': (3, 1), '.IX': (3, 2), '.MIX': (3, 3),
    '.P':  (4, 0), '.DP': (4, 1), '.IP': (4, 2), '.MIP': (4, 3),
    '.C':  (5, 0), '.DC': (5, 1), '.IC': (5, 2), '.MIC': (5, 3),
    '.T':  (6, 0), '.DT': (6, 1), '.IT': (6, 2), '.MIT': (6, 3),
    '.B':  (7, 0), '.MD': (7, 3),
}
# The card spells the store-indirect forms with the register letter spelled out --
# `.IL`, `.IX`, `.IP`, `.IC`, `.IS`, `.IT` -- where VARIANT above keys them as a
# plain `.I` (SFL.md 5.3: "the card spells those `.IL`, `.IX`, `.IP`, `.IC`,
# `.IS`, `.IT` and their `.M` variants, and EMAS writes them as plain `.I`").
# They are aliases rather than new entries, so the table stays one source of
# truth; without them `.IL 4` was rejected as an undefined symbol named IL.
#
# The trailing letter is the REGISTER, not decoration, so the alias takes that
# register's k" and only the k' from `.I` -- mapping all of them onto `.I`'s
# (2,2) would have made `.IT` address LNB.  k' = 2 is the descriptor-in-store
# column of the matrix at SFL.md 5.3, and the `.M` spellings are its k' = 3
# column, `+B`.
#
# `.IS` is the image store, which is k" = 0 -- the card's `mn.G`/`mn.GB` in the
# direct column and `(.IS location N)` in the indirect one, per the same section.
VARIANT['.IS'] = (0, 2)
VARIANT['.MIS'] = (0, 3)
for _reg in ('L', 'X', 'P', 'C', 'T'):
    VARIANT['.I' + _reg] = (_REG_KDOUBLE[_reg], 2)
    VARIANT['.MI' + _reg] = (_REG_KDOUBLE[_reg], 3)
del _reg
# k" = 6 and 7 are the 16-BIT forms (Order Code 1.8), and they carry no N: the
# operand is the top-of-stack item or B.
K2_16BIT = (6, 7)

# The variant letter at the head of an OPERAND, and the rest of it.  One or two
# letters, because the indirect forms are spelled `.I`, `.IL`, `.MI`, `.MIX`,
# `.IT`, `.MIC` and so on (SFL.md 5.3 lists the card's own `.IL`/`.IX`/`.IP`/
# `.IC`/`.IS`/`.IT` and their `.M` variants, and notes that EMAS writes them as
# a plain `.I`).  The letter is only a variant if it is one VARIANT knows --
# otherwise it is a symbol that happens to start with a dot, and treating it as
# a register would silently change the meaning of the instruction.
_OPERAND_VARIANT = re.compile(r'^\.([A-Z]{1,3})\s*(.*)$', re.S)

# A bare *symbol* is a store address; a bare *number* is a literal.  297 of the
# 377 instruction operands in the three real 2900 sources in this snapshot
# (dboot22s, stboot1s, sysboot1s) are a symbol with no variant letter --
# `LSS TM`, `ST BLOCKS`, `AND CCMASK`, `NEQ SKIPD`, `CPB &P4SACINT` -- and
# every one of the 80 numeric ones is a literal: `LSS -1`, `USH -16`, `IAD
# X'1000'`, `ISB 1`.  The manual gives the same answer from the other side
# (Order Code 1.15): `R'name` is "the LNB-relative word displacement", so a
# symbol's value is already a displacement in the L-number bank, and the default
# form for one is `(LNB+R'name)` -- k" = 2.
#
# So the *presence of a symbol with storage* is what chooses the operand area,
# and the number in N is that symbol's displacement.  Reading every bare
# operand as a literal (`VARIANT[None] = (0, 0)`) makes `ST BLOCKS` store into
# the address BLOCKS rather than into the word BLOCKS names: a wrong program
# that assembles cleanly and decodes cleanly.
#
# An EQUATE is the other half of the rule and is deliberately kept out of it:
# an equate has no storage, so it names a *value*, and `IAD LIMIT` with
# `LIMIT EQU 1000` is the same word as `IAD X'1000'`.  `syms` and `equs` are
# separate tables precisely so that the two can be told apart here.
K_AREA_LITERAL = 0
K_AREA_LNB = 2

CODE7 = {mn: int(cv, 16) >> 1 for mn, (cv, _t) in ORDER.items()}


def operand_names_storage(text, syms, equs):
    """True when `text` names a symbol that has storage.

    Storage means the symbol is a label, so the operand is the word it names.
    A name that is only an equate, and any expression over numbers, is a
    value.
    """
    try:
        toks = tokenize_expr(text)
    except ExprError:
        return False
    return any(kind == 'ID' and v in syms and v not in equs
               for kind, v in toks)


# The k field of a 32-bit primary is 3, not 0.
#
# `!` in the oracle's IMP80 source is OR, not shift -- `JJ=JJ!1<<(KK-1)`,
# `AH1=AH1!1<<25`, `DOTS=DOTS!1` and `OPMASK=OPMASK!1<<17` are all unambiguous
# ORs, and the same operator is used throughout.  That settles the two long-form
# emitters, which both set BOTH k bits rather than one:
#
#   imp8004.imp:1831  PF1       CODE(PPCURR)=OPCODE!1              -> bit 24
#   imp8004.imp:1832  PF1       CODE(PPCURR+1)=X'80'!KP<<5!...     -> bit 23
#   imp8004.imp:1890  PSORLF1   CODE(PPCURR)=OPCODE!1              -> bit 24
#   imp8004.imp:1891  PSORLF1   CODE(PPCURR+1)=((4!KP)<<3!KPP)<<2! -> bit 23
#
# In PSORLF1, 4!KP is 4 or KP, whose bit 2 is always set and always lands on
# bit 23, so the two sites agree independently.  Both are the `USE IMP=YES`
# branch, i.e. the 2900 itself.  Two more oracle sites use the same marker
# explicitly: PPJ plants `INSTRN=CODE<<24!3<<23` (imp8004.imp:9512) and the
# short-form encoder uses 3<<7.  So k = 3 in all four places it appears.
#
# k = 3 is K_FURTHER, "decode k' and k\" as well" (Order Code 1.8), which is
# what a primary with both fields populated means.  It is inert in the decoder
# unless k\" is also 1: cpu_probe_instruction (src/cpu.c:1448) and cpu_step
# (:1666) both gate the opcode-extension table on K_FURTHER *and*
# K2_UNASSIGNED, and no primary in the corpus carries k\" = 1, so no word
# changes meaning.  enc_tertiary keeps its own layout, matching imp8004.imp:1936
# where JCC plants (MASK&7)<<5 with no marker.
K_PRIMARY32 = 3
# The same value under the name the length rule needs.  src/cpu.c carries both:
# K_FURTHER (:7558) is 3, and it is the k value meaning "decode k' and k" as
# well", i.e. the only case in which a k" field exists to be read at all.
K_FURTHER = 3


def enc32(code7, k, kp, kd, n):
    """A 32-bit function: function 7 | k 2 | k' 2 | k" 3 | N 18 (bits 31..0)."""
    return ((code7 & 0x7F) << 25 | (k & 3) << 23 | (kp & 3) << 21 |
            (kd & 7) << 18 | (n & 0x3FFFF)) & 0xFFFFFFFF


def enc16(code7, kp, kd):
    """A 16-bit function: function 7 | k 2 | n 7 (bits 15..0), or with k = 3
    the further-decode pair k' 2 | k" 3, leaving bits 1-0 spare.  VERIFIED
    only for the literal case; see the note in the test suite.

    The word is returned BARE, i.e. in the low 16 bits, and the caller places
    it: tools/emas_conformance.py shifts it into the top halfword of the 32-bit
    fetch, which is where Order Code 1.8 puts a 16-bit instruction ("k" = 6,7;
    bits 14-15 are zero").  Left-justifying it HERE as well made the producer
    shift a second time and report the length as 32.

    That was this function's one real hazard and it is worth writing down: read
    raw `enc16` output without the caller's placement and none of the five
    16-bit forms resolves -- TOS, DR+TOS, (TOS), (TOS)+B and B all decode from
    the high half, because the emulator takes the function code from bits 31..25
    and k" from 20..18, and in a bare 16-bit value those bits are the operand.
    """
    return ((code7 & 0x7F) << 9 | (3 & 3) << 7 | (kp & 3) << 5 | (kd & 7) << 2) & 0xFFFF

# ---------------------------------------------------------------------------
#  The PSF1 short form -- the 16-bit PRIMARY
# ---------------------------------------------------------------------------
# A 16-bit primary is a DIFFERENT encoding from enc16's, which is the k = 3,
# k" = 6/7 mechanism and always says so in k.  This one has no k' and no k":
# `k` is the operand-area selector itself and the whole operand is a 7-bit `n`.
#
#     function 7 (word bits 15..9) | k 2 (bits 8..7) | n 7 (bits 6..0)
#
# SFL.md 3.1 (fig 5) states that layout and 3.2 works three of them through in
# hexadecimal -- the manual prints the bytes, which is the strongest check
# available and the one the test below uses.  The oracle is `PSF1`
# (imp8004.imp:1781):
#
#     %ROUTINE PSF1(%INTEGER OPCODE,K,N)
#     !*       PLANT THE HALFWORD FORMS OF PRIMARY FORMAT NR INSTRNS         *
#     !*       IF N IS TOO LARGE FOR THE SHORT FORM PF1 IS CALLED TO PLANT   *
#     !*       THE CORRESPONDING LONG FORM                                   *
#           %IF (K=0 %AND -64<=N<=63) %OR (K#0 %AND 0<=N<=511) %START
#              %IF K#0 %THEN N=N//4
#              CODE(PPCURR)  = OPCODE!K>>1
#              CODE(PPCURR+1)= (K&1)<<7!N&127
#              PPCURR=PPCURR+2
#              CA=CA+2
#           %FINISH %ELSE %START
#              %IF K=0 %THEN KPP=0 %ELSE KPP=2
#              PF1(OPCODE,K>>1<<1,KPP,N)
#           %FINISH
#
# `OPCODE` arrives as the 7-bit function code shifted left one, which is why the
# low bit of the leading byte is free for `K>>1` (the oracle asserts
# `OPCODE&1=0`).  `K#0` divides N by four because a `.L`/`.IL` displacement is a
# WORD offset, which is also why the bound is 511 and not 127: 511//4 = 127, the
# largest 7-bit `n`.  SFL.md 5.1 states the same two ranges from the other end --
# `k = 00` is "a signed 7-bit integer, -64 < n < +63" and `k = 01` is "n
# unsigned, 0 <= n < 127".
#
# NOTE that the manual's `n` and the oracle's `N` are in different units and
# this is where that gets stated: the manual's `LB .L 8` has `n` = 8 in the
# FIELD, while the oracle's `PSF1(LB,1,N)` takes a BYTE displacement and halves
# it twice.  `enc16_primary` takes the field value; `short_primary_n` takes the
# byte displacement.  Passing one where the other belongs is a factor of four
# and a valid-looking word, so they are two functions rather than one.
PSF1_K0_MIN, PSF1_K0_MAX = -64, 63
PSF1_K_MAX = 511


def enc16_primary(code7, k, n):
    """The PSF1 short form of a primary: function 7 | k 2 | n 7, in the LOW 16
    bits -- `enc16`'s convention, because the caller places it (Order Code 1.8
    keeps a 16-bit instruction in the top half of the 32-bit fetch).

    `n` is the FIELD value, which is what the manual prints.  All three of
    SFL.md 3.2's worked examples come back exactly, and the test asserts them:

        enc16_primary(0x3D, 0, -19) == 0x7A6D   # `LB -19`
        enc16_primary(0x3D, 1,   8) == 0x7A88   # `LB .L 8`
        enc16_primary(0x3D, 2,   5) == 0x7B05   # `LB .IL 5`

    The third is the manual's own typo.  It prints `k = 10` binary, which sets
    manual bit 7 = word bit 8 and flips the leading byte from 7A to 7B; the
    correct encoding is 7B05, and SFL.md 3.2 records the correction.  So this
    function reproduces what the manual MEANT on all three, not what it printed
    on two.
    """
    return ((code7 & 0x7F) << 9 | (k & 3) << 7 | (n & 0x7F)) & 0xFFFF


def short_primary_n(k, n_bytes):
    """The 7-bit `n` a PSF1 short form would carry for this operand, or None.

    None means "plant the long form instead".  That is a DECISION, not a
    failure: PSF1 does exactly this (imp8004.imp:1807, `PF1(OPCODE,...)`), and
    it is why `PSF1` is called at 292 sites against `PF1`'s 267 -- each call site
    names the form it wants and the value can still force the long one.

    `n_bytes` is a BYTE displacement, and the two ranges are the oracle's own:

        k = 0   a signed literal, -64..63 (SFL.md 5.1) -- no scaling
        k = 1,2 an L-number-bank displacement in 0..511 BYTES, stored in WORDS,
                so the field is `n_bytes // 4` and 511//4 = 127 is the largest
                value the 7-bit field can hold

    So `short_primary_n(1, 32) == 8` and
    `enc16_primary(0x3D, 1, short_primary_n(1, 32)) == 0x7A88`, which is the
    manual's `LB .L 8` reached from the byte side.  Getting the scaling wrong is
    a factor of four in a word that still decodes, which is why this is one
    function and not three inline divisions.
    """
    if k == 0:
        return (n_bytes & 0x7F) if PSF1_K0_MIN <= n_bytes <= PSF1_K0_MAX else None
    if 0 <= n_bytes <= PSF1_K_MAX:
        return (n_bytes // 4) & 0x7F
    return None


def instruction_length(word, form_type):
    """The encoded length of `word`, in bytes: 4 or 2.

    THE PRIMARY RULE DECODES `k` FIRST.  This function used to read `k"` alone
    for a primary, which is right only when `k = 3` -- and `k = 3` is exactly the
    case in which `k'` and `k"` exist at all (SFL.md 5.1: `k = 3` is "further
    decode required (into k' and k")"):

        primary (SFL.md 5.1, Order Code 1.8, fig 5):

            k = 0, 1, 2   the operand is a 7-bit `n`          ->  2 bytes
            k = 3         `k"` = 0..5 is a 32-bit function,
                          6 or 7 a 16-bit one                ->  4 or 2

        tertiary (SFL.md 7, fig 13): there is no `k`.  Manual bits 11-13 are the
            `k"` field directly, and the table gives `k" = 110` as "implies a
            16-bit instruction" and `k" = 010` as "as 000, 32-bit instruction".
            So the `k"`-only reading IS the tertiary rule, which is why this
            branch looks like the primary `k"` split.

        secondary (SFL.md 6): its own `q` bit, word bit 23 -- q = 0 is 16-bit,
            q = 1 32-bit.

    `form_type` is `'S'` for secondary, `'T'` for tertiary, anything else
    primary, matching the second field of `ORDER` and of `sema.ORDER_CODE`.

    The primary rule is `cpu_insn_is32` (src/cpu.c:9650), which `cpu_step` and
    `cpu_decode_word` both use, so `tests/decode_conformance.c` -- which now
    asks the decoder rather than recomputing -- compares every conformance word
    against this rule rather than against a second hand-copy of it.

    **The two rules are not the same rule, and that is the correction.**  The
    k-decode-first reading is the emulator's and is right for a primary; the
    `k"`-only reading is right for a tertiary, where `cpu_insn_is32` returns
    32 bits for every word and so is wrong for a tertiary `k" = 6` (no word in
    the corpus has one -- `encode_ins` plants every JCC/JAT/JAF with kd = 0 --
    so the two rules have never met there).  Reading `k"` alone for a primary is
    right only while every primary has `k = 3`, which is true of everything
    `encode_ins` plants and false of every `PSF1` short form (imp8004.imp:1781),
    where `k` is the operand-area selector K = 0, 1 or 2.  That is the one case
    that matters here: a `PSF1` short form read as 4 bytes is the mislay
    `sema._verify_word_lengths` exists to refuse, and under the old rule it
    could not see one.

    So the length is a property of the *word*, not of `k"`, and the manual's own
    worked examples are in the test: `LB -19` is `#7A6D` (SFL.md 3.2), k = 0,
    and its `k"` bits are really the low halfword.  That word is `0x7A6D0000`
    placed where the machine keeps a 16-bit instruction, and the decoder returns
    16 bits for it (`printf '0 7A6D0000 7A P 16' | ./decode_conformance` passes)
    while this function used to say 4 bytes.

    It lives here rather than only in the C decoder because the *encoder* is the
    other end of the same fact: `encode_ins` chooses `enc16` or `enc32` when it
    plants a word, and a consumer that wants the length back has to compute it
    the same way.

    The historical IMP80 prototype had no caller for the short answer at
    retirement; its `_emit` path only planted k = 3 primaries, so its
    four-nibble step was exact for its own emitted words. Any future assembler
    construct that plants a `PSF1` short form must account for the archived
    EMAS compiler's two-nibble code-pointer advance for those forms.
    """
    if form_type == 'S':
        return 4 if (word & (1 << 23)) else 2
    if form_type == 'T':
        return 4 if ((word >> 18) & 7) < 6 else 2
    # Primary: the k-decode comes first, and k < 3 leaves no k' or k" to read.
    if ((word >> 23) & 3) != K_FURTHER:
        return 2
    return 4 if ((word >> 18) & 7) not in K2_16BIT else 2


def enc_tertiary(code7, mask, n, kd=0):
    """Tertiary: function 7 | MASK 4 (bits 24-21) | k" 3 (bits 20-18) | N 18."""
    return ((code7 & 0x7F) << 25 | (mask & 0xF) << 21 | (kd & 7) << 18 |
            (n & 0x3FFFF)) & 0xFFFFFFFF


def enc_secondary(code7, h, q, n, mask=0, filler=0):
    """Secondary (Order Code 1.13, PSD 6.3.3): function 7 | h 1 | q 1 | n 7 |
    MASK 8 | LITERAL/FILLER 8.  h = 0 means the byte count is n+1."""
    return ((code7 & 0x7F) << 25 | (h & 1) << 24 | (q & 1) << 23 |
            (n & 0x7F) << 16 | (mask & 0xFF) << 8 | (filler & 0xFF)) & 0xFFFFFFFF


def enc_ext(code, n, kp=0):
    """An emulator extension: a borrowed code carrying the UNASSIGNED operand
    form k = 3, k" = 1 (Order Code error 12.4, card p.5, PSD 6.3.2)."""
    return ((code >> 1 & 0x7F) << 25 | 3 << 23 | (kp & 3) << 21 |
            1 << 18 | (n & 0x3FFFF)) & 0xFFFFFFFF


# ---------------------------------------------------------------------------
#  Expression evaluation
# ---------------------------------------------------------------------------
class ExprError(Exception):
    pass


class Unresolved(ExprError):
    """A name the module does not define: a PROC parameter or an external.
    The corpus's `%PROC S#PRIMEBASE(%INT OPSYS,ACOMREG)` form puts these in
    operand position, so they are reported rather than treated as errors."""
    pass


def check_operand_shape(text, syms, equs):
    """Refuse anything this encoder does not fully understand.

    Without this the evaluator silently accepted `X'18007000'/X'8000'` as a
    division and produced a literal instead of the indirect form, so the
    corpus assembled with no diagnostics and four instructions were wrong.
    A conformance run that cannot fail is worse than none."""
    if not text.strip():
        return
    if '/' in text:
        raise ExprError("modifier form 'a/b' is not implemented")
    t = tokenize_expr(text)
    for kind, v in t:
        if kind == 'ID' and v not in syms and v not in equs:
            raise Unresolved('external ' + v)
    # the token stream must be a well-formed expression
    evaluate(text, syms, 0, equs)


def _binop(a, b, op):
    if op == '+':  return a + b
    if op == '-':  return a - b
    if op == '*':  return a * b
    if op == '/':
        # `if b else 0` turned a division by zero into the literal 0 -- an
        # "error path returns a default" that then produced an ENCODABLE word,
        # so a typo'd constant assembled successfully to the wrong address.
        # Measured: evaluate('1/0') == 0.  check_operand_shape calls evaluate as
        # its well-formedness gate, so that 0 is what reached words[].
        if b == 0:
            raise ExprError('division by zero in an assembly-time expression')
        # `//` FLOORS, and the card truncates toward zero, so `-7/2` must be -3
        # and `a // b` gives -4.  Corrected here rather than left to a caller.
        q = abs(a) // abs(b)
        return q if (a < 0) == (b < 0) else -q
    if op == '&':  return a & b
    if op == '|':  return a | b
    if op == '^':  return a ^ b
    raise ExprError('operator ' + op)


def evaluate(expr, syms, pc, equs, allow_undef=False):
    """Evaluate one expression against a symbol table.  REL is a symbol's word
    address, SYM its value, so `R'PC - R'LNB` is a word difference and `SR 2`
    turns it into a byte offset."""
    t = tokenize_expr(expr)
    pos = [0]

    def peek():
        return t[pos[0]] if pos[0] < len(t) else (None, None)

    def take():
        v = peek(); pos[0] += 1; return v

    def primary():
        kind, v = take()
        if kind == 'NUM':  return v
        if kind == 'HEX':  return v
        if kind == 'LIT':  return v
        if kind == 'NUM':  return v
        if kind == 'SYM':
            if v in equs:  return equs[v]
            if v in syms:  return syms[v].addr
            if allow_undef: return 0
            raise ExprError('undefined symbol &' + v)
        if kind == 'REL':
            if v in syms:  return syms[v].addr
            if allow_undef: return 0
            raise ExprError("undefined label R'" + v)
        if kind == 'ID':
            # a bare label name, as used for jump targets and STORE operands
            if v in equs:  return equs[v]
            if v in syms:  return syms[v].addr
            if allow_undef: return 0
            raise ExprError('undefined label ' + v)
        if kind == 'OP' and v == '(':
            e = expr_or()
            k2, v2 = take()
            if not (k2 == 'OP' and v2 == ')'):
                raise ExprError('expected )')
            return e
        if kind == 'OP' and v == '-':
            return -primary()
        raise ExprError('unexpected token %r' % ((kind, v),))

    def expr_or():
        e = primary()
        while True:
            k2, v2 = peek()
            if k2 == 'ID' and v2 in ('SR', 'SL'):
                take(); sh = primary()
                e = e >> sh if v2 == 'SR' else (e << sh)
            elif k2 == 'OP' and v2 in '+-*/&|^':
                take(); e = _binop(e, primary(), v2)
            else:
                return e

    return expr_or()


class Image(dict):
    """A program image: byte address -> value.  `width[addr]` is the length in
    bytes (2 or 4) of the item stored at addr.  It is a dict, so a consumer
    that reads it by address still works; image_tokens() and image_bytes() are
    the forms the emulator loads."""

    def __init__(self):
        super().__init__()
        self.width = {}

    def put(self, addr, value, width):
        self[addr] = value & ((1 << (8 * width)) - 1)
        self.width[addr] = width

    def end(self):
        return max((a + self.width[a] for a in self), default=0)


def _align4(a):
    return (a + 3) & ~3


def image_tokens(img):
    """The image as hex tokens in address order: 8 digits for a 4-byte item,
    4 for a 2-byte one, and 0000 for each halfword of gap.  The emulator's
    loader places each token at the next byte address, so the stream is packed.
    """
    out, pos = [], 0
    for a in sorted(img):
        gap = a - pos
        if gap < 0 or gap % 2:
            raise ValueError('image item at %d overlaps or is misaligned' % a)
        out += ['0000'] * (gap // 2)
        w = img.width[a]
        out.append('%0*X' % (2 * w, img[a]))
        pos = a + w
    return out


def image_bytes(img):
    """The image as big-endian bytes from address 0, gaps zero-filled."""
    buf = bytearray(img.end())
    for a in sorted(img):
        w = img.width[a]
        buf[a:a + w] = (img[a] & ((1 << (8 * w)) - 1)).to_bytes(w, 'big')
    return bytes(buf)


def assemble(path, verbose=False):
    """Two-pass assembly of one file, with BYTE addresses.

    An instruction is 2 or 4 bytes, so an address depends on the lengths before
    it, and a short form's length can depend on a label further on.  Layout
    therefore iterates to a fixed point: addresses from the current lengths,
    then lengths and equates from those addresses, until nothing changes.  WORD
    data is aligned to a 4-byte boundary.  Returns (image, symbols, diagnostics,
    equs), where image is an Image.  Diagnostics are (lineno, message, text).
    """
    items, syms, unknown = parse(path)
    for i, it in enumerate(items):
        if it[0] == 'DIR' and it[2].startswith('END'):
            items = items[:i]
            break
    eqexpr = {}
    for kind, name, expr, lineno in unknown:
        if kind == 'EQU':
            eqexpr[name] = expr
    # parse() recorded each label as the index of the item it precedes.
    label_index = {name: s.addr for name, s in syms.items()}
    n_items = len(items)
    addr = [0] * (n_items + 1)
    size = [4 if it[0] == 'INS' else 0 for it in items]
    equs = {}

    def solve_equs():
        # The equates reference labels, and labels move with the layout, so
        # re-solve them each time the addresses change.
        for _ in range(8):
            for name, expr in eqexpr.items():
                try:
                    equs[name] = evaluate(expr, syms, 0, equs, allow_undef=True)
                except ExprError:
                    pass

    def place():
        a = 0
        for i, it in enumerate(items):
            # ORG X'nnnn' sets the location counter (historical location areas,
            # e.g. ORG X'14000' before the third hole in dboot22s.asm).
            if it[0] == 'DIR' and it[1] == 'ORG':
                m = re.search(r"X'([0-9A-Fa-f]+)'", it[2])
                if m:
                    a = int(m.group(1), 16)
                addr[i] = a
                continue
            if it[0] == 'DATA':
                a = _align4(a)
            addr[i] = a
            a += size[i]
        addr[n_items] = a
        for name, idx in label_index.items():
            syms[name].addr = addr[idx]

    converged = False
    for _ in range(64):
        place()
        solve_equs()
        changed = False
        for i, it in enumerate(items):
            if it[0] == 'DATA':
                _, kind, label, expr, lineno, cexpr = it
                try:
                    count = evaluate(cexpr, syms, addr[i], equs)
                except ExprError:
                    count = 1
                new = count * (8 if kind == 'LWORD' else 4)
            elif it[0] == 'INS':
                _, mn, var, ops, lineno = it
                LAST_LENGTH[0] = 4
                del LAST_EXTENTS[:]
                try:
                    _w = encode_ins(mn, var, ops, syms, addr[i], equs)
                    _fix_bare16(_w)
                    new = LAST_LENGTH[0]
                except ExprError:
                    new = 4
            else:
                continue
            if new != size[i]:
                size[i] = new
                changed = True
        if not changed:
            converged = True
            break
    diag = []
    if not converged:
        diag.append((0, 'layout did not reach a fixed point', path))
    place()
    solve_equs()

    # `LD a/b` (extent/value, see the note at EXTENT_RE): the load of a 64-bit
    # descriptor word pair.  The pair {a, b} is placed as an 8-byte constant after
    # the code and the instruction loads it PC-relative (target = PC + 2*N, PC the
    # instruction's own address, SFL.md 777 and the JLK note in cpu.c).
    pool = []
    pool_base = _align4(addr[n_items])
    ext_index = {}
    for i, it in enumerate(items):
        if it[0] == 'INS' and it[1] == 'LD' and not it[2]:
            m = EXTENT_RE.match(it[3])
            if m:
                try:
                    hi = evaluate(m.group(1), syms, addr[i], equs)
                    lo = evaluate(m.group(2), syms, addr[i], equs)
                except ExprError as e:
                    continue
                ext_index[i] = len(pool)
                pool.append((hi, lo))

    img = Image()
    for i, it in enumerate(items):
        if it[0] == 'DATA':
            _, kind, label, expr, lineno, cexpr = it
            unit = 8 if kind == 'LWORD' else 4
            try:
                count = evaluate(cexpr, syms, addr[i], equs)
            except ExprError as e:
                diag.append((lineno, str(e), cexpr))
                count = 1
            for k in range(count):
                a = addr[i] + k * unit
                try:
                    v = evaluate(expr, syms, a, equs)
                except ExprError as e:
                    diag.append((lineno, str(e), expr))
                    v = 0
                if kind == 'LWORD':
                    img.put(a, v >> 32, 4)
                    img.put(a + 4, v, 4)
                else:
                    img.put(a, v, 4)
        elif it[0] == 'INS' and i in ext_index:
            _, mn, var, ops, lineno = it
            target = pool_base + 8 * ext_index[i]
            n = (target - addr[i]) // 2
            img.put(addr[i], enc32(CODE7['LD'], K_PRIMARY32, 0, 4, n), 4)
        elif it[0] == 'INS':
            _, mn, var, ops, lineno = it
            text = mn + (('.' + var) if var else '') + ' ' + ops
            LAST_LENGTH[0] = 4
            del LAST_EXTENTS[:]
            w = None
            try:
                w = encode_ins(mn, var, ops, syms, addr[i], equs)
                if w is None:
                    diag.append((lineno, 'form not implemented', text))
            except Unresolved as e:
                diag.append((lineno, 'unresolved external: ' + str(e), text))
            except ExprError as e:
                diag.append((lineno, str(e), text))
            if w is not None:
                _fix_bare16(w)
                if LAST_LENGTH[0] != size[i]:
                    diag.append((lineno, 'length changed after layout', text))
                img.put(addr[i], w, LAST_LENGTH[0])
            for ext, val in LAST_EXTENTS:
                diag.append((lineno, 'extent %s dropped (loaded %s)' % (ext, val),
                             text))
    for k, (hi, lo) in enumerate(pool):
        img.put(pool_base + 8 * k, hi, 4)
        img.put(pool_base + 8 * k + 4, lo, 4)
    return img, syms, diag, equs


def _split_ops(s):
    return [x.strip() for x in s.split(',')] if s.strip() else []


# The `extent/value` operand modifier, e.g. `LD X'18007000'/X'8000'`.
#
# This is a CHOP translator construct, not a 2900 addressing form: the machine
# forms are k'/k" (Order Code 1.9-1.11) and none of them carries a count, so
# the pre-slash word can never reach the instruction encoding.  What it means is
# fixed by the DBOOT arithmetic, where the post-slash value is the literal
# loaded and the `IAD` that follows produces the address its comment names:
#
#     MOVE LD X'18007000'/X'8000'  * TO X'8000'
#          IAD X'D000'             *FROM X'15000'      0x8000+0xD000 = 0x15000
#          MV
#          LD X'18017000'/X'F000'  * TO X'F000'
#          IAD X'11000'            * FROM X'20000'     0xF000+0x11000 = 0x20000
#
# Both post-IAD results match the "FROM" comment exactly, so `extent/value` is
# an extent (the block the following block move covers) over the loaded value.
# `LSD X'18001000'/0` with the neighbouring `UAD X'3E000'` is the same form.
EXTENT_RE = re.compile(r"^\s*([^/\s]+)\s*/\s*(\S+)\s*$")

# Extents stripped by the most recent encode_ins call, so assemble() can list
# them.  Division is not an implemented operand operator either, so the two
# readings are not distinguishable from the text alone; recording every strip
# keeps the decision auditable rather than silent.
LAST_EXTENTS = []
# Length in bytes of the instruction the last encode_ins call produced (2 or
# 4).  Set by encode_ins itself, read by assemble() when it lays out addresses.
LAST_LENGTH = [4]


def _fix_bare16(w):
    """enc16 returns a BARE 16-bit word (bits 15..0) without setting the length, so a bare `.T`/`.B`/(TOS) form was laid
    out as the 4 bytes `0000 xxxx`; the CPU then ran the first halfword as an illegal opcode 0x00 (dboot22s's dual-OCP
    path, `ST.B` at OVERLAYS, never ran until a second OCP was configured).  A 32-bit function can never have an
    all-zero top halfword (function code 0 is not assigned), so a word that fits in 16 bits is a 16-bit instruction.
    Opt-in (EMAS_ASM_BARE16=1): tools/make_stape.py re-encodes these forms from the old 4-byte layout for the S series."""
    if w is not None and 0 <= w <= 0xFFFF and LAST_LENGTH[0] == 4 and os.environ.get('EMAS_ASM_BARE16'):
        LAST_LENGTH[0] = 2


def split_extent(op):
    """Split `extent/value` into (extent, value).  `extent` is None otherwise."""
    m = EXTENT_RE.match(op)
    if not m:
        return None, op
    return m.group(1), m.group(2)


# An explicit address expression names the register the operand is reached
# through.  PSD 2.5.1 6.3.2 gives the forms; the assembler dialect writes them
# out longhand instead of using the .L / .X / .P / .C / .T / .B variants:
#   N                 a literal                k"=0 k'=0
#   (DR+N)            via DR                  k"=0 k'=1
#   (LNB+N)           the local name space    k"=2 k'=0
#   (DR+(LNB+N))      via DR, LNB relative     k"=2 k'=1
#   ((LNB+N))         a descriptor in store   k"=2 k'=2
#   ((LNB+N)+B)       ...modified by B        k"=2 k'=3
#   (XNB+N) (PC+N) (CTB+N)   k"=3, 4, 5
#   (TOS)             top of stack            k"=6
#   B                 the B register          k"=7
#   @(DR)             indirect through DR: the same as (DR+0)
_ADDR_RE = re.compile(r'^\(\s*(?:DR\s*\+\s*)?(.*)\s*\)$', re.S)

# The registers that have a store-indirect longhand `((REG+N))`, and their k".
# The matrix at SFL.md 5.3 gives that column for k" = 2,3,4,5 only; k" = 6 and 7
# are the 16-bit rows, which carry no N, and k" = 0 is the image store, spelled
# `(.IS location N)` rather than this shape.
_INDIRECT_KD = {'LNB': 2, 'XNB': 3, 'PC': 4, 'CTB': 5}


def _enc_addr_expr(mn, expr, syms, pc, equs):
    body = expr.strip()
    m_bare = re.match(r'^\(\s*(\w+)\s*\)$', body)
    if m_bare and m_bare.group(1) in ('TOS', 'B'):
        body = m_bare.group(1)        # a bare (TOS) or (B)
    plus_b = False
    if body.endswith('+B') and not body.endswith(')+B'):
        body = body[:-2]; plus_b = True
    m = re.match(r'^\(\s*(\w+)\s*\+\s*(\w+)\s*\)$', body)
    kp = 3 if plus_b else 0
    if body.startswith('((') and body.endswith(('))', '+B)')):
        # `((LNB+4))` is the store-indirect form: a descriptor in store, k' = 2
        # (SFL.md 5.3, the `((...))` column).  body[1:-1] removed only the OUTER
        # pair, so `_split_reg` was handed "(LNB+4)" -- parens and all -- and the
        # register it returned was that whole string, so the lookup below raised
        # a bare KeyError.  Both pairs have to go.
        inner = body[1:-1].strip()
        if inner.endswith('+B'):
            inner = inner[:-2].strip(); kp = 3
        if inner.startswith('(') and inner.endswith(')'):
            inner = inner[1:-1].strip()
        reg, n = _split_reg(inner)
        if reg not in _INDIRECT_KD:
            # TOS and B are the 16-bit rows and carry no N, so they have no
            # store-indirect longhand -- `(TOS)` at SFL.md 5.3 is k' = 2 of the
            # k" = 6 row, already handled by the m_bare case above.  Saying so is
            # better than a KeyError naming the whole operand.
            raise ExprError(
                'the store-indirect form ((%s)) names no register this encoder '
                'knows: expected one of %s' % (inner, ', '.join(sorted(_INDIRECT_KD))))
        kd, kp = _INDIRECT_KD[reg], 2 if kp == 0 else 3
        return enc32(CODE7[mn], K_PRIMARY32, kp, kd,
                     evaluate(n, syms, pc, equs) if n else 0)
    if body.startswith('@('):
        return enc32(CODE7[mn], K_PRIMARY32, 1, 0, 0)      # @(DR) == (DR+0)
    m = re.match(r'^\(\s*DR\s*\+\s*(.*)\s*\)$', body, re.S)
    if m:
        return enc32(CODE7[mn], K_PRIMARY32, 1, 0, evaluate(m.group(1), syms, pc, equs))
    m = re.match(r'^\(\s*DR\s*\+\s*\(\s*(\w+)\s*\+\s*(.*?)\s*\)\s*\)$', body, re.S)
    if m:
        reg, n = m.group(1), m.group(2)
        kd = {'LNB': 2, 'XNB': 3, 'PC': 4, 'CTB': 5}[reg]
        return enc32(CODE7[mn], K_PRIMARY32, 1, kd, evaluate(n, syms, pc, equs) if n else 0)
    m = re.match(r'^\(\s*(\w+)\s*\+\s*(.*?)\s*\)$', body, re.S)
    if m:
        reg, n = m.group(1), m.group(2)
        if reg == 'TOS':
            return enc16(CODE7[mn], kp, 6)
        if reg in ('LNB', 'XNB', 'PC', 'CTB'):
            return enc32(CODE7[mn], K_PRIMARY32, kp,
                         {'LNB': 2, 'XNB': 3, 'PC': 4, 'CTB': 5}[reg],
                         evaluate(n, syms, pc, equs) if n else 0)
    if body == 'TOS':
        return enc16(CODE7[mn], kp, 6)
    if body == 'B':
        return enc16(CODE7[mn], 0, 7)
    raise ExprError('unrecognised address expression ' + expr)


def _split_reg(inner):
    m = re.match(r'^\s*(\w+)\s*\+\s*(.*?)\s*$', inner, re.S)
    return (m.group(1), m.group(2)) if m else (inner.strip(), '')


def encode_ins(mn, var, ops, syms, pc, equs, kpp=None):
    """Encode one instruction.  Returns a 32-bit word, or None if the form is
    not one this encoder implements.

    `kpp` overrides the k" field of a primary format instruction, and it exists
    for the caller that has already decided what its operand *means*: a bare
    number or symbol is a literal (k" = 0), but a displacement into the
    L-number bank is k" = 2, and the two are the same bits in the same
    instruction word read as different things.  The variant suffix and the
    address-expression forms below still choose their own k" -- passing both is
    a contradiction, and is refused rather than resolved by precedence.

    Operand-area semantics are documented alongside the order-code reference
    in SFL.md.
    """
    typ = ORDER.get(mn, (None, None))[1]
    argv = _split_ops(ops)
    # Strip the `extent/value` CHOP modifier before anything else looks at the
    # operand; the extent is block-move metadata, not an instruction field.
    argv2 = []
    for a in argv:
        ext, val = split_extent(a)
        if ext is not None:
            LAST_EXTENTS.append((ext, val))
        argv2.append(val)
    argv = argv2
    # The OPERAND's own variant letter, as opposed to the mnemonic's.
    #
    # `var` is the suffix on the *mnemonic* (`ST.C`, `LSS.G`) and is the only
    # variant that used to be read.  The operand's letter was never looked at,
    # so every documented register form fell through to the shape check, which
    # tokenises it, finds an identifier the module does not define, and raises:
    #
    #     ST .C 12     -> "unresolved external: external C"
    #     J  .T        -> "unresolved external: external T"
    #     ST .L 4      -> "unresolved external: external L"
    #
    # VARIANT has all of them -- seven registers by four k' values -- so the
    # table was never the problem; nothing read it.  The letter was being
    # parsed as the name of a symbol.
    #
    # The forms are PSD 2.5.1 6.3.2 as transcribed at SFL.md 5.3, and all eight
    # are used by real EMAS 2900 code in this snapshot: `.C` 54 times, `.GB` 38,
    # `.T` 22, `.G` 15, `.D` 15, `.I` 6, `.B` 2, `.X` 1.  The mnemonic suffix and
    # the operand letter are separate fields and a line may carry both
    # (`ST .L 4`, `STC.L 4`), so they are read from different places.
    #
    # This happens BEFORE check_operand_shape, which is the only reason it works
    # at all: that check is what raised on the bare letter.
    op_var = None
    if argv:
        m = _OPERAND_VARIANT.match(argv[0])
        # VARIANT's keys carry the leading dot (`.C`, `.T`), the capture does
        # not, so the lookup has to put it back.
        if m and ('.' + m.group(1)) in VARIANT:
            op_var = m.group(1)
            rest_op = m.group(2).strip()
            # `.T` and `.B` are the 16-bit forms and carry no N, but an empty
            # operand is still normalised to a literal 0 so that the code below
            # has one shape to reason about.
            argv = [rest_op if rest_op else '0'] + argv[1:]
    limit = 2 if (mn in JUMP_MACROS or mn in ('JCC', 'JAT', 'JAF') or
                  (argv and argv[0].startswith('@('))) else 1
    if len(argv) > limit:
        raise ExprError('too many operands: ' + ops)
    for a in argv:
        # `@(REG)` is an address expression too -- `_enc_addr_expr` handles it
        # as the `(REG+0)` indirect form -- so it must not be shape-checked as
        # an expression.  Checking it found the identifier `DR` and raised
        # "external DR", so `J @(DR)` could not be encoded while
        # `J @(DR),N` never reached the check (the branch below returns for the
        # two-operand form first).
        if not a.startswith('(') and not a.startswith('@'):
            check_operand_shape(a, syms, equs)
    if mn in JUMP_MACROS:
        # SFL_card.pdf p.6: these compile into JCC.  The target is a relative
        # half-word displacement from this instruction.
        if not argv:
            return None
        try:
            tgt = evaluate(argv[0], syms, pc, equs)
        except ExprError:
            return None
        # A conditional-jump pseudofunction carries its own default mask; an
        # explicit second operand overrides it.  Defaulting to 0 would encode
        # "never taken", which is what the pseudofunctions must never mean.
        #
        # `.get(mn, 0)` did exactly that, for every mnemonic in JUMP_MACROS that
        # is in neither mask table.  JNZP is one (see JUMP_MACROS_CC_UNKNOWN,
        # which exists to NAME that set and was consulted nowhere), so
        # `encode_ins('JNZP', ...)` planted a JCC with mask 0 -- a branch that is
        # never taken, from an instruction whose whole purpose is to branch on
        # a condition.  Measured: it encoded to 0x02000004.
        #
        # So an unmasked pseudofunction is REFUSED rather than encoded.  It
        # cannot be derived (JNZP appears nowhere in the manual and nowhere in
        # the corpus, which is why the comment on
        # JUMP_MACROS_CC_UNKNOWN says so), and refusing says that, whereas a
        # never-taken branch says something false.
        if mn in JUMP_MACROS_CC_UNKNOWN and len(argv) < 2:
            raise ExprError(
                'no condition mask is derivable for the jump pseudofunction %s: '
                'it is in JUMP_MACROS but in neither JCC_PSEUDO_MASK nor '
                'JAT_PSEUDO_MASK, so encoding it would plant a mask of 0 -- a '
                'branch that is never taken, which is the opposite of what the '
                'instruction means.  Give it an explicit condition-code '
                'operand, as in `JNZP target,3`, or add its mask to the table.'
                % mn)
        mask = DEFAULT_JUMP_MASK.get(mn, 0)
        if len(argv) > 1:
            try: mask = evaluate(argv[1], syms, pc, equs)
            except ExprError: pass
        # A jump operand is a signed number of half-words added to PC
        # (Order Code 1.14 note (vi)).  k" = 0 is the general relative form
        # with an 18-bit N, so any range is encodable; k" = 6 is the 16-bit
        # short form and is only a space optimisation.
        disp = (tgt - pc) // 2
        if mask == 15:
            # imp8004.imp special-cases MASK=15 to an unconditional JUNC rather
            # than a JCC carrying mask 15:  JUNC<<24!3<<23 with the same
            # relative displacement in N (`PSF1(JUNC,0,I)` at imp8004.imp:7614).
            # N was 0 here, so a taken mask-15 JUNC jumped to the NEXT
            # instruction and the condition never had an exit.
            return 0x1B800000 | (disp & 0x3FFFF)
        return enc_tertiary(jcc_code_for(mask), mask, disp & 0x3FFFF, kd=0)
    if typ == 'T':
        # JCC / JAT / JAF are tertiary.  A J/JLK block used to sit here too,
        # but ORDER types J as 'P', so that branch was dead code -- every `J`
        # fell through to the generic primary path below, which planted the
        # raw label address in N.  The J/JLK handling now lives where J
        # actually reaches it: in the mn-keyed branch before the primary
        # path.
        if mn in ('JCC', 'JAT', 'JAF'):
            if not argv:
                return None
            try: tgt = evaluate(argv[0], syms, pc, equs)
            except ExprError: return None
            mask = 0
            if len(argv) > 1:
                try: mask = evaluate(argv[1], syms, pc, equs)
                except ExprError: mask = 0
            return enc_tertiary(CODE7[mn], mask,
                                (((tgt - pc) // 2) & 0x3FFFF), kd=0)
    # CALL (1E) is in this list because it is a JUMP for the operand form, not
    # because it is a jump: RT JUMP plants it through the same path as JUNC and
    # then halves the displacement, because "CALL WORKS IN HALFWORDS!":
    #
    #     DP = LINK>>16<<2-CA        ! byte difference, imp8004.imp:9158
    #     DP = DP//2  %IF CODE=CALL  ! imp8004.imp:9160
    #
    # It used to be missing here, so `CALL FOO` fell through to the generic
    # primary path and planted the label's ADDRESS in N.  op_call adds N to PC,
    # as it must for a relative displacement, so the call landed at
    # PC + 2 * (address) -- for `CALL FOO` at 0x08 with FOO at 0x1C that is
    # 0x08 + 56 = 0x40, past the end of the program.  The two halves disagreed
    # and only a test that RUNS the program could see it: the word decodes
    # correctly, the address in N is a perfectly good absolute code address, and
    # decode_conformance passes on it.
    if mn in ('J', 'JLK', 'CALL') and not (
            argv and (argv[0].startswith('(') or argv[0].startswith('@'))):
        # The operand is a code address (a label or a number), and the word
        # planted carries a signed number of HALF-WORDS from the instruction,
        # `I=(LABADDR-CA)//2` (ENTER JUMP, imp8004.imp:7614, which plants the
        # unconditional form exactly as it plants a JCC: `PSF1(JUNC,0,I)`).
        # PSD 6.3.2 note (vi): a jump operand in the literal form is a signed
        # half-word displacement ADDED to PC.  The raw address went into N
        # unchanged, so `J FIN` jumped 24 half-words instead of to byte 24:
        # the wrong place twice over, once here and once in a decoder that
        # read it as absolute.
        #
        # k" = 0 is the relative form; JLK also stores PC first, and the
        # stored PC is the address of the NEXT instruction, so JLK's stored
        # link and its own displacement agree on the same target rule.
        #
        # A PARENTHESISED OPERAND IS NOT A CODE ADDRESS.  The guard in the
        # condition above is the whole of this note: `J`, `JLK` and `CALL` are
        # relative jumps only in their LITERAL form, and the oracle writes all
        # three in the register forms too, where the operand is an address
        # expression and there is no displacement at all.  `PF1(JUNC,0,TOS,0)`
        # is `J (TOS)` -- the top of stack holds the return address, which is
        # how every one of the oracle's own error entries returns
        # (imp8004.imp:2241, :2261, :10101) -- and `PF1(CALL,2,XNB,40)` at
        # imp8004.imp:2240 is `CALL ((XNB+10))`, the store-indirect form whose
        # N is a WORD displacement (the card's `((XNB+10))` and the oracle's
        # byte `40` are the same instruction: PF1 divides by four for the
        # k" = 3 column, `imp8004.imp:1847`).
        #
        # Without the guard every one of those reached `evaluate` and raised
        # "undefined label TOS" / "undefined label XNB", so a parenthesised
        # jump operand could not be encoded at all -- JUNC's own return form
        # included, which is part of why the %monitor runtime entry could not
        # be planted.  A paren operand now falls through to the address-
        # expression path below, which is the one place that knows the register
        # forms, rather than being read as a label named `TOS`.
        tgt = evaluate(argv[0], syms, pc, equs) if argv else pc + 4
        disp = (tgt - pc) // 2
        return enc32(CODE7[mn], K_PRIMARY32, 0, 0, disp & 0x3FFFF)
    if typ == 'S':
        # Secondary (store-to-store), PSD 6.3.3: h 1 | q 1 | n 7 | MASK 8 |
        # LITERAL/FILLER 8.  Without a .N variant the byte count is explicit
        # (h = 0, n = count-1); the corpus writes `MV` with no operand, which
        # is a one-byte move.
        n = 0
        if argv:
            try: n = evaluate(argv[0], syms, pc, equs)
            except ExprError: n = 0
        # A bare MV takes its byte count from the DESCRIPTOR bound (h = 1), as the
        # DBOOT MOVE routine relies on (its LD extent is the move bound).  A MV with
        # an explicit count keeps h = 0.
        if not argv and mn == 'MV':
            return enc_secondary(CODE7[mn], 1, 1, 0)
        return enc_secondary(CODE7[mn], 0, 1, max(0, min(127, n - 1)))
    # primary
    if argv and (argv[0].startswith('(') or argv[0].startswith('@')):
        if kpp is not None:
            raise ExprError(
                'k" = %d was asked for and the operand is an address '
                'expression, which carries its own k"' % kpp)
        base = _enc_addr_expr(mn, argv[0], syms, pc, equs)
        if len(argv) > 1 and argv[0].startswith('@('):
            # @(REG),N  -- the address in REG modified by the literal N
            n = evaluate(argv[1], syms, pc, equs)
            return enc32(CODE7[mn], K_PRIMARY32, 1, 0, n)
        return base
    # The operand's letter wins over the mnemonic's suffix: they are separate
    # fields, and `STC.L 4` (CTB instruction, LNB operand) is a different word
    # from `ST .C 4`.  When both are present the operand is the one naming the
    # k" field, since that is what the operand form *is*.
    key = ('.' + op_var) if op_var else (('.' + var) if var else None)
    if key not in VARIANT:
        return None
    kd, kp = VARIANT[key]
    n = 0
    if argv:
        try: n = evaluate(argv[0], syms, pc, equs)
        except ExprError: return None
    if kd in K2_16BIT:
        return enc16(CODE7[mn], kp, kd)
    if kpp is not None:
        kd = kpp
        if kd in K2_16BIT:
            raise ExprError('k" = %d is a 16-bit form and carries no N' % kd)
    elif (key is None and argv
          and operand_names_storage(argv[0], syms, equs)):
        # No variant letter, and the operand names storage: it is a word in
        # the L-number bank, not a constant.  See K_AREA_LNB.
        #
        # The jumps are excluded on purpose.  A jump operand is a CODE
        # address, not a cell in the L-number bank: at k" = 0 it is a signed
        # number of half-words added to PC (Order Code 1.14 note (vi)), and at
        # k" = 4 it is (PC+N), a byte address that overwrites PC.  A label is
        # still a symbol with storage, so without this exclusion `J FIN`
        # encoded as "jump to the word at (LNB+FIN)" -- which is why sema's
        # join test disagreed with this assembler by exactly one instruction
        # after the storage rule landed.  An unconditional J is emitted below
        # at kd = 0 with the displacement in N, and a tertiary JCC/JAT/JAF
        # never reaches this branch (typ == 'T' returns above).
        kd, kp = K_AREA_LNB, 0
    # A plain literal (no variant, no storage operand) takes the PSF1 short
    # form when its value fits the 7-bit signed field; otherwise the long form.
    if key is None and kpp is None and kp == 0 and kd == 0 and argv:
        k = short_primary_n(0, n)
        if k is not None:
            LAST_LENGTH[0] = 2
            return enc16_primary(CODE7[mn], 0, k)
    return enc32(CODE7[mn], K_PRIMARY32, kp, kd, n)


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------

def main(argv=None):
    import argparse
    import sys

    ap = argparse.ArgumentParser(
        description='Assemble one EMAS/CHOP SFL source file.')
    ap.add_argument('input', help='source file to assemble')
    ap.add_argument('-o', '--output',
                    help='write the image here as packed hex tokens')
    ap.add_argument('-l', '--listing', action='store_true',
                    help='print address, word and label for every item')
    ap.add_argument('--symbols', action='store_true',
                    help='print the symbol table when done')
    ap.add_argument('-q', '--quiet', action='store_true',
                    help='suppress the summary line')
    ns = ap.parse_args(argv)

    words, syms, diag, equs = assemble(ns.input)
    errors = [d for d in diag if 'extent' not in d[1]]
    notes = [d for d in diag if 'extent' in d[1]]

    if ns.listing:
        # Addresses are bytes; each item is 2 or 4 bytes wide.
        byaddr = {}
        for nm, s in syms.items():
            byaddr.setdefault(s.addr, []).append(nm)
        for pc in sorted(words):
            labs = ' '.join(sorted(byaddr.get(pc, ())))
            prefix = (labs + ':') if labs else ''
            print('%8X  %0*X  %s' % (pc, 2 * words.width[pc], words[pc], prefix))

    for lineno, msg, text in sorted(diag):
        print('%s:%d: %s: %s' % (ns.input, lineno, msg, text),
              file=sys.stderr)

    if ns.symbols:
        for nm in sorted(syms):
            print('%-24s %8X' % (nm, syms[nm].addr))

    if ns.output:
        # The image is packed bytes: each instruction is 2 or 4 bytes, and the
        # hex form (one token per item, 0000 for a gap) is what --run loads.
        with open(ns.output, 'w') as f:
            f.write('\n'.join(image_tokens(words)) + '\n')

    if not ns.quiet:
        print('%s: %d bytes, %d labels, %d equates, %d errors, %d notes'
              % (ns.input, words.end(), len(syms), len(equs),
                 len(errors), len(notes)))
    return 1 if errors else 0


if __name__ == '__main__':
    import sys
    sys.exit(main())
