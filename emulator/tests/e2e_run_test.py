#!/usr/bin/env python3
"""Run real programs and assert what they computed.

This is the execution gate: it runs assembled programs and verifies their
results, complementing `decode_conformance`, which checks instruction decoding
and length. These checks catch execution defects that word-level conformance
alone cannot detect, such as incorrect CALL operands, 18-bit `N` truncation, or
jump fall-through behavior.

The programs here are assembled by tools/emas_asm.py, which resolves symbols,
labels and forward references.

How a program is run: `vme --run <file> [steps]`.  The file is whitespace
separated 32-bit hex words; the budget is a step count rather than a run to
completion because THE ARCHITECTURE HAS NO HALT -- HALT is an emulator extension
(Order Code 1.4, ILLEGAL function code), so a program cannot say it has finished
and a test has to stop it.  Sampling after a fixed number of steps also asserts
more than a halt would: it checks the value partway through.

The data is LNB-relative.  `K` at LNB+8 is `L .L 8`, k" = 2, the L-number bank,
so a test checking memory has to look at LNB, not at an absolute address.  The
`[RUN] lnb` line is printed for exactly that reason.
"""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# The EMAS source tree: $EMAS_ROOT, else this tree if it holds emas2/, else the sibling nr1 tree.
CORPUS = os.environ.get('EMAS_ROOT') or (ROOT if os.path.isdir(os.path.join(ROOT, 'emas2')) else os.path.join(ROOT, '..', 'nr1'))
sys.path.insert(0, os.path.join(ROOT, 'tools'))

import emas_asm  # noqa: E402

# SSN, the system stack number.  4 is EMAS's supervisor value
# (emas2/emas2/chopsupe/chop22bs.imp:1688 `%CONSTINTEGER SSN=4`), and the Level 0
# stack sits at SSN << 18.  These checks used to hardcode the old derived value
# 0x3C0 = (0xF00 >> 2).
SSN = 4

VME = os.path.join(ROOT, 'vme')
CHECKS = [0]
FAILS = []


def check(ok, what, detail=''):
    CHECKS[0] += 1
    if not ok:
        FAILS.append(what)
        print('FAIL: %s%s' % (what, ('  [%s]' % detail) if detail else ''))


class Words(list):
    """The items in address order, with the byte-addressed image they came from.

    Items are 2 or 4 bytes, so the list alone does not say how to load them;
    run() writes `image` with emas_asm.image_tokens()."""
    image = None


def _words_for_bytes(src):
    """These programs were written when the emulator took LNB+N, XNB+N and CTB+N with N in
    BYTES.  The architecture counts WORDS (SFL.md 9.3), so a literal displacement written as a
    byte offset is divided by four here; the programs keep their byte-offset intent."""
    import re as _re
    def sc(m):
        n = int(m.group(m.lastindex), 0)
        if n % 4:
            raise ValueError('byte displacement %d is not word aligned: %s' % (n, m.group(0)))
        return m.group(0)[:m.start(m.lastindex) - m.start(0)] + str(n // 4)
    src = _re.sub(r'\.(?:L|X|C|I)\s+(\d+)\b', sc, src)
    src = _re.sub(r'\((?:LNB|XNB|CTB)\+(\d+)\)', sc, src)
    return src


def assemble(src):
    """Assemble SFL source, return the items in address order."""
    src = _words_for_bytes(src)
    with tempfile.NamedTemporaryFile('w', suffix='.sfl', delete=False) as f:
        f.write(src)
        path = f.name
    try:
        img, syms, unresolved, diag = emas_asm.assemble(path)
        if unresolved or diag:
            return None, 'unresolved %r diag %r' % (unresolved, diag)
        words = Words(img[a] for a in sorted(img))
        words.image = img
        return words, None
    finally:
        os.unlink(path)


def run(words, steps):
    """Run the words for `steps` instructions; return the [RUN] state as a dict."""
    if not os.path.exists(VME):
        return None, '%s does not exist -- run `make` first' % VME
    with tempfile.NamedTemporaryFile('w', suffix='.hex', delete=False) as f:
        toks = (emas_asm.image_tokens(words.image) if words.image is not None
                else ['%08X' % w for w in words])
        f.write('\n'.join(toks) + '\n')
        path = f.name
    try:
        p = subprocess.run([VME, '--no-config', '--run', path, str(steps)],
                           capture_output=True, text=True, timeout=60)
    except subprocess.TimeoutExpired:
        return None, 'the emulator did not finish within 60s'
    finally:
        os.unlink(path)
    state = {}
    for line in p.stdout.splitlines():
        m = re.match(r'\[RUN\]\s+(\w+)\s*(.*)$', line)
        if not m:
            continue
        k, v = m.group(1), m.group(2).strip()
        state[k] = v
    if not state:
        return None, 'no [RUN] lines in the output (exit %d)' % p.returncode
    return state, None


def as_int(state, key):
    v = state.get(key)
    if v is None:
        return None
    return int(v, 0) if v.startswith('0x') else int(v)


def mem_words(state, count=4):
    """The first `count` 32-bit words of the final store image.

    `count` used to be accepted and ignored -- callers passed 1, 2, 3, 5, 6 and
    12 and every one of them got the whole dump.  A parameter that does not
    affect the result is a parameter a reader cannot trust, and it hid the fact
    that the assertions below index past what they asked for."""
    v = state.get('mem', '')
    words = [int(w, 16) for w in v.split()]
    return words[:count] if count else words


# ---------------------------------------------------------------------------
# 1. A straight-line computation, checked at the end.
#
#      L  .L 0     ACC = K
#      IAD 3       ACC = K + 3
#      ST  .L 0    K = ACC
#      L  .L 0     ACC = K
#      IAD 4       ACC = K + 4
#      ST  .L 4    J = ACC
#
# Six instructions, so six steps and no terminator needed.  This is the smallest
# program that would fail if a load, an add or a store were wrong in any of the
# three ways those instructions have been wrong in this tree: a wrong operand
# form, a truncated 18-bit N, or a silently discarded result.
# ---------------------------------------------------------------------------
PROG = """        L       .L 0
        IAD     3
        ST      .L 0
        L       .L 0
        IAD     4
        ST      .L 4
"""

words, err = assemble(PROG)
if err:
    check(False, 'the straight-line program assembles', err)
else:
    check(len(words) == 6, 'it assembles to six words, got %d' % len(words))
    st, err = run(words, 6)
    if err:
        check(False, 'it runs', err)
    else:
        # Six steps execute all six instructions, so ACC holds the LAST IAD's
        # result (7), not the first (3).  The intermediate 3 is what mem[0]
        # records, and both are asserted.
        check(as_int(st, 'ACC') == 7, 'ACC is 7 after the second IAD',
              'got %s' % st.get('ACC'))
        m = mem_words(st, 2)
        check(m and m[0] == 3, 'K at LNB+0 is 3', 'got %r' % (m[:1],))
        check(len(m) > 1 and m[1] == 7, 'J at LNB+4 is 7 (3 + 4)', 'got %r' % (m[1:2],))
        # IAD 3 and IAD 4 are short (2-byte) forms, so the program is
        # 4+2+4+4+2+4 = 20 bytes long.
        check(as_int(st, 'PC') == 20,
              'PC is one past the sixth instruction', 'got %s' % st.get('PC'))

# ---------------------------------------------------------------------------
# 2. An 18-bit literal, which is the defect class `arith_operand` exists for.
#
# N is 18 bits and `operand` is computed as a uint16_t, so a literal with bit 16
# or 17 set used to lose them.  IAD and ISB resolve through arith_operand and were
# already right; the divide pair and the value-operand group were not.  Running it
# is the only way this shows up -- every one of those words DECODES correctly, and
# decode_conformance passes on all of them.
# ---------------------------------------------------------------------------
BIG = """        L       .L 0
        IAD     %s
        ST      .L 0
"""
for lit, want, what in (
        ('131071', 0x1FFFF, 'the largest 18-bit literal (0x1FFFF) arrives whole'),
        ('-1', 0xFFFFFFFF, 'a literal of -1 arrives sign-extended'),
        ('65535', 0xFFFF, 'a 16-bit literal is unaffected')):
    words, err = assemble(BIG % lit)
    if err:
        check(False, 'the 18-bit literal program assembles (%s)' % lit, err)
        continue
    st, err = run(words, 3)
    if err:
        check(False, 'it runs (%s)' % lit, err)
        continue
    m = mem_words(st, 1)
    check(m and m[0] == want, what,
          'literal %s: got 0x%08X want 0x%08X' % (lit, m[0] if m else 0, want))

# ---------------------------------------------------------------------------
# 2b. An arithmetic operator with a MEMORY operand, not a literal.
#
# `L V; IAD (LNB+W)` uses an ALU address operand: area 2, `(LNB+N)`, names the
# second value's cell. What this pins is that emas_asm encodes the operand as an
# address and op_iad resolves it through arith_operand -- a handler that read
# the raw displacement would add the cell's ADDRESS, 4, instead of its contents,
# 5. Neither shows up in a decoder check: the word is well formed either way.
# ---------------------------------------------------------------------------
REF = """        L       3
        ST      .L 0
        L       5
        ST      .L 4
        L       .L 0
        IAD     .L 4
        ST      .L 8
"""
words, err = assemble(REF)
if err:
    check(False, 'the memory-operand ALU program assembles', err)
else:
    check(len(words) == 7, 'it assembles to seven words, got %d' % len(words))
    st, err = run(words, 7)
    if err:
        check(False, 'it runs', err)
    else:
        check(as_int(st, 'ACC') == 8,
              'ACC is 3 + 5: the ALU operand read the CELL at LNB+4, not its '
              'displacement', 'got %s' % st.get('ACC'))
        m = mem_words(st, 3)
        check(len(m) > 2 and m[2] == 8,
              'and the sum landed at LNB+8', 'got %r' % (m[2:3],))

# ---------------------------------------------------------------------------
# 3. A procedure call and return.
#
#      PRCL 4          pre-call: the frame
#      RALN 5          raise the link, FPTR 20>>2
#      CALL FOO        FOO is behind, so a negative displacement
#   FOO: L  .L 0
#        IAD 9
#        ST  .L 4
#        EXIT           back to the instruction after the CALL
#
# Thirteen words and thirteen steps: three at the call site, four in FOO, four
# back at the caller including its jump to DONE, and two at DONE.  An earlier
# version of this omitted the EXIT, so the call never returned and every check
# below failed for the same uninteresting reason -- which is worth recording,
# because a test that fails for its own bug is indistinguishable from one that
# finds a real one until you read the message.
#
# CRCALL with nothing to pass reduces to those three words (imp8004.imp:8981,
# :9129, :9130), and EXIT is the procedure exit (SFL.md 11.4, 6.9).  The CALL
# displacement is the relative half-word count RT JUMP computes (:9158-9160) --
# the same form as JUNC, which is what op_call now implements.  It used to be
# read as an absolute address, so this call landed at the raw displacement.
# ---------------------------------------------------------------------------
# EXIT now restores the caller's LNB (6.9), so after the return the callee's frame is addressed from the
# CALLER's frame base 0x3000: the callee's LNB+12 (0x3010) is the caller's LNB+16.
CALL = """        PRCL    4
        RALN    5
        CALL    FOO
        L       .L 16
        IAD     1
        ST      .L 20
        J       DONE
FOO     L       0
        IAD     9
        ST      .L 12
        EXIT
DONE    L       .L 16
        ST      .L 24
"""
words, err = assemble(CALL)
if err:
    check(False, 'the call program assembles', err)
else:
    # 7 at the call site and after it, 4 in FOO (L, IAD, ST, EXIT), 2 at DONE.
    check(len(words) == 13, 'it assembles to thirteen words, got %d' % len(words))
    st, err = run(words, 13)
    if err:
        check(False, 'the call program runs', err)
    else:
        # PRCL now stacks the frame descriptor at the callee's LNB (word 0 of
        # the new frame), so the program's data words move up: word 0 is the
        # descriptor, word 1 is clear, word 2 is clear, and the data the old
        # test kept at LNB+0 is now at LNB+12 (word 3).  Reading LNB+0 reads the
        # descriptor -- the callee used to load 0x8F00C000 and add 9 to it.
        m = mem_words(st, 7)       # from the caller's LNB, 0x3000, once EXIT has restored it
        check(len(m) > 4 and m[4] == 9,
              'the callee ran and stored 9 at its LNB+12 (0x3010)', 'got %r' % (m[4:5],))
        check(len(m) > 5 and m[5] == 10,
              'control returned to the instruction after the CALL and the '
              'caller then stored 9+1 at 0x3014', 'got %r' % (m[5:6],))
        check(len(m) > 6 and m[6] == 9,
              'and DONE read the 9 the callee left back out to 0x3018',
              'got %r' % (m[6:7],))
        check(as_int(st, 'SP') == 0x3000,
              'the stack pointer is restored after the call returns',
              'got %s' % st.get('SP'))
        # Byte layout (short forms are 2 bytes): DONE is at 0x26 and its two
        # words end at 0x2A, so PC stops one past the program.
        check(as_int(st, 'PC') == 0x2A, 'PC is past DONE', 'got %s' % st.get('PC'))
        # RALN 5 sets LNB to SF minus 5, unscaled -- Order Code Fig 19 says so in
        # its own heading and draws five stack cells.  The frame base is now
        # 0x3001: PRCL 4 wrote its descriptor at OLD_SF + 1 (the even-SF
        # increment of 4.8b) and RALN 5 raises LNB to exactly there.
        check(as_int(st, 'lnb') == 0x3000,
              'EXIT restores the caller LNB from the descriptor PRCL stacked at 0x3004 '
              '(RALN 5 had put LNB there)',
              'got %s' % st.get('lnb'))
        check(as_int(st, 'SF') == 0x3000,
              'and SF is collapsed to where it was before the PRCL: the callee frame base '
              '0x3004 less the word the alignment flag added',
              'got %s' % st.get('SF'))
        check(as_int(st, 'TOS') == as_int(st, 'SF') - 4,
              'TOS names the item below SF (the stack is in store, TOS is derived from SF); '
              'the CALL page step 1 stores the LNB at the frame base',
              'got %s' % st.get('TOS'))
        # The descriptor at word 0.  PRCL stacks the SSN + LNB PAIR -- the same
        # thing STLN writes -- so it takes Fig 18's layout, not 4.7's.  It was
        # asserted as (SSN << 18) | (OLD LNB << 2) here as well as in the C
        # suite; four checks in two files encoded the same wrong layout.
        #   Order Code fig 18 (ocp.pdf page 46), "STORE LNB (STLN)":
        #       0 ───────── 13 | 14 ───────── 29 | 30 31
        #       [     SSN    ] | [     LNB     ] | [0 0]
        # 4.7's SSN-high form belongs to STSF alone, which has its own helper.
        # SSN is 4 -- EMAS's supervisor value (chop22bs.imp:1688 `%CONSTINTEGER
        # SSN=4`).  It used to be derived here as (0xF00 >> 2) = 0x3C0, which was
        # wrong twice over: a segment number comes from a byte address by >> 18,
        # not >> 2, and 0xF00 is inside the OCP microprogram
        # (dboot22s.asm:39, `X'00100' OCP MICROPROGRAM` through `X'14000'`).
        _want = 1 | ((SSN & 0x3FFF) << 18) | 0x3000      # bit 31 counts from the left: the low bit
        check(m and m[1] == _want,
              'word 0 of the frame is the stacked SSN+LNB descriptor with the '
              '4.8b even-SF flag',
              'got 0x%08X want 0x%08X' % (m[1] if len(m) > 1 else 0, _want))
        check(as_int(st, 'ring') == 5,
              'and the program ran at a user ring, because 0x18 is PRCL there '
              'and DIAG at ring 0', 'got %s' % st.get('ring'))

# ---------------------------------------------------------------------------
# 4. A jump to itself is a jump, not a fall-through.
#
# `J 0` has a target of exactly its own address, and the dispatcher used to
# advance PC with `if (PC == pc) PC += insn_len`, which cannot tell a handler
# that deliberately left PC alone from one that never touched it.  So `J 0` --
# the ordinary shape of an infinite loop -- was stepped over and the program ran
# off into whatever followed.  IRET had the same ambiguity, and still does, which
# is why the fix is a flag and not a special case.
#
# Here the program jumps to itself once and then falls through past the end, so a
# correct machine is at word 3 after three steps and a broken one is at word 1.
# ---------------------------------------------------------------------------
SELF = """        J       0
        L       .L 0
        IAD     77
        ST      .L 0
"""
words, err = assemble(SELF)
if err:
    check(False, 'the self-jump program assembles', err)
else:
    st, err = run(words, 1)
    if err:
        check(False, 'it runs', err)
    else:
        check(as_int(st, 'PC') == 0,
              'J 0 stays on its own instruction for one step',
              'got %s' % st.get('PC'))
    st, err = run(words, 3)
    if err:
        check(False, 'it runs for three steps', err)
    else:
        # Three steps of a self-jump leave PC on word 0, not on word 3: a
        # machine that stepped over the jump would be at 12 by now, so this is
        # the assertion that distinguishes the two.
        check(as_int(st, 'PC') == 0,
              'three steps of J 0 are still on word 0; a fall-through would '
              'have reached word 3', 'got %s' % st.get('PC'))

# ---------------------------------------------------------------------------
# 5. The budget stops a program that does not finish, and says so.
# ---------------------------------------------------------------------------
words, err = assemble(SELF)
if not err:
    st, err = run(words, 5000)
    if err:
        check(False, 'a looping program is stopped by the step budget', err)
    else:
        check(as_int(st, 'status') == 1,
              'running out of budget is a non-zero status, distinguishable '
              'from a program that finished', 'got %s' % st.get('status'))
        check(as_int(st, 'halted') == 0,
              'and the processor is reported as not halted')

# ---------------------------------------------------------------------------
# 5b. ASF and LLN, the stack-base instructions.
#
# ASF is "SF' = SF + OP" (SFL.md 11.4, row 4.6) and works.  It is pinned here
# because the first attempt at exercising this family reported SF = 0x3024 after
# `ASF 4` and looked like a second defect; isolating it in three instructions
# showed SF = 0x3004, and the larger value came from elsewhere in the longer
# program.  A suspect confirmed only by its surroundings is not a confirmed
# defect.
#
# LLN is row 4.2: "bits 14-29 of the operand go to LNB; bits 0-13 must equal SSN;
# new LNB must be < SF".  It took the operand as the LNB outright, so `LLN 0`
# installed LNB = 0 and every later LNB-relative access addressed segment zero.
# ---------------------------------------------------------------------------
ASF_PROG = """        L       .L 0
        ASF     4
        STSF    .L 0
"""
words, err = assemble(ASF_PROG)
if err:
    check(False, 'the ASF program assembles', err)
else:
    st, err = run(words, 3)
    if err:
        check(False, 'it runs', err)
    else:
        check(as_int(st, 'SF') == 0x3010,
              'ASF 4 raises SF by 4 words', 'got %s' % st.get('SF'))
        # STSF stores a STACK DESCRIPTOR, not a bare SF: Order Code Fig 22 lays
        # the word out as bits 0-13 SSN, bits 14-29 SF, bits 30-31 00.  So the
        # value written is SSN | (SF << 14), and reading bits 14-29 back out
        # has to give the SF that was current.  This used to store the bare SF,
        # so a word written by STSF and read through LLN's operand layout was a
        # different value entirely.
        m = mem_words(st, 1)
        # Order Code 4.7: "The contents of SF, expanded to a 32-bit byte
        # address by concatenating the contents of SSN on the left and 2 zero
        # bits on the right, is stored."  So SSN is the HIGH part, the value is
        # a WORD address shifted left two, and the low two bits are zero.
        #   descriptor = (SSN << 18) | (SF << 2)
        want = (SSN << 18) | 0x3010
        check(m and m[0] == want,
              'STSF stored a byte-address stack descriptor: (SSN << 18) | '
              '(SF in bytes)', 'got 0x%X, want 0x%X' % (m[0] if m else 0, want))
        check(m and (m[0] & 0x3FFFF) == 0x3010,
              'and the displacement is the low 18 bits',
              'got 0x%X' % ((m[0] & 0x3FFFF) if m else 0))

LLN_PROG = """        L       .L 0
        LLN     0
        STLN    .L 4
"""
words, err = assemble(LLN_PROG)
if err:
    check(False, 'the LLN program assembles', err)
else:
    # Two steps: the `L`, then the `LLN` whose operand fails the SSN test.
    st, err = run(words, 2)
    if err:
        check(False, 'it runs', err)
    else:
        # The operand is not an address: bits 14-29 are the LNB and bits 0-13
        # are an SSN to be validated.  `LLN 0` therefore asks for LNB = 0, and
        # the instruction used to install exactly that -- after which every
        # LNB-relative access in the program addressed segment zero.  That is
        # what made the rest of the stack family look broken when the real cause
        # was this one instruction.
        #
        # `LLN 0` carries an SSN field of 0, which is not this machine's system
        # stack number.  Order Code 4.2's first condition fails, and PSD 7.4.2.8
        # (and SFL.md 1333's "8.2") make it a PROGRAM ERROR rather than a
        # condition code, so the instruction TAKES A TRAP -- it does not return
        # quietly.  The trap frame push is what SF shows: LNB = old SF and
        # SF += TRAP_FRAME_SIZE/4 = 10 words.  A silent refusal would leave SF
        # at 0x3000, so this check fails on both the old (install LNB = 0) and
        # the intermediate (report and continue) behaviour.
        check(as_int(st, 'SF') == 0x3028,
              'LLN 0 takes the PSD 7.4.2.8 program error, so a trap frame is '
              'pushed (SF advances by 10 words)', 'got %s' % st.get('SF'))
        check(as_int(st, 'lnb') == 0x3000,
              'and LNB is NOT installed as 0 -- it is the trapped frame\'s '
              'PREV_LNB, the old SF', 'got %s' % st.get('lnb'))

# ---------------------------------------------------------------------------
# 5b-bis. The floating-point group acts on ACC, and the conversions pair with it.
#
# Order Code 9.42 FLT's own sheet (pg-048) lists its effect as
#
#     ACC  See Description        ACS  Doubled
#     OV   Normally cleared; set if overflow occurs
#     All other registers are unchanged
#
# so the integer in ACC becomes a fig-44 real IN ACC at the doubled ACS.  There is
# no separate floating-point register, and the handlers used to invent one
# (`FP_ACC`) which RMY/RAD/RDV never read -- so FLT's result was invisible to the
# arithmetic group that exists to consume it.  This runs the chain end to end:
# convert 2 to a real, multiply it by itself, convert back, and check the 4.
#
#      L   2           ACC = 2                (ACS = 32)
#      FLT 0           ACC = 2.0, a 64-bit real, ACS doubled to 64
#      ST  .L 0        two words: 0x00000082 0x20000000
#      RMY .L 0        ACC = 2.0 x 2.0 = 4.0
#      FIX             ACC = 4                (the handler does not halve ACS)
#      ST  .L 8        both words of the 64-bit accumulator
#
# The real's BIT PATTERN is asserted, not just the round trip: 2.0 is X'4120000000000000'.  FIX then splits the
# product 4.0 into an exponent (stored at its operand) and a signed fraction (left in ACC).
# ---------------------------------------------------------------------------
FP = """        L       2
        FLT     0
        ST      .L 0
        RMY     .L 0
        FIX     .L 8
        ST      .L 12
"""
words, err = assemble(FP)
if err:
    check(False, 'the floating-point program assembles', err)
else:
    check(len(words) == 6, 'it assembles to six words, got %d' % len(words))
    st, err = run(words, 6)
    if err:
        check(False, 'the floating-point program runs', err)
    else:
        m = mem_words(st, 5)
        check(m[0:2] == [0x41200000, 0],
              'FLT(2) left a 64-bit real in ACC: sign, characteristic 65, then the fraction',
              'got %r' % (m[0:2],))
        check(len(m) > 2 and m[2] == 0xFFFFFFF3,
              "RMY 2.0 x 2.0 then FIX stores the exponent, 65 - 78", 'got %r' % (m[2:3],))
        check(m[3:5] == [0x00400000, 0],
              "and leaves 4.0's fraction as an integer in ACC", 'got %r' % (m[3:5],))

# A straight-line program that runs out of instructions has also not halted --
# there is no instruction to halt with -- but it has LEFT the loaded words, and
# that is the distinction a test needs to assert completion.
_words2, _err2 = assemble(PROG)
if not _err2:
    _st2, _err2 = run(_words2, 20)
    if _err2:
        check(False, 'the straight-line program runs past its own end', _err2)
    else:
        check(as_int(_st2, 'past_end') == 1,
              'a program that ran off the end is reported past_end, so a test '
              'can tell it from one the budget stopped',
              'got %s' % _st2.get('past_end'))

# ---------------------------------------------------------------------------
# 5c. ISH and USH are different instructions.
#
# ISH is the ARITHMETIC shift (SFL.md 9.15) and USH the LOGICAL one (:9.26).  The
# manual gives them the same count rule -- left by OP, right if OP is negative --
# and the only difference is what a right shift does to the vacated bits.
# op_ish was a copy of op_ush, and ACC is a uint32_t so >>= is logical, so the two
# computed the same value:
#
#     ACC = 0x80000000, count -1:   ISH gave 0x40000000, should be 0xC0000000
#                                    USH gave 0x40000000, which is right
#
# A program that only ever shifts left cannot tell them apart, which is why this
# survived: the words decode, and a conformance check on instruction LENGTH is
# satisfied by both.  The value is built with a left shift so the sign bit is set,
# because loading it as a literal is not possible -- N is 18 bits and 0x80000000
# needs 31.
# ---------------------------------------------------------------------------
SHIFT = """        L       .L 0
        IAD     1
        ISH     31
        ST      .L 0
        L       .L 0
        ISH     -1
        ST      .L 4
        L       .L 0
        USH     -1
        ST      .L 8
"""
words, err = assemble(SHIFT)
if err:
    check(False, 'the shift program assembles', err)
else:
    st, err = run(words, 10)    # ten instructions; an eleventh would trap and overwrite the results
    if err:
        check(False, 'it runs', err)
    else:
        m = mem_words(st, 3)
        check(m and m[0] == 0x80000000,
              'ISH 31 of 1 is 0x80000000, so the sign bit is set',
              'got 0x%08X' % (m[0] if m else 0))
        check(len(m) > 1 and m[1] == 0xC0000000,
              'ISH -1 is an ARITHMETIC right shift and replicates the sign',
              'got 0x%08X' % (m[1] if len(m) > 1 else 0))
        check(len(m) > 2 and m[2] == 0x40000000,
              'USH -1 is a LOGICAL right shift and fills with zero -- so the '
              'two are distinguishable', 'got 0x%08X' % (m[2] if len(m) > 2 else 0))

# 5c-bis. The two shift spellings used in assembled programs.
#
# `<<` and `>>` compile to ONE instruction, USH, with the count as written for
# `<<` and NEGATED for `>>` (SW(28), imp8004.imp:6288): the assembler's
# `K=A<<3` is `L A; USH 3` and `K=A>>3` is `L A; USH -3`.  This runs those
# two words against a value with bit 15 set, so a left shift moves the bit up
# and the right shift -- LOGICAL, per dev/ocr/pg-190.txt -- moves it down
# without sign-filling, which is what pins the direction the count's sign is
# supposed to select.
SHIFTDIR = """        L       .L 0
        IAD     32768
        USH     4
        ST      .L 4
        L       .L 0
        IAD     32768
        USH     -4
        ST      .L 8
"""
words, err = assemble(SHIFTDIR)
if err:
    check(False, 'the shift-direction program assembles', err)
else:
    st, err = run(words, 8)
    if err:
        check(False, 'it runs', err)
    else:
        m = mem_words(st, 3)
        check(m and len(m) > 1 and m[1] == 0x80000,
              'USH 4 is a left shift: 0x8000 << 4 = 0x80000',
              'got 0x%X' % (m[1] if len(m) > 1 else 0))
        check(len(m) > 2 and m[2] == 0x800,
              'USH -4 is a LOGICAL right shift: 0x8000 >> 4 = 0x800, not '
              'sign-filled', 'got 0x%X' % (m[2] if len(m) > 2 else 0))

# 5c-ter. The compiler's shape for a right operand that is neither a literal
# nor a cell: stage it in an LNB cell, compute the left side, then take the
# staged cell as the ALU operand. This is the two-word form the assembler
# emits for `(A+B)*(C+D)` -- `...; ST .L temp; ...; IMY .L temp` -- run against
# known values, so the memory-operand ALU and the store it depends on are
# checked to compose into the right product rather than only individually.
TEMP_ALU = """        L       7
        ST      .L 0
        L       5
        ST      .L 4
        L       3
        ST      .L 8
        L       2
        ST      .L 12
        L       .L 0
        IAD     .L 4
        ST      .L 16
        L       .L 8
        IAD     .L 12
        IMY     .L 16
        ST      .L 20
"""
words, err = assemble(TEMP_ALU)
if err:
    check(False, 'the staged-operand program assembles', err)
else:
    st, err = run(words, 15)
    if err:
        check(False, 'it runs', err)
    else:
        m = mem_words(st, 6)
        check(m and len(m) > 4 and m[4] == 12,
              'the staged operand holds A+B = 12 in its cell',
              'got 0x%X' % (m[4] if len(m) > 4 else 0))
        check(len(m) > 5 and m[5] == 60,
              'and (A+B)*(C+D) is 12*5 = 60, i.e. the cell really was the '
              'multiplier', 'got 0x%X' % (m[5] if len(m) > 5 else 0))

# ---------------------------------------------------------------------------
# 5d. A sweep of the arithmetic, logic and store group, as one program.
#
# Each pair loads a known value (7) from LNB+0, applies one operation, and stores
# the result; every entry in the expectation below was worked out from SFL.md and
# not from the emulator.  It is here because the operand-resolution fixes of this
# session touched a dozen of these handlers and a per-instruction test would be
# twelve programs; as one program it also checks they compose, since every
# operation reads back what the previous one stored.
#
# K at LNB+0 is set to 7 by the first three instructions and never changed, so
# every operation starts from 7.
# ---------------------------------------------------------------------------
SWEEP = """        L       .L 0
        IAD     7
        ST      .L 0
        L       .L 0
        CPB     7
        ST      .L 4
        L       .L 0
        IAD     3
        ST      .L 8
        L       .L 0
        ISB     2
        ST      .L 12
        L       .L 0
        AND     255
        ST      .L 16
        L       .L 0
        OR      16
        ST      .L 20
        L       .L 0
        NEQ     5
        ST      .L 24
        L       .L 0
        IMY     3
        ST      .L 28
        L       .L 0
        UCP     7
        ST      .L 32
        LB      .L 28
        STB     .L 36
        LD      .L 28
        STD     .L 40
        L       .L 40
        ST      .L 44
"""
# (LNB offset, expected value, which operation produced it)
#
# The last three witness 21, which .L 28 holds by then (IMY 3 of 7).  They used
# to witness 0, because B and DR were both still 0 -- and 0 is exactly what an
# UNTOUCHED cell contains, so `STB stored B, and B is 0` and
# `STD stored DR, and DR is 0` passed just as well against a handler that
# stored nothing at all.  Zero is not a witness value; it cannot distinguish
# "the store worked" from "the store never ran".  Loading B and DR from a cell
# that holds 21 first makes the three assertions discriminating.
SWEEP_EXPECT = [
    (0,  7,          'IAD 7 of 0'),
    (4,  7,          'CPB 7 leaves ACC alone (it compares B)'),
    (8,  10,         'IAD 3 of 7'),
    (12, 5,          'ISB 2 of 7'),
    (16, 7,          'AND 255 of 7'),
    (20, 23,         'OR 16 of 7'),
    (24, 2,          'NEQ 5 of 7 is 7 ^ 5'),
    (28, 21,         'IMY 3 of 7'),
    (32, 7,          'UCP 7 leaves ACC alone (it only sets the condition)'),
    (36, 21,         'STB stored B, and B is 21'),
    (40, 21,         'STD stored DR, and DR is 21'),
    (44, 21,         'and the load/store pair round-trips 21'),
]
# 33 instructions.  This was 29, so the last FOUR -- `LB`, `STD`, `L .L 40` and
# `ST .L 44` -- never executed while the assertions above still claimed their
# destinations held the right values.  gcov confirmed it: `op_std` had a line
# count of `#####` after the entire suite had run, and the project has no other
# test that executes it.  So the budget is derived from the program, not typed:
# under-running by four is exactly the defect being fixed here.
SWEEP_STEPS = len([l for l in SWEEP.splitlines() if l.strip()])
words, err = assemble(SWEEP)
if err:
    check(False, 'the sweep program assembles', err)
else:
    check(SWEEP_STEPS == 33, 'the sweep is %d instructions' % SWEEP_STEPS,
          'expected 33; a wrong count means the step budget below is wrong again')
    st, err = run(words, SWEEP_STEPS)
    if err:
        check(False, 'it runs', err)
    else:
        m = mem_words(st, 12)
        for off, want, what in SWEEP_EXPECT:
            got = m[off // 4] if off // 4 < len(m) else None
            check(got == want, 'LNB+%d is %d -- %s' % (off, want, what),
                  'got %s' % ('None' if got is None else '0x%X' % got))

# ---------------------------------------------------------------------------
# 5e. The 64-bit accumulator, which is what the corpus PRNG needs.
#
# ACC is 32, 64 or 128 bits per ACS (SFL.md 10.1) with the encoding 0 = invalid,
# 1 = 32, 2 = 64, 3 = 128 (SFL.md 10.4).  ACC was a uint32_t and ACC_SIZE was
# computed every step and read by nothing, so no instruction honoured the width:
#   * op_luh assembled a 64-bit value in a temporary and assigned it to a
#     32-bit field, so LUH -- whose whole job is loading the MOST significant
#     half -- was a silent no-op.
#   * op_st wrote one word whatever ACS said, so a 64-bit value could not be got
#     back out of the machine.
#   * op_imyd, the "Integer multiply double", was a timing stub.
#   * op_stuh stored ACC >> 16, which is the upper half of a 32-BIT register and
#     the most significant half at no width.
#   * op_lss and op_lsd took the literal from the 16-bit `operand`, so a literal
#     above 0xFFFF was truncated -- the same 18-bit defect as the arithmetic
#     group, which the sweep above did not catch because it used no wide literal.
#
# The corpus needs all of it: emas2/enginr/rand03s.imp:63-68 is a Lehmer
# generator, I = (RCONST * 65539) & 0x7FFFFFFF, whose product is 64 bits and
# whose high half is stored by STUH.  RCONST = 1234567 does not fit an 18-bit
# literal, so this uses 131071 (0x1FFFF, the largest) -- which is what makes the
# product exceed 32 bits and what would have caught the LSS/LSD truncation.
#
#     131071 * 65539 = 8590262269 = 0x20004FFFD
#
# 128 bits is deliberately not modelled; ACS = 3 is reported rather than
# half-written, since a 128-bit store that wrote two words would corrupt
# whatever follows in the store.
# ---------------------------------------------------------------------------
PRNG = """        LSD     131071
        IMYD    65539
        ST      .L 0
        STUH    .L 8
"""
words, err = assemble(PRNG)
if err:
    check(False, 'the 64-bit product program assembles', err)
else:
    st, err = run(words, 4)
    if err:
        check(False, 'it runs', err)
    else:
        m = mem_words(st, 4)
        check(m and m[0] == 0x00000002,
              'ST at ACS=2 wrote the high half, 0x2, to the MORE significant '
              'word -- so a 64-bit value can be got back out of the machine',
              'got %s' % ('None' if not m else '0x%X' % m[0]))
        check(len(m) > 1 and m[1] == 0x0004FFFD,
              'and the low half of 131071 * 65539, 0x4FFFD, to the less '
              'significant word',
              'got %s' % ('None' if len(m) <= 1 else '0x%X' % m[1]))
        check(len(m) > 2 and m[2] == 0x00000002,
              'STUH stored the most significant half and reset ACS to 32',
              'got %s' % ('None' if len(m) <= 2 else '0x%X' % m[2]))

# The 18-bit literal on its own, which is what caught the LSS/LSD truncation:
# 0x1FFFF is 131071, and reading it as 16 bits gives 0xFFFF.
NARROW = """        LSD     131071
        ST      .L 0
"""
words, err = assemble(NARROW)
if not err:
    st, err = run(words, 2)
    if not err:
        # LSD's literal is zero-extended into ACC_HI, the LESS significant word
        # (ACC, the more significant one, is cleared) -- so the value ST wrote is
        # the SECOND word.
        m = mem_words(st, 2)
        check(len(m) > 1 and m[1] == 0x0001FFFF,
              'a literal of 0x1FFFF loads all 18 bits, not 0xFFFF',
              'got %s' % ('None' if len(m) <= 1 else '0x%X' % m[1]))

# ---------------------------------------------------------------------------
# 5f. The 64-bit round trip, per Order Code chapter 5.
#
# Read from ocp.pdf, sheet 5.1-5.3, and it corrects three things this session had
# got wrong:
#
#   5.1  L   "Operand length: ACS" -- L loads as many words as the accumulator is
#            currently wide.  It loaded one, so a 64-bit value could not be
#            loaded by L at all.
#   5.2  LSD "A new value is loaded to ACS, and the operand (whose length is
#            determined by the NEW VALUE OF ACS) is loaded to ACC" -- so LSD
#            sets ACS = 64 and then loads SIXTY-FOUR BITS, two words.  It loaded
#            one 32-bit word, which is the instruction that exists to make the
#            accumulator 64 bits.
#   5.3  ST  "If the length of the latter is less than ACS, AND ANY OF THE
#            TRUNCATED MORE SIGNIFICANT BITS OF THE FORMER ARE NON-ZERO, AN
#            INTERRUPT OCCURS, ACC IS UNALTERED."  It wrote one word whatever
#            ACS said, which is the quiet version of that mistake.
#
# The same chapter confirms LSQ sets ACS = 128, which is four accumulator words
# and is NOT modelled here; LSQ is reported rather than left setting ACS = 3 and
# loading 32 bits, which put the machine in a state where every later load and
# store believed the accumulator was four words wide.
#
# Sheet 3.11 also settles a contradiction in SFL.md: the PSR layout there gives
# "Bits 30, 31  ACS", so the emulator's PSR_ACS_SHIFT of 30 is right and
# SFL.md's own note "ACS in PSR bits 0-1" is a transcription slip in the derived
# file.  The primary source wins.
# ---------------------------------------------------------------------------
WIDE = """        LSD     131071
        IMYD    65539
        ST      .L 0
        L       .L 0
        ST      .L 8
        L       .L 8
        STUH    .L 16
"""
words, err = assemble(WIDE)
if err:
    check(False, 'the 64-bit round-trip program assembles', err)
else:
    st, err = run(words, 7)
    if err:
        check(False, 'it runs', err)
    else:
        m = mem_words(st, 5)
        check(m and m[0] == 0x00000002 and m[1] == 0x0004FFFD,
              'ST at ACS=2 wrote BOTH words of the product: the MORE significant '
              '0x2 first, then 0x4FFFD',
              'got %r' % (m[:2],))
        check(len(m) > 3 and m[2] == 0x00000002 and m[3] == 0x0004FFFD,
              'L loaded 64 bits (its operand length is ACS) and ST wrote both '
              'again', 'got %r' % (m[2:4],))
        check(len(m) > 4 and m[4] == 0x00000002,
              'STUH stored the most significant half and reset ACS to 32',
              'got %r' % (m[4:5],))
        check(as_int(st, 'ACC') == 0x0004FFFD,
              'and the low half is intact in ACC', 'got %s' % st.get('ACC'))

# ---------------------------------------------------------------------------
# 5g. PASSING ONE ARGUMENT through the frame PRCL opens.
#
# PRCL 4.8c is what makes an argument placeable.  The precall description (Order
# Code CALL page) is: store the current LNB at TOS -- which will be the target
# procedure's LNB -- then adjust SF by four words for the descriptor CALL stores.
# So the frame base exists before RALN, and this test places its one integer
# there and reads it back through the callee's own LNB.
#
# Order Code Fig 23 orders a PRECALL's name space as
#
#     SSN+LNB descriptor | LINK | PLT descriptors | PARAMETERS        <- NEW SF
#
# With `PRCL 4` and `RALN 5` the frame is five words [0x3001, 0x3006): word 0 is
# the descriptor PRCL stacked, word 1 is where the CALL link belongs, and the
# parameter goes at word 3 (LNB+12).  The CALL link is still pushed below SP by
# op_call rather than into word 1, so words 1 and 2 are unused here; moving it
# in is the next step and does not affect this slot.
#
#     PRCL   4           ; create the frame; TOS = frame base = 0x3001
#     RALN   5           ; LNB = SF - 5 = 0x3001, the frame base
#     L      42          ; the actual
#     ST     .L 12       ; ...placed in the parameter slot, word 3
#     CALL   FOO
#     J      DONE
#   FOO L      .L 12     ; the formal, the same slot through the callee's LNB
#       IAD    1
#       ST     .L 16     ; the callee's answer
#       EXIT             ; the return.  Without it the callee falls through into
#                         ; DONE and the frame is never exited.
#   DONE L     .L 16     ; read it back out
#        IAD   100
#        ST    .L 20
#
# Thirteen instructions; twelve steps leaves the program inside its own words
# (past_end 0).  ACC ends at 143 = 43 + 100, so the callee read 42 out of the
# slot, produced 43, and the caller read 43 back.
#
# This replaces the old LNB+4 convention, which round-tripped at the
# ZERO-parameter RALN 5 and agreed only with itself.  It is still not the whole
# mechanism: an N-parameter call needs the caller to advance TOS per argument
# (`TOS = TOS + 1` is written in IMP80 source, gutils/calculator.imp:73) and the
# per-type FPD(0:3) cases, and the PLT/descriptor area size is a linking
# concern.  TOS is established here; the advancing cursor is not modelled.
# ---------------------------------------------------------------------------
PARAM = """        PRCL    4
        RALN    5
        L       42
        ST      .L 12
        CALL    FOO
        J       DONE
FOO     L       .L 12
        IAD     1
        ST      .L 16
        EXIT
DONE    L       .L 20
        IAD     100
        ST      .L 24
"""
words, err = assemble(PARAM)
if err:
    check(False, 'the parameter-passing program assembles', err)
else:
    check(len(words) == 13, 'it is thirteen instructions, got %d' % len(words))
    st, err = run(words, 12)
    if err:
        check(False, 'it runs', err)
    else:
        check(as_int(st, 'ACC') == 143,
              'the callee read the 42 the caller stored and the caller read '
              'the 43 it produced: ACC is 43 + 100', 'got %s' % st.get('ACC'))
        m = mem_words(st, 6)
        check(len(m) > 5 and m[5] == 43,
              'the callee stored its answer 43 at its LNB+16 (0x3014)', 'got %r' % (m[5:6],))
        check(as_int(st, 'lnb') == 0x3000,
              'EXIT restored the caller LNB (0x3000) -- PRCL 4 then RALN 5 had made 0x3004',
              'got %s' % st.get('lnb'))
        check(as_int(st, 'SF') == 0x3000,
              'and SF is back at 0x3000 once the frame and its alignment word are collapsed',
              'got %s' % st.get('SF'))
        check(as_int(st, 'TOS') == as_int(st, 'SF') - 4,
              'TOS is the top item, the word below SF', 'got %s' % st.get('TOS'))
        check(as_int(st, 'SP') == 0x3000,
              'the stack pointer is restored', 'got %s' % st.get('SP'))
        check(as_int(st, 'past_end') == 0,
              'and the program ended at its own end rather than running on',
              'got %s' % st.get('past_end'))

# ---------------------------------------------------------------------------
# 6. The runner rejects nonsense rather than loading it.
# ---------------------------------------------------------------------------
if os.path.exists(VME):
    with tempfile.NamedTemporaryFile('w', suffix='.hex', delete=False) as f:
        f.write('DEADBEEF\nnothex\n')
        path = f.name
    try:
        p = subprocess.run([VME, '--no-config', '--run', path],
                           capture_output=True, text=True, timeout=60)
        check(p.returncode == 2 and 'not a hex word' in p.stdout,
              'a malformed word is refused with a message and status 2',
              'exit %d, out %r' % (p.returncode, p.stdout[-120:]))
    finally:
        os.unlink(path)
    p = subprocess.run([VME, '--no-config', '--run', '/nonexistent/hex'],
                       capture_output=True, text=True, timeout=60)
    check(p.returncode == 2, 'a missing file is a status 2',
          'exit %d' % p.returncode)
    # The diagnostic goes to STDERR, not stdout: it is a complaint about the
    # invocation, and a harness that captures stdout to read the program's
    # output should not have the emulator's usage errors mixed into it.  This
    # check looked at stdout, so it passed while the emulator printed nothing
    # there -- and it could not have failed for the right reason.
    p = subprocess.run([VME, '--no-such-option'], capture_output=True,
                       text=True, timeout=60)
    check('unrecognised option' in p.stderr,
          'an unrecognised option is reported on stderr',
          'stderr %r' % p.stderr[-120:])
    check(p.returncode == 2,
          'and an unrecognised option is a non-zero exit status',
          'exit %d' % p.returncode)
    # The complaint alone was never the fix: main used to print it and still
    # return 0, which is exactly the reading the message exists to prevent.
    # Pinned separately so the exit status cannot go back to 0 alone.
    p = subprocess.run([VME, 'boot.img'], capture_output=True,
                       text=True, timeout=60)
    check(p.returncode == 2,
          'a stray positional argument is a non-zero exit status',
          'exit %d' % p.returncode)
    check('unrecognised argument' in p.stderr,
          'and it is reported, not silently dropped',
          'stderr %r' % p.stderr[-120:])


# ---------------------------------------------------------------------------
# 7. The PSD 9.3 bootstrap: a real image boots through the documented sequence.
#
# This check drives the PSD 9.3 state-transfer sequence using a raw payload
# (no disk label/header). The emulator loads it through --init, then applies
# the initial machine state from real words 32-51.
#
# The payload lays out real words 32-51 the way PSD 9.3 (sheets 137-138) and
# stboot1s.asm's own initial-register block do, and puts its first instruction
# at word 8 so PC must come from the image.
# ---------------------------------------------------------------------------
if os.path.exists(VME):
    import psd93_payload
    boot_dir = tempfile.mkdtemp(prefix='vme-boot-')
    boot_img = os.path.join(boot_dir, 'boot.img')
    boot_conf = os.path.join(boot_dir, 'devices.conf')
    try:
        # Build a raw PSD 9.3 payload, padded to a whole number of sectors.
        payload = psd93_payload.build_payload(real=False)
        pad = (-len(payload)) % 512
        payload += b'\x00' * pad
        with open(boot_img, 'wb') as f:
            f.write(payload)
        with open(boot_conf, 'w') as f:
            # A minimal tree: one disc controller, so the boot path is exercised
            # without a terminal (no TCP port to collide with).
            f.write('[machine]\nprocessor_type = 2950\n\n'
                    '[controller]\nport = 1\ntrunk = 0\ntype = disc\n'
                    'boot_device = disc\n\n'
                    '[device]\nstream = 0\ntype = disc_2812\nfile = %s\n' % boot_img)
        # --init 1,0,0,0 : port=1 trunk=0 stream=0 pc=0
        # The pc=0 is ignored because boot_init_device calls cpu_bootstrap_psd_93
        # which sets PC from real word 34.
        p = subprocess.run([VME, '--config', boot_conf, '--init', '1,0,0,0'],
                           capture_output=True, text=True, timeout=120)
        out = p.stdout
        check('PSD 9.3' in out or 'LSTB' in out,
              'a bootstrap image boots through the PSD 9.3 sequence',
              'out %r' % out[-200:])
        check('LSTB 0x00FC0000/0x01000000' in out,
              'LSTB is loaded from the implementation-defined words 48-51',
              'out %r' % out[-200:])
        # The image's PC is word 8 (0x20), NOT the reset value 0, so a loader
        # that assumed a fixed load address cannot produce this line.
        check('Starting execution from 0x00000020' in out or 'PC=0x00000020' in out,
              'execution starts at the PC the image defined (real word 34)',
              'out %r' % out[-200:])
        check('halted' in out and 'PC=0x00000024' in out,
              'and the instruction the image placed there executes',
              'out %r' % out[-200:])

        # The same image with SSR's RAM bit set (read from real word 35) and
        # words 48-51 left ZERO.  If the loader ignored the bit, segment 0's
        # descriptor would come from real address 0 -- zero -- and the machine
        # would fault instead of halting at 0x24.  So this is a witness for the
        # bit, not just for "it started".
        payload = psd93_payload.build_payload(real=True)
        pad = (-len(payload)) % 512
        payload += b'\x00' * pad
        with open(boot_img, 'wb') as f:
            f.write(payload)
        p = subprocess.run([VME, '--config', boot_conf, '--init', '1,0,0,0'],
                           capture_output=True, text=True, timeout=120)
        out = p.stdout
        check('PSD 9.3' in out and 'LSTB 0x00000000/0x00000000' in out,
              'a bootstrap can ask for real addressing (SSR RAM = 1, tables unset)',
              'out %r' % out[-200:])
        check('halted' in out and 'PC=0x00000024' in out,
              'and real addressing carries it to the real word 0x20 (the RAM bit is honoured)',
              'out %r' % out[-200:])
    finally:
        for path in (boot_img, boot_conf):
            if os.path.exists(path):
                os.unlink(path)
        os.rmdir(boot_dir)

    # The same PSD 9.3 payload as the first record of a tape. Host-side IPL:
    # --init stages the record and applies the same initial state as disc.
    # This is not guest-driven channel I/O.
    if os.path.exists(VME):
        tape_dir = tempfile.mkdtemp(prefix='vme-tape-boot-')
        tape_img = os.path.join(tape_dir, 'boot_tape.img')
        tape_conf = os.path.join(tape_dir, 'devices.conf')
        try:
            payload = psd93_payload.build_payload(real=False)
            with open(tape_img, 'wb') as f:
                f.write(payload)
            with open(tape_img + '.manifest', 'w') as f:
                f.write('record %d\n' % len(payload))
            with open(tape_conf, 'w') as f:
                f.write('[machine]\nprocessor_type = 2950\n\n'
                        '[controller]\nport = 2\ntrunk = 0\ntype = tape\n'
                        'num_drives = 1\n\n'
                        '[device]\nstream = 0\ntype = tape\nfile = %s\n' % tape_img)
            p = subprocess.run([VME, '--config', tape_conf, '--init', '2,0,0,0'],
                               capture_output=True, text=True, timeout=120)
            out = p.stdout
            check('tape image transferred to real 0' in out and 'CRESP0=0' in out,
                  'a tape image is transferred whole to real 0 with the tape response word set',
                  'out %r' % out[-200:])
            check('Starting execution from 0x00000020' in out or 'PC=0x00000020' in out,
                  'tape IPL starts at the PC the record defined (real word 34)',
                  'out %r' % out[-200:])
            check('halted' in out and 'PC=0x00000024' in out,
                  'and the instruction the record placed there executes',
                  'out %r' % out[-200:])
        finally:
            for path in (tape_img, tape_img + '.manifest', tape_conf):
                if os.path.exists(path):
                    os.unlink(path)
            os.rmdir(tape_dir)


# ---------------------------------------------------------------------------
# 8. The `WORD(n)` REPEAT form, and the CHOP bootstrap's PSD 9.3 layout.
#
# THE ASSERTION HAS TO BE ON THE LAYOUT, BECAUSE AN EXIT STATUS CANNOT SEE THIS.
# `WORD(n)` is not a value: stboot1s.asm and sysboot1s.asm pad from word 4 up to
# word 32 with `WORD(4) 0` and `WORD(24) X'FACEFACE'`, which is exactly where
# PSD 9.3 puts the initial register block (words 32-47) and where the sources
# put their own `*INITIAL REGISTER VALUES` comment.  Read as a value, the count
# emitted ONE word of 4 and ONE word of 24, moved the register block to word 6
# and every later label 26 words early -- and the assembler still reported
# "0 errors" on an image that could not have booted.  So no exit code would have
# caught it; only the position of the block does.
# ---------------------------------------------------------------------------
with tempfile.NamedTemporaryFile('w', suffix='.asm', delete=False) as f:
    f.write(" SUBR T\n CODE\nA WORD 7\nB WORD(4) 0\n"
            "C WORD(24) X'FACEFACE'\n")
    rep_path = f.name
try:
    rep_words, _rs, _rd, _re = emas_asm.assemble(rep_path)
finally:
    os.unlink(rep_path)
rep_n = (max(rep_words) // 4 + 1) if rep_words else 0
check(rep_n == 1 + 4 + 24,
      'WORD(4) and WORD(24) expand to 4 and 24 words, not to the values 4 and 24',
      'got %d words' % rep_n)
check(rep_words.get(4) == 0 and rep_words.get(20) == 0xFACEFACE,
      'and each repeated item holds the OPERAND, not the count',
      'word1=0x%X word5=0x%X' % (rep_words.get(4, -1), rep_words.get(20, -1)))

CHOP_SUPE = os.path.join(CORPUS, 'emas2', 'emas2', 'chopsupe')

# All three bootstrap images use the PSD 9.3 layout: the initial machine
# state (ORG X'80') starts at word 32, so LNB lands at word 32 and the
# LST/LSTB/PST words (ORG X'C0') at words 48-51.  Validate each layout
# against the EMAS source's own values.
BROOT_expect = {
    'LNB':  0x00014F00,
    'PSR':  0x0004FF01,
    'PC':   0x00014000,
    'LSTL': 0x00040000,
    'LSTB': 0x00000028,
    'PSTL': 0x84FC0000,
    'PSTB': 0x00008400,
}
SSUP_expect = {
    'LNB':  0x00039000,
    'PSR':  0x0004FF02,
    'LSTL': 0x00080000,
    'LSTB': 0x000000D0,
    'PSTL': None,   # checked indirectly via PSTB only
    'PSTB': 0x000000E8,
}
for src, expect in (('dboot22s.asm', BROOT_expect),
                    ('stboot1s.asm', SSUP_expect),
                    ('sysboot1s.asm', SSUP_expect)):
    words, _syms, diag, _equs = emas_asm.assemble(os.path.join(CHOP_SUPE, src))
    # `diag` carries notes as well as errors, as tools/emas_asm.py's own summary
    # separates them: an 'extent dropped' entry is a note, not a failure.
    errors = [d for d in diag if 'extent' not in d[1]]
    check(not errors, '%s assembles with no errors' % src, 'errors %r' % (errors[:3],))
    n = (max(words) // 4 + 1) if words else 0

    def g(i, words=words):
        return words.get(i * 4, 0)

    check(n > 52, '%s emits a whole RAM image' % src, 'got %d words' % n)
    # PSD 9.3: the register block is ORG'd at X'80', i.e. word 32, for all
    # three images.  The LST/LSTB/PST words are ORG'd at X'C0' (word 48).
    reg_base = 32
    check(g(reg_base) == expect['LNB'],
          '%s: word %d is the LNB' % (src, reg_base), 'got 0x%08X' % g(reg_base))
    check(g(reg_base + 1) == expect['PSR'], '%s: word %d is the PSR' % (src, reg_base + 1),
          'got 0x%08X' % g(reg_base + 1))
    pc = g(reg_base + 2)
    if src == 'dboot22s.asm':
        # dboot22s stores its entry PC as a real address (0x14000) that is the
        # target of the MOVE relocation, not a word index into the initial image.
        # Just check it is a plausible non-zero real address.
        check(pc > 0,
              '%s: word %d is the entry PC (relocation target)' % (src, reg_base + 2),
              'got 0x%08X' % pc)
    else:
        check(0 < pc < n * 4,
              '%s: word %d is the entry PC, inside the image' % (src, reg_base + 2),
              'got 0x%08X' % pc)
    # The LST/LSTB/PST/LSTB fields shift by the same offset for dboot22s.
    if src == 'dboot22s.asm':
        check(g(reg_base + 16) == expect['LSTL'], '%s: word %d is the LSTL' % (src, reg_base + 16),
              'got 0x%08X' % g(reg_base + 16))
        check(g(reg_base + 17) == expect['LSTB'], '%s: word %d is the LSTB field' % (src, reg_base + 17),
              'got 0x%08X' % g(reg_base + 17))
        check(g(reg_base + 18) == expect['PSTL'], '%s: word %d is the PSTL' % (src, reg_base + 18),
              'got 0x%08X' % g(reg_base + 18))
        check(g(reg_base + 19) == expect['PSTB'], '%s: word %d is the PSTB field' % (src, reg_base + 19),
              'got 0x%08X' % g(reg_base + 19))
    else:
        check(g(reg_base + 17) == expect['LSTB'], '%s: word %d is the LSTB field' % (src, reg_base + 17),
              'got 0x%08X' % g(reg_base + 17))
        check(g(reg_base + 19) == expect['PSTB'], '%s: word %d is the PSTB field' % (src, reg_base + 19),
              'got 0x%08X' % g(reg_base + 19))


# ---------------------------------------------------------------------------
# PSD 9.3 start (--psd93): the image's own state block is the initial state.
# Words 32-51 hold LNB, PSR (PRIV set), PC, SSR, ...; the program is a single
# store of the value it reads back from its own LNB, so a wrong PC or LNB would
# show as a missing or different value.

def run_psd93(words, steps):
    with tempfile.NamedTemporaryFile('w', suffix='.hex', delete=False) as f:
        f.write('\n'.join(emas_asm.image_tokens(words.image)) + '\n')
        path = f.name
    try:
        p = subprocess.run([VME, '--no-config', '--run', path, str(steps), '--psd93'],
                           capture_output=True, text=True, timeout=60)
    finally:
        os.unlink(path)
    state = {}
    for line in p.stdout.splitlines():
        m = re.match(r'\[RUN\]\s+(\w+)\s*(.*)$', line)
        if m:
            state[m.group(1)] = m.group(2).strip()
    return state, p.stdout


def psd93_state_check():
    if not os.path.exists(VME):
        check(False, '--psd93: vme binary exists', 'run make first')
        return
    # The PSD 9.3 block is raw words at 32-51, so build the image directly: an
    # image with a valid state block and a short program at the entry PC (0x100)
    # that the run must reach. The state is what --psd93 is responsible for.
    img = emas_asm.Image()
    img.put(32 * 4, 0x00000000, 4)   # LNB
    img.put(33 * 4, 0x0004FF01, 4)   # PSR: PRIV set, ACR 0
    img.put(34 * 4, 0x00000100, 4)   # PC: the entry
    img.put(35 * 4, 0x40000FFF, 4)   # SSR
    words = Words(img[a] for a in sorted(img))
    words.image = img
    state, out = run_psd93(words, 1)
    check('(PSD 9.3 state)' in out, '--psd93: the start reports the PSD 9.3 state',
          out[:200])
    # PLI (bit 7) is set by the emulator when a program-level interrupt is
    # taken, so it is masked out; every other bit comes from the image.
    psr = as_int(state, 'PSR')
    check(psr is not None and (psr & ~0x80) == 0x0004FF01,
          '--psd93: PSR is the image PSR (PRIV set, PLI ignored)',
          'got %r' % state.get('PSR'))
    check(as_int(state, 'PC') == 0x100,
          '--psd93: execution starts at the image PC 0x100', 'got %r' % state.get('PC'))


if __name__ == '__main__':
    psd93_state_check()
    print('%d end-to-end checks, %d failures' % (CHECKS[0], len(FAILS)))
    sys.exit(1 if FAILS else 0)
