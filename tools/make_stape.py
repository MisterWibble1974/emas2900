#!/usr/bin/env python3
"""Build an S-series IPL tape and the IPL image the (emulated) IPL hardware would load from it.

  tools/make_stape.py stboot1s.asm emas-s.img emas-s-cfg.img out.tap out.hex [stream [port]]

stboot1s.asm  the bootstrap, assembled here with the emulator's assembler (tools/emas_asm.py);  emas-s.img  CHOPSUPE as tools/compile_s.sh makes it;
emas-s-cfg.img  the same with the configuration table patched in (tools/make_sconfig.py): only its table is used.
Tape layout, as stboot1s reads it:  [stboot record] TM TM [header record] [CHOPSUPE in 4 KB blocks] TM TM.
Header record words: 0 = end of data, 1 = header length (stboot reads (end - hdr) / 4 KB blocks); 4 KB, zero padded.
out.hex is what the IPL would leave in store: stboot at real 0 with B (boot stream<<8 | DCU port), A0/A1 (length and real
address of the config table) set the way SEM/APF set them, and the table itself in top of store.
"""
import importlib.util, os, re, struct, sys, tempfile

VME = os.environ.get('VME_DIR') or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'emulator')

def rec(f, data):
    f.write(struct.pack('<I', len(data)) + data + struct.pack('<I', len(data)))

stboot, img, cfg, tap, hexf = sys.argv[1:6]
stream = int(sys.argv[6], 0) if len(sys.argv) > 6 else 0
port = int(sys.argv[7], 0) if len(sys.argv) > 7 else 2
# The assembler addresses stboot1s's own data as (LNB+offset) from the start of the code, so LNB must point at the code that is
# running.  The original sets LNB = X'39000' and runs the code at X'3E000' after moving it, which cannot reach its data.  Here the
# code is put at X'3E000' by the host as well as at 0, LNB = X'3E000', and the bootstrap's own move is made a self-move.
src = open(stboot).read()
src = re.sub(r"^ LSD X'18001000'/0.*\n LD  X'18001000'/X'3E000'\n MV\n", "", src, flags=re.M)   # the move to X'3E000' (done by the host)
src = src.replace("WORD X'39000' * LNB", "WORD X'3E000' * LNB")
src = src.replace("WORD X'39005' * SF", "WORD X'3E014' * SF")  # SF = LNB + 5 words
# The four initial segment table entries are written in stboot1s's own layout (flag/limit word, then real address; the lines labelled
# CONL/CONAD and STEAD are one entry each: the LWORD is really one word and the WORD after it the address).  The emulator's entries
# are word0 = limit<<7 (+ keys), word1 = X'80000001' | real address.  TRANSLATED, not known: the S hardware's own bit assignments.
for old, new in (
    ("LWORD X'0000000001FFC004'", "WORD X'0003FF80'\n WORD X'80000001'"),            # seg 0: real 0, all 256K
    ("LWORD X'0000080002000004'", "WORD X'00000F80'\n WORD X'80000801'"),             # seg 1: real X'800', 4K
    ("CONL LWORD X'0000000000BFC004'", "CONL WORD X'00000000'"),                      # seg 2: length ORed in, CONAD = address
    ("LWORD X'000000000BFCC004'", "WORD X'00000F80'"),                                # TCB area: 4K, STEAD = address
):
    assert old in src, old
    src = src.replace(old, new)
# A 2900 double word holds its LEAST significant word first (a descriptor's type word, then its address; an STE's flags and limit,
# then its real address), which is how stboot1s writes them.  The assembler stores LWORD high word first, so write two words.
def lwords(m):
    v = m.group(3) and int(m.group(3), 16) or 0
    return '%s WORD X\'%08X\'\n WORD X\'%08X\'' % (m.group(1), v & 0xFFFFFFFF, v >> 32)
src = re.sub(r"^(\w*)[ \t]+LWORD[ \t]+(X'([0-9A-Fa-f]+)'|0)", lwords, src, flags=re.M)
assert "MV" not in src.split("GO ST")[1].split("JLK MODPC")[0] and "X'3E014'" in src
with tempfile.NamedTemporaryFile('w', suffix='.asm', delete=False) as t:
    t.write(src)
spec = importlib.util.spec_from_file_location('emas_asm', VME + '/tools/emas_asm.py')
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
# emas_asm.py lays a bare 16-bit `.T`/`.B` form (LSS.T, ST.T, J.T ...) out as 32 bits and writes it as 0000 xxxx.  A zero halfword in front of
# a jump target is an illegal function, and dboot22s's own image has them (it never executes them, or is fixed by CHOPFIX).  Here they are
# laid out as the 16-bit instructions they are.  (Not changed in emas_asm.py itself: that would alter dboot22s's image.)
_raw = mod.encode_ins
def _enc(*a, **k):
    if a[0] == 'J' and a[1] == 'T':        # J.T, jump to the address in TOS: emas_asm plants a relative jump to the next instruction
        mod.LAST_LENGTH[0] = 2
        return (mod.CODE7['J'] << 9) | 0x180 | (6 << 2)      # function | k=3 | k'=0 | k"=6 (TOS), as LSS.T is 0x6398
    w = _raw(*a, **k)
    if a[1] == 'D' and isinstance(w, int) and w > 0xFFFF and ((w >> 18) & 7) == 0 and not re.match(r"^\s*(-?\d+|X'[0-9A-Fa-f]+')\s*$", a[2]):
        w |= 2 << 18        # LSS.D VAR is (DR+(LNB+VAR)); the assembler plants it as DR + the address of VAR (a literal)
    if isinstance(w, int) and w > 0xFFFF and ((w >> 23) & 3) == 3 and ((w >> 18) & 7) == 2:
        # (LNB+N): the hardware scales N by 4 (a word displacement), the assembler writes the byte offset.
        n = w & 0x3FFFF
        assert n % 4 == 0, (a, n)
        w = (w & ~0x3FFFF) | (n // 4)
    if isinstance(w, int) and 0 < w <= 0xFFFF:
        mod.LAST_LENGTH[0] = 2
    return w
mod.encode_ins = _enc
asm, syms, diag, equs = mod.assemble(t.name)
os.unlink(t.name)
if os.environ.get('STB_SYMS'):
    for k in sorted(syms, key=lambda k: syms[k].addr): print('%-12s %04X' % (k, syms[k].addr))
errs = [d for d in diag if 'extent' not in d[1]]
if errs:
    sys.exit('stboot1s: %s' % (errs[:3],))
sb = bytearray(max(a + asm.width[a] for a in asm))
for a in asm:
    sb[a:a + asm.width[a]] = int(asm[a]).to_bytes(asm.width[a], 'big')
im = open(img, 'rb').read()
cf = open(cfg, 'rb').read()
tlen, taddr = struct.unpack('>II', cf[16:24])
im = bytearray(im.rstrip(b'\0'))
# stboot1s ends with ACT: the process state is taken from segment 1 (real X'800') of the image it has just read, in the layout of
# PSD 9.3's words 32-47 (LNB, PSR, PC, SSR, SF, IT, IC, CTB, XNB, B, DR, A0-A3).  The CHOPFIX image has that state at X'80' (it is
# started by the IPL hardware); the S image's own X'800' block is not in the sources, so it is copied from there.  ASSUMPTION.
im[0x800:0x880] = im[0x80:0x100]    # dboot22s also reads PSTL/PSTB through the same segment: (CTB+N) = X'80'+X'4C' on the P layout
if os.environ.get('STB_AUTOSLOAD'):         # AUTO SLOAD parameters (what VME_AUTO_SLOAD puts at real word 3 on the disc path)
    im[12:16] = struct.pack('>I', int(os.environ['STB_AUTOSLOAD'], 0))
im = bytes(im)
im += b'\0' * (-len(im) % 4096)
with open(tap, 'wb') as f:
    rec(f, bytes(sb))
    f.write(b'\0' * 8)                      # two tape marks
    hdr = struct.pack('>II', len(im), 0)
    rec(f, hdr + b'\0' * (4096 - len(hdr)))
    for i in range(0, len(im), 4096):
        rec(f, im[i:i + 4096])
    f.write(b'\0' * 8)
struct.pack_into('>I', sb, 0xA4, stream << 8 | port)    # B
struct.pack_into('>II', sb, 0xB8, tlen, taddr)          # A2, A3 (the emulator's 64-bit ACC; it has no A0, A1)
store = bytearray(4 * 1024 * 1024)
store[:len(sb)] = sb
store[0x3E000:0x3E000 + len(sb)] = sb
store[taddr:taddr + tlen] = cf[taddr:taddr + tlen]
with open(hexf, 'w') as f:
    for i in range(0, len(store), 4):
        f.write('%08X\n' % struct.unpack('>I', store[i:i + 4])[0])
print('table', hex(taddr), tlen, 'image', len(im), 'bytes')
