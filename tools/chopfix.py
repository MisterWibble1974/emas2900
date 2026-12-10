#!/usr/bin/env python3
"""Host-side CHOPFIX for the ICL 2950 P-series CHOPSUPE IPL image.

Rebuilt from emas2/emas2/chopsupe/cfix7as.imp (CHOPFIX VSN 7A) against the
dboot22s.asm bootstrap.  The original CHOPFIX ran on EMAS and fixed the linked
object into CHOPIPL; this writes the same image directly from the linked areas.

Layout produced (real addresses in the running machine):

    0x00000  dboot22s bootstrap, including the PSD 9.3 state at 0x80
    0x08000  INFO block (0x400): IDLE word, ACT words at +0x20, LST at +0x80,
             IST at +0x200
    0x08400  PST (public segment table)
    0x08800  zero block
    0x08C00  zero block, second half is the disc comms area at 0x8E00
    0x09000  zero block
    0x09200  public 7 (post-mortem segment descriptor)
    0x09400  PS block: the process state ACT loads
    0x09800  linked CHOPSUPE code (virtual 0x80B00000, segment 44)
     ...     linked GLA (virtual 0x80B40000, segment 45), block aligned
     ...     global stack block and two 0xEE blocks

dboot22s copies 0x15000..0x1BFFF to 0x8000 and 0x20000.. to 0xF000, then
ACT.X 0 activates the block at XNB 0x8020, so the file stores the low part at
0x15000 and the rest at 0x20000 with the overlay hole 0x1C000..0x1FFFF empty.

Usage: chopfix.py <objdir> <dboot.bin> <out.img>
       writes out.img (binary PSD 9.3 memory image) and out.img.hex
       (the same words as whitespace-separated hex, for vme --run).
"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omflink import Module, link

# Module order and virtual regions from makepchop.txt / cfix7as.imp.
ORDER = os.environ.get('CHOPFIX_ORDER', 'chop22bs grope22s disc23s form17s choper36s mindiags tape80s gdc03s gpc40s').split()

CODE_VA = 0x80B00000       # CODESEG (PUBLIC0+44) << 18
GLA_VA = 0x80B40000        # GLASEG (PUBLIC0+45) << 18
PUBLIC0 = 8192
NONSLAVED = 0x20000000
LIM_MASK = 0x0003FF80
LAST_PUB_SEG = 0x13F       # TOPPSEG (0x213F) - 0x2000

INFO_RA = 0x8000
LST_OFF = 0x80
IST_RA = 0x8200
PST_RA = 0x8400
DISCCA_RA = 0x8E00
PUB7_RA = 0x9200
PS_RA = 0x9400
CODE_RA = 0x9800
MAXSEG = 32
STACKSEG = PUBLIC0 + 46
STACK_SIZE = 0x3FC00
GLOBSTK_GAP = 0x800


def st_entry(buf, off, segno, slaved, seglim, ra, execbit, wacr, racr):
    """Non-paged, non-shared, fixed segment table entry (cfix7as ST ENTRY)."""
    if segno >= 0x2000:
        segno -= 0x2000
    apf = (execbit << 28) | (wacr << 24) | (racr << 20)
    w0 = ((seglim - 1) & LIM_MASK) | apf | slaved
    w1 = (ra & 0x0FFFFFFF) | 0x80000000
    struct.pack_into('>II', buf, off, w0, w1)


def put32(buf, off, value):
    struct.pack_into('>I', buf, off, value & 0xFFFFFFFF)


def build(objdir, dboot_path, verbose=False):
    mods = [Module(os.path.join(objdir, name + '.obj')) for name in ORDER]

    # FIX places each area of each module one after another.  SST/UST regions
    # are derived from the code/GLA sizes, so link twice before the final pass.
    region = {1: CODE_VA, 2: GLA_VA, 3: 0, 4: 0, 5: 0}
    for _ in range(2):
        placed, syms, rep, base = link(mods, region)
        region[4] = region[1] + ((len(placed[1]) + 15) & ~15)
        region[5] = region[2] + ((len(placed[2]) + 15) & ~15)
    placed, syms, rep, base = link(mods, region)

    if 'ENTER' not in syms:
        raise SystemExit("chopfix: ENTER entry point not found in the linked object")
    _, entry_area, entry_loc, _ = syms['ENTER']
    ep_ad = struct.unpack('>I', placed[entry_area][entry_loc + 4:entry_loc + 8])[0]
    if not (CODE_VA <= ep_ad < CODE_VA + len(placed[1])):
        raise SystemExit("chopfix: ENTER descriptor addresses 0x%08X, outside the code area" % ep_ad)

    # FIX places SST (area 4) after the code and UST (area 5) after the GLA;
    # the recovered image's segment lengths include them (0x1D000 and 0x3C08).
    def pad16(data):
        return data + b'\0' * ((16 - len(data) % 16) % 16)

    code = pad16(bytes(placed[1])) + bytes(placed[4])
    gla = pad16(bytes(placed[2])) + bytes(placed[5])
    code_len = (len(code) + 0x3FF) & ~0x3FF
    code = code + b'\0' * (code_len - len(code))
    gla_len = len(gla)
    if not code_len or not gla_len:
        raise SystemExit("chopfix: empty code or GLA area")

    code_blocks = (code_len + 0x3FF) >> 10
    gla_blocks = (gla_len + 0x3FF) >> 10

    boot = bytearray(open(dboot_path, 'rb').read())
    if len(boot) < 0x14000:
        raise SystemExit("chopfix: %s is too short to be dboot22s" % dboot_path)

    # dboot22s.asm carries the published form of its temporary local segment
    # table at words 10-13; CHOPFIX replaces it with the mapping dboot runs
    # under: segment 0 identity with the full 256 KB limit, segment 1 based at
    # 0x80 for the LNB area.
    for off, value in zip(range(0x28, 0x38, 4),
                          (0x3FF3FF80, 0x80000001, 0x2FF00000, 0x80000081)):
        put32(boot, off, value)
    # Words 42-43 hold the DR the p3 overlay descriptor is fixed to
    # (cfix7as.imp: LONGINTEGER(ACODE+X'A8')=OVERLAY DESCR).
    put32(boot, 0xA8, 0x18004000)
    put32(boot, 0xAC, 0x00004000)

    # ---- the tape stream, in real-address order from RA 0x8000 -------------
    # cfix7as writes these 1 KB blocks in this order (TREAT BLOCK advances RA):
    #   0x8000 INFO, 0x8400 PST (overwritten later), 0x8800 zero,
    #   0x8C00 disc comms area (half block), 0x9000 post-mortem (public 7),
    #   0x9400 UNDUMP (the process state ACT loads), 0x9800 code, GLA,
    #   then zero (global stack), two 0xEE blocks.
    gla_ra = CODE_RA + (code_blocks << 10)
    next_ra = gla_ra + (gla_blocks << 10)
    globstk_ra = next_ra + GLOBSTK_GAP
    mem = bytearray(next_ra + 0xC00)

    # ---- INFO block: IDLE word, ACT words, LST, IST ------------------------
    put32(mem, INFO_RA, 0x4F801111)                       # IDLE 1111
    for off in range(INFO_RA + 224 * 4, INFO_RA + 256 * 4, 4):
        mem[off:off + 4] = b'INFO'
    put32(mem, INFO_RA + 0x20, MAXSEG << 18)              # ACTLSTB0
    put32(mem, INFO_RA + 0x24, INFO_RA + LST_OFF)         # ACTLSTB1: LST address
    put32(mem, INFO_RA + 0x2C, STACKSEG << 18)            # ACTSSN
    # local segment 0: nonslaved, full limit, RA 0, exec, ACR 15/15 (maps virtual to real)
    st_entry(mem, INFO_RA + LST_OFF + 0 * 8, 0, NONSLAVED, 0x40000, 0, 1, 15, 15)
    # local segment 1: the LNB area, limit 0x100, RA 0x80
    st_entry(mem, INFO_RA + LST_OFF + 1 * 8, 1, 0, 0x100, 0x80, 0, 1, 1)
    # IST(0): the only entry cfix7as fills in (12 entries of 8 words at IST_RA)
    put32(mem, IST_RA + 0x00, 0x200)                      # LNB
    put32(mem, IST_RA + 0x04, 0x0014FF01)                 # PSR
    put32(mem, IST_RA + 0x08, INFO_RA)                    # PC
    put32(mem, IST_RA + 0x0C, 0x01800FFF)                 # SSR (VA mode)
    put32(mem, IST_RA + 0x10, 0x204)                      # SF

    # ---- PST: public segment table ----------------------------------------
    for seg in range(4):                                  # ISTs 0-3 share one IST
        st_entry(mem, PST_RA + seg * 8, PUBLIC0 + seg, 0, 16 * 32, IST_RA, 0, 1, 1)
    st_entry(mem, PST_RA + 6 * 8, PUBLIC0 + 6, 0, 0x1800, 0x3000, 0, 1, 1)     # restart stack
    st_entry(mem, PST_RA + 7 * 8, PUBLIC0 + 7, 0, 0x200, PUB7_RA, 0, 1, 1)     # post mortem
    st_entry(mem, PST_RA + 10 * 8, PUBLIC0 + 10, NONSLAVED, 0x400, DISCCA_RA, 0, 1, 1)
    st_entry(mem, PST_RA + 11 * 8, PUBLIC0 + 11, 0, 8 * (LAST_PUB_SEG + 1), PST_RA, 0, 1, 1)
    st_entry(mem, PST_RA + 44 * 8, PUBLIC0 + 44, 0, code_len, CODE_RA, 1, 0, 1)
    st_entry(mem, PST_RA + 45 * 8, PUBLIC0 + 45, 0, gla_len, gla_ra, 0, 1, 1)
    st_entry(mem, PST_RA + 46 * 8, PUBLIC0 + 46, 0, STACK_SIZE, globstk_ra, 0, 1, 1)
    st_entry(mem, PST_RA + 47 * 8, PUBLIC0 + 47, 0, 0x400, PS_RA, 0, 1, 1)
    st_entry(mem, PST_RA + 64 * 8, PUBLIC0 + 64, 0, 0x40000, 0, 0, 1, 1)       # real 0

    # ---- PS block (UNDUMP): the process state ACT loads --------------------
    for off in range(PS_RA + 224 * 4, PS_RA + 256 * 4, 4):
        mem[off:off + 4] = b'UNDU'
    lnb = STACKSEG << 18
    put32(mem, PS_RA + 0x00, lnb)
    put32(mem, PS_RA + 0x04, 0x00140001)                  # PSR: PRIV=1 ACS=1 ACR=1
    put32(mem, PS_RA + 0x08, ep_ad)
    put32(mem, PS_RA + 0x0C, 0x0180FFFF)                  # SSR: VA mode, all masked
    put32(mem, PS_RA + 0x10, lnb + 28)                    # SF
    put32(mem, PS_RA + 0x20, GLA_VA)                      # XNB
    put32(mem, PS_RA + 0x28, 0xB0000000 + gla_len)        # DR0
    put32(mem, PS_RA + 0x2C, GLA_VA + entry_loc)          # DR1

    # ---- code, GLA, global stack ------------------------------------------
    mem[CODE_RA:CODE_RA + code_len] = code
    mem[gla_ra:gla_ra + gla_len] = gla
    mem[next_ra + 0x400:next_ra + 0xC00] = b'\xEE' * 0x800

    # ---- pack into dboot's two load windows -------------------------------
    # dboot22s moves X'7000' bytes from X'15000' to X'8000', then the rest
    # from X'20000' to X'F000' (X'1C000'-X'1FFFF' is the OCP overlay hole), so
    # the stream above is contiguous from RA 0x8000.
    stream = bytes(mem[INFO_RA:])
    img = bytearray(0x20000 + max(0, len(stream) - 0x7000))
    img[0:0x15000] = boot[:0x15000]
    first = stream[:0x7000]
    img[0x15000:0x15000 + len(first)] = first
    img[0x20000:] = stream[0x7000:]

    info = {
        'code_len': code_len, 'gla_len': gla_len, 'entry': ep_ad,
        'gla_ra': gla_ra, 'stack_ra': globstk_ra, 'size': len(img),
        'unresolved': dict(rep),
    }
    if verbose:
        print("chopfix: code 0x%X, GLA 0x%X, ENTER 0x%08X, image 0x%X bytes"
              % (code_len, gla_len, ep_ad, len(img)))
    return bytes(img), info


def main(argv):
    if len(argv) != 4:
        print("usage: chopfix.py <objdir> <dboot.bin> <out.img>", file=sys.stderr)
        return 2
    objdir, dboot, out = argv[1], argv[2], argv[3]
    img, info = build(objdir, dboot, verbose=True)
    with open(out, 'wb') as f:
        f.write(img)
    hexpath = out + '.hex'
    with open(hexpath, 'w') as f:
        for i in range(0, len(img), 4):
            f.write('%08X\n' % struct.unpack('>I', img[i:i + 4])[0])
    print("chopfix: %s (%d bytes), %s (%d words)" % (out, len(img), hexpath, len(img) // 4))
    print("chopfix: ENTER 0x%08X  code 0x%X  GLA 0x%X  stack 0x%X"
          % (info['entry'], info['code_len'], info['gla_len'], info['stack_ra']))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
