#!/usr/bin/env python3
"""Host-side SUPFIX: link the compiled supervisor modules into the file CHOPSUPE's LOAD SUP reads.

The original SUPFIX is not in the source corpus; this follows what chop22bs.imp (LOAD SUP,
ACTIVATE SUP) needs of the file:

    word 0  end of file (code + GLA, in bytes)       GLASIZE = (w0 - w6 + 4095) & ~4095
    word 1  start of the code (here 0x20)            CODESIZE = (w6 - w1 + 4095) & ~4095
    word 6  start of the GLA (a page boundary)
    word 7  GLA offset of the entry descriptor ENTER (ACTIVATE SUP: DR1 = GLAAD + w7; PC = word 1 of it)

The file is read into the code segment (public 8, virtual 0x80200000) from byte 0, so a file offset
is also the segment offset: the code area starts at virtual 0x80200000 + 0x20.  The GLA pages are
read into public 9 (virtual 0x80240000) from file offset w6.

Usage: supfix.py <objdir> <out.bin>
Each area 1/2 is padded to 16 bytes before the SST (area 4) / UST (area 5) are appended, as for CHOPFIX;
without that the switch table sits 8 bytes low and `->SERVROUT(n)` takes the wrong case.
"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omflink import Module, link

ORDER = ['sup29gs', 'com40s', 'print11s', 'oper38s', 'enter18s',
         'gdc03s', 'ndiag07s', 'comms61s', 'fast46s', 'tape80s']
CODEAD = 0x80200000          # PUBLIC0+8 << 18
GLAAD = 0x80240000           # PUBLIC0+9 << 18
HDR = 0x20


def pad16(b):
    return b + b'\0' * ((16 - len(b) % 16) % 16)


def build(objdir, verbose=False):
    mods = [Module(os.path.join(objdir, n + '.obj')) for n in ORDER]
    region = {1: CODEAD + HDR, 2: GLAAD, 3: 0, 4: 0, 5: 0}
    for _ in range(2):
        placed, syms, rep, base = link(mods, region)
        region[4] = region[1] + ((len(placed[1]) + 15) & ~15)
        region[5] = region[2] + ((len(placed[2]) + 15) & ~15)
    placed, syms, rep, base = link(mods, region)
    if 'ENTER' not in syms:
        raise SystemExit("supfix: ENTER entry point not found")
    _, entry_area, _, entry_addr = syms['ENTER']
    # syms' third item is module-relative; the fourth is the descriptor's absolute address.  ENTER is in
    # enter18s (not the first module), so the GLA offset is the absolute one.
    entry_loc = entry_addr - region[entry_area]
    code = pad16(bytes(placed[1])) + bytes(placed[4])
    gla = pad16(bytes(placed[2])) + bytes(placed[5])
    g_off = (HDR + len(code) + 0xFFF) & ~0xFFF
    ep_ad = struct.unpack('>I', placed[entry_area][entry_loc + 4:entry_loc + 8])[0]
    if (ep_ad & 0xFFFC0000) != CODEAD:
        raise SystemExit("supfix: ENTER descriptor addresses 0x%08X, outside the code segment" % ep_ad)
    total = g_off + len(gla)
    img = bytearray((total + 0xFFF) & ~0xFFF)
    struct.pack_into('>8I', img, 0, total, HDR, 0, 0, 0, 0, g_off, entry_loc)
    img[HDR:HDR + len(code)] = code
    img[g_off:g_off + len(gla)] = gla
    info = {'code': len(code), 'gla': len(gla), 'gla_off': g_off, 'entry_loc': entry_loc,
            'ep': ep_ad, 'size': len(img), 'unresolved': dict(rep)}
    if verbose:
        print("supfix: code 0x%X, GLA 0x%X at file 0x%X, ENTER descriptor GLA+0x%X -> PC 0x%08X, file 0x%X bytes"
              % (len(code), len(gla), g_off, entry_loc, ep_ad, len(img)))
        print("supfix: link report", dict(rep))
    return bytes(img), info


def main(argv):
    if len(argv) != 3:
        print("usage: supfix.py <objdir> <out.bin>", file=sys.stderr)
        return 2
    img, info = build(argv[1], verbose=True)
    open(argv[2], 'wb').write(img)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
