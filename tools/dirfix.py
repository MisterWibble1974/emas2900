#!/usr/bin/env python3
"""Host-side DIRFIX: link the five compiled Director units into the file the supervisor pages in as the Director.

Follows director/c02bld.imp (DIRFIX 15, with BUILD SCT) and director/link.txt (conn+direct, xop+user+dap, fused):

    code  segment = Director code, virtual 0x80000 (public local segment 2), file offset == segment offset
    GLA   segment = virtual 0xC0000 (local segment 3); the file carries a GLA PROTOTYPE (GLAP) in the code
                    segment which the Director's loader (DIRLDR, entered by the JUNC at offset 16) copies
    file header (words): 0 total length, 1 code start, 2 GLAP start, 3 SCT start, 4 `JUNC DIRLDR`,
                         6 GLAP start, 7 GLAP length

The system call table (BUILD SCT) maps each entry in the PROC list below to (type, acr, DR descriptor of the entry's GLA
descriptor in local segment 3) and is laid out after the areas.  The PROC list is read from c02bld.imp itself.

Usage: dirfix.py <objdir> <out.bin>
"""
import os
import re
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omflink import Module, link

ORDER = ['conny', 'directy', 'xopy', 'usery', 'dapy']
CODESTART = 0x80000
GLASTART = 0xC0000
HDR = 0x20
DEFAULT_ACR = 10
DIRGLA_SEG = 3
GLACODE = 2
SCT_SHAPE = 1
DIRECTOR_VSN = '22.48'
TOP_J = 100


def pad16(b):
    return b + b'\0' * ((16 - len(b) % 16) % 16)


def read_proc_table(path):
    txt = open(path, 'rb').read().replace(b'\x1a', b'').replace(b'\r', b'').decode('latin1')
    m = re.search(r'%CONSTSTRING\(33\)%ARRAY PROC\(1:TOP J VALUE\) = %C\n(.*?)\n!>', txt, re.S)
    ents = []
    for line in m.group(1).split('\n'):
        line = re.sub(r'\{[^}]*\}', '', line).strip()
        mm = re.match(r'"([^"]+)",?$', line)
        if mm:
            ents.append(mm.group(1))
    return ents


def build(objdir, srcdir, verbose=False):
    mods = [Module(os.path.join(objdir, n + '.obj')) for n in ORDER]
    # pass 1 sizes the areas, pass 2 places them: code (area 1) at 0x80000+0x20, SST (4) after it, GLA (2) at 0xC0000,
    # UST (5) after the padded GLA.
    region = {1: CODESTART + HDR, 2: GLASTART, 3: 0, 4: 0, 5: 0}
    for _ in range(2):
        placed, syms, rep, base = link(mods, region)
        region[4] = region[1] + len(pad16(bytes(placed[1])))
        region[5] = region[2] + len(pad16(bytes(placed[2])))
    placed, syms, rep, base = link(mods, region)
    if rep.get('unresolved') or rep.get('dataref_unresolved'):
        print('dirfix: unresolved references', dict(rep), file=sys.stderr)
    code = pad16(bytes(placed[1]))
    sst = bytes(placed[4])
    gla = pad16(bytes(placed[2]))
    ust = bytes(placed[5])
    a1 = HDR
    a4 = a1 + len(code)
    a2 = (a4 + len(sst) + 15) & ~15
    glap = gla + ust
    end = a2 + len(glap)
    sct_at = (end + 127) & ~127

    # ---- BUILD SCT -------------------------------------------------------
    now = time.strftime('%d %b %y', time.gmtime()).upper()
    procs = read_proc_table(os.path.join(srcdir, 'c02bld.imp'))
    assert len(procs) == TOP_J, len(procs)
    # entry descriptors in the GLA area: name -> offset from the GLA base
    gla_off = {}
    for n, (mod, area, loc, addr) in syms.items():
        if area == 2:
            gla_off[n] = addr - GLASTART
    sct_relst = 32
    idens_relst = sct_relst + (TOP_J + 1) * 16
    scte = [struct.pack('>4I', 0, 0, 0, 0)]
    idens = []
    j = 0
    errors = 0
    last = 'AAA'
    for ep, line in enumerate(procs, 1):
        pass
    for line in re.findall(r'"([^"]+)"', open(os.path.join(srcdir, 'c02bld.imp'), 'rb').read().decode('latin1').split('%CONSTSTRING(33)%ARRAY PROC(1:TOP J VALUE) = %C')[1].split('!>')[0].replace('\r', '')):
        pass
    raw = open(os.path.join(srcdir, 'c02bld.imp'), 'rb').read().decode('latin1').replace('\r', '').replace('\x1a', '')
    block = raw.split('%CONSTSTRING(33)%ARRAY PROC(1:TOP J VALUE) = %C')[1].split('\n!>')[0]
    block = re.sub(r'\{[^}]*\}', '', block)
    entries = re.findall(r'"([^"]+)"', block)
    for ent_line in entries:
        ent, w1, w2, w3 = ent_line.split(',')
        dacr = DEFAULT_ACR - int(w1)
        targ = int(w2)
        n = int(w3) + 5
        if last > ent:
            errors += 1
            print('dirfix: OUT-OF-ORDER', ent, file=sys.stderr)
        last = ent
        if targ > 100:
            i_, j_ = 3, targ - 100
        else:
            if ent not in gla_off:
                errors += 1
                print('dirfix: NOT FOUND', ent, file=sys.stderr)
                i_, j_ = 0, 0
            else:
                j += 1
                scte.append(struct.pack('>4I', 0x80000000 | (dacr << 20),
                                        (n << 24) | (targ << 20) | 0x40000,
                                        0xB1000000,
                                        (DIRGLA_SEG << 18) + (gla_off[ent] & 0xFFFFFF)))
                i_, j_ = 1, j
        nm = ent.encode('latin1')
        idens.append(bytes([len(nm)]) + nm.ljust(31, b'\0') + struct.pack('>II', i_, j_))
    while len(scte) < TOP_J + 1:
        scte.append(struct.pack('>4I', 0, 0, 0, 0))
    fixup = (DIRECTOR_VSN + ' ' + now)[:15].encode('latin1')
    sct_hdr = struct.pack('>4I', TOP_J + 1, sct_relst, idens_relst, SCT_SHAPE) + bytes([len(fixup)]) + fixup.ljust(15, b'\0')
    assert len(sct_hdr) == 32
    sct = sct_hdr + b''.join(scte) + b''.join(idens)
    total = sct_at + idens_relst + 40 * TOP_J

    img = bytearray(total)
    struct.pack_into('>8I', img, 0, total, HDR, a2, sct_at, 0x1B800032, 0, a2, len(glap))
    img[a1:a1 + len(code)] = code
    img[a4:a4 + len(sst)] = sst
    img[a2:a2 + len(glap)] = glap
    img[sct_at:sct_at + len(sct)] = sct
    info = {'code': len(code), 'sst': len(sst), 'gla': len(gla), 'ust': len(ust), 'a2': a2, 'sct': sct_at,
            'total': total, 'errors': errors, 'report': dict(rep), 'entries_found': j}
    if verbose:
        print('dirfix: code 0x%X SST 0x%X GLAP 0x%X (GLA 0x%X + UST 0x%X) at 0x%X, SCT at 0x%X, file 0x%X bytes (%d pages), %d SCT errors, %d entries'
              % (len(code), len(sst), len(glap), len(gla), len(ust), a2, sct_at, total, (total + 4095) // 4096, errors, j))
        print('dirfix: link report', dict(rep))
    return bytes(img), info


def main(argv):
    if len(argv) != 3:
        print('usage: dirfix.py <objdir> <out.bin>', file=sys.stderr)
        return 2
    srcdir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'emas2', 'emas2', 'director')
    img, info = build(argv[1], srcdir, verbose=True)
    open(argv[2], 'wb').write(img)
    return 1 if info['errors'] else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
