#!/usr/bin/env python3
"""Host-side stand-in for SPFIX: link an executive process (VOLUMS etc) into the image the Director runs from a disc site.

The image is connected at X'800000'; its GLA is copied at run time to the #BGLA segment at X'840000' by
tools/execldr.imp, which must be the first object given.  Calls the modules do not define are Director system calls:
their reference slots are left holding 'NORT' and listed in the load data, where the program's own FILL SYSTEM CALLS
finds them and plants the system call descriptors.

    file header (words): 0 length, 1 entry (loader), 2 GLA prototype, 3 load data, 4 GLA prototype length,
                         6 load data (the word FILL SYSTEM CALLS reads)
    load data: word 7 = first external reference record: link, GLA offset of the slot, string(31) name

With --subsystem <link.txt> the image is the Edinburgh Subsystem's, for site X'380': two segments (so the #BGLA
is at X'8C0000'), a partitioned file (sspd.py) whose member BASEOBJECT is 32 bytes in (ABASEOBJ), with its load data and
object file map offsets relative to it, and external names renamed by the REDIRECT list of link.txt.  The loader
given first must then be tools/ssexecldr.imp.

Usage: execfix.py [--subsystem <link.txt>] <out.bin> <loader.obj> <obj>...
"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omflink import Module, link
import sspd

BASE = 0x800000
BGLA = 0x840000
HDR = 0x20
SITE_BYTES = 0x40000          # 64 pages: one site, one segment
NORT = 0x4E4F5254


def pad16(b):
    return b + b'\0' * ((16 - len(b) % 16) % 16)


def redirects(path):
    """The 'name,director name' lines between REDIRECT and .END of the subsystem's link script."""
    lines = open(path, encoding='latin1').read().lower().split()
    lines = lines[lines.index('redirect') + 1:]
    return {a.upper(): b.upper() for a, b in (x.split(',') for x in lines[:lines.index('.end')])}


def build(objs, subsystem=None):
    mods = [Module(f) for f in objs]
    names = redirects(subsystem) if subsystem else {}
    inner = HDR if subsystem else 0         # offset of the object file within the image
    hdr = inner + HDR
    bgla = 0x8C0000 if subsystem else BGLA
    limit = 3 * SITE_BYTES if subsystem else SITE_BYTES
    region = {1: BASE + hdr, 2: bgla, 3: 0, 4: 0, 5: 0}
    for _ in range(2):          # pass 1 sizes the areas, pass 2 places them
        placed, syms, rep, base = link(mods, region)
        region[4] = region[1] + len(pad16(bytes(placed[1])))
        region[5] = region[2] + len(pad16(bytes(placed[2])))
    placed, syms, rep, base = link(mods, region)
    if rep.get('dataref_unresolved'):
        raise SystemExit('execfix: unresolved data references %s' % dict(rep))
    code = pad16(bytes(placed[1]))
    sst = pad16(bytes(placed[4]))
    gla = bytearray(pad16(bytes(placed[2])))
    ust = bytes(placed[5])

    externals = []
    for m in mods:
        for t, name, _, loc in m.refs:
            if t in (12, 13, 22) and name not in syms:
                off = base[(m.name, 2)] - bgla + loc
                struct.pack_into('>2I', gla, off, NORT, 0)
                externals.append((names.get(name, name), off))
    glap = pad16(bytes(gla) + ust)

    glap_at = hdr + len(code) + len(sst)
    ld_at = glap_at + len(glap)
    ld_words = 16 if subsystem else 8      # INITLOADER reads word 8, the dynamic references
    first = ld_at + 4 * ld_words - inner
    recs = b''
    for i, (name, off) in enumerate(externals):
        nxt = first + 40 * (i + 1) if i + 1 < len(externals) else 0
        nm = name.encode('latin1')[:31]
        recs += struct.pack('>2I', nxt, off) + (bytes([len(nm)]) + nm).ljust(32, b'\0')
    ld = struct.pack('>%dI' % ld_words, 0, 0, 0, 0, 0, 0, 0, first if externals else 0, *([0] * (ld_words - 8))) + recs

    mod, area, loc, addr = syms['S#SSLDR']
    entry = struct.unpack_from('>I', gla, addr - bgla + 4)[0]      # the code address in the entry descriptor
    total = ld_at + len(ld)
    if subsystem:                   # member BASEOBJECT of the basefile; see sspd.py
        member = bytearray(32) + bytearray(code + sst + glap + ld)
        member += bytes(-len(member) % 16)
        ofm_at = len(member)
        # object file map: count, then (start, length, properties) per area; area 2 is the GLA (here with the UST)
        member += struct.pack('>16I', 7, 0, 0, 0, glap_at - inner, len(glap), *([0] * 10))
        member[0:32] = struct.pack('>8I', len(member), 32, len(member), sspd.OBJECT_TYPE, 0, 0, ld_at - inner, ofm_at)
        entries = sspd.exported({n: v[3] for n, v in syms.items()}, subsystem)
        img = sspd.partitioned([('BASEOBJECT', bytes(member)), ('OPTIONFILE', sspd.option_file()),
                                ('BASEDIR', sspd.base_directory(entries)),
                                ('SYSDIR', sspd.empty_directory())], entry - BASE)
        total = len(img)
        print('execfix: basefile directory holds %d entries' % len(entries))
    else:
        img = struct.pack('>8I', total, entry - BASE, glap_at, ld_at, len(glap), 0, ld_at, 0) + code + sst + glap + ld
        assert len(img) == total
    if total > limit:
        raise SystemExit('execfix: %d bytes does not fit in %d' % (total, limit))
    print('execfix: %d bytes, entry X%X, GLA prototype X%X + %d, %d system calls' %
          (total, entry - BASE, glap_at, len(glap), len(externals)))
    return img


if __name__ == '__main__':
    if len(sys.argv) < 4:
        raise SystemExit(__doc__)
    args = sys.argv[1:]
    script = None
    if args and args[0] == '--subsystem':
        script, args = args[1], args[2:]
    open(args[0], 'wb').write(build(args[1:], script))
