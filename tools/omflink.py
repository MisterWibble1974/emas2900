#!/usr/bin/env python3
"""Link imp8004 LPUT record streams (as written by the x86-hosted compiler) into placed areas.

Record: [type<<24|reclen][P2][P1/len][data]; name-carrying types (10-15,17,22,24) have
[hdr][P2][namelen][P1][counted name].  Types: 1 CODE 2 GLA 3 PLT 4 SST 5 UST (P2=loc, len or
negative fill), 11/24 entry (P1 flags|area, P2 loc in area), 12/13/22 routine ref, 15/10 data ref,
14/17 data entry, 18 add P3 to the 18-bit field of the code word at P2, 19 relocate word at
(area P1, loc P2) by the base of area P3.  Only what these tests need is interpreted."""
import struct, sys, collections
AREAS = {1: 'CODE', 2: 'GLA', 3: 'PLT', 4: 'SST', 5: 'UST'}
NAMED = (10, 11, 12, 13, 14, 15, 17, 22, 24)

class Module:
    def __init__(self, path):
        self.name = path.rsplit('/', 1)[-1].split('.')[0]
        b = open(path, 'rb').read(); p = 0
        self.areas = {a: bytearray() for a in AREAS}
        self.entries = []; self.refs = []; self.relocs = []; self.fix18 = []; self.dentries = []; self.fills = []
        self.other = collections.Counter()
        while p + 12 <= len(b):
            w0, w1, w2 = struct.unpack('>III', b[p:p + 12]); t = w0 >> 24; ln = w0 & 0xFFFFFF
            body = b[p + 12:p + ln]
            if t in AREAS:
                a = self.areas[t]; n = w2 - (1 << 32) if w2 >= 1 << 31 else w2
                if n < 0:
                    fill = struct.unpack('>I', body[:4])[0] if len(body) >= 4 else 0
                    chunk = bytes([fill & 0xFF]) * (-n)
                else: chunk = body[:n]
                if len(a) < w1 + len(chunk): a.extend(bytes(w1 + len(chunk) - len(a)))
                a[w1:w1 + len(chunk)] = chunk
            elif t in NAMED:
                p1 = struct.unpack('>I', body[:4])[0]; nm = body[4:4 + w2]
                name = nm[1:1 + nm[0]].decode('latin1') if nm else ''
                rec = (t, name, p1, w1)
                if t in (11, 24): self.entries.append(rec)
                elif t in (12, 13, 22, 15, 10): self.refs.append(rec)
                else: self.dentries.append(rec)
            elif t == 44:
                cnt = struct.unpack('>I', body[:4])[0] & 0xFFFFFF; a = self.areas[4]; v = body[4:8]
                if len(a) < w1 + 4 * cnt: a.extend(bytes(w1 + 4 * cnt - len(a)))
                a[w1:w1 + 4 * cnt] = v * cnt
                self.fills.append((w1, struct.unpack('>I', body[:4])[0], struct.unpack('>I', body[4:8])[0]))   # SST loc, size<<24|count, word
            elif t == 19: self.relocs.append((w1, w2, struct.unpack('>I', body[:4])[0]))   # area, loc, base area
            elif t == 18: self.fix18.append((w1, w2, struct.unpack('>I', body[:4])[0]))   # P1, code loc, value
            else: self.other[t] += 1
            p += ln

REGION = {1: 0x00100000, 2: 0x00300000, 3: 0x00380000, 4: 0x00400000, 5: 0x00480000}

def link(mods, region=REGION):
    """Place each module's areas one after another in a region per area, apply relocation types
    19 and 18, and copy every defining entry's 8-byte descriptor into each routine-reference
    slot.  Returns (placed, symbols, report): placed[area] = bytearray starting at region[area]."""
    base = {}; placed = {a: bytearray() for a in AREAS}
    for m in mods:
        for a in AREAS:
            while len(placed[a]) % 16: placed[a].append(0)
            base[(m.name, a)] = region[a] + len(placed[a])
            placed[a].extend(m.areas[a])
    def rd(a, off): return struct.unpack('>I', placed[a][off:off + 4])[0]
    def wr(a, off, v): placed[a][off:off + 4] = struct.pack('>I', v & 0xFFFFFFFF)
    rep = collections.Counter(); syms = {}
    for m in mods:
        for (area, loc, barea) in m.relocs:                      # type 19
            if area not in AREAS or barea not in AREAS: rep['bad19'] += 1; continue
            off = base[(m.name, area)] - region[area] + loc
            wr(area, off, rd(area, off) + base[(m.name, barea)]); rep['reloc19'] += 1
        for (p1, loc, val) in m.fix18:                           # type 18
            v = -val if p1 == 8 else val
            off = base[(m.name, 1)] - region[1] + loc
            w = rd(1, off); n = ((w & 0x3FFFF) + v) & 0x3FFFF
            wr(1, off, (w & ~0x3FFFF) | n); rep['fix18'] += 1
    for m in mods:
        for t, name, p1, loc in m.entries:
            area = (p1 & 7) or 2
            syms.setdefault(name, (m.name, area, loc, base[(m.name, area)] + loc))
    for m in mods:
        for t, name, xtra, loc in m.refs:
            if t not in (12, 13, 22): rep['dataref'] += 1; continue
            d = syms.get(name)
            if not d: rep['unresolved'] += 1; continue
            dm, darea, dloc, daddr = d
            soff = base[(m.name, 2)] - region[2] + loc
            # What the real linked GLA holds in a reference slot (boottape.bin @0x23cd88): a
            # descriptor-descriptor, X'B1000000' then the address of the definer's code
            # descriptor in ITS GLA -- not a copy of the code descriptor itself.
            wr(2, soff, 0xB1000000); wr(2, soff + 4, daddr); rep['routine_ref_filled'] += 1
    # Data references (15/10).  The ref location is the descriptor's ADDRESS word; the compiler
    # already put the header (type and bound) in the word before it, and CHOPFIX's FIX adds the
    # data's address to the ref word, giving e.g. `28000003 8020d684`.
    dsyms = {}
    for m in mods:
        for t, name, p1, loc in m.dentries:
            area = (p1 >> 24) or 2
            dsyms.setdefault(name, (m.name, area, loc, base[(m.name, area)] + loc, p1 & 0xFFFFFF))
    for m in mods:
        for t, name, p1, loc in m.refs:
            if t not in (10, 15): continue
            area = (p1 >> 24) or 2
            d = dsyms.get(name)
            if not d: rep['dataref_unresolved'] += 1; rep['unresolved:' + name] += 1; continue
            soff = base[(m.name, area)] - region[area] + loc
            wr(area, soff, rd(area, soff) + d[3]); rep['dataref_filled'] += 1   # header sits in the word before; FIX adds the address
    return placed, syms, rep, base

if __name__ == '__main__':
    mods = [Module(f) for f in sys.argv[1:]]
    ents = {}
    for m in mods:
        print('%-10s CODE %6d GLA %5d SST %5d UST %4d  entries %3d refs %3d relocs19 %4d fix18 %4d other %s' % (
            m.name, len(m.areas[1]), len(m.areas[2]), len(m.areas[4]), len(m.areas[5]),
            len(m.entries), len(m.refs), len(m.relocs), len(m.fix18), dict(m.other)))
        for e in m.entries: ents.setdefault(e[1], m.name)
    un = collections.Counter(); tot = 0
    for m in mods:
        for t, name, p1, loc in m.refs:
            if t in (12, 13, 22):
                tot += 1
                if name not in ents: un[name] += 1
    print('routine references', tot, 'unresolved', sum(un.values()), sorted(un)[:40])
    placed, syms, rep, base = link(mods)
    print('link report', dict(rep))
    for a in sorted(placed): print('  area', AREAS[a], 'at %#x size %d' % (REGION[a], len(placed[a])))
    # sanity: every entry descriptor's address word should now point into the CODE region
    ok = bad = 0; samples = []
    for n, (mn, area, loc, addr) in syms.items():
        off = addr - REGION[area]
        w0, w1 = struct.unpack('>II', placed[area][off:off + 8])
        inside = REGION[1] <= w1 < REGION[1] + len(placed[1])
        ok += inside; bad += (not inside)
        if len(samples) < 5: samples.append((n, hex(w0), hex(w1)))
    print('entry descriptors with address word inside linked CODE:', ok, 'outside:', bad, samples)
