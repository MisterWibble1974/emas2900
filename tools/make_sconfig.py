#!/usr/bin/env python3
"""Build the S-series configuration table and patch it into a CHOPSUPE image.

  tools/make_sconfig.py emas-s.conf emas-s.img out.img [out.hex]

S-series CHOPSUPE does not grope the machine itself: the bootstrap (SEM, APF or stboot1s) hands it a table
describing the SCU ports.  The format below is read off chop22bs.imp (CONFIG, lines 1796-1870), grope22s.imp
(DCU GROPE, lines 218-258) and stboot1s.asm; nothing here is from a hardware document.

  real word 2  (byte 8)   IPLDEV: DCU number << 8 | stream of the boot device
  real word 4  (byte 16)  length of the table in bytes (CHOPSUPE rewrites it as the PST bound)
  real word 5  (byte 20)  real address of the table; it must be at the TOP of store (CHOPSUPE clears the top block
                          up to it and reserves it with GET REAL CORE, "always at top of store")

  table:  8 bytes of header (zero), then one 8-byte entry per SCU port, entry for port P at byte 8*(P+1):
      E2 store   word0 = E2000000, word1 = bitmap of 128K blocks (bit 31 = block 0); a second E2 entry in the
                 next port slot gives the next 4 MB
      C3 DCU1    word0 = C3000000, word1 = DCU unit number << 16 | offset of this DCU's stream table
      D7 OCP     word0 = D7000000
      stream table (8 bytes): byte 6 = number of streams, byte 7 = number of the first stream
"""
import re
import struct
import sys

SMAC_BYTES = 2 * 1024 * 1024
BLOCK = 128 * 1024


def parse_conf(path):
    machine, ctrls = {}, []
    sect = None
    for line in open(path):
        line = line.split('#')[0].strip()
        if not line:
            continue
        m = re.match(r'\[(\w+)\]', line)
        if m:
            sect = m.group(1)
            if sect == 'controller':
                ctrls.append({'devices': []})
            elif sect == 'device':
                ctrls[-1]['devices'].append({})
            continue
        k, _, v = [x.strip() for x in line.partition('=')]
        if sect == 'machine':
            machine[k] = v
        elif sect == 'controller':
            ctrls[-1][k] = v
        elif sect == 'device' and ctrls:
            ctrls[-1]['devices'][-1][k] = v
    return machine, ctrls


def build(machine, ctrls):
    smacs = int(machine.get('num_smacs', '16'), 0)
    store = min(smacs, 16) * SMAC_BYTES
    nblocks = store // BLOCK
    ocp_port = int(machine.get('module', '0'), 0)
    dcus = []
    for c in ctrls:
        streams = sorted({int(d.get('stream', '0'), 0) for d in c['devices']})
        if not streams:
            continue
        dcus.append({'port': int(c['port'], 0), 'streams': streams})
    ports = {ocp_port: 'ocp'}
    if int(machine.get('ocps', '1'), 0) >= 2:          # dual OCP: CHOPSUPE's GROPE takes a second D7 entry as OCP 1
        ports[ocp_port ^ 1] = 'ocp'                    # (REMOTE OCP PORT = IPL OCP PORT xor 1, chop22bs.imp:1860)
    for d in dcus:
        if d['port'] in ports:
            sys.exit('make_sconfig: port %d used twice (OCP module %d)' % (d['port'], ocp_port))
        ports[d['port']] = d
    nstore = (nblocks + 31) // 32
    p = 0
    for _ in range(nstore):
        while p in ports:
            p += 1
        ports[p] = 'store'
        p += 1
    nports = max(ports) + 1
    stream_base = 8 * (nports + 1)
    tab = bytearray(stream_base + 8 * len(dcus))
    sidx = 0
    left = nblocks
    for port in sorted(ports):
        e = ports[port]
        off = 8 * (port + 1)
        if e == 'ocp':
            struct.pack_into('>II', tab, off, 0xD7000000, 0)
        elif e == 'store':
            n = min(left, 32)
            left -= n
            bitmap = (0xFFFFFFFF << (32 - n)) & 0xFFFFFFFF if n else 0
            struct.pack_into('>II', tab, off, 0xE2000000, bitmap)
        else:
            so = stream_base + 8 * sidx
            sidx += 1
            first, last = e['streams'][0], e['streams'][-1]
            # GROPE runs stream first .. first+byte6 inclusive, and sizes the comms area from byte 6, so give it the count.
            struct.pack_into('>II', tab, off, 0xC3000000, port << 16 | so)
            tab[so + 6] = last - first + 1
            tab[so + 7] = first
    return bytes(tab), store, dcus


def main():
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    conf, src, dst = sys.argv[1:4]
    hexout = sys.argv[4] if len(sys.argv) > 4 else None
    machine, ctrls = parse_conf(conf)
    tab, store, dcus = build(machine, ctrls)
    img = bytearray(open(src, 'rb').read())
    if len(img) > store - 0x1000:
        sys.exit('make_sconfig: image does not fit the %d-byte store' % store)
    img.extend(b'\0' * (store - len(img)))
    tlen = (len(tab) + 255) & ~255
    base = store - tlen
    img[base:base + len(tab)] = tab
    boot = next((d for d in dcus), None)
    ipldev = (boot['port'] << 8 | boot['streams'][0]) if boot else 0
    struct.pack_into('>III', img, 8, ipldev, 0, len(tab))     # words 2, 3 (AUTO SLOAD), 4
    struct.pack_into('>I', img, 20, base)                     # word 5
    open(dst, 'wb').write(img)
    if hexout:
        with open(hexout, 'w') as f:
            f.write(''.join('%08X\n' % w for w in struct.unpack('>%dI' % (len(img) // 4), img)))
    print('make_sconfig: store %d bytes, table %d bytes at 0x%X, DCUs %s, IPLDEV 0x%X'
          % (store, len(tab), base, [(d['port'], d['streams']) for d in dcus], ipldev))


main()
