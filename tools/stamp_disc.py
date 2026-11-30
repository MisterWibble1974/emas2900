#!/usr/bin/env python3
"""Stamp the system disc's 'last consistency check' words so the Director's start-up DT check passes.

PROCESS1 (director/c04xop.imp ~4157) reads TIME at SYSAD(DATKEY)+0 and DATE at +4, where SYSAD(4) is bitmap-start + 16
(b01conn.imp SYSAD), and stops at "DT SETTING ?" unless  DATE <= CTODAY <= DATE+6  (and, on the same day, CTIM >= TIME).
CTODAY = PACKDT>>17 = year-code<<9 | month<<5 | day, the year code being (10*c6+c7-86) mod 64 over the COM date text's ASCII
characters.  The Director pages that block in from disc address DATA_START, which on our vol.img is LBA 0 (seen as the read the
segment-16 fault causes), so the stamp is the word at byte 0x14 of vol.img.

usage: stamp_disc.py vol.img [DD/MM/YY [base_page]]   (default 23/11/26, base 0; set `clock` in emas.conf to the same date)
With the IPL label pointer set to 0x800 (tools: see project.md 2026-11-24) the file system starts at page 0x800, so pass 0x800.
"""
import struct, sys
img = sys.argv[1]
dt = sys.argv[2] if len(sys.argv) > 2 else '23/11/26'
d, m, y = (int(x) for x in dt.split('/'))
ycode = (10 * ord(str(y // 10)) + ord(str(y % 10)) - 86) & 63
today = (ycode << 9) | (m << 5) | d
# The word at +16 (TIME) is the tail of the volume label (  E) -- leave it.  Because that makes TIME large, the same-day test
# `DATE = CTODAY and CTIM < TIME` would fail, so stamp the day BEFORE the run date (still within DATE..DATE+6).
today -= 1
base = int(sys.argv[3], 0) * 4096 if len(sys.argv) > 3 else 0
with open(img, 'r+b') as f:
    f.seek(base + 0x14)
    f.write(struct.pack('>I', today))
print('stamped DATE=0x%X (day before %s) at vol.img+0x14' % (today, dt))
