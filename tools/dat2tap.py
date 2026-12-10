#!/usr/bin/env python3
"""Make a labelled tape in .tap format from a raw data file, for the emulator's tape deck.

    tools/dat2tap.py LABEL in.dat out.tap [blocksize]

LABEL is up to six characters.  The image is an 80 byte EBCDIC "VOL1" block, the data as blocks of `blocksize` bytes
(default 4096; the last one may be shorter), then two tape marks.  Each record is a 4 byte little-endian length, the data
and the length again; a length of 0 is a tape mark.  A user program reads it after OPENMT("LABEL*") and SKIPMT(1)."""
import struct
import sys

if len(sys.argv) not in (4, 5) or not (1 <= len(sys.argv[1]) <= 6) or not sys.argv[1].isalnum():
    sys.exit(__doc__)
label, src, dst = sys.argv[1:4]
size = int(sys.argv[4]) if len(sys.argv) == 5 else 4096
data = open(src, 'rb').read()
out = bytearray()
def record(b):
    out.extend(struct.pack('<I', len(b)) + b + struct.pack('<I', len(b)))
record(('VOL1' + label.upper().ljust(6)).ljust(80).encode('cp037'))
for i in range(0, len(data), size):
    record(data[i:i + size])
out.extend(struct.pack('<2I', 0, 0))
open(dst, 'wb').write(out)
print('%s: %d blocks of %d bytes' % (dst, (len(data) + size - 1) // size, size))
