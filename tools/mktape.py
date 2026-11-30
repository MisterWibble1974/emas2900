#!/usr/bin/env python3
"""Make a blank labelled tape in .tap format for the emulator's tape deck.

    tools/mktape.py LABEL out.tap

LABEL is up to six characters.  The image is an 80 byte EBCDIC "VOL1" block followed by two tape marks.  Each record is
a 4 byte little-endian length, the data and the length again; a length of 0 is a tape mark."""
import struct
import sys

if len(sys.argv) != 3 or not (1 <= len(sys.argv[1]) <= 6) or not sys.argv[1].isalnum():
    sys.exit(__doc__)
block = ('VOL1' + sys.argv[1].upper().ljust(6)).ljust(80).encode('cp037')
size = struct.pack('<I', len(block))
with open(sys.argv[2], 'wb') as f:
    f.write(size + block + size + struct.pack('<2I', 0, 0))
