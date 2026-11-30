#!/usr/bin/env python3
"""Make a blank, labelled EMAS system disc holding the supervisor and Director, ready for D/CLEARFSYS.

    tools/make_disc.py <out.img> <supervisor.bin> <director.bin>

16 MB.  Page 0 is the volume label: 'EMAS01' in EBCDIC from byte 8, the access byte at 18, and the label pointer
(bytes 47-50) set to X'800', the pages of system area before the file system (enginr/label03s.imp).  The supervisor
(tools/supfix.py) goes at page X'40' and the Director (tools/dirfix.py) at page X'200'.
"""
import sys

PAGE = 4096
out, sup, director = sys.argv[1:4]
img = bytearray(16 * 1024 * 1024)
img[8:14] = 'EMAS01'.encode('cp037')
img[14:18] = b'\x40\x40\x40\x00'
img[18] = 0xC5
img[49] = 0x08
for page, path in ((0x40, sup), (0x200, director)):
    data = open(path, 'rb').read()
    img[page * PAGE:page * PAGE + len(data)] = data
open(out, 'wb').write(img)
print('make_disc: %s' % out)
