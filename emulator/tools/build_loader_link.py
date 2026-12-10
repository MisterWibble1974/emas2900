#!/usr/bin/env python3
"""Link and image step for build_loader_image.sh.
usage: build_loader_link.py <objdir> <outdir> <dboot.bin>
Writes <outdir>/image_f1.hex, image_f2.bin (the two boot images, as mkboot3 did) and
<outdir>/linkmap.txt (per module: code and global-data bases, and the exported symbols)."""
import sys, os, hashlib, importlib.util
sys.path.insert(0, '/home/andy/nr1/scratch/compare')
from omflink import Module, link
CHOPFIX = '/home/andy/nr1/scratch/work/fixbyte/chopfix_s63g.py'
objdir, outdir, dboot = sys.argv[1], sys.argv[2], sys.argv[3]
spec = importlib.util.spec_from_file_location('cf', CHOPFIX)
cf = importlib.util.module_from_spec(spec); spec.loader.exec_module(cf)
img, info = cf.build(objdir, dboot, verbose=False, simple=False)
f1, f2 = img[:225280], img[225280:]
with open(os.path.join(outdir, 'image_f1.hex'), 'w') as h:
    for i in range(0, len(f1), 4):
        h.write('%08x\n' % int.from_bytes(f1[i:i+4], 'big'))
open(os.path.join(outdir, 'image_f2.bin'), 'wb').write(f2)
# link map: same module order and region bases as chopfix
mods = [Module(os.path.join(objdir, n + '.obj')) for n in cf.ORDER]
region = {1: 0x80B00000, 2: 0x80B40000, 3: 0, 4: 0, 5: 0}
for _ in range(2):
    placed, syms, rep, base = link(mods, region)
    region[4] = region[1] + ((len(placed[1]) + 15) & ~15)
    region[5] = region[2] + ((len(placed[2]) + 15) & ~15)
placed, syms, rep, base = link(mods, region)
with open(os.path.join(outdir, 'linkmap.txt'), 'w') as f:
    for m in mods:
        f.write('%-10s code %08X len %06X   gla %08X len %05X\n' % (
            m.name, base[(m.name, 1)], len(m.areas[1]), base[(m.name, 2)], len(m.areas[2])))
    f.write('\nexports:\n')
    for k in sorted(syms):
        f.write('  %-24s module %-10s offset %06X\n' % (k, syms[k][0], syms[k][2]))
for name in ('image_f1.hex', 'image_f2.bin', 'linkmap.txt'):
    p = os.path.join(outdir, name)
    print('%-14s %9d bytes sha256 %s' % (name, os.path.getsize(p), hashlib.sha256(open(p, 'rb').read()).hexdigest()[:16]))
