#!/usr/bin/env python3
"""Make a SPOOLR source directory whose image installs a small configuration file for itself.

SPOOLR reads a text configuration only when its file index names one, and nothing on a freshly formatted volume can
create that file.  This copies emas2/spooler into <outdir>, adds module spoolcfg.imp (writes SPOOLR.CFILE from a cut
down conf60.txt: queues LP and BATCH, remote LOCAL, streams LP0 -- on printer 1 -- and JOB0) and makes ssinit call it and then read that
file with the normal parser.  The sources in emas2/ are not changed.

    tools/spoolcfg.py <outdir>
    tools/build_exec.sh spoolr-cfg <outdir> start sp conf iocp ndiag spoolcfg
"""
import glob
import os
import re
import shutil
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
SRC = os.path.join(ROOT, 'emas2', 'spooler')


def block(lines, first):
    """The descriptor lines from the line starting `first` to the next blank line, comments and spaces removed."""
    i = next(i for i, l in enumerate(lines) if re.sub(r'\s', '', l.split('!')[0]) == first)
    out = []
    while i < len(lines) and lines[i].strip():
        out.append(re.sub(r'\s', '', lines[i].split('!')[0]))
        i += 1
    return out


# The card reader as an input stream; conf60.txt has none (its input streams are paper tape and network ones).
CARD_READER = ['STREAM=CR0', 'REMOTE=LOCAL', 'STATUS=ALLOCATED', 'DEVICETYPE=CR', 'DEVICENO=0', 'LIMIT=1024',
               'FORMS=0', 'LOWESTPRIORITY=NOTAPPLICABLE', 'TYPE=INDEV', 'QUEUE=LP', 'HEADER=NA', 'UNITSIZE=0',
               'UNITNAME=NA']


def config():
    lines = open(os.path.join(SRC, 'conf60.txt'), encoding='latin1').read().replace('\r', '').split('\n')
    lp0 = [l if not l.startswith('QUEUE=') else 'QUEUE=LP' for l in block(lines, 'STREAM=LP0')]
    # the supervisor takes the first printer for its own log, so SPOOLR's stream must be a second one (LP1)
    lp0 = [l if not l.startswith('DEVICENO=') else 'DEVICENO=1' for l in lp0]
    job0 = [l if not l.startswith('QUEUE=') else 'QUEUE=BATCH' for l in block(lines, 'STREAM=JOB0')]
    # MAILER asks SPOOLR for its mail files as a local stream named MAILER on the MAIL queue; without them it gets flag 206 "user not known"
    return (['QUEUES=3'] + block(lines, 'QUEUE=LP') + block(lines, 'QUEUE=BATCH') + block(lines, 'QUEUE=MAIL') +
            ['REMOTES=1'] + block(lines, 'REMOTE=LOCAL') +
            ['STREAMS=4'] + lp0 + job0 + CARD_READER + block(lines, 'STREAM=MAILER'))


MODULE = '''%%externalintegerfnspec dcreate(%%string (6) user, %%string (11) file, %%integer fsys, nkb, type)
%%externalintegerfnspec dconnect(%%string (6) user, %%string (11) file, %%integer fsys, mode, apf, %%integername seg, gap)
%%externalintegerfnspec ddisconnect(%%string (6) user, %%string (11) file, %%integer fsys, destroy)
%%externalintegerfnspec ddestroy(%%string (6) user, %%string (11) file, %%string (8) date, %%integer fsys, type)

%%externalroutine install config(%%string (6) user, %%integer fsys)
%%integer flag, seg, gap, base, at

   %%routine put(%%string (63) line)
   %%integer j
      %%for j = 1, 1, length(line) %%cycle
         byteinteger(at) = charno(line, j)
         at = at + 1
      %%repeat
      byteinteger(at) = 10
      at = at + 1
   %%end

      flag = ddestroy(user, "CFILE", "", fsys, 0)
      flag = dcreate(user, "CFILE", fsys, %(kb)d, 4)
      %%return %%if flag # 0
      seg = 0; gap = 0
      flag = dconnect(user, "CFILE", fsys, 3, 0, seg, gap)
      %%return %%if flag # 0
      base = seg << 18
      at = base + 32
%(text)s
      integer(base) = at - base
      integer(base + 4) = 32
      flag = ddisconnect(user, "CFILE", fsys, 0)
%%end
%%endoffile
'''


def main(out):
    os.makedirs(out, exist_ok=True)
    for f in glob.glob(os.path.join(SRC, '*.imp')):
        shutil.copy(f, out)
    cfg = config()
    assert all(len(l) <= 63 and '"' not in l for l in cfg)
    kb = (32 + sum(len(l) + 1 for l in cfg) + 4095) // 4096 * 4
    open(os.path.join(out, 'spoolcfg.imp'), 'w').write(
        MODULE % {'kb': kb, 'text': '\n'.join('      put("%s")' % l for l in cfg)})

    p = os.path.join(out, 'start.imp')
    s = open(p, encoding='latin1').read().replace('\r', '')
    call = '   read spool config(user,myname,-1,myfsys,file,config file,'
    i = s.index('%systemroutine ssinit')
    j = s.index(call, i)                                   # the 2900 branch comes first
    s = s[:j] + '   install config(myname, myfsys)\n   user = myname\n   file = "CFILE"\n' + s[j:].replace(
        'myfsys,file,config file,', 'myfsys,file,"SPCONF",', 1)
    s = s.replace('%systemroutine ssinit', '%externalroutinespec install config(%string (6) user, %integer fsys)\n'
                  '%systemroutine ssinit', 1)
    open(p, 'w', encoding='latin1').write(s)
    print('spoolcfg: %d configuration lines, %d KB' % (len(cfg), kb))


if __name__ == '__main__':
    main(sys.argv[1])
