#!/usr/bin/env python3
"""Make a MAILER source directory whose image creates the files MAILER needs on a freshly formatted volume.

MAILER traps at start-up without an ADDRFILE (it reads the network configuration before connecting it), and nothing
on a new volume creates ADDRFILE, DBFILE or a configuration.  This copies emas2/mailer/mailer into <outdir> and adds:
  mailcfg.imp  creates an empty <myname>.ADDRFILE (laid out as mailer6a's CREATEADDR command does) and DBFILE;
  ftcfg.imp    the minimal network database of tools/ftcfg.py plus two stations, written as <myname>.CONFBACKUP.
ssinit calls both before control.  The sources in emas2/ are not changed.

    tools/mailcfg.py <outdir>
    tools/build_exec.sh mailer-cfg <outdir> ssinit15 iocp8 mailer6a ndiag2 mailcfg ftcfg
"""
import glob
import os
import shutil
import sys

import ftcfg

SRC = os.path.join(ftcfg.ROOT, 'emas2', 'mailer', 'mailer')

MODULE = '''%externalintegerfnspec dcreate(%string (6) user, %string (11) file, %integer fsys, nkb, type)
%externalintegerfnspec dconnect(%string (6) user, %string (11) file, %integer fsys, mode, apf, %integername seg, gap)
%externalintegerfnspec ddisconnect(%string (6) user, %string (11) file, %integer fsys, destroy)
%externalroutinespec install ft config(%string (6) user, %integer fsys)

%constinteger ad entry size = 128
%constinteger max rnames = 3000

%externalroutine install mail files(%string (6) user, %integer fsys)
%integer base

   %integerfn new file(%string (11) file, %integer bytes)
   %integer flag, seg, gap, i, conad
      flag = dcreate(user, file, fsys, (bytes + 4095) // 4096 * 4, 4)
      %result = 0 %if flag # 0;              ! it exists already, or cannot be made
      seg = 0; gap = 0
      flag = dconnect(user, file, fsys, 3, 0, seg, gap)
      %result = 0 %if flag # 0
      conad = seg << 18
      %for i = 0, 4, bytes - 4 %cycle
         integer(conad + i) = 0
      %repeat
      %result = conad
   %end

      base = new file("ADDRFILE", ad entry size * (max rnames + 1))
      %if base # 0 %start
         integer(base) = ad entry size * (max rnames + 1);       ! end
         integer(base + 4) = ad entry size;                      ! start
         integer(base + 8) = (integer(base) + 4095) & (~4095);   ! size
         integer(base + 20) = x'80000001';                       ! datetime
         integer(base + 28) = 1;                                 ! version
         base = ddisconnect(user, "ADDRFILE", fsys, 0)
      %finish
      base = new file("DBFILE", 65536)
      %if base # 0 %start
         integer(base) = 65536
         integer(base + 4) = 32
         integer(base + 8) = 65536
         string(base + 32) = user;                               ! board owner; no boards or lists
         base = ddisconnect(user, "DBFILE", fsys, 0)
      %finish
      install ft config(user, fsys)
%end
%endoffile
'''


def host_hash(name):
    """The slot mailer6a's lookup hasht uses for a host name (the name's length byte and characters, folded to 8)."""
    fold = [0] * 8
    for i, c in enumerate(bytes([len(name)]) + name.encode('ascii')):
        fold[i & 7] ^= c
    return (len(name) * 29 + sum(p * b for p, b in zip((23, 19, 11, 7, 5, 13, 17), fold[1:]))) & 1023


def hash_entries(names, station):
    """IMP that enters host names for station (numbered from 1) in the empty host hash table."""
    slots = [host_hash(n) for n in names]
    assert len(set(slots)) == len(slots), 'chains are not built'
    return ''.join('      i = take(32)\n      p_hash t(%d) = i\n      integer(base + i) = -1\n'
                   '      integer(base + i + 4) = %d\n      string(base + i + 8) = "%s"\n' % (h, station, n)
                   for n, h in zip(names, slots))


def main(out):
    os.makedirs(out, exist_ok=True)
    for f in glob.glob(os.path.join(SRC, '*.imp')):
        shutil.copy(f, out)
    open(os.path.join(out, 'mailcfg.imp'), 'w').write(MODULE)

    conf, main_src = (ftcfg.read(os.path.join(ftcfg.SRC, n)) for n in ('ftconf.imp', 'ft12s.imp'))
    formats = '\n\n'.join([ftcfg.fmt(conf, 'FHF'), ftcfg.fmt(main_src, 'FTP pointers f'), ftcfg.fmt(main_src, 'pe'),
                           ftcfg.fmt(main_src, 'line ?f'), ftcfg.fmt(main_src, 'queuef'), ftcfg.fmt(main_src, 'lcf')])
    net = (ftcfg.MODULE % {'formats': formats}).replace('"CFILE0"', '"CONFBACKUP"')
    net = net.replace('      header_end = at\n', "      integer(base + 28) = x'F0F0F0F0'\n      header_end = at\n")
    # MAILER also insists on two stations: one flagged as this host (16), one as this institution (8).
    station = ftcfg.fmt(ftcfg.read(os.path.join(SRC, 'mailer6a.imp')), 'ftp station f')
    net = net.replace('%externalroutine install ft config', station + '\n\n%externalroutine install ft config', 1)
    net = net.replace('%record(linef)%name stream\n', '%record(linef)%name stream\n%record(ftp station f)%name station\n', 1)
    old = '      p_stations = 0\n      p_station entry size = 512\n      p_station displ = take(512)\n'
    assert old in net
    net = net.replace(old, '''      p_stations = 2
      p_station entry size = 512
      p_station displ = take(1024)
      station == record(base + p_station displ)
      station_flags = 16
      station_services = 2;                     ! mail service offered
      station_name = 1
      station_shortest name = 20
      string(addr(station_string space(1))) = "UK.AC.EMAS"
      string(addr(station_string space(20))) = "EMAS"
      station == record(base + p_station displ + 512)
      station_flags = 8
      station_name = 1
      station_shortest name = 20
      string(addr(station_string space(1))) = "UK.AC"
      string(addr(station_string space(20))) = "AC"
''' + hash_entries(['EMAS', 'UK.AC.EMAS'], 1), 1)
    net = net.replace('      header_streams = 1\n', '      header_streams = 1\n      header_stations = 2\n', 1)
    open(os.path.join(out, 'ftcfg.imp'), 'w', encoding='latin1').write(net)

    p = os.path.join(out, 'ssinit15.imp')
    s = ftcfg.read(p)
    call = '   %if rtable conad#0 %then control(rtable conad)'
    assert call in s
    s = s.replace(call, '   install mail files(myname, my fsys)\n' + call, 1)
    k = s.index('%system %routine ssinit')
    s = s[:k] + '%externalroutinespec install mail files(%string (6) user, %integer fsys)\n' + s[k:]
    open(p, 'w', encoding='latin1').write(s)
    print('mailcfg: wrote %s' % out)


if __name__ == '__main__':
    main(sys.argv[1])
