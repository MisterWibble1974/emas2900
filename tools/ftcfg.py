#!/usr/bin/env python3
"""Make an FTRANS source directory whose image installs a minimal configuration database for itself.

FTRANS loads a binary database that modft.imp builds interactively, and nothing on a freshly formatted volume can run
that.  This copies emas2/ftrans into <outdir>, adds module ftcfg.imp (writes <myname>.CFILE0 with one stream, one queue
and no stations, using the record formats copied from ft12s.imp and ftconf.imp) and makes ssinit call it and then load
it the normal way.  The sources in emas2/ are not changed.

    tools/ftcfg.py <outdir>
    tools/build_exec.sh ftrans-cfg <outdir> ftstart ft12s ftconf ftiocp ftndiag ftcfg
"""
import glob
import os
import re
import shutil
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
import subprocess
SRC = subprocess.check_output([os.path.join(ROOT, 'tools', 'srcpatch.sh'), 'emas2/ftrans', 'ftrans'], text=True).strip()   # the sources with patches/ftrans.patch applied


def read(path):
    return open(path, encoding='latin1').read().replace('\r', '')


def fmt(src, name):
    """The first record format declaration called `name`: from its line to the line closing its parentheses."""
    m = re.search(r'(?im)^[ \t]*%%record *%%?format +%s *\(' % name, src)
    assert m, name
    depth, i = 0, m.end() - 1
    while True:
        c = src[i]
        if c == '"':
            i = src.index('"', i + 1)
        elif c == '{':
            i = src.index('}', i + 1)
        depth += (c == '(') - (c == ')')
        i += 1
        if depth == 0:
            return src[m.start():i]


MODULE = '''%%externalintegerfnspec dcreate(%%string (6) user, %%string (11) file, %%integer fsys, nkb, type)
%%externalintegerfnspec dconnect(%%string (6) user, %%string (11) file, %%integer fsys, mode, apf, %%integername seg, gap)
%%externalintegerfnspec ddisconnect(%%string (6) user, %%string (11) file, %%integer fsys, destroy)
%%externalintegerfnspec ddestroy(%%string (6) user, %%string (11) file, %%string (8) date, %%integer fsys, type)

%%constinteger max fsys = 99
%%constinteger hash length = 1023
%%constinteger list size = 1000
%%constinteger file kb = 128

%(formats)s

%%externalroutine install ft config(%%string (6) user, %%integer fsys)
%%integer flag, seg, gap, base, at, i
%%record(fhf)%%name header
%%record(ftp pointers f)%%name p
%%record(linef)%%name stream
%%record(queuef)%%name q
%%record(lcf)%%array cell(0:1)
%%record(linef)%%array one line(0:1)
%%record(queuef)%%array one queue(0:1)

   %%integerfn take(%%integer bytes)
   %%integer here
      here = at
      at = at + (bytes + 15) & (~15)
      %%result = here
   %%end

      flag = ddestroy(user, "CFILE0", "", fsys, 0)
      flag = dcreate(user, "CFILE0", fsys, file kb, 4)
      %%return %%if flag # 0
      seg = 0; gap = 0
      flag = dconnect(user, "CFILE0", fsys, 3, 0, seg, gap)
      %%return %%if flag # 0
      base = seg << 18
      %%for i = 0, 4, file kb * 1024 - 4 %%cycle
         integer(base + i) = 0
      %%repeat
      header == record(base)
      at = 32
      header_start = take(8192)
      p == record(base + header_start)
      p_link list displ = take((list size + 1) * (addr(cell(1)) - addr(cell(0))))
      p_streams = 1
      p_stream entry size = (addr(one line(1)) - addr(one line(0)))
      p_stream displ = take((addr(one line(1)) - addr(one line(0))))
      p_queues = 1
      p_queue entry size = (addr(one queue(1)) - addr(one queue(0)))
      p_queue displ = take((addr(one queue(1)) - addr(one queue(0))))
      p_queue name displ = take(256)
      p_ftp table displ = take(256)
      p_hash length = hash length
      %%for i = 0, 1, hash length %%cycle
         p_hash t(i) = -1;                        ! no host names: every chain is empty
      %%repeat
      p_stations = 0
      p_station entry size = 512
      p_station displ = take(512)
      p_station addresses displ = take(4096)
      p_expanded address displ = take(512 * 20)
      p_this full host = "UK.AC.EMAS"
      stream == record(base + p_stream displ)
      stream_name = "FT0"
      q == record(base + p_queue displ)
      q_name = "STANDARD"
      q_resource limit = 1000
      header_end = at
      header_size = file kb * 1024
      header_type = 4
      header_queues = 1
      header_streams = 1
      flag = ddisconnect(user, "CFILE0", fsys, 0)
%%end
%%endoffile
'''


# The FTRANS database also holds one station, a stand-in for a remote host reached through front end 0, and the GUEST and
# operational control entries that modft puts in every database.  (The mailer's copy of the module has stations of its
# own, see mailcfg.py, and is made from MODULE without this.)
STATION_RECORDS = ('FTP station f', 'exp addr f', 'name f')
STATION_DECLS = """%constinteger file service = 1, mail service = 2
%constinteger string space size = 376, max lines = 1, n stations = 1

%integerfn hashed(%string (63) name)
   %integer i, pt, n, h
   %byteinteger %array x(0:15)
   %constbyteinteger %array prime(1:7) = 23, 19, 11, 7, 5, 13, 17
   pt = (addr(x(7))>>3)<<3
   longinteger(pt) = 0
   n = addr(name)
   byteinteger(pt+i&7) = byteinteger(pt+i&7)!!byteinteger(n+i) %for i = 0, 1, length(name)
   h = length(name)*29
   h = h+prime(i)*byteinteger(pt+i) %for i = 1, 1, 7
   %result = h&hash length
%end

"""
STATION_LOCALS = """%record(ftp station f)%name st
%record(exp addr f)%name ex
%record(name f)%name ne
%integer spt, apt, h, ad
"""
STATION_ROUTINES = """
   %integerfn set string(%string (255) s)
   %integer r
      r = spt
      string(addr(st_string space(spt))) = s
      spt = spt + 1 + length(s)
      %result = r
   %end

   %routine default entry
      st = 0
      spt = 1
      st_address type = 1;                  ! NSI
      st_services = file service
      st_ftp = set string("FTP")
      st_mail = set string("MAIL")
      st_limit = 5000
      st_last response = -1
      st_last q response by us = -1
      st_max lines = 1
   %end

   %routine put address(%string (127) a, %integer k)
      st_address(k) = apt
      string(base + p_station addresses displ + apt) = a
      apt = apt + 1 + length(a)
      ex_ptr(k) = apt
      string(base + p_station addresses displ + apt) = a
      apt = apt + 1 + length(a)
   %end
"""
STATION_TABLES = """      p_ftp table displ = take((max lines + 1) * 618)
"""
STATION_POINTERS = """      p_stations = n stations + 2;          ! and the guest and operational control entries
      p_station entry size = 512
      p_station displ = take(p_stations * 512)
      p_station addresses displ = take(4096)
      p_expanded address displ = take(p_stations * 20)
      p_guest entry = n stations + 1
      p_control entry = n stations + 2
"""
STATION_BODY = """      q_default user = "FTRANS"
      q_default delivery = "SPOOLED File Transfer"
      q_default start = 32
      q_default priority = 3
      q_max length = 1000
      q_maxacr = 15
      ! station 1: the stand-in for a remote host
      apt = 1
      st == record(base + p_station displ)
      ex == record(base + p_expanded address displ)
      default entry
      st_name = set string("REMOTE")
      st_shortest name = set string("REMOTE")
      st_description = set string("Stand-in for a remote host")
      ex_address type = 1
      put address("EMASREMOTE", 1)
      st == record(base + p_station displ + n stations * 512)
      default entry
      spt = 1
      st_name = set string("GUEST")
      st_shortest name = set string("GUEST")
      st_max lines = 4
      st_status = 6
      st == record(base + p_station displ + (n stations + 1) * 512)
      default entry
      spt = 1
      st_name = set string("CONTROL DUMMY")
      st_shortest name = set string("CONTROL DUMMY")
      st_max lines = 2
      st_q lines = 1
      st_limit = 128
      st_service = 0
      st_status = 6
      ! the host name hash: the name leads to the station's (1 based) number
      ad = take(8 + 1 + 6 + 3)
      ne == record(base + ad)
      h = hashed("REMOTE")
      ne_link = p_hash t(h)
      ne_host entry = 1
      ne_name = "REMOTE"
      p_hash t(h) = ad
      header_end = at
"""


def with_stations(module, main_src):
    """The module text with the station records added."""
    def swap(old, new):
        nonlocal module
        assert module.count(old) == 1, old
        module = module.replace(old, new)
    swap('%externalroutine install ft config', STATION_DECLS + '%externalroutine install ft config')
    swap('%record(linef)%name stream\n', '%record(linef)%name stream\n' + STATION_LOCALS)
    swap('   %end\n\n      flag = ddestroy', '   %end\n' + STATION_ROUTINES + '\n      flag = ddestroy')
    swap('      p_ftp table displ = take(256)\n', STATION_TABLES)
    swap('      p_stations = 0\n      p_station entry size = 512\n      p_station displ = take(512)\n'
         '      p_station addresses displ = take(4096)\n      p_expanded address displ = take(512 * 20)\n',
         STATION_POINTERS)
    swap('      header_end = at\n', STATION_BODY)
    return module


def main(out):
    os.makedirs(out, exist_ok=True)
    for f in glob.glob(os.path.join(SRC, '*.imp')):
        shutil.copy(f, out)
    main_src, conf = read(os.path.join(SRC, 'ft12s.imp')), read(os.path.join(SRC, 'ftconf.imp'))
    formats = '\n\n'.join([fmt(conf, 'FHF'), fmt(main_src, 'FTP pointers f'), fmt(main_src, 'pe'), fmt(main_src, 'line ?f'),
                           fmt(main_src, 'queuef'), fmt(main_src, 'lcf')] + [fmt(main_src, n) for n in STATION_RECORDS])
    module = with_stations((MODULE % {'formats': formats}), main_src)
    open(os.path.join(out, 'ftcfg.imp'), 'w', encoding='latin1').write(module)

    p = os.path.join(out, 'ftstart.imp')
    s = read(p)
    call = '  read ft config(user,myname,-1,myfsys,file,config file,'
    i = s.index('ssinit')
    j = s.index(call.strip(), i)                               # the 2900 branch comes first
    s = s[:j] + 'install ft config(myname, myfsys)\n   user = myname\n   file = "CFILE0"\n   ' + s[j:]
    k = s.index('%externalroutinespec on trap')
    s = s[:k] + '%externalroutinespec install ft config(%string (6) user, %integer fsys)\n' + s[k:]
    open(p, 'w', encoding='latin1').write(s)
    print('ftcfg: wrote %s' % out)


if __name__ == '__main__':
    main(sys.argv[1])
