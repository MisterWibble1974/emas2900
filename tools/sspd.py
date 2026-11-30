"""The Edinburgh Subsystem's basefile: a partitioned file with members BASEOBJECT, OPTIONFILE and BASEDIR, as
MAKEBASEFILE and MAKEOPTIONFILE of emas2/subsystem/ssutil24as.imp make it (formats from there and from CONNECT and
MODPDFILE in total0302ls.imp).  Used by execfix.py --subsystem.

    file header (words): data end, data start, size, type, sum, date and time, then for a partitioned file the
    directory offset and member count.  A directory record is 32 bytes: start, string(11) name, 16 spare.
"""
import struct

PD_TYPE, OBJECT_TYPE, DATA_TYPE, OPTION_TYPE, DIRECTORY_TYPE = 6, 1, 4, 9, 7
CODE_DESCRIPTOR = 0xB1000000
PRIME, CODE_ENTRY = 251, 2


def round_to(n, m):
    return (n + m - 1) // m * m


def script_lists(path):
    """The RENAME, ALIAS and SUPPRESS lists of the subsystem's link script (link.txt)."""
    words = open(path, encoding='latin1').read().upper().split()

    def block(key):
        i = words.index(key) + 1
        return words[i:words.index('.END', i)] if key in words else []
    # SUPPRESS and ALIAS share one .END with whatever follows them, so cut at the next keyword
    sup = block('SUPPRESS')
    if 'ALIAS' in sup:
        sup = sup[:sup.index('ALIAS')]
    suppress = {n for line in sup for n in line.split(',') if n}
    rename = dict(x.split(',') for x in block('RENAME'))
    alias = [x.split(',') for x in block('ALIAS')]
    return rename, alias, suppress


def exported(entries, script):
    """entries {name: descriptor address} as the link script leaves them."""
    rename, alias, suppress = script_lists(script)
    out = dict(entries)
    for old, new in rename.items():
        if old in out:
            out[new] = out.pop(old)
    for old, new in alias:                  # after RENAME: "stop,quit" names the renamed ZSTOP
        if old in out:
            out[new] = out[old]
    return {n: a for n, a in out.items() if n not in suppress}


def name_hash(name):
    s = bytearray(name.encode('latin1'))
    if len(s) > 8:                          # in place, last byte first, as HASH does: for 9 to 11 characters the
        for j in (3, 2, 1, 0):              # source overlaps the destination and copied bytes are copied again
            s[4 + j] = s[len(s) - 4 + j]
    else:
        s += b'<>#@!+&'
    return sum(c * w for c, w in zip(s, (71, 47, 97, 79, 29, 37, 53, 59))) % PRIME


def base_directory(entries):
    chains = [[] for _ in range(PRIME)]
    for name, addr in sorted(entries.items()):
        chains[name_hash(name)].append((name, addr))
    heads = [0] * PRIME
    body = bytearray()
    first = 32 + 1008
    for i in range(PRIME - 1, -1, -1):
        if not chains[i]:
            continue
        heads[i] = first + len(body)
        for name, addr in chains[i]:
            n = name.encode('latin1')
            body += (bytes([len(n)]) + n + bytes([CODE_ENTRY])).ljust(round_to(len(n) + 2, 8), b'\0')
            body += struct.pack('>2I', CODE_DESCRIPTOR, addr)
        body += bytes(8)
    end = first + len(body)
    size = round_to(end, 4096)
    img = struct.pack('>8I', end, 32, size, DATA_TYPE, 0, 0, 0, 0)
    img += struct.pack('>%dI' % PRIME, *heads).ljust(1008, b'\0') + body
    return img.ljust(size, b'\xff')


def option_file():
    """MAKEOPTIONFILE's file with every prompt left at its default."""
    f = bytearray(b'\xff' * 4096)
    f[0:32] = struct.pack('>8I', 4096, 32, 4096, OPTION_TYPE, 0, 0, 0, 0)

    def word(i, v):
        struct.pack_into('>I', f, 4 * i, v)
    for i, v in {8: 4,                          # mark
                 11: 128 << 10, 25: 100 << 10,  # aux and initial stacks
                 14: 80, 15: 32, 16: 10,        # IT width, delimiters (no brackets)
                 17: 1, 18: 0,                  # recall TEMPRECALL, no search directories
                 19: 10, 39: 10,                # array and record diagnostics
                 20: 256 << 10,                 # initial work file
                 22: 1 << 10, 23: 3 << 10,      # terminal buffers
                 24: 0, 26: 0, 27: 0,           # blank lines, initial PARMs
                 28: 1, 29: 4}.items():         # PARTECHO, terminal type
        word(i, v)

    def string(off, s):
        f[off:off + 32] = (bytes([len(s)]) + s.encode('latin1')).ljust(32, b'\0')
    for k, s in enumerate(('', '', '', 'SS#DIR', '.OUT', 'Command:', 'Data:')):
        string(160 + 32 * k, s)
    f[1184:1696] = bytes(512)                   # the sixteen search directories
    return bytes(f)


def empty_directory():
    """An ordinary (new style) directory with no entries: header DHF of load44, then at the data start the hash
    constant (1) and a name array whose first record is empty.  It stands for SUBSYS.SYSTEM_BASEDIR: the loader's
    search does not allow for a search list with no directory in it."""
    f = bytearray(4096)
    f[0:32] = struct.pack('>8I', 4096, 32, 4096, DIRECTORY_TYPE, 0, 0, 64, 0)
    f[32:36] = struct.pack('>I', 1)
    return bytes(f)


def partitioned(members, entry):
    """The file: members [(name, bytes)] in order from offset 32, directory last.  entry is the image offset the
    Director is to jump to (the header's data start word, which is where it looks)."""
    body = bytearray()
    records = b''
    for name, data in members:
        body += bytes(round_to(len(body), 16) - len(body))
        records += struct.pack('>I12s4I', 32 + len(body), bytes([len(name)]) + name.encode(), 0, 0, 0, 0)
        body += data + bytes(round_to(len(data), 8) - len(data))
    adir = 32 + len(body)
    end = adir + len(records)
    head = struct.pack('>8I', end, entry, round_to(end, 4096), PD_TYPE, 0, 0, adir, len(members))
    return head + bytes(body) + records
