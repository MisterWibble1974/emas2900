#!/usr/bin/env python3
"""Compile and run the programs in tools/imptests on the emulated machine, through a front end terminal.

    tools/imptest.py [NAME ...]        after tools/build_system.sh

The programs share one session, with a new one after a failure.

Each NAME.imp is typed into EDIT, compiled with IMP80 and run; NAME.in is typed when the program asks; every line of
NAME.out must appear, in order, in what the run prints, and no line of NAME.not may appear.  NAME.user names the user to
run it as (default TESTUS; JOBR.. users may use tapes).  An empty NAME.last makes the test run after the others (it leaves the tape written).  NAME.pre holds commands
typed between compiling and running; there `@X` types X.src into a file X.  Transcript: build/work/imptest/transcript.txt."""
import os
import signal
import socket
import struct
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TESTS = os.path.join(ROOT, 'tools', 'imptests')
WORK = os.path.join(ROOT, 'build', 'work', 'imptest')


def front_end_port():
    """The `listen` port of the front end in the built system's configuration."""
    conf = os.path.join(ROOT, 'build', 'system', 'emas.conf')
    for line in open(conf):
        key, _, value = line.partition('=')
        if key.strip() == 'listen':
            return int(value)
    raise SystemExit('imptest: %s has no front end `listen` line' % conf)


class Terminal:
    def __init__(self, sock, log):
        self.sock, self.log, self.buf, self.text = sock, log, b'', ''

    def send(self, kind, payload=b''):
        self.sock.sendall(struct.pack('>cBH', kind, 0, len(payload)) + payload)

    def type(self, line):
        self.log.write('>> %s\n' % line)
        self.send(b'I', line.encode('latin1'))

    def wait(self, wanted, limit=240):
        """Read until one of the wanted strings appears; return what arrived, or None on time out."""
        end = time.time() + limit
        while True:
            for w in wanted:
                i = self.text.find(w)
                if i >= 0:
                    got, self.text = self.text[:i + len(w)], self.text[i + len(w):]
                    return got
            self.sock.settimeout(max(0.1, end - time.time()))
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                return None
            if not data:
                return None
            self.buf += data
            while len(self.buf) >= 4:
                kind, _, n = struct.unpack('>cBH', self.buf[:4])
                if len(self.buf) < 4 + n:
                    break
                body, self.buf = self.buf[4:4 + n], self.buf[4 + n:]
                if kind == b'R':
                    body = b'[log on %d]' % body[0]
                if kind in (b'O', b'R'):
                    s = body.decode('latin1')
                    self.text += s
                    self.log.write(s)
                    self.log.flush()


def read(name, ext):
    p = os.path.join(TESTS, name + ext)
    return open(p).read().splitlines() if os.path.exists(p) else []


def in_order(expected, output):
    lines = iter(' '.join(l.split()) for l in output.splitlines())
    for e in expected:
        if not any(l == ' '.join(e.split()) for l in lines):
            return e
    return None


def edit(t, name, source):
    """Type source into a new file; the reason on failure."""
    t.type('EDIT ' + name)
    if t.wait(['Edit:'], 60) is None:
        return 'no editor'
    source[0] = 'I?' + source[0]                    # ? delimits the insert: IMP programs use / and .
    for line in source + ['?']:
        t.type(line)
        if t.wait([':'], 60) is None:
            return 'editor stopped taking lines'
    t.type('E')
    if t.wait(['Command:'], 90) is None:
        return 'editor did not finish'
    return None


def run_test(t, name):
    why = edit(t, name, read(name, '.imp'))
    if why:
        return why
    t.type('IMP80 %s,%sY' % (name, name))
    out = t.wait(['Command:'])
    if out is None or 'Statements compiled' not in out:
        return 'compile failed: ' + ' / '.join((out or 'no reply').split('\n'))[:200]
    for command in read(name, '.pre'):
        if command.startswith('@'):
            why = edit(t, command[1:], read(command[1:], '.src'))
            if why:
                return why
            continue
        t.type(command)
        said = t.wait(['Command:'])
        if said is None or 'fail' in said.lower() or 'fault' in said.lower():
            return '%s: %s' % (command, ' / '.join((said or 'no reply').split('\n'))[:200])
    t.type('RUN %sY' % name)
    got = ''
    for reply in read(name, '.in'):
        part = t.wait(['N: '], 90)
        if part is None:
            return 'no prompt for input'
        got += part
        t.type(reply)
    rest = t.wait(['Command:'])
    if rest is None:
        return 'did not return: ' + ' / '.join(t.text.split('\n'))[:200]
    got = (got + rest).replace('N: ', '')
    for bad in read(name, '.not'):
        if in_order([bad], got) is None:
            return 'printed %r, which it should not' % bad
    missing = in_order(read(name, '.out'), got)
    return None if missing is None else 'missing line %r in: %s' % (missing, ' / '.join(got.split('\n'))[:300])


def main():
    port = front_end_port()
    names = sys.argv[1:] or sorted(f[:-4] for f in os.listdir(TESTS) if f.endswith('.imp'))
    # NAME.last: the test leaves the tape (or other shared state) changed, so it runs after the others
    names.sort(key=lambda n: os.path.exists(os.path.join(TESTS, n + '.last')))
    os.makedirs(WORK, exist_ok=True)
    ops = os.path.join(WORK, 'ops.txt')
    open(ops, 'w').write('D/NEW USER TESTUS 1 16\nD/NEW USER JOBRTS 1 16\nD/OPEN USERS\nD/DAY\n')
    console = open(os.path.join(WORK, 'console.txt'), 'w')
    probe = socket.socket()
    if probe.connect_ex(('127.0.0.1', port)) == 0:     # we would be testing some other machine
        raise SystemExit('imptest: port %d is in use -- an emulator is still running' % port)
    probe.close()
    # `timeout` and kill send SIGTERM: leave through the finally, so that the machine does not outlive us
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    # IMPTEST_S=1: the S series machine (tools/run_s.sh; make s-series first) instead of the P series
    cmd = ([os.path.join(ROOT, 'tools', 'run_s.sh'), '100000000000', ops] if os.environ.get('IMPTEST_S')
           else [os.path.join(ROOT, 'tools', 'run_system.sh'), '-s', '100000000000', ops])
    machine = subprocess.Popen(cmd,
                               stdout=console, stderr=console,                                start_new_session=True)
    failed = 0
    try:
        with open(os.path.join(WORK, 'transcript.txt'), 'w') as log:
            t = None
            def log_on(user):
                nonlocal t
                for _ in range(60):                 # the machine takes a while to open the port and the Director
                    time.sleep(10)
                    try:
                        if t is None:
                            t = Terminal(socket.create_connection(('127.0.0.1', port)), log)
                    except OSError:
                        continue
                    t.text = ''
                    t.send(b'L', user.encode('ascii') + b'\x00....')
                    got = t.wait(['Command:', '[log on 255]', '[log on 1'], 60)
                    if got and got.endswith('Command:'):
                        return
                raise SystemExit('imptest: could not log on')

            user, why = None, None
            for name in names:
                wanted = (read(name, '.user') or ['TESTUS'])[0]
                if why or wanted != user:           # a new process; a crashed one has already gone
                    if user:
                        t.type('STOP')
                        t.wait(['Logged-off'], 60)
                        time.sleep(20)
                    user = wanted
                    log_on(user)
                why = run_test(t, name)
                print('%-8s %s' % (name, 'ok' if why is None else 'FAIL: ' + why), flush=True)
                failed += why is not None
    finally:
        if not os.environ.get('IMPTEST_KEEP'):      # IMPTEST_KEEP=1: leave the machine running to look at its files
            os.killpg(machine.pid, signal.SIGKILL)
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
