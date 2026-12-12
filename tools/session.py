#!/usr/bin/env python3
"""Boot the built system, log a user on through the front end and type commands; print what comes back.

    tools/session.py [-u USER] [-w SECONDS] 'command' ['command' ...]

Each command is typed at the Command: prompt of the user's terminal.  One that starts with @ goes to the operator's
console instead (e.g. '@F/Q'), in its place in the sequence; 'sleep:N' waits N seconds; 'edit:NAME:FILE' types a host file into a new EMAS file NAME.  The machine is started with the users TESTUS and JOBRTS
made.  Transcript: build/work/session/transcript.txt.  Uses the same machine set-up as
tools/imptest.py."""
import argparse
import os
import signal
import socket
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import imptest                                              # noqa: E402

WORK = os.path.join(imptest.ROOT, 'build', 'work', 'session')
PORT = imptest.front_end_port()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-u', '--user', default='TESTUS')
    ap.add_argument('-w', '--wait', type=int, default=0, help='seconds to let the machine run before logging off')
    ap.add_argument('commands', nargs='*')
    a = ap.parse_args()
    os.makedirs(WORK, exist_ok=True)
    probe = socket.socket()
    if probe.connect_ex(('127.0.0.1', PORT)) == 0:
        raise SystemExit('session: port %d is in use -- an emulator is still running' % PORT)
    probe.close()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    console = open(os.path.join(WORK, 'console.txt'), 'w')
    cmd = [os.path.join(imptest.ROOT, 'tools', 'run_system.sh')]
    if os.environ.get('IMPTEST_S'):     # the S machine takes operator lines from a file: SESSION_OPS="line;line" adds some (not '@' lines)
        ops = os.path.join(WORK, 'ops.txt')
        open(ops, 'w').write('\n'.join(['D/NEW USER TESTUS 1 16', 'D/NEW USER JOBRTS 1 16', 'D/OPEN USERS', 'D/DAY'] +
                                        [x for x in os.environ.get('SESSION_OPS', '').split(';') if x]) + '\n')
        cmd = [os.path.join(imptest.ROOT, 'tools', 'run_s.sh'), '100000000000', ops]
        if os.environ.get('SESSION_STDIN'):     # operator lines (and '@' commands) go to the machine's stdin instead of a file
            cmd = cmd[:2]
    machine = subprocess.Popen(cmd, stdin=subprocess.PIPE,
                               stdout=console, stderr=console, env=os.environ,
                               start_new_session=True)
    def oper(line):
        machine.stdin.write((line + '\n').encode())
        machine.stdin.flush()
        time.sleep(5)
    try:
        for line in ('D/NEW USER TESTUS 1 16', 'D/NEW USER JOBRTS 1 16', 'D/OPEN USERS', 'D/DAY'):
            machine.stdin.write((line + '\n').encode())     # held in the pipe until the operator's console is up
        machine.stdin.flush()
        with open(os.path.join(WORK, 'transcript.txt'), 'w') as log:
            t = None
            for _ in range(60):
                time.sleep(10)
                try:
                    if t is None:
                        t = imptest.Terminal(socket.create_connection(('127.0.0.1', PORT)), log)
                except OSError:
                    continue
                t.text = ''
                t.send(b'L', a.user.encode('ascii') + b'\x00....')
                got = t.wait(['Command:', '[log on 255]', '[log on 1'], 60)
                if got and got.endswith('Command:'):
                    break
            else:
                raise SystemExit('session: could not log on')
            for c in a.commands:
                if c.startswith('sleep:'):
                    time.sleep(int(c[6:]))
                    continue
                if c.startswith('edit:'):                       # edit:NAME:FILE types the host file FILE into EDIT NAME
                    name, _, path = c[5:].partition(':')
                    why = imptest.edit(t, name, open(path).read().splitlines())
                    print('>> edit %s: %s' % (name, why or 'ok'), flush=True)
                    continue
                if c.startswith('@'):
                    oper(c[1:])
                    continue
                t.type(c)
                out = t.wait(['Command:'], 20)          # a prompt of a program is shown after 20 s of waiting
                if out is None:
                    out, t.text = t.text, ''
                print('>> %s\n%s' % (c, out), flush=True)
            time.sleep(a.wait)
            t.type('STOP')
            t.wait(['Logged-off'], 60)
    finally:
        os.killpg(machine.pid, signal.SIGKILL)


if __name__ == '__main__':
    main()
