#!/usr/bin/env python3
"""A workstation controller: one TCP line to the emulator's front end, up to 16 terminals on it.  Without an argument the port is the
front end's `listen` line in build/system/emas.conf.

    tools/wsc.py [port]

Typed lines go to the current terminal (0 at the start).  Controller commands:
    /logon USER PASSWORD    log the current terminal on
    /N                      make terminal N (0-15) current
    /drop                   end the current terminal's session
    /int X                  interrupt it, as INT:X at an EMAS terminal (A, T, Q, K, ...)
    /wait SECONDS           pause (for piped input)
    /quit
Output lines are prefixed with the terminal number.  The frame format is described in vme src/fep.c."""
import socket
import struct
import os
import sys
import threading
import time


def send(sock, kind, dev, payload=b""):
    sock.sendall(struct.pack(">cBH", kind, dev, len(payload)) + payload)


def receive(sock):
    stream = sock.makefile("rb")
    partial = {}
    while len(head := stream.read(4)) == 4:
        kind, dev, length = struct.unpack(">cBH", head)
        body = stream.read(length)
        if kind == b"O":
            *lines, partial[dev] = (partial.get(dev, "") + body.decode("latin-1")).split("\n")
            for line in lines:
                print(f"{dev}| {line}", flush=True)
            if partial[dev]:                    # a prompt has no newline
                print(f"{dev}| {partial.pop(dev)}", flush=True)
        elif kind == b"R":
            print(f"{dev}* log on: {body[0]} {body[1:].decode('latin-1').strip()}", flush=True)
        elif kind == b"E":
            print(f"{dev}* session ended", flush=True)
    print("* the line has closed", flush=True)


def configured_port():
    conf = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'build', 'system', 'emas.conf')
    try:
        for line in open(conf):
            key, _, value = line.partition('=')
            if key.strip() == 'listen':
                return int(value)
    except OSError:
        pass
    return 2901


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else configured_port()
    sock = socket.create_connection(("127.0.0.1", port))
    threading.Thread(target=receive, args=(sock,), daemon=True).start()
    dev = 0
    for line in sys.stdin:
        line = line.rstrip("\n")
        word = line.split()
        if line == "/quit":
            break
        if word and word[0] == "/logon" and len(word) == 3:
            send(sock, b"L", dev, word[1].encode() + b"\0" + word[2].encode())
        elif word and word[0] == "/wait" and len(word) == 2:
            time.sleep(float(word[1]))
        elif word and word[0] == "/int" and len(word) == 2 and len(word[1]) == 1:
            send(sock, b"K", dev, word[1].upper().encode())
        elif line == "/drop":
            send(sock, b"Q", dev)
        elif line.startswith("/") and line[1:].isdigit() and int(line[1:]) < 16:
            dev = int(line[1:])
        else:
            send(sock, b"I", dev, line.encode("latin-1", "replace")[:255])


if __name__ == "__main__":
    main()
