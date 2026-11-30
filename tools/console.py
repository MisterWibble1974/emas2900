#!/usr/bin/env python3
"""Turn the emulator's log (stdin) into a transcript of the EMAS operator console (stdout), as it arrives.

The emulator logs the whole console window, boxed, each time it changes.  Only the lines that have scrolled in since
the previous window are printed, so lines that really repeat are kept.  Used by tools/run_system.sh.
"""
import sys

shown, frame = [], None
for raw in iter(sys.stdin.buffer.readline, b''):
    line = raw.decode('latin-1').rstrip('\n')
    if not line.startswith('[OP0] '):
        continue
    text = line[6:]
    if text.startswith('+--'):
        if not frame:                       # opening border (or two borders together)
            frame = []
            continue
        while frame and not frame[-1]:
            frame.pop()
        old = next((n for n in range(min(len(frame), len(shown)), 0, -1) if shown[-n:] == frame[:n]), 0)
        for new in frame[old:]:
            print(new, flush=True)
        shown = (shown + frame[old:])[-100:]
        frame = None
    elif frame is not None and text.startswith('|'):
        frame.append(text[1:].rstrip(' |'))
