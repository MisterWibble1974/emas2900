#!/usr/bin/env python3
"""Assemble and run the CPU confidence SFL test under the emulator at ring 0.

This is a diagnostic companion to tests/cpu_confidence_runner.c: it assembles
the same source with the same encoder and prints the OUT lines, so a failing
`make check` shows what the program emitted.  The runner owns the pass/fail
assertion; this script only reports.
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))

import emas_asm  # noqa: E402


def main() -> None:
    sfl_path = os.path.join(ROOT, 'tests', 'cpu_confidence_test.sfl')

    # emas_asm.assemble returns (words, symbols, diagnostics, equs), where
    # `words` is a dict keyed by byte address.  The earlier version unpacked the
    # tuple into names that mirrored the old API and then indexed the *symbol*
    # table as though it held the program words, so it assembled and ran
    # nothing -- which is why its "exit 0" said nothing about the test.
    words, _symbols, diag, equs = emas_asm.assemble(sfl_path)
    if diag or equs:
        print('cpu_confidence_test.sfl did not assemble:', diag, equs)
        sys.exit(1)

    with tempfile.NamedTemporaryFile('w', suffix='.hex', delete=False) as f:
        for tok in emas_asm.image_tokens(words):
            f.write(tok + '\n')
        hex_path = f.name

    try:
        vme = os.path.join(ROOT, 'vme')
        p = subprocess.run([vme, '--no-config', '--run', hex_path, '2000', '0'],
                           capture_output=True, text=True, timeout=60)
    finally:
        os.unlink(hex_path)

    # A non-zero status here is expected: the test ends on a self-loop, so the
    # step budget is exhausted rather than a HALT being reached.  The pass/fail
    # verdict is the [EMULATOR 0,0,0] lines, not this status.
    print('emulator exit %d (step budget exhausted; the program ends on a self-loop)'
          % p.returncode)
    for line in p.stdout.splitlines():
        if 'EMULATOR 0,0,0]' in line:
            print(line)


if __name__ == '__main__':
    main()
