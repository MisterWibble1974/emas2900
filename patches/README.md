# Patches to the EMAS sources

The files under `emas2/` are the original snapshot and are never edited. These patches are applied by `tools/srcpatch.sh`
to a copy under `build/src/<name>` when the system is built. Each is a few lines.

| Patch | File | Change |
|---|---|---|
| `chopsupe` | `chop22bs.imp` | The communications segment's size is computed from its layout (header, tables, SFC, block addresses, translate and category tables) instead of taking `J`, so the segment is always big enough for the tables the build declares. |
| `chopsupe` | `dboot22s.asm` | The dual-OCP check takes B, the address of the SMAC configuration register, from the `SMADDR` word (`LB.C &ASMADDR`) instead of `LB &P2P3SMADDR`. |
| `supervisor` | `gdc03s.imp` | Two declarations use the record names `CCB` and `GDCT` instead of `CCBF` and `GDCT F`, so the file compiles with this build's compiler. (Made while bringing up the S-series supervisor; the reason has not been analysed further.) |
| `supervisor` | `tape80s.imp` | `%RESULT=NOTOK %IF FIRSTTP=0` replaces the equivalent `%IF ... %START; %RESULT=NOTOK; %RETURN; %FINISH` for the empty-chain test, so the file compiles with this build's compiler. (Reason not analysed further.) |
| `ftrans` | `ft12s.imp` | A newly created list file is connected with the caller's mode, so a shared (WS-ALLOW) file is shared from the start (needed by TRANSFERS). |

Regenerate a patch with `diff -u` (names `a/<file>` and `b/<file>`, one directory per patch).
