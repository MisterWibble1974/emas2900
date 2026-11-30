Director
========

This is the EMAS Director. The source files are self-documenting, using the
VIEW utility (available elsewhere).

Files are:

a01intro.imp    Documentation - introduction.
a02procs.imp    Documentation - processes.
a03test.imp     IMP I/O routines; subsystem test documentation.
b01conn.imp     Main entry point; creating and connecting files.
b02direct.imp   Many Director interface calls.
b03user.imp     More Director interface calls (user index related).
b04cont.imp     Contingency (exception) handling.
b05procs.imp    System call tables and related calls.
b06mess.imp     Message passing procedures.
b07archive.imp  Archive and backup index procedures.
b08dprg.imp     Moving system software to/from disk sites (PRG, UNPRG).
b09io.imp       Terminal input/output.
b10tapes.imp    Magnetic tape interface procedures.
b11oper.imp     Operator console interface procedures.
b12dap.imp      DAP (Distributed Array Processor) procedures.
b13general.imp  Director testing procedures.
c01opcom.imp    Documentation - operator commands.
c02bld.imp      DIRFIX utility; used to build Director image.
c03formats.imp  Common record formats.
c04xop.imp      Operator command process DIRECT (first invocation of Director).
comp.txt        OBEY file to kick off compilation of modules.
cw.txt          OBEY file to compile CONN module.
cwx.txt         OBEY file to cross-reference CONN module.
dw.txt          OBEY file to compile DIRECT module.
dwx.txt         OBEY file to cross-reference DIRECT module.
link.txt        OBEY file to link and fix up Director.
preface.imp     Documentation - preface.
pw.txt          OBEY file to compile DAP module.
pwx.txt         OBEY file to cross-reference DAP module.
readme.txt      This file.
uw.txt          OBEY file to compile USER module.
uwx.txt         OBEY file to cross-reference USER module.
xref.txt        OBEY file to kick off cross-reference of modules.
xw.txt          OBEY file to compile XOP module.
xwx.txt         OBEY file to cross-reference XOP module.

Bob Eager
August 2002
