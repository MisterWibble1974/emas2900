Supervisor
==========

This is the full EMAS supervisor.

Files are:

com40s.imp      Operator command module, with sundry other common functions.
comms61s.imp    Communications controller module.
ctopt.imp       Compile time options.
enter18s.imp    Supervisor entry point, restart and sundry other functions.
fast46s.imp     Disk driver module; also contains message handler, error
                reporting, diagnostic hardware dumping, semaphore routines.
gdc03s.imp      DCU (peripheral controller for S series) and GPC
                (peripheral controller for P series) driver module.
makechkd.txt    OBEY file to build checked version of supervisor.
makeopt.txt     OBEY file to build optimised version of supervisor.
mindiags.imp    Stub IMP diagnostics module.
ndiag07s.imp    Full IMP diagnostics module.
oper38s.imp     OPER console module.
print11s.imp    Printer and logging module.
readme.txt      This file.
sup29gs.imp     Main supervisor module.
tape80s.imp     Tape driver module.

Bob Eager
August 2002
