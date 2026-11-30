CHOPSUPE
========

This is the 'CHOPped down SUPErvisor' used as a bootstrap for the full
EMAS supervisor.  It performs numerous functions apart from loading;
e.g., disk formatting, bulk moving to/from storage media, selection of
supervisor/Director version, etc.

Files are:

cfix7as.imp     CHOPFIX - used to fix up the final CHOPSUPE image, and turn
                it into an image that can be loaded and run as a pure
                binary image.
chop22bs.imp    Main CHOPSUPE module.
chop22l.txt     OBEY file for linking and fixing CHOPSUPE on 2900 P series.
chop22sl.txt    OBEY file for linking and fixing CHOPSUPE on 2900 S series.
choper36s.imp   OPER console module.
choptp.imp      Compile time options for 2900 P series.
chopts.imp      Compile time options for 2900 S series.
ctopt60.imp     Compile time options for 2900 P2 processors.
ctopt66.imp     Compile time options for 2900 P3 processors.
ctopt80.imp     Compile time options for 2900 P4 processors.
dboot22s.asm    Assembler support for CHOPSUPE IPL.
disc23s.imp     Disc driver module.
form17s.imp     Disc formatter module.
gdc03s.imp      DCU (peripheral controller for S series) driver module.
gpc40s.imp      GPC (peripheral controller for P series) driver module.
grope22s.imp    GROPE (General Reconnaisance Of Peripheral Equipment) module.
makepchop.txt   OBEY file to build CHOPSUPE for 2900 P series.
makeschop.txt   OBEY file to build CHOPSUPE for 2900 S series.
mikpatch1s.imp  Microcode patching utility for 2900 P2 series.
mindiags.imp    Stub IMP diagnostics module.
readme.txt      This file.
tape80s.imp     Tape driver module.
stboot1s.asm    Bootstrap for S series 2900.
sysboot1s.asm   Bootstrap for S series 2900.

Bob Eager
August 2002
