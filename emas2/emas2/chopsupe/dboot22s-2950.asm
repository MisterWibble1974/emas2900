DBOOT2950 MODULE 0022
 SUBR BOOT
 CODE

* Emulator-target, single-OCP CHOPSUPE relocator.
* --init transfers a complete raw memory image, including both pre-staged parts:
*   part 1: source 0x15000, length 0x7000, destination 0x8000
*   part 2: source 0x20000, length 0xF000, destination 0xF000
* This code performs no device I/O. Dual-OCP/IPC, overlays and cleanup are
* intentionally omitted from this emulator-target rewrite.

* Words 0-9: controller communication area.
MARK WORD -1
PAW WORD 0
PIW0 WORD 0
PIW1 WORD 0
CSAW0 WORD 0
CSAW1 WORD 0
CRESP0 WORD 0
CRESP1 WORD 0
COM0 WORD 0
COM1 WORD 0

* Words 10-13: temporary local-segment descriptors from the original entry.
WORD X'3FF3FF80'
WORD X'80000001'
WORD X'2FF00000'
WORD X'80000081'
WORD(2) 0

* Words 16-23: byte-string descriptors (type/bound followed by address).
DEST1_DESC WORD X'00700018'
DEST1_ADDR WORD X'00008000'
SRC1_DESC WORD X'00700018'
SRC1_ADDR WORD X'00015000'
DEST2_DESC WORD X'00F00018'
DEST2_ADDR WORD X'0000F000'
SRC2_DESC WORD X'00F00018'
SRC2_ADDR WORD X'00020000'

* Words 24-31: reserve the PSD 9.3 register block at word 32.
WORD(8) 0

* Words 32-47: PSD 9.3 initial state. Emulator target requests real mode.
LNB WORD X'00014F00'
PSR WORD X'0004FF01'
PC WORD X'00000100'
SSR WORD X'40000FFF'
SF WORD X'00014F14'
IT WORD X'007FFFFF'
IC WORD X'007FFFFF'
CTB WORD X'00040000'
XNB WORD X'00008020'
B WORD 0
DR LWORD 0
ACC0 WORD 0
ACC1 WORD 0
ACC2 WORD 0
ACC3 WORD 0

* Words 48-51: unused in real-address mode.
LSTL WORD 0
LSTB WORD 0
PSTL WORD 0
PSTB WORD 0

* Words 52-63: pad to the entry at byte 0x100.
WORD(12) 0

* The relocator runs below both destination ranges, including the part-2 copy.
RELOCATE_CHOPSUPE LD (PC+-192)      * DR <- destination descriptor at byte 0x40
 LSD (PC+-188)     * ACC <- source descriptor at byte 0x48; ACS=64
 WORD X'B3800000'   * MV h=1,q=1, L=DR bound (0x7000 bytes)
 LD (PC+-188)      * DR <- destination descriptor at byte 0x50
 LSD (PC+-184)     * ACC <- source descriptor at byte 0x58; ACS=64
 WORD X'B3800000'   * MV h=1,q=1, L=DR bound (0xF000 bytes)
 ACT.X 0            * ACT parameter block at XNB = relocated part-1 + 0x20
 END
