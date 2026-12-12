#ifndef VME_H
#define VME_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

#define SYSTEM_RAM_SIZE (3758096384ULL) /* 3.5 GB */
#define SYSTEM_ROM_BASE  0xD8000000
#define SYSTEM_ROM_SIZE  (0x10000000) /* 256 MB ROM space */
#define MEMORY_PAGE_SIZE 4096
#define PAGE_MAP_HASH_SIZE 65536
#define LEGACY_RAM_SIZE (16 * 1024 * 1024)

#define GROPE_MAP_BASE  0x00FF0000  /* Top of 16MB legacy RAM — device descriptor table */
#define GROPE_MAP_END   0x00FFFFFF
#define GROPE_DESC_SIZE 40
#define MAX_GROPE_DEVICES ((GROPE_MAP_END - GROPE_MAP_BASE + 1) / GROPE_DESC_SIZE)

/* Device controller register block — offsets only, NOT an address window.
 *
 * These offsets used to be addressed at 0x300-0x4FF in MAIN STORE, cited to
 * "Plan.md §3C" — which is archive/stale-2026-09/plan.md, an emulator design log
 * entry from 2026-09-19, not a vendor document.  Nothing corroborates the window
 * and EMAS's real store layout refutes it:  emas2/emas2/chopsupe/dboot22s.asm:39
 * puts the OCP MICROPROGRAM at X'00100' through X'14000', so 0x300-0x4FF was
 * live microcode, and 0xF00-0xFFF (this tree's SYSTEM_STACK) was too.
 *
 * A grep of every .imp/.asm for a literal in 0x300-0x4FF used as an L/ST/.G/.GB
 * operand returns two hits, both DATA values (*LSS_ X'400' — "! bit 21",
 * "! SET DCM"), not addresses.
 *
 * On the real machine the peripheral registers are not in main store at all.  They
 * are in the IMAGE STORE, a separate 32-bit address space, block 2: PSD 2.5.1
 * sheet 30 gives them as 4?P?RRXX — "P = Port number, T = Trunk number" — and
 * EMAS computes the same addresses arithmetically:
 *
 *     grope22s.imp:1141   %CONSTINTEGER GPC DEST = X'40000800'
 *     grope22s.imp:1226   TRUNKADDR = GPCDEST | (PT<<16)
 *     gdc03s.imp:1772     I=X'40000800'!PT<<16 / *LB_I; *LSS_1; *ST_(0+%B)
 *                         ! send channel flag
 *
 * i.e. 0x40000800 is port 0 / trunk 0, and writes to 40PT08xx are controller
 * controls, not a generic guessed command port. EMAS documents the *send channel
 * flag* value but the physical behavior also consumes block-3 64-bit external
 * register state. Because those CFA/CCA semantics are not defined by the available
 * hardware material, this emulator does not synthesize a transfer on a block-2
 * write.
 *
 * The OCP's own control block is image store block 0 sub-block 0x60, X'6000'-X'6024'
 * (PSD sheet 28, "intended to correspond to the values used on 2950, 2960 and
 * 2970"), which is what stboot1s.asm:312-317 writes as LSTL/LSTB/PSTL/PSTB. Block-2
 * accesses are decoded below; actual channel protocol execution remains separate.
 *
 * Block-2 accesses are guest-reachable through the primary N/B image-store operand
 * forms and retain their documented register read/write semantics. They do not yet
 * perform guest channel I/O; the MMIO proxy offsets below remain host-side APIs.
 *
 * EMAS 2900 source cross-check (emas2/emas2/):
 * - The same image-store block/sub-block/register conventions and trunk/port idioms
 *   used here appear in the EMAS supervisor/CHOPSUPER sources (e.g. 0x6000'… OCP
 *   control block, 0x40000800 base plus PT<<16 trunk addressing, LSS/LB/ST micro
 *   sequences). Block-2 access semantics are aligned with that usage; block-3 is
 *   intentionally unsupported here and trapped.
 * - The 2900 tape driver is magnetic tape (tape80s.imp), not a paper-tape or SIMH
 *   stream. The emulator tape backend is a raw-record/manifest host transport, not a
 *   mag-tape controller model.
 * - Boot is disc IPL or SEM/APF-supplied state (stboot1s.asm); bare tape IPL is not
 *   implemented by the emulator.
 */
#define MMIO_REGS_SIZE 0x200

/* Controller register offsets, within MMIO_REGS_SIZE. */
#define MMIO_DCU2_BASE  0x000  /* DCU/2 disc controller registers */
#define MMIO_GPC_BASE   0x040  /* GPC stream proxy registers */
#define MMIO_SMAC_BASE  0x080  /* SMAC controller registers */
#define MMIO_SMLCC_BASE 0x0C0  /* Store Memory Link Controller */
#define MMIO_NPS_BASE   0x100  /* Network Processing Subsystem */
#define MMIO_PRT_BASE   0x140  /* Line Printer */
#define MMIO_CRD_BASE   0x180  /* Card Reader */
#define MMIO_MTU_BASE   0x1C0  /* Magnetic Tape Unit */

/* SMLCC registers (relative to MMIO_SMLCC_BASE) */
#define SMLCC_REG_STATUS   0x00
#define SMLCC_REG_CONTROL  0x04
#define SMLCC_REG_CACHE_HITS 0x08
#define SMLCC_REG_CACHE_MISSES 0x0C

/* NPS registers (relative to MMIO_NPS_BASE) */
#define NPS_REG_STATUS     0x00
#define NPS_REG_CONTROL    0x04
#define NPS_REG_PACKETS_SENT 0x08
#define NPS_REG_PACKETS_RECV 0x0C

#define IPL_BOOT_VECTOR 0x00000100
#define BEAT_NS 190

/* SYSTEM STACK NUMBER -- the segment the Level 0 stack lives in.
 *
 * SSN is a SEGMENT NUMBER, and it is an image store register: sheet 27's line map
 * has line 0 as "SSN/LNB" and line 4 as "SSN/SF".  So it is readable and writable
 * through `mn.G 0` and `mn.G 4`, and op_lln checks a stored descriptor's SSN field
 * against it.
 *
 * It was 0x00000F00 >> 2 = 0x3C0, which is wrong twice over.  A segment number comes
 * from a byte address by >> 18, not >> 2 -- and 0xF00 is not a 2900 address at all.
 * Worse, 0xF00-0xFFF is inside the OCP MICROPROGRAM: dboot22s.asm:39 gives the store
 * layout a booted EMAS enters with, and it reads "X'00100' OCP MICROPROGRAM" through
 * X'14000'.  The same range held the main-store MMIO window that has since been
 * removed for exactly this reason.
 *
 * The real values, all from EMAS:
 *
 *     0    the IPL bootstrap        dboot22s.asm:82-91 "SEGMENT 0 - ... RA=0"
 *     4    the supervisor           chop22bs.imp:1688  %CONSTINTEGER SSN=4
 *     6    the signal/restart stack sup29gs.imp:4903  LSTKSSN(2)=6
 *     12,14,16  per-OCP              sup29gs.imp:812 "STACKS ARE PUBLIC 12 FOR PORT 2
 *                                               AND 14 FOR PORT 3"
 *
 * and EMAS validates them itself -- sup29gs.imp:5941-5947 requires SSN even, >= 4 and
 * < LSTLEN, and photo4cs.imp:100 has "SSN ODD" as a reported fault.  0x3C0 fails that
 * on all three counts.  4 is right here: it is the supervisor's, and this is the
 * kernel's stack.  A stack segment's virtual address is SSN << 18
 * (chop22bs.imp:1704 `REGS_LNB=X'80000000'+SSN<<18+4`).
 *
 * The stack lives in a SEGMENT and is reached through the segment table, so the
 * descriptor for segment 4 must exist -- lst_init_identity() gives it kernel-only
 * access keys, which is what keeps the trap frames out of reach of user code. */
#define CPU_SSN 4u

/* The Level 0 stack trap frames are pushed on: the bottom of SSN's segment. */
#define SYSTEM_STACK_BASE  ((uint32_t)CPU_SSN << 18)   /* 0x00100000 */
#define SYSTEM_STACK_SIZE  0x00000100        /* 256 bytes; 6 frames of TRAP_FRAME_SIZE */
#define SYSTEM_STACK_TOP   (SYSTEM_STACK_BASE + SYSTEM_STACK_SIZE)

/* ============================================================================
 * Low-store layout, and this project's arrangement of it
 * ============================================================================
 * FIRST, WHAT A REAL BOOTED EMAS HAS THERE.  This is transcribed from the
 * bootstrap loader itself, emas2/emas2/chopsupe/dboot22s.asm:34-44, headed
 * "1. STORE LAYOUT WHEN ENTERED":
 *
 *   X'00000'  CA (bootstrap comms area, words 0-9)
 *   X'00028'  HOLE 1 -- the TEMPORARY LOCAL SEGMENT TABLE (4 words)
 *   X'00080'  INITIAL MACHINE STATE -- and, per dboot22s.asm:12-15, this is
 *             where the hardware loads image store block 0 lines 0-15
 *   X'000C0'  LSTB0, LSTB1, PSTB0, PSTB1 (IPL words 48-51), OCP properties
 *             table at X'000D0'
 *   X'00100'  OCP MICROPROGRAM  -- through X'14000'
 *   X'14000'  HOLE 3 -- the bootstrap's own code
 *   X'15000'  CHOPSUPE part 1
 *   X'1C000'  space for OCP microprogram overlays (P3 only)
 *   X'20000'  CHOPSUPE part 2
 *   X'37000'  LIMIT OF STORE REFERENCED BY IPL; beyond this, parities
 *
 * So on the real machine the first 512 bytes are NOT a three-tier vector table.
 * 0x000-0x0FF is the CA plus a temporary segment table plus the machine state and
 * the four STBR words; 0x100 onward is microcode.  The trap vectors are read from
 * VECT_HW_BASE (0x00) by cpu_dispatch_vector, which is this project's choice and
 * overlaps the CA and the bootstrap's segment table.
 *
 * WHAT THIS EMULATOR PUTS THERE, none of it from the manual:
 *
 *   0x00000000-0x000000FF  PLI trap vectors (VECT_HW_BASE) -- see cpu_dispatch_vector
 *   0x00000F00-0x00000FFF  privileged system stack -- inside the microprogram range
 *   0x00200000             segment table -- in EMAS this is DISC DEST=X'200000',
 *                           a kernel service number, and 0x200000 is public
 *                           segment 72, i.e. plain store reachable by a guest
 *
 * Two of those three are known wrong and are being fixed separately: the system
 * stack overlaps microcode, and the segment table is guest-writable.  The trap
 * vector window is architecturally real -- it is simply not placed where EMAS puts
 * its CA.
 * ============================================================================ */

/* --- PLI Hardware Trap / Exception Vectors (0x00–0xFF) ---
 * Each entry is a 32-bit pointer (4 bytes) to the handler address.
 * Vectors are indexed by interrupt/trap type. */
#define VECT_POWER_ON        0x00  /* Power-On / System Reset / Hardware Re-IPL */
#define VECT_MACHINE_CHECK   0x10  /* Machine Check / Store Parity Error / Checkstop */
#define VECT_ACR_VIOLATION   0x20  /* ACR Violation / Memory Protection Exception */
#define VECT_PAGE_FAULT      0x30  /* Virtual Memory Fault (Page Fault / Segment Fault) */
#define VECT_PROGRAM_TRAP    0x40  /* Program Trap (Overflow, Divide-by-Zero, Illegal Opcode) */
#define VECT_SVC_GATE        0x50  /* System Call Gate (SVC / Doorbbell Traps) */
#define VECT_IO_COMPLETION   0x60  /* I/O Channel Completion Interrupt */
#define VECT_EXTERNAL_SIGNAL 0x70  /* External Signal / Engineering Console Attention */
/* 0x80–0xFF: Secondary / Model-Specific Vector Slots */
#define VECT_TIMER_IRQ       0x80  /* Real-Time Clock / Timer Interrupt */

/* Vector table entry size (bytes) — each vector is a 32-bit handler address */
#define VECT_ENTRY_SIZE  4
/* Vector table base for hardware traps (physical 0x00) */
#define VECT_HW_BASE     0x00000000
/* VME software vector table base (physical 0x200) */
#define VECT_SW_BASE     0x00000200

/* Trap Frame Layout — the hardware-pushed frame on the Level 0 stack.
 *
 * Documentation/11-emulator-hardware-implementation-notes.md:893 calls this a
 * 64-byte frame and lists offsets 0-24; the eight words below are the ones the
 * emulator uses.  It was 32 bytes, with PSR sharing the SSR/ACR word as
 * `(PSR << 16) | ACR` -- which cannot hold a 32-bit PSR in a 32-bit word.  The
 * shift discarded PM (16-23), CC (28-29) and ACS (30-31) at SAVE time, so no
 * width of restore could recover them and one trap/return pair silently reset
 * the accumulator width to 0, the invalid encoding (SFL.md 10.4).  PSR now has
 * its own word at offset 32.
 *
 * 36 bytes is deliberate rather than the documented 64: the Level 0 stack is
 * 256 bytes (SYSTEM_STACK_SIZE), and 64-byte frames would leave room for four
 * nested traps against a CPU_MAX_TRAP_DEPTH of 8, so the stack would become the
 * tighter bound and start dropping frames before the depth counter could report
 * why.  CPU_MAX_TRAP_DEPTH is 7 so the depth guard is still the first to fire.
 *
 * SSR is NOT in this frame.  It is a separate image-store register in its own
 * right (PSD 2.5.1 3.2.1) and nothing on the return path restores it, so
 * saving it here would record a value no path could use. */
#define TRAP_FRAME_SIZE        40
#define TRAP_OFFSET_PREV_LNB   0  /* Previous LNB (stack link) */
#define TRAP_OFFSET_SAVED_PC   4  /* Program Counter at trap */
#define TRAP_OFFSET_SSR_ACR    8  /* ACR (the ring the trap came from) */
/* THE FAULTING ADDRESS, and what it is for each vector.
 *
 * It is an ADDRESS, not a tag for which check fired.  67 of the 75
 * `cpu_raise_trap()` sites used to pass the OPCODE here, so a kernel reading the
 * frame's fault address got e.g. 0x2C where the address should be -- and nothing in
 * the tree reads it, which is why that went unnoticed.
 *
 * The rule now uniform across every site:
 *
 *   - a PROGRAM ERROR (operand addressing, wrong privilege, illegal operand form,
 *     store to a literal) faults on the INSTRUCTION, so the address is `sys->cpu->PC` --
 *     the same value `TRAP_OFFSET_SAVED_PC` holds, so the two agree.
 *   - an MMU fault passes the virtual address it could not translate.
 *   - `VECT_ACR_VIOLATION` passes the PC too.
 *
 * WHICH CHECK FIRED is still reported, on stderr, by the `fprintf` that precedes each
 * trap -- so nothing was traded away, and a kernel that wants the reason has the
 * message rather than a mislabelled address. */
#define TRAP_OFFSET_FAULT_ADDR 12 /* Faulting virtual address (see the rule above) */
#define TRAP_OFFSET_ACC        16 /* Saved Accumulator (ACC) */
#define TRAP_OFFSET_B          20 /* Saved B register */
#define TRAP_OFFSET_DR         24 /* Saved Descriptor Register / operand pointer */
#define TRAP_OFFSET_USER_SP    28 /* Saved User Stack Pointer (for privilege restore) */
#define TRAP_OFFSET_SF         32 /* Saved SF.  It has to be HERE and not derived:
                                    * op_iret used to restore `SF = LNB`, and SFL.md 10.6
                                    * restriction 1 is that "SF must always be greater
                                    * than LNB", so that put the two EQUAL.  The frame
                                    * had no SF word and the pre-trap SF was simply
                                    * lost, so there was nothing correct to derive. */
#define TRAP_OFFSET_PSR        36 /* Saved PSR, all 32 bits -- see above */

/* --- Local Segment Table (LST) ---------------------------------------------
 * The LST is a flat array of 8-byte segment descriptors held in the main
 * store. The MMU reads it with *physical* accesses: a segment table is never
 * itself translated, exactly as on the real machine.
 *
 * LST_REGION holds one 128-entry table per virtual machine slot, so the MMU
 * can describe the first 128 segments (32 MB) of each VM's address space.
 * Entries beyond the 64th are left absent (present = 0) and will fault until
 * the operating system installs a descriptor for them.
 */
/* WHERE THE SEGMENT TABLES LIVE, and it has to be OUTSIDE guest reach.
 *
 * At 0x00200000 this was a privilege-boundary break, measured: 0x200000 is exactly
 * 8 << 18, and lst_init_identity backs segment 8 with 8 << 18, so GUEST SEGMENT 8
 * *WAS* THE SEGMENT TABLE.  A single store at ring 5 to 0x200040 -- which is
 * LST_ENTRY(0, 8), the descriptor for segment 8 -- changed segment 8's real_addr
 * from 0x200000 to 0xFF7FF and its access keys from 0xFF to 0xF7.  A user process
 * reprogrammed the MMU.
 *
 * It is not a store-protection problem, which is why keying the region would not
 * have fixed it: a guest stores through its OWN descriptor, and segment 8's keys
 * were ACR_RING_ANY.
 *
 * The table therefore goes immediately ABOVE the identity map.  Guest reach is
 * capped by LST_IDENTITY_SEGMENTS, not by legacy_ram_size -- 64 segments of 256 KB
 * is 16 MB however much RAM is configured -- so an address at or above 16 MB cannot
 * be reached by any identity-mapped segment whatever devices.conf says.  That is why
 * this is 0x1000000 and not merely "somewhere in the sparse area".
 *
 * The region is 16 VMs of 128 entries of 8 bytes = 16 KB, so it occupies
 * 0x01000000-0x01003FFF.  It is above legacy_ram_size and is served by the sparse
 * page map, which mem_write8_phys() handles for any address it is given.
 */
#define LST_REGION_BASE      0x01000000
#define LST_ENTRY_SIZE       8
#define LST_ENTRIES          128

/* Segments pre-mapped to identity at IPL: segment N covers N<<18, so the first
 * 16 MB of physical store is described by 64 entries.  This is what bounds guest
 * reach, and it is why LST_REGION_BASE can be placed clear of it. */
#define LST_IDENTITY_SEGMENTS 64

/* A segment is 256 KB, and the identity map covers the first
 * LST_IDENTITY_SEGMENTS of them.  LST_REGION_BASE must be at or above the end of
 * that, or the table is reachable from user code -- which is exactly the bug the
 * value above was moved to fix.  Checked at compile time so a future edit cannot
 * reintroduce it silently. */
#define LST_IDENTITY_SPAN    ((uint32_t)LST_IDENTITY_SEGMENTS << 18)
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(LST_REGION_BASE >= LST_IDENTITY_SPAN,
               "the segment table must not lie inside the guest-reachable region");
#endif
/* CPU_VA_INVALID IS A SOUND FAILURE VALUE, and that is a property of the segment
 * space rather than of luck.  mmu_translate_impl() rejects `segment >= LST_ENTRIES`,
 * and a virtual address's segment is 14 bits wide, so segment 16383 (0x3FFF) -- the
 * segment of 0xFFFFFFFF -- is NOT ADDRESSABLE here however the tables are set up.
 *
 * That matters because ~40 handlers use ~0u as the "the operand did not resolve"
 * signal and test it with `if (phys == ~0u) return;`.  The sentinel cannot collide
 * with a real address, so those tests are sound -- but they were relying on an
 * inference about LST_ENTRIES rather than on anything stated.  Hence this name:
 * code that refuses an access should say which value it is refusing with. */
#define CPU_VA_INVALID        0xFFFFFFFFu
#define LST_REGION_SIZE      (LST_ENTRY_SIZE * LST_ENTRIES)
#define LST_ENTRY(vmid, seg) (LST_REGION_BASE + (uint32_t)(vmid) * LST_REGION_SIZE + \
                              (uint32_t)(seg) * LST_ENTRY_SIZE)



/* Translation lookaside buffer — direct mapped, tagged by virtual page. */
#define TLB_ENTRIES 256
#define TLB_INDEX_MASK (TLB_ENTRIES - 1)

/* Segment Descriptor Entry (8 bytes) — ICL 2900 LST format.
 *
 * The 2900 enforces 16 privilege rings. The active ring lives in the OCP's
 * 4-bit ACR register, where $0 is the kernel ring and $15 the least
 * privileged user ring. A descriptor does not carry a single ring and a set
 * of enable bits: it carries the *highest ring* permitted for each class of
 * access, so a segment reachable at ring 5 is expressed as read_acr = 5.
 *
 *   bits 63-46  limit      18-bit segment limit (displacement must be <= limit)
 *   bits 45-42  read_acr   highest ring permitted to read this segment
 *   bits 41-38  write_acr  highest ring permitted to write this segment
 *   bits 37-34  exec_acr   highest ring permitted to fetch instructions from it
 *   bit  33     present
 *   bit  32     dirty
 *   bits 31-00  base_addr  physical base of the segment
 *
 * Access is granted when ACR_current <= <level for the access class>. A level
 * of ACR_RING_ANY admits every ring. The referenced bit is kept in the TLB
 * entry, which is where the hardware holds it between translations.
 *
 * NOTE: the packed bitfield struct below describes the *host* view only. The
 * store format is produced and consumed by lst_decode()/lst_encode() in
 * mem.c so that guest-visible bytes and host layout cannot drift apart.
 */
/* A segment table entry, PSD 2.5.1 section 4.1.3.  It is one 64-bit double
 * word, and this layout is the architecture's, not this emulator's:
 *
 *   bits 0-1    SP  spare, usable by software
 *   bit  2      A   segment available (0 = unavailable, 1 = available)
 *   bit  3      P   paged: 0 = the real address is the segment base,
 *                     1 = the real address is a page table base
 *   bit  4      I   shared: 0 = the real address is this segment's base (or its
 *                     page table), 1 = it points at a GLOBAL segment table entry
 *   bit  5      NS  not-slaveable; segments used for stacks must be 0 and the
 *                     OCP may assume the stack segment has NS = 0
 *   bits 6-11   use spare if I = 1 or P = 1
 *   bit  14     use bit, set by hardware when any location is referenced
 *   bits 14-24  segment limit: the maximum permitted value of bits 14-24 of a
 *               virtual address referencing this segment.  Bits 22-24 must be
 *               111 when P = 1 so that 1024-byte page boundaries work
 *   bit  25     F   "fixed": wholly or partly available for I/O
 *   bits 26-29  the write access key t2  (a position the document calls spare)
 *   bits 30-31  the read access key t1, high half (spare)
 *   bits 32-33  the read access key t1, low half (the access protection field)
 *   bits 34-35  hardware-set usage bits: referenced, written
 *   bits 36-63  real address, 28 bits, RSN in bits 36-37
 *
 * The key placement is reasoned rather than transcribed: see the note above
 * lst_encode in src/mem.c.  Every position used is one the document calls
 * spare or APF.
 *
 * The real address points to 128-byte boundaries when I = 0 and P = 0, or to
 * 8-byte boundaries otherwise, so the low bits are truncated and spare: bits
 * 57-62 in the first case, 61-62 in the second.
 *
 * PROTECTION is the APF, not a set of rings.  PSD 4.2.2 permits an access if
 * "Read and t1 not less than ACR" or "Write and t2 not less than ACR", where
 * t1 and t2 are the read and write access keys.  There is NO execute key: read
 * access to the current code segment for items addressed as (PC + N) is not
 * checked at all, and executing from a segment needs only that it be readable.
 */
typedef struct {
    uint32_t real_addr;   /* bits 36-62 (bit 63 is F): the real address */
    uint16_t limit;       /* bits 14-24: the 11-bit segment limit */
    uint8_t  apf;         /* the two access keys: the low nibble is the write
                           * key t2 and the high nibble the read key t1, both
                           * 0-15.  Stored in the spare and APF bits; see the
                           * note in src/mem.c above lst_encode */
    uint8_t  use;         /* bits 25-31: the 7-bit "use" field */
    bool     available;   /* bit 32 (A), the top bit of the second word */
    bool     paged;       /* bit 12 (P) */
    bool     shared;      /* bit 13 (I) */
    bool     not_slaveable;/* bit 2 (NS) */
    bool     exec;        /* bit 3, the APF execute bit; stored, never checked */
    bool     fixed;       /* bit 63 (F) */
    bool     referenced;  /* bit 34, set by hardware on any read or write */
    bool     written;     /* bit 35, set by hardware on a store access */
} segment_descriptor_t;

/* The two access keys live in the APF nibbles.  Access is permitted when the
 * key is >= the process ACR, because a higher key means the segment is
 * restricted to the most privileged processes that satisfy it. */
#define SEG_APF_READ_KEY(d)  ((uint8_t)((d)->apf & 0xF))
#define SEG_APF_WRITE_KEY(d) ((uint8_t)(((d)->apf >> 4) & 0xF))
#define SEG_APF_MAKE(r, w)   ((uint8_t)(((w) & 0xF) << 4 | ((r) & 0xF)))

/* The segment table base registers, PSD 2.5.1 section 4.1.2.  A process has
 * two, one for local ('private') segments and one for public ones, and the
 * choice is made from the segment number: 0-8191 are local, 8192 and up are
 * public.  Segments 0-8191 are "local to the process although they may be
 * shared with other processes" and 8192 up are "public".
 *
 *   STB0  bits 0-13   segment number limit (bit 0 is always 0)
 *         bits 14-31  unused
 *   STB1  bits 0-3    unused
 *         bits 4-28   double-word-aligned real address of the table
 *
 * The segment table is a list of double-word entries indexed from that base by
 * bits 1-13 of the segment number.  A segment number exceeding the limit is a
 * virtual store interrupt. */
#define SEG_LOCAL_MAX      8191
/* STB0 holds the limit as `segment << 18`, NOT as a bare segment number.
 *
 * SFL.md:944 transcribes the field as "bits 0-13 segment number limit", which
 * would be read as a plain count. Three places in the EMAS source write a
 * SHIFTED count, and the arithmetic is exact:
 *
 *   dboot22s.asm:134   LSTL WORD X'00040000'  * 48: LSTL - seg limit = 1
 *                                                      0x40000 >> 18 == 1
 *   stboot1s.asm:41    WORD X'00080000'  * LSTL        0x80000 >> 18 == 2
 *   chop22bs.imp:1716  ACT1=X'01FC000000008080'
 *                       ! 127<<(18+32)+LST REAL ADDR
 *                                                      0x01FC0000 >> 18 == 127
 *   sup29gs.imp:1802   PROC_ACTW0=(LSTLEN-1)<<18        with LSTLEN=192
 *
 * So the limit is recovered with >> 18, and it is the highest segment INDEX
 * rather than a count: dboot installs segments 0 and 1 and calls the limit "1".
 *
 * Taking the transcription literally -- `value & 0x3FFF` -- turns every one of
 * those into a limit of 0, which makes the table unreachable. Recorded as a
 * CONFLICT in SFL.md §4.1.2; the code follows the EMAS source, which is
 * first-hand. */
#define STBR_LIMIT_MASK    0x0FFFFFFCu   /* bits 2-27: the segment index << 18 */
#define STBR_LIMIT_SHIFT   18
#define STBR_BASE_MASK     0x1FFFFF8u   /* bits 3-28: double-word-aligned byte address */
#define STBR_BASE_SHIFT    0
#define SEG_ENTRY_SHIFT    3             /* 64-bit entries */

typedef struct {
    uint16_t seg_limit;      /* STB0 bits 0-13 */
    uint32_t table_base;     /* STB1 bits 4-28, the byte address itself */
} stbr_t;

/* Memory access types — checked against the matching descriptor level. */
typedef enum {
    MEM_ACCESS_READ  = 0,
    MEM_ACCESS_WRITE = 1,
    MEM_ACCESS_EXEC  = 2
} mem_access_t;

/* The 2900 privilege rings. ACR_RING_KERNEL is the only ring allowed to
 * execute privileged opcodes; ACR_RING_ANY admits every ring. */
#define ACR_RING_ANY    0xF
#define ACR_RING_KERNEL 0x0
#define ACR_RING_MASK   0xF

/* Why an ACR fault was raised. The 2900 has a single ACR violation vector,
 * so the class is reported in the CPU status the kernel service reads. */
typedef enum {
    ACR_FAULT_NONE         = 0,
    ACR_FAULT_READ         = 1,  /* ACR_current > descriptor read_acr */
    ACR_FAULT_WRITE        = 2,  /* ACR_current > descriptor write_acr */
    ACR_FAULT_EXEC         = 3,  /* ACR_current > descriptor exec_acr */
    ACR_FAULT_PRIVILEGED   = 4,  /* privileged opcode executed above its threshold */
    ACR_FAULT_STACK        = 5   /* kernel stack exhausted or unaddressable */
} acr_fault_kind_t;

/* The Program Status Register, PSD 2.5.1 section 3.2.2.  It is ONE register:
 * the access control register, the privilege level, the overflow flag, the
 * program mask, the condition code and the accumulator size are all fields of
 * it, not separate registers.  The machine sets PSR from an image-store word
 * on an interrupt, a privileged image-store command, or (in part) the
 * non-privileged EXIT and MPSR instructions.
 *
 *   bits 0-7    unused
 *   bits 8-11   ACR  - access control register (see PSD 4.2.2)
 *   bit  12     D    - set by escape exit, reset by the next instruction; if 1
 *                        the descriptor already in DR is used instead of one
 *                        from store
 *   bit  13     PRIV - privilege class, 0-4 with 0 the kernel
 *   bit  14     OV   - overflow
 *   bit  15     E    - emulate alien code per SSR bits 12-15; reserved on
 *                        non-emulating machines
 *   bits 16-23  PM   - program mask
 *   bits 24-27  reserved
 *   bits 28,29  CC   - condition code
 *   bits 30,31  ACS  - ACC size, PSD 3.1.9
 *
 * Note the condition code is 2 bits at 28-29 and the accumulator size 2 bits
 * at 30-31 -- the same positions the MPSR/CPSR operand format uses (PSD 6.1,
 * Order Code fig 25), which is what makes the round trip work.
 */
/* PSD 2.5.1 3.2.2, sheet 20.  PSD NUMBERS ITS BIT POSITIONS FROM THE MOST
 * SIGNIFICANT END -- PSD bit n is C bit (31 - n) -- so the two columns below are a
 * mirror of one another, not two layouts.  The field widths and order are the
 * diagram's; the shift is the mirror of its bit numbers.
 *
 *   PSD bit   0    7  8 11 12 13 14 15 16      23 24  27 28 29 30 31
 *          +------+--------+--+--+--+--+-----------+-------+-----+
 *          | unused|   ACR   | D|PR|OV| E|    PM     |reserv | CC  | ACS  |
 *          +------+--------+--+--+--+--+-----------+-------+-----+
 *   C bit  31    24 23 20 19 18 17 16 15      8  7   4  3   2  1   0
 *
 * This was wrong, and it was wrong in a way two independent EMAS constants disprove.
 * Both were read as C bit positions when they are PSD bit numbers:
 *
 *   stboot1s.asm:20     WORD X'0004FF02'  * PSR - ACR=0,PSR=PRIV,PM=FF,ACS=2
 *   chop22bs.imp:1705   REGS_PSR=X'0014FF01'  ! PRIV=1,ACS=1,ACR=1
 *
 * Every field of both decodes correctly under the mirrored reading and nothing does
 * under the old one -- the first word, for instance, read as ACR=0xF and PM=0x04 when
 * its own comment says ACR=0 and PM=FF.  A real EMAS IPL word therefore loaded with
 * the program mask, condition code and accumulator size all wrong, which is the same
 * class of damage as the image-store bit order that was corrected alongside it.
 *
 * SFL.md 10.1 recorded only the PSD column while a note further down recorded the
 * C column, so the file contradicted itself; it now shows both.
 *
 * The condition code is 2 bits and the accumulator size 2 bits at the positions the
 * MPSR/CPSR operand format also uses (PSD 6.1, Order Code fig 25), which is what
 * makes that round trip work.
 */
#define PSR_ACR_SHIFT  20
#define PSR_ACR_MASK   0xFu
#define PSR_D          (1u << 19)   /* escape-exit flag, PSD bit 12 */
/* PRIV IS ONE BIT.  PSD 2.5.1 3.2.2 (sheet 20) lists "PRIV Bit 13", and 3.4 (sheet
 * 26) says the image store's privilege bits are "held in PSR (13) and SSR (7-8)" --
 * singular for PSR, two bits for SSR.  This mask said 0x7, three bits.  It was used
 * nowhere, so nothing was reading three bits where the machine has one; it was a
 * trap for whoever wired privilege up next, which the image store was about to do.
 * Corrected here rather than inherited by that code. */
#define PSR_PRIV_SHIFT 18
#define PSR_PRIV_MASK  0x1u
#define PSR_OV         (1u << 17)   /* overflow, PSD bit 14 */
#define PSR_EMULATE    (1u << 16)   /* emulate alien code, PSD bit 15 */
#define PSR_PM_SHIFT   8
#define PSR_PM_MASK    0xFFu
#define PSR_CC_SHIFT   2
#define PSR_CC_MASK    0x3u
#define PSR_ACS_SHIFT  0
#define PSR_ACS_MASK   0x3u

#define PSR_PLI        (1u << 7)
#define PSR_ZERO       PSR_D        /* legacy alias: see docs */
#define PSR_NEG        PSR_OV       /* legacy alias: see docs */
#define PSR_CARRY      PSR_EMULATE  /* legacy alias: see docs */
#define PSR_OVER       PSR_OV
#define PSR_PRIV       (1u << PSR_PRIV_SHIFT)

/* The MPSR/CPSR operand's four control ENABLE bits, PSD 24-27, which are the PSR's
 * own reserved field -- C bits 4-7.  CPSR writes 1110 into them, which is what makes
 * a stored operand re-load PM, CC and ACS on an MPSR.
 *
 * The digit string is written LOWEST BIT FIRST, as SFL.md records: the field's bit 24
 * PSD bit N = C bit (31-N) reverses the POSITION of each bit within the 32-bit word
 * but does NOT reverse bits within a field.  PSD bit 24 (the field's MSB) maps to
 * C bit 7 (also the field's MSB), so `1110` at PSD 24-27 is C bits 7-4 = 1110 = 0xE0.
 * PSD bit 27 = 0 means en_acs is clear: MPSR overwrites PM and CC but not ACS. */
#define CPSR_CONTROL_ENABLE_BITS  (0xEu << 4)

/* SFL Register indices */
#define REG_ACC  0  /* Accumulator */
#define REG_B    1  /* B register */
#define REG_DR   2  /* Descriptor register */
#define REG_LNB  3  /* Local Name Base */
#define REG_XNB  4  /* Extra Name Base */
#define REG_CTB  5  /* Compiler Table Base */
#define REG_PC   6  /* Program Counter */
#define REG_PSR  7  /* Processor Status Register */
#define REG_SF   8  /* Stack Frame */
#define REG_ACR  9  /* Access Control Segment */
#define REG_TOS  10 /* Top of Stack */

/* Instruction word layout, ICL 2900 Order Code Issue 1, fig 1 and fig 5.
 * The manual numbers bits from the most significant end, so:
 *
 *   32-bit:  31..25 function code (7) | 24..23 k | 22..21 k' | 20..18 k"
 *                   | 17..0  N (18)
 *   16-bit:  15..9  function code (7) | 8..7   k | 6..0    n (7)
 *
 * The type (primary / secondary / tertiary) is part of the function code, not
 * of k - see cpu.c.  These FORMAT_* names are kept only for the privilege
 * threshold table's two-way split (unprivileged vs supervisor-class). */
#define FORMAT_PRIMARY 0
#define FORMAT_SECONDARY 1
#define FORMAT_TERTIARY 2

/* Operand types */
#define OPERAND_LITERAL    0
#define OPERAND_DIRECT     1
#define OPERAND_INDIRECT   2
#define OPERAND_PC_RELATIVE 3
#define OPERAND_BRANCH     4

/* Opcode values and instruction types from the ICL 2900 *Order Code Issue 1*
 * (Technical Number 6594899), Appendix 1 "List of Instructions in Mnemonic
 * Alphabetical Order" and Appendix 2 "Functional Grouping of 2900 Orders",
 * cross-checked against SFL_card.pdf.  Where the two documents disagree, the
 * manual wins: it is the primary source and the card is a derived quick
 * reference.  SFL.md is a lossy OCR transcription of the card and disagrees
 * with BOTH on several entries; it is not a source for any value here.
 *
 * HOW THESE VALUES RELATE TO THE INSTRUCTION WORD
 * ------------------------------------------------
 * Order Code 1.3: "In either case the function occupies bits 0-6, the operand
 * occupying either bits 7-15 or 7-31 according to instruction length."  The
 * manual's bit numbering runs from the most significant end (fig 1 and fig 5
 * draw the Function box at the left of the word, and the hexadecimal scale in
 * 1.1 is written most-significant-bit first), so for a 32-bit word:
 *
 *     31..25  function code   (7 bits, card value 0x00..0xFE, always even)
 *     24..23  k               operand-form selector
 *     22..21  k'              direct / indirect
 *     20..18  k"              register selector; 0-5 => 32-bit, 6-7 => 16-bit
 *     17..0   N               18-bit operand
 *
 * 7 + 2 + 2 + 3 + 18 = 32, and Order Code 1.9 confirms it independently:
 * "k" = 0 indicates that the operand is, in fact, the literal N, i.e. bits
 * 14-31 of the instruction."
 *
 * Order Code 1.4: the function code bits 0-6 are printed as two hexadecimal
 * characters with the L.S. bit of the second character implied zero, giving
 * 16 groups of 8 functions with low nibbles 0,2,4,6,8,A,C,E.  "#00 and #FE
 * are illegal.  There are therefore 126 permissible function codes ranging
 * from #02 to #FC."  The illegal codes are used by this emulator's own
 * extensions, which is the safest place for them.
 *
 * THE INSTRUCTION TYPE IS PART OF THE FUNCTION CODE, not of k.  Order Code
 * 1.5: "The instruction type is recognised from the function bit decode as
 * indicated in fig 2."  k selects the operand FORM within the type; it does
 * not select the type.  cpu.c therefore looks the type up by function code.
 *
 * Exactly one function code carries more than one instruction: 0x18 is PRCL
 * from a user ring and DIAG at ring 0, resolved through the shared-opcode
 * table in cpu.c.  DIAG is printed on SFL_card.pdf but appears nowhere in the
 * 202 pages of the Order Code manual, which covers the PLI only, so it is
 * presumably a system-level instruction; every other slot here maps 1:1. */

/* --- Data Transfer --- */
#define OP_L       0x60  /* card: "L  Load (OV set 0) 60" (SFL.md misnamed it LOD) */

/* --- Stack Control --- */
#define OP_LSS     0x62
#define OP_LSD     0x64
#define OP_LSQ     0x66
#define OP_LUH     0x6A
#define OP_CYD     0x12
#define OP_RRTC    0x68

/* --- Stack Load --- */
#define OP_SL      0x40
#define OP_SLB     0x52
#define OP_SLD     0x50
#define OP_SLSS    0x42
#define OP_SLSD    0x44
#define OP_SLSQ    0x46
#define OP_ST      0x48
#define OP_STUH    0x4A
#define OP_STXN    0x4C
#define OP_STCT    0x36
#define OP_STLN    0x5C
#define OP_STSF    0x5E

/* --- Address/DR --- */
#define OP_LD      0x78
#define OP_LDRL    0x70
#define OP_LDA     0x72
#define OP_LDTB    0x74
#define OP_LDB     0x76
#define OP_STD     0x58
/* LDD, LST, SCMP and LSL are not PLI functions; they are emulator extensions
 * and are defined with the rest of that group further down, where the
 * k"=1 marking scheme is explained.  Note the real LDTB is 0x74 and LDB is
 * 0x76, so an extension must not be given either of those codes without the
 * k"=1 marker. */
#define OP_STB     0x5A  /* Store B Register (card: "STB Store (OV set 0) 5A") */
#define OP_INCA    0x14
#define OP_MODD    0x16
#define OP_VAL     0x10
#define OP_SIG     0x28

/* --- B Register --- */
#define OP_LB      0x7A
#define OP_ADB     0x20
#define OP_SBB     0x22
#define OP_MYB     0x2A
#define OP_DEBJ    0x24
#define OP_CPB     0x26
#define OP_CPIB    0x2E
#define OP_VMY     0x2C

/* --- Stack Frame & Control --- */
#define OP_LLN     0x7C
#define OP_RALN    0x6C  /* card: "RALN Raise LNB 6C" (SFL.md misnamed it RLN) */
#define OP_ASF     0x6E
#define OP_LXN     0x7E
#define OP_PRCL    0x18
#define OP_MPSR    0x32
#define OP_CPSR    0x34
#define OP_ACT     0x3E
#define OP_IDLE    0x4E
#define OP_OUT     0x3C
#define OP_LCT     0x30
#define OP_TEST    0x08
#define OP_CLR     0x0C
#define OP_SET     0x0E
#define OP_CALL    0x1E
#define OP_EXIT    0x38
#define OP_J       0x1A
#define OP_JCC     0x02
#define OP_JAT     0x04
#define OP_JAF     0x06
#define OP_JLK     0x1C
#define OP_ESEX    0x3A

/* --- Logical/Arithmetic --- */
#define OP_UAD     0xC0
#define OP_USB     0xC2
#define OP_URSB    0xC4
#define OP_UCP     0xC6
#define OP_USH     0xC8
#define OP_ROT     0xCA
#define OP_SHS     0xCC
#define OP_SHZ     0xCE
#define OP_AND     0x8A
#define OP_OR      0x8C
#define OP_NEQ     0x8E
#define OP_IAD     0xE0
#define OP_ISB     0xE2
#define OP_IRSB    0xE4
#define OP_IMY     0xEA
#define OP_IMYD    0xEC
#define OP_IDV     0xAA
#define OP_IRDV    0xAC
#define OP_IMDV    0xAE
#define OP_ICP     0xE6
#define OP_ISH     0xE8  /* card: "ISH Int. shift (OV, CC set) E8" (absent from SFL.md) */

/* --- Decimal ---
 * The card's decimal block is D0..DE, eight even slots.  SFL.md rendered the
 * leading "D" as "B" in four of them (DSB, DRSB, DMY, DMYD) and moved DAD
 * off D0; reading the card image confirms D0/D2/D4/DA/DC. */
#define OP_DAD     0xD0
#define OP_DSB     0xD2
#define OP_DRSB    0xD4
#define OP_DMY     0xDA
#define OP_DMYD    0xDC
#define OP_DDV     0x9A
#define OP_DMDV    0x9E
#define OP_DRDV    0x9C  /* card: "DRDV Dec. reverse div. (OV set 0) 9C" */
#define OP_DCP     0xD6
#define OP_DSH     0xD8
#define OP_CBIN    0xDE
#define OP_CDEC    0xEE

/* --- Floating-Point (Real) ---
 * F0..FC is the real add/sub/compare/scale/multiply block; the divide group
 * sits at BA/BC/BE.  FIX and MV are the one genuine primary/secondary pair. */
#define OP_RAD     0xF0
#define OP_RSB     0xF2
#define OP_RRSB    0xF4
#define OP_RMY     0xFA
#define OP_RMYD    0xFC
#define OP_RDV     0xBA
#define OP_RRDV    0xBC
#define OP_RDVD    0xBE
#define OP_RCP     0xF6
#define OP_RSC     0xF8
#define OP_FIX     0xB8  /* card grid: B8 is FIX, alone.  SFL.md put MV here. */
#define OP_FLT     0xA8  /* card: "FLT Float (OV set) A8" (SFL.md misnamed it FET) */

/* --- Secondary (Store-to-Store) --- */
#define OP_ANDS    0x82
#define OP_EXPA    0x88  /* Order Code 11.1, PRIMARY: 1900/2900 6-bit/8-bit bridging */
#define OP_EXP     0x96  /* SECONDARY, and NOT in Order Code Appendix 1 - see the
                           * note below.  The card's grid cell "EXP 96" is right
                           * and the manual's appendix is incomplete. */
#define OP_COMA    0x98  /* Order Code 11.1, PRIMARY: 1900/2900 6-bit/8-bit bridging */
#define OP_COM     0xB6  /* SECONDARY, and NOT in Order Code Appendix 1 - see the
                           * note below.  Card grid: B0 MVL, B2 MV, B4 CHOV,
                           * B6 COM, B8 FIX - the B block is complete at eight. */
#define OP_NEQS    0x86
#define OP_SWEQ    0xA0
#define OP_CHOV    0xB4
#define OP_INS     0x92
#define OP_ORS     0x84
#define OP_SWNE    0xA2
#define OP_MV      0xB2  /* Order Code 10.3, secondary. B0 MVL, B2 MV, B4 CHOV, B8 FIX */
#define OP_MVL     0xB0
#define OP_TCH     0x80
#define OP_TTR     0xA6
#define OP_PK      0x90
#define OP_SUPK    0x94
#define OP_CPS     0xA4  /* card grid, A row: A0 SWEQ, A2 SWNE, A4 CPS, A6 TTR */

/* --- Semaphore --- */
#define OP_INCT    0x56
#define OP_TDEC    0x54

/* --- Emulator Extensions (no SFL function) ---
 * The card's function code is 7 bits with bit 0 always 0, so every real SFL
 * opcode is even.  The odd values below therefore CANNOT decode on real
 * hardware; they exist only so this emulator can be driven and debugged.
 * SFL.md is the only source for the even ones and is itself an OCR
 * transcription, so treat all of them as unverified.
 *
 * Order Code 2.5.1 (PSD) section 6.1 says the architecture assigns ALL 128
 * function codes - 104 primary, 16 secondary, 8 tertiary - and Order Code Issue 1
 * leaves only #00, #FE and three unassigned codes genuinely free. Fourteen
 * extensions cannot be given codes of their own.
 *
 * They are instead marked by an UNASSIGNED OPERAND FORM, which no conforming
 * program may contain and which therefore cannot collide with a real
 * instruction however it is decoded:
 *
 *      k  = 3   implies further decode
 *      k" = 1   unassigned in the 32-bit form
 *
 * Order Code Issue 1 error 12.4: "Unassigned operand address forms k" = 7 and
 * k' = 1 or k" = 1". SFL_card.pdf p.5 prints the whole k"=1 row as UNASSIGNED.
 * PSD 2.5.1 section 6.3.2 prints k"=1 as "Unassigned" across all four columns,
 * with the footnote that the single bit-string form there is "32 bit format
 * ... unassigned at AMLO". An emulator extension word is therefore
 *
 *      (code << 25) | (3 << 23) | (k' << 21) | (1 << 18) | N
 *
 * The codes below are borrowed from real functions. Borrowing is safe
 * precisely because k"=1 cannot occur in a conforming program; a program that
 * generates one has a program error (12.4) whatever this decoder does with it.
 * #00 and #FE are the two codes the Order Code calls illegal, and #0A is one of
 * the three it leaves unassigned.
 *
 * This replaced an earlier scheme that put the extensions on ODD leading bytes
 * and decoded them at the kernel ring. That was wrong: because k straddles the
 * byte boundary, an odd leading byte is the legitimate k >= 2 (.IL n and
 * further-decode) form of the code below it, so ten extensions silently
 * captured TEST, CLR, SET, MODD, J, SL, LDTB, LDB, RMY and RMYD.
 */
#define OP_NOP     0x00    /* #00 - Order Code 1.4: ILLEGAL function code */
#define OP_ADD     0x02    /* borrows JCC's code; the real add is IAD 0xE0 */
#define OP_SCMP    0x08    /* borrows; there is no PLI SCMP - see UCP/ICP/RCP/CPS */    /* borrows; no PLI function is assigned at #08 */
#define OP_PURGE   0x0A    /* one of the three codes the Order Code leaves
                             * unassigned, and the only one not needed elsewhere */
#define OP_SUB     0x0C    /* borrows; the real subtract is ISB 0xE2 */
#define OP_SIO     0x0E    /* borrows */
#define OP_INC     0x16    /* borrows; the real "increment" is INCA 0x14 */
#define OP_SVC     0x1A    /* borrows */
#define OP_LSL     0x40    /* borrows; the real shifts are USH C8, ISH E8, SHS CC, SHZ CE */
#define OP_LDD     0x74    /* borrows */
#define OP_LST     0x76    /* borrows */
#define OP_LCTB    0xFA    /* borrows */
#define OP_IRET    0xFC    /* borrows */
#define OP_HALT    0xFE    /* #FE - Order Code 1.4: ILLEGAL function code */

/* Card p.3/pg-03: "DIAG Diagnose (privileged) 18" — DIAG shares the primary
 * byte 0x18 with PRCL and is selected by ring: ACR 0 -> DIAG, any other ring
 * -> PRCL.  It has no private opcode; see g_shared_opcodes in cpu.c. */

/* APPENDIX 1 IS NOT COMPLETE.  The EMAS IMP compiler source
 * (emas2/compilers/imp/nrimp10s.imp) carries its own 127-entry order-code
 * table, OPC(0:126), indexed by the 7-bit function code -- i.e. exactly the
 * numbering of Order Code 1.4.  It assigns 122 codes and agrees with Appendix 1
 * on all 120 it shares, with no disagreements.  The two it has that Appendix 1
 * does not are EXP #96 and COM #B6, and the three it lacks are TEST #08,
 * CLR #0C and SET #0E, which are the AML1 additions that IMP simply never
 * emits.  122 = 123 - 3 + 2.  Both extra codes are real, and the card's
 * summary grid had them right: the 8x row is TCH ANDS ORS NEQS EXPA AND OR
 * NEQ and the 9x row is PK INS SUPK EXP COMA DDV DRDV DMDV, so #96 is a real
 * slot between SUPK and COMA, and the B row is MVL MV CHOV COM FIX RDV RRDV
 * RDVD, so #B6 is a real slot between CHOV and FIX.  EXPA #88 and COMA #98
 * are primary (Order Code 11.1) while EXP #96 and COM #B6 are secondary, which
 * is why the card's secondary-function list names EXP and COM.
 *
 * The lesson, recorded because it was got wrong once already: DIAG is absent
 * from all 202 pages of the manual, so absence from it is not evidence of
 * absence.  #96 and #B6 were removed on the strength of the manual's silence
 * and had to be put back. */

/* SFL_card.pdf p.6 "TERTIARY FUNCTIONS": the only tertiary instructions are
 * JAF, JAT and Jcc.  SFL.md 8.3's JE/JNE/JG/JGE/JL/JLE/JZ/JNZ/... are
 * SFL-level mnemonics that *compile into* JCC/JAT/JAF.  They are not PLI
 * opcodes, so they have no encoding here and no handler: the three tertiary
 * instructions are the hardware. */

/* Interrupt Priorities.
 *
 * The first five are this project's own model of the machine's async sources.
 * INT_PRIO_EVENT is PSD 5.3.4's class 11, Event Pending, which is raised by
 * Activate (9.2: "an Event Pending interrupt occurs on resumption of the
 * process").  When the IST entry for class 11 is present, cpu_arbitrate_interrupts
 * steers it through that entry; the EXTERNAL_SIGNAL vector is the fallback for a
 * machine with no IST ("see the note in vme.h" at prio_to_hw_vector).
 * INT_PRIO_COUNT must stay one past the last priority: cpu_arbitrate_interrupts
 * scans [0, INT_PRIO_COUNT). */
#define INT_PRIO_POWERFAIL 0
#define INT_PRIO_MMU_FAULT 1
#define INT_PRIO_DISC_DMA  2
#define INT_PRIO_CONSOLE_IO 3
#define INT_PRIO_TIMER     4
#define INT_PRIO_EVENT     5
#define INT_PRIO_UNIT      6   /* S series DCU2 stream completion: class 14 */
#define INT_PRIO_COUNT     7

/* ============================================================================
 *  PSD 5.3.4 INTERRUPT STEERING TABLE AND THE 12 INTERRUPT CLASSES
 * ============================================================================
 *
 * PSD 2.5.1 5.3.4 (sheet 51, OCR at /tmp/psd/t-051-051.txt):
 *
 *     Each class of interrupt has an entry in a table call the Interrupt
 *     Steering table (IST).  In a multiprocessor system each processor has its
 *     own IST.  Each IST entry contains values to be loaded to hardware
 *     registers for the interrupt state to be initiated.  The tables are in
 *     fixed segments, numbers 8192 onwards, and the entry for interrupt class n
 *     is at words
 *         8(n-1)     SSN/LNB   new stack segment if stack switched
 *         8(n-1)+1   PSR       load primarily for change of ACR and PRIV
 *         8(n-1)+2   PC        address of new instruction to be obeyed
 *         8(n-1)+3   SSR       load primarily for interrupt mask
 *         8(n-1)+4   SSN/SF    defines top of new stack
 *         8(n-1)+5   IT        to time hardware - intimate software
 *         8(n-1)+6   IC        (if provided)
 *         8(n-1)+7   CTB       defines new Cross-reference Table pointer
 *
 * THE CLASS NUMBERS ARE ANCHORED, NOT GUESSED.  PSD 3.2.1's SSR gives one
 * interrupt MASK bit per class (PSD bits 20-31), and this header already maps
 * those to the C constants SSR_IM_IC/E P/EXTRACODE/OUT/SYSCALL/PROGERR/IT/
 * VSTORE/PERIPH/MP/EXT/SYSERR.  The mask bit for class n is (1 << (n-1)), and
 * the sheet-53 table "Stack Switching interrupts / Non-stack-switching
 * interrupts" names the classes against those same registers.  So the numbering
 * below and the SSR mask are one fact, and a test can cross-check them instead
 * of trusting a transcription.  (Sheet 50 states it directly: "The interrupt
 * mask has one bit as a mask for each of the 12 classes of interrupt.")
 *
 * WHERE THE TABLE LIVES HERE.  PSD says "fixed segments, numbers 8192 onwards".
 * Segment 8192 is the FIRST PUBLIC segment (0-8191 are local, 8192+ are public;
 * see SEG_LOCAL_MAX), so the IST is not part of a process's local table.  This
 * emulator's segment table is a 128-entry simplification (LST_ENTRIES) and
 * cannot NAME segment 8192 -- mmu_translate_impl() rejects any segment >= 128,
 * which is also what makes CPU_VA_INVALID sound -- so the fixed table is read at
 * its real address instead.  A real address is what the RAM bit would give for
 * that segment anyway (segment 8192's base is 8192 << 18), so the two readings
 * coincide; IST_BASE_PHYS is that base.  An entry's PC word (offset +2) being
 * zero means "no IST entry here", which is how cpu_take_interrupt_psd_53()
 * decides whether to steer at all -- the same "a zero vector is absent" rule
 * cpu_dispatch_vector() uses.
 *
 * The classes are listed in interrupt-mask order, so class n's mask bit is
 * (1U << (n-1)) and the two cannot drift apart. */
#define INT_CLASS_SYSTEM_ERROR   1u   /* SSR_IM_SYSERR   */
#define INT_CLASS_EXTERNAL       2u   /* SSR_IM_EXT      */
#define INT_CLASS_MULTIPROC      3u   /* SSR_IM_MP       */
#define INT_CLASS_PERIPHERAL     4u   /* SSR_IM_PERIPH   */
#define INT_CLASS_VIRTUAL_STORE  5u   /* SSR_IM_VSTORE   */
#define INT_CLASS_INTERVAL_TIMER 6u   /* SSR_IM_IT       */
#define INT_CLASS_PROGRAM_ERROR  7u   /* SSR_IM_PROGERR  */
#define INT_CLASS_SYSTEM_CALL    8u   /* SSR_IM_SYSCALL  */
#define INT_CLASS_OUT            9u   /* SSR_IM_OUT      */
#define INT_CLASS_EXTRACODE      10u  /* SSR_IM_EXTRACODE*/
#define INT_CLASS_EVENT_PENDING  11u  /* SSR_IM_EP       */
#define INT_CLASS_INSTR_COUNTER  12u  /* SSR_IM_IC       */
/* S series only: 13 Primitive and 14 Unit (sup29gs.imp IST13I/IST14I; chop22bs PINT's IST14).  Class n is masked by SSR
 * bit n-1 as for the others (PINT unmasks the Unit class with X'1FF6', bit 13 = X'2000'). */
#define INT_CLASS_PRIMITIVE      13u
#define INT_CLASS_UNIT           14u
#define INT_CLASS_COUNT          14u

/* The interrupt-mask bit an interrupt class is gated by in SSR: PSD bits 20-31,
 * i.e. class n -> C bit (n-1) here.  Interrupts are MASKED when the bit is 1. */
#define SSR_IM_FOR_CLASS(n)  (1u << ((n) - 1u))

#define IST_SEGMENT       8192u
#define IST_BASE_PHYS     ((uint32_t)IST_SEGMENT << 18)   /* 0x20000000 */
#define IST_ENTRY_WORDS   8u
#define IST_ENTRY_BYTES   (IST_ENTRY_WORDS * 4u)
/* Byte address of the IST entry for interrupt class n, or 0 for a bad class --
 * 0 is safe as an "invalid" result because the IST base is never 0.
 * The guest lays the IST record at IST VA and copies it to IST VA+0x20, +0x40, ...
 * (chop22bs.imp:712), so class n is at IST_BASE + n*0x20, NOT (n-1)*0x20. */
#define IST_ENTRY_PHYS(n) (((n) >= 1u && (n) <= INT_CLASS_COUNT) \
                           ? (IST_BASE_PHYS + (uint32_t)(n) * IST_ENTRY_BYTES) \
                           : 0u)

/* GPC Register Offsets */
#define GPC_REG_CCR   0x00
#define GPC_REG_SR    0x02
#define GPC_REG_DATA  0x04

#define GPC_CMD_WRITE_CHAR       0x01
#define GPC_CMD_READ_CHAR        0x02
#define GPC_CMD_CLEAR_SCR        0x03
#define GPC_CMD_PRINT            0x04    /* Transfer data line buffer to printer */
#define GPC_CMD_PRINT_SPACE      0x05    /* Print line buffer + space N lines */
#define GPC_CMD_LOAD_CHAR_SET    0x06    /* Load character set register into printer */
#define GPC_CMD_LOAD_TRAIN_STORE 0x07    /* Load train store into printer */
#define GPC_CMD_SPACE_LINES      0x08    /* Space N lines immediately */
#define GPC_CMD_SKIP_CHANNEL     0x09    /* Skip to VFU channel N (1-12) */
#define GPC_CMD_NOP              0x0A    /* No operation */
#define GPC_CMD_RESET            0x0B    /* Reset/initialize printer */
#define GPC_CMD_DIAGNOSTIC       0x0C    /* Diagnostic read/write */

#define GPC_SR_RDY       (1U << 15)
#define GPC_SR_INT_PEND  (1U << 14)
#define GPC_SR_TX_READY  (1U << 11)

/* Line Printer Status Flags */
#define GPC_SR_PRN_RDY   (1U << 10)  /* Printer ready */
#define GPC_SR_PRN_BUSY  (1U <<  9)  /* Printer busy executing command */
#define GPC_SR_OPC_CMP   (1U <<  8)  /* Operation complete */
#define GPC_SR_ATTN_REQ  (1U <<  7)  /* Attention required (error state) */

/* Printer Channel Numbers (1-12 for VFU skip) */
#define PRINTER_CHANNEL_TOF  1  /* Top of Form (page eject) */
#define PRINTER_CHANNEL_2   2
#define PRINTER_CHANNEL_3   3
#define PRINTER_CHANNEL_4   4
#define PRINTER_CHANNEL_5   5
#define PRINTER_CHANNEL_6   6
#define PRINTER_CHANNEL_7   7
#define PRINTER_CHANNEL_8   8
#define PRINTER_CHANNEL_9   9
#define PRINTER_CHANNEL_10  10
#define PRINTER_CHANNEL_11  11
#define PRINTER_CHANNEL_BOF  12 /* Bottom of Form (overflow) */

/* Printer Error Codes (Sense Byte) */
#define PRINTER_SENSE_NONE         0x00
#define PRINTER_SENSE_OUT_OF_PAPER  0x01
#define PRINTER_SENSE_PAPER_JAM     0x02
#define PRINTER_SENSE_COVER_OPEN    0x04
#define PRINTER_SENSE_RIBBON_FAULT  0x08
#define PRINTER_SENSE_HAMMER_ERR    0x10
#define PRINTER_SENSE_PARITY_ERR    0x20
#define PRINTER_SENSE_BUFFER_ERR    0x40
#define PRINTER_SENSE_OTHER         0x80

/* Line Printer Buffer Configuration */
#define PRINTER_MAX_LINE_LENGTH   132  /* Standard line printer buffer */
#define PRINTER_MAX_CHANNELS      12   /* VFU channel count */
#define PRINTER_MAX_SPACING       3    /* Lines: 1, 2, or 3 per command */

/* Line Printer State Structure */
typedef struct {
    uint32_t line_buffer[PRINTER_MAX_LINE_LENGTH];  /* ASCII/EBCDIC line data */
    uint16_t line_length;                         /* Current line length */
    uint8_t  line_spacing;                         /* 1, 2, or 3 lines */
    uint8_t  current_channel;                      /* VFU channel for skip */
    uint8_t  printer_status;                        /* Combined status byte */
    uint8_t  sense_byte;                            /* Current error/sense code */
    uint8_t  character_set_id;                      /* Active character set */
    uint32_t hammer_timing_counter;                /* For hammer synchronization */
} line_printer_t;

/* DCU/2 Commands */
#define DCU_CMD_SEEK      0x01
#define DCU_CMD_READ_SEC  0x02
#define DCU_CMD_WRITE_SEC 0x03
#define DCU_CMD_RECAL     0x07

/* Emulator MTU operation selectors. Raw media format is selected at mount;
 * these selectors do not prescribe any on-disk framing. */
#define MTU_CMD_READ_FORWARD   0x10
#define MTU_CMD_READ_BACKWARD  0x11
#define MTU_CMD_WRITE          0x12
#define MTU_CMD_WRITE_MARK     0x13
#define MTU_CMD_FSB            0x14
#define MTU_CMD_BSB            0x15
#define MTU_CMD_FSF            0x16
#define MTU_CMD_BSF            0x17
#define MTU_CMD_REWIND         0x18
#define MTU_CMD_REWIND_UNLOAD  0x19
#define MTU_CMD_ERASE_GAP      0x1A
#define MTU_CMD_NOP            0x1B

/* Legacy aliases for backward compatibility */
#define MTU_CMD_READ      MTU_CMD_READ_FORWARD
#define MTU_CMD_WRITE_LEGACY  MTU_CMD_WRITE
#define MTU_CMD_REWIND_LEGACY 0x07
#define MTU_CMD_FORMAT    0x04
#define MTU_CMD_VERIFY    0x05

/* dboot22s-style tape --init staging uses a named first-record read.
 * MTU_CMD_READ / MTU_CONFIG_READ are already the same value, but a local
 * alias keeps the intent visible without inventing a separate command byte. */
#define MTU_CONFIG_READ   MTU_CMD_READ_FORWARD

#define DCU2_CYLINDERS 411
#define DCU2_HEADS     19
#define DCU2_SECTORS   16
#define DCU2_SECTOR_SIZE 512

/* Disc drives on the DCU/2.  DCU2_DRIVE_2812 is the ICL 2812 pack drive the emulator started with (512-byte sectors).
 * The EDS and FDS types are EMAS's own disc classes (chopsupe PROPERTIES, chop22bs.imp): EDS is exchangeable (the medium
 * can be changed), FDS is fixed (the medium is the drive).  Their units are 4096-byte pages; for FDS a "head" is a pair of
 * tracks, because EMAS counts 4.5 pages per track (9 per track pair). */
typedef enum {
    DCU2_DRIVE_2812 = 0,
    DCU2_DRIVE_EDS100,
    DCU2_DRIVE_EDS200,
    DCU2_DRIVE_EDS80,
    DCU2_DRIVE_FDS160,
    DCU2_DRIVE_FDS640
} dcu2_drive_type_t;

typedef struct {
    dcu2_drive_type_t type;
    const char *name;
    const char *config_name;
    uint16_t cylinders;
    uint16_t heads_per_cyl;
    uint16_t sectors_per_track;
    uint16_t sector_size;
    bool removable;            /* exchangeable medium (true) or fixed (false) */
} dcu2_drive_spec_t;

#define DCU_SSR_BUSY   (1U << 31)
#define DCU_SSR_READY  (1U << 30)
#define DCU_SSR_DMA_C  (1U << 29)
#define DCU_SSR_ERR    (1U << 28)
#define DCU_SSR_SEEK_C (1U << 27)

/* SMAC/CCW */
#define CCW_CMD_READ   0x01
#define CCW_CMD_WRITE  0x02
#define CCW_CMD_BRANCH 0x08
#define CCW_CMD_STUB   0x05
#define CCW_FLAG_CHAIN 0x01
#define CCW_FLAG_IRQ   0x02

/* Tape CCW Commands (SMAC-based) */
#define CCW_CMD_TAPE_READ      0x10
#define CCW_CMD_TAPE_WRITE     0x11
#define CCW_CMD_TAPE_READ_REV  0x12
#define CCW_CMD_TAPE_REWIND    0x13
#define CCW_CMD_TAPE_FSF       0x14
#define CCW_CMD_TAPE_BSF       0x15
#define CCW_CMD_TAPE_FSB       0x16
#define CCW_CMD_TAPE_BSB       0x17
#define CCW_CMD_TAPE_WTM       0x18
#define CCW_CMD_TAPE_ERASE     0x19
#define CCW_CMD_TAPE_UNLOAD    0x1A
#define CCW_CMD_TAPE_STATUS    0x1F

/* Line Printer Specific CCW Commands */
#define CCW_CMD_PRINT_LINE  0x80  /* Print line buffer to printer */
#define CCW_CMD_LOAD_CHARS  0x81  /* Load character set into printer */
#define CCW_CMD_SPACE_LINES 0x82  /* Space N lines immediately */
#define CCW_CMD_SKIP_CHANNEL 0x83  /* Skip to VFU channel */
#define CCW_CMD_RESET_PRINTER 0x84  /* Reset printer */
/* Disc transfers with an explicit sector address.  CCW_CMD_READ/WRITE with a non-zero LBA are disc transfers too,
 * but sector 0 is reached only through these, because a zero LBA on READ/WRITE is the console/printer form. */
/* Index of the tape transport's entry in sys->gpc_dev[] (its status word is what the MTU sense register returns). */
#define GPC_DEV_MTU 0
#define CCW_CMD_DISC_READ      0x20
#define CCW_CMD_DISC_WRITE     0x21

typedef struct {
    uint8_t cmd;
    uint8_t flags;
    uint16_t length;
    uint32_t buffer_addr;
    uint32_t lba;
    uint8_t  channel;           /* For SKIP_CHANNEL command */
    uint8_t  line_spacing;      /* For SPACE_LINES command */
} __attribute__((packed)) ccw_descriptor_t;

/* Enhanced Error Simulation - Printer Errors */
typedef enum {
    FAULT_NONE = 0x00,
    FAULT_HAMMING_SINGLE_BIT = 0x01,
    FAULT_HAMMING_DOUBLE_BIT = 0x02,
    FAULT_DISC_CRC_MISMATCH = 0x04,
    FAULT_DISC_SECTOR_NF = 0x08,
    FAULT_BUS_TIMEOUT = 0x10,
    FAULT_PRINTER_OUT_OF_PAPER = 0x20,
    FAULT_PRINTER_PAPER_JAM = 0x40,
    FAULT_PRINTER_COVER_OPEN = 0x80
} fault_type_t;

/* The operand address forms of Order Code 1.8, as decoded by
 * cpu_decode_operand().  Declared here rather than beside that function so
 * that cpu_state_t can carry the form of the instruction in flight. */
typedef enum {
    ADDR_LITERAL,     /* N — signed literal */
    ADDR_LN,          /* `.L N` (fig 5, k = 1) — the operand is the CONTENTS of the
                        *   item at LNB+N.  A fig-5 form, not a fig-6 one: it has no
                        *   k'/k" at all, because k = 1 is not "further decode".
                        *   Distinct from ADDR_LNB, which is k" = 2 / k' = 0 and names
                        *   the ADDRESS LNB+N rather than what is stored there. */
    ADDR_ILN,         /* `.IL N` (fig 5, k = 2) — INDIRECT, via a descriptor at
                        *   LNB+N */
    ADDR_DR,          /* (DR+N) */
    ADDR_IS,          /* (IS N) — image store */
    ADDR_ISB,         /* (IS N)+B */
    ADDR_LNB,         /* (LNB+N) */
    ADDR_DR_LNB,      /* (DR+(LNB+N)) */
    ADDR_LNB_INDIRECT,/* ((LNB+N)) */
    ADDR_LNB_INDIRECT_B, /* ((LNB+N)+B) */
    ADDR_XNB,         /* (XNB+N) */
    ADDR_DR_XNB,      /* (DR+(XNB+N)) */
    ADDR_XNB_INDIRECT,/* ((XNB+N)) */
    ADDR_XNB_INDIRECT_B, /* ((XNB+N)+B) */
    ADDR_PC,          /* (PC+N) */
    ADDR_DR_PC,       /* (DR+(PC+N)) */
    ADDR_PC_INDIRECT, /* ((PC+N)) */
    ADDR_PC_INDIRECT_B, /* ((PC+N)+B) */
    ADDR_CTB,         /* (CTB+N) */
    ADDR_DR_CTB,      /* (DR+(CTB+N)) */
    ADDR_CTB_INDIRECT,/* ((CTB+N)) */
    ADDR_CTB_INDIRECT_B, /* ((CTB+N)+B) */
    ADDR_TOS,         /* TOS — top of stack [16-bit] */
    ADDR_DR_TOS,      /* (DR+TOS) */
    ADDR_TOS_INDIRECT,/* (TOS) */
    ADDR_TOS_INDIRECT_B, /* (TOS+B) */
    ADDR_B,           /* B — index accumulator [16-bit] */
    ADDR_DR_B,        /* (DR+B) */
    ADDR_B_INDIRECT,  /* (DR) */
    ADDR_B_INDIRECT_B, /* (DR+B) */
    ADDR_B_ITEM,      /* `(0+%B)` — the store location whose ADDRESS is in B.  Not
                       *   ADDR_B: that form names the register (its VALUE is the
                       *   operand) and every handler special-cases it.  This one
                       *   is an ordinary memory operand at address B, so it falls
                       *   through to the translating paths, which is what
                       *   CHOPSUPE's page-table fill needs. */
    ADDR_UNASSIGNED,  /* k"=1 — unassigned */
} addr_form_t;

/* ============================================================================
 *  UNIFIED SYSTEM STATE
 * ============================================================================ */

/* Nested program traps, bounded so an unbootstrapped machine cannot spin
 * fetching an unreadable vector.  This is 7 rather than 8 because the Level 0
 * stack is 256 bytes (SYSTEM_STACK_SIZE) and a trap frame is TRAP_FRAME_SIZE
 * (36), so eight frames no longer fit.
 *
 * The depth counter has to be the tighter of the two bounds.  If the stack runs
 * out first, cpu_push_trap_frame drops the frame and returns without
 * dispatching: the trap is lost, no vector is reached, and the diagnostic that
 * would have explained it never prints.  Raising the frame size therefore
 * lowered this, rather than leaving the two to disagree. */
#define CPU_MAX_TRAP_DEPTH 6

typedef struct {
    uint32_t PC;       /* Program Counter */
    uint32_t ACC;      /* Accumulator, bits 0-31 */
    /* Bits 32-63 of the accumulator, for when ACS says it is 64 bits wide.
     *
     * ACC is 32, 64 or 128 bits per ACS (SFL.md 10.1) and the encoding is
     * 0 = invalid, 1 = 32, 2 = 64, 3 = 128 (SFL.md 10.4).  ACC itself is a
     * uint32_t, so the upper half had nowhere to live: op_luh assembled a
     * 64-bit value in a temporary and assigned it here, which discarded
     * everything above bit 31, so LUH -- whose whole purpose is to load the
     * MOST SIGNIFICANT half -- was a silent no-op.  And ACC_SIZE, which is
     * computed from ACS on every step, was read by nothing, so no instruction
     * honoured the width.
     *
     * Bits 0-31 are a separate field rather than a wider type so that the
     * thirty-odd instructions whose operand is 32 bits keep working unchanged;
     * only the width-selecting and width-using instructions look at ACC_HI.
     * 128 bits is NOT modelled: ACS = 3 would need four words and nothing in
     * this tree produces or consumes that, so it is reported rather than
     * half-implemented.  See op_luh. */
    uint32_t ACC_HI;   /* Accumulator, bits 32-63 (ACS = 2) */
    uint32_t ACC_Q2, ACC_Q3;  /* Accumulator words 2 and 3 (bits 64-127, ACS = 3): only LSQ, ST and the SL* stacking use them */
    uint32_t B;        /* B register */
    bool     bound_fault;  /* a decode-time PSD 8.1 bound-check fault: suppress the instruction */
    uint32_t DR;       /* Descriptor register, the classification half (fig 15 m.s) */
    /* A descriptor is 64 bits wide, carried as two 32-bit words: this tree keeps
     * the CLASSIFICATION word in `DR` and the BYTE ADDRESS in `DR_HI`.  Order
     * Code section 2 (ocp.pdf PDF page 31, Sheet 1.26):
     *
     *     "All descriptors are 64 bits in length.  The less significant 32 bits
     *      always contain a byte address ...  Descriptor types are distinguished
     *      by their more significant 32 bits."
     *
     * THE RULING ON "SIGNIFICANT", which is the one thing here that reads as a
     * contradiction.  Section 2 names the two halves by their significance, and
     * fig 15 on the same page draws them as two rows with the fields on them:
     *
     *     m.s | 0 1 | SIZE | S | USC | BCI | Bound / Length     Type at bits 0-1
     *     l.s |                  Byte Address                    bits 32-63
     *
     * Read as a claim about bit NUMBERING, "the address is the less significant
     * 32 bits" fights fig 15's field positions under this tree's global ruling
     * (Order Code "bit n" is C bit n, bit 0 at the low-order end): bits 32-63
     * are the high-numbered end, yet section 2 calls them less significant.  It
     * is not a bit-number claim.  "Significant" names WHICH ROW -- the half that
     * carries the type versus the half that is MODIFIED during an access -- and
     * the byte address is the second (l.s) row.  So each word is read the
     * ordinary way, with fig 15's own field weights (see desc_type_of() and
     * desc_size_of(), which do NOT simply mask), and the classification/address
     * split is the ROW split, not a second bit order.  `DR_HI` is named for its
     * C-bit range (32-63), which is what the old comment meant; the name is not a
     * significance claim.
     *
     * EMAS settles the row split independently.  Its own comment on
     * `PF1(LB,2,0,11)` is "DR BTM HALF TO B VIA IMAGE STORE INSTRUCTION", and
     * image-store location 11 is `DR(32-63)` (PSD 3.5.1, sheet 27) -- the byte
     * address.  So the address is the lower/second row, in `DR_HI`.
     *
     * THE IN-STORE ORDER is fig 37 (PDF page 88): it draws DR as two words with
     * Type in the first, and that first word goes to the LOWER stack address
     * (LNB+5) and the second to LNB+6.  So a descriptor read from store at `phys`
     * has DR = mem[phys], DR_HI = mem[phys + 4].
     *
     * Adding this is what unblocks LD 78, LDRL 70, LDA 72 and LDTB 74, all of
     * which are 64-bit descriptor loads ("Operand length : 64 bits", sheets 8.1
     * and 8.2) and all of which were previously loading 32 bits and reporting a
     * half-width descriptor as though it were whole. */
    uint32_t DR_HI;    /* Descriptor register, the byte-address half (fig 15 l.s) */
    /* Image-store lines 5 and 6 (PSD 3.5.1, sheet 27: IT = interval timer,
     * IC = instruction counter).  They are real machine registers -- EMAS reads
     * them as `*LSS_(5); ! IT REGISTER` and `*LSS_(6); ! IMAGE STORE 6 = IC` -- so
     * the image store must be able to name them.  NOTHING COUNTS THEM: this machine
     * has no timer model and no instruction-counter decrement, so both stay at
     * whatever a program last stored.  They are present and writable rather than
     * absent, because PSD 3.4 faults only a NON EXISTENT LOCATION and these two
     * exist; reporting them as missing would be wrong. */
    uint32_t IT;       /* Interval timer -- image store line 5, not maintained */
    uint32_t IC;       /* Instruction counter -- image store line 6, not maintained */
    uint32_t LNB;      /* Local Name Base */
    uint32_t XNB;      /* Extra Name Base */
    uint32_t CTB;      /* Compiler Table Base */
    /* System Status Register -- PSD 2.5.1 section 3.2.1, sheet 19.  It is one of
     * the "'Invisible' registers", NOT a visible CPU register: PSD 3.2 lists it
     * as "1 image store word", access class 3, read/write, "write privilege as for
     * PSR", set "by image store command if privileged".  So it is per-process
     * image state and lives here with the rest of it; what is still missing is the
     * address mapping that makes the image-store load/store path reach it.
     *
     * THE BIT NUMBERS ARE C BIT NUMBERS, and PSD 2.3(d) numbers register bits from
     * the MOST significant end (bit 0 = leftmost), so "SSR bit 9" is (1U << 22) and
     * NOT (1U << 9).  The constants below use the mapping; the block comment at
     * SSR_II records the EMAS witnesses that settle it.  Getting it wrong points
     * SUPK 10.14 at a reserved bit and silently picks the wrong character set. */
    uint32_t SSR;
    uint8_t  ocp_port;  /* SSR bits 26-27, the processor identifier the hardware supplies (0 in bare tests; the front end sets 2) */
    uint32_t PSR;      /* Program Status Register — ACR, PRIV, OV, PM, CC and ACS
                         * are all fields of this one register (PSD 3.2.2).
                         * Use cpu_get_acr()/cpu_set_acr() to reach ACR. */
    uint32_t SF;       /* Stack Frame */
    /* The CURRENT STACK SEGMENT NUMBER.  PSD 2.5.1 5.3.4's IST entry word 0 is
     * an SSN/LNB pair -- "new stack segment if stack switched" -- and 5.3.6
     * dumps the outgoing process into "segment (SSN+1)", so the running SSN has
     * to be a register and not just the IPL constant.  It starts at CPU_SSN (the
     * supervisor's system stack, EMAS's value 4) and is changed only by a
     * stack-switching interrupt (cpu_take_interrupt_psd_53) or by Activate.
     *
     * THE STACK'S BYTE ADDRESSES ARE LNB AND SF, NOT SSN: this tree has always
     * addressed the procedure stack through LNB/SF directly (`.L n` is LNB + n,
     * PRCL writes at SF), so SSN names the stack for the DUMP segment and for
     * the stack descriptors STLN/STSF build, and does not relocate LNB/SF.  A
     * stack switch therefore moves LNB and SF (which is where the new stack is)
     * and records the segment number beside them. */
    uint32_t SSN;      /* current stack segment number (PSD 5.3.4 word 0) */
    uint8_t  acr_fault_kind; /* ACR_FAULT_* — class of the last ACR fault, for the kernel service */
    uint8_t  trap_depth;     /* nested program traps; see CPU_MAX_TRAP_DEPTH */
    uint32_t ACC_SIZE; /* Accumulator width (32, 64, or 128 bits) — mirrors PSR ACS */
    /* The operand of the instruction in flight, as cpu_decode_operand()
     * resolved it.  Handlers that reach the store use insn_addr rather than
     * the raw n field they are handed, which is what makes (LNB+N) and
     * (PC+N) mean an address instead of a literal.  A handler that genuinely
     * wants the raw n still has it as its `operand` argument; see
     * insn_operand_addr() in cpu.c, which picks between the two. */
    uint32_t insn_addr;
    addr_form_t insn_form;
    /* The 4-bit condition mask of a 32-bit JCC/JAT/JAF, at bits 21-24 of the
     * instruction word (imp8004.imp ENTER JUMP: INSTRN=JCODE<<24!(MASK&15)<<21).
     * 0 is a real value and means "test no CC setting", so a handler must use
     * this field rather than infer a mask from anything else. */
    uint32_t insn_mask;
    /* The raw 18-bit N of the instruction in flight.  For a conditional jump
     * this IS the destination: the mask occupies bits 21-24, which is where
     * the k/k'/k" addressing bits would otherwise be, so a JCC has no operand
     * form to decode and insn_addr is meaningless for it. */
    uint32_t insn_n;
    /* True when the instruction in flight is a SHORT (16-bit) form.  Its literal
     * is a 7-bit signed field, which insn_n holds unextended. */
    bool insn_short;
    uint8_t insn_item;   /* bytes of the item an indirect operand's descriptor describes (1/2/4/8); 0 = not indirect */
    /* The whole instruction word in flight.  Needed by the fourteen secondary
     * (store-to-store) functions, whose operand field is not N at all: fig 12
     * (ocp.pdf p26, sheet 1.8) lays it out as
     *     function (bits 31-25) | h (bit 24) | n (bits 22-16) | q (bit 23)
     *     | MASK (bits 15-8) | LITERAL/FILLER (bits 7-0)
     * and four of those six fields live outside anything insn_n, insn_mask or
     * insn_form carries.  `h` selects how L is specified and `q` is the 16- vs
     * 32-bit form -- which is the same bit cpu_insn_is32() tests for a secondary
     * word, so `q` needs no separate decode. */
    uint32_t insn;
    /* The format of the instruction in flight -- INSN_TYPE_PRIMARY, SECONDARY or
     * TERTIARY.  Latched because only the PRIMARY format carries k, k' and k"
     * (Order Code 1.8); the other two put their operand elsewhere (secondary is
     * fig 12's h/q/n/mask/literal, tertiary puts the condition mask in bits 21-24,
     * exactly where k/k'/k" live).  So a decode of a non-primary word yields a FORM
     * that is meaningless, and anything that acts on a form rather than on an
     * address must check this first. */
    uint8_t insn_type;
    /* An `I.S. location B` operand (Order Code 1.11, p21 sheet 1.16), resolved at
     * decode.  `is_operand_loc` is the image-store ADDRESS -- 0x03000003 for SSR, per
     * 3.3.3's block/sub-block/register layout -- and `is_operand_valid` records that
     * this instruction's operand was an image-store location at all, so the handlers
     * that store through one can tell.
     *
     * Both primary N and B image-store forms are decoded by the CPU. Image-store
     * block 3 is intentionally unsupported: PSD calls it the 64-bit external
     * block, but the available sources do not define its CFA/CCA registers or
     * access protocol. */
    uint32_t is_operand_loc;
    bool     is_operand_valid;
    /* The raw 3-bit k" of the instruction in flight, latched before the
     * format dispatch.  A conditional jump needs it: its mask destroyed the
     * k" field's usual position, so insn_form is unusable, and the k" is what
     * says whether N is a relative half-word displacement (k" = 0, added to
     * PC per PSD 6.3.2 note (vi)) or an absolute code address (any other
     * value, which overwrites PC). */
    uint8_t insn_kdouble;
    /* CC, the 2-bit condition code of PSR bits 28-29: 0 equal, 1 less than the
     * operand, 2 greater, 3 unordered/address-error.  Set by the comparison
     * functions and tested by JCC.  The PSR_ZERO/PSR_NEG/PSR_CARRY aliases above
     * are a separate, older encoding and are not read by JCC. */
    uint8_t cc;
    uint32_t TOS;      /* Top of Stack */
    uint32_t SP;       /* Stack Pointer */
    uint32_t system_stack_ptr; /* Privileged kernel stack pointer */
    /* THERE IS NO SEPARATE FLOATING-POINT REGISTER.  A `uint64_t FP_ACC` field used
     * to sit here, in fig-44 format, and FLT/FIX used it.  FLT's own sheet (pg-048)
     * lists "Effect on registers: ACC See Description ... All other registers are
     * unchanged", so the conversions belong on ACC -- where every other member of
     * chapter 9's real group already was.  A register no architectural instruction
     * names is how FLT's result came to be invisible to RMY/RAD/RDV, which take their
     * input from ACC.  The field is removed rather than left unset.  The fig-44
     * accessors are fp_char/fp_frac/fp_pack in src/cpu.c and work on ACC. */
    uint8_t  DEC_ACC[8]; /* Decimal accumulator */
    uint32_t pending_interrupts;
    bool     halted;
    /* Set by a handler that assigned PC, so the dispatcher can advance it
     * otherwise.  It used to infer that from `PC == pc`, which cannot tell a
     * handler that deliberately left PC where it was from one that never
     * touched it -- so a J whose target is the instruction's own address was
     * silently turned into a fall-through.  `J 0` is a jump to itself, the
     * ordinary shape of an infinite loop, and it walked off the end of the
     * program instead. */
    bool     pc_written;
    bool     idle;             /* IDLE 4E: sequencing suspended until an
                                 * interrupt is pending.  Not the same as
                                 * halted: the next instruction is the one
                                 * after the IDLE */
    uint8_t  reg[16];  /* General register file */
} cpu_state_t;

typedef struct {
    uint32_t sscr;
    uint32_t stisr;
} smac_state_t;

/* tape_controller.h included after struct if needed */

typedef struct {
    uint32_t dar;
} dcu2_addr_t;

typedef struct {
    uint16_t ccr;
    uint16_t sr;
    uint32_t data;
    uint8_t rx_fifo[256];
    uint8_t rx_head;
    uint8_t rx_tail;
    uint64_t next_ready_beat;
    int server_fd;
    int client_fd;
    uint16_t tcp_port;
    bool net_active;
} gpc_state_t;

/* 64-byte fixed-granularity Virtual Machine Control Block */
typedef struct {
    uint16_t vm_id;               /* Unique tracking key (0 = empty slot) */
    uint8_t  task_state;          /* 0=Avail, 1=Ready, 2=Suspended, 3=Terminated */
    uint8_t  execution_priority;   /* Priority level (0-15) */
    uint32_t saved_pc;            /* Interrupted Program Counter */
    uint32_t saved_acc;           /* Saved Accumulator */
    uint32_t saved_b;             /* Saved B Register */
    uint32_t saved_dr;            /* Saved Descriptor Register */
    uint32_t saved_sp;            /* Stack Pointer boundary */
    uint32_t saved_sf;            /* Stack Frame boundary */
    uint8_t  active_acr;          /* Interrupted Access Control Ring status */
    uint8_t  reserved_pad1;       /* Alignment padding */
    uint16_t console_channel_id;  /* Target GPC terminal binding key */
    stbr_t   stbr_local;          /* Segment table base, local segments 0-8191 */
    stbr_t   stbr_public;         /* Segment table base, public segments 8192+ */
    uint8_t  reserved_pad2[16];   /* Pads struct precisely out to 64 bytes */
} __attribute__((packed)) vm_control_block_t;

typedef struct {
    uint32_t status;
    uint32_t current_lba;
    uint32_t buffer_store_addr;
    uint32_t dar;
    FILE *image_fp;
    dcu2_drive_type_t drive_type;
    uint16_t heads_per_cyl;
    uint16_t sectors_per_track;
    uint16_t sector_size;
    uint32_t total_sectors;
    uint32_t total_cylinders;
} dcu2_state_t;

typedef struct {
    uint16_t pcsw;
    uint16_t vendor_id;
    uint16_t device_class;
    uint16_t subsystem_id;
    uint16_t port_number;
    uint16_t trunk_number;
    uint16_t stream_number;
    uint8_t device_type;    /* 0=none, 1=disc, 2=tape, 3=terminal, 4=line_printer, 5=card_reader, etc. */
    uint8_t bootable;       /* Reserved; zero until a modeled boot protocol exists. */
    char device_tag[16];
} __attribute__((packed)) grope_descriptor_t;

#define VME_DEVICE_CONFIG_PATH_MAX 256
#define VME_DEVICE_MAX_STREAMS 32
#define VME_DEVICE_TYPE_COUNT 9
#define MAX_CONTROLLERS 16
#define MAX_DEVICES 32
#define MAX_VM_TABLE 16

typedef struct {
    uint16_t port;
    uint16_t trunk;
    char type[32];
    int num_drives;
} controller_info_t;

typedef struct {
    uint16_t port;
    uint16_t trunk;
    char stream[64];
    char type[32];
    dcu2_drive_type_t drive_type;
    bool drive_type_valid;
    bool writable;                     /* tape: 'write = yes' mounts the image read-write */
    char file[VME_DEVICE_CONFIG_PATH_MAX];
} device_info_t;

typedef enum {
    VME_DEVICE_UNKNOWN = 0,
    VME_DEVICE_GPC,
    VME_DEVICE_TERMINAL,
    VME_DEVICE_LINE_PRINTER,
    VME_DEVICE_CARD_READER,
    VME_DEVICE_PAPER_TAPE,
    VME_DEVICE_DISC,
    VME_DEVICE_TAPE,
    VME_DEVICE_STORE
} vme_device_type_t;

typedef struct {
    char path[VME_DEVICE_CONFIG_PATH_MAX];
    bool loaded;
    bool map_built;
    uint16_t gpc_tcp_port;
    char disc_image_path[VME_DEVICE_CONFIG_PATH_MAX];
    char boot_device[64];
    uint32_t descriptor_count;
    uint32_t controller_count;
    controller_info_t controllers[MAX_CONTROLLERS];
    device_info_t devices[MAX_DEVICES];
    grope_descriptor_t descriptors[MAX_GROPE_DEVICES];
    vme_device_type_t descriptor_types[MAX_GROPE_DEVICES];
    uint16_t descriptor_streams[MAX_GROPE_DEVICES];
    char media_paths[MAX_GROPE_DEVICES][VME_DEVICE_CONFIG_PATH_MAX];
    uint32_t flags;
    uint32_t counts[VME_DEVICE_TYPE_COUNT];
    uint32_t stream_mask[VME_DEVICE_TYPE_COUNT];
    int num_controllers;
    int num_devices;
} device_layout_t;

/* Scheduler event types */
#define SCHED_EVT_DMACOMPLETE  0
#define SCHED_EVT_DCU_SEEK     1
#define SCHED_EVT_GPC_SERIAL   2
#define SCHED_EVT_TIMER_IRQ    3

typedef struct scheduler_event_s {
    uint64_t target_beat;
    int type;
    uint32_t addr;
    struct scheduler_event_s *next;
} scheduler_event_t;

typedef struct {
    bool dcu_busy;
    bool smac_dma_active;
    uint32_t smac_bytes_left;
} bus_state_t;

/* GPC Peripheral Channel — represents slow devices attached to GPC
 * (card reader, paper tape, line printer, tape unit, etc.) */
typedef struct {
    uint16_t status;               /* device status (RDY, BUSY, IO) */
    uint16_t device_type;          /* 0=unused, 1=MTU, 2=PRT, 3=CRD, 4=PTP */
    uint32_t current_block;        /* current block/record number */
    uint32_t bytes_processed;
    uint32_t cards_read;
    uint32_t lines_printed;
    /* Line Printer Specific Fields */
    uint32_t line_buffer_length;   /* Current line buffer length */
    uint8_t  line_spacing;         /* 1, 2, or 3 lines */
    uint8_t  current_channel;      /* VFU channel for skip command */
    uint8_t  sense_code;           /* Current error/sense code */
    uint8_t  character_set_id;     /* Active character set ID */
    uint32_t error_count;          /* Printer error count */
    uint8_t  character_set[256];   /* Character set mapping table */
    /* File Output Management */
    FILE*   output_file;           /* File pointer for output redirection */
    char    output_filename[64];   /* Filename for output redirection */
    FILE*   input_file;            /* Card deck read by the card reader (optional) */
    char    input_filename[64];    /* Filename of the card deck */
} gpc_peripheral_t;

#define GPC_DEV_MAX 8

/* Store Memory Link Controller (SMLCC) — manages store cache and coherency */
typedef struct {
    uint16_t status;
    uint16_t control;
    uint32_t cache_hits;
    uint32_t cache_misses;
} smlcc_state_t;

/* Network Processing Subsystem (NPS) — handles network packet I/O */
typedef struct {
    uint16_t status;
    uint16_t control;
    uint32_t packets_sent;
    uint32_t packets_received;
} nps_state_t;

/* TLB entry — one 4 KB page, tagged by virtual page number.
 *
 * The entry caches the *check result* for its segment, so it also carries the
 * per-class ring levels the translation was validated against. A hit
 * re-runs those checks against the cached levels: a 4 KB page can sit partly
 * beyond a segment limit, and a less privileged ring must not be admitted by
 * an entry filled for a more privileged one. Any descriptor change goes
 * through lst_install(), which flushes the TLB. */
typedef struct {
    uint32_t virt_page;
    uint32_t phys_page;
    uint32_t limit;      /* segment limit this entry was filled under */
    uint8_t  read_acr;
    uint8_t  write_acr;
    uint8_t  exec_acr;
    bool     valid;
    bool     dirty;
    bool     accessed;
} tlb_entry_t;

typedef struct {
    bool fault_injection_enabled;
    fault_type_t active_fault;
    uint32_t fault_address_target;
    uint32_t total_accesses;
    uint32_t bank_collisions;
    uint32_t sec_errors_corrected;
    uint32_t ded_fatal_errors;
    uint32_t last_bank;
    uint32_t total_beats_elapsed;
} fault_sim_t;

typedef struct {
    uint64_t total_instructions;
    double simulated_runtime_ms;
} perf_t;

/* --- Image store block 0, sub-block 0x60: the OCP control block -------------
 *
 * The image store is an OPERAND FORM, not a memory region (PSD 9.1), so its
 * registers are reached by number: block 0 / sub-block 0x60 / register nn is the
 * address 0x0000_60_nn.  Those addresses are EMAS's own -- chop22bs.imp:119-190
 * builds a table of them annotated
 *
 *     !* ordered:- LSTL,LSTB,PSTL,PSTB,HKEYS,HOOTER,SIR,
 *     !* CLOCK X,Y,Z,HBIT,SLAVES,INH REPS,INH PHOTO,IT INT,IRATE,TSLICE
 *
 * and PSD 2.5.1 sheet 28 gives the same map, headed "the preferred values which
 * should be used on new designs of OCP ... intended to correspond to the values
 * used on 2950, 2960 and 2970".  EMAS's OCP-type list is chop22bs.imp:139
 * `OCP NAME(1:4)=X'2950',X'2956',X'2966',X'2988'`, and dboot22s.asm branches on
 * exactly these addresses (`&P2P3SIR EQU X'600A'`, `&SPSTBA EQU X'6003'`), so
 * this is the P2/P3 OCP -- which is the shape this emulator models.
 *
 * Registers 0x00-0x03 are NOT held here: they ARE the segment table base
 * registers, and a write to them loads STB0/STB1 for the running process.  PSD
 * 9.1 names that operation explicitly -- "Load PSTB" -- and the function that
 * performs it, mem_stbr_load(), already existed.  See cpu_ocp_block_write(). */
typedef struct {
    /* Indexed by register number, so the map cannot drift: OCP_HAS() is the sheet's
     * "0x00-0x24 defined" and everything above is "Not defined".  Access is per
     * register in the table below, not a single class for the block. */
    uint32_t reg[0x25];
} ocp_block_t;

/* Sheet 28's access column, transcribed.  Three classes are needed and the block has
 * all three: read only (the hand switches are an input), write only (several control
 * and cause registers are strobes, not state), and read/write. */
#define IMG_RDONLY  0   /* reading permitted, writing is "write to read only"  */
#define IMG_WONLY   1   /* writing permitted, reading is a program error       */
#define IMG_RW      2   /* both                                            */
#define IMG_RESV    3   /* "Reserved" on sheet 28: does not exist           */
#define IMG_UNDEF   4   /* 0x25-0xFF "Not defined" on sheet 28              */

/* Image store block 0, sub-block 0x40 -- the P4/SCU control block.
 *
 * Where a P2/P3 machine keeps its OCP registers in sub-block 0x60, a P4 machine
 * keeps the SAME registers in sub-block 0x40, at different line numbers.  Nothing in
 * the vendored sheets covers it -- sheet 28 is the 0x60 block and sheet 30 is block
 * 2 -- so this map is from the EMAS source, and every entry has either two
 * independent sources or one explicit annotation:
 *
 *   line 0x12  SAC interrupt trunk flags   dboot22s.asm:169 `&P4SACINT EQU X'4012'`
 *                                             chop22bs.imp ISAS P4 row
 *   line 0x13  hooter control               chop22bs.imp ISAS index 5
 *   line 0x14  system interrupt register    dboot22s.asm:159 `&P4SIR EQU X'4014'`
 *                                             chop22bs.imp ISAS index 6
 *   line 0x29  PST base                     dboot22s.asm:168 `&P4PSTBA EQU X'4029'`
 *                                             chop22bs.imp ISAS index 3
 *   line 0x2A  LST base                     chop22bs.imp ISAS index 1
 *   line 0x2B  PST limit                    chop22bs.imp ISAS index 2
 *   line 0x2C  LST limit                    chop22bs.imp ISAS index 0
 *
 * (chop22bs.imp:180 annotates the row "ordered as LST LIMIT, LST BASE, PST LIMIT,
 * PST BASE, HKEYS, HOOTER, SIR, ...", and :156-158 defines LSTL OFFSET=0,
 * LSTB=1, HK=4 -- so the indices above are that ordering.)
 *
 * WHICH ONE APPLIES is decided by image store line 16.  dboot22s.asm:90 reads it as
 * a machine discriminator outright:
 *
 *     CPB &P4SACINT    * P4?
 *     JNE NP4          * ->NO
 *
 * so on a P2/P3 machine X'4012' must read as zero and the branch falls through.
 * It is therefore modelled as a plain readable register defaulting to zero, which
 * makes the P2/P3 path -- the one this emulator implements -- behave correctly and
 * says nothing false about P4.
 *
 * The four segment table base registers are the important part: "Load PSTB" (9.1)
 * is X'4029' on a P4 and X'6003' on a P2/P3, so the same operation lives in two
 * places and both are implemented. */

/* Image store block 0, line 16 -- processor characteristics.
 *
 * PSD 2.5.1 sheet 27 gives the field layout and EMAS branches on two of them in
 * its first few instructions after IPL, which fixes both the layout and a
 * sensible default.  dboot22s.asm:200-241:
 *
 *     LSS.G &OCPTYPE      * TYPE/VARIANT        (&OCPTYPE EQU 16)
 *     USH -16
 *     AND X'FF'           * SCU based system ?  JZ NOTS
 *     ...
 *     LSS.G &OCPTYPE      * SET OCP PROPERTIES TABLE
 *     AND X'FF'
 *     USH -4
 *     UCP 4               * P4?                 JE P4
 *
 * so bits 16-23 non-zero takes the P4/SCU path, and bits 4-7 equal to 4 also
 * takes it.  Everything else takes the P2/P3 path, which is the one whose
 * register block is 0x60xx above.  The default below therefore clears bits
 * 16-23 and bit 4, so a booted image takes the P2/P3 branch -- the branch whose
 * register addresses this emulator implements. */
/* PSD 2.5.1 numbers bits from the MOST significant end, so sheet 27's "bits 24-31 processor
 * type" is the LOW byte of the word EMAS reads with `LSS.G 16; AND X'FF'`, and its "bits 8-15
 * infrastructure" is `USH -16; AND X'FF'` (dboot22s: "SCU based system?").  These shifts were
 * once written as if bit 0 were the least significant, which put the processor type in the
 * top byte and made EMAS read the "module" byte as the type. */
#define IMGLINE_MODULE_SHIFT        24   /* bits 0-7   module / variant      */
#define IMGLINE_INFRA_SHIFT         16   /* bits 8-15  infrastructure: 00 = SMAC/SAC */
#define IMGLINE_INFRA_MASK      0xFF    /* bits 8-15: infrastructure type */
#define IMGLINE_AML_SHIFT           8    /* bits 16-23 architectural modification level */
#define IMGLINE_PROCESSOR_SHIFT     0    /* bits 24-31 processor type        */

/* --- Image store block 0, sub-block 0x63: multiprocessor communication -------
 *
 * PSD 2.5.1 sheet 29, OCR'd from PSD_2_5_1.pdf p29 ("Issue 6/0"), headed "Block 0,
 * Sub-block 63 -- used by 2950, 2956, 2960 for multiprocessor communication":
 *
 *     6300  Null                      R
 *     6301  System Error Parameter    R   note 4
 *     6302  System Error Interrupt    R   note 4
 *     6303  Multiprocessor interrupt R   note 4
 *
 * note 4: "These locations are not used by 2950 or 2956."  EMAS's OCP list is
 * chop22bs.imp:139 `OCP NAME(1:4)=X'2950',X'2956',X'2966',X'2988'`, so this is
 * the 2966/2988 half of the family and the note is consistent.
 *
 * EMAS reads 6303 to acknowledge a pending multiprocessor interrupt:
 * supervisor/sup29gs.imp:1384 `*LSS_(X'6303')  ! CLEAR & DISCARD`.  That is
 * read-and-clear in effect, which the access column "R" does not express, so it
 * is implemented as read-and-clear and the discrepancy is noted here. */
typedef struct {
    uint32_t null;              /* 6300 */
    uint32_t sys_err_param;     /* 6301 */
    uint32_t sys_err_int;       /* 6302 */
    uint32_t mp_interrupt;      /* 6303, read and clear */
} img_sub63_t;

/* --- Image store BLOCK 2: the SAC and trunk registers ----------------------
 *
 * PSD 2.5.1 sheet 30, §3.5.2, OCR'd from PSD_2_5_1.pdf p30, headed "Block 2 --
 * (Only SAC and Trunk register addresses range defined)".  Addresses are written
 * `40PTRRXX` for a trunk and `44PXRXXX` for its SAC, with "P = Port number,
 * T = Trunk number, X = Reserved", so in C bits:
 *
 *     bits 31-28  4        block 2 (PSD 3.3.3 bits 0-2 = C bits 29-31)
 *     bit  26     4 for the SAC form, 0 for the trunk form
 *     bits 23-20  P        port number
 *     bits 19-16  T        trunk number
 *     bits 11-8   RR       register number
 *     bits 7-0    X        reserved
 *
 * EMAS computes exactly that: grope22s.imp:1222-1228
 * `TRUNKADDR = GPC DEST | (PT<<16)` with `PT = PORT<<20 ! TRUNK<<16`, and
 * grope22s.imp:1141 `GPC DEST = X'40000800'`.
 *
 * The register map, and the three of them EMAS demonstrably uses:
 *
 *     40PT00XX  Address             0-3 reserved (byte lines); 6-31 Real Word Address
 *     40PT08XX  Control             30-31 CFA 0-1;  read and clear, or write
 *     40PT09XX  Function            28-31 FFB0-3;  READ ONLY
 *     40PT0CXX  System Status       read and clear
 *     40PT0DXX  Diagnostic Status   read or write
 *     40PT0EXX  Image Store Diagnose  0-31 data for diagnostic mode
 *     44PX00XX  Peripheral Interrupt Trunk Flags   0-15 'Normal'
 *     44PX01XX  External incident Interrupt Trunk Flags  0-15      [see below]
 *     44PX02XX  System Interrupt Trunk Flags   0-15 'Immediate action', 31 SAC detected
 *     44PX04XX  Status TRUNK
 *
 * 44PX01XX is the one entry here whose ADDRESS is not a direct reading.  This sheet
 * is a scan with no text layer, so it was OCR'd (pdftoppm at 400 and 600 dpi,
 * tesseract psm 4/6/11); the surrounding rows come through cleanly and this one does
 * not -- every attempt renders it as `ssPKoxx` or `sspxoixx`.  Its CONTENTS are read
 * cleanly ("External Interrupt 0-15 'External incident' Trunk Flags"), so the row
 * exists; only its address is illegible.
 *
 * Two independent things support 0x01.  The prefix matches the other 44PX rows and 01
 * is the only value fitting the gap between 00 and 02.  And EMAS names the address
 * outright: chop22bs.imp:178 and :184, in the ISAS table for P1-P4, list
 * `X'44004000', X'44004100', X'44004200'` -- three consecutive 44PX registers 00, 01
 * and 02, which under this parse are the peripheral, external-incident and system
 * interrupt trunk flags.  So 0x01 is corroborated by EMAS even though the sheet's own
 * address cell is unreadable.  If the sheet is ever read properly, this is the line
 * to check.

 * The starred note on 40PT08XX reads "Read and clear checks are enforced on this
 * register for the sake of additional protection", with "Bits 30-31 are not
 * actually reset on a Read" -- so the CFA field survives a read and only the rest
 * clears.  Both are implemented.
 *
 * EMAS's three uses, which are the cross-check that the map above is right:
 *   chop22bs.imp:2322-2325  write 3 to 40PT0800     ! send channel flag
 *   chop22bs.imp:2336-2338  write X'400' to 40PT0D00 ! set direct control mode (bit 21)
 *   chop22bs.imp:2342-2346  write X'C0000E80' to 40PT0E00, read it back for a
 *                            controller type code in the top byte
 *
 * IMPORTANT: §3.3.3 says of the non-block-0 case "the remaining bits are
 * interpreted according to the block number", so bits 16-28 of a block-2 address
 * carry the port and trunk and are NOT "reserved, must be zero" the way they are
 * in block 0.  Applying block 0's reserved-bits test here would reject every
 * block-2 address. */
/* PSD 3.3.3 Image Store bit layout (PSD bit n is C bit 31-n):
 * Block: bits 29-31, Reserved: bits 16-28, Subblock: bits 8-15, Line: bits 0-7 */
#ifndef IMG_BLOCK
#define IMG_BLOCK(n)         (((uint32_t)(n) >> 29) & 0x7u)
#define IMG_RESERVED(n)      (((uint32_t)(n) >> 16) & 0x1FFFu)
#define IMG_SUBBLOCK(n)      (((uint32_t)(n) >> 8)  & 0xFFu)
#define IMG_LINE(n)          ((uint32_t)(n) & 0xFFu)
#endif

/* Bit NUMBER and bit MASK, kept as two names because conflating them is a real
 * hazard: `n & IMGB2_SAC_BIT` with the number 26 silently tests bits 1, 3 and 4,
 * which for a block-2 address are all clear, so every SAC register quietly fell
 * through to the trunk path and reported "no such location". */
#define IMGB2_SAC_BITNUM   26u         /* bit 26: set selects the 44.. SAC form */
#define IMGB2_SAC_MASK     (1u << IMGB2_SAC_BITNUM)
#define IMGB2_PORT_SHIFT   20
#define IMGB2_TRUNK_SHIFT  16
#define IMGB2_REG_SHIFT    8
#define IMGB2_PORTS        16u         /* P is bits 23-20 */
#define IMGB2_TRUNKS       16u         /* T is bits 19-16 */

typedef struct {
    uint32_t address;      /* 40PT00XX */
    uint32_t control;      /* 40PT08XX, 30-31 CFA */
    uint32_t function;     /* 40PT09XX, read only */
    uint32_t sys_status;   /* 40PT0CXX, read and clear */
    uint32_t diag_status;  /* 40PT0DXX */
    uint32_t diag_data;    /* 40PT0EXXX */
} img_b2_trunk_t;

typedef struct {
    uint32_t periph_int;   /* 44PX00XX */
    uint32_t ext_int;      /* 44PX01XX */
    uint32_t sys_int;      /* 44PX02XX */
    uint32_t status;       /* 44PX04XX */
} img_b2_sac_t;

#define MAX_OCPS 2
struct system_s {
    /* One cpu_state_t per OCP.  `cpu` is the OCP now executing (cpus[cur_ocp]); every instruction handler reads and
     * writes through it, so switching OCP is one pointer assignment (system_select_ocp).  Only OCP 0 exists today. */
    cpu_state_t cpus[MAX_OCPS];
    cpu_state_t *cpu;
    unsigned    cur_ocp;
    unsigned    num_ocps;
    unsigned    ocps_configured;      /* [machine] ocps = n (default 1): OCPs the SMAC config register reports and remote IPL can start */
    unsigned    ocps_running;         /* OCPs started so far (OCP 0 from power-on, OCP 1 by remote IPL) */
    /* Image store block 0 line 16, block 0 sub-block 0x60, sub-block 0x63, and
     * block 2.  See ocp_block_t, img_sub63_t, img_b2_trunk_t, img_b2_sac_t. */
    uint32_t    ocp_characteristics;
    uint32_t    num_smacs;            /* configured SMAC count (default 16) */
    ocp_block_t ocp;
    img_sub63_t img63;
    img_b2_trunk_t img_b2[IMGB2_PORTS][IMGB2_TRUNKS];
    img_b2_sac_t   img_b2_sac[IMGB2_PORTS];
    uint32_t       smac_reg[16][8];   /* P4 SMAC internal registers (image store 4C00xxxx | smac<<20) */
    smac_state_t smac;
    struct TapeControllerState *tape_controller;
    gpc_state_t gpc;
    gpc_peripheral_t gpc_dev[GPC_DEV_MAX]; /* Slow devices on GPC */
    dcu2_state_t dcu2;
    smlcc_state_t smlcc;
    nps_state_t nps;
    bus_state_t bus;
    device_layout_t device_layout;
    scheduler_event_t *event_queue;
    uint32_t grope_registered_count;
    uint64_t master_beats;
    /* From the configuration file (grope.c); zero or empty where it says nothing. */
    struct {
        char     clock[32];                              /* [machine] clock = YYYY-MM-DD HH:MM:SS */
        int      ocp_port;                               /* [machine] ocp_port, plus 1 */
        bool     has_auto_sload;
        uint32_t auto_sload;                             /* [machine] auto_sload */
        char     oper_input[VME_DEVICE_CONFIG_PATH_MAX]; /* operator terminal: input = a file, or stdin */
        uint64_t oper_after;                             /* operator terminal: input_after = beats */
    } config;
    uint64_t rtc_fixed_us;   /* non-zero: RRTC reads this many microseconds since 1 Jan 1900 instead of the host clock (tests) */
    uint8_t *main_store;
    uint64_t *main_store_64;
    size_t legacy_ram_size;
    size_t max_memory_size;
    tlb_entry_t tlb[TLB_ENTRIES];
    uint64_t tlb_hits;
    uint64_t tlb_misses;
    fault_sim_t fault_sim;
    perf_t perf;
    vm_control_block_t vm_table[MAX_VM_TABLE];  /* Static 16-slot VM tracking frame array */
    uint32_t current_vm_index;                   /* Currently executing VM slot index */
    uint64_t clock_counter;
    uint64_t clock_load;
    bool     clock_enabled;
};

typedef struct system_s system_t;

extern system_t *g_system;

/* ============================================================================
 *  SUBSYSTEM API
 * ============================================================================ */

/* CPU/OCP */
void cpu_init(system_t *sys);
void system_select_ocp(system_t *sys, unsigned n);
void system_step(system_t *sys);              /* one instruction on the OCP whose slice it is */
void mem_select_ocp(unsigned n);              /* per-OCP slave descriptor cache */
void cpu_step(system_t *sys);
void cpu_build_opcode_matrix(system_t *sys);
void cpu_raise_interrupt(system_t *sys, uint8_t priority);
/* A class-4 peripheral interrupt naming one SAC trunk (parameter = port<<20,
 * flag = 0x80000000>>trunk).  See the definition in cpu.c. */
void cpu_raise_peripheral_irq(system_t *sys, uint32_t port, uint32_t trunk);
/* The device configured on a stream, as its eight property bytes (two words); false if none. */
bool cpu_stream_properties(const system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm, uint32_t *p0, uint32_t *p1);
void cpu_arbitrate_interrupts(system_t *sys);
void cpu_raise_trap(system_t *sys, uint8_t vector_offset, uint32_t fault_addr);
void cpu_push_trap_frame(system_t *sys, uint8_t vector_offset, uint32_t fault_addr);
void cpu_dispatch_vector(system_t *sys, uint8_t vector_offset);
uint32_t cpu_get_pc(system_t *sys);
void cpu_set_pc(system_t *sys, uint32_t pc);
/* PSD 9.3 bootstrap, post-transfer half: load image store block 0 lines 0-15
 * from real words 32-47 and LSTB/PSTB from words 48-51, leaving PC as the
 * image set it.  The caller supplies the transfer into real address 0. */
void cpu_bootstrap_psd_93(system_t *sys);

/* PSD 5.3.6 / Figure 4: dump the CPU state into words 0-15 of segment (SSN+1),
 * plus the erring instruction's address in word 16 when there is one.  This is
 * the counterpart Activate (9.2) unloads, and the format the stack-switching
 * interrupt is specified to write.  The value returned is meaningless; a
 * location that will not translate is skipped rather than trapping. */
void cpu_dump_process_state(system_t *sys, uint32_t erring_pc, bool have_erring);
/* PSD 5.3.4-5.3.6 interrupt steering.  `int_class` is INT_CLASS_*; `parameter`
 * is the class's interrupt parameter (5.3.4 Figure 3 steps 6/19) and `erring_pc`
 * is the faulting instruction address stored for a program error (class 7, step
 * 20).  Returns true when the class's IST entry was present and the interrupt
 * was taken through it; false when there is no entry, in which case the caller
 * keeps its own fallback (the tree's trap frame / vector table).  A zero PC word
 * in the entry is what "no entry" means, exactly as a zero vector is absent in
 * cpu_dispatch_vector(). */
bool cpu_take_interrupt_psd_53(system_t *sys, uint8_t int_class,
                               uint32_t parameter, uint32_t erring_pc);
/* True when the IST entry for `int_class` is present (its PC word is non-zero). */
bool cpu_ist_entry_present(const system_t *sys, uint8_t int_class);
const char *cpu_int_class_name(uint8_t int_class);
uint8_t cpu_get_acr(system_t *sys);
/* ACS is also a PSR field: 0 invalid, 1 = 32 bits, 2 = 64, 3 = 128 (PSD 3.1.9). */
uint8_t cpu_get_acs(system_t *sys);
void cpu_set_acs(system_t *sys, uint8_t acs);
/* The accumulator size in BYTES, derived from the PSR's ACS field.  PSD 3.1.9
 * gives 0 = invalid, 1 = 32 bits, 2 = 64, 3 = 128. */
uint32_t cpu_acc_size_bytes(system_t *sys);
void cpu_set_acr(system_t *sys, uint8_t ring);
/* Hardware privilege threshold for an opcode in the decode matrix: the
 * highest ring permitted to execute it. Privileged opcodes return
 * ACR_RING_KERNEL. Consulted by the decode stage before any micro-op runs. */
uint8_t cpu_opcode_required_ring(uint8_t opcode, uint8_t format_q);
/* Privileged-opcode helper: true for opcodes whose required ring is below the
 * user threshold. This is the public predicate callers should use instead of
 * comparing the ring threshold directly. */
bool cpu_opcode_is_privileged(uint8_t opcode, uint8_t format_q);
/* Two-stage decode helpers. cpu_probe_instruction() resolves a word to a
 * handler without executing it and reports the variant name, which is how an
 * unimplemented opcode is distinguished from a legal one. cpu_opcode_audit()
 * counts resolvable opcodes and returns the unresolved total. */
bool cpu_probe_instruction(system_t *sys, uint32_t insn, const char **name);
/* What the decoder itself derives from a word -- card code, format class and
 * instruction length -- computed by the same code path cpu_step uses.  A
 * conformance test must ask the emulator this rather than re-deriving it from
 * the word's bits: a test that recomputes the answers cannot fail when the
 * decoder is wrong. */
typedef struct {
    uint8_t  card_code;    /* printed function code, low bit always 0 */
    uint8_t  format;       /* 0 unassigned, 1 primary, 2 secondary, 3 tertiary */
    uint8_t  length;       /* 2 or 4 bytes, as cpu_step would advance */
    bool     resolved;     /* a handler exists for this code and form */
    bool     is_extension; /* a borrowed extension code (k = 3, k" = 1) */
    uint8_t  ext_index;    /* extension slot, when is_extension */
} cpu_decode_t;
void cpu_decode_word(system_t *sys, uint32_t insn, cpu_decode_t *out);
uint32_t cpu_opcode_audit(uint32_t *out_unresolved, uint32_t *out_shared);
/* True if the leading byte can be a real SFL function code. The code is 7
 * bits with bit 0 always 0, so every card opcode is even; false means the
 * word is not an SFL instruction (or is an emulator extension). */
bool cpu_opcode_is_sfl(uint8_t opcode);
/* Build the instruction word for an emulator extension: the given (possibly
 * borrowed) function code carrying the unassigned operand form k = 3, k" = 1. */
uint32_t cpu_extension_word(uint8_t ext_code, uint16_t n, uint8_t kprime);
/* True if the opcode is one of the two function codes the card gives more
 * than one instruction (0x18 PRCL/DIAG, 0xB8 FIX/MV). */
bool cpu_opcode_is_shared(uint8_t opcode);

/* ============================================================================
 *  OPERAND-ADDRESS DECODE
 * ============================================================================
 * The k/k'/k" fields select the operand address form (Order Code 1.8,
 * PSD 2.5.1 §6.3.2).  The decoder returns the form and the effective
 * address. */

/* Decode the operand address form.  Returns the form and the effective
 * address.  The caller must provide the instruction word and the
 * extracted k, k', k" fields. */
addr_form_t cpu_decode_operand(system_t *sys, uint32_t insn,
                               uint8_t kprime, uint8_t kdouble,
                               uint32_t *out_addr);

/* Memory/MMU */
void mem_init(system_t *sys);
void mem_reinit(system_t *sys);
void mem_shutdown(system_t *sys);
uint8_t mem_read8(system_t *sys, uint32_t addr);
uint8_t mem_read8_acr(system_t *sys, uint32_t addr, uint8_t acr);
void mem_write8(system_t *sys, uint32_t addr, uint8_t val);
void mem_write8_acr(system_t *sys, uint32_t addr, uint8_t val, uint8_t acr);
uint32_t mem_read32(system_t *sys, uint32_t addr);
uint32_t mem_read32_acr(system_t *sys, uint32_t addr, uint8_t acr);
void mem_write32(system_t *sys, uint32_t addr, uint32_t val);
void mem_write32_acr(system_t *sys, uint32_t addr, uint32_t val, uint8_t acr);

/* Physical store accessors — no MMU, no permission check, no trap.
 * Used by the synthetic host-side initial-load path and selected host channel/
 * DMA helpers that address the store physically. Out-of-range accesses drop. */
uint8_t mem_read8_phys(system_t *sys, uint32_t paddr);
void mem_write8_phys(system_t *sys, uint32_t paddr, uint8_t val);
uint32_t mem_read32_phys(system_t *sys, uint32_t paddr);
void mem_write32_phys(system_t *sys, uint32_t paddr, uint32_t val);
void mem_write32_xlated(system_t *sys, uint32_t phys, uint32_t val);

/* Instruction fetch — translates with MEM_ACCESS_EXEC. Returns false (and
 * takes the appropriate trap) if the instruction word cannot be fetched, so
 * the caller must not retire a faulting instruction. */
bool mem_fetch32(system_t *sys, uint32_t vaddr, uint32_t *out_word);

/* MMU. Returns the physical address, or ~0u on fault. mmu_translate_* raise
 * the hardware trap; mmu_translate_quiet() reports the fault to the caller
 * only, which is what a channel or DMA engine needs (it sets an error bit in
 * the PCSW, it does not vector to the OCP). */
uint32_t mmu_translate(system_t *sys, uint32_t vaddr);
uint32_t mmu_translate_acr(system_t *sys, uint32_t vaddr, uint8_t acr);
uint32_t mmu_translate_access(system_t *sys, uint32_t vaddr, uint8_t acr, mem_access_t access);
uint32_t mmu_translate_check(system_t *sys, uint32_t vaddr);
uint32_t mmu_translate_quiet(system_t *sys, uint32_t vaddr, uint8_t acr, mem_access_t access);
/* MTU/MMIO register map. The Magnetic Tape Unit window lives at
 * MMIO_MTU_BASE (0x1C0) for MMIO_REGS_SIZE bytes. Registers are 32-bit
 * word-aligned. The window is shared with the GPC peripheral state in the
 * current release, so the MMIO dispatch routes the MTU window to the
 * mtu_mmio_read/mtu_mmio_write helpers in peripherals.c rather than to
 * gpc_dev[0].status only. */
#define MTU_REG_STATUS   0x00  /* R: device status (READY/BOT/EOT/FILEMARK/ERROR/WRITE_PROT/BUSY) */
#define MTU_REG_DRIVE    0x04  /* R/W: selected drive number (0..RAW_TAPE_DRIVE_COUNT-1) */
#define MTU_REG_MOUNT    0x08  /* W: mount an image. The written value is a host path index
                               * into the configured device list; 0 = no-op, -1 = unmount.
                               * The host resolves the path from the device layout. */
#define MTU_REG_SENSE    0x0C  /* R: last sense / residual (drive status low word) */
#define MTU_REG_CMD      0x10  /* W: command register; written command is executed immediately.
                               * Values are the MTU_CMD_* selectors. The write also accepts the
                               * MTU_CONFIG_* aliases used by the channel path. */
#define MTU_REG_CMD_ARG  0x14  /* W: auxiliary argument for the next CMD write.
                               *
                               * For read commands (READ_FORWARD, READ_BACKWARD) the stashed
                               * value is the real address of the guest buffer into which the
                               * record data is DMA'd. If never written before a read command,
                               * the controller uses a default buffer address.
                               *
                               * For write commands (WRITE) the stashed value is the record
                               * length; the source address is taken from the same register
                               * (left over from a prior write) or a default.
                               *
                               * For commands that carry no address/length (REWIND, FSB, BSB,
                               * FSF, BSF, WRITE_MARK, ERASE_GAP, REWIND_UNLOAD, NOP) the
                               * register is ignored and retains its last value.
                               *
                               * The read DMA writes the record bytewise into the guest store
                               * at the stashed address; the record length is whatever the tape
                               * delivers and may be smaller than the buffer. The guest must
                               * ensure the buffer is large enough or the transfer is abandoned
                               * (STATUS gains ERROR). The controller does not bounds-check the
                               * guest buffer against the store size. */
#define MTU_REG_FIRMWARE 0x18  /* R: firmware/revision id (constant 0x2900 in this release) */

uint32_t mtu_mmio_read(system_t *sys, uint32_t offset);
void     mtu_mmio_write(system_t *sys, uint32_t offset, uint32_t val);

uint32_t mmio_read32(system_t *sys, uint32_t offset);
void mmio_write32(system_t *sys, uint32_t offset, uint32_t val);
void tlb_flush(system_t *sys);
void tlb_stats(system_t *sys, uint64_t *hits, uint64_t *misses);
bool lst_install(system_t *sys, int vmid, uint32_t segment, uint32_t base_addr,
                 uint32_t limit, uint8_t read_acr, uint8_t write_acr, uint8_t exec_acr);
bool lst_read(system_t *sys, int vmid, uint32_t segment, segment_descriptor_t *out);
/* Point a VM slot's pair of segment table base registers at a table and admit
 * every segment number.  PSD 2.5.1 4.1.2. */
void mem_stbr_init(system_t *sys, int vmid, uint32_t table_base);
/* THE IMAGE STORE, as a reserved physical window.
 *
 * PSD 2.5.1 3.2.1 calls SSR one of the "'Invisible' registers" and gives it as "1
 * image store word", access class 3, "Read/write, write privilege as for PSR", set
 * "by image store command if privileged".  It gives NO ADDRESS, and it does not need
 * one: **the image store is an OPERAND FORM, not a memory region.**  PSD 9.1 --
 *
 *     "Other privileged operations will be performed by using the instructions Load
 *      (8.1.3.6) or Store (8.1.3.7.) with appropriate IMAGE STORE OPERAND ADDRESSES
 *      and, in the latter case operands in ACC."
 *
 * -- which is why vme.h's own annotation on `ADDR_IS` reads "(IS N) -- image store",
 * and why a previous note here saying ADDR_IS was "an indirect store through a
 * descriptor" was WRONG and has been removed.
 *
 * CONSEQUENCE FOR THE EMULATOR, and it is the whole design question: there is no
 * physical window to invent, no address to collide with main store, and no LST entry
 * to admit.  Load/Store with the image-store operand form selects a word in the image
 * store by NUMBER, and PSD 3.2's list gives the set -- SSR, PSR, LSTB (2 words),
 * PSTB (2 words), IT, IC, RTCZ, SSN -- with the word count beside each.
 *
 * The EMAS sources agree and show the selector in use: `*LSS_(3)` and `*ST_(3)`
 * with the comments "PICK UP SSR" and "IC INTS MASKED IN SSR" (emas3/director/old/
 * b01conn.imp, b02direct.imp, c04xop.imp; emas2/chopsupe/chop22bs.imp).  The `3` is
 * an image-store register code, not a displacement.
 *
 * PSD 9.1, read further, gives the GATING, and it is not the ring:
 *
 *     "These operations are privileged in the sense that they require appropriate
 *      settings of PRIV, ISR and DGW (see section 3.3.2) to access the image store
 *      locations concerned."
 *
 * ISR and DGW are **SSR bits 8 and 7** -- "Image store read" and "Diagnostic
 * write" -- so access to an image-store operand is permitted by PSR's PRIV *together
 * with* an SSR bit the kernel sets.  That is a strictly finer rule than the
 * ring-only check `cpu_set_ssr()` applies to writing SSR itself ("write privilege as
 * for PSR", which does govern SSR's own word), and the two must not be conflated:
 * one is "may I rewrite the status register", the other is "may I read or write
 * through an image-store operand".
 *
 * PSD 9.1 also lists what the mechanism is FOR, which is the operation set an
 * executive needs: fire/record I/O interrupt state, initial load, set or read SMAC
 * and SAC registers, communicate with linked processors, clear slave stores, **load
 * PSTB**, set and clear the real-time clock.  "Load PSTB" is precisely what this
 * tree's `mem_stbr_load()` already does, so that entry needs no new work.
 *
 * WHAT IS STILL MISSING is the ENCODING of the register code.  PSD 8.1.3.6/3.7 (the
 * Load and Store sheets, p91) give only their effects -- "The operand is loaded to
 * ACC.  OV is cleared" -- and enumerate no operand forms at all, so the image-store
 * form is not documented there.  It comes from the Order Code's operand-form section
 * (fig 5, the `k`/`k'`/`k"` selector), which is where this file's `ADDR_IS` came
 * from in the first place.  And whether EMAS's `*LSS_(3)` means "register 3" or "word
 * index 3" is still open: `LDCODE(0:7)=LSS,LD,LLN,LXN,0,LCT,0,LB` numbers the
 * VISIBLE registers ACCR=0..BREG=7 in one code space, while the dump reader uses
 * another in which 3 is SSR.  Those are two spaces and only one of them is the image
 * store's.
 *
 * IT IS NOT AT 0x48/0x50, which is the trap this replaced.  Those offsets come from
 * `emas3/eutils/photo4cs.imp`, a CORE-DUMP READER: "REGISTER(1) = INTEGER(START ADDR
 * + X'48') ! PSR".  That is an offset within a photographic image of the registers,
 * which is what a dump reader must know -- not a runtime physical address.  Taken as
 * one it would alias ordinary main store, because segment 0 is identity-mapped and
 * `mem_read32_phys()` indexes `main_store[paddr]` directly: every program storing a
 * word at physical 0x48 would silently have written PSR.
 *
 * The window sits at the top of the physical space instead, AND is conditional at
 * runtime, because `legacy_ram` is configurable (grope.c reads it from
 * devices.conf, default 16 MB).  With a 4 GB store configured, 0xFFFE0000 is INSIDE
 * main store, so `image_store_valid()` refuses the window rather than shadowing real
 * memory.  A fixed address with no runtime guard would be the same aliasing bug at a
 * different address.
 */
/* NO PHYSICAL WINDOW EXISTS, AND NONE SHOULD.  This note replaces a long discussion
 * of two window candidates, both of which were rejected, and which was written
 * before the bit mapping below was corrected.
 *
 *   - at 0x48/0x50 (the photo4cs.imp dump offsets): REJECTED.  Segment 0 is
 *     identity-mapped and mem_read32_phys() indexes main_store[paddr] directly, so
 *     every program storing a word there would have had it reported back as PSR or
 *     SSR.  Silent, undiagnosable data loss.
 *   - at 0xFFFE0000 (above any conventional store): REJECTED, because `legacy_ram`
 *     is RUNTIME-configurable from devices.conf (grope.c reads it, and a 4 GB store
 *     reaches 0xFFFE0000), so the window's safety is not a compile-time fact.
 *
 * The rejection turned out to be the whole answer rather than a blocked decision.
 * The image store is an OPERAND FORM: PSD 3.3.3 gives a 32-bit address whose top
 * three bits are the BLOCK, and `mn.G N` / `mn.GB` supply it.  So the registers are
 * reached by number and need no address to collide with anything -- which is
 * exactly what the earlier note concluded it "might" be, in its second option, and
 * then declined to act on.
 *
 * The bug that made it look unreachable was a bit-order error: PSD numbers its bit
 * positions from the MOST significant end, and the decode had them mirrored, so
 * every correct register address was a program error and only line 0 was reachable.
 * Fixed; see IMG_BLOCK/IMG_SUBBLOCK/IMG_LINE in src/cpu.c.  Block 0 sub-block 0
 * (the CPU register file) and sub-block 0x60 (the OCP control block, whose first
 * four registers ARE the segment table base registers) are both implemented now.
 *
 * Still missing, and correctly faulting rather than faked: sub-block 0x63
 * (sheet 29, multiprocessor/interrupt) and block 2 (sheet 30, the SAC and trunk
 * peripheral registers, `40PTRRXX`). */


/* SSR -- PSD 2.5.1 3.2.1 sheet 19.  Its bit positions are SETTLED, not provisional:
 * PSD bit n is C bit (31 - n).
 *
 * PSD 2.3(d): "When a register or location has n bits, they are numbered 0 (leftmost
 * bit) to (n-1) (rightmost bit)."  That is the SAME rule this file already applies to
 * PSR (PSR_D = (1U << 19) for PSD bit 12) and that cpu.c's IMG_BLOCK/IMG_SUBBLOCK/
 * IMG_LINE apply to image-store addresses.  An earlier revision of this header used
 * (1U << n) directly, i.e. the MIRROR of the sheet, so DGW/ISR/ISO sat at 7/8/9
 * instead of 24/23/22.
 *
 * Map, PSD bit -> C bit: 0 II -> 31, 1 RAM -> 30, 4-5 PI -> 27-26, 6 EP -> 25,
 * 7 DGW -> 24, 8 ISR -> 23, 9 ISO -> 22, 12-15 EM -> 19-16, 20-31 interrupt mask ->
 * 11-0 (20 IC -> 11, 21 EP -> 10, 22 Extracode -> 9, 23 Out -> 8, 24 System call ->
 * 7, 25 Program error -> 6, 26 Interval timer -> 5, 27 Virtual store -> 4,
 * 28 Peripheral -> 3, 29 Multiprocessor -> 2, 30 External -> 1, 31 System error -> 0).
 *
 * WHY THE MIRROR WAS WRONG, from two independent pieces of real EMAS executive code
 * (not this project's transcriptions):
 *
 *   - b02direct.imp:1914-1916 (and :7240): `*LSS_(3)` "PICK UP SSR" ·
 *     `*OR_X'01800000'` "! DGW AND ISR" · `*ST_(3)`.  X'01800000' is C bits 23 and 24
 *     -- under PSD bit n = C bit 31-n those are PSD bit 8 (ISR) and PSD bit 7 (DGW),
 *     exactly the sheet.  An earlier note here misread that constant as "bits 27-28"
 *     and wrongly concluded the director disagreed with the sheet; it never did.
 *   - c05diag.imp: `R_SSR = R_SSR & X'7FFFF7FF'` "! REMOVE II BIT FROM SSR AND ALLOW
 *     IC INTERRUPTS".  X'7FFFF7FF' clears C bits 31 and 11, i.e. PSD bit 0 (II) and
 *     PSD bit 20 (interrupt mask: instruction counter).  The mask means exactly what
 *     its comment says, again only under the MSB-first reading.
 *
 * TWO FIELDS ARE LOAD-BEARING.  `cpu_image_store_write()` gates every privileged
 * image-store write on PRIV **and** ISR **and** DGW (PSD 9.1), and `op_supk` reads ISO
 * (PSD 8.3.3.10).  So a wrong position does not merely mislabel a field: it grants or
 * refuses access, or picks the wrong character set.
 *
 * (SFL.md:785's "the whole 16 bits are the mask" is about EMAS's initialisation value
 * only and moves neither gate bit.) */
#define SSR_PI_MASK     (0x3U << 26) /* processor identifier, PSD bits 4-5 */
#define SSR_II          (1U << 31)  /* abnormal termination, instruction incomplete */
#define SSR_RAM         (1U << 30)  /* real addressing mode, bypassing segment tables --
                                     * read by mmu_translate_impl(), which returns the
                                     * address unchanged when it is set (PSD 3.2.1, and
                                     * the switch PSD 9.3 makes the bootstrap's PC
                                     * depend on) */
#define SSR_EP          (1U << 25)  /* event pending */
#define SSR_DGW         (1U << 24)  /* diagnostic write -- permits image-store WRITES */
#define SSR_ISR         (1U << 23)  /* image store read -- permits image-store READS */
#define SSR_ISO         (1U << 22)  /* ISO numeric mode: zone 0011 (#3) vs 1111 (#F) */
#define SSR_EM_MASK     (0xFU << 16)/* emulation mode: 0001 = 1900 code, 0010 = System 4 */
#define SSR_IM_IC       (1U << 11)  /* interrupt mask: instruction counter */
#define SSR_IM_EP       (1U << 10)  /* interrupt mask: event pending */
#define SSR_IM_EXTRACODE (1U << 9)  /* interrupt mask: extracode */
#define SSR_IM_OUT      (1U << 8)   /* interrupt mask: out */
#define SSR_IM_SYSCALL  (1U << 7)   /* interrupt mask: system call */
#define SSR_IM_PROGERR  (1U << 6)   /* interrupt mask: program error */
#define SSR_IM_IT       (1U << 5)   /* interrupt mask: interval timer */
#define SSR_IM_VSTORE   (1U << 4)   /* interrupt mask: virtual store */
#define SSR_IM_PERIPH   (1U << 3)   /* interrupt mask: peripheral */
#define SSR_IM_MP       (1U << 2)   /* interrupt mask: multiprocessor */
#define SSR_IM_EXT      (1U << 1)   /* interrupt mask: external */
#define SSR_IM_SYSERR   (1U << 0)   /* interrupt mask: system error */

/* The image-store form: a privileged image store command supplies the two words of
 * the LSTB pair -- LSTB0 the segment limit as `segment << 18`, LSTB1 bits 4-28 the
 * table base (PSD 3.2.3; see STBR_LIMIT_SHIFT for the shifted limit).
 *
 * PSD 4.1.2 gives a process TWO registers, one for local segment numbers and one
 * for public, so the pair must be loadable independently -- EMAS loads X'000000D0'
 * into LSTB and X'000000E8' into PSTB (stboot1s.asm:41-44).  That is
 * mem_stbr_load_one(); mem_stbr_load() is the local-only shorthand. */
void mem_stbr_load_one(system_t *sys, int vmid, uint32_t stb0, uint32_t stb1,
                       bool is_public);
void mem_stbr_load(system_t *sys, int vmid, uint32_t lstb0, uint32_t lstb1);
bool mem_read_descriptor(system_t *sys, uint32_t paddr, segment_descriptor_t *out);
void mem_write_descriptor(system_t *sys, uint32_t paddr, const segment_descriptor_t *d);
/* The segment table entry codec, exposed so the test suite can round-trip
 * every field at its documented bit position. */
void lst_encode_for_test(uint8_t be[8], const segment_descriptor_t *d);
void lst_decode_for_test(segment_descriptor_t *d, const uint8_t be[8]);
/* The image store (Order Code fig 7 sheet 1.9; PSD 2.5.1 3.3.3, 3.4, 3.5.1, 9.1).
 *
 * `n` is the 32-bit image-store ADDRESS, not an offset.  PSD numbers its bit
 * positions from the MOST significant end -- PSD bit k is C bit 31-k -- so in C
 * terms: block is bits 29-31, bits 16-28 are reserved and must be zero, sub-block
 * is bits 8-15, and the register or line number is bits 0-7.  A block-0 CPU
 * register is therefore the BARE line number: PSR is 0x00000001, SSR 0x00000003.
 *
 * Implemented:
 *   - block 0, sub-block 0, lines 0-16  -- the CPU register file (sheet 27), with
 *     lines 12-15 the accumulator's four halves and line 16 the processor
 *     characteristics.  Reads need no permission ("Lines 0-16 can be read without
 *     access permission", 3.5.1).
 *   - block 0, sub-block 0x60          -- the OCP control block (sheet 28), 37
 *     registers with the sheet's own access classes -- read-only, WRITE-ONLY,
 *     read/write, "Reserved" and "Not defined" all appear -- whose registers
 *     0x00-0x03 ARE the segment table base registers, so a write there loads
 *     STB0/STB1 and PSTB0/PSTB1 for the running process.
 *   - block 0, sub-block 0x63          -- multiprocessor communication (sheet 29).
 *     6303 is read and clear, because EMAS acknowledges an interrupt by reading
 *     it (sup29gs.imp:1384).
 *   - block 2                          -- the SAC and trunk registers (sheet 30,
 *     §3.5.2), `40PTRRXX` and `44PXRXXX`.  Six trunk registers with the sheet's
 *     access classes: 09 read only, 08 and 0C read and clear, and bits 30-31
 *     surviving a read of 08.
 *
 * Reached by the operand forms, not by an address: `mn.G N` (k"=0, k'=2) takes the
 * location from the 18-bit literal and `mn.GB` (k'=3) from B.
 *
 * `mn.G N` reaches more than it looks: the block is the top three bits and the
 * sub-block is bits 8-15, so an 18-bit literal covers every block-0 sub-block below
 * 0x40 -- including the OCP control block at X'6000'.  Only block 2, whose addresses
 * are around X'40000000, needs `mn.GB`.
 *
 * The general-purpose loads L 60, LSS 62, LSD 64 and LB 7A, and the stores ST 48 and
 * STB 5A, all honour both forms.  They did not used to: only ST did, so every
 * image-store READ took a program error -- including `*LSS_(1)`, the commonest
 * image-store read in EMAS -- and all 64 of EMAS's `*STB_(` sites silently did
 * nothing.  Those five mnemonics are the complete set EMAS applies to an image-store
 * operand anywhere in 54 MB of source: `*ST_(` 969, `*LSS_(` 760, `*STB_(` 64,
 * `*LB_(` 52, `*L_(` 38.
 *
 * WHAT `_(` MEANS, settled from the historical IMP80 back end
 * (emas2/emas2/compilers/imp80/imp8004.imp), rather than inferred. `_` is only
 * the MNEMONIC TERMINATOR (BIP(1022), :1034);
 * the parenthesised suffix selects the operand form, and the grammar is `P(PRIMOP)`
 * in imp80ps04.txt.  Six alternatives map 1:1 onto the six `POP` cases at :3250-3393:
 *
 *     *ST_X'601D'      POP(2)      k'=0  k"=0    ordinary direct
 *     *ST_(X'601D')    POP(3)      k'=2  k"=0    I.S. location N
 *     *LSS_(3)         POP(3)      k'=2  k"=0    I.S. location 3
 *     *ST_(0+%B)       POP(6)      k'=3  k"=0    I.S. location B
 *     *ST_(%DR)        POP(5)      k'=2  k"=7    (DR)+B  -- NOT the image store
 *     *STB_(%DR+%TOS)  POP(4)      k'=1  k"=7    DR, modified -- not the image store
 *
 * So the parenthesised form IS the image store, and `k'=2` on the `k"=0` row is it.
 * The decisive evidence is the compiler's own comment at :8767 --
 * `PF1(LB,2,0,11);  ! DR BTM HALF TO B VIA IMAGE STORE INSTRUCTION` -- where
 * PF1's arguments are (OPCODE, k', k", N).  EMAS's `*ST_(3)`/`*LSS_(3)` is
 * supervisor/com40s.imp:383, commented "image store read", with
 * `ISTF(%INTEGER LNB,PSR,PC,SSR,SF,IT,IC,CTB)` at :337 fixing location 3 as SSR.
 *
 * TWO THINGS THAT LOOK LIKE PROBLEMS AND ARE NOT, both recorded because they cost
 * real time here:
 *
 *  - `*LB_ISA` and `*STB_ISA` have NO parentheses, so they are ordinary indexed
 *    accesses to an IMP80 variable `ISA` (chop22bs.imp:2277), not image store at
 *    all.  ISA is a 32-bit image store LOCATION NUMBER -- sup29gs.imp:1499
 *    `I=X'44000000'!PORT<<20  ;! IMAGE STORE ADDR FOR TRUNK FLAGS` -- and `*LB_ISA`
 *    is how it gets into B for the following `*ST_(0+%B)`.  There is no third
 *    operand form and no 32-bit literal anywhere.
 *
 *  - `*STB_(%DR)` is the `(DR)+B` row, NOT image store line 10, so it does not
 *    conflict with 3.5.1 marking DR read only.  There is no conflict.
 *
 * All 38 `*L_(` sites in the tree are `(0+%B)` -- every one of them the B form.
 *
 * Not implemented, and correctly a program error rather than a silent zero: blocks
 * 1 and 3 (3.3.3 reserves 1 and calls 3 the 64-bit external block), and the P4/SCU
 * register map, which is a different set of locations again (dboot22s.asm uses
 * X'4014' for SIR and X'4029' for PSTB where a P2/P3 machine uses X'600A' and
 * X'6003') and is selected by image store line 16.
 *
 * A WRITE needs PRIV (PSR 13) *and* ISR (SSR 8) *and* DGW (SSR 7) -- 9.1: "These
 * operations are privileged in the sense that they require appropriate settings of
 * PRIV, ISR and DGW".  The check was PRIV alone, which is the rule for rewriting SSR
 * itself and not this one.  A read-only location, a wrong privilege and a
 * non-existent location are all program errors (3.4).
 *
 * Exposed so the map and the access rules can be witnessed directly. */
bool cpu_image_store_read(system_t *sys, uint32_t n, uint32_t *out);
bool cpu_image_store_write(system_t *sys, uint32_t n, uint64_t val);

/* System Status Register -- PSD 2.5.1 3.2.1.  Reads are open; writes need the
 * kernel ring, because the location's "write privilege as for PSR" is PSR's own. */
uint32_t cpu_get_ssr(const system_t *sys);
bool     cpu_set_ssr(system_t *sys, uint32_t val);
void error_sim_inject(system_t *sys, fault_type_t type, uint32_t target);
void error_sim_clear(system_t *sys);
void dma_transfer_64bit(system_t *sys, uint32_t src, uint32_t dst, size_t bytes);

/* SMAC/CCW */
void smac_init(system_t *sys);
void smac_execute_ccw_chain(system_t *sys, uint32_t ccw_head_addr);

/* GPC */
void gpc_init(system_t *sys, uint16_t port);
void gpc_write_register(system_t *sys, uint32_t offset, uint32_t val);
uint32_t gpc_read_register(system_t *sys, uint32_t offset);
void gpc_process_pending(system_t *sys);
void gpc_net_init(system_t *sys, uint16_t port);
void gpc_net_poll(system_t *sys);
void gpc_net_shutdown(system_t *sys);
void gpc_schedule_tx(system_t *sys, uint8_t data);
/* GPC character set conversion (CP037 <-> ASCII). Unmapped code points
 * translate to '?' on output and to EBCDIC space on input. */
char    gpc_ebcdic_to_ascii(uint8_t ebcdic);
uint8_t gpc_ascii_to_ebcdic(uint8_t ascii);

/* DCU/2 */
void dcu2_init(system_t *sys);
int dcu2_init_with_drive(system_t *sys, dcu2_drive_type_t drive_type);
int dcu2_unit_attach(uint32_t port, uint32_t strm, dcu2_drive_type_t type, const char *path);
bool dcu2_unit_select(system_t *sys, uint32_t port, uint32_t strm, FILE **save_fp, dcu2_drive_type_t *save_type);
const dcu2_drive_spec_t *dcu2_get_drive_spec(dcu2_drive_type_t drive_type);
bool dcu2_drive_type_from_name(const char *name, dcu2_drive_type_t *drive_type);
void dcu2_shutdown(system_t *sys);
int dcu2_load_image(system_t *sys, const char *path);
int dcu2_execute_command(system_t *sys, uint8_t cmd, uint32_t lba, uint32_t ram_addr);
/* S series DCU2: image store block 1 (X'20000010' | port << 22 is EMAS's "initialise DCU" write).  scu1.c. */
bool scu1_block1_write(system_t *sys, uint32_t n, uint32_t val);
bool scu1_dcu2_initialised(unsigned port);
/* S series DCU2 stream activation and its class-14 interrupt (scu1.c).  scu1_unit_call is the hardware CALL through a
 * Unit Table entry (descriptor type E7): `ut_va` is the entry's address, `act` the activate word (2 start, 1 reserve,
 * 5 release, 6 reset) and `tcb_va` the TCB.  *result is what the call returns in ACC: 0 accepted. */
bool scu1_unit_call(system_t *sys, uint32_t ut_va, uint32_t act, uint32_t tcb_va, uint32_t *result);
bool scu1_unit_peek(uint32_t *word);
void scu1_unit_pop(void);
bool scu1_unit_pending(void);
void dcu2_process_pending(system_t *sys);
int dcu2_read_bytes(system_t *sys, uint32_t lba, uint32_t offset, uint8_t *buf, uint32_t n);
int dcu2_write_bytes(system_t *sys, uint32_t lba, uint32_t offset, const uint8_t *buf, uint32_t n);
void dcu2_set_address(system_t *sys, uint16_t cyl, uint8_t head, uint8_t sec, uint8_t rec);

/* Peripherals (Tape, Printer, Card Reader, Paper Tape) */
void mtu_init(system_t *sys);
int mtu_execute_cmd(system_t *sys, uint8_t cmd, uint32_t ram_addr, uint32_t length);
int mtu_read_record_dma(system_t *sys, uint8_t command, uint32_t ram_addr,
                        uint32_t capacity, uint32_t *actual_length);
void mtu_process_pending(system_t *sys);
int mtu_load_image(system_t *sys, const char *path);
int mtu_load_image_rw(system_t *sys, const char *path, bool writable);
int mtu_set_drive(int drive);
int mtu_get_drive(void);
FILE *raw_tape_image_fp(int drive);
void prt_init(system_t *sys, uint16_t port, uint16_t trunk, uint16_t stream);
int prt_print_line(system_t *sys, uint32_t ram_addr, uint32_t length);
void crd_init(system_t *sys, uint16_t port, uint16_t trunk, uint16_t stream);
int crd_read_card(system_t *sys, uint32_t ram_addr);
void ptp_init(system_t *sys);
int ptp_read_tape(system_t *sys, uint32_t ram_addr, uint32_t bytes);
void smlcc_init(system_t *sys);
void nps_init(system_t *sys);
uint32_t smlcc_mmio_read(system_t *sys, uint32_t offset);
void smlcc_mmio_write(system_t *sys, uint32_t offset, uint32_t val);
uint32_t nps_mmio_read(system_t *sys, uint32_t offset);
void nps_mmio_write(system_t *sys, uint32_t offset, uint32_t val);

/* GROPE */
void grope_init(system_t *sys);
bool grope_load_config(system_t *sys, const char *path);
void grope_discover(system_t *sys);
void grope_register_device(system_t *sys, grope_descriptor_t desc);
void grope_run_discovery_scan(system_t *sys);
bool grope_device_present(system_t *sys, vme_device_type_t type);
uint32_t grope_device_count(system_t *sys, vme_device_type_t type);
const char *grope_config_path(system_t *sys);

/* Scheduler */
void scheduler_init(system_t *sys);
void scheduler_schedule(system_t *sys, uint64_t delay, int type, uint32_t addr);
void scheduler_schedule_timer(system_t *sys, uint64_t delay_beats);
void scheduler_process(system_t *sys);
void scheduler_shutdown(system_t *sys);

/* Bus Sync */
void bus_sync_step(system_t *sys);
void bus_sync_run(system_t *sys, uint64_t max_cycles);

/* Tools */
void tools_init(system_t *sys);
void tools_sfl_assemble(system_t *sys, const char *mnemonic, uint8_t reg, uint32_t operand, uint32_t emit_addr);
/* Assemble an SFL source file into RAM at 0x1000.  Returns 0 on success and
 * non-zero if the file could not be read or a source line could not be parsed.
 * It used to return void, which made every refusal invisible to the caller and
 * let a failed assemble report success. */
int tools_assemble_file(system_t *sys, const char *path);

/* Performance */
void perf_report(system_t *sys);

/* Clock Interval Timer */
void clock_init(system_t *sys);
void clock_tick(system_t *sys);
void clock_set_period(system_t *sys, uint64_t beats);
void clock_enable(system_t *sys, bool en);

/* Main REPL/Loop */
int main_loop(system_t *sys);
int run_steps(system_t *sys, uint64_t limit);

#endif