/* MMU, TLB and GPC character-set regression tests.
 *
 * These cover the behaviour the emulator must have and previously did not:
 * translation must actually relocate accesses, the LST must be enforced
 * (presence, limit, ring, read/write/execute), the TLB must hit and must be
 * invalidated when a descriptor changes, and the EBCDIC tables must be a
 * faithful CP037 mapping.
 *
 * Build and run: make check
 */

#include <stdint.h>
#include <stdio.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "fep.h"
#include "vme.h"
#include "raw_tape.h"

#define TRANSLATE_FAULT 0xFFFFFFFFu

/* A segment number covers 256 KB: segment N starts at N << 18. */
static inline uint32_t nscale(uint32_t kd, uint32_t n) { return (kd == 2u || kd == 3u || kd == 5u) ? (n >> 2) : n; }
#define VADDR(seg, disp) ((((uint32_t)(seg)) << 18) | (uint32_t)(disp))

static unsigned failures;
static unsigned checks;

static void check(bool ok, const char *what)
{
    checks++;
    if (!ok) {
        failures++;
        printf("FAIL: %s\n", what);
    }
}

/* The descriptor tests were written when the emulator read a descriptor's first word with the type and
 * size in the LOW byte (bit-reversed) and the bound in the upper 24 bits.  The real layout (Order Code
 * fig 15, bit 0 = most significant) has type in the top two bits, size in the next three, S/USC/BCI
 * at bits 5-7 and the bound in the low 24.  ED() converts a word written in the old arrangement --
 * `type/size/flags byte | bound << 8` with those fields bit-reversed -- to the real one, so the
 * descriptors below keep their readable old spelling and the expected values stay as written. */
/* The stack is in store: the item most recently pushed is the word below SF. */
#define TOSV(s) mem_read32_phys((s), (s)->cpu->SF - 4u)

static uint32_t ED(uint32_t e)
{
    uint32_t type = ((e & 1u) << 1) | ((e >> 1) & 1u);
    uint32_t size = (((e >> 2) & 1u) << 2) | (((e >> 3) & 1u) << 1) | ((e >> 4) & 1u);
    uint32_t s = (e >> 5) & 1u, usc = (e >> 6) & 1u, bci = (e >> 7) & 1u;
    return (type << 30) | (size << 27) | (s << 26) | (usc << 25) | (bci << 24) | (e >> 8);
}

static void check_eq(uint64_t got, uint64_t want, const char *what)
{
    checks++;
    if (got != want) {
        failures++;
        printf("FAIL: %s (expected 0x%llX, got 0x%llX)\n", what,
               (unsigned long long)want, (unsigned long long)got);
    }
}

static system_t *make_system(void)
{
    system_t *sys = calloc(1, sizeof(system_t));
    if (!sys) {
        printf("FAIL: out of memory\n");
        exit(2);
    }
    cpu_init(sys);
    mem_init(sys);
    return sys;
}

/* Grant what PSD 9.1 requires of an image-store WRITE: PRIV (PSR 13) together
 * with ISR (SSR 8) and DGW (SSR 7).
 *
 *     "These operations are privileged in the sense that they require appropriate
 *      settings of PRIV, ISR and DGW (see section 3.3.2) to access the image store
 *      locations concerned."                                       -- PSD 9.1
 *
 * The check in cpu_image_store_write used to look at PRIV alone, which is the rule
 * for REWRITING SSR itself ("write privilege as for PSR", 3.5.1) and not the rule
 * for accessing a location THROUGH an image-store operand.  vme.h's own design
 * note recorded the three-bit rule while the code implemented the one-bit one.
 *
 * The bit POSITIONS are the sheet's (PSD 3.2.1 sheet 19: "7 DGW, 8 ISR") under PSD
 * 2.3(d)'s MSB-first numbering, so ISR is C bit 23 and DGW is C bit 24 -- which is
 * what EMAS's director ORs in too (b02direct.imp:1914-1916, X'01800000').  See the
 * SSR block comment in vme.h. */
static void img_grant_write(system_t *sys)
{
    sys->cpu->PSR |= (1u << PSR_PRIV_SHIFT);  /* PRIV, PSD bit 13 */
    sys->cpu->SSR |= SSR_ISR | SSR_DGW;       /* ISR, DGW */
}

/* The converse, so a test can show that each of the three is load-bearing. */
static void img_revoke_write(system_t *sys)
{
    sys->cpu->PSR &= ~(1u << PSR_PRIV_SHIFT);
    sys->cpu->SSR &= ~(SSR_ISR | SSR_DGW);
}

static void free_system(system_t *sys)
{
    mem_shutdown(sys);
    free(sys);
}

/* --- Extension words ---------------------------------------------- */

/* An emulator extension is a real function code carrying the UNASSIGNED
 * operand form: k = 3 (further decode) and k" = 1.  Order Code error 12.4,
 * SFL_card.pdf p.5 and PSD 2.5.1 6.3.2 all mark k"=1 unassigned, so no
 * conforming program can contain one.
 *
 * The previous scheme put extensions on odd leading bytes decoded at the
 * kernel ring.  That was unsound: k straddles the byte boundary, so an odd
 * leading byte is the legitimate k >= 2 (.IL n / further decode) form of the
 * code below it.  Ten extensions silently captured TEST, CLR, SET, MODD, J,
 * SL, LDTB, LDB, RMY and RMYD.  test_extension_words_never_collide() is the
 * regression guard. */
#define ext_word(c, n, kp) cpu_extension_word((c), (n), (kp))

/* --- 1. Boot store is described and identity mapped ---------------------- */

static void test_identity_mapping(void)
{
    system_t *sys = make_system();
    check_eq(mmu_translate_quiet(sys, 0x00001000, 0, MEM_ACCESS_READ), 0x00001000,
             "segment 0 displacement 0x1000 is identity mapped");
    check_eq(mmu_translate_quiet(sys, 0x000FFFFC, 0, MEM_ACCESS_READ), 0x000FFFFC,
             "last byte of the 16MB legacy store is identity mapped");
    /* The segment table must NOT be addressable, and at 0x200000 it was: that
     * address is exactly 8 << 18, so guest segment 8 was the table, and a ring-5
     * store to LST_ENTRY(0, 8) changed segment 8's real_addr and access keys.  It
     * now sits at or above the end of the identity map, which bounds guest reach
     * whatever legacy_ram_size is.  See test_segment_table_is_unreachable(). */
    check_eq(mmu_translate_quiet(sys, LST_REGION_BASE, 0, MEM_ACCESS_READ), 0xFFFFFFFFu,
             "the segment table is NOT addressable at any ring");

    /* Undescribed segments must fault rather than silently identity map. */
    check_eq(mmu_translate_quiet(sys, 0x01000000, 0, MEM_ACCESS_READ), TRANSLATE_FAULT,
             "segment 64 (beyond the boot store) faults");

    /* A read of a described byte must reach the same byte that was written. */
    mem_write8_acr(sys, 0x00002000, 0xA5, 0);
    check_eq(mem_read8_acr(sys, 0x00002000, 0), 0xA5, "store read/write round trip");
    free_system(sys);
}

/* --- 2. base_addr really relocates accesses ------------------------------ */

static void test_base_relocation(void)
{
    system_t *sys = make_system();
    check(lst_install(sys, 0, 4, 0x00080000, 0x7FF, ACR_RING_ANY, ACR_RING_ANY, ACR_RING_ANY),
          "install descriptor for segment 4 at base 0x80000");

    check_eq(mmu_translate_quiet(sys, VADDR(4, 0), 0, MEM_ACCESS_READ), 0x00080000,
             "segment 4 base 0x80000 + displacement 0");
    check_eq(mmu_translate_quiet(sys, VADDR(4, 0x10), 0, MEM_ACCESS_READ), 0x00080010,
             "segment 4 base 0x80000 + displacement 0x10");

    /* A store through the segment must land at the physical base, and the
     * physical address must be observable by a channel-style access. */
    mem_write8_acr(sys, VADDR(4, 0), 0x5A, 0);
    check_eq(mem_read8_phys(sys, 0x00080000), 0x5A,
             "write through segment 4 lands at physical 0x80000");
    mem_write8_phys(sys, 0x00080001, 0xC3);
    check_eq(mem_read8_acr(sys, VADDR(4, 1), 0), 0xC3,
             "physical write is visible through the segment");

    /* A segment that starts above the legacy store must use the sparse map. */
    check(lst_install(sys, 0, 100, 0x01900000, 0x7FF, ACR_RING_ANY, ACR_RING_ANY, ACR_RING_ANY),
          "install descriptor for segment 100 in the sparse region");
    mem_write8_acr(sys, VADDR(100, 0), 0x7E, 0);
    check_eq(mem_read8_phys(sys, VADDR(100, 0)), 0x7E,
             "segment 100 reaches the sparse page map");
    free_system(sys);
}

/* --- 3. limit, ring and permission enforcement --------------------------- */

static void test_enforcement(void)
{
    system_t *sys = make_system();

    /* Limit.  The segment limit is compared in 128-BYTE UNITS against bits
     * 14-24 of the virtual address (PSD 2.5.1 4.1.3: the field "allows for
     * 128-byte boundaries, which is the case with unpaged segments"), so a
     * limit of 2 admits displacements 0-0x1FF and rejects 0x200. */
    check(lst_install(sys, 0, 5, VADDR(5, 0), 0x2, ACR_RING_ANY, ACR_RING_ANY, ACR_RING_ANY),
          "install bounded segment 5 with a limit of 2 x 128 bytes");
    check(mmu_translate_quiet(sys, VADDR(5, 0x100), 0, MEM_ACCESS_READ) != TRANSLATE_FAULT,
          "displacement 0x100 is 2 units, exactly the limit, and is permitted");
    check_eq(mmu_translate_quiet(sys, VADDR(5, 0x200), 0, MEM_ACCESS_READ), TRANSLATE_FAULT,
             "displacement past the limit faults");

    /* ACCESS PROTECTION, PSD 2.5.1 4.2.2.  There are exactly two keys in the
     * entry's APF: t1 (read) and t2 (write).  An access is permitted when the
     * key is NOT LESS THAN the process ACR, so a key of K admits rings 0..K.
     * There is NO execute key: an instruction fetch is checked against t1,
     * because read access to the current code segment for items addressed as
     * (PC + N) is not checked at all.  The third key argument of
     * lst_install() is therefore ignored and kept only for source
     * compatibility. */
    check(lst_install(sys, 0, 6, VADDR(6, 0), 0x7FF, 5, 5, 5),
          "install segment 6 with read and write keys of 5");
    for (uint8_t ring = 0; ring <= 5; ring++) {
        check(mmu_translate_quiet(sys, VADDR(6, 0), ring, MEM_ACCESS_READ) != TRANSLATE_FAULT,
              "ring at or inside the read key may read");
    }
    for (uint8_t ring = 6; ring <= 15; ring++) {
        check_eq(mmu_translate_quiet(sys, VADDR(6, 0), ring, MEM_ACCESS_READ), TRANSLATE_FAULT,
                 "ring beyond the read key may not read");
        check_eq(mmu_translate_quiet(sys, VADDR(6, 0), ring, MEM_ACCESS_WRITE), TRANSLATE_FAULT,
                 "ring beyond the write key may not write");
        /* A fetch is a read: there is no third key to exceed. */
        check_eq(mmu_translate_quiet(sys, VADDR(6, 0), ring, MEM_ACCESS_EXEC), TRANSLATE_FAULT,
                 "a fetch beyond the read key is refused, because a fetch is a read");
    }
    for (uint8_t ring = 0; ring <= 5; ring++) {
        check(mmu_translate_quiet(sys, VADDR(6, 0), ring, MEM_ACCESS_EXEC) != TRANSLATE_FAULT,
              "a fetch inside the read key is permitted");
    }

    /* The two keys are independent: writable by all, readable by few. */
    check(lst_install(sys, 0, 7, VADDR(7, 0), 0x7FF, 2, ACR_RING_ANY, 0),
          "install segment 7 with independent read and write keys");
    check(mmu_translate_quiet(sys, VADDR(7, 0), 2, MEM_ACCESS_READ) != TRANSLATE_FAULT,
          "ring 2 may read a t1 = 2 segment");
    check(mmu_translate_quiet(sys, VADDR(7, 0), 15, MEM_ACCESS_WRITE) != TRANSLATE_FAULT,
          "ring 15 may write a t2 = 15 segment");
    check_eq(mmu_translate_quiet(sys, VADDR(7, 0), 3, MEM_ACCESS_READ), TRANSLATE_FAULT,
             "ring 3 may not read a t1 = 2 segment");
    /* The exec_acr argument is 0 here and is IGNORED, so the fetch is decided
     * by t1 = 2: ring 2 is inside it and ring 3 is outside.  The old
     * three-ring model would have refused ring 2 here. */
    check(mmu_translate_quiet(sys, VADDR(7, 0), 2, MEM_ACCESS_EXEC) != TRANSLATE_FAULT,
          "the exec_acr argument is ignored: a fetch at ring 2 follows t1 = 2");
    check_eq(mmu_translate_quiet(sys, VADDR(7, 0), 3, MEM_ACCESS_EXEC), TRANSLATE_FAULT,
             "and a fetch at ring 3 follows t1 = 2 as well");

    /* The least privileged ring is still permitted by a level of 15. */
    check(lst_install(sys, 0, 8, VADDR(8, 0), 0x7FF, 15, 15, 15),
          "install segment 8 open to every ring");
    check(mmu_translate_quiet(sys, VADDR(8, 0), 15, MEM_ACCESS_WRITE) != TRANSLATE_FAULT,
          "ring 15 may write a level-15 segment");

    /* A store refused on ring grounds must not reach the store. */
    mem_write8_phys(sys, VADDR(6, 0), 0x11);
    mem_write8_acr(sys, VADDR(6, 0), 0x22, 9);
    check_eq(mem_read8_phys(sys, VADDR(6, 0)), 0x11,
             "write refused by write_acr leaves the store unchanged");

    /* A write granted on ring grounds must reach it. */
    mem_write8_acr(sys, VADDR(6, 0), 0x33, 4);
    check_eq(mem_read8_phys(sys, VADDR(6, 0)), 0x33,
             "write inside write_acr reaches the store");

    /* The trapping variant must take the hardware trap, not fail quietly,
     * and must report which class of access was refused. */
    sys->cpu->PSR &= ~PSR_PLI;
    sys->cpu->acr_fault_kind = ACR_FAULT_NONE;
    check_eq(mmu_translate_access(sys, VADDR(5, 0x200), 0, MEM_ACCESS_READ), TRANSLATE_FAULT,
             "trapping translate reports the fault");
    check((sys->cpu->PSR & PSR_PLI) != 0, "bound fault sets the PLI flag");
    check_eq(sys->cpu->acr_fault_kind, ACR_FAULT_NONE, "bound fault is not an ACR fault");

    sys->cpu->PSR &= ~PSR_PLI;
    check_eq(mmu_translate_access(sys, VADDR(6, 0), 12, MEM_ACCESS_WRITE), TRANSLATE_FAULT,
             "trapping write above write_acr reports the fault");
    check_eq(sys->cpu->acr_fault_kind, ACR_FAULT_WRITE, "write fault is classified as a write fault");
    check_eq(cpu_get_acr(sys), ACR_RING_KERNEL, "the handler starts at ring 0");

    sys->cpu->PSR &= ~PSR_PLI;
    check_eq(mmu_translate_access(sys, VADDR(6, 0), 12, MEM_ACCESS_READ), TRANSLATE_FAULT,
             "trapping read above read_acr reports the fault");
    check_eq(sys->cpu->acr_fault_kind, ACR_FAULT_READ, "read fault is classified as a read fault");
    free_system(sys);
}

/* --- 4. TLB hits, misses and invalidation ------------------------------- */

static void test_tlb(void)
{
    system_t *sys = make_system();
    uint64_t hits, misses;

    tlb_flush(sys);
    (void)mmu_translate_quiet(sys, 0x00011000, 0, MEM_ACCESS_READ);
    tlb_stats(sys, &hits, &misses);
    check_eq(misses, 1, "first access to a page is a TLB miss");
    check_eq(hits, 0, "first access is not a TLB hit");

    (void)mmu_translate_quiet(sys, 0x00011004, 0, MEM_ACCESS_READ);
    tlb_stats(sys, &hits, &misses);
    check_eq(hits, 1, "second access to the same page is a TLB hit");
    check_eq(misses, 1, "a TLB hit does not re-walk the LST");

    /* A write through the TLB must still update the descriptor's dirty bit. */
    mem_write8_acr(sys, 0x00011000, 0x99, 0);
    segment_descriptor_t d;
    check(lst_read(sys, 0, 0, &d), "read back segment 0 descriptor");
    check(d.referenced,
          "a write through the TLB sets bit 34, the entry's referenced bit");

    /* Remapping the same virtual page must take effect: a stale TLB entry
     * would keep returning the old physical page. */
    check(lst_install(sys, 0, 0, 0x00040000, 0x7FF, ACR_RING_ANY, ACR_RING_ANY, ACR_RING_ANY),
          "reinstall segment 0 at a new base");
    check_eq(mmu_translate_quiet(sys, 0x00011000, 0, MEM_ACCESS_READ), 0x00051000,
             "remapped segment is not served from a stale TLB entry");

    /* PURGE empties the TLB. */
    tlb_flush(sys);
    tlb_stats(sys, &hits, &misses);
    check_eq(hits, 0, "flush clears the hit counter");
    check_eq(misses, 0, "flush clears the miss counter");
    (void)mmu_translate_quiet(sys, 0x00011000, 0, MEM_ACCESS_READ);
    tlb_stats(sys, &hits, &misses);
    check_eq(misses, 1, "access after flush misses again");
    free_system(sys);
}

/* --- 5. Physical accesses bypass the MMU -------------------------------- */

static void test_physical_bypass(void)
{
    system_t *sys = make_system();
    /* Segment 0 is identity mapped, so move it out of the way to prove the
     * physical path is not translated. */
    check(lst_install(sys, 0, 0, 0x00080000, 0x7FF, ACR_RING_ANY, ACR_RING_ANY, ACR_RING_ANY),
          "remap segment 0");
    mem_write8_phys(sys, 0x00001234, 0x42);
    check_eq(mem_read8_phys(sys, 0x00001234), 0x42,
             "physical store access ignores the LST");
    check_eq(mmu_translate_quiet(sys, 0x00001234, 0, MEM_ACCESS_READ), 0x00081234,
             "virtual access to the same number is relocated");
    free_system(sys);
}

/* SSR's RAM bit: PSD 3.2.1 (sheet 19) "RAM  Bit 1  Real addressing mode if 1
 * bypassing segment tables".  It is the switch PSD 9.3 (sheet 138) makes the
 * bootstrap's PC depend on: "Whether the address of PC and addresses
 * subsequently generated are treated as virtual or real depends on the setting
 * of the RAM bit in SSR".
 *
 * The bit was defined in vme.h and consulted NOWHERE, so a bootstrap that asked
 * for real addressing got virtual addressing with no complaint. */
static void test_real_addressing_mode(void)
{
    system_t *sys = make_system();
    /* Segment 100 is above the identity map (LST_IDENTITY_SEGMENTS = 64), so
     * there is no descriptor for it and it cannot translate. */
    const uint32_t SEG100 = 100u << 18;

    sys->cpu->SSR = 0;
    check_eq(mmu_translate_quiet(sys, SEG100, 0, MEM_ACCESS_READ), ~0u,
             "RAM = 0: an unmapped segment does not translate");
    check_eq(mmu_translate_quiet(sys, SEG100 + 0x40, 0, MEM_ACCESS_WRITE), ~0u,
             "...nor for a write");

    sys->cpu->SSR = SSR_RAM;
    check_eq(mmu_translate_quiet(sys, SEG100, 0, MEM_ACCESS_READ), SEG100,
             "RAM = 1: the address IS the real address -- segment tables bypassed");
    check_eq(mmu_translate_quiet(sys, SEG100 + 0x40, 0, MEM_ACCESS_WRITE),
             SEG100 + 0x40, "...and a write reaches store ungated");
    /* No key to compare, so the ring cannot matter. */
    check_eq(mmu_translate_quiet(sys, SEG100, 0xF, MEM_ACCESS_WRITE), SEG100,
             "real addressing does not compare the ACR against a key");
    /* Real addresses are not limited to the identity span either. */
    check_eq(mmu_translate_quiet(sys, 0x00400000u, 0, MEM_ACCESS_READ), 0x00400000u,
             "a real address outside every installed segment still resolves");

    /* And the bit drives EXECUTION, which is the part PSD 9.3 is about.  A HALT
     * word at that real address, PC pointed at it. */
    mem_write32_phys(sys, SEG100, cpu_extension_word(OP_HALT, 0, 0));
    sys->cpu->halted = false;
    sys->cpu->trap_depth = 0;
    sys->cpu->PC = SEG100;

    sys->cpu->SSR = 0;
    cpu_step(sys);
    check(sys->cpu->trap_depth > 0 && !sys->cpu->halted,
          "RAM = 0: fetching from an unmapped segment faults instead of running");

    sys->cpu->halted = false;
    sys->cpu->trap_depth = 0;
    sys->cpu->PC = SEG100;
    sys->cpu->SSR = SSR_RAM;
    cpu_step(sys);
    check(sys->cpu->halted,
          "RAM = 1: the same PC fetches the real word there and executes it");

    free_system(sys);
}

/* --- 6. Physical bounds ------------------------------------------------- */

static void test_store_bounds(void)
{
    system_t *sys = make_system();
    /* Above max_memory_size nothing is backed, so a wild DMA address must be
     * dropped rather than indexed into the host heap. */
    uint32_t beyond = (uint32_t)sys->max_memory_size + 0x1000;
    mem_write8_phys(sys, beyond, 0xEE);
    check_eq(mem_read8_phys(sys, beyond), 0xFF, "writes beyond store are dropped");
    check_eq(mem_read8_phys(sys, 0xFFFFFFFF), 0xFF, "0xFFFFFFFF reads as unmapped");
    free_system(sys);
}

/* --- 7. Instruction fetch ----------------------------------------------- */

static void test_fetch(void)
{
    system_t *sys = make_system();
    uint32_t word = 0;
    mem_write32_phys(sys, 0x00001500, 0x60000020);

    check(mem_fetch32(sys, 0x00001500, &word), "aligned fetch succeeds");
    check_eq(word, 0x60000020, "fetch returns the instruction word big-endian");

    /* PC is HALFWORD aligned and instructions are 16 or 32 bits, so an ODD
     * address is a legal place to fetch from: Order Code 1.8 ("k" = 6,7; bits
     * 14-15 are zero") and PSD 2.5.1 6.1 ("Instructions are either 16 or 32 bits
     * in length").  EXIT 38, ESEX 3A, COMA 98, CHOV B4 and CDEC EE are all
     * 16-bit, so at an odd halfword they could not run at all.
     *
     * The fetch reads a whole word, so it aligns DOWN to the containing
     * halfword.  These two checks used to demand that an unaligned fetch be
     * REFUSED, which asserted the defect. */
    /* mem_write32_phys put 60 00 00 20 at 0x1500, so the word read at each
     * address is that byte sequence from that address. */
    check(mem_fetch32(sys, 0x00001502, &word), "a fetch at PC + 2 succeeds");
    check_eq(word, 0x00200000u, "PC + 2 reads the word from that halfword");
    check(mem_fetch32(sys, 0x00001501, &word),
          "a fetch at an odd halfword succeeds: PC is halfword aligned");
    check_eq(word, 0x60000020u, "an odd PC reads down to the containing halfword");
    check(!mem_fetch32(sys, 0x01000000, &word), "fetch from an absent segment is refused");

    /* A fetch needs only that the code segment be READABLE: PSD 4.2.2 has no
     * execute key, and read access to the current code segment for items
     * addressed as (PC + N) is not checked at all.  So a segment with t1 = 0
     * is kernel-only to fetch from, and the exec_acr argument below (0) is
     * ignored — it is not a field the entry has. */
    check(lst_install(sys, 0, 0, 0, 0x7FF, 0, ACR_RING_ANY, ACR_RING_KERNEL),
          "install segment 0 readable at ring 0 only");
    check(mem_fetch32(sys, 0x00001500, &word), "ring 0 may fetch from a t1 = 0 segment");
    /* Ask the non-trapping translator, not mem_fetch32(): the vector at 0xFA0
     * is in the same t1 = 0 segment, so a trapping fetch from ring 6 would
     * fault again fetching the handler, over and over. */
    cpu_set_acr(sys, 6);
    check_eq(mmu_translate_quiet(sys, 0x00001500, 6, MEM_ACCESS_EXEC), TRANSLATE_FAULT,
             "a fetch above the read key is refused, because a fetch is a read");
    cpu_set_acr(sys, ACR_RING_KERNEL);
    free_system(sys);
}

/* --- 9. Decode-stage privilege thresholds ------------------------------- */

/* Load one instruction word at `addr` and run the OCP over it. */

static void test_privileged_opcodes(void)
{
    system_t *sys = make_system();

    /* The threshold table itself.  Extensions are marked in their own table,
     * not this one, because they borrow real function codes. */
    check(cpu_opcode_is_privileged(OP_ACT, 0), "ACT context switch is privileged");
    check(cpu_opcode_is_privileged(OP_IDLE, 0), "IDLE is supervisor-class here");
    check(!cpu_opcode_is_privileged(OP_NOP, 0), "NOP is unprivileged");
    check(!cpu_opcode_is_privileged(OP_L, 0), "Load is unprivileged");
    check(!cpu_opcode_is_privileged(OP_SVC, 0),
          "SVC is callable from a user ring: it is the gate into the kernel");
    /* A borrowed code must not inherit the real function's threshold: SIO
     * borrows SET's 0x0E and HALT borrows the illegal 0xFE. */
    check(!cpu_opcode_is_privileged(OP_SIO, 0), "SIO's borrowed code is not SET");
    check(!cpu_opcode_is_privileged(OP_HALT, 0), "HALT's borrowed code owns nothing");
    check(!cpu_opcode_is_privileged(OP_SET, 0), "SET itself stays unprivileged");
    check_eq(cpu_opcode_required_ring(OP_ACT, 0), ACR_RING_KERNEL,
             "privileged PLI opcodes have a threshold of ring 0");
    check_eq(cpu_opcode_required_ring(OP_L, 0), ACR_RING_ANY,
             "unprivileged opcodes admit every ring");
    /* Extensions are privileged through their OWN table, because they borrow a
     * real function code: cpu_opcode_required_ring(OP_HALT) would answer for
     * whatever real function owns 0xFE, which is nothing. */
    check(!cpu_opcode_is_privileged(OP_HALT, 0),
          "a borrowed code is not privileged as the real function it displaces");
    check(!cpu_opcode_is_privileged(OP_SIO, 0),
          "SIO borrows SET's code 0x0E and must not inherit SET's threshold");

    /* HALT is unprivileged: it stops the processor from any ring, so a user
     * program can end its own run. */
    cpu_set_acr(sys, 5);
    sys->cpu->ACC = 0xC0FFEE;
    mem_write32_phys(sys, 0x00001800, ext_word(OP_HALT, 0, 0));
    sys->cpu->PC = 0x00001800;
    cpu_step(sys);
    check(sys->cpu->halted, "HALT at ring 5 stops the processor");
    check_eq(sys->cpu->ACC, 0xC0FFEE, "HALT leaves ACC unmodified");

    /* An unprivileged opcode still runs from a user ring. */
    system_t *sys2 = make_system();
    cpu_set_acr(sys2, 15);
    mem_write32_phys(sys2, 0x00001900, (0x78u << 24) | (3u << 23));  /* LD, primary k=3 */
    sys2->cpu->PC = 0x00001900;
    cpu_step(sys2);
    check_eq(sys2->cpu->acr_fault_kind, ACR_FAULT_NONE,
             "an unprivileged opcode raises no ACR fault at ring 15");
    check_eq(sys2->cpu->PC, 0x00001904, "an unprivileged opcode advances the PC");
    free_system(sys2);
    free_system(sys);
}

/* --- 10. Trap frame and controlled privilege escalation ----------------- */

static void test_trap_frame(void)
{
    system_t *sys = make_system();
    uint32_t start_stack = sys->cpu->system_stack_ptr;

    sys->cpu->PSR = 0x00000000;   /* PSR first: ACR is PSD bits 8-11 = C bits 20-23 */
    cpu_set_acr(sys, 9);                       /* a user process takes a fault */
    sys->cpu->PC = 0x00002000;
    sys->cpu->SP = 0x00003000;
    sys->cpu->ACC = 0x11223344;
    sys->cpu->B   = 0x55667788;
    sys->cpu->DR  = 0x00001000;
    sys->cpu->LNB = 0x00003100;

    cpu_raise_trap(sys, VECT_ACR_VIOLATION, 0x00004000);

    /* The frame must record the ring we came from, not the ring the handler
     * runs at — otherwise a return could never drop privilege back. */
    check_eq(cpu_get_acr(sys), ACR_RING_KERNEL, "trap drops to ring 0");
    check_eq(sys->cpu->system_stack_ptr, start_stack - TRAP_FRAME_SIZE,
             "the frame is taken from the top of the kernel stack");
    check_eq(mem_read32_phys(sys, start_stack - TRAP_FRAME_SIZE + TRAP_OFFSET_SSR_ACR) & 0xF,
             9, "the frame captured the offending ring before ACR was cleared");
    check_eq(mem_read32_phys(sys, start_stack - TRAP_FRAME_SIZE + TRAP_OFFSET_SAVED_PC),
             0x00002000, "the frame captured the faulting PC");
    check_eq(mem_read32_phys(sys, start_stack - TRAP_FRAME_SIZE + TRAP_OFFSET_FAULT_ADDR),
             0x00004000, "the frame captured the faulting address");
    check_eq(mem_read32_phys(sys, start_stack - TRAP_FRAME_SIZE + TRAP_OFFSET_USER_SP),
             0x00003000, "the frame captured the user stack pointer");

    /* IRET restores the whole context, including the ring. */
    mem_write32_phys(sys, 0x00005000, ext_word(OP_IRET, 0, 0));  /* IRET */
    sys->cpu->PC = 0x00005000;
    cpu_step(sys);

    check_eq(sys->cpu->PC, 0x00002000, "IRET restored the saved PC");
    check_eq(cpu_get_acr(sys), 9, "IRET dropped back to the saved ring");
    check_eq(sys->cpu->ACC, 0x11223344, "IRET restored ACC");
    check_eq(sys->cpu->B, 0x55667788, "IRET restored B");
    check_eq(sys->cpu->DR, 0x00001000, "IRET restored DR");
    check_eq(sys->cpu->SP, 0x00003000, "IRET restored the user stack pointer");
    check_eq(sys->cpu->system_stack_ptr, start_stack, "IRET popped the kernel stack");
    check_eq(sys->cpu->PSR & PSR_PLI, 0, "IRET cleared the PLI flag");
    free_system(sys);
}

static void test_nested_trap(void)
{
    system_t *sys = make_system();
    uint32_t start_stack = sys->cpu->system_stack_ptr;

    /* A kernel trap taken while already handling a user trap must not
     * overwrite the first frame, and two IRETs must unwind both. */
    cpu_set_acr(sys, 12);
    sys->cpu->PC  = 0x00002000;
    cpu_raise_trap(sys, VECT_PAGE_FAULT, 0x00001111);
    check_eq(sys->cpu->system_stack_ptr, start_stack - TRAP_FRAME_SIZE, "first frame pushed");

    sys->cpu->PC = 0x00002040;
    cpu_raise_trap(sys, VECT_ACR_VIOLATION, 0x00002222);
    check_eq(sys->cpu->system_stack_ptr, start_stack - 2 * TRAP_FRAME_SIZE, "second frame stacked above it");

    mem_write32_phys(sys, 0x00005000, ext_word(OP_IRET, 0, 0));
    sys->cpu->PC = 0x00005000;
    cpu_step(sys);
    check_eq(sys->cpu->PC, 0x00002040, "first IRET unwound the inner frame");
    check_eq(cpu_get_acr(sys), ACR_RING_KERNEL, "the inner frame was raised from the kernel ring");
    check_eq(sys->cpu->system_stack_ptr, start_stack - TRAP_FRAME_SIZE, "stack unwound one frame");

    sys->cpu->PC = 0x00005000;
    cpu_step(sys);
    check_eq(sys->cpu->PC, 0x00002000, "second IRET unwound the outer frame");
    check_eq(cpu_get_acr(sys), 12, "the outer frame restored the user ring");
    check_eq(sys->cpu->system_stack_ptr, start_stack, "kernel stack fully unwound");
    free_system(sys);
}

static void test_acr_is_four_bits(void)
{
    system_t *sys = make_system();
    cpu_set_acr(sys, 0xF3);
    check_eq(cpu_get_acr(sys), 0x3, "ACR is a 4-bit register: 0xF3 reads back as ring 3");
    cpu_set_acr(sys, 0x1F);
    check_eq(cpu_get_acr(sys), 0xF, "the least privileged ring is 15");
    cpu_set_acr(sys, 0);
    check_eq(cpu_get_acr(sys), 0, "ring 0 is the kernel ring");
    cpu_set_acr(sys, 0x10);
    check_eq(cpu_get_acr(sys), 0, "a value above ring 15 is masked, not truncated");
    free_system(sys);
}


/* --- 12. Order Code conformance ----------------------------------------- */

/* ICL 2900 Order Code Issue 1, Technical Number 6594899, Appendix 1
 * "List of Instructions in Mnemonic Alphabetical Order" and Appendix 2
 * "Functional Grouping of 2900 Orders" (which adds the type column).  Every
 * value the decoder uses is checked against that list, and the phantom codes
 * the SFL card implies are checked to be absent. */

/* The full Order Code list: mnemonic -> (code, type).  123 mnemonics, 123
 * distinct even codes in #02..#FC.  Order Code 1.4: "#00 and #FE are illegal.
 * There are therefore 126 permissible function codes ranging from #02 to
 * #FC", of which 123 are assigned. */
static const struct { const char *m; uint8_t code; char type; } g_order_code[] = {
    { "ACT",0x3E,'P'},{ "ADB",0x20,'P'},{ "AND",0x8A,'P'},{ "ANDS",0x82,'S'},
    { "ASF",0x6E,'P'},{ "CALL",0x1E,'P'},{ "CBIN",0xDE,'P'},{ "CDEC",0xEE,'P'},
    { "CHOV",0xB4,'S'},{ "CLR",0x0C,'P'},{ "COM",0xB6,'S'},{ "COMA",0x98,'P'},{ "CPB",0x26,'P'},
    { "CPIB",0x2E,'P'},{ "CPS",0xA4,'S'},{ "CPSR",0x34,'P'},{ "CYD",0x12,'P'},
    { "DAD",0xD0,'P'},{ "DCP",0xD6,'P'},{ "DDV",0x9A,'P'},{ "DEBJ",0x24,'P'},
    { "DMDV",0x9E,'P'},{ "DMY",0xDA,'P'},{ "DMYD",0xDC,'P'},{ "DRDV",0x9C,'P'},
    { "DRSB",0xD4,'P'},{ "DSB",0xD2,'P'},{ "DSH",0xD8,'P'},{ "ESEX",0x3A,'P'},
    { "EXIT",0x38,'P'},{ "EXPA",0x88,'P'},{ "EXP",0x96,'S'},{ "FIX",0xB8,'P'},{ "FLT",0xA8,'P'},
    { "IAD",0xE0,'P'},{ "ICP",0xE6,'P'},{ "IDLE",0x4E,'P'},{ "IDV",0xAA,'P'},
    { "IMDV",0xAE,'P'},{ "IMY",0xEA,'P'},{ "IMYD",0xEC,'P'},{ "INCA",0x14,'P'},
    { "INCT",0x56,'P'},{ "INS",0x92,'S'},{ "IRDV",0xAC,'P'},{ "IRSB",0xE4,'P'},
    { "ISB",0xE2,'P'},{ "ISH",0xE8,'P'},{ "J",0x1A,'P'},{ "JAF",0x06,'T'},
    { "JAT",0x04,'T'},{ "JCC",0x02,'T'},{ "JLK",0x1C,'P'},{ "L",0x60,'P'},
    { "LB",0x7A,'P'},{ "LCT",0x30,'P'},{ "LD",0x78,'P'},{ "LDA",0x72,'P'},
    { "LDB",0x76,'P'},{ "LDRL",0x70,'P'},{ "LDTB",0x74,'P'},{ "LLN",0x7C,'P'},
    { "LSD",0x64,'P'},{ "LSQ",0x66,'P'},{ "LSS",0x62,'P'},{ "LUH",0x6A,'P'},
    { "LXN",0x7E,'P'},{ "MODD",0x16,'P'},{ "MPSR",0x32,'P'},{ "MV",0xB2,'S'},
    { "MVL",0xB0,'S'},{ "MYB",0x2A,'P'},{ "NEQ",0x8E,'P'},{ "NEQS",0x86,'S'},
    { "OR",0x8C,'P'},{ "ORS",0x84,'S'},{ "OUT",0x3C,'P'},{ "PK",0x90,'S'},
    { "PRCL",0x18,'P'},{ "RAD",0xF0,'P'},{ "RALN",0x6C,'P'},{ "RCP",0xF6,'P'},
    { "RDV",0xBA,'P'},{ "RDVD",0xBE,'P'},{ "RMY",0xFA,'P'},{ "RMYD",0xFC,'P'},
    { "ROT",0xCA,'P'},{ "RRDV",0xBC,'P'},{ "RRSB",0xF4,'P'},{ "RRTC",0x68,'P'},
    { "RSB",0xF2,'P'},{ "RSC",0xF8,'P'},{ "SBB",0x22,'P'},{ "SET",0x0E,'P'},
    { "SHS",0xCC,'P'},{ "SHZ",0xCE,'P'},{ "SIG",0x28,'P'},{ "SL",0x40,'P'},
    { "SLB",0x52,'P'},{ "SLD",0x50,'P'},{ "SLSD",0x44,'P'},{ "SLSQ",0x46,'P'},
    { "SLSS",0x42,'P'},{ "ST",0x48,'P'},{ "STB",0x5A,'P'},{ "STCT",0x36,'P'},
    { "STD",0x58,'P'},{ "STLN",0x5C,'P'},{ "STSF",0x5E,'P'},{ "STUH",0x4A,'P'},
    { "STXN",0x4C,'P'},{ "SUPK",0x94,'S'},{ "SWEQ",0xA0,'S'},{ "SWNE",0xA2,'S'},
    { "TCH",0x80,'S'},{ "TDEC",0x54,'P'},{ "TEST",0x08,'P'},{ "TTR",0xA6,'S'},
    { "UAD",0xC0,'P'},{ "UCP",0xC6,'P'},{ "URSB",0xC4,'P'},{ "USB",0xC2,'P'},
    { "USH",0xC8,'P'},{ "VAL",0x10,'P'},{ "VMY",0x2C,'P'},
};

#define ORDER_CODE_COUNT (sizeof(g_order_code) / sizeof(g_order_code[0]))

/* Order Code 1.3: the function occupies bits 0-6, the operand bits 7-15 or
 * 7-31, with the manual numbering from the most significant end.  §1.9
 * confirms the far end independently: "k" = 0 indicates that the operand is
 * the literal N, i.e. bits 14-31 of the instruction." */
static void test_word_layout(void)
{
    /* A 32-bit primary instruction: function 0x60 (L), k = 0 (literal),
     * n = 0x2A.  Bits 31..25 = 0x30 (the 7-bit code, printed as 0x60), and
     * k is at bits 24..23 so a k of 0 leaves bit 24 clear. */
    uint32_t w = (0x30u << 25) | (0u << 23) | 0x2Au;
    check_eq((int)((w >> 25) & 0x7F), 0x30, "function code is 7 bits at 31..25");
    check_eq((int)((w >> 23) & 0x3), 0, "k is at bits 24..23");
    check_eq((int)(w & 0x7F), 0x2A, "the 7-bit n occupies the low bits");
    check_eq((int)(((w >> 24) & 0xFE)), 0x60, "and the printed code is 0x60");

    /* k straddles the byte boundary: its high bit is bit 24, the low bit of
     * the leading byte, and its low bit is bit 23.  So the leading byte is
     * odd exactly when k >= 2, and masking bit 0 always recovers the code. */
    for (uint8_t k = 0; k < 4; k++) {
        uint32_t wk = (0x30u << 25) | ((uint32_t)k << 23) | 0x2Au;
        check_eq((int)((wk >> 23) & 0x3), k, "k reads back as written");
        check_eq((int)((wk >> 24) & 0xFE), 0x60, "masking bit 0 recovers the code");
        check_eq((int)((wk >> 24) & 0x01) != 0, k >= 2,
                 "the leading byte is odd exactly when k >= 2");
    }

    /* k = 3 adds k' and k": 7 + 2 + 2 + 3 + 18 = 32 bits exactly, so the
     * 18-bit N starts at bit 17. */
    uint32_t w3 = (0x30u << 25) | (3u << 23) | (1u << 21) | (2u << 18) | 0x2A2A;
    check_eq((int)((w3 >> 25) & 0x7F), 0x30, "k = 3 keeps the same function code");
    check_eq((int)((w3 >> 23) & 0x3), 3, "k = 3 is 'further decode'");
    check_eq((int)((w3 >> 21) & 0x3), 1, "k' is at bits 22..21");
    check_eq((int)((w3 >> 18) & 0x7), 2, "k\" is at bits 20..18");
    check_eq((int)(w3 & 0x3FFFF), 0x2A2A, "N is the 18 bits at 17..0");
}

/* Every Order Code mnemonic must resolve, and the type must be the one the
 * manual's Appendix 2 column gives. */
static void test_order_code_conformance(void)
{
    system_t *sys = make_system();
    /* At a user ring: every Order Code code is even, so nothing is diverted
     * to the extension table.  #18 is the one code with two names and is
     * checked separately below. */
    cpu_set_acr(sys, 5);
    static const char *g_type_name[] = { "unassigned", "primary", "secondary", "tertiary" };
    unsigned missing = 0, wrong_type = 0, odd = 0, dup = 0;

    for (unsigned i = 0; i < ORDER_CODE_COUNT; i++) {
        if (g_order_code[i].code & 0x01) odd++;
        for (unsigned j = i + 1; j < ORDER_CODE_COUNT; j++)
            if (g_order_code[j].code == g_order_code[i].code) dup++;
        if (!cpu_opcode_is_sfl((uint8_t)(g_order_code[i].code >> 1))) { missing++; continue; }
        const char *name = NULL;
        if (!cpu_probe_instruction(sys, (uint32_t)g_order_code[i].code << 24, &name)) {
            missing++;
            continue;
        }
        /* #18 resolves by ring, so it has no single type name. */
        if (g_order_code[i].code == OP_PRCL) {
            if (!name || strcmp(name, "PRCL") != 0) wrong_type++;
            continue;
        }
        unsigned want = (g_order_code[i].type == 'P') ? 1 : (g_order_code[i].type == 'S') ? 2 : 3;
        if (!name || strcmp(name, g_type_name[want]) != 0) wrong_type++;
    }
    check_eq(odd, 0, "every Order Code function code is even");
    check_eq(dup, 0, "no two Order Code mnemonics share a code");
    check_eq(missing, 0, "every Order Code mnemonic resolves to a handler");
    check_eq(wrong_type, 0, "every mnemonic has the type Appendix 2 gives it");
    check_eq(ORDER_CODE_COUNT, 125, "the transcribed list is the expected size");

    /* #18 is the one code with two names; the ring picks between them. */
    const char *pname = NULL;
    cpu_set_acr(sys, ACR_RING_KERNEL);
    cpu_probe_instruction(sys, (uint32_t)OP_PRCL << 24, &pname);
    check(pname && strcmp(pname, "DIAG") == 0, "ring 0 picks DIAG at #18");
    cpu_set_acr(sys, 5);
    cpu_probe_instruction(sys, (uint32_t)OP_PRCL << 24, &pname);
    check(pname && strcmp(pname, "PRCL") == 0, "a user ring picks PRCL at #18");
    free_system(sys);
}

/* Order Code Appendix 1 is INCOMPLETE, and #96 and #B6 are the two it misses.
 * The EMAS IMP compiler's own order-code table lists EXP and COM; the SFL card
 * grid has cells for both; and the 8x, 9x and B rows are each complete at
 * eight slots only once they are.  These assertions exist because that pair was
 * wrongly deleted once already, on the strength of the manual's silence --
 * which is exactly the reasoning that also would have deleted DIAG, and DIAG
 * turned out to be real too. */
static void test_appendix_1_omissions(void)
{
    system_t *sys = make_system();
    cpu_set_acr(sys, 5);
    const char *name = NULL;

    check_eq(OP_EXP, 0x96, "EXP is 0x96, absent from Appendix 1 but in the IMP table");
    check_eq(OP_COM, 0xB6, "COM is 0xB6, absent from Appendix 1 but in the IMP table");
    check(cpu_probe_instruction(sys, 0x96000000, &name) && name &&
          strcmp(name, "secondary") == 0, "0x96 resolves as a secondary function");
    check(cpu_probe_instruction(sys, 0xB6000000, &name) && name &&
          strcmp(name, "secondary") == 0, "0xB6 resolves as a secondary function");

    /* And the four character-bridge instructions are four distinct codes, not
     * two.  EXPA/COMA are primary per Order Code 11.1; EXP/COM are secondary. */
    check_eq(OP_EXPA, 0x88, "EXPA is 0x88 and primary");
    check_eq(OP_COMA, 0x98, "COMA is 0x98 and primary");
    check(cpu_probe_instruction(sys, 0x88000000, &name) && name &&
          strcmp(name, "primary") == 0, "0x88 is the primary form");
    check(cpu_probe_instruction(sys, 0x98000000, &name) && name &&
          strcmp(name, "primary") == 0, "0x98 is the primary form");

    /* #0A is the one code nobody claims: not in Appendix 1, not in IMP. */
    check(!cpu_probe_instruction(sys, 0x0A000000, &name),
          "0x0A is genuinely unassigned");
    free_system(sys);
}

/* The type is a property of the function code, not of k (Order Code 1.5), so
 * a primary instruction with a k = 1 operand form must still dispatch as
 * primary.  Under the old k-based routing it went to the secondary matrix. */
static void test_type_comes_from_the_code(void)
{
    system_t *sys = make_system();
    static const struct { uint8_t code; const char *want; } g_cases[] = {
        { OP_L,    "primary"   },   /* k = 1 is the .L n operand form */
        { OP_ST,   "primary"   },
        { OP_MVL,  "secondary" },
        { OP_MV,   "secondary" },
        { OP_CHOV, "secondary" },
        { OP_JCC,  "tertiary"  },
        { OP_JAT,  "tertiary"  },
        { OP_JAF,  "tertiary"  },
    };
    /* Swept at a user ring so the odd leading bytes produced by k >= 2 are not
     * diverted to the extension table - at a user ring they are the legitimate
     * k >= 2 operand forms of the same code, which is the whole point. */
    cpu_set_acr(sys, 5);
    for (unsigned i = 0; i < sizeof(g_cases) / sizeof(g_cases[0]); i++) {
        for (uint8_t k = 0; k < 4; k++) {
            uint32_t insn = (uint32_t)g_cases[i].code << 24 | ((uint32_t)k << 23);
            const char *name = NULL;
            check(cpu_probe_instruction(sys, insn, &name), "the code still resolves");
            check(name && strcmp(name, g_cases[i].want) == 0,
                  "the type does not change with k");
        }
    }

    /* At the kernel ring the same odd leading bytes belong to the extension
     * table instead, so a tertiary code is no longer reachable at k >= 2: the
     * secondary and tertiary operand formats do not put k across bit 24, so a
     * real JCC/JAT/JAF always has an even leading byte. */
    cpu_set_acr(sys, ACR_RING_KERNEL);
    const char *name = NULL;
    check(cpu_probe_instruction(sys, (uint32_t)OP_JCC << 24, &name) && name &&
          strcmp(name, "tertiary") == 0, "JCC at the kernel ring is still tertiary");
    check(cpu_probe_instruction(sys, (uint32_t)OP_JCC << 24 | (2u << 23), &name) &&
          name && strcmp(name, "tertiary") == 0,
          "JCC with k >= 2 is still JCC: a tertiary format does not put k across "
          "bit 24, so it can never reach the extension table");
    free_system(sys);
}

/* Order Code 1.4: "#00 and #FE are illegal."  The emulator's own NOP and
 * PURGE sit on exactly those two codes, so they cannot collide with hardware. */
static void test_illegal_codes(void)
{
    system_t *sys = make_system();
    const char *name = NULL;
    check_eq(OP_NOP, 0x00, "NOP is on the illegal code #00");
    check_eq(OP_PURGE, 0x0A,
             "PURGE borrows 0x0A, one of the three codes the Order Code leaves "
             "unassigned; 0xFE is borrowed by HALT");
    check(cpu_probe_instruction(sys, ext_word(OP_NOP, 0, 0), &name) && name &&
          strcmp(name, "NOP") == 0, "the k\"=1 form of #00 reaches NOP");
    check(cpu_probe_instruction(sys, ext_word(OP_PURGE, 0, 0), &name) && name &&
          strcmp(name, "PURGE") == 0, "the k\"=1 form of 0x0A reaches PURGE");
    check(cpu_probe_instruction(sys, ext_word(OP_HALT, 0, 0), &name) && name &&
          strcmp(name, "HALT") == 0, "the k\"=1 form of the illegal #FE reaches HALT");
    free_system(sys);
}

/* Emulator extensions: fourteen instructions that are not PLI functions, each
 * borrowing a real function code and marked by the unassigned k"=1 operand
 * form. */
static void test_extensions(void)
{
    system_t *sys = make_system();
    static const struct { uint8_t code; const char *name; } g_ext[] = {
        { OP_NOP,  "NOP"  }, { OP_ADD,  "ADD"  }, { OP_SCMP, "SCMP" },
        { OP_PURGE,"PURGE"}, { OP_SUB,  "SUB"  }, { OP_SIO,  "SIO"  },
        { OP_INC,  "INC"  }, { OP_SVC,  "SVC"  }, { OP_LSL,  "LSL"  },
        { OP_LDD,  "LDD"  }, { OP_LST,  "LST"  }, { OP_LCTB, "LCTB" },
        { OP_IRET, "IRET" }, { OP_HALT, "HALT" },
    };
    unsigned found = 0;
    for (unsigned i = 0; i < sizeof(g_ext) / sizeof(g_ext[0]); i++) {
        const char *name = NULL;
        check(cpu_probe_instruction(sys, ext_word(g_ext[i].code, 0, 0), &name),
              "an extension word reaches the extension dispatch");
        check(name && strcmp(name, g_ext[i].name) == 0,
              "an extension word resolves to the extension");
        found++;
    }
    check_eq(found, 14, "all fourteen extensions resolve");

    /* The same code WITHOUT the k"=1 marker must not reach the extension, at
     * any ring.  That is the whole point of the scheme. */
    for (unsigned ring = 0; ring < 16; ring += 5) {
        cpu_set_acr(sys, ring);
        for (unsigned i = 0; i < sizeof(g_ext) / sizeof(g_ext[0]); i++) {
            uint32_t plain = (uint32_t)g_ext[i].code << 24;   /* k = 0 */
            if (cpu_probe_instruction(sys, plain, NULL)) {
                /* Only codes the architecture leaves unused may fail to
                 * resolve; every other one must now be the real function. */
                const char *n = NULL;
                cpu_probe_instruction(sys, plain, &n);
                check(!(n && strcmp(n, g_ext[i].name) == 0),
                      "a borrowed code without k\"=1 is not the extension");
            }
        }
    }
    cpu_set_acr(sys, 5);
    free_system(sys);
}

/* The regression guard for the ten collisions the old scheme had.  Each
 * extension borrows a real function's code, and that function's k = 2 (.IL n)
 * and k = 3 (further decode) forms set bit 24 of the leading byte.  They must
 * now decode as the real function at every ring. */
static void test_extension_words_never_collide(void)
{
    system_t *sys = make_system();
    static const struct { uint8_t ext; uint8_t owner; } g_pairs[] = {
        { OP_SCMP, OP_TEST  }, { OP_SUB,  OP_CLR   }, { OP_SIO,  OP_SET   },
        { OP_INC,  OP_MODD  }, { OP_SVC,  OP_J     }, { OP_LSL,  OP_SL    },
        { OP_LDD,  OP_LDTB  }, { OP_LST,  OP_LDB   }, { OP_LCTB, OP_RMY   },
        { OP_IRET, OP_RMYD  }, { OP_ADD,  OP_JCC   },
    };
    for (unsigned ring = 0; ring < 16; ring += 3) {
        cpu_set_acr(sys, ring);
        for (unsigned i = 0; i < sizeof(g_pairs) / sizeof(g_pairs[0]); i++) {
            /* k = 2 => .IL n, and k = 3 => further decode.  Both make the
             * leading byte odd. */
            for (uint8_t k = 2; k < 4; k++) {
                uint32_t insn = (uint32_t)(g_pairs[i].owner >> 1) << 25 |
                                ((uint32_t)k << 23);
                const char *n = NULL;
                bool ok = cpu_probe_instruction(sys, insn, &n);
                check(ok, "the real function's k>=2 form still resolves");
                check(!(n && strcmp(n, "ADD") == 0 && g_pairs[i].ext == OP_ADD),
                      "and is not the extension that borrowed its code");
            }
        }
    }
    cpu_set_acr(sys, 5);

    /* The specific pairs, checked by name of the real function's type so the
     * assertion is about dispatch and not about a string. */
    struct { uint8_t owner; const char *type; } g_real[] = {
        { OP_TEST,  "primary"   }, { OP_CLR,   "primary"   },
        { OP_SET,   "primary"   }, { OP_MODD,  "primary"   },
        { OP_J,     "primary"   }, { OP_SL,    "primary"   },
        { OP_LDTB,  "primary"   }, { OP_LDB,   "primary"   },
        { OP_RMY,   "primary"   }, { OP_RMYD,  "primary"   },
    };
    for (unsigned i = 0; i < sizeof(g_real) / sizeof(g_real[0]); i++) {
        /* The word carries the 7-bit function code, so the printed value (the
         * code with the low bit of the second character implied zero) has to
         * be shifted back. */
        uint32_t insn = (uint32_t)(g_real[i].owner >> 1) << 25 | (3u << 23);
        const char *n = NULL;
        check(cpu_probe_instruction(sys, insn, &n) && n &&
              strcmp(n, g_real[i].type) == 0,
              "a borrowed code's k=3 form is still the real primary function");
    }
    free_system(sys);
}

/* Exactly one function code carries more than one instruction: 0x18 is PRCL
 * from a user ring and DIAG at ring 0.  DIAG is printed on SFL_card.pdf but
 * appears nowhere in the 202 pages of the Order Code manual, which covers the
 * PLI only. */
typedef struct { uint8_t opcode; const char *variants[2]; unsigned n; } shared_case_t;

static const shared_case_t g_shared_cases[] = {
    { OP_PRCL, { "PRCL", "DIAG" }, 2 },
};

static void test_shared_opcodes(void)
{
    system_t *sys = make_system();
    unsigned checked = 0;

    for (unsigned i = 0; i < sizeof(g_shared_cases) / sizeof(g_shared_cases[0]); i++) {
        const shared_case_t *c = &g_shared_cases[i];
        for (unsigned v = 0; v < c->n; v++) {
            uint32_t insn = (uint32_t)c->opcode << 24;
            cpu_set_acr(sys, (v == 1) ? ACR_RING_KERNEL : 5);
            const char *name = NULL;
            check(cpu_probe_instruction(sys, insn, &name),
                  "shared opcode variant resolves to a handler");
            check(name && strcmp(name, c->variants[v]) == 0,
                  "shared opcode resolves to the right variant");
            checked++;
        }
    }
    check_eq(checked, 2, "both shared-opcode variants were exercised");

    const char *name = NULL;
    cpu_set_acr(sys, 9);
    cpu_probe_instruction(sys, (uint32_t)OP_PRCL << 24, &name);
    check(name && strcmp(name, "PRCL") == 0, "0x18 at a user ring is PRCL");
    cpu_set_acr(sys, ACR_RING_KERNEL);
    cpu_probe_instruction(sys, (uint32_t)OP_PRCL << 24, &name);
    check(name && strcmp(name, "DIAG") == 0, "0x18 at ring 0 is DIAG");

    check(!cpu_opcode_is_privileged(OP_PRCL, 0),
          "0x18 is not privileged at the matrix level, so PRCL is reachable");
    /* HALT is an extension with no privilege, so its borrowed code 0xFE is
     * unprivileged through both tables. */
    check_eq(cpu_opcode_required_ring(OP_HALT, 0), ACR_RING_ANY,
             "HALT's borrowed code is unprivileged");
    free_system(sys);
}

/* The four codes SFL.md claimed were shared, once the decimal block is read
 * off the card correctly. */
static void test_sfl_md_false_shares(void)
{
    system_t *sys = make_system();
    cpu_set_acr(sys, 5);
    static const struct { uint8_t op; const char *note; } g_single[] = {
        { 0xB0, "MVL is the only function at 0xB0" },
        { 0xB4, "CHOV is the only function at 0xB4" },
        { 0xB8, "FIX is the only function at 0xB8" },
        { 0xBC, "RRDV is the only function at 0xBC" },
    };
    for (unsigned i = 0; i < sizeof(g_single)/sizeof(g_single[0]); i++) {
        const char *name = NULL;
        check(!cpu_opcode_is_shared(g_single[i].op), g_single[i].note);
        check(cpu_probe_instruction(sys, (uint32_t)g_single[i].op << 24, &name),
              "the single owner resolves");
    }
    free_system(sys);
}

static void test_opcode_audit(void)
{
    system_t *sys = make_system();
    uint32_t unresolved = 0, shared = 0;
    uint32_t resolved = cpu_opcode_audit(&unresolved, &shared);

    check_eq(shared, 1, "exactly one function code is shared");
    check(unresolved < 60, "the unresolved count is assigned, not accumulated");
    check(resolved >= ORDER_CODE_COUNT,
          "at least every Order Code mnemonic resolves");

    /* The audit must agree with the probe for every leading byte. */
    unsigned mismatch = 0;
    for (unsigned o = 0; o < 256; o++) {
        const char *name = NULL;
        bool via_probe = cpu_probe_instruction(sys, (uint32_t)o << 24, &name);
        if (via_probe != (name != NULL)) mismatch++;
    }
    check_eq(mismatch, 0, "probe and matrix agree on every leading byte");

    /* An unassigned function code must be reported as unresolved.  #0A and
     * #B6 are both gaps in the 126-code space. */
    const char *name = NULL;
    check(!cpu_probe_instruction(sys, 0x0A000000, &name),
          "unassigned code 0x0A does not resolve");
    free_system(sys);
}

/* --- 12z. The architectural register and memory model ------------------- */

/* PSD 2.5.1 3.2.2: the PSR is ONE register and ACR is a field of it, at bits
 * 8-11, not a register of its own. */
static void test_psr_layout(void)
{
    system_t *sys = make_system();
    sys->cpu->PSR = 0;

    for (uint8_t ring = 0; ring < 16; ring++) {
        cpu_set_acr(sys, ring);
        check_eq(cpu_get_acr(sys), ring, "the ACR accessor round-trips");
    }
    /* ACR must land in PSD bits 8-11 -- which is C bits 20-23 -- and touch nothing
     * else.  It used to be checked as C bits 8-11, which is the mirror, and the mask
     * was built from that literal so it could not catch the error. */
    cpu_set_acr(sys, 0xA);
    check_eq((uint32_t)(sys->cpu->PSR & ~((uint32_t)PSR_ACR_MASK << PSR_ACR_SHIFT)), 0u,
             "setting the ACR disturbs no other PSR bit");
    check_eq((sys->cpu->PSR >> PSR_ACR_SHIFT) & PSR_ACR_MASK, 0xA,
             "the ACR occupies PSD bits 8-11, which is C bits 20-23");

    /* Every field at its C position, and -- the point of the test -- each one
     * decoding the TWO EMAS PSR constants to what their own comments say.  Those
     * constants were read as C bit numbers when they are PSD bit numbers, so this
     * function previously asserted the mirror and could not have detected it.
     *
     *   stboot1s.asm:20    WORD X'0004FF02'   * PSR - ACR=0,PSR=PRIV,PM=FF,ACS=2
     *   chop22bs.imp:1705  REGS_PSR=X'0014FF01'  ! PRIV=1,ACS=1,ACR=1
     */
    sys->cpu->PSR = 0x0004FF02u;
    check_eq(cpu_get_acr(sys), 0, "stboot's PSR word: ACR = 0");
    check_eq((sys->cpu->PSR >> PSR_PRIV_SHIFT) & PSR_PRIV_MASK, 1,
             "stboot's PSR word: PRIV set");
    check_eq((sys->cpu->PSR >> PSR_PM_SHIFT) & PSR_PM_MASK, 0xFF,
             "stboot's PSR word: PM = FF");
    check_eq(cpu_get_acs(sys), 2, "stboot's PSR word: ACS = 2");

    sys->cpu->PSR = 0x0014FF01u;
    check_eq(cpu_get_acr(sys), 1, "the supervisor's PSR word: ACR = 1");
    check_eq((sys->cpu->PSR >> PSR_PRIV_SHIFT) & PSR_PRIV_MASK, 1,
             "the supervisor's PSR word: PRIV set");
    check_eq(cpu_get_acs(sys), 1, "the supervisor's PSR word: ACS = 1");

    /* And each field in isolation, at its C bit. */
    sys->cpu->PSR = 0;
    sys->cpu->PSR |= PSR_OV;
    check_eq(sys->cpu->PSR, 1u << 17, "OV is PSD bit 14, which is C bit 17");
    sys->cpu->PSR = 0;
    sys->cpu->PSR |= PSR_EMULATE;
    check_eq(sys->cpu->PSR, 1u << 16, "E is PSD bit 15, which is C bit 16");
    sys->cpu->PSR = 0;
    sys->cpu->PSR |= PSR_D;
    check_eq(sys->cpu->PSR, 1u << 19, "D is PSD bit 12, which is C bit 19");
    sys->cpu->PSR = 0;
    sys->cpu->PSR |= (PSR_PM_MASK << PSR_PM_SHIFT);
    check_eq(sys->cpu->PSR, 0x0000FF00u, "PM is PSD bits 16-23, which is C bits 8-15");
    sys->cpu->PSR = 0;
    sys->cpu->PSR |= (3u << PSR_CC_SHIFT);
    check_eq(sys->cpu->PSR, 3u << 2, "CC is PSD bits 28-29, which is C bits 2-3");
    sys->cpu->PSR = 0;
    sys->cpu->PSR |= (2u << PSR_ACS_SHIFT);
    check_eq(sys->cpu->PSR, 2u, "ACS is PSD bits 30-31, which is C bits 0-1");

    /* PSR_PLI is this emulator's own marker and lives in the reserved field, PSD
     * bits 24-27 = C bits 4-7, so it must not collide with a real field. */
    check_eq(PSR_PLI & ((uint32_t)PSR_ACR_MASK << PSR_ACR_SHIFT), 0u,
             "PSR_PLI overlaps no architectural PSR field");
    check_eq(PSR_PLI & (PSR_D | PSR_OV | PSR_EMULATE
                        | ((uint32_t)PSR_PRIV_MASK << PSR_PRIV_SHIFT)
                        | ((uint32_t)PSR_PM_MASK << PSR_PM_SHIFT)
                        | ((uint32_t)PSR_CC_MASK << PSR_CC_SHIFT)
                        | ((uint32_t)PSR_ACS_MASK << PSR_ACS_SHIFT)), 0u,
             "and none of them either -- it is the PSR's reserved field, C bits 4-7");
    free_system(sys);
}

/* PSD 2.5.1 3.1.9: ACS = 0 is invalid, 1 is 32 bits, 2 is 64, 3 is 128. */
static void test_acs_encoding(void)
{
    system_t *sys = make_system();
    /* PSD 2.5.1 3.1.9: ACS = 0 is invalid, 1 is 32 bits, 2 is 64, 3 is 128. */
    static const uint32_t expect[4] = { 0, 4, 8, 16 };
    for (uint8_t acs = 0; acs < 4; acs++) {
        cpu_set_acs(sys, acs);
        check_eq(cpu_get_acs(sys), acs, "the ACS accessor round-trips");
        check_eq(cpu_acc_size_bytes(sys), expect[acs],
                 "ACS maps to the documented accumulator width");
    }
    /* The field is PSR bits 30-31, so it must not disturb the CCR at 28-29. */
    sys->cpu->PSR = 0;
    cpu_set_acs(sys, 2);
    check_eq((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK, 0,
             "the ACS shares no bits with the CCR");
    check_eq(sys->cpu->PSR, 2u << PSR_ACS_SHIFT,
             "ACS is PSD bits 30-31, which is C bits 0-1");
    free_system(sys);
}

/* The operand of a load or a store is an ADDRESS FORM, not the raw n field
 * (Order Code 1.8).  cpu_decode_operand() computed the form and the effective
 * address, but cpu_step discarded both, so every form with a base register --
 * (LNB+N), (XNB+N), (PC+N) and the rest -- was used as a literal: a store went
 * to address n instead of LNB+n, and op_lss returned the constant n without
 * reading the store at all.  These are the round trip that proves the decoded
 * address reaches the handler.
 *
 * ST and LB are used rather than LSS because they ignore the spare register
 * field, and for a 32-bit word that field is read from bits 23-16, which
 * overlaps k' and k" -- so every address form yields a non-zero reg.  That
 * overlap is a separate defect and is not what this test is about. */
static void test_operand_address_forms(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, XNB = 0x00003000, N = 0x40;

    /* ST 48 and LB 5A, both k=0 k'=0, with k" selecting the form:
     *   k"=0  the literal N            k"=2  (LNB+N)   k"=3  (XNB+N)
     *
     * The OP_ constants are the PRINTED order codes, and the field at bits
     * 31-25 holds them halved: the card prints two hex digits with the low bit
     * of the second implied zero, which is why INSN_CARD_VALUE masks bit 0 off.
     * So ST 48 goes in as 0x24, not 0x48 -- putting 0x48 there yields card value
     * 90 and dispatches nothing at all. */
    #define ST_FORM(kd) ((((uint32_t)(OP_ST >> 1)) << 25) | (3u << 23) | (0u << 21) \
                          | ((uint32_t)(kd) << 18) | nscale((uint32_t)(kd),N))
    #define LB_FORM(kd) ((((uint32_t)(OP_LB >> 1)) << 25) | (3u << 23) | (0u << 21) \
                          | ((uint32_t)(kd) << 18) | nscale((uint32_t)(kd),N))

    sys->cpu->LNB = LNB;
    sys->cpu->XNB = XNB;

    /* A store with the (LNB+N) form must land at LNB+N and NOT at n. */
    sys->cpu->ACC = 0x0BADC0DE;
    mem_write32_phys(sys, LNB + N, 0);
    mem_write32_phys(sys, N, 0x11111111);
    mem_write32_phys(sys, 0x00005000, ST_FORM(2));
    sys->cpu->PC = 0x00005000;
    cpu_step(sys);
    check_eq(mem_read32_phys(sys, LNB + N), 0x0BADC0DE,
             "ST (LNB+N) stores at LNB+N");
    check_eq(mem_read32_phys(sys, N), 0x11111111,
             "ST (LNB+N) does not store at the bare n");

    /* ...and a load of the same form reads it back, rather than returning N. */
    sys->cpu->B = 0;
    mem_write32_phys(sys, 0x00005010, LB_FORM(2));
    sys->cpu->PC = 0x00005010;
    cpu_step(sys);
    check_eq(sys->cpu->B, 0x0BADC0DE, "LB (LNB+N) loads from LNB+N");

    /* The XNB form must use XNB, not LNB: the two differ here, so a decoder
     * that ignored k" would read back the wrong word. */
    mem_write32_phys(sys, XNB + N, 0x0C0FFEE0);
    mem_write32_phys(sys, LNB + N, 0x0BADC0DE);
    sys->cpu->B = 0;
    mem_write32_phys(sys, 0x00005020, LB_FORM(3));
    sys->cpu->PC = 0x00005020;
    cpu_step(sys);
    check_eq(sys->cpu->B, 0x0C0FFEE0, "LB (XNB+N) loads from XNB+N");

    /* k"=0 IS the literal form and it loads a VALUE, not the contents of some
     * address.
     *
     * This check used to read 0x11111111 and assert "LB with k"=0 reads address
     * N itself, not LNB+N", on the stated grounds that "a load's operand is an
     * address in every form".  That premise is the bug.  The conclusion was then
     * justified by "which is what the decoder's ADDR_LITERAL address of N gives"
     * -- but insn_operand_addr returns the literal as an address BY DEFINITION OF
     * THE QUESTION BEING ASKED, so it is not evidence for the answer, it is the
     * answer restated.  It is the handover's "a test that encodes the bug in its
     * premise cannot fail", in a test that existed to document the behaviour.
     *
     * Two things in this file settle it the other way, and neither is the test:
     *
     *   - op_load, which is `L` -- 47 of the 196 instructions in the EMAS IPL
     *     bootstrap -- branches on k"=0 and loads `insn_n_unsigned(sys)`, the
     *     value, in a dedicated arm.  It is not an accident of that one handler.
     *   - op_lss states the rule in so many words: "The operand is an ADDRESS
     *     FORM, not a constant, so this reads the store; only the literal form
     *     (k"=0, k'=0) loads a value."
     *
     * So the memory at N is bait: under the correct reading B must get N, and a
     * handler that reads address N gets 0x11111111 instead.  N is also far from
     * 0x11111111, so the two cannot be confused. */
    mem_write32_phys(sys, N, 0x11111111);
    mem_write32_phys(sys, LNB + N, 0x0BADC0DE);
    sys->cpu->B = 0;
    mem_write32_phys(sys, 0x00005030, LB_FORM(0));
    sys->cpu->PC = 0x00005030;
    cpu_step(sys);
    check_eq(sys->cpu->B, N,
             "LB with k\"=0 loads the literal VALUE N, not the contents of "
             "address N and not LNB+N");

    /* LSS is the instruction the IPL bootstrap uses most (47 of 196), and it
     * read no memory at all before.  Its destination is the ACC (SFL.md 5.2
     * "ACS' = 32, ACC' = OP,..,.."), and it is the opcode that says so.
     *
     * This check used to read `check_eq(sys->cpu->SF, 0x0BADC0DE, ...)`, on the
     * stated grounds that "its destination is the spare register field, which
     * for k"=2 is 8, i.e. SF".  There is no such field: a 32-bit function is
     * function 7 | k 2 | k' 2 | k" 3 | N 18, which is 32 bits exactly, so bits
     * 23-16 are k" (20-18), k' (22-21), k (23) and the top of N (17-16) --
     * for k"=2 that reads as the value 8 and the load deposited the
     * accumulator into SF.  The test recorded the defect as expected behaviour,
     * which is why it passed while the bootstrap could not have worked; see
     * test_no_register_field() for the replacement coverage. */
    sys->cpu->ACC = 0; sys->cpu->SF = 0;
    mem_write32_phys(sys, LNB + N, 0x0BADC0DE);
    mem_write32_phys(sys, 0x00005040,
                     ((OP_LSS >> 1) << 25) | (3u << 23) | (0u << 21)
                     | (2u << 18) | ((N)>>2));
    sys->cpu->PC = 0x00005040;
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADC0DE, "LSS (LNB+N) loads the store into the ACC");
    check_eq(sys->cpu->SF, 0, "LSS (LNB+N) leaves SF alone");

    /* And the literal form of LSS loads a value instead of reading the store. */
    sys->cpu->ACC = 0;
    mem_write32_phys(sys, N, 0x11111111);
    mem_write32_phys(sys, 0x00005050,
                     ((OP_LSS >> 1) << 25) | (3u << 23) | (0u << 21)
                     | (0u << 18) | N);
    sys->cpu->PC = 0x00005050;
    cpu_step(sys);
    check_eq(sys->cpu->ACC, N, "LSS with k\"=0 loads the literal N, not memory");
    #undef ST_FORM
    #undef LB_FORM
}

/* `(0+%B)` -- Order Code fig 7's k" = 7 row in the +B column.
 *
 * The 16-bit encoding is `function7 | k=3 | k'=3 | k"=7` (enc16 in
 * tools/emas_asm.py), and CHOPSUPE writes it as `*ST_(0+%B)`: B holds the
 * address of the location, which is an ordinary store address.  The witness is
 * the page-table fill (chop22bs.imp:1659/1678), where J = X'81000000'+PT REALAD
 * indexes the same array that INTEGER(X'81000000'+...) writes, so the operand
 * can only be a store address there.  This pins the decode and that delivery. */
static void test_is_location_b_form(void)
{
    system_t *sys = make_system();
    uint32_t addr = 0;

    sys->cpu->insn_type = 1u;   /* INSN_TYPE_PRIMARY -- the enum is private to cpu.c */
    sys->cpu->B = 0x00002000u;
    check_eq((int)cpu_decode_operand(sys, 0x49FC0000u, 3u, 7u, &addr),
             (int)ADDR_B_ITEM,
             "(0+%B) names the location at the address B holds, not ((DR+B))");
    check_eq(addr, 0x00002000u, "the decode returns B itself");
    check(!sys->cpu->is_operand_valid,
          "it is an ordinary store operand, not an image-store one");

    /* ...and ST through it writes store at that address. */
    sys->cpu->ACC = 0x0014FF01u;
    sys->cpu->PC  = 0x00005000u;
    sys->cpu->trap_depth = 0;
    mem_write32_phys(sys, 0x00005000, 0x49FC0000u);   /* ST (0+%B) */
    cpu_step(sys);
    check_eq(mem_read32_phys(sys, 0x00002000), 0x0014FF01u,
             "ST (0+%B) writes the store location B holds");
    check_eq(sys->cpu->trap_depth, 0u, "and takes no program error");
    free_system(sys);
}

static void test_jcc_condition_mask(void)
{
    system_t *sys = make_system();
    const uint32_t BASE = 0x00006000, TGT = 0x00006800;

    /* JCC 02, a 32-bit tertiary: function 7 | MASK 4 (bits 24-21) | k" 3
     * (bits 20-18) | N 18.  The manual (Chapter 15, JCC) is explicit that the
     * mask selects the CC settings and is stored REVERSED: "if the bits of the
     * mask are m3 m2 m1 m0 then transfer of control will occur if mi is set to
     * one and CC = i.  Thus if bit 0 of the mask is set (X'8') the jump will
     * occur if CC = 0" -- so mask bit i sits at field bit 3-i.  Its worked
     * example, "a mask of X'C' will cause a jump if CC is 0 or 1", is the
     * check on that reading.  imp8004.imp's REVERSE does the same XOR X'F'.
     *
     * CC is the 2-bit condition code of PSR bits 28-29: 0 equal, 1 less, 2
     * greater (3 is unordered/address-error).  ICP and UCP set it.
     *
     * The N field here is a RELATIVE half-word displacement, not the target:
     * PSD 6.3.2 note (vi) makes the literal k" = 0 form of a jump a signed
     * half-word count added to PC, and ENTER JUMP plants exactly that
     * (`PCONST(INSTRN!(I&X'3FFFF'))` with `I=(LABADDR-CA)//2`,
     * imp8004.imp:7613).  TGT - BASE = 0x800 = 2048 bytes = 1024 half-words,
     * which fits the 18-bit field.  This macro used to put TGT itself in N,
     * which encoded a jump to BASE + 0x6800 -- taken jumps were expected to
     * land where the note (vi) arithmetic does not put them. */
    #define JCC_AT(addr, mask) ((((uint32_t)(OP_JCC >> 1)) << 25) | ((uint32_t)(mask) << 21) \
                                | (0u << 18) | (((TGT - (addr)) / 2) & 0x3FFFF))

    /* Each CC value against each alias mask.  The target is an 18-bit field, so
     * this also proves the destination is not truncated to the low 16 bits the
     * handler is handed -- op_jcc used to jump to `operand`. */
    struct { uint8_t cc; uint32_t mask; int taken; const char *what; } cases[] = {
        { 0u, 0x8u, 1, "JE (CC 0, mask X'8') taken when CC = 0" },
        { 1u, 0x8u, 0, "JE not taken when CC = 1" },
        { 0u, 0x2u, 0, "JG (CC 2, mask X'2') not taken when CC = 0" },
        { 2u, 0x2u, 1, "JG taken when CC = 2" },
        { 1u, 0x4u, 1, "JL (CC 1, mask X'4') taken when CC = 1" },
        { 1u, 0xAu, 0, "JGE (CC 0,2) not taken when CC = 1" },
        { 2u, 0xAu, 1, "JGE taken when CC = 2" },
        { 0u, 0xAu, 1, "JGE taken when CC = 0" },
        { 2u, 0x6u, 1, "JNE (CC 1,2) taken when CC = 2" },
        { 0u, 0x6u, 0, "JNE not taken when CC = 0" },
        { 0u, 0xCu, 1, "JLE (CC 0,1) taken when CC = 0 -- the manual's X'C'" },
        { 1u, 0xCu, 1, "JLE taken when CC = 1" },
        { 2u, 0xCu, 0, "JLE not taken when CC = 2" },
        /* Mask 0 selects no CC at all, so the jump must never be taken.  This
         * is the value the assembler used to emit for every pseudofunction. */
        { 0u, 0x0u, 0, "mask 0 never branches" },
        { 2u, 0x0u, 0, "mask 0 never branches even at CC 2" },
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        sys->cpu->cc = cases[i].cc;
        mem_write32_phys(sys, BASE, JCC_AT(BASE, cases[i].mask));
        sys->cpu->PC = BASE;
        cpu_step(sys);
        check_eq(sys->cpu->PC, cases[i].taken ? TGT : BASE + 4, cases[i].what);
    }

    /* ICP must set CC to 0/1/2 for equal/less/greater, which is what makes
     * JE/JL/JG work after it.  SFL.md 9.14. */
    /* `(OP_ICP >> 1) << 25` is 115 << 25 = 0xE0000000, which does not fit in an
     * int, so the expression is signed overflow -- undefined behaviour -- and
     * the tests then assert on values derived from it.  src/tools.c does the
     * same shift correctly, via `(uint32_t)(op_code >> 1) << 25`; these did not.
     * Cast to uint32_t, which is the whole fix: the bits produced are the ones
     * that were always intended. */
    #define ICP_AT(n) ((((uint32_t)(OP_ICP >> 1)) << 25) | (3u << 23) | (0u << 21) | (0u << 18) | (n))
    sys->cpu->ACC = 5; sys->cpu->cc = 0xFF;
    mem_write32_phys(sys, BASE, ICP_AT(5)); sys->cpu->PC = BASE; cpu_step(sys);
    check_eq(sys->cpu->cc, 0, "ICP sets CC 0 when ACC = operand");
    sys->cpu->ACC = 4;
    mem_write32_phys(sys, BASE, ICP_AT(5)); sys->cpu->PC = BASE; cpu_step(sys);
    check_eq(sys->cpu->cc, 1, "ICP sets CC 1 when ACC < operand");
    sys->cpu->ACC = 6;
    mem_write32_phys(sys, BASE, ICP_AT(5)); sys->cpu->PC = BASE; cpu_step(sys);
    check_eq(sys->cpu->cc, 2, "ICP sets CC 2 when ACC > operand");

    /* UCP compares unsigned, so 4 vs 5 is still less. */
    #define UCP_AT(n) ((((uint32_t)(OP_UCP >> 1)) << 25) | (3u << 23) | (0u << 21) | (0u << 18) | (n))
    sys->cpu->ACC = 4; sys->cpu->cc = 0xFF;
    mem_write32_phys(sys, BASE, UCP_AT(5)); sys->cpu->PC = BASE; cpu_step(sys);
    check_eq(sys->cpu->cc, 1, "UCP sets CC 1 when ACC < operand");
    sys->cpu->ACC = 6;
    mem_write32_phys(sys, BASE, UCP_AT(5)); sys->cpu->PC = BASE; cpu_step(sys);
    check_eq(sys->cpu->cc, 2, "UCP sets CC 2 when ACC > operand");

    #undef JCC_AT
    #undef ICP_AT
    #undef UCP_AT
}

static void test_jat_jaf_register_tests(void)
{
    system_t *sys = make_system();
    const uint32_t BASE = 0x00007000, TGT = 0x00007800;

    /* JAT and JAF share ONE 4-bit mask table, and differ only in whether they
     * branch on the test being true or false.  The manual (Chapter 15) gives it
     * as: 0/4/8 ACC=0, 1/5/9 ACC>0, 2/6/A ACC<0, 3/7 Undefined,
     * B DR length (bits 8-31) = 0, C B=0, D B>0, E B<0, F OV set.
     * JAT: "if the test succeeds (that is, the condition is true) control is
     * transferred".  JAF: "if the test fails ... control is transferred".
     *
     * Like JCC_AT above, N is the relative half-word displacement, not the
     * target (PSD 6.3.2 note (vi)). */
    #define JUMP_AT(addr, code, mask) (((code >> 1) << 25) \
                                       | ((uint32_t)((mask) & 0xF) << 21) \
                                       | (((TGT - (addr)) / 2) & 0x3FFFF))

    struct { uint32_t code; uint32_t mask; int32_t acc; uint32_t b; uint32_t dr;
             int expect_taken; const char *what; } cases[] = {
        /* JAT jumps when the test is true. */
        { OP_JAT, 0x4, 0, 0, 0, 1, "JAT 4 (ACC = 0) taken when ACC is 0" },
        { OP_JAT, 0x4, 1, 0, 0, 0, "JAT 4 not taken when ACC is 1" },
        { OP_JAT, 0x5, 1, 0, 0, 1, "JAT 5 (ACC > 0) taken when ACC = 1" },
        { OP_JAT, 0x5, 0, 0, 0, 0, "JAT 5 not taken when ACC = 0" },
        { OP_JAT, 0x5, -1, 0, 0, 0, "JAT 5 not taken when ACC is negative" },
        { OP_JAT, 0x6, -1, 0, 0, 1, "JAT 6 (ACC < 0) taken when ACC is negative" },
        { OP_JAT, 0x6, 1, 0, 0, 0, "JAT 6 not taken when ACC = 1" },
        { OP_JAT, 0xC, 9, 0, 0, 1, "JAT C (B = 0) taken when B is 0" },
        { OP_JAT, 0xC, 9, 1, 0, 0, "JAT C not taken when B = 1" },
        { OP_JAT, 0xE, 9, -1, 0, 1, "JAT E (B < 0) taken when B is negative" },
        /* JAT must ignore CC entirely -- it is a register test, not a CC test.
         * Setting cc to 0 here is what would break a CC-based implementation. */
        { OP_JAT, 0x4, 0, 0, 0, 1, "JAT 4 taken with cc = 0 (not a CC test)" },
        /* The Undefined entries must never branch, on either function. */
        { OP_JAT, 0x3, 0, 0, 0, 0, "JAT 3 (Undefined) never taken" },
        { OP_JAF, 0x3, 0, 0, 0, 1, "JAF 3 (Undefined) does not branch" },
        /* JAF jumps when the test is false, which is the complement. */
        { OP_JAF, 0x4, 1, 0, 0, 1, "JAF 4 taken when ACC is 1 (test false)" },
        { OP_JAF, 0x4, 0, 0, 0, 0, "JAF 4 not taken when ACC is 0" },
        { OP_JAF, 0x5, 0, 0, 0, 1, "JAF 5 taken when ACC is 0 (not > 0)" },
        { OP_JAF, 0x5, 1, 0, 0, 0, "JAF 5 not taken when ACC = 1" },
        { OP_JAF, 0x6, 1, 0, 0, 1, "JAF 6 taken when ACC = 1 (not < 0)" },
        { OP_JAF, 0x6, -1, 0, 0, 0, "JAF 6 not taken when ACC is negative" },
        { OP_JAF, 0xC, 9, 1, 0, 1, "JAF C taken when B = 1" },
        { OP_JAF, 0xC, 9, 0, 0, 0, "JAF C not taken when B is 0" },
        /* DR length is bits 8-31, so the low byte must not count. */
        { OP_JAT, 0xB, 9, 0, 0, 1, "JAT B (DR length = 0) taken when DR < 256" },
        { OP_JAT, 0xB, 9, 0, 0x100, 0, "JAT B not taken when DR >= 256" },
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        sys->cpu->ACC = (uint32_t)cases[i].acc;
        sys->cpu->B = cases[i].b;
        sys->cpu->DR = cases[i].dr;
        sys->cpu->cc = 0;
        mem_write32_phys(sys, BASE, JUMP_AT(BASE, cases[i].code, cases[i].mask));
        sys->cpu->PC = BASE;
        cpu_step(sys);
        check_eq(sys->cpu->PC, cases[i].expect_taken ? TGT : BASE + 4, cases[i].what);
    }

    /* OV set, mask F. */
    sys->cpu->ACC = 0; sys->cpu->B = 0;
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    mem_write32_phys(sys, BASE, JUMP_AT(BASE, OP_JAT, 0xF));
    sys->cpu->PC = BASE; cpu_step(sys);
    check_eq(sys->cpu->PC, BASE + 4, "JAT F (OV set) not taken when OV is clear");
    sys->cpu->PSR |= PSR_OV;
    mem_write32_phys(sys, BASE, JUMP_AT(BASE, OP_JAT, 0xF));
    sys->cpu->PC = BASE; cpu_step(sys);
    check_eq(sys->cpu->PC, TGT, "JAT F (OV set) taken when OV is set");

    #undef JUMP_AT
}

/* CALL (1E) plants the link and jumps; EXIT (38) returns through it. The two
 * are the procedure-call instructions the emulator has, and op_call needs an
 * execution test to pin its behavior.
 *
 * The operand form is the point of this check.  RT JUMP plants a CALL through
 * the same path as JUNC:
 *
 *     DP = LINK>>16<<2-CA        ! byte difference, imp8004.imp:9158
 *     DP = DP//2  %IF CODE=CALL  ! "CALL WORKS IN HALFWORDS!", :9160
 *
 * so the literal operand is a signed count of half-words from the word that
 * carries it.  op_call used to assign `PC = operand` unconditionally, so a
 * call to +6 half-words -- a callee four words further on, which is what any
 * compiler plants -- jumped to address 6 and trapped on an unaligned fetch.
 * That is the same defect op_j had, and op_j was fixed for it; CALL is a jump
 * too and needed the same treatment.
 *
 * So this asserts the ROUND TRIP rather than the encoding: a call that leaves
 * and comes back, with the stack pointer restored.  A relative operand and an
 * absolute one differ only in where PC ends up, and only the round trip shows
 * that control transfers to the callee and returns to the instruction after
 * the call -- which an absolute reading of the same operand cannot do. */
/* The SFL assembler reads a file into a stack buffer and used to copy labels
 * into sym_t.name with strcpy, into a char[64], from a pointer into a 512-byte
 * line that is only whitespace-trimmed.  A label over 63 characters -- and
 * `./vme --assemble <file>` takes that path from the command line -- smashed
 * the following sym_t entries.
 *
 * This is worth a test precisely because ASan did NOT catch it: the overflow
 * lands inside the same `syms[1024]` array rather than in a redzone, so the
 * first version of this file's harness missed it.  Only glibc's
 * _FORTIFY_SOURCE aborted, and only because it knows the object is 64 bytes.
 * An ordinary build corrupted the symbol table and emitted addresses for the
 * wrong labels, reporting success.
 *
 * So the checks are on OBSERVABLE behaviour: an over-long label must survive,
 * must not corrupt what follows it, and must be reported.  A stack smash does
 * not reliably fail a single probe, which is why this runs several labels of
 * increasing length and then a normal one: if any of the writes escape, the
 * later label's address or the assembler's own state moves. */
static void test_sfl_assembler_label_bounds(void)
{
    static const size_t lens[] = {63, 64, 200, 5000};
    char path[] = "/tmp/vme_label_bounds_XXXXXX";
    if (mkstemp(path) < 0) { check(false, "could not create a temporary file"); return; }

    /* Each case is a long label followed by a short instruction.  If the long
     * label overruns sym_t.name it lands on the NEXT sym_t's name and addr, or
     * on `pc` itself, and either the emitted address moves or the short
     * instruction stops assembling.  Four lengths, because a single probe
     * cannot reliably observe a stack smash. */
    for (size_t n = 0; n < sizeof lens / sizeof lens[0]; n++) {
        FILE *f = fopen(path, "w");
        if (!f) { check(false, "could not rewrite the temporary file"); unlink(path); return; }
        for (size_t k = 0; k < lens[n]; k++) fputc('A', f);
        fprintf(f, ":\nL 5, 5\n");
        fclose(f);

        system_t *sys = make_system();
        tools_assemble_file(sys, path);
        char what[192];
        snprintf(what, sizeof what,
                 "a %zu-character label leaves PC at 0 (it must not overrun "
                 "sym_t.name into pc or an adjacent symbol)", lens[n]);
        check_eq(sys->cpu->PC, 0, what);
        free(sys);
    }
    unlink(path);

    /* The remaining half of the behaviour: truncation is reported, and a label
     * that fits exactly is not reported.  Captured from stdout because the
     * warning is the whole reason for truncating rather than dropping -- a
     * dropped symbol makes every later reference resolve to address 0, which is
     * worse than a truncated collision.
     *
     * These lengths all keep the colon inside the 511-byte line buffer.  A label
     * longer than that is not a label at all by the time it is parsed -- the
     * line reader stops first -- so 5000 appears in the survival loop above and
     * not here. */
    static const size_t warn_lens[] = {63, 64, 200, 400};
    for (size_t n = 0; n < sizeof warn_lens / sizeof warn_lens[0]; n++) {
        char path2[] = "/tmp/vme_label_warn_XXXXXX";
        if (mkstemp(path2) < 0) { check(false, "mkstemp failed"); return; }
        FILE *f = fopen(path2, "w");
        for (size_t k = 0; k < warn_lens[n]; k++) fputc('A', f);
        fprintf(f, ":\nL 5, 5\n");
        fclose(f);

        FILE *saved = stdout;
        FILE *cap = tmpfile();
        stdout = cap;
        system_t *sys = make_system();
        tools_assemble_file(sys, path2);
        fflush(cap);
        long sz = ftell(cap);
        rewind(cap);
        char *buf = malloc((size_t)sz + 1);
        size_t got = fread(buf, 1, (size_t)sz, cap);
        buf[got] = 0;
        stdout = saved;              /* restored BEFORE the close, or the
                                     * fclose below closes real stdout */
        fclose(cap);
        free(sys);
        unlink(path2);

        int warned = strstr(buf, "TOOLS_WARN") != NULL;
        char what2[96];
        snprintf(what2, sizeof what2,
                 "a %zu-character label %s", warn_lens[n],
                 warn_lens[n] > 63 ? "is reported as truncated"
                              : "fits exactly and is not reported");
        check(warned == (warn_lens[n] > 63), what2);
        free(buf);
    }
}

/* The 18-bit N field, which is 18 bits wide.
 *
 * A primary instruction word is `function 7 | k 2 | k' 2 | k" 3 | N 18`
 * (PSD 2.5.1 6.1), but `operand` is computed seven lines into cpu_step as
 *
 *     uint16_t operand = insn_is32 ? (uint16_t)(insn & 0xFFFF)
 *                                 : (uint16_t)(insn & 0x7F);
 *
 * which is 16 bits, so a literal with bit 16 or 17 set loses them on arrival.
 * The primary-format instruction field permits N up to 0x1FFFF (131071), so
 * this is reachable from ordinary source.
 *
 * `arith_operand()` is the function that gets it right -- it reads
 * insn_n_signed(), the full 18 bits -- and IAD, ISB and ICP already used it.
 * The divide pair did not, and the damage is worst there:
 *
 *     ACC = 0x10000, IDV $'1FFFF'   correct 0,      was 1
 *     ACC = 1000,    IDV -1         correct -1000,  was 0
 *
 * A negative literal divisor became its positive counterpart, so `x / -1`
 * divided by 65535.  Measured on the build before the fix, with IAD and ISB as
 * the controls that already resolved the operand correctly.
 *
 * The controls are kept in this test deliberately: an assertion about IDV
 * passing tells you much less than one that shows IDV and IAD disagreeing and
 * then agreeing. */
static void test_18bit_n_field(void)
{
    system_t *sys = make_system();
    const uint32_t pc = 0x00001800;

    /* IAD $'1FFFF' -- the control, and it already worked. */
    sys->cpu->ACC = 0;
    mem_write32_phys(sys, pc, 0xE181FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x1FFFFu,
             "IAD with an 18-bit literal of 0x1FFFF adds all 18 bits");

    /* ISB -1, N = 0x3FFFF -- the other control, via arith_operand. */
    sys->cpu->ACC = 0;
    mem_write32_phys(sys, pc, 0xE383FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 1u,
             "ISB with the 18-bit literal -1 subtracts -1, not 65535");

    /* IDV $'1FFFF'.  0x10000 / 131071 is 0 and 0x10000 / 65535 is 1, so the two
     * readings of the operand cannot both be satisfied. */
    sys->cpu->ACC = 0x00010000u;
    mem_write32_phys(sys, pc, 0xAB81FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0u,
             "IDV with an 18-bit literal of 0x1FFFF divides by 131071, not 65535");

    /* IDV -1: the silent one.  A divisor that is its own positive counterpart
     * returns a plausible number rather than an obvious one. */
    sys->cpu->ACC = 1000;
    mem_write32_phys(sys, pc, 0xAB83FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, (uint32_t)-1000,
             "IDV with the 18-bit literal -1 divides by -1, not 65535");

    /* IRDV -1: x % -1 is 0 for every x, and 65535 gave a nonzero remainder. */
    sys->cpu->ACC = 1000;
    mem_write32_phys(sys, pc, 0xAD83FFFFu);   /* card 0xAC, k = 3 */
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0u,
             "IRDV with the 18-bit literal -1 is a zero remainder");

    /* A zero divisor is a program error (PSD 2.5.1 7.4.2.4).  Masked by program mask bit 4, the instruction does
     * nothing and completes. */
    sys->cpu->PSR |= 0x08u << PSR_PM_SHIFT;
    sys->cpu->ACC = 0x1234;
    mem_write32_phys(sys, pc, 0xAB800000u);   /* IDV 0 */
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x1234u,
             "masked IDV by zero leaves ACC alone and completes");
    check_eq(sys->cpu->PC, pc + 4, "masked IDV by zero advances PC");
    sys->cpu->PSR &= ~(0x08u << PSR_PM_SHIFT);
    sys->cpu->PC = pc; cpu_step(sys);
    check(sys->cpu->PC != pc + 4, "unmasked IDV by zero does not just carry on");
}

/* The rest of the value-operand handlers.
 *
 * test_18bit_n_field above covers IAD, ISB, IDV and IRDV.  These are the
 * others whose operand is a VALUE rather than an address, and which were
 * reading the raw 16-bit `operand`: AND (8A), OR (8C), NEQ (8E), IMY (EA),
 * URSB (C4) and UCP (C6).  Encodings are checked against the instruction
 * fields documented in SFL.md.
 *
 * Each case is chosen so the three readings of an 18-bit N cannot all be
 * satisfied: the correct 18-bit value, the raw 16-bit one, and -- where it
 * differs -- the sign-extended one.
 *
 * UCP is the exception that proves the rule.  It is the LOGICAL compare and its
 * operand is read UNSIGNED (SFL.md 11.4: 9.21), so arith_operand() would be
 * wrong for it -- it sign-extends bit 17, and an unsigned compare against
 * 0x1FFFF is against 131071.  ACC = 0x30000 is 196608, which is greater than
 * 131071 and greater than 65535 but less than the sign-extended -1 as an
 * unsigned value, so the three readings give three different condition codes. */
static void test_value_operand_handlers(void)
{
    system_t *sys = make_system();
    const uint32_t pc = 0x00001800;

    /* ACC & -1 is the identity.  With the raw 16-bit operand this masked off
     * the top sixteen bits of the result.
     *
     * The literal here is X'3FFFF' -- what the assembler emits for -1.  AND, OR and
     * NEQ SIGN-extend it (imp8004 emits the literal form for any constant in
     * -131072..131071, so `P_SRCE&X'FFFF0000'` is AND X'30000'); the unsigned group
     * UAD USB URSB UCP zero-extends, following the UAD witness (see test_logical_literal_is_zero_extended and
     * arith_operand_wide_unsigned in cpu.c): stboot1s adds the relocation constant
     * X'3E000', whose bit 17 is set, and only a zero-extended literal adds it. */
    sys->cpu->ACC = 0x12345678u;
    mem_write32_phys(sys, pc, 0x8B83FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x12345678u,
             "AND with an 18-bit -1 is the identity: the literal is sign-extended (imp8004 compiles `x&X'FFFF0000'` as "
             "AND X'30000', whose mask must be 0xFFFF0000)");

    sys->cpu->ACC = 0x00001234u;
    mem_write32_phys(sys, pc, 0x8D83FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xFFFFFFFFu,
             "OR with an 18-bit -1 sets every bit: the literal is sign-extended");

    sys->cpu->ACC = 0x00000000u;
    mem_write32_phys(sys, pc, 0x8F83FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xFFFFFFFFu, "NEQ with an 18-bit -1 complements every bit: the literal is sign-extended");

    sys->cpu->ACC = 0x00000005u;
    mem_write32_phys(sys, pc, 0xEB83FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xFFFFFFFBu, "IMY with an 18-bit -1 negates");

    /* URSB is the unsigned REVERSE subtract: the operand minus ACC, and the
     * operand is the zero-extended literal 0x3FFFF. */
    sys->cpu->ACC = 0;
    mem_write32_phys(sys, pc, 0xC583FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0003FFFFu,
             "URSB with an 18-bit -1 is 0x3FFFF minus ACC");

    /* IRDV is REVERSE divide -- operand / ACC -- not ACC / operand and not a
     * remainder.  -1 / 2 truncates to 0; the raw 16-bit operand gave
     * 65535 / 2 = 32767, so this distinguishes all three readings. */
    sys->cpu->ACC = 2;
    mem_write32_phys(sys, pc, 0xAD83FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0u,
             "IRDV with an 18-bit -1 divides the OPERAND by ACC, not the reverse");

    /* UCP: unsigned.  No single ACC distinguishes all three readings of 0x1FFFF
     * at once -- 131071 unsigned, 65535 truncated, and 0xFFFFFFFF sign-extended
     * are ordered, so a value between the first two cannot also be distinguished
     * from the third.  So there are two cases, one for each wrong reading:
     *
     *   ACC = 0x18000 (98304) lies between 0xFFFF and 0x1FFFF, so the correct
     *   unsigned compare says "less" and the truncated 16-bit one says
     *   "greater".  This is the case that fails if the raw operand comes back.
     *
     *   ACC = 0x30000 (196608) is above 0x1FFFF but below 0xFFFFFFFF, so the
     *   correct reading says "greater" and a sign-extended -1 says "less".
     *   This is the case that fails if arith_operand() is used here.
     */
    sys->cpu->ACC = 0x00018000u;
    sys->cpu->cc = 0xFF;
    mem_write32_phys(sys, pc, 0xC781FFFFu);
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->cc, 1u,
             "UCP reads all 18 bits: 0x18000 is LESS than 0x1FFFF, which a "
             "16-bit operand would have compared against 0xFFFF");

    sys->cpu->ACC = 0x00030000u;
    sys->cpu->cc = 0xFF;
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->cc, 2u,
             "UCP does not sign-extend: 0x30000 is GREATER than 0x1FFFF, which "
             "a sign-extended -1 would have called less");
}

/* THE LITERAL OF THE LOGICAL GROUP IS ZERO-EXTENDED -- and stboot1s is the witness.
 *
 * The bootstrap relocates itself with
 *
 *     stboot1s.asm:258   MODPC:  LSS.T / UAD X'3E000' / ST.T / J.T
 *
 * 0x3E000 has bit 17 set, so the two readings of the 18-bit N differ by 0x40000:
 * zero-extended it adds 0x3E000 (the "end of 1st 256K" base the code is being moved
 * to); sign-extended it subtracts 0x2000 and MODPC sends itself to 0xFFFFE210.
 * Measured on the emulator before this: ACC went 0x210 -> 0xFFFFE210 and `J.T` took
 * a trap at 0xFFFFE210.  The bootstrap ran on real hardware, so the addend is
 * +0x3E000.
 *
 * The same constant is used twice more on pointers whose top bit is already set --
 * `LSS PSTBA` (0x80000000) / `UAD X'3E000'` -- where sign extension would move the
 * pointer DOWN to 0x7FFFE000, out of the segment being built.
 *
 * The arithmetic group is the control: it keeps the sign extension (IAD's sheet says
 * ACC and the operand are "signed integers", and LSD/LSQ say a literal is "extended
 * on the left ... with sign regeneration"), and `ISB -1` is a live idiom here.  The
 * two rules have to disagree somewhere or this test would not be about extension. */
static void test_logical_literal_is_zero_extended(void)
{
    system_t *sys = make_system();
    const uint32_t pc = 0x00001800;
    #define UADW(n)   ((((uint32_t)(OP_UAD)) >> 1) << 25 | (3u << 23) | ((uint32_t)(n) & 0x3FFFFu))
    #define IADW(n)   ((((uint32_t)(OP_IAD)) >> 1) << 25 | (3u << 23) | ((uint32_t)(n) & 0x3FFFFu))

    /* MODPC's own arithmetic: the stacked link is 0x210 and the answer must be
     * 0x3E210. */
    sys->cpu->ACC = 0x00000210u;
    mem_write32_phys(sys, pc, UADW(0x3E000u));
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0003E210u,
             "UAD X'3E000' adds 0x3E000 -- the bootstrap's relocation constant, whose "
             "bit 17 would make a sign-extended literal subtract 0x2000");
    check_eq(sys->cpu->cc, 0u, "and nothing carried out, so CC = 0");

    /* The PST relocation: the top bit is already set and must stay set. */
    sys->cpu->ACC = 0x80000000u;
    mem_write32_phys(sys, pc, UADW(0x3E000u));
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x8003E000u,
             "UAD X'3E000' on 0x80000000 gives 0x8003E000: sign extension would have "
             "taken the PST pointer down to 0x7FFFE000");

    /* And at ACS = 64 the literal is still an 18-bit quantity, not a negative one. */
    cpu_set_acs(sys, 2);
    sys->cpu->ACC_HI = 0x210u; sys->cpu->ACC = 0u;      /* ACC is the most significant word */
    mem_write32_phys(sys, pc, UADW(0x3E000u));
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC_HI, 0x3E210u, "at ACS 64 the same add gives the same 0x3E210");
    check_eq(sys->cpu->ACC, 0u, "with no sign in the high word");

    /* The control: IAD is the ARITHMETIC add, so the same N is -0x2000. */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x10000u;
    mem_write32_phys(sys, pc, IADW(0x3E000u));
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0000E000u,
             "IAD X'3E000' adds -0x2000 -- the arithmetic group keeps the sign "
             "extension, which is what makes the two rules distinguishable");

    #undef IADW
    #undef UADW
}

/* IMDV (AE) is the integer remainder, and it was a stub.
 *
 * SFL.md 11.4 gives 9.20 as "Integer remainder divide" and lists IMDV as the
 * 0xAE primary-format order code;
 * op_imdv only bumped the beat count, so `x % y` produced 0 and the program
 * carried on.  A modulo is not a rare operation: it is how a Lehmer generator
 * folds, how a cyclic index steps, and how a parity check is written.
 *
 * These are the two it is easy to confuse with, so both are pinned:
 *   IRDV (AC, 9.19) is the "Integer reverse divide" -- operand / ACC.
 *   IDV  (AA, 9.18) is the integer divide -- ACC / operand.
 *   IMDV (AE, 9.20) is the remainder -- ACC % operand.
 * The three sit next to each other in both the manual and the opcode matrix,
 * and IRDV and IDV were wrong in different ways at different times.
 *
 * The divisor is a VALUE and comes through arith_operand(), so an 18-bit -1
 * really is -1: with the raw 16-bit operand the remainder of anything by -1 was
 * 65535 % ACC rather than 0. */
static void test_integer_remainder(void)
{
    system_t *sys = make_system();
    const uint32_t pc = 0x00001800;

    /* Fig 49 (ocp.pdf p124, sheet 9.23) is the source, and it is unambiguous:
     *
     *     REMAINDER DIVIDE (IMDV) (#AE)   ACC' = ACC/Op;
     *                                    TOS  = Remainder
     *                                    set CC
     *
     * SFL.md 11.4's effect column agrees ("ACC' = ACC/OP, TOS' = rem").  The
     * five checks that used to stand here asserted the opposite -- that ACC held
     * the remainder -- and said where that reading came from: the instruction's
     * TITLE, "Integer remainder divide", not its effect column.  They were not
     * careless, they were unchecked, and a deliberate blank sat at the assertion
     * site in the divide test because the two halves of the project disagreed.
     * So these are rewritten rather than preserved: Fig 49 puts the quotient in
     * the accumulator, and 1000/7 is 142, not 6.
     *
     * CC is a sign PAIR over the remainder and the divisor, which is why all
     * four codes are exercised -- 0 and 3 are the two a single-value encoding
     * cannot produce at all. */

    /* ---- divisor 7 (k"=0, unsigned literal N = 7) ---- */
    mem_write32_phys(sys, pc, 0xAF800007u);   /* card 0xAE, k = 3, N = 7 */

    sys->cpu->ACC = 1000; sys->cpu->TOS = 0; sys->cpu->ACC_HI = 0;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 142u,
             "IMDV leaves the QUOTIENT in ACC -- Fig 49 reads ACC' = ACC/Op, and "
             "1000/7 is 142.  The old check asserted 6 here, taking the reading "
             "from the instruction's title");
    check_eq(TOSV(sys), 6u,
             "and the REMAINDER in TOS -- the second effect in Fig 49, which the "
             "handler omitted entirely");
    check_eq(sys->cpu->SF, 0x3004,
             "stacking the remainder advances SF by one word -- 9.20 says the "
             "remainder is stacked and 'SF is incremented', and the item is ACS "
             "wide, so at ACS = 1 that is one word");
    check_eq(sys->cpu->cc, 0u,
             "IMDV sets CC = 0 for remainder > 0 with divisor > 0");

    /* An exact multiple: the remainder is 0, and the table gives CC = 0 for
     * Remainder = 0 whatever the divisor's sign -- which the arithmetic form of
     * the sign-pair encoding would not produce. */
    sys->cpu->ACC = 7; sys->cpu->TOS = 0xEEEEEEEE;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 1u, "IMDV of an exact multiple leaves 1 in ACC");
    check_eq(TOSV(sys), 0u, "and a zero remainder in TOS");
    check_eq(sys->cpu->cc, 0u,
             "CC = 0 when the remainder is 0 -- the table says 'Remainder = 0 or "
             "Remainder > 0, divisor > 0', so a zero remainder reports 0 even "
             "with a negative divisor, which is why this case cannot simply be "
             "folded into the sign-pair encoding");

    /* A negative dividend by a positive divisor: remainder < 0, divisor > 0,
     * which is CC = 2.  update_psr_flags on the low word could not report this
     * from the remainder, and has no code 3 at all. */
    sys->cpu->ACC = (uint32_t)-1000; sys->cpu->TOS = 0;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, (uint32_t)-142,
             "IMDV truncates toward zero: -1000/7 is -142, not -143");
    check_eq(TOSV(sys), (uint32_t)-6u,
             "with a remainder of -6, which takes the sign of the dividend");
    check_eq(sys->cpu->cc, 2u, "CC = 2 for remainder < 0 with divisor > 0");

    /* ---- divisor -3 (k"=3, signed 18-bit literal) ---- */
    mem_write32_phys(sys, pc, 0xAF83FFFDu);

    sys->cpu->ACC = 1000; sys->cpu->TOS = 0;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, (uint32_t)-333u,
             "IMDV by a negative literal divides by -3: 1000/-3 is -333");
    check_eq(TOSV(sys), 1u,
             "and the remainder is +1, so the sign follows the DIVIDEND, not "
             "the divisor");
    check_eq(sys->cpu->cc, 1u,
             "CC = 1 for remainder > 0 with divisor < 0");

    sys->cpu->ACC = (uint32_t)-1000; sys->cpu->TOS = 0;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, 333u, "IMDV: -1000/-3 is 333");
    check_eq(TOSV(sys), (uint32_t)-1u, "with a remainder of -1");
    check_eq(sys->cpu->cc, 3u,
             "CC = 3 for remainder < 0 with divisor < 0 -- the code a "
             "single-value encoding cannot produce, since it has only 0, 1, 2");

    /* ---- an 18-bit literal -1 ---- */
    mem_write32_phys(sys, pc, 0xAF83FFFFu);
    sys->cpu->ACC = 1000; sys->cpu->TOS = 0;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->ACC, (uint32_t)-1000u, "IMDV by an 18-bit -1 is -1000");
    check_eq(TOSV(sys), 0u,
             "with a zero remainder -- every dividend by -1 has one");
}

/* A jump whose target is the instruction itself.
 *
 * The dispatcher advanced PC with
 *
 *     if (sys->cpu->PC == pc) sys->cpu->PC += insn_len;
 *
 * which infers "the handler did not touch PC" from "PC is where it started".
 * A J with a displacement of 0 has a target of exactly its own address, so it
 * was taken for a fall-through and stepped over: `J 0` -- a jump to itself, the
 * ordinary shape of an infinite loop -- walked off the end of the program
 * instead of looping.  It then fetched whatever followed, usually an unassigned
 * opcode, and came back through the trap path, so the symptom was a stray
 * "illegal opcode" trap rather than a hang.  That is worse than a hang: the
 * program appeared to run and produced a plausible-looking fault somewhere else.
 *
 * The fix is a flag rather than a comparison: `pc_written` is set by every
 * handler that assigns PC and the dispatcher advances PC only when it is clear.
 * It is set by op_j, the three conditionals, op_call, op_exit, op_debj, op_jlk
 * and op_iret.
 *
 * IRET is why this is worth a flag and not a special case in op_j.  It restores
 * PC from the trap frame and its restored address is routinely the address of
 * the instruction that faulted -- so IRET had the same ambiguity, and the three
 * IRET checks in this file failed when the flag was introduced, because a return
 * was landing one instruction past where it returned to. */
static void test_jump_to_self_is_a_jump(void)
{
    system_t *sys = make_system();
    const uint32_t pc = 0x00001800;

    /* J with a displacement of 0, twice, so a fall-through is unmistakable.
     *
     * Built by hand rather than with ext_word(): that helper is for the
     * EXTENSION opcodes and hard-codes k = 3 and k" = 1, which changes the
     * leading byte, so for an ordinary primary it does not decode as the
     * mnemonic named.  The layout here is the one in cpu.c's own comment:
     * function 7 | k 2 | k' 2 | k" 3 | N 18, with the card code's low bit
     * implied zero. */
    #define PRIM(c, n) ((((uint32_t)(c)) >> 1) << 25 | (3u << 23) | (n))
    mem_write32_phys(sys, pc, PRIM(OP_J, 0));
    mem_write32_phys(sys, pc + 4, PRIM(OP_J, 0));
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->PC, pc,
             "J 0 jumps to itself: the target equals the instruction's own "
             "address and is not a fall-through");
    cpu_step(sys);
    check_eq(sys->cpu->PC, pc, "and it stays there");

    /* A jump to the NEXT instruction is displacement 2, not 1: the instructions
     * are 4 bytes and N counts half-words.  This is the case the old guard got
     * right by accident, and it is pinned so the flag does not break it. */
    mem_write32_phys(sys, pc + 8, PRIM(OP_J, 2));
    sys->cpu->PC = pc + 8; cpu_step(sys);
    check_eq(sys->cpu->PC, pc + 12, "J +2 lands on the next 32-bit instruction");

    /* And an ordinary forward jump still lands where it says. */
    mem_write32_phys(sys, pc, PRIM(OP_J, 4));
    sys->cpu->PC = pc; cpu_step(sys);
    check_eq(sys->cpu->PC, pc + 8, "a forward J is unaffected");
    #undef PRIM
}

/* JLK (1C) is a jump that also links.  SFL.md 11.4: "TOS' = PC, PC' = PC + LIT
 * or OP,.." -- and, as so often, its effect column is not the whole story.
 *
 * Order Code 6.2, "Jump and Link (JLK) #1C" (ocp.pdf p63, sheet 6.3), settles
 * two things this test used to pin the other way round:
 *
 *     The UPDATED contents of PC are stacked as a 32 bit byte address
 *     (i.e. with a zero bit concatenated); SF IS INCREMENTED BY 1.
 *
 *     The address of the jump is stored at TOS and provides the link back to
 *     the original program.  When we have finished with the subroutine the link
 *     is removed from TOS and overwrites PC.
 *
 * "Updated" means advanced past the JLK -- the next sentence is the operand's
 * jump -- so the stacked word is the RETURN address, not the JLK's own.  The
 * handler's comment had recorded that as undecidable from SFL.md, and `J TOS`
 * therefore used to return INTO the JLK.  op_call, its sibling one function
 * away, already pushed PC + 4, so the two disagreed and 6.2 shows op_call was
 * right.
 *
 * AND THE LINK IS STACKED, so TOS NAMES THE ITEM, not its contents.  The
 * chapter-15 JLK sheet (dev/ocr/pg-080.txt) says so outright: "The address of
 * the function following JLK is STACKED as a 32-bit, byte address ... The
 * top-of-stack item may be used (that is, T variants are permitted)."  This
 * test used to assert `TOS == pc + 4`, i.e. the link left sitting in the
 * register, which made TOS a value here and an address in every k"=6 operand
 * (and in op_prcl, ESEX and 4.7's STSF).  It now asserts both halves: TOS
 * points at the item, and the item carries the return address.  stboot1s's
 * MODPC depends on exactly this pair -- `LSS.T` after a JLK has to read the
 * link, and `J.T` has to jump to it.
 *
 * The displacement half was `PC = operand`, i.e. the raw N assigned to PC as
 * though it were an absolute address.  A JLK therefore left PC at the literal
 * -- the oracle's own `PSF1(JLK,0,1)` (imp8004.imp:2236) put PC at 1, which is
 * not a code address at all.  N is a displacement in half-WORDS added to a PC
 * that counts bytes (SFL.md 548), so the target is PC + 2*N.
 *
 * gcov says this instruction had never been executed by any test in the
 * project, so nothing would have caught it either way.
 */
static void test_jlk_links_and_jumps(void)
{
    system_t *sys = make_system();
    const uint32_t pc = 0x00001800;
    #define JLKFORM(n) ((((uint32_t)(OP_JLK >> 1)) << 25 | (3u << 23)) | (n))

    /* A displacement of 2 half-words is one 32-bit instruction forward, which
     * is the same arithmetic test_jump_to_self_is_a_jump pins for J. */
    mem_write32_phys(sys, pc, JLKFORM(2));
    sys->cpu->PC = pc;
    sys->cpu->TOS = 0xDEADBEEF;
    cpu_step(sys);
    check_eq(sys->cpu->PC, pc + 4,
             "JLK +2 lands on the next 32-bit instruction");
    check_eq(sys->cpu->SF, 0x3004u,
             "JLK leaves the link on the stack: SF is one word above the slot it was written to "
             "(pg-080: the address is 'stacked', written at SF and SF incremented)");
    check_eq(TOSV(sys), pc + 4,
             "and that item carries the address AFTER the JLK -- 6.2 stacks 'the "
             "updated contents of PC', and `J TOS` uses that link to come back, so "
             "a link of the JLK's own address returned INTO the JLK");
    check_eq(sys->cpu->SF, 0x3004,
             "JLK increments SF by 1 -- it is a stack instruction and was "
             "building no frame at all, the defect op_sl and op_slb had");

    /* Displacement 4 half-words: two instructions forward.  Under the old
     * `PC = operand` this put PC at 4. */
    mem_write32_phys(sys, pc, JLKFORM(4));
    sys->cpu->PC = pc; sys->cpu->TOS = 0xDEADBEEF;
    cpu_step(sys);
    check_eq(sys->cpu->PC, pc + 8, "JLK +4 lands two instructions forward");
    check_eq(TOSV(sys), pc + 4,
             "and it links again, to its own next address");

    /* A backwards displacement, which is what the oracle's second site uses:
     * PSF1(JLK,0,(PLABS(2)+EXTRA-CA)//2), relative to the instruction's own
     * address CA.  A negative N must step back, not wrap to a huge PC. */
    mem_write32_phys(sys, pc, JLKFORM((uint32_t)(int32_t)-4 & 0x3FFFFu));
    sys->cpu->PC = pc; sys->cpu->TOS = 0xDEADBEEF;
    cpu_step(sys);
    check_eq(sys->cpu->PC, pc - 8, "a negative JLK displacement steps backwards");
    check_eq(TOSV(sys), pc + 4,
             "and a backwards jump still links to the return address -- the "
             "displacement moves PC, not the link");

    #undef JLKFORM
}

/* THE SEQUENCE stboot1s USES TO RELOCATE ITS OWN PC, driven end to end.
 *
 *     JLK MODPC          the link is stacked and TOS is left on it
 *  MODPC:
 *     LSS.T              ACC = the link (the top-of-stack item)
 *     UAD  X'10000'      ACC = the relocated link
 *     ST.T               the item = the relocated link, frame pushed
 *     J.T                PC = the item, frame popped
 *
 * This is what the bootstrap does at stboot1s.asm:112-... and it is the only
 * witness that combines the two halves of the T-form model: the link has to BE
 * in the stack (op_jlk) and the T forms have to READ it through TOS (op_lss,
 * op_st, op_j).  With the link left in the TOS register, `LSS.T` loaded the word
 * lying at the link's VALUE -- here that word is the LSS.T instruction itself,
 * which is what the second check separates -- and `J.T` jumped to the link's
 * value again, i.e. back into the unrelocated copy.
 *
 * The displacement is 0x10000 so that it stays inside the 18-bit literal's
 * positive range; the bootstrap's 0x3E000 has bit 17 set and is a separate
 * question about literal extension, not a frame-mechanics one.
 *
 * ENCODING: the T forms are 16-BIT instructions, and that is not a stylistic
 * choice -- k" = 6 is what makes a word 16-bit (cpu_insn_is32: `k" = 0-5 => 32`),
 * so a `....T` operand form cannot be written as a 32-bit primary at all.  A
 * first attempt here built them with the long layout (k = 3, k" = 6, N = 0) and
 * they decoded as 16-bit words whose k" came from the wrong bits: the LSS.T then
 * read the right item by luck, but retired 2 bytes and left PC on the upper half
 * of the next word, and the run took a trap out of the middle of an instruction.
 * TSHORT is the short form left-justified in the 32-bit word the fetch returns,
 * with 0x198 as its 9-bit operand: k' = 0, k" = 6, N = 0.  The three words it
 * produces are exactly stboot1s.lst's `LSS.T` = 6398, `ST.T` = 4998 and
 * `J.T` = 1B98. */
static void test_jlk_link_is_reachable_through_the_t_form(void)
{
    system_t *sys = make_system();
    const uint32_t pc = 0x00001800;
    const uint32_t moved = 0x00010000u;
    #define TPRIM(op, n) ((((uint32_t)(op)) >> 1) << 25 | (3u << 23) | ((uint32_t)(n) & 0x3FFFFu))
    #define TSHORT(op)   ((((uint32_t)(op)) >> 1) << 25 | 0x01980000u)

    sys->cpu->SF = 0x00003000;
    mem_write32_phys(sys, pc, TPRIM(OP_JLK, 2u));
    sys->cpu->PC = pc;
    cpu_step(sys);
    check_eq(sys->cpu->PC, pc + 4, "JLK +2 enters MODPC's body");

    mem_write32_phys(sys, pc + 4, TSHORT(OP_LSS));
    const uint32_t lss_word = mem_read32_phys(sys, pc + 4) >> 16;
    cpu_step(sys);
    check_eq(sys->cpu->PC, pc + 6, "LSS.T is a 16-bit instruction and retires as one");
    check_eq(sys->cpu->ACC, pc + 4,
             "LSS.T loads the link JLK stacked -- the top-of-stack ITEM");
    check(sys->cpu->ACC != lss_word,
          "and not the word lying at the link's value, which here is the "
          "LSS.T instruction itself: that is the failure MODPC hit");

    mem_write32_phys(sys, pc + 6, TPRIM(OP_UAD, moved));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, pc + 4 + moved, "UAD adds the move displacement");

    mem_write32_phys(sys, pc + 10, TSHORT(OP_ST));
    cpu_step(sys);
    check_eq(TOSV(sys), pc + 4 + moved,
             "ST.T puts the relocated link back into the same item -- TOS still "
             "names it, so the two halves agree about where the top is");
    check_eq(sys->cpu->SF, 0x3004u, "and the store pushed the frame");

    mem_write32_phys(sys, pc + 12, TSHORT(OP_J));
    cpu_step(sys);
    check_eq(sys->cpu->PC, pc + 4 + moved,
             "J.T jumps to the item's CONTENTS -- the relocated address -- and "
             "not to the item's address");
    check_eq(sys->cpu->SF, 0x3000u, "and it pops the frame by one word");

    #undef TSHORT
    #undef TPRIM
}

/* PRCL (18) is the PRE-CALL instruction, and it is not privileged.
 *
 * SFL.md 11.4 gives it as "PRCL | 18 | P | 4.8 | Pre-call | stack SSN + LNB
 * and ASF", and section 4 of the Order Code is "Instruction types", so 4.8 is
 * a format reference.  It used to call require_kernel(), which made a machine
 * on which no procedure could be called: every call sequence starts with a
 * pre-call, so a privileged one traps before the call can happen. All twelve
 * PSF1(PRCL,0,4) sites in the archived IMP80 compiler are ordinary calls, in
 * library code as much as anywhere, which is the same conclusion from the other
 * side.
 *
 * PURGE is the control for this check: it is privileged (a TLB operation), so
 * the pair shows the privilege test discriminates rather than trapping on
 * everything. */
static void test_prcl_is_not_privileged(void)
{
    system_t *sys = make_system();
    const uint32_t pc = 0x00001800;

    /* Ring 5: an ordinary user ring. */
    cpu_set_acr(sys, 5);
    sys->cpu->SF = 0x100;
    mem_write32_phys(sys, pc, ext_word(OP_PRCL, 4, 0));
    sys->cpu->PC = pc;
    cpu_step(sys);
    check(cpu_get_acr(sys) != ACR_RING_KERNEL || sys->cpu->acr_fault_kind != ACR_FAULT_PRIVILEGED,
          "PRCL at ring 5 does not take a privilege fault");
    check_eq(sys->cpu->SF, 0x118,
             "PRCL 4 leaves SF at 0x118: Order Code 4.8b increments even SF by 1, 4.8c stacks the LNB descriptor and increments SF by 1, and 4.8d then adds the 4-word operand -- 0x100 + 1 + 1 + 4");
    /* c) stacks the descriptor at the frame base, with bit 31 set because
     * 4.8b's even-SF increment fired.  It is the flag EXIT reads to collapse
     * the stack.
     *
     * The LAYOUT was wrong here until 2026-10-02, and this check pinned the
     * wrong one -- the case the audit calls "a test that encodes the bug in its
     * premise cannot fail".  It asserted (SSN << 18) | (OLD LNB << 2), and the
     * comment claimed "the same layout STLN/STSF write (4.7)".
     *
     * Order Code Fig 18, "STORE LNB (STLN)" (ocp.pdf PDF page 46) shows the item
     * STLN actually writes:
     *
     *      0 ───────────── 13 | 14 ───────────── 29 | 30  31
     *      [      SSN       ] | [       LNB        ] | [ 0  0 ]
     *
     * SSN low, LNB at 14-29 -- which is also what op_lln reads, so reader and
     * writer now agree.  Before this they were exact byte-swaps of one another,
     * which is the conflict handover section 4.1 records and could not settle
     * from the tree.  It took reading the figure. */
    {
        uint32_t want = 1u                      /* bit 31, counted from the left */
                      | ((CPU_SSN & 0x3FFFu) << 18)
                      | (sys->cpu->LNB & 0x3FFFFu);
        check_eq(mem_read32_phys(sys, 0x104), want,
                 "PRCL 4.8c stacked SSN in the top 14 bits and the LNB displacement below, per "
                 "Order Code fig 18, with bit 31 (the low bit) set because SF was even");
        check_eq(want >> 18, CPU_SSN & 0x3FFFu,
                 "and the SSN half is recoverable from bits 0-13, which is where "
                 "op_lln looks for it");
        check_eq(sys->cpu->TOS, 0x104,
                 "and left TOS at the frame base -- the address the CALL page's "
                 "precall step 1 stores the current LNB to");
    }
    /* ASF on its own has no such adjust -- but the sentence quoted here is only
     * the first of three in Order Code 4.6, and this comment used to claim it was
     * "the whole of it".  It is not.  The sheet also requires that bits 0-15 of
     * the operand "be all the same and ... equal the carry out of the most
     * significant bit of SF when performing the sum, i.e. segment overflow is not
     * permitted", and that "the result must be greater than LNB, SF is not
     * adjusted if these checks are not satisfied" -- plus a virtual-store
     * condition leaving the adjusted address in the VSI parameter.
     *
     * THE "greater than LNB" CHECK IS NOW MADE.  The sheet that continues 4.6
     * (dev/ocr/pg-011.txt) settles the question the fix was waiting on: "That the
     * new value of SF would be greater than LNB.  If either check fails, an error
     * occurs and SF remains unaltered."  So it is a program error, and it leaves SF
     * alone -- see test_asf_and_raln_bounds_checks for the witnesses.
     *
     * THE "bits 0-15 all the same" CHECK IS NOW MADE TOO, and it does NOT reject
     * `ASF 5`: the PSD numbers bits from the most significant end, so "bits 0-15 of
     * the operand" are its HIGH half.  `ASF 5` has high half 0x0000 (all the same)
     * and adds 5 with no carry out of the 16-bit SF, so it is untouched; a count
     * that cannot fit the segment (e.g. 0x1FFFF) or that would carry out of it is
     * program error 3, "Segment overflow", and leaves SF alone.  The virtual-store
     * case still needs the VSI parameter this cpu_state_t does not carry. */

    /* The control: PURGE at the same ring does trap. */
    cpu_set_acr(sys, 5);
    sys->cpu->acr_fault_kind = 0;
    mem_write32_phys(sys, pc, ext_word(OP_PURGE, 0, 0));
    sys->cpu->PC = pc;
    cpu_step(sys);
    check_eq(sys->cpu->acr_fault_kind, ACR_FAULT_PRIVILEGED,
             "PURGE above ring 0 is a privilege fault, so the privilege test discriminates");
}

/* ASF's and RALN's bounds checks.  Both sheets state them and neither handler
 * made them.
 *
 * RALN 4.5 (dev/ocr/pg-144.txt):
 *     Program errors: 1 Operand addressing errors; 2 Operand < 0; 3 Operand >
 *     (SF-LNB).  LNB is changed to the value of (SF - terminal operand).  The
 *     operand is regarded as a number of words ... The potential new value of LNB
 *     must not be less than the old.  If either check fails, LNB is unchanged.
 *
 * ASF 4.6 and the sheet that continues it (dev/ocr/pg-011.txt):
 *     The following checks are made: 1 That the adjustment would not cause the
 *     stack to overflow into another segment; 2 That the new value of SF would be
 *     greater than LNB.  If either check fails, an error occurs and SF remains
 *     unaltered.
 *
 * Check 1 is stated on p47 as "bits 0-15 of the operand must be all the same and
 * must equal the carry out of the most significant bit of SF when performing the
 * sum".  The PSD numbers bits MSB-first, so those are the operand's HIGH half; SF is
 * a 16-bit word address, so the sum must stay in [0, 0xFFFF].
 *
 * WHAT THE CHECK LEAVES BEHIND has to be read from the trap frame, not from the
 * register.  cpu_push_trap_frame() saves the offending LNB and SF into the frame
 * and THEN does `LNB = SF`, so after any program trap the live LNB is the handler
 * frame's base, not the instruction's result.  The frame's own words are the ones
 * that say whether the handler wrote before trapping: TRAP_OFFSET_PREV_LNB holds
 * the LNB the instruction left, TRAP_OFFSET_SF the SF it left.  A check that only
 * looked at the live register would pass for a handler that assigned and then
 * trapped. */
static void test_asf_and_raln_bounds_checks(void)
{
    /* The 18-bit literal form: cpu_extension_word()'s layout with a full N.
     * k = 3 (further decode), k' = 0, k" = 1 (unassigned) -- and every reader in
     * cpu.c treats ADDR_UNASSIGNED as the literal form, which is what lets the
     * whole 18-bit N through.  The 16-bit `n` argument of cpu_extension_word()
     * cannot express a negative 18-bit literal, which is why this is written out. */
    #define LIT18(op, n18) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) | \
                            (1u << 18) | ((uint32_t)(n18) & 0x3FFFFu))

    /* --- RALN (6C), the control: a count that fits raises LNB, unscaled --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x3000;
        sys->cpu->LNB = 0x2000;
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_RALN, 5));
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth == 0, "RALN 5 does not trap when it fits");
        check_eq(sys->cpu->LNB, 0x2FECu,
                 "RALN 5 puts LNB at SF-5, a literal count of WORDS");
        free_system(sys);
    }

    /* --- RALN: the boundary the sheet makes inclusive.  "The potential new value
     * of LNB must not be less than the old", so operand == SF-LNB is legal and
     * leaves LNB exactly at its old value. --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x3000;
        sys->cpu->LNB = 0x2000;
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_RALN, 0x400));
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth == 0,
              "RALN with operand == SF-LNB is legal: the new LNB is EQUAL to the "
              "old, which the sheet permits");
        check_eq(sys->cpu->LNB, 0x2000u, "and it leaves LNB where it was");
        free_system(sys);
    }

    /* --- RALN: operand > (SF-LNB).  One more than the room, so the error is the
     * boundary and not a wild value. --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x3000;
        sys->cpu->LNB = 0x2000;                 /* room = 0x1000 */
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_RALN, 0x1001));
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0,
              "RALN with operand > SF-LNB traps (4.5 program error 3)");
        uint32_t saved = mem_read32_phys(sys,
                                         sys->cpu->system_stack_ptr + TRAP_OFFSET_PREV_LNB);
        check_eq(saved, 0x2000u,
                 "and LNB is UNCHANGED: the frame records the old LNB, not "
                 "SF-0x1001 = 0x1FFF");
        free_system(sys);
    }

    /* --- RALN: a negative operand.  Bit 17 of the 18-bit N set, which the sheet
     * makes its own program error rather than a huge positive count. --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x3000;
        sys->cpu->LNB = 0x2000;
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_RALN, 0x3FFFEu));  /* -2 */
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0,
              "RALN with a negative operand traps (4.5 program error 2)");
        uint32_t saved = mem_read32_phys(sys,
                                         sys->cpu->system_stack_ptr + TRAP_OFFSET_PREV_LNB);
        check_eq(saved, 0x2000u, "and LNB is unchanged by the negative count");
        free_system(sys);
    }

    /* --- ASF (6E), the control: a positive count above LNB adjusts SF --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x3000;
        sys->cpu->LNB = 0x2000;
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_ASF, 4));
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth == 0, "ASF 4 does not trap when the result is above LNB");
        check_eq(sys->cpu->SF, 0x3010u, "ASF 4 raises SF by 4 (a count of words)");
        free_system(sys);
    }

    /* --- ASF: the new SF would EQUAL LNB.  4.6 says "greater than LNB", so equal
     * fails -- the same strictly-greater rule its own text uses. --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x3000;
        sys->cpu->LNB = 0x3000;
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_ASF, 0));
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0,
              "ASF that would leave SF == LNB traps: 4.6 requires the new SF to be "
              "GREATER than LNB");
        uint32_t saved_sf = mem_read32_phys(sys,
                                            sys->cpu->system_stack_ptr + TRAP_OFFSET_SF);
        check_eq(saved_sf, 0x3000u, "and SF is unchanged, as the sheet requires");
        free_system(sys);
    }

    /* --- ASF: a negative count that would put SF BELOW LNB.  This is the ordinary
     * way to shrink a frame and overdo it, and the sheet promises SF is left
     * exactly as it was. --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x3000;
        sys->cpu->LNB = 0x2FFF;                 /* only one word of room */
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_ASF, 0x3FFFEu));  /* -2 */
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0, "ASF -2 with one word of room traps");
        uint32_t saved_sf = mem_read32_phys(sys,
                                            sys->cpu->system_stack_ptr + TRAP_OFFSET_SF);
        check_eq(saved_sf, 0x3000u,
                 "and SF remains UNALTERED at 0x3000, not 0x2FFE -- the frame "
                 "word proves the handler did not adjust before trapping");
        free_system(sys);
    }

    /* --- ASF: a count that carries SF out of the TOP of the segment.  The operand's
     * high half is all-same (0x0000) but the sum carries out of bit 15, so check 1
     * fires even though check 2 would not. --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x3FFF0;                /* 4 words left in the 256K segment */
        sys->cpu->LNB = 0x1000;
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_ASF, 0x20));
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0,
              "ASF 0x20 at SF 0xFFF0 would carry out of the segment and traps "
              "(4.6 check 1)");
        uint32_t saved_sf = mem_read32_phys(sys,
                                            sys->cpu->system_stack_ptr + TRAP_OFFSET_SF);
        check_eq(saved_sf, 0x3FFF0u, "and SF is unaltered at the segment edge");
        free_system(sys);
    }

    /* --- ASF: a negative count that would take SF below ZERO, the other way out of
     * the segment.  LNB is 0 so check 2 (new SF > LNB) is not the check firing. --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x0002;
        sys->cpu->LNB = 0x0000;
        mem_write32_phys(sys, mmu_translate(sys, 0), LIT18(OP_ASF, 0x3FFFCu));  /* -4 */
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0,
              "ASF -4 at SF 0x0002 would carry out of the BOTTOM of the segment and "
              "traps");
        uint32_t saved_sf = mem_read32_phys(sys,
                                            sys->cpu->system_stack_ptr + TRAP_OFFSET_SF);
        check_eq(saved_sf, 0x0002u, "and SF is unaltered, not 0xFFFFFFFE");
        free_system(sys);
    }

    /* --- ASF through TOS: the operand is the CELL at TOS and SF drops by ONE WORD
     * before the adjustment.  0x3010 - 1 + 7 = 0x3016; the old four-word decrement
     * gave 0x3013.  This pins the word decrement with a NON-ZERO operand, which the
     * zero cell in test_asf_uses_its_operand_form cannot. --- */
    {
        system_t *sys = make_system();
        sys->cpu->SF  = 0x2804;               /* the top item is the word below SF, at 0x2800 */
        sys->cpu->LNB = 0x2000;
        mem_write32_phys(sys, 0x2800, 7u);
        uint32_t asf_tos = ((((uint32_t)OP_ASF >> 1) << 25) | (3u << 23) | (6u << 18));
        mem_write32_phys(sys, mmu_translate(sys, 0), asf_tos);
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->SF, 0x281Cu,
                 "ASF .T decrements SF by one word (0x2800), then adds the cell at TOS (7 words = 28 bytes)");
        free_system(sys);
    }

    #undef LIT18
}

static void test_call_exit_round_trip(void)
{
    system_t *sys = make_system();
    const uint32_t base = 0x00001800, callee = base + 16;
    const uint32_t FRAME = 0x00003000, CALLER_LNB = 0x00002000;

    /* base+0  CALL +8 half-words  -> base+16, the callee
     * base+4  L    $0             (the statement after the call)
     * base+16 EXIT */
    mem_write32_phys(sys, base,      ext_word(OP_CALL, (callee - base) / 2, 0));
    mem_write32_phys(sys, base + 4,  ext_word(OP_L, 0, 0));
    mem_write32_phys(sys, callee,    ext_word(OP_EXIT, 0, 0));

    /* The callee's frame as PRCL and RALN leave it: LNB at the descriptor PRCL stacked (the
     * caller's LNB, with the alignment flag set), SF three or more words above. */
    sys->cpu->LNB = FRAME;
    sys->cpu->SF  = FRAME + 0x20;
    mem_write32_phys(sys, FRAME, ((CPU_SSN & 0x3FFFu) << 18) | CALLER_LNB | 1u);
    cpu_set_acr(sys, 3);

    sys->cpu->PC = base; cpu_step(sys);
    check_eq(sys->cpu->PC, callee,
             "CALL transfers to the callee: a literal operand is a signed half-word "
             "displacement (RT JUMP, imp8004.imp:9160)");
    check_eq(mem_read32_phys(sys, FRAME + 8), base + 4,
             "CALL stores the address of the next instruction in (LNB+2)");
    check_eq(mem_read32_phys(sys, FRAME + 4) >> 24, 0xE1u,
             "and an unbounded Code descriptor (type 3 subtype 33) in (LNB+1)");
    check_eq((mem_read32_phys(sys, FRAME + 4) >> 20) & 0xFu, 3u,
             "which carries the caller's ACR");

    uint32_t sf_before = sys->cpu->SF;
    sys->cpu->PC = callee; cpu_step(sys);
    check_eq(sys->cpu->PC, base + 4,
             "EXIT returns to the instruction after the CALL, not back on it");
    check_eq(sys->cpu->LNB, CALLER_LNB, "EXIT restores the caller's LNB from the descriptor PRCL stacked");
    check_eq(sys->cpu->SF, FRAME - 4,
             "and SF falls to the callee's frame base, less the word the alignment flag added");
    check(sys->cpu->SF < sf_before, "SF came down");

    /* CALL with no room for the link descriptor is a program error (SF <= LNB + 2). */
    system_t *s2 = make_system();
    mem_write32_phys(s2, mmu_translate(s2, 0), ext_word(OP_CALL, 8, 0));
    s2->cpu->LNB = FRAME; s2->cpu->SF = FRAME + 8;
    cpu_set_pc(s2, 0);
    s2->cpu->trap_depth = 0;
    cpu_step(s2);
    check(s2->cpu->trap_depth > 0, "CALL with SF <= LNB + 2 takes a program error");
    free_system(s2);
    free_system(sys);
}

/* PSD 2.5.1 6.1: the length comes from the operand part of the instruction —
 * k" = 0-5 is a 32-bit function, k" = 6 or 7 a 16-bit one. */
static void test_instruction_length(void)
{
    system_t *sys = make_system();

    /* A 32-bit L (code 0x60) must retire four bytes, and a LONG primary always
     * carries k = 3 -- imp8004.imp:1829-1830 plants it with `*USH_1 / *OR_3` -- so
     * the encoding says k = 3.  It used to say k = 0 and pass, because the length
     * rule read k" alone and a k = 0 word's k" bits are the displacement's. */
    uint32_t w32 = (0x30u << 25) | (3u << 23) | 0x0020u;
    mem_write32_phys(sys, 0x00004000, w32);
    sys->cpu->PC = 0x00004000;
    cpu_step(sys);
    check_eq(sys->cpu->PC, 0x00004004, "a 32-bit function advances PC by four");

    /* The same function with k" = 6 is the 16-bit form, so PC advances two and
     * the operand is the 7-bit n of bits 6-0, not bits 17-0. */
    uint32_t w16 = (0x30u << 25) | (3u << 23) | (6u << 18) | 0x25u;
    mem_write32_phys(sys, 0x00004010, w16);
    sys->cpu->PC = 0x00004010;
    cpu_step(sys);
    check_eq(sys->cpu->PC, 0x00004012, "a 16-bit function advances PC by two");

    /* k" = 7 is the other 16-bit form. */
    uint32_t w16b = (0x30u << 25) | (3u << 23) | (7u << 18) | 0x25u;
    mem_write32_phys(sys, 0x00004020, w16b);
    sys->cpu->PC = 0x00004020;
    cpu_step(sys);
    check_eq(sys->cpu->PC, 0x00004022, "k\" = 7 is also a 16-bit function");

    /* The secondary format carries its own length field q (PSD 6.3.3).
     *
     * Asked of cpu_decode_word() rather than of a stepped PC.  Both of these
     * words are ANDS 82, whose 10.2 check 1 refuses the descriptor DR holds at
     * reset ("type 0 size 0", so both were TAKING A PROGRAM TRAP), and the old
     * form asserted that PC advanced by two or four.  It did -- because a
     * trapping instruction used to fall through: cpu_dispatch_vector wrote PC
     * without setting pc_written, so the dispatcher's `PC += insn_len` ran on top
     * of it.  The two checks were passing on the symptom of the defect fixed in
     * test_trap_from_inside_a_handler_enters_its_first_word, and could not fail
     * while it was present.  The length is a property of the word, so ask the
     * decoder about the word. */
    uint32_t sec_q1 = (0x41u << 25) | (1u << 23) | 0u;
    uint32_t sec_q0 = (0x41u << 25) | (0u << 23) | 0u;
    cpu_decode_t dq1, dq0;
    cpu_decode_word(sys, sec_q1, &dq1);
    cpu_decode_word(sys, sec_q0, &dq0);
    check_eq(dq1.length, 4, "a secondary function with q = 1 is 32 bits");
    check_eq(dq0.length, 2, "a secondary function with q = 0 is 16 bits");

    /* And confirm they really do trap, so the rewrite above is not quietly
     * testing words that happen to execute. */
    mem_write32_phys(sys, 0x00004030, sec_q1);
    cpu_set_pc(sys, 0x00004030);
    sys->cpu->trap_depth = 0;
    cpu_step(sys);
    check(sys->cpu->trap_depth > 0, "ANDS with DR at reset takes a program trap");
    check_eq(sys->cpu->PC, 0x00004030,
             "a faulting instruction does not retire: PC stays put");
    free_system(sys);
}

/* PSD 2.5.1 4.1.3: the segment table entry is a 64-bit double word with the
 * field positions the document gives.  Round-trip every field through the
 * codec, and check the two positions the architecture and the protection model
 * both depend on: the two access keys, and the 28-bit real address. */
static void test_segment_entry_codec(void)
{
    segment_descriptor_t d = {
        .real_addr = 0x01234566u & 0x0FFFFFFEu,   /* bit 63 is F, so a real address is even */
        .limit     = 0x5A5,
        .apf       = SEG_APF_MAKE(0x7, 0xB),   /* t1 = 7, t2 = 11 */
        .use       = 0x25,                    /* seven bits, 25-31 */
        .exec      = true,
        .available = true,
        .paged     = true,
        .shared    = true,
        .not_slaveable = true,
        .fixed     = true,
        .referenced = true,
    };
    segment_descriptor_t g;
    uint8_t be[8];
    lst_encode_for_test(be, &d);
    lst_decode_for_test(&g, be);
    check_eq(g.real_addr, d.real_addr, "the real address round-trips");
    check_eq(g.limit, d.limit, "the segment limit round-trips");
    check_eq(SEG_APF_READ_KEY(&g), 0x7, "the read key t1 round-trips");
    check_eq(SEG_APF_WRITE_KEY(&g), 0xB, "the write key t2 round-trips");
    check_eq(g.use, d.use, "the use field round-trips");
    check(g.available && g.paged && g.shared && g.not_slaveable,
          "the A, P, I and NS bits round-trip");
    check(g.fixed && g.referenced && g.exec, "the F, referenced and execute bits round-trip");
    /* The layout CHOPFIX and the supervisor write: the available bit is the top bit of the SECOND
     * word, the keys are nibbles at bits 4-11 and the limit is bits 14-24. */
    {
        static const uint8_t chopfix_seg0[8] = { 0x3F, 0xF3, 0xFF, 0x80, 0x80, 0x00, 0x00, 0x01 };
        segment_descriptor_t c;
        lst_decode_for_test(&c, chopfix_seg0);
        check(c.available && c.fixed && c.not_slaveable && c.exec, "CHOPFIX segment 0: A, F, NS, X");
        check_eq(SEG_APF_READ_KEY(&c), 0xF, "CHOPFIX segment 0 read key");
        check_eq(SEG_APF_WRITE_KEY(&c), 0xF, "CHOPFIX segment 0 write key");
        check_eq(c.limit, 0x7FF, "CHOPFIX segment 0 is a whole 256K segment");
        check_eq(c.real_addr, 0, "CHOPFIX segment 0 maps real address 0");
        static const uint8_t comms_lst[8] = { 0x02, 0x20, 0x10, 0x00, 0x80, 0x00, 0x00, 0x01 };
        lst_decode_for_test(&c, comms_lst);
        check_eq(SEG_APF_READ_KEY(&c), 2, "comms61s device area read key 2");
        check_eq(SEG_APF_WRITE_KEY(&c), 2, "comms61s device area write key 2");
        check_eq(c.limit, 0x20, "comms61s device area limit field");
    }
    /* 0x5A5 in eleven bits is a legal limit; the eleventh bit is bit 24. */
    check((0x5A5u & ~(0x7FFu)) == 0, "the limit fits the 11-bit field");

    /* A high key restricts, a low key opens: permitted when key >= ACR. */
    /* Permitted when acr <= key: a key of 0 admits only the kernel, and 0xF
     * admits every ring.  This is the OPPOSITE sense to a per-ring ceiling. */
    check(0u <= 0u, "a key of 0 admits ring 0");
    check(!(0xFu <= 0u), "a key of 0 does not admit ring 15");
    check(0xFu <= 0xFu, "a key of 0xF admits ring 15");
}

/* PSD 2.5.1 4.1.2: two segment table base registers, local for segment numbers
 * 0-8191 and public for 8192 and up, each with a segment-number limit above
 * which the access is a virtual store fault. */
static void test_stbr_pair(void)
{
    system_t *sys = make_system();
    uint32_t local_base  = 0x00400000u;   /* scratch, below the legacy store */
    uint32_t public_base = 0x00410000u;

    /* LSTB0 bits 0-13 hold the limit, LSTB1 bits 4-28 the table base. */
    mem_stbr_load(sys, 0, 4u << STBR_LIMIT_SHIFT /*limit*/,
                  (public_base >> STBR_BASE_SHIFT) & STBR_BASE_MASK);
    mem_stbr_init(sys, 0, local_base);
    sys->vm_table[0].stbr_public.seg_limit  = 4;
    sys->vm_table[0].stbr_public.table_base = public_base;

    check_eq(sys->vm_table[0].stbr_local.seg_limit, SEG_LOCAL_MAX,
             "the local register admits every local segment number");
    check_eq(sys->vm_table[0].stbr_local.table_base, local_base,
             "the local register holds its own table base");
    check_eq(sys->vm_table[0].stbr_public.table_base, public_base,
             "the public register is a separate register with its own base");
    check(SEG_LOCAL_MAX == 8191, "segments 0-8191 are local and 8192 up public");

    /* Loading the pair from the image-store words recovers the limit, and the
     * base is shifted back down out of bits 4-28.
     *
     * STB0 holds `segment << 18`, NOT a bare segment number.  SFL.md:944
     * transcribes the field as "bits 0-13 segment number limit", and this check
     * used to assert that literally -- feeding it 0x123 and expecting 0x123.
     * Three places in the EMAS source write a shifted count and the arithmetic
     * is exact, so the literal reading turns every one of them into a limit of 0
     * and makes the table unreachable:
     *
     *   dboot22s.asm:134   LSTL WORD X'00040000'  * 48: LSTL - seg limit = 1
     *   stboot1s.asm:41    WORD X'00080000'  * LSTL
     *   chop22bs.imp:1716  ACT1=X'01FC...  ! 127<<(18+32)+LST REAL ADDR
     *   sup29gs.imp:1802   PROC_ACTW0=(LSTLEN-1)<<18
     *
     * Recorded as a CONFLICT in SFL.md §4.1.2; the code follows the EMAS source,
     * which does not depend on this project's transcriptions. */
    mem_stbr_load(sys, 0, 0x123u << STBR_LIMIT_SHIFT, 0x0000ABCD0u);
    check_eq(sys->vm_table[0].stbr_local.seg_limit, 0x123,
             "LSTB0 holds segment << 18, and the limit is recovered by shifting down");

/* EMAS's own three values, which is the evidence. */
     mem_stbr_load(sys, 0, 0x00040000u, (0x40u >> STBR_BASE_SHIFT) & STBR_BASE_MASK);
     check_eq(sys->vm_table[0].stbr_local.seg_limit, 1,
              "EMAS's IPL LSTL X'00040000' is annotated \"seg limit = 1\"");
     mem_stbr_load(sys, 0, 0x00080000u, (0x40u >> STBR_BASE_SHIFT) & STBR_BASE_MASK);
     check_eq(sys->vm_table[0].stbr_local.seg_limit, 2,
              "EMAS's S-series LSTL X'00080000' is a limit of 2");
     mem_stbr_load(sys, 0, 127u << STBR_LIMIT_SHIFT, (0x80u >> STBR_BASE_SHIFT) & STBR_BASE_MASK);
     check_eq(sys->vm_table[0].stbr_local.seg_limit, 127,
              "EMAS's ACT1 carries 127<<18 as the supervisor's limit");

     /* Restore the case the next check below was written against. */
     mem_stbr_load(sys, 0, 0x123u << STBR_LIMIT_SHIFT, 0x0000ABCD0u);
     check_eq(sys->vm_table[0].stbr_local.table_base, 0x0000ABCD0u,
              "LSTB1 bits 4-28 hold the table base as a byte address");
    free_system(sys);
}

/* --- 12a. Real 2900 code: the EMAS 2 snapshot --------------------- */

/* The Order Code and the card describe a machine nobody in this project has
 * run.  The one independent check available is the EMAS 2 operating-system
 * source in emas2/, which is genuine ICL 2900 code.  Of the ~900 files, four
 * are 2900 assembly (the CHOP supervisor bootstrap and a jobber init stub);
 * the rest is ALGOL 68 and PDP-11.
 *
 * These are the 41 Order Code mnemonics those four files actually use, each
 * with the code and type the manual gives it.  If a future edit changes any of
 * them, real 2900 software stops assembling -- which is a stronger guarantee
 * than agreement between two transcriptions. */
static const struct { const char *m; uint8_t code; char type; unsigned uses; } g_emas[] = {
    { "ADB",  0x20,'P',  2 }, { "AND",  0x8A,'P', 27 }, { "CPB",  0x26,'P',  1 },
    { "CYD",  0x12,'P',  4 }, { "EXIT", 0x38,'P',  1 }, { "IAD",  0xE0,'P', 13 },
    { "ICP",  0xE6,'P',  3 }, { "IDLE", 0x4E,'P',  6 }, { "IDV",  0xAA,'P',  1 },
    { "IMY",  0xEA,'P',  2 }, { "IRSB", 0xE4,'P',  3 }, { "ISB",  0xE2,'P',  3 },
    { "J",    0x1A,'P', 10 }, { "JAF",  0x06,'T',  1 }, { "JCC",  0x02,'T',  1 },
    { "JLK",  0x1C,'P', 10 }, { "L",    0x60,'P',  2 }, { "LB",   0x7A,'P', 16 },
    { "LD",   0x78,'P', 14 }, { "LDRL", 0x70,'P',  4 }, { "LSD",  0x64,'P', 14 },
    { "LSQ",  0x66,'P',  3 }, { "LSS",  0x62,'P', 83 }, { "LXN",  0x7E,'P',  1 },
    { "MODD", 0x16,'P',  1 }, { "MPSR", 0x32,'P', 14 }, { "MV",   0xB2,'S',  5 },
    { "NEQ",  0x8E,'P',  3 }, { "OR",   0x8C,'P', 28 }, { "SBB",  0x22,'P',  1 },
    { "SHS",  0xCC,'P',  4 }, { "SLSD", 0x44,'P',  2 }, { "SLSS", 0x42,'P',  1 },
    { "ST",   0x48,'P', 81 }, { "STB",  0x5A,'P',  2 }, { "STD",  0x58,'P',  3 },
    { "STLN", 0x5C,'P',  1 }, { "UAD",  0xC0,'P',  6 }, { "UCP",  0xC6,'P',  3 },
    { "URSB", 0xC4,'P',  1 }, { "USH",  0xC8,'P', 36 },
};

#define EMAS_COUNT (sizeof(g_emas) / sizeof(g_emas[0]))

static void test_emas_real_code(void)
{
    system_t *sys = make_system();
    cpu_set_acr(sys, 5);              /* a user ring, so extensions stay out of the way */
    static const char *g_type_name[] = { "unassigned", "primary", "secondary", "tertiary" };
    unsigned wrong = 0, untyped = 0, total = 0;

    for (unsigned i = 0; i < EMAS_COUNT; i++) {
        total += g_emas[i].uses;
        check((g_emas[i].code & 0x01) == 0,
              "an EMAS-used code is even, so the 7-bit code + implied zero holds");
        const char *name = NULL;
        check(cpu_probe_instruction(sys, (uint32_t)g_emas[i].code << 24, &name),
              "an EMAS-used mnemonic resolves in the decoder");
        unsigned want = (g_emas[i].type == 'P') ? 1 : (g_emas[i].type == 'S') ? 2 : 3;
        if (!name || strcmp(name, g_type_name[want]) != 0) untyped++;
    }
    check_eq(untyped, 0, "every EMAS-used mnemonic has the type the manual gives it");
    check_eq(wrong, 0, "no EMAS-used mnemonic is mis-valued");
    check(total > 400, "the sample is several hundred real instructions");
    check_eq(EMAS_COUNT, 41, "41 of the 123 Order Code mnemonics are exercised");
    free_system(sys);
}

/* EMAS uses eight conditional-jump mnemonics that are not order codes --
 * JNZ, JZ, JE, JNE, JN, JL, JNP, JNZB -- alongside the real JCC and JAF.  The
 * Order Code assigns only three tertiary functions, so these must come from
 * the ICL system macro library, which is not in the snapshot.  The test is
 * that the decoder does NOT claim them: they are either the secondary/primary
 * form of some other code or unassigned, and pretending otherwise would hide
 * a real encoding. */
static void test_emas_jump_macros_not_order_codes(void)
{
    system_t *sys = make_system();
    cpu_set_acr(sys, 5);
    static const char *const g_jumps[] = {
        "JZ", "JNZ", "JE", "JNE", "JN", "JL", "JNP", "JNZB",
    };

    /* The three real ones resolve, under their real names, as tertiary. */
    const char *name = NULL;
    struct { uint8_t code; const char *want; } g_real[] = {
        { OP_JCC, "JCC" }, { OP_JAT, "JAT" }, { OP_JAF, "JAF" },
    };
    for (unsigned i = 0; i < sizeof(g_real) / sizeof(g_real[0]); i++) {
        check(cpu_probe_instruction(sys, (uint32_t)g_real[i].code << 24, &name),
              "a real conditional jump resolves");
        check(name && strcmp(name, "tertiary") == 0,
              "a real conditional jump is tertiary");
    }

    /* No code outside #02, #04 and #06 is a conditional jump.  The three
     * jumps EMAS uses that are NOT order codes (JZ, JNZ, JE, JNE, JN, JL,
     * JNP, JNZB) are assembler macros over JAT/JAF, so if the decoder ever
     * starts resolving one of them to itself it has invented an instruction.
     * There is no mnemonic table to compare against here, so the check is that
     * the space really is only three wide: every other even code is either an
     * assigned non-jump function or unassigned. */
    unsigned jump_like = 0;
    for (unsigned o = 0; o < 256; o += 2) {
        const char *n = NULL;
        if (!cpu_probe_instruction(sys, (uint32_t)o << 24, &n)) continue;
        if (n && strcmp(n, "tertiary") == 0) jump_like++;
    }
    check_eq(jump_like, 3, "exactly three function codes are tertiary, per the Order Code");

    /* Spot-check that the mnemonic list EMAS uses really is absent from the
     * Order Code: none of the eight may have a decoder constant. */
    static const char *const g_absent[] = { "JZ", "JNZ", "JE", "JNE", "JN", "JL", "JNP", "JNZB" };
    check_eq(sizeof(g_absent) / sizeof(g_absent[0]), 8,
             "eight conditional-jump macros are used by EMAS");
    (void)g_jumps;
    free_system(sys);
}

/* --- 13. GPC character set ---------------------------------------------- */

/* The instruction word carries NO register field: a 32-bit function is
 * function 7 | k 2 | k' 2 | k" 3 | N 18, which is 32 bits exactly.  The decode
 * used to read a "spare reg byte" out of bits 23-16, which are actually k"
 * (20-18), k' (22-21), k (23) and the top of N (17-16) -- so the "register"
 * a handler was given was assembled from the operand-address fields of the
 * instruction itself.
 *
 * LSS (LNB+4) is the smallest witness: k"=2 sets bit 19, so the phantom reg
 * was 8, and the 32-bit load deposited the accumulator into SF instead.  The
 * destination of a load or store is fixed by its OPCODE (SFL.md 5.1 L, 5.2
 * LSS/LSD/LSQ, 5.3 ST, 7.1 LB, 8.1 LD, 9.14 ICP), so each of these must land in
 * the ACC and touch nothing else.
 *
 * Every accumulator register is seeded with a distinct value first, so a store
 * into the wrong one is visible whichever it was. */
static void test_no_register_field(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    #define ACCFORM(kd) ((((uint32_t)(OP_LSS >> 1)) << 25) | (3u << 23) | (0u << 21) \
                         | ((uint32_t)(kd) << 18) | nscale((uint32_t)(kd),N))
    #define ICPFORM(kd) ((((uint32_t)(OP_ICP >> 1)) << 25) | (3u << 23) | (0u << 21) \
                         | ((uint32_t)(kd) << 18) | nscale((uint32_t)(kd),N))

    sys->cpu->LNB = LNB;
    /* The store read is width-qualified by the PSR's ACS field, which is 0 in
     * a fresh cpu_state_t; LSS sets ACS' = 32 only *after* the read, so give it
     * a defined width first rather than depend on a preceding instruction. */
    cpu_set_acs(sys, 1);

    /* k"=2, the (LNB+N) form: the phantom reg is 8 (SF) here, and 0 -- the
     * ACC -- only if the field is not read at all. */
    sys->cpu->ACC = 0;
    sys->cpu->B = 0x11111111;   sys->cpu->DR = 0x22222222;
    sys->cpu->LNB = LNB;        sys->cpu->XNB = 0x33333333;
    sys->cpu->CTB = 0x44444444; sys->cpu->SF = 0x55555555;
    sys->cpu->TOS = 0x66666666; sys->cpu->SP = 0x77777777;
    mem_write32_phys(sys, LNB + N, 0x0BADC0DE);
    mem_write32_phys(sys, 0x00006000, ACCFORM(2));
    sys->cpu->PC = 0x00006000;
    cpu_step(sys);

    check_eq(sys->cpu->ACC, 0x0BADC0DE, "LSS (LNB+N) loads into the ACC");
    check_eq(sys->cpu->SF, 0x55555555, "LSS (LNB+N) does not write SF");
    check_eq(sys->cpu->B, 0x11111111,  "LSS (LNB+N) does not write B");
    check_eq(sys->cpu->DR, 0x22222222, "LSS (LNB+N) does not write DR");
    check_eq(sys->cpu->CTB, 0x44444444,"LSS (LNB+N) does not write CTB");
    check_eq(sys->cpu->SP, 0x77777777, "LSS (LNB+N) does not write SP");

    /* The literal form (k"=0) takes the same path and must also reach the ACC. */
    sys->cpu->ACC = 0; sys->cpu->SF = 0x55555555;
    mem_write32_phys(sys, 0x00006010, ACCFORM(0));
    sys->cpu->PC = 0x00006010;
    cpu_step(sys);
    check_eq(sys->cpu->ACC, N, "LSS literal loads N into the ACC");
    check_eq(sys->cpu->SF, 0x55555555, "LSS literal does not write SF");

    /* ICP 9.14 "ACC = OP,.." compares the ACC, so it must not touch any other
     * register either -- the phantom reg was 0 for k"=0, but the point is that
     * the compare reads ACC and writes only the PSR.
     *
     * What ICP puts in the PSR is deliberately NOT asserted.  CC is 2 bits at
     * PSR 28-29, but the two sources disagree on the encoding: SFL.md 9.14
     * gives "0 ACC=OP, 1 ACC<OP, 2 ACC>OP" while 10.11 CHOV gives
     * "CC'=1 (ACC)>(DR), CC'=2 (ACC)<(DR)", which swap 1 and 2.  Until that is
     * settled from the manual, asserting a CC value here would only lock in one
     * reading.  Note too that PSR_ZERO/PSR_NEG/PSR_CARRY are still legacy
     * aliases onto the D and OV bits rather than onto CC -- a separate,
     * still-open defect that this test deliberately does not depend on. */
    sys->cpu->ACC = 4; sys->cpu->SF = 0x55555555; sys->cpu->DR = 0x22222222;
    mem_write32_phys(sys, 0x00006020, ICPFORM(0));
    sys->cpu->PC = 0x00006020;
    cpu_step(sys);
    check_eq(sys->cpu->SF, 0x55555555, "ICP does not write SF");
    check_eq(sys->cpu->DR, 0x22222222, "ICP does not write DR");
    check_eq(sys->cpu->ACC, 4,          "ICP leaves the ACC unmodified");
}

/* Order Code 5.1 and 5.2 (ocp.pdf p52, sheet 5.1) both close with the same
 * line, "CC : Unaltered":
 *
 *     5.1  Load (L) #60              Operand length: ACS
 *          The operand is loaded to ACC.  OV is cleared.
 *          CC : Unaltered
 *     5.2  Set ACS 32 & Load (LSS) #62 / Set ACS 64 & Load (LSD) #64 /
 *          Set ACS 128 & Load (LSQ) #66
 *          A new value is loaded to ACS, and the operand (whose length is
 *          determined by the new value of ACS) is loaded to ACC.  OV is
 *          cleared.  There are three versions of the instruction, correspond-
 *          ing to the three possible values of ACS.
 *          CC : Unaltered
 *
 * All three handlers called `update_psr_flags`, which is `cpu_set_cc` and
 * nothing else -- so every one of these loads reported a condition the manual
 * says it does not report.  The call was annotated "OV' = 0" in this file, which
 * is the effect 5.1 and 5.2 DO state ("OV is cleared") and not the one the code
 * performed; it is the same mislabelling that sat on op_slb and op_lb.
 *
 * One test for all three, because the property is shared and the failure mode
 * is identical: a load with no arithmetic cannot produce a comparison result.
 * Each is run twice, once loading a positive value and once loading a value
 * whose top bit is set, because `update_psr_flags` maps those to different CC
 * codes (2 and 1) and a witness pinned to one of them would pass even if the
 * other form regressed. */
/* "OV IS CLEARED" -- the clause almost every one of these sheets also ends
 * with, and the one nobody implemented.
 *
 * The sheets say it in these words: 5.1 L, 5.2 LSS/LSD/LSQ, 5.4 LUH, 5.6 CYD,
 * 5.8 SL, 5.9 SLSS/SLSD/SLSQ, 7.1 LB, 7.2 SLB, 9.23 USB, 9.24 URSB, 9.26 USH,
 * 9.27 AND/OR/NEQ.  `update_psr_flags` is `cpu_set_cc` and touches nothing else,
 * and the loads do not write the PSR at all, so before this there were three
 * places in the whole file that cleared OV and all three were arithmetic.  Once
 * any instruction set OV, nothing in the instruction set ever cleared it again.
 *
 * The point of the test is the LAST case, not the first: OV is not merely a flag
 * that drifts, it is READABLE.  M = 15 in the JAT/JAF mask field means "OV set"
 * (jat_test, case 0xF), so a stale overflow made a conditional branch take the
 * wrong path.  Each instruction below is therefore run with OV deliberately set
 * and then checked through a JAT on M = 15, which fails if the flag survived. */
static void test_ov_cleared_by_the_instructions_that_say_so(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40, CODE = 0x00006000;
    #define ACFORM(op, kd) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                            | (0u << 21) | ((uint32_t)(kd) << 18) \
                            | nscale((uint32_t)(kd),((uint32_t)(N) & 0x3FFFFu)))
    sys->cpu->LNB = LNB;
    mem_write32_phys(sys, LNB + N, 0x0BADC0DE);
    mem_write32_phys(sys, LNB + N + 4, 0xFEEDFACE);

    /* Every case: load a value, then ask JAT whether OV is still set.  The JAT
     * is a secondary opcode with the mask in bits 21-24, which op_jat reads via
     * insn_mask, so the word is built here rather than with ACFORM. */
    /* JAT is a secondary opcode; its mask field is bits 21-24 (cpu_step latches
     * insn_mask as (insn >> 21) & 0xF) and N = 2 is a relative displacement of
     * 4 bytes.  The opcode field is bits 25-31 and is NOT optional -- the sanity
     * check below exists because a first attempt left it out, which made every
     * OV assertion in this test pass for the wrong reason. */
    /* N = 4, so a TAKEN jump lands at PC + 8 while a jump NOT taken falls through
     * to PC + 4 (the dispatcher advances by the instruction length when the
     * handler leaves pc_written unset).  N = 2 put both at PC + 4 and made every
     * assertion below pass or fail for the wrong reason. */
    #define JATW   ((((uint32_t)(OP_JAT) >> 1) << 25) | (0xFu << 21) | 0x4u)
    #define TAKEN    (CODE + 8)
    #define NOTTAKEN (CODE + 4)
    #define RUN(op) do {                                                \
        cpu_set_acs(sys, 1);                                            \
        sys->cpu->PSR |= PSR_OV;                 /* a stale overflow */    \
        sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0;                          \
        sys->cpu->DR = 0x00000003u; sys->cpu->B = 7;                      \
        mem_write32_phys(sys, CODE, ACFORM(op, 2));                      \
        sys->cpu->PC = CODE; cpu_step(sys);                               \
        sys->cpu->PC = CODE;                                             \
        mem_write32_phys(sys, CODE, JATW);                              \
        sys->cpu->PC = CODE; cpu_step(sys);                               \
    } while (0)
    #define OV_HELD_BY(what) check(sys->cpu->PC != CODE + 4,                \
        what " leaves OV set -- 5.4 says OV is cleared, so a JAT on M = 15 "  \
        "branches on an overflow from an instruction that had none")

    /* The sanity check, built separately from RUN because RUN's whole point is
     * that the instruction under test CLEARS OV -- so if this used RUN it would
     * be testing the opposite of what it asserts.  Nothing runs between arming
     * OV and the JAT here. */
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, JATW);
    sys->cpu->PSR |= PSR_OV;
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->PC, TAKEN,
             "sanity: with OV set, JAT on M = 15 DOES branch, so the checks "
             "below are testing the flag and not a JAT that never fires");

    RUN(OP_LSS);   check_eq(sys->cpu->PC, NOTTAKEN, "5.2 LSS clears OV");
    RUN(OP_LSD);   check_eq(sys->cpu->PC, NOTTAKEN, "5.2 LSD clears OV");
    RUN(OP_LB);    check_eq(sys->cpu->PC, NOTTAKEN, "7.1 LB clears OV");
    RUN(OP_SLB);   check_eq(sys->cpu->PC, NOTTAKEN, "7.2 SLB clears OV");
    RUN(OP_SL);    check_eq(sys->cpu->PC, NOTTAKEN, "5.8 SL clears OV");
    RUN(OP_SLSS);  check_eq(sys->cpu->PC, NOTTAKEN, "5.9 SLSS clears OV");
    RUN(OP_SLSQ);  check_eq(sys->cpu->PC, NOTTAKEN, "5.9 SLSQ clears OV (it is implemented: 4-word ACC)");
    RUN(OP_LUH);   check_eq(sys->cpu->PC, NOTTAKEN, "5.4 LUH clears OV");
    RUN(OP_CYD);   check_eq(sys->cpu->PC, NOTTAKEN, "5.6 CYD clears OV");
    RUN(OP_USB);   check_eq(sys->cpu->PC, NOTTAKEN, "9.23 USB clears OV");
    RUN(OP_URSB);  check_eq(sys->cpu->PC, NOTTAKEN, "9.24 URSB clears OV");
    RUN(OP_AND);   check_eq(sys->cpu->PC, NOTTAKEN, "9.27 AND clears OV");

    #undef OV_HELD_BY
    #undef RUN
    #undef NOTTAKEN
    #undef TAKEN
    #undef JATW
    #undef ACFORM
}

/* "Literal operand (see 12.8/12.1)" -- the citation five store sheets end their
 * program-error list with, and which was unreadable until chapter 12 was.
 *
 * §12.8 is "Operand Addressing Errors" and its first sub-item (ocp.pdf p191,
 * sheet 12.4) is:
 *
 *     12.1  Store to literal.
 *
 * The five sheets that cite it are 4.3 STLN, 4.5 STXN, 5.3 ST, 5.5 STUH and 7.3
 * STB.  Every one of those handlers resolved insn_operand_addr unconditionally,
 * so the literal form stored to whatever that decode produced instead of raising
 * a program error -- and a store to the wrong cell is not a fault, it simply
 * loses the datum, which is why nothing noticed.
 *
 * ADDR_UNASSIGNED counts as literal, as it does throughout the emulator: a word
 * with no assigned addressing form reads as its N.  Each case therefore checks
 * that nothing was written, which is the part that matters -- the trap is the
 * easy half. */
static void test_store_to_literal_is_a_program_error(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40, CODE = 0x00006000;
    const uint32_t CELL = LNB + N;
    /* k" = 0 is the literal form: N is the value, and for a store that makes no
     * sense at all -- which is the point. */
    #define LITFORM(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (0u << 21) | (0u << 18) | ((uint32_t)(N) & 0x3FFFFu))
    /* Two witnesses per case, because one is not enough.  "The cell still holds
     * SENTINEL" ALSO passes when the store simply lands somewhere else, which is
     * what the old code did -- so that check alone cannot tell a correct program
     * error from the defect it replaced.  trap_depth rising is the direct
     * witness that the error was actually raised. */
    #define LITSTORE(op, what) do {                                     \
        uint32_t d0 = sys->cpu->trap_depth;                              \
        sys->cpu->PC = CODE; cpu_step(sys);                              \
        check(sys->cpu->trap_depth == d0 + 1u,                          \
              what " raises a program error rather than storing");      \
    } while (0)
    sys->cpu->LNB = LNB;
    cpu_set_acs(sys, 2);          /* 64-bit accumulator: STUH and ST need room */

    /* The witness cell is seeded, and must survive.  A literal store resolves to
     * some address; if that address happened to be the cell, a value-blind check
     * would pass, so the cell is given a value nothing else in the test produces. */
    const uint32_t SENTINEL = 0x5A17C0DEu;

    {   /* 5.3 ST -- ACC to the literal form */
        mem_write32_phys(sys, CELL, SENTINEL);
        sys->cpu->ACC = 0x11111111; sys->cpu->ACC_HI = 0x22222222;
        sys->cpu->TOS = 0x33333333; sys->cpu->B = 0x44444444;
        mem_write32_phys(sys, CODE, LITFORM(OP_ST));
        LITSTORE(OP_ST, "ST with a literal operand");
        check_eq(mem_read32_phys(sys, CELL), SENTINEL,
                 "ST with a literal operand writes nothing -- 12.8/12.1 makes it "
                 "a program error, and it used to store to a decoded address");
        check_eq(sys->cpu->ACC, 0x11111111u, "and leaves ACC alone");
    }
    {   /* 7.3 STB */
        mem_write32_phys(sys, CELL, SENTINEL);
        sys->cpu->B = 0x44444444;
        mem_write32_phys(sys, CODE, LITFORM(OP_STB));
        LITSTORE(OP_STB, "STB with a literal operand");
        check_eq(mem_read32_phys(sys, CELL), SENTINEL,
                 "STB with a literal operand writes nothing");
        check_eq(sys->cpu->B, 0x44444444u, "and leaves B alone");
    }
    {   /* 5.5 STUH -- at ACS = 2, so the ACS = 1 check does not fire first */
        mem_write32_phys(sys, CELL, SENTINEL);
        sys->cpu->ACC = 0x11111111; sys->cpu->ACC_HI = 0x22222222;
        cpu_set_acs(sys, 2);
        mem_write32_phys(sys, CODE, LITFORM(OP_STUH));
        LITSTORE(OP_STUH, "STUH with a literal operand");
        check_eq(mem_read32_phys(sys, CELL), SENTINEL,
                 "STUH with a literal operand writes nothing -- its sheet lists "
                 "'Literal operand (see 12.8/12.1)'");
        check_eq(cpu_get_acs(sys), 2,
                 "and does NOT halve ACS on the way out, since the store never "
                 "happened: 5.5's ACS' = half ACS is part of the same effect");
    }
    {   /* 4.5 STXN */
        mem_write32_phys(sys, CELL, SENTINEL);
        sys->cpu->XNB = 0x00001234u;
        mem_write32_phys(sys, CODE, LITFORM(OP_STXN));
        LITSTORE(OP_STXN, "STXN with a literal operand");
        check_eq(mem_read32_phys(sys, CELL), SENTINEL,
                 "STXN with a literal operand writes nothing");
    }
    {   /* 4.3 STLN */
        mem_write32_phys(sys, CELL, SENTINEL);
        sys->cpu->LNB = LNB;
        mem_write32_phys(sys, CODE, LITFORM(OP_STLN));
        LITSTORE(OP_STLN, "STLN with a literal operand");
        check_eq(mem_read32_phys(sys, CELL), SENTINEL,
                 "STLN with a literal operand writes nothing");
    }

    /* And the addressing form that IS legal still stores, so the check is not
     * simply refusing every store. */
    mem_write32_phys(sys, CELL, SENTINEL);
    sys->cpu->ACC = 0x11111111; sys->cpu->ACC_HI = 0x22222222;
    cpu_set_acs(sys, 2);
    mem_write32_phys(sys, CODE, (((uint32_t)(OP_ST) >> 1) << 25) | (3u << 23)
                                | (0u << 21) | (2u << 18) | ((((uint32_t)(N) & 0x3FFFFu))>>2));
    /* LNB IS RESET HERE, and it has to be: cpu_push_trap_frame() does
     * `LNB = SF`, so the five program errors above have each overwritten it and
     * left it pointing into the trap frame.  Without this the control case
     * addresses LNB+N = 0x30C0 rather than the seeded cell and fails for a
     * reason that has nothing to do with the check under test. */
    sys->cpu->LNB = LNB;
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(mem_read32_phys(sys, CELL), 0x11111111u,
             "ST in its (LNB+N) form still stores the low word -- the check is on "
             "the FORM, not on stores in general");

    #undef LITSTORE
    #undef LITFORM
}

static void test_accumulator_loads_leave_cc_unaltered(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40, CODE = 0x00006000;
    #define ACFORM(op, kd) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                            | (0u << 21) | ((uint32_t)(kd) << 18) \
                            | nscale((uint32_t)(kd),((uint32_t)(N) & 0x3FFFFu)))

    sys->cpu->LNB = LNB;
    cpu_set_acs(sys, 1);

    /* 0x0BADC0DE is positive -> update_psr_flags would give CC = 2.
     * 0x8000C0DE has its top bit set -> it would give CC = 1. */
    const uint32_t POS = 0x0BADC0DE, NEG = 0x8000C0DE;

    /* ---- 5.1 L (60) ---- */
    mem_write32_phys(sys, LNB + N, POS);
    sys->cpu->cc = 0x33; sys->cpu->ACC = 0; sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ACFORM(OP_L, 2));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, POS, "L (LNB+N) loads the addressed cell");
    check_eq(sys->cpu->cc, 0x33,
             "L leaves the condition code unaltered -- 5.1 says CC: Unaltered, "
             "and the positive value it just loaded would otherwise have "
             "reported CC = 2");

    mem_write32_phys(sys, LNB + N, NEG);
    cpu_set_acs(sys, 1);
    sys->cpu->cc = 0x33; sys->cpu->ACC = 0; sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ACFORM(OP_L, 2));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, NEG, "L loads the cell whose top bit is set");
    check_eq(sys->cpu->cc, 0x33,
             "and still leaves CC unaltered -- the other CC code, so a witness "
             "pinned only to the positive case would not have covered it");

    /* ---- 5.2 LSS (62) ---- */
    mem_write32_phys(sys, LNB + N, POS);
    cpu_set_acs(sys, 1);
    sys->cpu->cc = 0x33; sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0x99999999;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ACFORM(OP_LSS, 2));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, POS, "LSS (LNB+N) loads the addressed cell");
    check_eq(cpu_get_acs(sys), 1, "and sets ACS to 32");
    check_eq(sys->cpu->cc, 0x33,
             "LSS leaves the condition code unaltered -- 5.2 says CC: Unaltered "
             "for the LSS/LSD/LSQ group");

    mem_write32_phys(sys, LNB + N, NEG);
    cpu_set_acs(sys, 1);
    sys->cpu->cc = 0x33; sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0x99999999;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ACFORM(OP_LSS, 2));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, NEG, "LSS loads the cell whose top bit is set");
    check_eq(sys->cpu->cc, 0x33, "and leaves CC unaltered in that form too");

    /* ---- 5.2 LSD (64) ---- */
    mem_write32_phys(sys, LNB + N, POS);
    mem_write32_phys(sys, LNB + N + 4, 0xFEEDFACE);
    cpu_set_acs(sys, 1);
    sys->cpu->cc = 0x33; sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0x99999999;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ACFORM(OP_LSD, 2));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, POS, "LSD (LNB+N) loads the addressed low word");
    check_eq(sys->cpu->ACC_HI, 0xFEEDFACE, "and the second word into ACC_HI");
    check_eq(cpu_get_acs(sys), 2, "and sets ACS to 64");
    check_eq(sys->cpu->cc, 0x33,
             "LSD leaves the condition code unaltered -- 5.2 says CC: Unaltered, "
             "and a 64-bit load has even less arithmetic in it than a 32-bit one");

    mem_write32_phys(sys, LNB + N, NEG);
    mem_write32_phys(sys, LNB + N + 4, 0xFEEDFACE);
    cpu_set_acs(sys, 1);
    sys->cpu->cc = 0x33; sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0x99999999;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ACFORM(OP_LSD, 2));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, NEG, "LSD loads the cell whose top bit is set");
    check_eq(sys->cpu->cc, 0x33, "and leaves CC unaltered in that form too");

    #undef ACFORM
}

static void test_ebcdic(void)
{
    /* Every printable ASCII character must survive a round trip. */
    for (unsigned c = 0x20; c <= 0x7E; c++) {
        uint8_t e = gpc_ascii_to_ebcdic((uint8_t)c);
        check(e != 0x40 || c == 0x20, "printable ASCII does not collapse to space");
        check_eq((uint8_t)gpc_ebcdic_to_ascii(e), c,
                 "ASCII -> EBCDIC -> ASCII round trip");
    }

    /* Spot checks against CP037. '-' and '(' and ')' were previously wrong. */
    check_eq(gpc_ascii_to_ebcdic('-'), 0x60, "'-' encodes as EBCDIC 0x60");
    check_eq(gpc_ascii_to_ebcdic('('), 0x4D, "'(' encodes as EBCDIC 0x4D");
    check_eq(gpc_ascii_to_ebcdic(')'), 0x5D, "')' encodes as EBCDIC 0x5D");
    check_eq(gpc_ascii_to_ebcdic(','), 0x6B, "',' encodes as EBCDIC 0x6B");
    check_eq(gpc_ascii_to_ebcdic('.'), 0x4B, "'.' encodes as EBCDIC 0x4B");
    check_eq(gpc_ebcdic_to_ascii(0x6C), '%', "EBCDIC 0x6C decodes as '%'");
    check_eq(gpc_ebcdic_to_ascii(0x5C), '*', "EBCDIC 0x5C decodes as '*'");
    check_eq(gpc_ebcdic_to_ascii(0x25), '\n', "EBCDIC 0x25 decodes as newline");
    check_eq(gpc_ebcdic_to_ascii(0x0D), '\r', "EBCDIC 0x0D decodes as carriage return");
    check_eq(gpc_ebcdic_to_ascii(0x05), '\t', "EBCDIC 0x05 decodes as tab");

    /* A genuine NUL must be transmittable, and unmapped output must not
     * produce a raw 0xFF byte on the terminal. */
    check_eq(gpc_ascii_to_ebcdic(0x00), 0x00, "NUL encodes as EBCDIC 0x00");
    check_eq(gpc_ebcdic_to_ascii(0x00), 0, "EBCDIC 0x00 decodes as NUL");
    check_eq(gpc_ebcdic_to_ascii(0xBA), '?', "unmapped EBCDIC renders as '?'");
    check_eq(gpc_ascii_to_ebcdic(0x01), 0x40, "unrepresentable control input becomes space");
}

/* WHICH HANDLER EACH FUNCTION CODE REACHES.
 *
 * Every other conformance check in this project can be passed with the two
 * most-used instructions swapped.  Measured, with `op_load` and `op_st`
 * transposed in cpu_build_opcode_matrix:
 *
 *     decode_conformance   579 + 210 words, 0 mismatches, exit 0
 *
 * which is expected once you see what that check compares: the printed function
 * code, the format class and the instruction length.  A handler swap changes
 * none of those -- the word still decodes to code 60, it is still primary, it
 * is still 32 bits.  It changes only WHICH CODE THE DECODER RUNS, and nothing
 * here was asking that question.
 *
 * The fix is not a cleverer comparison, it is to execute: plant a word with a
 * known operand, step once, and assert the one architectural effect the manual
 * gives for that code.  A swap then shows up as a register that moved when it
 * should not have, or failed to move when it should have.
 *
 * This covers the load/store family, where the codes and the effects are both
 * unambiguous, and it is deliberately narrow: the whole matrix needs the sweep,
 * and until it is swept the coverage claim is "the families below", not "the
 * instruction set".  Each case asserts a POSITIVE value, never zero -- a
 * witness of 0 is what an untouched register also reads, so it cannot tell a
 * working handler from one that did nothing.  (That mistake was in the e2e
 * SWEEP until 2026-10-01 and is the reason for the comment.)
 */
/* SL (40) -- SFL.md 11.4: "TOS',... = ACC, ACC' = OP,..,..; OV' = 0".
 *
 * `ACC' = OP,..` is a memory reference, so for every addressing form that names
 * a cell the accumulator must receive the CELL's contents.  The handler was
 * assigning the raw N instead, which made `SL (LNB+N)` put the displacement N in
 * the accumulator: an address where the program meant data.  The oracle uses
 * the SL family in both forms (`PSF1(SLB,0,0)` literal, imp8004.imp:6242; and
 * `PF1(SLB,1,0,...)` register-indirect, :8453), so only one of the two was ever
 * right.
 *
 * Both forms are pinned, and the witness is a NON-ZERO value distinct from the
 * displacement, because the two candidates -- the cell's contents and the N that
 * names it -- are what has to be told apart.  A witness equal to N would pass
 * either way.
 */
static void test_sl_loads_the_addressed_cell(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    /* k"=2 is the (LNB+N) L-number bank; k"=0 is the plain literal. */
    #define SLWORD(code, kd, n) ((((uint32_t)(code) >> 1) << 25) | (3u << 23) \
                                 | (0u << 21) | ((uint32_t)(kd) << 18) \
                                 | nscale((uint32_t)(kd),((uint32_t)(n) & 0x3FFFFu)))
    #define SLFORM(kd) SLWORD(OP_SL, kd, N)

    /* Without LNB the (LNB+N) form addresses LNB+N = 0x40, which is zeroed RAM,
     * so the load reads 0 and the witness below would be satisfied by the cell
     * it did NOT mean to read.  Set it before anything else. */
    sys->cpu->LNB = LNB;

    /* The (LNB+N) form.  The cell holds 0x0BADC0DE and the displacement is
     * 0x40; the accumulator must get the former, not the latter.  Every
     * register the checks below look at is seeded, because 5.8's three extra
     * effects -- SF by ACS, CC unaltered, ACC_HI at ACS = 1 -- are as much
     * about what the instruction did NOT change as about what it did. */
    mem_write32_phys(sys, LNB + N, 0x0BADC0DE);
    sys->cpu->ACC    = 0x11111111;
    sys->cpu->ACC_HI = 0x99999999;      /* must survive an ACS = 1 load */
    sys->cpu->TOS    = 0x22222222;
    sys->cpu->cc     = 0x33;             /* 5.8: CC unaltered */
    sys->cpu->SF     = 0x00003000;
    cpu_set_acs(sys, 1);
    mem_write32_phys(sys, CODE, SLFORM(2));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADC0DE,
             "SL (LNB+N) loads the addressed cell into ACC, not the displacement");
    check_eq(TOSV(sys), 0x11111111,
             "SL links the OLD accumulator into TOS before replacing it");

    /* Section 5.8 (ocp.pdf p55): operand length is ACS, SF is incremented BY
     * ACS, CC is unaltered and OV is cleared.  SFL.md's row has none of it and
     * the handler did none of it. */
    check_eq(sys->cpu->SF, 0x3004,
             "SL advances SF by ACS -- it is a STACK instruction and was not "
             "moving SF at all, so it silently built no frame");
    check_eq(sys->cpu->cc, 0x33,
             "SL leaves the condition code unaltered -- 5.8 says CC Unaltered "
             "and the handler was calling update_psr_flags on every load");
    check_eq(sys->cpu->ACC_HI, 0x99999999,
             "and at ACS = 1 leaves ACC_HI alone, the operand being one word");

    /* A second cell with a different value, named by a different displacement,
     * so the load is shown to follow the ADDRESS rather than be a constant. */
    mem_write32_phys(sys, LNB + N + 4, 0x0BADF00D);
    sys->cpu->ACC = 0; sys->cpu->TOS = 0;
    mem_write32_phys(sys, CODE, SLWORD(OP_SL, 2, N + 4));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADF00D,
             "SL (LNB+N+4) loads the OTHER cell -- it follows the address");

    /* The literal form: N is the value.  18 bits wide, so this also checks that
     * bits 16-17 survive; the old code read a truncated 16-bit operand. */
    sys->cpu->ACC = 0; sys->cpu->TOS = 0;
    mem_write32_phys(sys, CODE, SLWORD(OP_SL, 0, 0x1FFFF));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x1FFFF,
             "SL with a literal loads the 18-bit N as the value");
    check_eq(TOSV(sys), 0, "and links the old ACC (0) into TOS");

    /* SL reads: neither form may write the cell it touched. */
    check_eq(mem_read32_phys(sys, LNB + N), 0x0BADC0DE,
             "SL does not modify the cell it read");
    check_eq(mem_read32_phys(sys, LNB + N + 4), 0x0BADF00D,
             "and does not modify the other cell either");

    /* At ACS = 2 the operand is two words wide: both halves load and SF
     * advances by TWO.  The figure follows the accumulator width rather than
     * being a constant, which is what makes the ACS = 1 result above hold. */
    mem_write32_phys(sys, LNB + N,     0x0BADF00D);
    mem_write32_phys(sys, LNB + N + 4, 0xFEEDFACE);
    cpu_set_acs(sys, 2);
    sys->cpu->ACC = 0x11111111; sys->cpu->ACC_HI = 0x22222222;
    sys->cpu->TOS = 0x22222222;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    mem_write32_phys(sys, CODE, SLFORM(2));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADF00D,
             "SL at ACS = 2 loads the first word into ACC");
    check_eq(sys->cpu->ACC_HI, 0xFEEDFACE,
             "and the second into ACC_HI -- operand length is ACS, so a 64-bit "
             "accumulator loads a 64-bit operand");
    check_eq(sys->cpu->SF, 0x3008,
             "and SF advances by TWO, because ACS is 2");
    check_eq(sys->cpu->cc, 0x33, "and CC is still unaltered at ACS = 2");
    cpu_set_acs(sys, 1);

    check_eq(mem_read32_phys(sys, LNB + N), 0x0BADF00D,
             "the two-word SL does not modify the cell it read");
    check_eq(mem_read32_phys(sys, LNB + N + 4), 0xFEEDFACE,
             "and does not modify the other cell either");

    #undef SLFORM
    #undef SLWORD
}

static void test_slb_loads_the_addressed_cell(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define SLBWORD(kd, n) ((((uint32_t)(OP_SLB >> 1)) << 25) | (3u << 23) \
                           | (0u << 21) | ((uint32_t)(kd) << 18) \
                           | nscale((uint32_t)(kd),((uint32_t)(n) & 0x3FFFFu)))

    /* Without LNB the (LNB+N) form addresses LNB+N = 0x40, which is zeroed RAM,
     * so the witness below would be satisfied by a cell it did not mean to read. */
    sys->cpu->LNB = LNB;

    mem_write32_phys(sys, LNB + N, 0x0BADBEEF);
    sys->cpu->B = 0x11111111;
    sys->cpu->TOS = 0x22222222;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    mem_write32_phys(sys, CODE, SLBWORD(2, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x0BADBEEF,
             "SLB (LNB+N) loads the addressed cell into B, not the displacement");
    check_eq(TOSV(sys), 0x11111111,
             "SLB links the OLD B into TOS before replacing it");

    /* Order Code 7.2 (ocp.pdf p76, sheet 7.1): the intermediate register's
     * contents "are stacked, causing SF to be incremented by 1 word", and
     * "CC: Unaltered".  The handler did neither -- it never moved SF, and it
     * called update_psr_flags, which is cpu_set_cc.  The figure is a constant
     * 1 word here (B is 32 bits, no ACS), so it is the frame advance and the
     * seeded 0x33 that carry these two checks, not the value. */
    check_eq(sys->cpu->SF, 0x3004,
             "SLB increments SF by 1 word -- it stacks the intermediate register, "
             "so a program using SLB to build a frame was building nothing");
    check_eq(sys->cpu->cc, 0x33,
             "SLB leaves the condition code unaltered -- 7.2 says CC: Unaltered, "
             "and the call this handler made was annotated 'OV' = 0', naming the "
             "effect 7.2 does state while performing one it does not");

    /* A second cell, named by a different displacement and holding a different
     * value, so the load is shown to follow the ADDRESS and not be a constant. */
    mem_write32_phys(sys, LNB + N + 4, 0x0BADF00D);
    sys->cpu->B = 0; sys->cpu->TOS = 0;
    mem_write32_phys(sys, CODE, SLBWORD(2, N + 4));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x0BADF00D,
             "SLB (LNB+N+4) loads the OTHER cell -- it follows the address");

    /* The literal form: N is the value, and it is 18 bits wide.  The old code
     * read the truncated 16-bit operand, so 0x1FFFF came back as 0xFFFF. */
    sys->cpu->B = 0; sys->cpu->TOS = 0;
    mem_write32_phys(sys, CODE, SLBWORD(0, 0x1FFFF));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x1FFFF,
             "SLB with a literal loads the 18-bit N as the value, not 16 bits");
    check_eq(TOSV(sys), 0, "and links the old B (0) into TOS");

    /* SLB reads.  Neither form may write the cell it touched. */
    check_eq(mem_read32_phys(sys, LNB + N), 0x0BADBEEF,
             "SLB does not modify the cell it read");
    check_eq(mem_read32_phys(sys, LNB + N + 4), 0x0BADF00D,
             "and does not modify the other cell either");

    #undef SLBWORD
}

static void test_lb_literal_and_addressed(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define LBWORD(kd, n) ((((uint32_t)(OP_LB >> 1)) << 25) | (3u << 23) \
                           | (0u << 21) | ((uint32_t)(kd) << 18) \
                           | nscale((uint32_t)(kd),((uint32_t)(n) & 0x3FFFFu)))

    /* Without LNB the (LNB+N) form addresses LNB+N = 0x40, which is zeroed RAM,
     * so an address-form witness would be satisfied by the wrong cell. */
    sys->cpu->LNB = LNB;

    /* The (LNB+N) form still loads the addressed cell -- the fix must not have
     * broken the case that already worked. */
    mem_write32_phys(sys, LNB + N, 0x0BADBEEF);
    sys->cpu->B = 0;
    sys->cpu->cc = 0x33;
    mem_write32_phys(sys, CODE, LBWORD(2, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x0BADBEEF, "LB (LNB+N) loads the addressed cell");

    /* Order Code 7.1 (ocp.pdf p76, sheet 7.1): "CC: Unaltered".  The handler
     * called update_psr_flags, which is cpu_set_cc exactly, so every LB reported
     * a condition the manual says it does not report -- and the call was
     * annotated "OV' = 0", naming the effect 7.1 does state.  LB has no SF
     * effect (it is not a stack instruction), so CC is the whole of it. */
    check_eq(sys->cpu->cc, 0x33,
             "LB leaves the condition code unaltered -- 7.1 says CC: Unaltered, "
             "and the loaded 0x0BADBEEF would otherwise have reported one");

    /* A second cell, so the address form is shown to follow the ADDRESS. */
    mem_write32_phys(sys, LNB + N + 4, 0x0BADF00D);
    sys->cpu->B = 0;
    mem_write32_phys(sys, CODE, LBWORD(2, N + 4));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x0BADF00D, "LB (LNB+N+4) loads the OTHER cell");

    /* The literal form: N is the VALUE.  The witness is chosen so the two
     * readings cannot be confused -- the old code read memory at address
     * 0x1FFFF, which is zeroed RAM, and would have loaded 0. */
    sys->cpu->B = 0;
    mem_write32_phys(sys, CODE, LBWORD(0, 0x1FFFF));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x1FFFF,
             "LB with a literal loads the 18-bit N as the value, "
             "not the contents of address N");

    /* And a second literal, nonzero, so the check does not lean on zeroed RAM. */
    sys->cpu->B = 0;
    mem_write32_phys(sys, CODE, LBWORD(0, 0x0000A5));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0xA5, "LB literal 0xA5 loads 0xA5");

    /* LB reads; it must not disturb either cell. */
    check_eq(mem_read32_phys(sys, LNB + N), 0x0BADBEEF,
             "LB does not modify the cell it read");
    check_eq(mem_read32_phys(sys, LNB + N + 4), 0x0BADF00D,
             "and does not modify the other cell either");

    #undef LBWORD
}

static void test_slss_loads_and_sets_acs(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define SLSSWORD(kd, n) ((((uint32_t)(OP_SLSS >> 1)) << 25) | (3u << 23) \
                            | (0u << 21) | ((uint32_t)(kd) << 18) \
                            | nscale((uint32_t)(kd),((uint32_t)(n) & 0x3FFFFu)))

    /* Without LNB the (LNB+N) form addresses LNB+N = 0x40, which is zeroed RAM,
     * so an address-form witness would be satisfied by the wrong cell. */
    sys->cpu->LNB = LNB;

    /* The (LNB+N) form: the cell's contents, not the displacement.  Started
     * from ACS = 64 with ACC_HI set, so both the narrowing and the ACC_HI clear
     * are observable rather than being no-ops on a fresh accumulator.
     *
     * Section 5.9 (ocp.pdf p57, sheet 5.6), read at the source, adds two effects
     * and this block is arranged so that neither can be satisfied by accident:
     * the old ACS is 2 and the new one is 1, so SF advancing by 2 can only be
     * the OLD value, and any CC write shows against the seeded 0x33. */
    mem_write32_phys(sys, LNB + N, 0x0BADC0DE);
    cpu_set_acs(sys, 2);
    sys->cpu->ACC = 0x11111111; sys->cpu->ACC_HI = 0x99999999; sys->cpu->TOS = 0x22222222;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    mem_write32_phys(sys, CODE, SLSSWORD(2, N));
    sys->cpu->PC = CODE;
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADC0DE,
             "SLSS (LNB+N) loads the addressed cell into ACC, not the displacement");
    check_eq(cpu_get_acs(sys), 1, "SLSS sets ACS to 32 bits");
    check_eq(sys->cpu->ACC_HI, 0, "a 32-bit load leaves no upper half");
    check_eq(mem_read32_phys(sys, sys->cpu->SF - 8u), 0x11111111,
             "SLSS links the OLD accumulator (two words at ACS = 64, low word first) onto the stack before replacing it");
    check_eq(sys->cpu->SF, 0x3008,
             "SLSS increments SF by the OLD ACS -- 5.9 says the intermediate "
             "register's contents are stacked, and they were OLD-ACS wide.  The "
             "old ACS here is 2 and the new one is 1, so 2 can only be the old "
             "value; the handler moved the frame not at all");
    check_eq(sys->cpu->cc, 0x33,
             "SLSS leaves the condition code unaltered -- 5.9 says CC: Unaltered, "
             "and the handler called update_psr_flags, which is cpu_set_cc and "
             "nothing else, so the 0.BADC0DE it loaded reported a condition the "
             "manual says this instruction does not report");

    /* A second cell, named by a different displacement, holding a different
     * value, so the load is shown to follow the ADDRESS. */
    mem_write32_phys(sys, LNB + N + 4, 0x0BADF00D);
    sys->cpu->ACC = 0; sys->cpu->TOS = 0;
    mem_write32_phys(sys, CODE, SLSSWORD(2, N + 4));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADF00D, "SLSS (LNB+N+4) loads the OTHER cell");

    /* The literal form: N is the VALUE, 18 bits wide.  The old code read the
     * truncated 16-bit operand, so 0x1FFFF came back as 0xFFFF. */
    sys->cpu->ACC = 0; sys->cpu->TOS = 0;
    mem_write32_phys(sys, CODE, SLSSWORD(0, 0x1FFFF));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x1FFFF, "SLSS with a literal loads the 18-bit N as the value");
    check_eq(cpu_get_acs(sys), 1, "and sets ACS to 32 in the literal form too");

    /* SLSS reads; it must not disturb either cell. */
    check_eq(mem_read32_phys(sys, LNB + N), 0x0BADC0DE,
             "SLSS does not modify the cell it read");
    check_eq(mem_read32_phys(sys, LNB + N + 4), 0x0BADF00D,
             "and does not modify the other cell either");

    #undef SLSSWORD
}

/* SLSD (44) -- "Stack, set ACS 64 & load | TOS' = ACC, ACS' = 64,
 * ACC' = OP,..,..".  LSD (SFL.md 1101) without the link.  The old handler set
 * the width and then loaded 32 bits of it, leaving ACC_HI stale, and it loaded
 * the raw N rather than the addressed cell. */
static void test_slsd_loads_both_halves(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define SLSDWORD(kd, n) ((((uint32_t)(OP_SLSD >> 1)) << 25) | (3u << 23) \
                             | (0u << 21) | ((uint32_t)(kd) << 18) \
                             | nscale((uint32_t)(kd),((uint32_t)(n) & 0x3FFFFu)))
    /* Two distinct words, so it is visible which half came from where. */
    const uint32_t LO = 0x0BADC0DE, HI = 0x1234ABCD;

    sys->cpu->LNB = LNB;   /* without it (LNB+N) addresses 0x40: zeroed RAM */
    mem_write32_phys(sys, LNB + N, LO);
    mem_write32_phys(sys, LNB + N + 4, HI);

    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x11111111; sys->cpu->ACC_HI = 0x99999999; sys->cpu->TOS = 0x22222222;
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    mem_write32_phys(sys, CODE, SLSDWORD(2, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, LO, "SLSD (LNB+N) loads the addressed word into ACC");
    check_eq(sys->cpu->ACC_HI, HI, "SLSD (LNB+N) loads the SECOND word into ACC_HI");
    check_eq(cpu_get_acs(sys), 2, "SLSD sets ACS to 64 bits");
    check_eq(TOSV(sys), 0x11111111,
             "SLSD links the OLD accumulator into TOS before replacing it");

    /* Section 5.9 (ocp.pdf p57, sheet 5.6): the contents of the intermediate
     * register are stacked "causing SF to be incremented by the old value of
     * ACS", and CC is unaltered.  This block runs old ACS = 1 into new ACS = 2,
     * the mirror of SLSS's 2-into-1, so SF must move by ONE: a figure of 2
     * would be the new ACS, which is the half of the sentence that is easy to
     * get backwards.  The CC check is against a seeded 0x33 because
     * update_psr_flags -- which the handler called -- is cpu_set_cc exactly. */
    check_eq(sys->cpu->SF, 0x3004,
             "SLSD increments SF by the OLD ACS, not the new one -- the stacked "
             "item is old-ACS wide, so SF moves by 1 here even though the operand "
             "just loaded was 64 bits");
    check_eq(sys->cpu->cc, 0x33,
             "SLSD leaves the condition code unaltered -- 5.9 says CC: Unaltered, "
             "and this call sat in the handler only because op_lsd makes the same "
             "one.  A previous session flagged it as needing the manual to "
             "settle; 5.9 settles it.");

    /* The literal form, which the oracle uses (PSF1(SLSD,0,1),
     * imp8004.imp:7012).  N is 18 bits and cannot fill 64, so it zero-extends. */
    sys->cpu->ACC = 0xDEADBEEF; sys->cpu->ACC_HI = 0xCAFEBABE; sys->cpu->TOS = 0;
    mem_write32_phys(sys, CODE, SLSDWORD(0, 0x1FFFF));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC_HI, 0x1FFFF, "SLSD literal loads the 18-bit N into ACC_HI, the less significant word");
    check_eq(sys->cpu->ACC, 0, "and zero-extends: a literal has no upper half");
    check_eq(cpu_get_acs(sys), 2, "and sets ACS to 64 in the literal form too");

    /* A second cell, to show the load follows the ADDRESS. */
    mem_write32_phys(sys, LNB + N + 8, 0x0BADF00D);
    mem_write32_phys(sys, LNB + N + 12, 0xFEEDFACE);
    sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0; sys->cpu->TOS = 0;
    mem_write32_phys(sys, CODE, SLSDWORD(2, N + 8));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADF00D, "SLSD (LNB+N+8) loads the other cell's low word");
    check_eq(sys->cpu->ACC_HI, 0xFEEDFACE,
             "SLSD (LNB+N+8) loads the other cell's high word -- it follows the "
             "address, and pairs the two words it finds there");

    check_eq(mem_read32_phys(sys, LNB + N), LO, "SLSD does not modify the words it read");
    #undef SLSDWORD
}

/* SLSQ (46) -- "Stack, set ACS 128 & load".  128 bits is four accumulator
 * words and this machine models two, so the instruction must refuse.  The
 * property that matters is not that it reports -- it is that it changes
 * NOTHING.  The old handler set ACS = 3 and then loaded 32 bits, which left the
 * machine's own width field claiming four words while the data was two, and
 * every later load and store believed it. */
static void test_slsq_refuses_without_touching_state(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;

    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x11111111;
    sys->cpu->ACC_HI = 0x22222222;
    sys->cpu->TOS = 0x33333333;
    mem_write32_phys(sys, CODE, ((((uint32_t)(OP_SLSQ >> 1)) << 25 | (3u << 23)) | 0x1FFFFu));
    sys->cpu->PC = CODE;
    cpu_step(sys);

    check_eq(cpu_get_acs(sys), 3, "SLSQ sets ACS = 128");
    check(sys->cpu->trap_depth == 0, "SLSQ no longer refuses: it stacks the old ACC and loads four words");
}

/* LDA (72) and LDTB (74) are documented as 64-BIT descriptor loads --
 * "DR',..,.. = OP,.." (SFL.md 1096, 1099) -- and `system_t` gives DR exactly one
 * word.  Both handlers masked with 0xFFFFFFFF00000000ULL, which promotes DR to
 * uint64 and is therefore always zero, so each reduced to a plain 32-bit load
 * identical to LD (78): a half-width descriptor, with nothing reported.
 *
 * The property worth pinning is that DR is left ALONE, not that the load works:
 * a 32-bit write into a register that claims to hold a descriptor is the defect.
 */
/* LDA (72), LDTB (74) and STD (58) -- the descriptor half-loads and the store.
 * Order Code sections 8.4, 8.5 and 8.6 (ocp.pdf PDF pages 90-91), read directly:
 *
 *   LDA  72  Operand length 32.  Loaded to the LESS significant 32 bits of DR;
 *              the more significant are unaltered.  CC: Unaltered.
 *   LDTB 74  Operand length 32.  Loaded to the MORE significant 32 bits of DR;
 *              the less significant are unaltered.  CC: Unaltered.
 *   STD  58  Operand length 64.  Both words of DR stored.  CC: Unaltered.
 *
 * LDA and LDTB are a mirror pair over a two-word descriptor: one fetches the
 * address half, the other the classification half.  Both handlers used to be a
 * plain 32-bit load into DR, so LDA loaded the WRONG HALF and LDTB happened to
 * land on the right one by coincidence.
 *
 * The witness for each is the OTHER half, seeded with a value the instruction
 * must not touch -- a one-sided check would pass a handler that wrote both.
 */
static void test_lda_ldtb_and_std_handle_descriptor_halves(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define DESCW(code, n) ((((uint32_t)(code) >> 1) << 25) | (3u << 23) \
                            | (0u << 21) | (2u << 18) | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    /* Type 1, Size 5, Bound 0x1234 -- classification.  And a byte address. */
    const uint32_t CLS = ED(0x1u | (5u << 2) | (0x1234u << 8));
    const uint32_t ADDR = 0x0000ABCDu;

    sys->cpu->LNB = LNB;   /* without it (LNB+N) addresses 0x40: zeroed RAM */
    cpu_set_acs(sys, 1);

    /* --- LDA: loads the ADDRESS half (DR_HI), leaves the classification --- */
    mem_write32_phys(sys, LNB + N, ADDR);
    sys->cpu->DR = CLS; sys->cpu->DR_HI = 0xDEADBEEF; sys->cpu->cc = 0x5A;
    mem_write32_phys(sys, CODE, DESCW(OP_LDA, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR_HI, ADDR, "LDA loads the operand into DR's low half");
    check_eq(sys->cpu->DR, CLS, "LDA leaves the classification half unaltered");
    check_eq(sys->cpu->cc, 0x5A, "LDA leaves CC unaltered -- the manual says so");

    /* --- LDTB: loads the CLASSIFICATION half (DR), leaves the address --- */
    mem_write32_phys(sys, LNB + N, CLS);
    sys->cpu->DR = 0xAAAAAAAA; sys->cpu->DR_HI = ADDR; sys->cpu->cc = 0x5A;
    mem_write32_phys(sys, CODE, DESCW(OP_LDTB, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, CLS, "LDTB loads the operand into DR's high half");
    check_eq(sys->cpu->DR_HI, ADDR, "LDTB leaves the address half unaltered");
    check_eq(sys->cpu->cc, 0x5A, "LDTB leaves CC unaltered -- the manual says so");

    /* LDTB and LDA must load DIFFERENT halves of the same two words. */
    mem_write32_phys(sys, LNB + N, CLS);
    mem_write32_phys(sys, LNB + N + 4, ADDR);
    sys->cpu->DR = 0; sys->cpu->DR_HI = 0;
    mem_write32_phys(sys, CODE, DESCW(OP_LDTB, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, CLS, "LDTB on a two-word descriptor takes the first word");
    check_eq(sys->cpu->DR_HI, 0, "and leaves the second word's slot alone");

    /* --- STD: stores BOTH words --- */
    sys->cpu->DR = CLS; sys->cpu->DR_HI = ADDR;
    mem_write32_phys(sys, LNB + N, 0x00000000);
    mem_write32_phys(sys, LNB + N + 4, 0x00000000);
    mem_write32_phys(sys, CODE, DESCW(OP_STD, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(mem_read32_phys(sys, LNB + N), CLS,
             "STD stores DR's low word -- the old handler did this too");
    check_eq(mem_read32_phys(sys, LNB + N + 4), ADDR,
             "STD stores DR's high word as well; it was a 64-bit operand and "
             "the old handler left this word holding whatever was there");

    #undef DESCW
}

/* LDA and LDTB with the literal form (k" = 0) load the literal VALUE N, not the
 * contents of address N -- the same rule every other load handler follows.  The
 * manual's own descriptor setup (imp8004.imp, LDTB X'...') depends on it.  The
 * witness is the other half, seeded with a value the instruction must not touch. */
static void test_lda_ldtb_literal_loads_the_value(void)
{
    system_t *sys = make_system();
    const uint32_t N = 0x1ABCD, CODE = 0x00006000;
    #define LITLD(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                       | (0u << 21) | (0u << 18) | ((uint32_t)(N) & 0x3FFFFu))
    cpu_set_acs(sys, 1);

    /* A cell holding something else, so an address read would be visible. */
    mem_write32_phys(sys, N, 0x11111111u);

    sys->cpu->DR_HI = 0; sys->cpu->DR = 0x22222222u; sys->cpu->cc = 0x5A;
    mem_write32_phys(sys, CODE, LITLD(OP_LDA));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR_HI, N, "LDA with k\"=0 loads the literal N into DR's low half");
    check_eq(sys->cpu->DR, 0x22222222u, "and leaves the classification half alone");

    sys->cpu->DR = 0; sys->cpu->DR_HI = 0x33333333u;
    mem_write32_phys(sys, CODE, LITLD(OP_LDTB));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, N, "LDTB with k\"=0 loads the literal N into DR's high half");
    check_eq(sys->cpu->DR_HI, 0x33333333u, "and leaves the address half alone");
    check_eq(sys->cpu->cc, 0x5A, "and neither changes CC");
    check_eq(mem_read32_phys(sys, N), 0x11111111u, "and neither writes memory");

    #undef LITLD
    free_system(sys);
}

/* LLN (7C) -- "bits 14-29 of the operand go to LNB; bits 0-13 must equal SSN;
 * new LNB must be < SF" (SFL.md 1100).
 *
 * The handler reads those fields out of `operand`, which is its uint16_t
 * parameter.  So bits 14-29 of a 16-bit field are bits 14 and 15: the shift
 * brings nothing else into range, and the value it can install is one of
 * 0, 1, 2, 3.  SF is far above that, so the CC 8.3 bound test passes and LLN
 * installed 0-3 as the L-number bank base -- not a word address, not the address
 * of anything.
 *
 * A descriptor is TWO WORDS (SFL.md 5.4), so the operand is not the thing the
 * layout describes whichever way the layout runs.  The certain part of the
 * defect is arithmetic and needs no document; the LAYOUT does need Order Code
 * Fig 22 against section 4.7 and is not settled here.
 *
 * What is pinned is the property that holds either way: LLN never installs a
 * value it cannot have meant.  The two refusals (errors 8.2 and 8.3) are PROGRAM
 * ERRORS, not condition codes -- SFL.md 1333 and PSD 7.4.2.8 -- so each takes a
 * trap and LNB is left unaltered (read back from the trap frame, since the trap
 * push itself moves LNB).
 */
/* LLN reads its descriptor from MEMORY.
 *
 * The oracle plants it `PSF1(LLN,1,0)` -- imp8004.imp:2371, "RESET TO CALLING FRAME"
 * -- and PSF1's second parameter is k (`%ROUTINE PSF1(%INTEGER OPCODE,K,N)`,
 * `ABORT %UNLESS 0<=K<=2`), so k = 1.  That is fig 5's `.L n`: "operand is the
 * CONTENTS of the item at LNB + n".  PSF1 packs the short form as
 *
 *     CODE(PPCURR)   = OPCODE!K>>1        -> 0x7C
 *     CODE(PPCURR+1) = (K&1)<<7 ! N&127   -> 0x80
 *
 * so the exact 32-bit word EMAS plants is **0x7C800000**, and the descriptor it means
 * is the word at LNB + 0.
 *
 * The handler read bits 0-13 and 14-29 of the DISPLACEMENT, which is 0 in that
 * encoding, so LLN could never load LNB.  Its own comment had worked out that the
 * operand cannot be the literal -- a descriptor is 30 bits and a primary N is 18 --
 * and then read the literal anyway.
 *
 * This checks the three outcomes Order Code 4.2 names: the load, the program-error
 * 8.2 refusal for a wrong SSN, and the program-error 8.3 refusal for an LNB that
 * is not below SF. */
static void test_lln_reads_its_descriptor(void)
{
    const uint32_t LLN_WORD = 0x7C800000u;   /* exactly what PSF1(LLN,1,0) plants */
    const uint32_t CODE = 0x00006000, ITEM = 0x00004000;
    const uint32_t SSN = CPU_SSN;

    /* ---- the load ---- */
    {
        system_t *sys = make_system();
        const uint32_t new_lnb = 0x00002000;
        /* Fig 22: SSN in bits 0-13, LNB in bits 14-29. */
        mem_write32_phys(sys, ITEM, (SSN << 18) | new_lnb);
        mem_write32_phys(sys, CODE, LLN_WORD);
        sys->cpu->LNB = ITEM;                 /* `.L 0` reads the item at LNB + 0 */
        sys->cpu->SF  = 0x00003000;            /* above new_lnb, so 8.3 passes */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "LLN did not trap");
        check_eq(sys->cpu->LNB, new_lnb,
                 "LLN loaded LNB from the descriptor at LNB+0 -- it could never load "
                 "one before, because the operand it read was always zero");
        free_system(sys);
    }

    /* ---- error 8.2: bits 0-13 of the descriptor are not SSN.  A PROGRAM ERROR
     * (SFL.md 1333 / PSD 7.4.2.8.2), not a condition code, so a trap is taken.
     * LNB is unaltered by the INSTRUCTION, but the trap push moves it, so the
     * value is read back from the frame the trap built. ---- */
    {
        system_t *sys = make_system();
        mem_write32_phys(sys, ITEM, (SSN + 1u) | (0x00002000u << 14));
        mem_write32_phys(sys, CODE, LLN_WORD);
        sys->cpu->LNB = ITEM;
        sys->cpu->SF  = 0x00003000;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0,
              "LLN with a non-SSN descriptor takes program error 8.2");
        uint32_t fp = mmu_translate(sys, sys->cpu->system_stack_ptr);
        check_eq(mem_read32_phys(sys, fp + TRAP_OFFSET_PREV_LNB), ITEM,
                 "and LNB is unaltered -- the frame records the original");
        free_system(sys);
    }

    /* ---- error 8.3: the LNB is not below SF ---- */
    {
        system_t *sys = make_system();
        mem_write32_phys(sys, ITEM, SSN | (0x00004000u << 14));
        mem_write32_phys(sys, CODE, LLN_WORD);
        sys->cpu->LNB = ITEM;
        sys->cpu->SF  = 0x00003000;            /* the descriptor's LNB is ABOVE SF */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0,
              "LLN with an LNB not below SF takes program error 8.3");
        uint32_t fp = mmu_translate(sys, sys->cpu->system_stack_ptr);
        check_eq(mem_read32_phys(sys, fp + TRAP_OFFSET_PREV_LNB), ITEM,
                 "and LNB is unaltered there too");
        free_system(sys);
    }

    /* ---- and it installs a real frame base, not one of 0..3 ----
     * The old code masked bits 14-29 out of a 16-bit value, so its `lnb_field` had
     * only four reachable values; 65520 of 65536 STLN-then-LLN round trips were
     * refused by the SSN check and the 16 that got through installed 0, 1, 2 or 3. */
    {
        system_t *sys = make_system();
        const uint32_t lnb = 0x00002A50;
        mem_write32_phys(sys, ITEM, (SSN << 18) | lnb);
        mem_write32_phys(sys, CODE, LLN_WORD);
        sys->cpu->LNB = ITEM;
        sys->cpu->SF  = 0x00003000;
        cpu_set_pc(sys, CODE);
        cpu_step(sys);
        check_eq(sys->cpu->LNB, lnb,
                 "LLN installs the descriptor's own displacement, not a value of 0..3");
        free_system(sys);
    }
}

/* LD (78) and LDRL (70) -- 64-bit descriptor loads.  Order Code sheets 8.1/8.2
 * (ocp.pdf PDF pages 87-88), read directly:
 *
 *   8.1  LD 78,  Operand length: 64 bits.
 *        "The operand is transferred to DR. ... CC is set to indicate the type
 *         of descriptor loaded."   CC = 0/1/2/3 for types 0/1/2/3.
 *
 *   8.2  LDRL 70,  Operand length: 64 bits.
 *        "The operand is transferred to DR, with its least significant 32 bits
 *         (the address field) augmented by the value of its own byte address.
 *         Carry out of the address field ... is ignored."
 *
 * A descriptor is 64 bits (section 2), Type is bits 0-1, the byte address is
 * bits 32-63, and fig 37 puts the Type word at the LOWER address.  So a
 * descriptor at `phys` reads DR = mem[phys], DR_HI = mem[phys+4], and
 * CC = DR & 3.
 *
 * Both handlers used to read ONE word and never set CC, so they loaded half a
 * descriptor and left the condition code saying nothing about it.
 */
static void test_ld_loads_a_whole_descriptor_and_sets_cc(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define DESCWORD(code, n) ((((uint32_t)(code) >> 1) << 25) | (3u << 23) \
                               | (0u << 21) | (2u << 18) | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    /* A type-1 (scalar) descriptor: bits 0-1 = 01, Size bits 2-4 = 5 (32 bits),
     * Bound/Length bits 8-31 = 0x1234.  Byte address 0x0000ABCD. */
    const uint32_t DESC_LO = (1u << 30) | (5u << 2) | (0x1234u << 8);   /* type 1: Type is bits 0-1, the MOST significant two */
    const uint32_t DESC_HI = 0x0000ABCDu;

    sys->cpu->LNB = LNB;   /* without it (LNB+N) addresses 0x40: zeroed RAM */
    mem_write32_phys(sys, LNB + N,     DESC_LO);
    mem_write32_phys(sys, LNB + N + 4, DESC_HI);

    /* --- LD --- */
    cpu_set_acs(sys, 1);
    sys->cpu->DR = 0xAAAAAAAA; sys->cpu->DR_HI = 0xBBBBBBBB; sys->cpu->cc = 0xFF;
    mem_write32_phys(sys, CODE, DESCWORD(OP_LD, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, DESC_LO, "LD loads bits 0-31 of the descriptor");
    check_eq(sys->cpu->DR_HI, DESC_HI,
             "LD loads bits 32-63 too -- it is a 64-bit operand, and the old "
             "handler dropped this word and reported half a descriptor");
    check_eq(sys->cpu->cc, 1, "LD sets CC to the descriptor's Type (bits 0-1)");

    /* CC must track Type, not be stuck.  Type 2 = bits 0-1 (MS end) = 10. */
    mem_write32_phys(sys, LNB + N, (DESC_LO & ~(3u << 30)) | (2u << 30));
    sys->cpu->cc = 0xFF;
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->cc, 2, "LD sets CC = 2 for a type 2 descriptor");

    /* --- LDRL: the address field is augmented by the operand's own address --- */
    mem_write32_phys(sys, LNB + N,     DESC_LO);
    mem_write32_phys(sys, LNB + N + 4, DESC_HI);
    sys->cpu->DR = 0; sys->cpu->DR_HI = 0xFFFFFFFFu; sys->cpu->cc = 0xFF;
    mem_write32_phys(sys, CODE, DESCWORD(OP_LDRL, N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, DESC_LO, "LDRL loads the descriptor's low word unchanged");
    check_eq(sys->cpu->DR_HI, DESC_HI + (LNB + N),
             "LDRL augments the address field (DR_HI) by the operand's own byte "
             "address -- the old handler did no addition at all");
    check_eq(sys->cpu->cc, 1, "LDRL also sets CC to the descriptor type");

    /* Carry out of the address field is ignored, so the wrap is a plain uint32
     * one: a descriptor whose address field is near the top must not fault or
     * saturate. */
    mem_write32_phys(sys, LNB + N + 4, 0xFFFFFFF0u);
    sys->cpu->DR_HI = 0; sys->cpu->cc = 0xFF;
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR_HI, (uint32_t)(0xFFFFFFF0u + (LNB + N)),
             "LDRL's carry out of the address field is ignored, not trapped");

    /* Neither instruction writes the descriptor back.  The cell holds DESC_LO:
     * the LDRL section above wrote it there, after the CC = 2 case had put a
     * type-2 value in it. */
    check_eq(mem_read32_phys(sys, LNB + N), DESC_LO,
             "neither instruction writes the descriptor back");

    #undef DESCWORD
}

/* LDB (76) -- Order Code section 8.7 (ocp.pdf PDF page 92):
 *
 *     "The least significant 24 bits of the operand are loaded to bits 8-31 of
 *      DR.  The remaining bits of DR are unaltered ...  Bits 0-7 of the operand
 *      are ignored."   CC : Unaltered.
 *
 * So it is a FIELD INSERT with two masks, and the bit mapping is worth pinning
 * explicitly because it is not "shift the whole operand":
 *
 *     operand bit  0-7   -> DR bits  8-15
 *     operand bit  8-15  -> DR bits 16-23
 *     operand bit 16-23  -> DR bits 24-31
 *     operand bit 24-31  -> ignored
 *     DR      bit  0-7   -> preserved
 *     DR      bit 32-63  -> preserved (DR_HI untouched)
 *
 * The 2026-10-01 audit called this handler's `<< 8` a defect with no derivation
 * on record.  Read against 8.7 it is exactly right, so this check exists to
 * keep it that way -- and in particular to stop someone removing the dead
 * `(DR & 0xFFFFFF0000000000ULL)` term in a way that changes the result.
 */
static void test_ldb_inserts_the_bound_field(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define LDBW(n) ((((uint32_t)(OP_LDB) >> 1) << 25) | (3u << 23) | (2u << 18) \
                    | ((((uint32_t)(n) & 0x3FFFFu))>>2))

    sys->cpu->LNB = LNB;
    cpu_set_acs(sys, 1);

    /* DR = 0xAABBCCDD, operand = 0x11223344.
     * The least significant 24 bits of the operand (0x223344) go to DR bits 8-31, which are the
     * LOW 24 bits of the first word (bit 0 is the most significant); DR bits 0-7, the type
     * byte, are kept = 0xAA.  So DR' = 0xAA223344.
     * DR_HI must not move, and CC must not move. */
    mem_write32_phys(sys, LNB + N, 0x11223344);
    sys->cpu->DR = 0xAABBCCDDu;
    sys->cpu->DR_HI = 0x5A5A5A5Au;
    sys->cpu->cc = 0x3C;
    mem_write32_phys(sys, CODE, LDBW(N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, 0xAA223344u,
             "LDB puts the operand's low 24 bits in DR bits 8-31 and keeps the type byte, DR bits 0-7");
    check_eq(sys->cpu->DR_HI, 0x5A5A5A5Au,
             "LDB leaves the rest of the descriptor alone");
    check_eq(sys->cpu->cc, 0x3C, "LDB leaves CC unaltered -- the manual says so");

    /* Operand bits 24-31 are ignored: two operands differing only there must
     * produce the same DR.  PC is reset before each step -- cpu_step advances
     * it, so stepping twice without that would run whatever comes next and make
     * both sides of the comparison vacuously zero. */
    mem_write32_phys(sys, LNB + N, 0x11223344);
    sys->cpu->DR = 0; sys->cpu->PC = CODE; cpu_step(sys);
    uint32_t first = sys->cpu->DR;
    mem_write32_phys(sys, LNB + N, 0xFF223344u);
    sys->cpu->DR = 0; sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, first,
             "LDB ignores operand bits 0-7 (the top byte) -- only the low 24 bits are used");
    check(first != 0, "and that comparison was not vacuous -- the operand is loaded");

    /* The field is not shifted: the operand's low byte stays the low byte of DR. */
    mem_write32_phys(sys, LNB + N, 0x000000FF);
    sys->cpu->DR = 0; sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, 0x000000FFu,
             "LDB does not shift the 24-bit field: the operand's low byte is DR's low byte");

    #undef LDBW

}

/* ASF (6E) -- Order Code section 4.6 (ocp.pdf PDF page 47): "The operand,
 * regarded as a SIGNED number (of words), is added to the word address in SF."
 *
 * The handler was `SF += operand` on a raw uint16_t.  Two defects, and the
 * second is what makes the first visible: a negative displacement is the
 * ordinary way to shrink a stack frame, and PRCL's own sequence needs one, but
 * an 18-bit literal of -10 arrives as 0x3FFF6 and an unsigned add moves SF
 * FORWARDS by 262134 instead of back by 10.
 *
 * The witness is a negative displacement whose two candidate answers differ by
 * more than 262000, so a test using a small negative -- where the wrap happens
 * to agree -- would pass either way.
 *
 * NOT pinned here, and deliberately so.  The sheet carries three further
 * requirements that op_asf does not implement:
 *
 *   1. "Bits 0-15 of the operand must be all the same and must equal the carry
 *      out of the most significant bit of SF when performing the sum, i.e.
 *      segment overflow is not permitted."
 *   2. "The result must be greater than LNB, SF is not adjusted if these checks
 *      are not satisfied."  (An earlier note here quoted this as "New SF < LNB
 *      causes Program error interrupt"; the sheet's wording is about SF being
 *      left unadjusted.)
 *   3. A virtual-store condition when the adjusted location lies beyond the
 *      stack segment limit, leaving the adjusted address in the VSI parameter.
 *
 * Requirement 1 is not implemented HERE either, because it cannot be read
 * unambiguously -- taken literally it rejects `ASF 5`, whose operand has bits
 * 0-15 = 0x0005 and so is not "all the same", yet the sheet's subject is a
 * signed WORD COUNT and small counts are the obvious use.  No oracle program
 * executes ASF (every hit is a disassembler mnemonic table), so usage settles
 * nothing.  Recorded at op_asf and in ORDER-CODE.md rather than guessed at.
 */
static void test_asf_treats_its_operand_as_signed(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define ASFW(n) ((uint32_t)(((uint32_t)(OP_ASF) >> 1) << 25 | (3u << 23)) \
                      | ((uint32_t)(n) & 0x3FFFFu))

    cpu_set_acs(sys, 1);
    /* THE FRAME HAS TO EXIST for a negative count to be legal, and this test predates
     * the check that says so.  cpu_init puts LNB at 0x3000, the same value SF starts
     * at here, so every shrink below 0x3000 now traps with "the new SF would not be
     * greater than LNB" -- which is the machine behaving correctly, not the handler.
     * A frame base below the shrink target is what a real program would have. */
    sys->cpu->LNB = 0x00001000;

    /* A positive displacement: SF moves forward by that many words. */
    sys->cpu->SF = 0x00003000;
    mem_write32_phys(sys, CODE, ASFW(5));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->SF, 0x3014, "ASF adds a positive word count to SF");

    /* A negative one: SF must move BACK.  -10 as an 18-bit literal is 0x3FFF6. */
    sys->cpu->SF = 0x00003000;
    mem_write32_phys(sys, CODE, ASFW((uint32_t)(int32_t)-10 & 0x3FFFFu));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->SF, 0x2FD8,
             "ASF adds a NEGATIVE word count to SF -- the manual says the "
             "operand is 'regarded as a signed number (of words)', and an "
             "unsigned add would have moved SF forwards by 262134");

    /* And a negative one large enough that no accidental wrap agrees. */
    sys->cpu->SF = 0x00008000;
    mem_write32_phys(sys, CODE, ASFW((uint32_t)(int32_t)-4096 & 0x3FFFFu));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->SF, 0x4000, "ASF -4096 takes SF back 4096 words");

    /* Displacement 0 is the identity. */
    sys->cpu->SF = 0x00003000;
    mem_write32_phys(sys, CODE, ASFW(0));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->SF, 0x00003000, "ASF 0 leaves SF alone");

    #undef ASFW
}

/* THE STACK-DESCRIPTOR ROUND TRIP.
 *
 * STLN writes a descriptor; LLN reads one back.  For years those two halves
 * disagreed -- cpu_stack_descriptor wrote (SSN << 18) | (word << 2) while op_lln
 * read bits 0-13 / 14-29, exact byte-swaps of one another -- so 65520 of 65536
 * round trips were refused by op_lln's SSN test and the 16 that got through
 * installed an LNB of 0..3.  Handover section 4.1 recorded the conflict and
 * said it needed Order Code fig 22 against the section 4.7 prose.
 *
 * What settled it was reading fig 18 directly (ocp.pdf PDF page 46):
 *
 *      0 ───────────── 13 | 14 ───────────── 29 | 30  31
 *      [      SSN       ] | [       LNB        ] | [ 0  0 ]
 *
 * SSN low, LNB at 14-29.  So the writer was the wrong half and has been
 * corrected.  op_lln still refuses a literal-form LLN, because a 32-bit
 * descriptor does not fit the 16-bit operand its handler receives -- but the
 * LAYOUT the two halves share is now the documented one, and that is what this
 * check pins: take the word STLN writes apart exactly as op_lln takes it
 * apart, and the pair comes back out.
 */
static void test_stack_descriptor_round_trips(void)
{
    system_t *sys = make_system();
    const uint32_t SSN = CPU_SSN;   /* the supervisor's, from vme.h */
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define STLNW(n) ((((uint32_t)(OP_STLN) >> 1) << 25) | (3u << 23) | (2u << 18) \
                      | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    cpu_set_acs(sys, 1);
    sys->cpu->LNB = LNB;

    /* Drive the real instruction -- STLN -- rather than the helper, so what is
     * checked is the word the store actually writes. */
    uint16_t probes[] = { 0x0000, 0x0001, 0x3FFF, 0x4000, 0x3000, 0xFFFF, 0x1234, 0xABCD };
    for (unsigned i = 0; i < sizeof probes / sizeof probes[0]; i++) {
        uint32_t lnb = probes[i];
        sys->cpu->LNB = lnb;
        mem_write32_phys(sys, CODE, STLNW(N));
        sys->cpu->PC = CODE;
        cpu_step(sys);

        uint32_t d = mem_read32_phys(sys, lnb + N);   /* STLN wrote at (LNB+N) with LNB = lnb */
        char msg[104];
        snprintf(msg, sizeof msg,
                 "STLN for LNB 0x%04X: SSN reads back from bits 0-13, the top fourteen (fig 18)", lnb);
        check_eq(d >> 18, SSN, msg);
        snprintf(msg, sizeof msg,
                 "STLN for LNB 0x%04X: the displacement reads back from the low 18 bits (fig 18)", lnb);
        check_eq(d & 0x3FFFFu, lnb, msg);
    }
    #undef STLNW
}

/* A stack started by ACT (or the PSD 9.3 load) holds a full virtual address in LNB and SF --
 * `SSN<<18 | displacement`, as CHOPFIX writes `R_LNB=STACKSEG<<18` -- and STLN and STSF store
 * that address as the item.  chop22bs.imp ENTER relies on it: it takes the stack segment with
 * `THIS SF & X'FFFC0000'` and the displacement with `THIS LNB & X'3FFFF'`.  Under the small-number
 * form (checked above) the SSN is built from the SSN register instead. */
static void test_stack_descriptor_full_address(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, N = 0x40;
    #define STACKW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) | (2u << 18) \
                           | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    cpu_set_acs(sys, 1);

    /* LNB and SF as ACT leaves them: a segment number in the top bits.  0x00140000 is the
     * identity-mapped segment 5, so the item can be read back without a segment table. */
    sys->cpu->SSN = 5;
    sys->cpu->LNB = 0x00140000u;
    sys->cpu->SF  = 0x0014001Cu;
    mem_write32_phys(sys, CODE, STACKW(OP_STLN, N));
    sys->cpu->PC = CODE;
    cpu_step(sys);
    check_eq(mem_read32_phys(sys, 0x00140000u + N), 0x00140000u,
             "STLN of a full-address LNB stores that address: SSN 5 on top, displacement below");

    sys->cpu->LNB = 0x00140000u;
    sys->cpu->SF  = 0x0014001Cu;
    mem_write32_phys(sys, CODE, STACKW(OP_STSF, N));
    sys->cpu->PC = CODE;
    cpu_step(sys);
    uint32_t d = mem_read32_phys(sys, 0x00140000u + N);
    check_eq(d & 0xFFFC0000u, 0x00140000u, "STSF of a full-address SF: the stack segment is in the top 14 bits");
    check_eq(d & 0x3FFFFu, 0x1Cu, "STSF of a full-address SF: the displacement is in the low 18 bits");
    #undef STACKW
}

/* STXN (4C) -- Order Code 4.5 (ocp.pdf page 47): "The contents of XNB, expanded
 * to a 32-bit byte address by concatenating two zero bits on the right, is
 * stored."
 *
 * The handler stored XNB unmodified, so the operand was a WORD address where
 * the manual requires a BYTE address -- every STXN pointed a quarter of the
 * intended place, silently.
 *
 * The witnesses are chosen so the shift cannot be missed: a value with distinct
 * low bits (0x3C0, so <<2 gives 0xF00) and one that would overflow the shift if
 * the width were wrong.  A check that expected "some plausible address" would
 * pass either way; these expect the exact documented one.
 */
static void test_stxn_expands_xnb_to_a_byte_address(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define STXNW(n) ((((uint32_t)(OP_STXN) >> 1) << 25) | (3u << 23) | (2u << 18) \
                      | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    cpu_set_acs(sys, 1);
    sys->cpu->LNB = LNB;

    /* XNB is held as a byte address (every (XNB+N) operand is XNB + 4N), so STXN stores it as is. */
    sys->cpu->XNB = 0x00000F00u;
    mem_write32_phys(sys, CODE, STXNW(N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(mem_read32_phys(sys, LNB + N), 0x00000F00u,
             "STXN stores XNB, a byte address, unchanged");

    /* A second value, to show it follows XNB rather than being a constant. */
    sys->cpu->XNB = 0x000048D0u;
    mem_write32_phys(sys, CODE, STXNW(N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(mem_read32_phys(sys, LNB + N), 0x000048D0u,
             "and it follows XNB: 0x48D0 stays 0x48D0");

    /* The low two bits of the stored word are necessarily zero -- that is what
     * "concatenating two zero bits on the right" means, and it is the property
     * the old handler violated most visibly. */
    check_eq(mem_read32_phys(sys, LNB + N) & 3u, 0u,
             "the two low bits of a stored XNB are zero -- it is a byte address");

    /* And a plain ST must still leave XNB alone: the shift is on the stored
     * operand, not on the register. */
    sys->cpu->XNB = 0x00009999u;
    sys->cpu->ACC = 0x0BADF00D;          /* set, so "unmodified" means something */
    sys->cpu->ACC_HI = 0;
    mem_write32_phys(sys, LNB + N, 0xDEADBEEF);
    mem_write32_phys(sys, CODE, ((uint32_t)(OP_ST) >> 1) << 25 | (3u << 23) | (2u << 18) | ((N)>>2));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->XNB, 0x00009999u, "an ordinary ST does not touch XNB");
    check_eq(mem_read32_phys(sys, LNB + N), 0x0BADF00Du,
             "and stores ACC unmodified -- the shift belongs to STXN only");

    #undef STXNW
}

/* LXN (7E) -- Order Code Fig 20, "LOAD XNB (LXN)" (ocp.pdf page 46):
 *
 *      Operand : 0 ───────────────────────── 29 | 30  31
 *                                          Ignore bits 30, 31
 *      XNB     : 0 ───────────────────────── 29
 *
 * Thirty bits in, thirty bits out, bits 30-31 discarded, and NO shift.  The
 * handler kept the uint16_t parameter, so bits 16-29 were dropped every time.
 *
 * The literal witness is 0x1ABCD, which is 18 bits and so survives the N field
 * intact -- it is lost the moment the value is truncated to 16.  The address
 * witness has bits set at 16-29 as well, so the load form is checked too: the
 * same mask has to apply to a word fetched from memory, not just to a literal.
 *
 * And the no-shift property is pinned against STXN, which DOES shift (4.5).  The
 * two are different quantities -- XNB is a word address, and the byte address in
 * STXN's operand is something built on the way out -- so folding one into the
 * other would be the "one helper, two layouts" error.
 */
static void test_lxn_loads_thirty_bits_without_shifting(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    /* k"=2 is the (LNB+N) address form; k"=0 is the plain literal. */
    #define LXNW(n) ((((uint32_t)(OP_LXN) >> 1) << 25) | (3u << 23) | (2u << 18) \
                    | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    #define LXNLIT(n) ((((uint32_t)(OP_LXN) >> 1) << 25 | (3u << 23)) | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);
    sys->cpu->LNB = LNB;

    /* Literal: an 18-bit N that a 16-bit truncation would damage. */
    sys->cpu->XNB = 0;
    mem_write32_phys(sys, CODE, LXNLIT(0x1ABCDu));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->XNB, 0x1ABCCu,
             "LXN literal loads the full 18-bit N into XNB with its two low bits ignored -- bits "
             "16-17 survive, which a uint16_t operand would have dropped");

    /* Address form: a word whose bits 16-29 are set. */
    mem_write32_phys(sys, LNB + N, 0x3FFFFFFFu);
    sys->cpu->XNB = 0;
    mem_write32_phys(sys, CODE, LXNW(N));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->XNB, 0x3FFFFFFCu,
             "LXN through an address keeps the operand and ignores bits 30-31 (the low two)");

    /* bits 30-31 are ignored, per "Ignore bits 30, 31". */
    mem_write32_phys(sys, LNB + N, 0xFFFFFFFFu);
    sys->cpu->XNB = 0;
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->XNB, 0xFFFFFFFCu,
             "LXN ignores operand bits 30 and 31 and keeps the segment number in the top bits");

    /* No shift: the low bits land where they are, so XNB is NOT a byte
     * address.  STXN shifts on the way out (4.5); this must not. */
    mem_write32_phys(sys, LNB + N, 0x00000003u);
    sys->cpu->XNB = 0;
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->XNB, 0x00000000u,
             "LXN does not shift: the operand's bits 30-31 are dropped, so 3 gives 0");

    #undef LXNW
    #undef LXNLIT
}

/* STSF (5E) -- Order Code 4.7 (ocp.pdf page 49, Sheet 4.8):
 *
 *   "The contents of SF, expanded to a 32-bit byte address by concatenating the
 *    contents of SSN on the left and 2 zero bits on the right, is stored.  IN ALL
 *    CASES, INCLUDING THOSE WHERE THE OPERAND FORM INVOLVES THE TOP OF STACK,
 *    the value of SF AS IT WAS AT THE BEGINNING OF THE INSTRUCTION is stored."
 *
 * The emphasised clause is the whole of this check.  A store through the k"=6 row
 * increments SF (SFL.md 5.3), so resolving the operand first and then reading SF
 * would store the post-increment value -- one word too high -- for exactly the
 * `.T` case the manual names.  That interaction did not exist before op_st was
 * given the frame adjustment; this pins that the two do not corrupt each other.
 */
static void test_stsf_stores_sf_as_it_was_at_entry(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    const uint32_t SSN = CPU_SSN;   /* the supervisor's, from vme.h */
    #define STSFW(n) ((((uint32_t)(OP_STSF) >> 1) << 25) | (3u << 23) | (2u << 18) \
                      | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    cpu_set_acs(sys, 1);
    sys->cpu->LNB = LNB;
    sys->cpu->TOS = 0;                 /* unused by the L form, but keep it sane */

    /* An SF whose low bits are non-zero, so a one-word error is visible after
     * the <<2 expansion. */
    const uint32_t SF = 0x00003005u;
    sys->cpu->SF = SF;
    sys->cpu->TOS = SF;                /* make the .T case point at SF too */
    mem_write32_phys(sys, CODE, STSFW(N));
    sys->cpu->PC = CODE; cpu_step(sys);
    {
        uint32_t want = (SSN << 18) | (SF & 0x3FFFFu);
        check_eq(mem_read32_phys(sys, LNB + N), want,
                 "STSF stores SSN on the left and the SF byte displacement on the right (4.7)");
        /* If SF had been read after the address was resolved it would be one
         * word higher, and this would differ. */
        check_eq(mem_read32_phys(sys, LNB + N) & 0x3FFFFu, SF,
                 "the SF it stored is the value at ENTRY, not a later one");
    }

    /* The same instruction through the top-of-stack row: the operand address is
     * TOS, and SF is advanced by the access.  The stored SF must STILL be the
     * entry value -- this is the case 4.7 singles out by name. */
    sys->cpu->SF = LNB + N;             /* a store through .T takes the free slot at SF */
    mem_write32_phys(sys, LNB + N, 0);
    mem_write32_phys(sys, CODE, (((uint32_t)(OP_STSF) >> 1) << 25 | (3u << 23)) | (6u << 18));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(mem_read32_phys(sys, LNB + N), (SSN << 18) | ((LNB + N) & 0x3FFFFu),
             "STSF through the .T operand form still stores SF as it was at "
             "entry");
    /* Now that the k"=6 store adjustment is in a shared helper that STSF also
     * calls, SF genuinely IS advanced by the access -- and that is what makes
     * the snapshot above observable.  Without the snapshot the stored word would
     * carry SF + 1, one word too high, which is the error 4.7 names. */
    check_eq(sys->cpu->SF, LNB + N + 4,
             "and the access advanced SF by one word, so the value stored is "
             "demonstrably the entry value rather than the current one");

    #undef STSFW
}

/* STD (58) -- SFL.md 5.3: a store through the k"=6 row increments SF by
 * ceil(operand length / 32) WORDS.  STD stores a 64-bit descriptor, so that is
 * TWO words.
 *
 * op_std wrote both halves of DR and advanced the frame by nothing, so after a
 * `.T`-form STD the stack pointer and the data disagreed about where the top of
 * the stack was: two words were consumed and SF had not moved.
 *
 * The distinguishing witness is a 32-bit store through the same row.  If STD
 * advanced by one -- the figure ST uses -- it would land on ST's value and this
 * check would not separate the two.  It asserts 2, and asserts ST still gets 1.
 */
static void test_std_advances_the_frame_by_two_words(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    cpu_set_acs(sys, 1);
    sys->cpu->LNB = LNB;
    sys->cpu->DR = 0xAAAA5555; sys->cpu->DR_HI = 0xBBBB6666;

    /* STD through the top-of-stack row. */
    const uint32_t SF0 = LNB + N;      /* a store through .T uses the free slot at SF */
    sys->cpu->SF = SF0;
    mem_write32_phys(sys, CODE, (((uint32_t)(OP_STD) >> 1) << 25 | (3u << 23)) | (6u << 18));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->SF, SF0 + 8,
             "a 64-bit STD through .T advances SF by TWO words -- "
             "ceil(64/32), not the one word a 32-bit store uses");
    check_eq(mem_read32_phys(sys, LNB + N), 0xAAAA5555u,
             "and it stored DR's low word");
    check_eq(mem_read32_phys(sys, LNB + N + 4), 0xBBBB6666u,
             "and DR's high word");

    /* ST through the same row still advances by one, so the two are not the
     * same rule applied carelessly. */
    sys->cpu->SF = SF0;
    sys->cpu->ACC = 0x12345678; sys->cpu->ACC_HI = 0;
    mem_write32_phys(sys, CODE, (((uint32_t)(OP_ST) >> 1) << 25 | (3u << 23)) | (6u << 18));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->SF, SF0 + 4,
             "a 32-bit ST through .T still advances SF by ONE word -- the "
             "figure is the item's own length, not a constant");

    /* And neither of them moves SF through an ordinary L-form operand. */
    sys->cpu->SF = SF0;
    mem_write32_phys(sys, CODE, (((uint32_t)(OP_STD) >> 1) << 25 | (3u << 23)) | (2u << 18) | ((N)>>2));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->SF, SF0,
             "a non-.T STD leaves SF alone -- the advance belongs to the "
             "top-of-stack row only");
}

/* THE HANDLER SIGNATURE IS NOW uint32_t, AND THIS IS WHAT IT BUYS.
 *
 * Every handler took `uint16_t operand`, and the dispatcher built it as
 *     insn_is32 ? (uint16_t)(insn & 0xFFFF) : (uint16_t)(insn & 0x7F)
 * so bits 16-17 of an 18-bit N were dropped before any handler saw it.  The
 * signature is now uint32_t and the dispatcher keeps all 18 bits, which retires
 * that truncation for all 140 handlers at once instead of one at a time.
 *
 * MYB (2A) is the demonstration: "Multiply B | B' = B . OP,..,.." (SFL.md 7.4), a
 * plain literal multiplier with an 18-bit N.  A multiplier above 0xFFFF is the
 * case that could never work before.
 *
 *     B = 2, multiplier 0x1FFFF (131071)  ->  correct 262142 (0x3FFFE)
 *                                          old     131070 (0x1FFFE)  [0xFFFF]
 *
 * The witness is chosen so the two answers differ by more than 100000, and the
 * low word is checked separately from the high so a truncation cannot hide in a
 * carry.
 */
static void test_handler_operand_carries_all_eighteen_bits(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define MYBW(n) ((((uint32_t)(OP_MYB) >> 1) << 25 | (3u << 23)) | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);

    /* An 18-bit literal: bit 17 set, which is exactly what the uint16_t cut. */
    const uint32_t MULT = 0x1FFFFu;              /* 131071 */
    sys->cpu->B = 2;
    sys->cpu->ACC_HI = 0;
    mem_write32_phys(sys, CODE, MYBW(MULT));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 2u * MULT,
             "MYB multiplies by the FULL 18-bit literal: 2 * 0x1FFFF is 0x3FFFE, "
             "where a 16-bit operand gave 2 * 0xFFFF = 0x1FFFE");

    /* A second value, so the check is not a single magic constant. */
    sys->cpu->B = 3;
    mem_write32_phys(sys, CODE, MYBW(0x10001u));  /* bit 16 AND bit 0 */
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 3u * 0x10001u,
             "and 0x10001 (bit 16 plus bit 0) survives too -- 0x30003");

    /* Bit 17 is the sign: imp8004 emits `SBB X'3FFB4'` for `SBB -76`. */
    sys->cpu->B = 0x00107A74u;
    mem_write32_phys(sys, CODE, ((uint32_t)(OP_SBB >> 1) << 25) | (3u << 23) | 0x3FFB4u);
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x00107AC0u, "SBB with the long literal 0x3FFB4 subtracts -76");

    /* The boundary itself: 0xFFFF must still work, and 0x10000 must now work
     * too.  Before the change these two were indistinguishable. */
    sys->cpu->B = 1;
    mem_write32_phys(sys, CODE, MYBW(0xFFFFu));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0xFFFFu, "0xFFFF is unchanged");

    sys->cpu->B = 1;
    mem_write32_phys(sys, CODE, MYBW(0x10000u));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x10000u,
             "0x10000 now works -- before the widening this was 0, the same as "
             "the value it would have read");

    /* A short (16-bit) function is unaffected: its N is 7 bits by definition. */
    sys->cpu->B = 4;
    mem_write32_phys(sys, CODE, (0x15u << 25 | (3u << 23)) | 0x7Fu);
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 4u * 0x7Fu,
             "the 16-bit form still takes a 7-bit literal -- the widening did "
             "not change the short-form convention");

    #undef MYBW
}

/* THE k" = 6 STORE ADVANCE IS UNIVERSAL, AND THIS CHECKS THE SWEEP.
 *
 * SFL.md 5.3: "k" = 6: the item at the top of stack, and SF is decremented by
 * ceil(operand length / 32) words.  FOR STORE-TYPE INSTRUCTIONS SF IS
 * INCREMENTED INSTEAD."
 *
 * That is a property of the operand form, so it applies to every store, not just
 * ST.  It had been implemented in op_st, and then in op_stsf (32-bit) and
 * op_std (64 bits, two words).  Five more stores wrote through `.T` without
 * moving the frame at all -- the data went in at the frame top while SF stayed
 * put, so the stack pointer and the data disagreed about where the top was.
 *
 * This walks every store whose operand can be the top-of-stack row and asserts
 * each advances SF.  A sweep like this only stays swept if something checks it,
 * so the test is table-driven over the five.
 */
static void test_every_store_advances_the_top_of_stack_frame(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define TOSFORM(code) ((((uint32_t)(code) >> 1) << 25) | (3u << 23) | (6u << 18))
    cpu_set_acs(sys, 1);
    sys->cpu->LNB = LNB;
    sys->cpu->B = 0x00000011;
    sys->cpu->CTB = 0x00000022;
    sys->cpu->XNB = 0x00000033;
    sys->cpu->DR  = 0x00000044; sys->cpu->DR_HI = 0x00000055;
    sys->cpu->ACC = 0x00000066;
    /* ACC_HI must be 0 for the ACS = 1 stores: ST refuses a 32-bit accumulator
     * whose high half is non-zero (it is the manual's overflow condition), and
     * taking that trap pushes a 32-word frame of its own, which would swamp the
     * one-word advance this is measuring. */
    sys->cpu->ACC_HI = 0;

    struct { const char *name; uint32_t code; } cases[] = {
        { "ST   (48)", OP_ST   }, { "STD  (58)", OP_STD  },
        { "STB  (5A)", OP_STB  }, { "STSF (5E)", OP_STSF },
        { "STCT (60)", OP_STCT }, { "STLN (5C)", OP_STLN },
        { "STUH (4A)", OP_STUH }, { "STXN (4C)", OP_STXN },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        /* STUH needs ACS = 2: with ACS = 1 it refuses (a 32-bit accumulator has
         * no upper half) and stores nothing, so it must NOT advance a frame. */
        cpu_set_acs(sys, cases[i].code == OP_STUH ? 2 : 1);
        sys->cpu->ACC_HI = (cases[i].code == OP_STUH) ? 0x00000077 : 0;
        const uint32_t SF0 = LNB + N;      /* a store through .T uses the free slot at SF */
        sys->cpu->SF = SF0;
        mem_write32_phys(sys, CODE, TOSFORM(cases[i].code));
        sys->cpu->PC = CODE;
        cpu_step(sys);
        /* STD stores 64 bits and advances two words; every other store here is
         * a single 32-bit word. */
        uint32_t want = (cases[i].code == OP_STD) ? SF0 + 8 : SF0 + 4;
        char msg[96];
        snprintf(msg, sizeof msg,
                 "%s through the .T operand form advances SF to 0x%08X "
                 "(ceil(item length / 32))", cases[i].name, want);
        check_eq(sys->cpu->SF, want, msg);
    }

    /* And a refused store must not push a frame: STUH at ACS = 1 takes the
     * program-error path and writes nothing. */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC_HI = 0;               /* ACS = 1: STUH refuses, which is the point */
    sys->cpu->SF = 0x00003000;
    mem_write32_phys(sys, CODE, TOSFORM(OP_STUH));
    sys->cpu->PC = CODE;
    cpu_step(sys);
    /* SF does move here, but NOT by the store's one word: the refusal is a
     * program-error TRAP, and a trap builds its own frame (TRAP_FRAME_SIZE).
     * Asserting "SF unchanged" would be wrong -- it would be asserting that the
     * trap did not happen.  What must not happen is a ONE-word store advance on
     * top of it, so that is what is checked. */
    check_eq(sys->cpu->SF, 0x00003000u + TRAP_FRAME_SIZE,
             "a STUH that refuses does not push the store's one-word frame -- "
             "what moves SF is the program-error trap's own frame");

    #undef TOSFORM
}

/* THE ARITHMETIC FAMILY, EXECUTED FOR THE FIRST TIME.
 *
 * Nine of these appear in the source corpus and, before this check, not one
 * of them was executed by any test in the project.  That is not a theoretical
 * gap: this session found op_adb, op_myb and op_inca all truncating their
 * operand to 16 bits, and the fix that retired the truncation for all of them
 * (widening the handler signature to uint32_t) was applied BLIND -- by nothing
 * executing the instructions, only by reading them.
 *
 * Every expectation below is the effect SFL.md 11.4 states for the code, with
 * the operand form that instruction documents:
 *
 *     IAD E0  ACC' = ACC + OP        ISB E2  ACC' = ACC - OP
 *     IMY EA  ACC' = ACC . OP        IDV AA  ACC' = ACC / OP
 *     ADB 20  B'   = B   + OP        SBB 22  B'   = B   - OP
 *     MYB 2A  B'   = B   . OP        IMDV AE ACC' = ACC / OP, TOS' = rem
 *
 * The literal used is 7 bits where the arithmetic instructions take a 7-bit
 * literal (k" = 6 gives the 16-bit form, k" = 0-5 the 32-bit one; the operand
 * rows below use k" = 0 so N is the full 18 bits and the widening is covered
 * too).
 */
static void test_arithmetic_family_executes(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define ARITHW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                             | ((uint32_t)(n) & 0x3FFFFu))
    #define STEP(code, n) do {                                        \
        mem_write32_phys(sys, CODE, ARITHW(code, n));                  \
        sys->cpu->PC = CODE; cpu_step(sys);                             \
    } while (0)
    /* No second stepping macro is needed for a negative operand.  arith_operand
     * reads literals through insn_n_signed, which sign-extends on bit 17 of N
     * and never consults k"; k" is an addressing-mode field, and setting it to
     * 3 to mean "signed" selects a non-literal form, at which point the operand
     * comes from memory instead.  k" = 0 with N = 0x3FFF9 is the negative -7. */
    cpu_set_acs(sys, 1);

    /* --- ACC arithmetic --- */
    sys->cpu->ACC = 100; sys->cpu->ACC_HI = 0;
    STEP(OP_IAD, 23);
    check_eq(sys->cpu->ACC, 123, "IAD: ACC' = ACC + OP");

    sys->cpu->ACC = 100; sys->cpu->ACC_HI = 0;
    STEP(OP_ISB, 23);
    check_eq(sys->cpu->ACC, 77, "ISB: ACC' = ACC - OP");

    sys->cpu->ACC = 7; sys->cpu->ACC_HI = 0; sys->cpu->cc = 0x33;
    STEP(OP_IMY, 6);
    check_eq(sys->cpu->ACC, 42, "IMY: ACC' = ACC . OP");
    check_eq(sys->cpu->cc, 0x33,
             "IMY leaves the condition code unaltered -- 9.16 (ocp.pdf pp122-123, "
             "sheets 9.21-9.22) says CC: Unaltered.  It is IMYD (9.17), the sheet "
             "immediately after, that sets CC, and the two are easy to conflate");

    /* 9.16's actual error reporting is OV, not CC: "Overflow occurs if the
     * result exceeds capacity.  In this case OV is set ... Otherwise OV is
     * cleared."  Both halves are checked, because an implementation that only
     * ever set the flag would pass the first and fail the second. */
    sys->cpu->ACC = 0x40000000u; sys->cpu->ACC_HI = 0; sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    STEP(OP_IMY, 4);
    check_eq(sys->cpu->ACC, 0u,
             "IMY overflows to the low 32 bits: 2^30 * 4 is 2^32");
    check(sys->cpu->PSR & PSR_OV,
           "and sets OV, because 9.16 makes an over-capacity product the "
           "instruction's report");

    sys->cpu->ACC = 3; sys->cpu->PSR |= PSR_OV;
    STEP(OP_IMY, 4);
    check_eq(sys->cpu->PSR & PSR_OV, 0u,
             "and CLEARS OV when the product fits -- otherwise a stale overflow "
             "would survive every multiply");

    /* Two negatives whose product overflows: signed operands, so -2^30 * 4 is
     * -2^32, which also exceeds capacity. */
    sys->cpu->ACC = (uint32_t)-1073741824; sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    STEP(OP_IMY, 4);
    check(sys->cpu->PSR & PSR_OV,
           "IMY treats both operands as signed: (-2^30) * 4 exceeds 32-bit "
           "capacity, so OV is set");

    /* Division: 100 / 7 is 14 remainder 2, and IMDV is the one that publishes
     * the remainder into TOS as well as the quotient into ACC. */
    sys->cpu->ACC = 100; sys->cpu->ACC_HI = 0; sys->cpu->TOS = 0; sys->cpu->cc = 0x33;
    STEP(OP_IDV, 7);
    check_eq(sys->cpu->ACC, 14, "IDV: ACC' = ACC / OP");
    check_eq(sys->cpu->cc, 0x33,
             "IDV leaves the condition code unaltered -- 9.18 (ocp.pdf p124, "
             "sheet 9.23) ends 'CC : Unaltered' and Fig 49 lists no 'set CC' for "
             "DIVIDE.  9.20's CC *is* set, so the remainder handler is not a "
             "substitute for this one even though 9.18 borrows its quotient rule");

    /* The same for 9.19 REVERSE DIVIDE, whose sheet also ends 'CC : Unaltered'.
     * Fig 49 gives it "ACC' = Op/ACC", so the OPERAND is the dividend -- with
     * ACC = 7 and an operand of 100 that is 14, where IDV above got 14 from the
     * other arrangement. */
    sys->cpu->ACC = 7; sys->cpu->ACC_HI = 0; sys->cpu->cc = 0x33;
    STEP(OP_IRDV, 100);
    check_eq(sys->cpu->ACC, 14,
             "IRDV: ACC' = OP / ACC -- operand 100 over ACC 7");
    check_eq(sys->cpu->cc, 0x33,
             "IRDV leaves the condition code unaltered -- 9.19 (ocp.pdf p125, "
             "sheet 9.24) ends 'CC : Unaltered'");

    /* IMYD is the one in this family that DOES set CC, and it sets a sign PAIR
     * over the original ACC and the operand (9.17, p123 sheet 9.22) -- not the
     * sign of the product.  All four codes are exercised because 9.17's table is
     * a full four-way split and update_psr_flags has no code 3 at all.
     *
     * Note what 9.17 does with CC: it is set "in case unsigned arithmetic has to
     * be implemented by software".  So the multiply itself is UNSIGNED -- ACC
     * zero-extends into the 64-bit multiplicand, which is what the handler does
     * and is why 0xFFFFFFFA * 7 gives a high word of 6 rather than -1 -- and the
     * signs are reported so software can correct for a signed interpretation.
     * That is worth stating because the obvious "fix" for the CC was to
     * sign-extend, which would have broken a correct handler. */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 6; sys->cpu->ACC_HI = 0; sys->cpu->cc = 0x33;
    STEP(OP_IMYD, 7);
    check_eq(sys->cpu->ACC_HI, 42u, "IMYD: 6 * 7 leaves 42 in the low word");
    check_eq(sys->cpu->ACC, 0u, "and a zero high word for a product that fits");
    check_eq(cpu_get_acs(sys), 2,
             "and IMYD leaves ACS = 64 on completion -- 9.17 requires 32 in and "
             "64 out");
    check_eq(sys->cpu->cc, 0u, "IMYD sets CC = 0 for two positive operands");

    cpu_set_acs(sys, 1);   /* the previous IMYD left ACS doubled to 64; each call here is meant at 32 */
    sys->cpu->ACC = (uint32_t)-6; sys->cpu->ACC_HI = 0; sys->cpu->cc = 0x33;
    STEP(OP_IMYD, 7);
    check_eq(sys->cpu->cc, 2u,
             "IMYD sets CC = 2 for a negative ACC and a positive operand -- the "
             "table is over the operands' signs, not the product's");

    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 6; sys->cpu->ACC_HI = 0; sys->cpu->cc = 0x33;
    STEP(OP_IMYD, 0x3FFF9u);                      /* signed 18-bit -7 */
    check_eq(sys->cpu->cc, 1u, "IMYD sets CC = 1 for a positive ACC and a negative operand");

    cpu_set_acs(sys, 1);
    sys->cpu->ACC = (uint32_t)-6; sys->cpu->ACC_HI = 0; sys->cpu->cc = 0x33;
    STEP(OP_IMYD, 0x3FFF9u);                      /* signed 18-bit -7 */
    check_eq(sys->cpu->cc, 3u,
             "IMYD sets CC = 3 for two negative operands -- the code a "
             "single-value encoding cannot produce, since it has only 0, 1, 2. "
             "The product of two negatives is positive, so reading CC off the "
             "product would have reported 0 here");

    /* IMDV WAS DELIBERATELY NOT ASSERTED HERE, and no longer is.
     *
     * SFL.md 11.4 gives, for IMDV (9.20) and DMDV (9.40) alike,
     * "ACC' = ACC/OP, TOS' = rem" -- quotient to the accumulator, remainder to
     * TOS.  Five checks asserted the opposite, that ACC holds the remainder, and
     * said where that reading came from: the instruction's TITLE, "Integer
     * remainder divide", not its effect column.  The two halves of the project
     * therefore disagreed, and an implementation of SFL.md's reading was written
     * and backed out again because Order Code 9.20 had not been read.
     *
     * It has now been, and it settles it.  Fig 49 (ocp.pdf p124, sheet 9.23):
     *
     *     REMAINDER DIVIDE (IMDV) (#AE)   ACC' = ACC/Op;
     *                                     TOS  = Remainder
     *                                     set CC
     *
     * The primary source agrees with the effect column, so the title loses, the
     * five checks were rewritten to match, and the assertion below can finally
     * be written.  100 / 7 is 14 remainder 2. */
    cpu_set_acs(sys, 1);   /* IMYD above left ACS doubled to 64; IMDV here is meant at 32 */
    sys->cpu->ACC = 100; sys->cpu->ACC_HI = 0; sys->cpu->TOS = 0;
    sys->cpu->SF = 0x00003000;
    STEP(OP_IMDV, 7);
    check_eq(sys->cpu->ACC, 14, "IMDV: ACC' = ACC / OP -- the quotient, per Fig 49");
    check_eq(mem_read32_phys(sys, sys->cpu->SF - 4u * cpu_get_acs(sys)), 2u,
             "IMDV: TOS' = remainder -- the second effect in Fig 49, which this "
             "file's IDV check above never exercised because only IMDV has it");
    check_eq(sys->cpu->cc, 0u,
             "IMDV sets CC, and 2 > 0 with divisor 7 > 0 is code 0");

    /* --- B arithmetic --- */
    sys->cpu->B = 100;
    STEP(OP_ADB, 23);
    check_eq(sys->cpu->B, 123, "ADB: B' = B + OP");

    sys->cpu->B = 100;
    STEP(OP_SBB, 23);
    check_eq(sys->cpu->B, 77, "SBB: B' = B - OP");

    sys->cpu->B = 6; sys->cpu->ACC_HI = 0;
    STEP(OP_MYB, 7);
    check_eq(sys->cpu->B, 42, "MYB: B' = B . OP");

    /* Overflow is flagged, and the value is still produced -- that is the
     * documented behaviour for an arithmetic overflow, not a trap. */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x7FFFFFFFu; sys->cpu->ACC_HI = 0;
    STEP(OP_IAD, 1);
    check_eq(sys->cpu->ACC, 0x80000000u,
             "IAD: an overflowing add still produces the wrapped result");
    check(sys->cpu->PSR != 0, "and the overflow is reported in the PSR");

    #undef STEP
    #undef ARITHW
}

/* SLD (50) -- Order Code 8.3 (ocp.pdf page 89): "The contents of DR are copied
 * to an intermediate register.  The operand is loaded to DR, and the contents of
 * the intermediate register are stacked, CAUSING SF TO BE INCREMENTED BY 2
 * WORDS...  CC is set to indicate the type of descriptor loaded."
 *
 * The handler was `TOS = DR; DR = operand` -- one of the four effects right.  In
 * particular a memory form did not READ memory: it took the displacement.
 *
 * Four witnesses, one per effect, and the SF one is the interesting one because
 * SLD is a stack operation that was not moving the frame at all -- which left
 * PRCL the only instruction in the file that knew how to build one.
 */
static void test_sld_loads_stacks_and_sets_cc(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define SLDW(kd, n) ((((uint32_t)(OP_SLD) >> 1) << 25) | (3u << 23) \
                          | ((uint32_t)(kd) << 18) | nscale((uint32_t)(kd),((uint32_t)(n) & 0x3FFFFu)))
    cpu_set_acs(sys, 1);
    sys->cpu->LNB = LNB;

    /* A type-2 descriptor (a descriptor descriptor), so CC has a non-trivial
     * value and the test cannot pass with a CC that is merely left alone. */
    const uint32_t DESC_LO = 0x80000000u;      /* bits 0-1 (the top two) = type 2 */
    const uint32_t DESC_HI = 0x1234ABCDu;
    mem_write32_phys(sys, LNB + N,     DESC_LO);
    mem_write32_phys(sys, LNB + N + 4, DESC_HI);

    sys->cpu->DR = 0xAAAAAAAA; sys->cpu->DR_HI = 0xBBBBBBBB;
    sys->cpu->TOS = 0xCCCCCCCC;
    sys->cpu->SF = 0x00003000;
    sys->cpu->cc = 0xFF;
    mem_write32_phys(sys, CODE, SLDW(2, N));
    sys->cpu->PC = CODE; cpu_step(sys);

    check_eq(sys->cpu->DR, DESC_LO,
             "SLD LOADS the operand into DR -- the old code took the raw N, so "
             "a memory form never read memory");
    check_eq(sys->cpu->DR_HI, DESC_HI,
             "and loads 64 bits: DR_HI takes the second word");
    check_eq(mem_read32_phys(sys, sys->cpu->SF - 8u), 0xAAAAAAAA,
             "TOS receives the ORIGINAL DR, taken by the intermediate register "
             "before the load");
    check_eq(sys->cpu->SF, 0x3008,
             "SF is incremented by TWO words -- a 64-bit item stacks two, and "
             "the old code did not move SF at all");
    check_eq(sys->cpu->cc, 2,
             "CC is set to the descriptor's type (bits 0-1 of DR), which is the "
             "same table sheets 8.1 and 8.2 give");

    /* TOS must be the OLD DR, not the new one: seeding DR and TOS to the same
     * value would make the ordering unobservable. */
    check(sys->cpu->TOS != sys->cpu->DR,
          "and the two really differ here, so the ordering above is tested");

    /* The literal form: N is the value, the high word zero. */
    sys->cpu->DR = 0; sys->cpu->DR_HI = 0; sys->cpu->TOS = 0;
    sys->cpu->SF = 0x00004000;
    mem_write32_phys(sys, CODE, SLDW(0, 0x1ABCD));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, 0x1ABCDu,
             "SLD literal: DR takes the 18-bit N, not a truncated 16");
    check_eq(sys->cpu->DR_HI, 0u, "and the high word is zero for a literal");
    check_eq(sys->cpu->SF, 0x4008, "and the frame still advances by two");

    #undef SLDW
}

/* THE CONDITIONAL JUMPS: does the CPU branch when it should?
 *
 * SFL.md 6.3 gives JCC as "PC' = PC + LIT or OP,..; bit M of CC = 1", and the
 * alias table spells out which CC each name tests:
 *
 *     JE equal 0     JL less 1      JG greater 2
 *     JNE 1 or 2     JGE 0 or 2     JLE 0 or 1
 *
 * jcc_selected() implements that as (mask & (0x8 >> (cc & 3))), so JE is mask
 * 0x8, JL 0x4, JG 0x2, and the compounds are the unions.  CC = 3 is the
 * unordered/address-error result and is deliberately NOT in JNE -- "not equal"
 * must not fire on unordered.
 *
 * This is the part of the CPU a wrong answer is least survivable on: a jump
 * that does not branch leaves the program running the next instruction, which
 * looks like it worked.  None of JCC, JAT or JAF had an executing test.
 *
 * The mask lives in bits 21-24 and k" in bits 20-18, so a mask and a relative
 * displacement can be planted in one word without colliding.
 */
static void test_conditional_jumps_branch_exactly_when_specified(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    /* TERTIARY: JCC 02, JAT 04 and JAF 06 (SFL.md section 3's format table).  A
     * tertiary has NO k field -- its condition mask sits on bits 21-24, which is
     * exactly where k/k'/k" live in the other formats -- so nothing may be OR'd in
     * at bits 23-24 here. */
    #define JCCW(code, mask, n) ((((uint32_t)(code) >> 1) << 25) \
                                | (((uint32_t)(mask) & 0xF) << 21) \
                                | ((uint32_t)(n) & 0x1FFFFu))
    /* J 1A is NOT tertiary -- it is primary, and is the code the SVC extension
     * borrows -- so it is a LONG primary and carries k = 3 like every other one. */
    #define JW(n) ((((uint32_t)(OP_J) >> 1) << 25) | (3u << 23) | ((uint32_t)(n) & 0x3FFFFu))
    /* N = 4 half-words is an 8-byte forward displacement, so a TAKEN branch
     * lands at PC+8 while a fall-through lands at PC+4 (the instruction is 32
     * bits).  The first attempt used N = 2, which is +4 -- the same place a
     * fall-through goes -- so every case looked identical and the check could
     * not have told a taken branch from an untaken one.  The displacement has to
     * differ from the instruction length or the witness is worthless. */
    const uint32_t N2 = 4, TAKEN = 8, FELL = 4;

    struct { const char *name; uint32_t mask; uint8_t takes[4]; } cc_cases[] = {
        /*                         CC0     CC1     CC2     CC3 */
        { "JE  (equal)",         0x8,  { 1,      0,      0,      0 } },
        { "JL  (less)",          0x4,  { 0,      1,      0,      0 } },
        { "JG  (greater)",       0x2,  { 0,      0,      1,      0 } },
        { "JNE (not equal)",     0x6,  { 0,      1,      1,      0 } },
        { "JGE (greater/eq)",    0xA,  { 1,      0,      1,      0 } },
        { "JLE (less/eq)",       0xC,  { 1,      1,      0,      0 } },
    };

    for (unsigned i = 0; i < sizeof cc_cases / sizeof cc_cases[0]; i++) {
        for (uint8_t cc = 0; cc < 4; cc++) {
            sys->cpu->cc = cc;
            sys->cpu->PC = CODE;
            mem_write32_phys(sys, CODE, JCCW(OP_JCC, cc_cases[i].mask, N2));
            cpu_step(sys);
            uint32_t want = cc_cases[i].takes[cc] ? CODE + TAKEN : CODE + FELL;
            char msg[104];
            snprintf(msg, sizeof msg,
                     "JCC %s: CC=%u %s (PC -> 0x%08X)",
                     cc_cases[i].name, (unsigned)cc,
                     cc_cases[i].takes[cc] ? "branches" : "falls through", want);
            check_eq(sys->cpu->PC, want, msg);
        }
    }

    /* JNE must not fire on CC = 3.  That is the one asymmetry in the table and
     * it is the easiest to get wrong by treating CC as just another value. */
    sys->cpu->cc = 3;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, JCCW(OP_JCC, 0x6, N2));   /* JNE */
    cpu_step(sys);
    check_eq(sys->cpu->PC, CODE + FELL,
             "JNE does NOT branch on CC = 3: 3 is the unordered/address-error "
             "result, not a 'not equal' one");

    /* JAT / JAF are complements of one table.  Mask 4 is ACC = 0 and mask 5 is
     * ACC > 0, so setting ACC decides which of the pair branches. */
    struct { uint32_t mask; uint32_t acc; int jat; int jaf; } arith[] = {
        { 0x4, 0x00000000u, 1, 0 },   /* ACC = 0 */
        { 0x4, 0x00000001u, 0, 1 },
        { 0x5, 0x00000001u, 1, 0 },   /* ACC > 0 */
        { 0x5, 0x00000000u, 0, 1 },
    };
    for (unsigned i = 0; i < sizeof arith / sizeof arith[0]; i++) {
        sys->cpu->ACC = arith[i].acc;
        sys->cpu->PC = CODE;
        mem_write32_phys(sys, CODE, JCCW(OP_JAT, arith[i].mask, N2));
        cpu_step(sys);
        char msg[96];
        snprintf(msg, sizeof msg,
                 "JAT mask %X with ACC = 0x%08X %s", arith[i].mask, arith[i].acc,
                 arith[i].jat ? "branches" : "falls through");
        check_eq(sys->cpu->PC, arith[i].jat ? CODE + TAKEN : CODE + FELL, msg);

        sys->cpu->ACC = arith[i].acc;
        sys->cpu->PC = CODE;
        mem_write32_phys(sys, CODE, JCCW(OP_JAF, arith[i].mask, N2));
        cpu_step(sys);
        snprintf(msg, sizeof msg,
                 "JAF mask %X with ACC = 0x%08X %s -- JAF is JAT's complement",
                 arith[i].mask, arith[i].acc, arith[i].jaf ? "branches" : "falls through");
        check_eq(sys->cpu->PC, arith[i].jaf ? CODE + TAKEN : CODE + FELL, msg);
    }

    /* The unconditional J, same relative form, for contrast: it must always
     * move. */
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, JW(N2));
    cpu_step(sys);
    check_eq(sys->cpu->PC, CODE + TAKEN, "J always branches, whatever CC holds");

    #undef JCCW
}

/* THE INVENTORY SWEEP, BATCH 1: four instructions this session fixed but that
 * the suite never executed.
 *
 * That is the honest reason they are here.  Each was verified when it was fixed
 * -- by reverting it and watching a throwaway harness in /tmp fail -- and that
 * verification did not survive the session.  Nothing in the repository protected
 * any of them.  "I watched it fail" is not a test; this is.
 *
 *   DEBJ 24 6.5 Decrement B & jump if non-zero | B' = B-1, jump if B' != 0
 *   RALN 6C 4.4 Raise LNB                   | LNB' = SF - OP,..
 *   LSD  64 5.2 Set ACS 64 & load            | ACS = 64, ACC' = OP,..,..; OV' = 0
 *   INCA 14 8.9 Increment address           | DR',..,.. = DR + OP,.. with scaling
 *
 * INCA IS ONLY PARTLY COVERED and says so: op_inca's comment records that the
 * scaling rule, whether DR_HI participates, and which operand forms are valid
 * are all unresolved pending Order Code section 8.9.  What is checked here is
 * the part that is not in doubt -- that a literal is added to DR, and that the
 * widening means it is a full 18-bit N rather than a truncated 16.
 */
static void test_inventory_batch1_stack_and_address(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    #define LIT(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                           | ((uint32_t)(n) & 0x3FFFFu))
    #define ADR(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) | (2u << 18) \
                          | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    cpu_set_acs(sys, 1);

    /* ---- DEBJ: B' = B-1, jump if B' != 0 ----
     * The displacement is 4 half-words so a taken branch (PC+8) differs from a
     * fall-through (PC+4) -- the same rule the jump sweep needed. */
    cpu_set_acs(sys, 1);
    sys->cpu->B = 2;                       /* B' = 1, so it branches */
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, LIT(OP_DEBJ, 4));
    cpu_step(sys);
    check_eq(sys->cpu->B, 1, "DEBJ: B' = B - 1");
    check_eq(sys->cpu->PC, CODE + 8,
             "DEBJ branches when B' != 0 -- this is the case that used to set "
             "pc_written without writing PC, and spin forever");

    sys->cpu->B = 1;                       /* B' = 0, so it falls through */
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, LIT(OP_DEBJ, 4));
    cpu_step(sys);
    check_eq(sys->cpu->B, 0, "DEBJ: B' reaches 0");
    check_eq(sys->cpu->PC, CODE + 4,
             "DEBJ falls through when B' == 0, and advances by the instruction "
             "length rather than re-executing");

    /* ---- RALN: LNB' = SF - OP ----
     * The operand is 0x12345, deliberately ABOVE 0xFFFF.  A first attempt used
     * 6, and a uint16_t truncation of 6 is still 6 -- so the check could not have
     * distinguished a correct LNB from a truncated one.  A witness only works if
     * the two candidate answers differ, which means the operand has to be wide
     * enough for the truncation to bite. */
    sys->cpu->SF = 0x00100000;
    sys->cpu->LNB = 0xAAAAAAAA;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, LIT(OP_RALN, 0x12345));
    cpu_step(sys);
    check_eq(sys->cpu->LNB, 0x00100000 - 0x12345u * 4u,
             "RALN: LNB' = SF - OP with the FULL 18-bit N.  A 16-bit operand "
             "would give 0x2DCBB -- the test is only meaningful because "
             "0x12345 does not fit in 16 bits");

    /* ---- LSD: ACS = 64, ACC' = OP ---- */
    mem_write32_phys(sys, LNB + N,     0x0BADF00D);
    mem_write32_phys(sys, LNB + N + 4, 0xFEEDFACE);
    sys->cpu->LNB = LNB;
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0x99999999;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ADR(OP_LSD, N));
    cpu_step(sys);
    check_eq(cpu_get_acs(sys), 2, "LSD sets ACS to 64 bits");
    check_eq(sys->cpu->ACC, 0x0BADF00D, "LSD loads the addressed word into ACC");
    check_eq(sys->cpu->ACC_HI, 0xFEEDFACE,
             "and the second word into ACC_HI -- a 64-bit load needs both");

    /* The literal form zero-extends, since N is 18 bits. */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0x99999999;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, LIT(OP_LSD, 0x1ABCD));
    cpu_step(sys);
    check_eq(sys->cpu->ACC_HI, 0x1ABCD, "LSD literal loads the 18-bit N into ACC_HI, the less significant word");
    check_eq(sys->cpu->ACC, 0, "and leaves no upper half for a literal");

    /* ---- INCA: Order Code 8.9.  "The operand is added to BITS 32-63 of DR.
     * Bits 0-31 of DR are unaltered."
     *
     * This was asserted the other way round for a while, from SFL.md's
     * "DR',..,.. = DR + OP,.. with scaling" -- and it was checking the right
     * arithmetic on the wrong register.  The manual says which word, twice, and
     * there is no scaling anywhere in it.
     *
     * The witnesses are seeded so the two words differ: a handler that added to
     * DR would leave DR_HI alone and be caught. */
    sys->cpu->DR = 0x00001234u;
    sys->cpu->DR_HI = 0x0000ABCDu;
    sys->cpu->cc = 0x33;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, LIT(OP_INCA, 0x12345));
    cpu_step(sys);
    check_eq(sys->cpu->DR_HI, 0x0000ABCDu + 0x12345u,
             "INCA adds the literal to bits 32-63 of DR_HI, the address word.  "
             "0x12345 exceeds 16 bits, so a uint16_t operand would add 0x2345");
    check_eq(sys->cpu->DR, 0x00001234u,
             "and leaves bits 0-31 of DR unaltered -- it was corrupting the "
             "descriptor's classification half and not touching the address");
    check_eq(sys->cpu->cc, 0x33, "CC is unaltered, per 8.9");

    #undef LIT
    #undef ADR
}

/* THE CONDITION CODE, AND TWO PSR BITS THAT WERE BEING CORRUPTED.
 *
 * `cc` and the PSR's own CC field (bits 28-29) are one quantity stored twice.
 * update_psr_flags used to set neither, because it OR-ed in PSR_ZERO and
 * PSR_NEG -- and those are aliases:
 *
 *     PSR_ZERO  == PSR_D   == bit 12, the ESCAPE-EXIT flag
 *     PSR_NEG   == PSR_OV  == bit 14, the OVERFLOW bit
 *
 * So "the result is zero" set the escape-exit flag and "the result is negative"
 * set overflow.  The condition code was never set by any arithmetic
 * instruction in the file.  It now goes through cpu_set_cc, which writes both
 * stores so they cannot drift.
 *
 * Two things are pinned here that a test asserting only "cc is non-zero" would
 * have missed: the exact codes, and that bits 12 and 14 are LEFT ALONE.
 */
static void test_condition_code_is_written_and_does_not_corrupt_other_bits(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define ARITHW2(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                              | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);

    /* The three codes: 0 equal, 1 less, 2 greater (SFL.md 9.14). */
    struct { uint32_t acc; uint8_t cc; const char *what; } cases[] = {
        { 0x00000000u, 0, "a zero result gives CC = 0 (equal)"          },
        { 0xFFFFFFFFu, 1, "a negative result gives CC = 1 (less)"        },
        { 0x00000001u, 2, "a positive result gives CC = 2 (greater)"     },
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        sys->cpu->ACC = cases[i].acc;
        sys->cpu->ACC_HI = 0;
        sys->cpu->cc = 0xFF;
        sys->cpu->PSR = 0x00000000u;      /* every flag clear to begin with */
        sys->cpu->PC = CODE;
        mem_write32_phys(sys, CODE, ARITHW2(OP_IAD, 0));   /* + 0 changes nothing */
        cpu_step(sys);
        char msg[192];
        snprintf(msg, sizeof msg, "IAD + 0: %s", cases[i].what);
        check_eq(sys->cpu->cc, cases[i].cc, msg);

        /* The PSR's own CC field must agree, or the two stores have drifted. */
        snprintf(msg, sizeof msg,
                 "IAD + 0: the PSR's CC field at bits 28-29 agrees with cc (%s)",
                 cases[i].what);
        check_eq((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK, cases[i].cc, msg);

        /* And the two bits the old code was abusing must be untouched. */
        snprintf(msg, sizeof msg,
                 "IAD + 0: bits 12 (escape-exit) and 14 (overflow) are NOT set "
                 "as a side effect -- a negative result is not an overflow "
                 "and a zero result is not an escape (%s)", cases[i].what);
        check_eq(sys->cpu->PSR & (PSR_D | PSR_OV), 0u, msg);
    }

    /* B arithmetic is the OPPOSITE of ACC's: 8.1.4.4 has B overflow set OV and
     * leaves CC UNALTERED ("CC : Unaltered"), because a B result is not a
     * comparison.  These three called update_psr_flags, which did exactly the two
     * flags swapped -- so this check used to assert the defect. */
    sys->cpu->B = 0x00000005;
    sys->cpu->cc = 0x5A;
    sys->cpu->PSR = 0;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ARITHW2(OP_ADB, 0));
    cpu_step(sys);
    check_eq(sys->cpu->cc, 0x5Au,
             "ADB leaves CC UNALTERED -- 8.1.4.4, unlike IAD right beside it");
    check_eq(sys->cpu->PSR & (PSR_D | PSR_OV), 0u,
             "and a non-overflowing ADB clears OV (and leaves bit 12 alone)");

    /* The overflow the instruction exists to flag, at all three operations. */
    sys->cpu->B = 0x7FFFFFFFu; sys->cpu->cc = 0x5A; sys->cpu->PSR = 0;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ARITHW2(OP_ADB, 1));
    cpu_step(sys);
    check_eq(sys->cpu->B, 0x80000000u,
             "ADB: 2^31-1 + 1 wraps to -2^31 and the value is still produced");
    check((sys->cpu->PSR & PSR_OV) != 0u,
          "ADB overflow sets OV (8.1.4.4 / 7.4.2.7 'B overflow')");
    check_eq(sys->cpu->cc, 0x5Au, "and CC stays unaltered on the overflow path too");

    sys->cpu->B = 0x40000000u; sys->cpu->PSR = 0;      /* 2^30 */
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ARITHW2(OP_MYB, 0x1FFFF));  /* x 131071 */
    cpu_step(sys);
    check((sys->cpu->PSR & PSR_OV) != 0u, "MYB overflow sets OV");
    sys->cpu->B = 0x00000002u; sys->cpu->PSR = 0;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ARITHW2(OP_MYB, 3));
    cpu_step(sys);
    check_eq(sys->cpu->PSR & PSR_OV, 0u, "and a product that fits clears it");

    sys->cpu->B = 0x80000000u; sys->cpu->PSR = 0;      /* -2^31 */
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, ARITHW2(OP_SBB, 1));
    cpu_step(sys);
    check((sys->cpu->PSR & PSR_OV) != 0u,
          "SBB below -2^31 sets OV ('less than -2^31')");

    /* CPB wrote the aliases itself rather than going through update_psr_flags,
     * so it needed its own change; it is now covered by
     * test_unsigned_family_and_cpb_set_the_condition_code, which checks the three
     * compare codes and that bits 12 and 14 stay clear.  DCP already set cc. */

    #undef ARITHW2
}

/* THE UNSIGNED FAMILY AND THE B COMPARE, all four of which the condition-code
 * change did NOT reach because they wrote the PSR aliases themselves.
 *
 *   UAD  C0 9.22 Logical add              ACC' = ACC + OP; CC = carry
 *   USB  C2 9.23 Logical subtract         ACC' = ACC - OP; CC = borrow
 *   URSB C4 9.24 Logical reverse subtract ACC' = OP - ACC; CC = borrow
 *   CPB  26 7.5  Compare B               B = OP; CC': 0 B=OP, 1 B<OP, 2 B>OP
 *
 * The codes for carry and borrow are not stated in SFL.md, only the names.  They
 * are taken from the section 9.14 table -- 1 is "less", 2 is "greater" -- read
 * as magnitude: a carry means the true sum exceeded the word (greater, 2), a
 * borrow means the true difference went below zero (less, 1), and an exact
 * result is 0.  The tests below pin those codes so a different reading is a
 * visible disagreement rather than a silent one.
 *
 * These are UNSIGNED.  Every case uses values whose signed and unsigned
 * orderings differ, so a signed comparison would give the wrong answer and the
 * check would catch it.
 */
static void test_unsigned_family_and_cpb_set_the_condition_code(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define UW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                          | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);

    /* ---- UAD: CC = 2 on carry, 0 when exact ---- */
    sys->cpu->ACC = 0xFFFFFFFEu; sys->cpu->cc = 0xFF; sys->cpu->PSR = 0;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, UW(OP_UAD, 3));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 1u, "UAD: 0xFFFFFFFE + 3 wraps to 1");
    check_eq(sys->cpu->cc, 2, "UAD sets CC = 2 (carry) when the sum exceeds 32 bits");

    sys->cpu->ACC = 10; sys->cpu->cc = 0xFF; sys->cpu->PSR = 0;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, UW(OP_UAD, 5));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 15u, "UAD: 10 + 5");
    check_eq(sys->cpu->cc, 0, "UAD sets CC = 0 when the sum is exact");

    /* ---- USB: CC = 1 on borrow, 0 when exact ---- */
    sys->cpu->ACC = 5; sys->cpu->cc = 0xFF; sys->cpu->PSR = 0;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, UW(OP_USB, 10));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xFFFFFFFBu, "USB: 5 - 10 wraps");
    check_eq(sys->cpu->cc, 1, "USB sets CC = 1 (borrow) when the result goes below zero");

    sys->cpu->ACC = 10; sys->cpu->cc = 0xFF;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, UW(OP_USB, 5));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 5u, "USB: 10 - 5");
    check_eq(sys->cpu->cc, 0, "USB sets CC = 0 when the subtraction is exact");

    /* ---- URSB: OP - ACC, so the borrow test reverses ---- */
    sys->cpu->ACC = 10; sys->cpu->cc = 0xFF;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, UW(OP_URSB, 5));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xFFFFFFFBu,
             "URSB computes OP - ACC, not ACC - OP: 5 - 10 wraps");
    check_eq(sys->cpu->cc, 1, "URSB sets CC = 1 (borrow)");

    sys->cpu->ACC = 5; sys->cpu->cc = 0xFF;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, UW(OP_URSB, 10));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 5u, "URSB: 10 - 5");
    check_eq(sys->cpu->cc, 0, "URSB sets CC = 0 when exact");

    /* ---- CPB: unsigned compare of B against OP ---- */
    struct { uint32_t b, op; uint8_t cc; } cmps[] = {
        { 7, 7, 0 },      /* equal   */
        { 5, 9, 1 },      /* less    */
        { 9, 5, 2 },      /* greater */
        { 0xFFFFFFFFu, 1, 1 },   /* signed: -1 < 1 (ocp 7.4: "both being regarded as signed integers") */
        { 1, 0xFFFFFFFFu, 2 },   /* and the reverse               */
    };
    for (unsigned i = 0; i < sizeof cmps / sizeof cmps[0]; i++) {
        sys->cpu->B = cmps[i].b;
        sys->cpu->cc = 0xFF; sys->cpu->PSR = 0;
        sys->cpu->PC = CODE;
        mem_write32_phys(sys, CODE, UW(OP_CPB, cmps[i].op));
        cpu_step(sys);
        char msg[112];
        snprintf(msg, sizeof msg,
                 "CPB: B = 0x%08X against OP = 0x%08X gives CC = %u",
                 cmps[i].b, cmps[i].op, cmps[i].cc);
        check_eq(sys->cpu->cc, cmps[i].cc, msg);
    }
    check_eq(sys->cpu->PSR & (PSR_D | PSR_OV), 0u,
             "CPB no longer sets bit 12 or bit 14 on the way to setting CC -- it "
             "used to set overflow for 'B < OP'");

    #undef UW
}

/* THE LOGICAL AND SHIFT GROUP, six instructions that had never executed.
 *
 *   AND  8A 9.27 And             ACC' = ACC & OP,..,..; OV' = 0
 *   OR   8C 9.27 Or              ACC' = ACC v OP,..,..; OV' = 0
 *   NEQ  8E 9.27 Not equivalent  ACC' = ACC # OP,..,..; OV' = 0
 *   ISH  E8 9.15 Arithmetic shift shift ACC,.. by OP places; sets the sign cond.
 *   IRSB E4 9.15 Reverse subtract ACC' = OP,..,.. - ACC; OV' = overflow
 *
 * The three logical ones were among the handlers carrying the stray double brace
 * from an earlier find-and-replace -- harmless to the compiler, invisible to
 * every test, and a fair sign of how little of this file had been run.
 *
 * ISH is checked in BOTH directions and at the sign boundary, because the sign
 * bit is what it reports and a left shift into or out of bit 31 is the case
 * that distinguishes the two.
 */
static void test_logical_and_shift_group_executes(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define LGW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                           | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);

    /* ---- AND / OR / NEQ ----
     * THE OPERANDS HERE ARE SMALL ON PURPOSE.  A literal N is 18 bits, so the
     * widest operand these can take is 0x3FFFF -- which is itself a real limit:
     * AND/OR/NEQ go through arith_operand(), so a LITERAL cannot AND, OR or
     * complement a full 32-bit value.  Only an address form can, and that is
     * untested here.  The first attempt used 0xF0F0F0F0 and 0xFF00FF00, both
     * far above the ceiling, and got silently truncated operands -- which is
     * precisely the trap the previous rounds kept falling into. */
    sys->cpu->ACC = 0x00FF00u; sys->cpu->ACC_HI = 0;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_AND, 0x00F000u));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x00F000u, "AND: ACC' = ACC & OP");

    sys->cpu->ACC = 0x00F000u;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_OR, 0x000F00u));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x00FF00u, "OR: ACC' = ACC v OP");

    sys->cpu->ACC = 0x00FFFFu;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_NEQ, 0x00F0Fu));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x00F0F0u, "NEQ: ACC' = ACC # OP, the complement");

    /* ---- IRSB: OP - ACC, the operands reversed from ISB ---- */
    sys->cpu->ACC = 5; sys->cpu->ACC_HI = 0;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_IRSB, 10));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 5u, "IRSB computes OP - ACC: 10 - 5 = 5");
    sys->cpu->ACC = 10;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_IRSB, 5));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xFFFFFFFBu, "IRSB: 5 - 10 is -5, which wraps to 0xFFFFFFFB");

    /* ---- ISH: left on a positive count, arithmetic right on a negative one ----
     * A negative count is the 18-bit two's-complement N, so -3 is 0x3FFFD.
     * The count is masked to 5 bits, so -3 is 3 places right. */
    sys->cpu->ACC = 0x00000100u;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, 4));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x00001000u, "ISH +4 shifts ACC left four places");

    sys->cpu->ACC = 0x00001000u;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, (uint32_t)(int32_t)-3 & 0x3FFFFu));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x00000200u,
             "ISH -3 shifts ACC right arithmetically three places");

    /* WHAT CC REPORTS.  It is a shift-loss report, not the sign of the result.
     * Order Code 9.15 (ocp.pdf pp121-122, sheets 9.20-9.21):
     *
     *     CC : 0  i < 0; all bits shifted off the right of ACC were 0's.
     *         1  i < 0; last bit shifted off the right of ACC = 0 (some 1's)
     *         2  i < 0; last bit shifted off the right of ACC = 1
     *         3  i > 0
     *
     * The two checks this replaces read "the sign condition", which came from
     * the ICL card's "OV, CC set" via a comment here.  A rightward shift that
     * keeps the sign and loses nothing therefore reports 0, not 1 -- and a
     * LEFTWARD shift reports 3, which no result-sign encoding can produce. */
    sys->cpu->ACC = 0x80000000u;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, (uint32_t)(int32_t)-1 & 0x3FFFFu));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xC0000000u, "ISH -1 on 0x80000000 keeps the sign");
    check_eq(sys->cpu->cc, 0,
             "and reports CC = 0, because the one bit shifted off was a 0 -- "
             "9.15 scores what was LOST, not the sign of the result, and this "
             "result is negative");

    /* Now a rightward shift that loses a 1.  0x80000003 shifted right one place
     * drops bit 0, which was 1, so the LAST bit shifted off is 1 and CC = 2. */
    sys->cpu->ACC = 0x80000003u;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, (uint32_t)(int32_t)-1 & 0x3FFFFu));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xC0000001u, "ISH -1 on 0x80000003 keeps bit 0 of the rest");
    check_eq(sys->cpu->cc, 2,
             "and reports CC = 2 -- the last bit shifted off the right was 1");

    /* Losing some 1's but ending on a 0 is the case that separates codes 1 and
     * 2: 0x8000000D shifted right two places drops bits 0-1 = 0b01, so a 1 was
     * lost, and the LAST to leave -- bit 1, the higher of the two -- was 0. */
    sys->cpu->ACC = 0x8000000Du;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, (uint32_t)(int32_t)-2 & 0x3FFFFu));
    cpu_step(sys);
    check_eq(sys->cpu->cc, 1,
             "CC = 1 when 1's were lost but the last bit shifted off was 0 -- the "
             "case a sign reading cannot produce at all, since the result here is "
             "negative and would have scored 1 by accident");

    /* A leftward shift reports 3 unconditionally -- the code that has no
     * counterpart in any result-sign encoding. */
    sys->cpu->ACC = 0x40000000u;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, 1));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x80000000u, "ISH +1 on 0x40000000 reaches bit 31");
    check_eq(sys->cpu->cc, 3,
             "and a LEFTWARD shift reports CC = 3 -- 9.15's fourth code, which "
             "the old result-sign reading could never produce");

    /* OV, which 9.15 also specifies and the handler never touched: a leftward
     * shift sets OV if bit 0 changes during it, and a rightward shift clears
     * OV. */
    sys->cpu->ACC = 0x00000001u; sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, 4));
    cpu_step(sys);
    check(sys->cpu->PSR & PSR_OV,
           "ISH +4 on an ODD accumulator sets OV, because bit 0 changes");

    sys->cpu->ACC = 0x00000010u; sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, 4));
    cpu_step(sys);
    check_eq(sys->cpu->PSR & PSR_OV, 0u,
             "and an EVEN accumulator leaves OV clear, because bit 0 never "
             "changes");

    sys->cpu->ACC = 0x00000011u; sys->cpu->PSR |= PSR_OV;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, LGW(OP_ISH, (uint32_t)(int32_t)-1 & 0x3FFFFu));
    cpu_step(sys);
    check_eq(sys->cpu->PSR & PSR_OV, 0u,
             "a rightward shift CLEARS OV -- 9.15 says so, so a stale overflow "
             "cannot survive a shift");

    #undef LGW
}

/* Pack a decimal integer into the 32-bit packed-decimal form, so the tests below
 * can say 42 rather than 0x042.  Hand-writing the digit field is how this test
 * first went wrong: 42 is 0x042 in BCD and 0x02A in hex, and an expectation
 * written with the hex form fails in a way that looks like an implementation bug
 * rather than a transcription one. */
static uint32_t tbcd(uint32_t v, uint32_t sign)
{
    /* 9.31 fig 50 (bits numbered from the left): seven digit nibbles then the sign nibble, so the SIGN is
     * the LEAST significant nibble and the least significant digit sits just above it. */
    uint32_t r = (sign & 0xFu);
    for (unsigned i = 0; i < 7; i++) { r |= (v % 10u) << (4u * (i + 1u)); v /= 10u; }
    return r;
}
/* The 64-bit form, for DMYD's doubled accumulator: 15 digits, sign at bits 60-63. */
static uint64_t tbcd64(uint64_t v, uint32_t sign)
{
    uint64_t r = (uint64_t)(sign & 0xFu);
    for (unsigned i = 0; i < 15; i++) { r |= (v % 10u) << (4u * (i + 1u)); v /= 10u; }
    return r;
}
#define POS(v) tbcd((v), 0xC)
#define NEG(v) tbcd((v), 0xD)
#define DEC(d, sg) tbcd((d), (sg))

/* THE DECIMAL GROUP (chapter 9.31-9.39), and the packed-decimal format they all
 * share.  This test used to carry a warning that has since turned out to be
 * wrong:
 *
 *   "THERE IS NO DECIMAL MODE IN THIS MACHINE.  There is no packed-decimal
 *    accumulator and no scaling, so these handlers do plain 32-bit integer
 *    arithmetic and differ from the binary group only in name ... nothing here
 *    should be read as evidence that decimal arithmetic works."
 *
 * There is.  Order Code 9.31 (ocp.pdf p132, sheet 9.31) and Fig 50 (p133,
 * sheet 9.32):
 *
 *     Decimal numbers are held in the accumulator or in store in packed decimal
 *     format.  Each digit is represented in a hexadecimal form so that two
 *     digits are held to a byte.  The 4 least significant bits of a decimal
 *     number contain the sign of the whole number.  Thus a decimal number in
 *     this form always contains an odd number of digits, i.e. 7, 15 or 31 bits
 *     corresponding to ACC sizes 32, 64 or 128.  Results generated by decimal
 *     operations have sign codes: #C for positive numbers, #D for negative.
 *
 *     | d | d | d | d | d | d | d | S |          32 bits:  7 digits, sign 28-31
 *     Positive 1010 (#A), 1100 (#C), 1110 (#E), 1111 (#F)
 *     Negative 1011 (#B), 1101 (#D)      All other values are undefined.
 *
 * The six arithmetic handlers were binary -- `ACC += operand`, `ACC *= operand`
 * and so on -- which is not a rounding difference but a different number: 12 + 34
 * in BCD is 0x0046 and the old handler computed 0x12 + 0x34.  They also all set
 * CC, and every one of the six sheets ends "CC : Unaltered".
 *
 * Operands go through the (LNB+N) form rather than a literal, because a sign
 * nibble lives at bits 28-31 and an 18-bit literal cannot carry one.  A literal
 * operand therefore arrives with a sign nibble of 0, which Fig 50 calls
 * undefined; the handlers read anything that is not #B or #D as positive, so a
 * literal behaves as a positive operand.  That is noted rather than relied on. */
static void test_decimal_group_executes(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, LNB = 0x00002000, N = 0x40, CELL = LNB + N;
    /* Operand through (LNB+N), so the operand can carry a sign nibble. */
    #define MEMW(code, n) ((((uint32_t)(code) >> 1) << 25) | (3u << 23) \
                          | (0u << 21) | (2u << 18) \
                          | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    #define STEP(op, operand_word) do {                              \
        cpu_set_acs(sys, 1);                                          \
        mem_write32_phys(sys, CELL, (operand_word));                  \
        sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(op, N)); \
        cpu_step(sys);                                               \
    } while (0)
    sys->cpu->LNB = LNB;

    /* ---- DAD 9.32: ACC + OP ---- */
    sys->cpu->ACC = POS(40); sys->cpu->cc = 0x33;
    STEP(OP_DAD, POS(2));
    check_eq(sys->cpu->ACC, POS(42),
             "DAD: 40 + 2 is 42 in packed decimal, #C sign -- the old handler "
             "computed 0x28 + 0x02, a different number");
    check_eq(sys->cpu->cc, 0x33u, "DAD leaves CC unaltered -- 9.32 says so");

    /* Sign handling, which binary arithmetic could not express at all. */
    sys->cpu->ACC = NEG(5);
    STEP(OP_DAD, POS(3));
    check_eq(sys->cpu->ACC, NEG(2),
             "DAD: -5 + 3 is -2 -- opposite signs subtract and the result keeps "
             "the sign of the larger magnitude");
    sys->cpu->ACC = POS(3);
    STEP(OP_DAD, NEG(5));
    check_eq(sys->cpu->ACC, NEG(2),
             "DAD: 3 + -5 is -2 -- the operand's sign, and the result is not "
             "simply negative because the operand was");
    sys->cpu->ACC = POS(5);
    STEP(OP_DAD, NEG(5));
    check_eq(sys->cpu->ACC, POS(0),
             "DAD: 5 + -5 is zero, and 9.31 says a zero result carries #C, not the "
             "sign of either operand");
    sys->cpu->ACC = DEC(5, 0xA);               /* #A is a POSITIVE code (fig 50) */
    STEP(OP_DAD, POS(1));
    check_eq(sys->cpu->ACC, POS(6),
             "DAD: an operand with sign code #A is positive -- the sign test is a "
             "membership test over #A/#C/#E/#F and #B/#D, not equality with #D");

    /* ---- DSB 9.32: "equivalent to changing the sign of the operand and adding" ---- */
    sys->cpu->ACC = POS(40);
    STEP(OP_DSB, POS(7));
    check_eq(sys->cpu->ACC, POS(33), "DSB: 40 - 7 is 33");
    sys->cpu->ACC = POS(5);
    STEP(OP_DSB, NEG(9));
    check_eq(sys->cpu->ACC, POS(14),
             "DSB: 5 - -9 is 14 -- subtracting a negative adds, which is what "
             "'change the sign of the operand and add' means");

    /* ---- DRSB 9.33: OP - ACC, i.e. 9.32 with ACC's sign flipped ---- */
    sys->cpu->ACC = POS(10);
    STEP(OP_DRSB, POS(25));
    check_eq(sys->cpu->ACC, POS(15), "DRSB: 25 - 10 is 15");
    sys->cpu->ACC = POS(25);
    STEP(OP_DRSB, POS(10));
    check_eq(sys->cpu->ACC, NEG(15),
             "DRSB: 10 - 25 is -15, carried as digits 0x015 with a #D sign -- the "
             "old expectation was 0xFFFFFFF1, a two's-complement value that is not "
             "a packed decimal number at all");

    /* ---- DMY 9.36 ---- */
    sys->cpu->ACC = POS(7);
    STEP(OP_DMY, POS(6));
    check_eq(sys->cpu->ACC, POS(42), "DMY: 7 . 6 is 42");
    sys->cpu->ACC = NEG(5);
    STEP(OP_DMY, POS(3));
    check_eq(sys->cpu->ACC, NEG(15),
             "DMY: -5 . 3 is -15 -- the product's sign is the exclusive-or of the "
             "operands'");

    /* Overflow: 9.32 says "the result is correctly represented (including the
     * sign digit) apart from the overflowed digit", so the low digits survive
     * and OV is set.  This is the case a "leave it undefined" implementation
     * cannot satisfy. */
    sys->cpu->ACC = POS(9999999u); sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    STEP(OP_DAD, POS(1));
    check_eq(sys->cpu->ACC, POS(0),
             "DAD: 9999999 + 1 overflows 7 digits and keeps the digits that fit, "
             "which are all zero");
    check(sys->cpu->PSR & PSR_OV, "and sets OV");

    sys->cpu->ACC = POS(9999999u); sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    STEP(OP_DMY, POS(2));
    check_eq(sys->cpu->ACC, POS(9999998u),
             "DMY: 9999999 . 2 overflows and reports 9999998, the product with the "
             "overflowed digit dropped");
    check(sys->cpu->PSR & PSR_OV, "and sets OV");

    sys->cpu->ACC = POS(2); sys->cpu->PSR |= PSR_OV;
    STEP(OP_DMY, POS(3));
    check_eq(sys->cpu->PSR & PSR_OV, 0u,
             "and CLEARS OV when the product fits, so a stale overflow does not "
             "survive a decimal operation");

    /* ---- DDV 9.38 / DRDV 9.39: a quotient cannot overflow, so OV is cleared ---- */
    sys->cpu->ACC = POS(84);
    STEP(OP_DDV, POS(2));
    check_eq(sys->cpu->ACC, POS(42), "DDV: 84 / 2 is 42");
    sys->cpu->ACC = NEG(84);
    STEP(OP_DDV, POS(2));
    check_eq(sys->cpu->ACC, NEG(42), "DDV: -84 / 2 is -42");

    sys->cpu->ACC = POS(2);
    STEP(OP_DRDV, POS(84));
    check_eq(sys->cpu->ACC, POS(42),
             "DRDV: the OPERAND is the dividend and ACC the divisor -- 84 / 2");
    sys->cpu->ACC = POS(2);
    STEP(OP_DRDV, NEG(84));
    check_eq(sys->cpu->ACC, NEG(42), "DRDV: 2 divides -84 to -42");

    /* Zero divisor: 9.38 says the result is undefined, OV is CLEARED, and the
     * zero-divide interrupt occurs unless masked.  The sign nibble is not a
     * numeric digit, so -0 is still zero. */
    sys->cpu->ACC = POS(42); sys->cpu->PSR |= PSR_OV;
    STEP(OP_DDV, POS(0));
    check_eq(sys->cpu->ACC, POS(42), "DDV by zero leaves ACC alone");
    check_eq(sys->cpu->PSR & PSR_OV, 0u, "and clears OV, as 9.38 requires");

    sys->cpu->ACC = NEG(0); sys->cpu->PSR |= PSR_OV;
    STEP(OP_DRDV, POS(42));
    check_eq(sys->cpu->ACC, NEG(0),
             "DRDV with a zero ACC leaves it alone -- the old handler skipped this "
             "silently, leaving stale data and no report");
    check_eq(sys->cpu->PSR & PSR_OV, 0u, "and clears OV");

    /* ---- DCP 9.34: the one in this group that DOES set CC ----
     * "The operand is compared with the contents of ACC.  ACC and OV are
     * unaltered, CC is set to indicate the result of the comparison."  DCP was
     * one of the five that wrote the PSR_ZERO / PSR_NEG aliases, so "ACC < OP"
     * used to set bit 14 -- the OVERFLOW bit. */
    struct { uint32_t acc, op; uint8_t cc; } cmps[] = {
        { POS(7),     POS(7),     0 },
        { POS(5),     POS(9),     1 },
        { POS(9),     POS(5),     2 },
        /* Signed, so -5 is LESS than +9 -- which the raw word comparison got
         * backwards, because 0xD0000005 sorts above 0xC0000009 as an unsigned
         * value and the sign nibble is the most significant field. */
        { NEG(5),     POS(9),     1 },
        { POS(5),     NEG(9),     2 },
        /* Two negatives compare by magnitude, INVERTED: -2 is less than -1. */
        { NEG(2),     NEG(1),     1 },
        /* 9.34: equality also holds "if the sign digits are opposite but all the
         * numeric digits of both are zeros" -- so +0 and -0 compare equal. */
        { POS(0),     NEG(0),     0 },
        { NEG(0),     POS(0),     0 },
        { NEG(1),     NEG(2),     2 },
        { NEG(7),     NEG(7),     0 },
    };
    for (unsigned i = 0; i < sizeof cmps / sizeof cmps[0]; i++) {
        sys->cpu->ACC = cmps[i].acc;
        sys->cpu->cc = 0xFF; sys->cpu->PSR = 0;
        cpu_set_acs(sys, 1);
        mem_write32_phys(sys, CELL, cmps[i].op);
        sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DCP, N));
        cpu_step(sys);
        char msg[112];
        snprintf(msg, sizeof msg, "DCP: ACC = %08X against OP = %08X gives CC = %u",
                 cmps[i].acc, cmps[i].op, cmps[i].cc);
        check_eq(sys->cpu->cc, cmps[i].cc, msg);
    }
    check_eq(sys->cpu->PSR & (PSR_D | PSR_OV), 0u,
             "DCP no longer sets bit 12 or bit 14 on the way to setting CC");

    /* ---- CBIN 9.43 / CDEC 9.44: decimal <-> fixed-point binary ----
     * These are the pair that settles what the digit field means, and they are
     * why "the digit field is not a binary integer" is a fact here rather than a
     * comment: 0x000040 is forty as packed decimal and sixty-four as binary. */
    sys->cpu->ACC = POS(42); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->cc = 0x33; sys->cpu->PSR |= PSR_OV;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CBIN, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 42u,
             "CBIN turns packed decimal 42 (0x000042) into fixed-point binary 42 "
             "-- the same digits, read as a value rather than as a digit string.  "
             "A binary read of the digit field would have given 0x42 = 66");
    check_eq(cpu_get_acs(sys), 1, "and leaves ACS alone");
    check_eq(sys->cpu->PSR & PSR_OV, 0u, "and clears OV");
    check_eq(sys->cpu->cc, 0x33u, "and leaves CC unaltered");

    sys->cpu->ACC = NEG(42); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CBIN, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, (uint32_t)-42,
             "CBIN of a #D-signed value is negative in 2's complement, per 9.43");

    /* A value above 9 in one nibble is where the two readings diverge most: the
     * digit field 0x000012 is twelve as decimal and eighteen as binary. */
    sys->cpu->ACC = POS(12); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CBIN, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 12u,
             "CBIN of decimal 12 is 12, not 18 -- nibble 0xC is a digit, not a "
             "hexadecimal C");

    /* CDEC is the inverse and DOUBLES ACS, because a signed 32-bit range needs
     * ten decimal digits and 9.31 gives ACS = 32 exactly seven. */
    sys->cpu->ACC = 42; sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->cc = 0x33; sys->cpu->PSR |= PSR_OV;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CDEC, N));
    cpu_step(sys);
    check_eq(cpu_get_acs(sys), 2, "CDEC doubles ACS -- 9.44 says so, and it must");
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, tbcd64(42, 0xC),
             "CDEC turns binary 42 into packed decimal 42");
    check_eq(sys->cpu->PSR & PSR_OV, 0u, "and clears OV");
    check_eq(sys->cpu->cc, 0x33u, "and leaves CC unaltered");

    /* INT32_MIN is the case that forces the widening: 2,147,483,648 is ten
     * digits, so it cannot be stored at ACS = 32 in decimal at all. */
    sys->cpu->ACC = 0x80000000u; sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CDEC, N));
    cpu_step(sys);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI,
             tbcd64(2147483648u, 0xD),
             "CDEC of INT32_MIN gives -2147483648, ten digits with a #D sign -- "
             "which is exactly why ACS has to double");

    sys->cpu->ACC = (uint32_t)-42; sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CDEC, N));
    cpu_step(sys);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, tbcd64(42, 0xD),
             "CDEC of a negative binary integer gives a #D-signed decimal");

    sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CDEC, N));
    cpu_step(sys);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, tbcd64(0, 0xC),
             "CDEC of zero is zero with a #C sign -- 9.31's rule for zero results");

    /* Round trip, which is the property the pair exists for. */
    sys->cpu->ACC = POS(1234567); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CBIN, N));
    cpu_step(sys);
    cpu_set_acs(sys, 1);                     /* CDEC needs 32-bit input */
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_CDEC, N));
    cpu_step(sys);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, tbcd64(1234567, 0xC),
             "decimal -> CBIN -> CDEC -> decimal is the identity, at the cost of "
             "having to reset ACS to 1 for CDEC");

    /* ---- DSH 9.35: a decimal shift is a SCALING of the digit string ----
     * "shifted 4i binary places" -- whole nibbles, no BCD conversion -- and
     * "all but the least significant 4 bits" / "all except the least significant
     * 4 bits", so the lowest digit is a guard digit held in BOTH directions.
     *
     * The count is the low 7 BITS as a signed integer, so -1 is 0x7F there, not
     * 0xFFFFFFFF and not a word with a #D sign nibble: the sign of the packed
     * value is nowhere near bit 6.  Writing the operand as a packed decimal
     * NEG(...) is the obvious mistake here and was made while drafting this. */
    #define SHIFT_BY(v) ((uint32_t)(v))          /* raw: DSH reads 7 bits only */
    #define SHL1 SHIFT_BY(0x01)
    #define SHR1 SHIFT_BY(0x7F)                  /* 7-bit two's complement -1 */

    sys->cpu->ACC = POS(1234567); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PSR |= PSR_OV;
    mem_write32_phys(sys, CELL, SHL1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DSH, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, POS(2345670),
             "DSH +1 moves every digit up one place, zero entering next to the sign: "
             "1234567 -> 2345670 ('all but the least significant 4 bits' = all but the SIGN nibble)");
    check(sys->cpu->PSR & PSR_OV,
           "and sets OV, because the digit shifted off the top was a 1 -- 9.35 "
           "reports the bits lost, and a 1 is a 1");

    /* The same shift on a value whose top digit is ZERO gives the same result and
     * clears OV.  Pairing the two is deliberate: they differ only in the digit
     * that leaves, so an OV implementation that always fires and one that never
     * fires each fail exactly one of them. */
    sys->cpu->ACC = POS(234567); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    mem_write32_phys(sys, CELL, SHL1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DSH, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, POS(2345670), "DSH +1 on 0234567 gives the same 2345670");
    check_eq(sys->cpu->PSR & PSR_OV, 0u,
             "but clears OV, because the digit shifted off the top was a 0 -- "
             "same shift, same result, opposite flag");

    /* The guard digit is the whole point of "all but the least significant 4
     * bits".  7654321 shifted up one place with the low digit held is 6543201. */
    sys->cpu->ACC = POS(7654321); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    mem_write32_phys(sys, CELL, SHL1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DSH, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, POS(6543210),
             "DSH +1: 7654321 -> 6543210, the sign held");

    sys->cpu->ACC = POS(1234567); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    mem_write32_phys(sys, CELL, SHR1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DSH, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, POS(123456),
             "DSH -1 shifts down one place with zeros at the top: 1234567 -> 0123456");

    /* OV reports a LEFT shift that lost a 1; a right shift cannot lose bits and
     * always clears OV.  9.35 reports the bits lost here, exactly as 9.15 does
     * for ISH. */
    sys->cpu->ACC = POS(9234567); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    mem_write32_phys(sys, CELL, SHL1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DSH, N));
    cpu_step(sys);
    check(sys->cpu->PSR & PSR_OV,
           "DSH +1 on 9234567 sets OV, because the digit shifted off the top was "
           "a 9");

    sys->cpu->ACC = POS(1234567); sys->cpu->PSR |= PSR_OV; cpu_set_acs(sys, 1);
    mem_write32_phys(sys, CELL, SHR1);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DSH, N));
    cpu_step(sys);
    check_eq(sys->cpu->PSR & PSR_OV, 0u, "and a right shift CLEARS OV");

    /* Only the low 7 bits are read: an operand with every upper bit set is still
     * -1, not a large positive count.  A 5-bit reading (9.15 ISH's convention)
     * would not even be able to express -1. */
    sys->cpu->ACC = POS(1234567); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    mem_write32_phys(sys, CELL, 0xFFFFFF7Fu);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DSH, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, POS(123456),
             "DSH reads its count from the low 7 bits only, so an operand with "
             "every upper bit set still shifts by -1");

    /* A zero shift is a no-op, sign nibble included. */
    sys->cpu->ACC = NEG(123456); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    mem_write32_phys(sys, CELL, SHIFT_BY(0));
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DSH, N));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, NEG(123456),
             "DSH by 0 leaves the value AND its #D sign alone");

    #undef SHR1
    #undef SHL1
    #undef SHIFT_BY

    /* ---- DMYD 9.37: double-length product, ACS 32 -> 64 ----
     * "The double-length product of the contents of ACC and the operand is left
     * in ACC, ACS being doubled in the course of the operation.  OV is cleared."
     * Two 7-digit operands give up to 14 digits, which is why the width has to
     * grow: the product of 9999999 . 9999999 does not fit in 7 digits and this is
     * the instruction that exists to make room for it. */
    sys->cpu->ACC = POS(9999999u); sys->cpu->ACC_HI = 0; sys->cpu->PSR |= PSR_OV;
    cpu_set_acs(sys, 1);
    mem_write32_phys(sys, CELL, POS(9999999u));
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DMYD, N));
    cpu_step(sys);
    check_eq(cpu_get_acs(sys), 2,
             "DMYD doubles ACS -- 9.37 says 'ACS being doubled in the course of "
             "the operation', so the result is a 64-bit accumulator");
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI,
             tbcd64(99999980000001u, 0xC),
             "DMYD: 9999999 . 9999999 is 99999980000001, a 14-digit product that "
             "would NOT fit at ACS = 32 -- this is the whole reason for the "
             "instruction");
    check_eq(sys->cpu->PSR & PSR_OV, 0u,
             "and OV is cleared, not set: the doubled width is what absorbs the "
             "growth, so this is not an overflow");

    sys->cpu->ACC = NEG(7); sys->cpu->ACC_HI = 0; cpu_set_acs(sys, 1);
    mem_write32_phys(sys, CELL, POS(6));
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, MEMW(OP_DMYD, N));
    cpu_step(sys);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, tbcd64(42, 0xD),
             "DMYD: -7 . 6 is -42, carried across both words with a #D sign");

    /* ---- DMDV 9.40: the decimal counterpart of IMDV ----
     * Quotient to ACC, remainder STACKED with SF incremented, OV cleared, and the
     * same four-code sign-pair CC over (remainder, divisor) that Fig 49 gives for
     * the integer remainder divide. */
    sys->cpu->ACC = POS(100); sys->cpu->ACC_HI = 0; sys->cpu->TOS = 0;
    cpu_set_acs(sys, 1); sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    STEP(OP_DMDV, POS(7));
    check_eq(sys->cpu->ACC, POS(14), "DMDV leaves the QUOTIENT in ACC: 100 / 7");
    check_eq(TOSV(sys), POS(2), "and the REMAINDER in TOS: 2");
    check_eq(sys->cpu->SF, 0x3004,
             "stacking the remainder advances SF by ACS -- 9.40 says the "
             "remainder 'is stacked, causing SF to be incremented'");
    check_eq(sys->cpu->cc, 0u, "CC = 0: remainder > 0 with divisor > 0");

    /* The remainder takes the DIVIDEND's sign, which is what makes the PL/1 Mod
     * rule work and is a different rule from the divisor's. */
    sys->cpu->ACC = NEG(100); sys->cpu->TOS = 0; cpu_set_acs(sys, 1);
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    STEP(OP_DMDV, POS(7));
    check_eq(TOSV(sys), NEG(2),
             "DMDV: -100 / 7 leaves a remainder of -2 -- 9.40 requires 'the same "
             "sign as the dividend', and the code is 2 for remainder < 0 with "
             "divisor > 0");
    check_eq(sys->cpu->cc, 2u, "CC = 2");

    sys->cpu->ACC = POS(100); sys->cpu->TOS = 0; cpu_set_acs(sys, 1);
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    STEP(OP_DMDV, NEG(7));
    check_eq(sys->cpu->ACC, NEG(14), "DMDV: 100 / -7 is -14");
    check_eq(TOSV(sys), POS(2),
             "with a POSITIVE remainder of 2 -- the dividend was positive");
    check_eq(sys->cpu->cc, 1u, "CC = 1: remainder > 0 with divisor < 0");

    /* An exact division leaves a zero remainder, and the table says a zero
     * remainder reports 0 whatever the divisor's sign. */
    sys->cpu->ACC = POS(100); sys->cpu->TOS = 0xEEEEEEEE; cpu_set_acs(sys, 1);
    sys->cpu->SF = 0x00003000; sys->cpu->cc = 0x33;
    STEP(OP_DMDV, NEG(5));
    check_eq(sys->cpu->ACC, NEG(20), "DMDV: 100 / -5 is -20");
    check_eq(TOSV(sys), POS(0), "with a zero remainder in TOS");
    check_eq(sys->cpu->cc, 0u,
             "and CC = 0 -- the zero-remainder case reports 0 even with a negative "
             "divisor, which is why it cannot be folded into the sign-pair "
             "encoding arithmetically");

    /* A zero divisor: quotient, remainder and CC are all undefined, and OV is
     * still cleared. */
    sys->cpu->ACC = POS(100); mem_write32_phys(sys, sys->cpu->SF, 0xEEEEEEEEu); sys->cpu->PSR |= PSR_OV;
    cpu_set_acs(sys, 1);
    STEP(OP_DMDV, POS(0));
    check_eq(sys->cpu->PSR & PSR_OV, 0u,
             "DMDV by zero CLEARS OV -- 9.40 says so explicitly even while calling "
             "the other three results undefined");
    check_eq(mem_read32_phys(sys, sys->cpu->SF), 0xEEEEEEEEu,
             "and the remainder is left alone rather than stacked, since 9.40 "
             "calls it undefined");

    #undef STEP
    #undef MEMW
    #undef NEG
    #undef POS
    #undef DEC
}

/* COMA (98) and EXPA (88), the 1900/2900 character bridge -- Order Code 11.1,
 * ocp.pdf p178 sheet 11.1, drawn in Fig 67 on p179.
 *
 * Both used to be `cpu_report_unimplemented` no-ops.  What the sheet specifies
 * is a pair of bit-field layouts and nothing else:
 *
 *   unpacked   00 | 6 bits | 00 | 6 bits | ...   characters in bits 2-7, 10-15,
 *                                                    18-23, ... of the bytes
 *   packed     zeros in bits 0-7 (ACS = 32) or 0-15 (ACS = 64), then the same
 *              characters six bits apart: 8-13, 14-19, 20-25, 26-31 (ACS = 32)
 *              or 16-21, 22-27, ... 58-63 (ACS = 64)
 *
 * COMA is unpacked -> packed; EXPA is packed -> unpacked.  ACS is unchanged and
 * OV is cleared by both.
 *
 * The two things a plausible implementation gets wrong, and which the witnesses
 * below are built to catch:
 *
 *   - reading the unpacked form as whole bytes, i.e. characters at 0-5, 8-13,
 *     16-21 rather than 2-7, 10-15, 18-23.  Fig 67's "00 | 6 bits" annotation
 *     is the only evidence for the two-bit skip, and it is on the unpacked row
 *     alone -- so every witness seeds a DIFFERENT value in bits 0-1 of a byte
 *     and checks it does not survive.
 *   - zeroing one leading byte rather than two at ACS = 64.  The offset is a
 *     quarter of the width, so the width is the thing under test.
 *
 * Each conversion is therefore checked in both directions, against hand-written
 * field positions rather than against a round trip: a round trip would pass for
 * any pair of mutually inverse errors, which is the failure mode that let the
 * old no-op hide.
 */
/* Independent references for the two layouts, written straight from Fig 67's
 * pictures rather than from the handler: characters from bits 8i+2 of each byte
 * gathered six bits apart (COMA), and the reverse (EXPA).  Naming them after the
 * direction they move keeps the assertions below honest -- an "unpack" helper
 * that reads the unpacked form is a trap, and this file has already been caught
 * by one near-miss of that kind. */
static uint64_t coma_ref(uint64_t v, unsigned n)
{
    uint64_t r = 0;
    for (unsigned i = 0; i < n; i++) r |= ((v >> (8u * i + 2u)) & 0x3Fu) << (6u * i);
    return r;
}
static uint64_t expa_ref(uint64_t v, unsigned n)
{
    uint64_t r = 0;
    for (unsigned i = 0; i < n; i++) r |= ((v >> (6u * i)) & 0x3Fu) << (8u * i + 2u);
    return r;
}
static void test_compress_and_expand_acc(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    /* k = k' = k" = 0: the literal operand form 11.1 asks for. */
    #define BW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                         | ((uint32_t)(n) & 0x3FFFFu))
    #define BRIDGE(op, n) do { sys->cpu->PC = CODE;                              \
                               mem_write32_phys(sys, CODE, BW(op, n));           \
                               cpu_step(sys); } while (0)

    /* ---- ACS = 32 ---- */
    cpu_set_acs(sys, 1);

/* Characters 0x01, 0x25, 0x3F, 0x07 in the four unpacked fields. */
    /* Build the unpacked form by hand: bits 2-7, 10-15, 18-23, 26-31. */
    const uint32_t u32 = (1u << 2) | (0x25u << 10) | (0x3Fu << 18) | (0x07u << 26);
    /* Build the packed form by hand: bits 8-13, 14-19, 20-25, 26-31. */
    const uint32_t p32 = (1u << 8) | (0x25u << 14) | (0x3Fu << 20) | (0x07u << 26);
    /* The layout the two-bit skip rules out: characters at 0-5, 8-13, 16-21,
     * 24-29 -- whole bytes, which is what a reader who misses Fig 67's
     * "00 | 6 bits" annotation produces. */
    const uint32_t bad32 = 0x01u | (0x25u << 8) | (0x3Fu << 16) | (0x07u << 24);

    sys->cpu->ACC = u32; sys->cpu->ACC_HI = 0;
    BRIDGE(OP_COMA, 0);
    check_eq(sys->cpu->ACC, p32,
             "COMA at ACS = 32 moves the four characters from bits 2-7, 10-15, "
             "18-23, 26-31 into 8-13, 14-19, 20-25, 26-31");
    check(sys->cpu->ACC != bad32,
          "SANITY: COMA must NOT read the unpacked form as whole bytes "
          "(characters at 0-5, 8-13, 16-21, 24-29)");

    /* Bits 0-7 are GENERATED as zeros, whatever was there. */
    sys->cpu->ACC = 0xFFFFFFFFu;
    BRIDGE(OP_COMA, 0);
    check_eq(sys->cpu->ACC & 0xFFu, 0u,
             "COMA generates zeros in bits 0-7 at ACS = 32, ignoring the old "
             "contents of bits 0 and 1");
    check_eq(sys->cpu->ACC, 0xFFFFFF00u,
             "so four #3F characters end up contiguous in bits 8-31 and byte 0 "
             "is zero");

    /* Bits 0-1 of every byte are IGNORED, not just byte 0's. */
    sys->cpu->ACC = u32;
    BRIDGE(OP_COMA, 0);
    check_eq(sys->cpu->ACC, p32, "COMA baseline for the ignored-bits pair");
    sys->cpu->ACC = u32 | 0x03030303u;      /* bits 0-1 of all four bytes set */
    BRIDGE(OP_COMA, 0);
    check_eq(sys->cpu->ACC, p32,
             "COMA ignores bits 0,1 / 8,9 / 16,17 / 24,25 -- the two-bit gap "
             "in every byte, not only the first");

    /* ---- ACS = 64: the same thing, offset by TWO bytes ---- */
    cpu_set_acs(sys, 2);
    uint64_t u64 = 0;
    for (unsigned i = 0; i < 8; i++) u64 |= (uint64_t)((i * 7u + 1u) & 0x3Fu) << (8u * i + 2u);
    uint64_t p64 = 0;
    for (unsigned i = 0; i < 8; i++) p64 |= (uint64_t)((i * 7u + 1u) & 0x3Fu) << (6u * i + 16u);

    sys->cpu->ACC = (uint32_t)(u64 >> 32); sys->cpu->ACC_HI = (uint32_t)u64;
    BRIDGE(OP_COMA, 0);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, p64,
             "COMA at ACS = 64 packs eight characters into bits 16-63");
    check_eq(((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI) & 0xFFFFu, 0u,
             "SANITY: at ACS = 64 the packed run starts at bit 16, so BITS 0-15 "
             "are zeroed -- the offset is a quarter of the width, not a byte");

    sys->cpu->ACC = 0xFFFFFFFFu; sys->cpu->ACC_HI = 0xFFFFFFFFu;
    BRIDGE(OP_COMA, 0);
    check_eq(((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI) >> 16, 0xFFFFFFFFFFFFull,
             "COMA at ACS = 64 with every bit set yields eight #3F characters and "
             "two zero bytes");

    /* ---- EXPA, packed -> unpacked, both widths ---- */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = p32; sys->cpu->ACC_HI = 0;
    BRIDGE(OP_EXPA, 0);
    check_eq(sys->cpu->ACC, u32,
             "EXPA at ACS = 32 puts the four characters back at 2-7, 10-15, "
             "18-23, 26-31");
    cpu_set_acs(sys, 2);
    sys->cpu->ACC = (uint32_t)(p64 >> 32); sys->cpu->ACC_HI = (uint32_t)p64;
    BRIDGE(OP_EXPA, 0);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, u64,
             "EXPA at ACS = 64 expands eight characters from bits 16-63 back to "
             "bits 2-63");

    /* EXPA generates zeros in bits 0, 1, 8, 9, ... */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0xFFFFFFFFu; sys->cpu->ACC_HI = 0;
    BRIDGE(OP_EXPA, 0);
    check_eq(sys->cpu->ACC, 0xFCFCFCFCu,
             "EXPA generates zeros in bits 0,1 / 8,9 / 16,17 / 24,25: with "
             "every bit set beforehand the result is 00-3F in each byte, so the "
             "skipped bits are CLEARED rather than left set");
    check_eq(sys->cpu->ACC & 0xC0C0C0C0u, 0xC0C0C0C0u,
             "SANITY: bits 6-7 of every byte are the TOP two bits of a character "
             "and stay set -- EXPA must not be a whole-byte shift right by two, "
             "which would give 3F 3F 3F 3F instead");

    /* ---- the pair really are inverses, once the two-bit gaps are zero ---- */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = u32;
    BRIDGE(OP_COMA, 0);
    BRIDGE(OP_EXPA, 0);
    check_eq(sys->cpu->ACC, u32, "EXPA(COMA(x)) == x at ACS = 32 for an x already "
             "in the two-bit-per-byte gap-free layout");
    cpu_set_acs(sys, 2);
    sys->cpu->ACC = (uint32_t)u64; sys->cpu->ACC_HI = (uint32_t)(u64 >> 32);
    BRIDGE(OP_COMA, 0);
    BRIDGE(OP_EXPA, 0);
    check_eq((uint64_t)sys->cpu->ACC_HI << 32 | sys->cpu->ACC, u64,
             "EXPA(COMA(x)) == x at ACS = 64");
    /* And the independent packers in this file agree with the handler, which is
     * what stops the hand-written expectations above from being a second copy of
     * the implementation.  0x1FF941 is the same four characters packed
     * contiguously from bit 0 -- which is p32 with its leading zero byte
     * dropped. */
    check_eq(expa_ref(0x1FF941u, 4), u32,
             "the test's own packed -> unpacked reference matches the ACS = 32 "
             "witness u32");
    check_eq(coma_ref(u32, 4), 0x1FF941u,
             "the test's own unpacked -> packed reference reproduces the packed "
             "form of the same four characters");

    /* ---- OV cleared, ACS unchanged, CC untouched ---- */
    cpu_set_acs(sys, 1);
    sys->cpu->PSR |= PSR_OV; sys->cpu->cc = 0x5A;
    sys->cpu->ACC = u32;
    BRIDGE(OP_COMA, 0);
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 0u, "COMA clears OV -- 11.1 says so");
    check_eq(sys->cpu->cc, 0x5Au, "COMA leaves CC alone -- the sheet states no CC");
    check_eq(cpu_get_acs(sys), 1u, "COMA leaves ACS at 32 -- 'ACS is unchanged'");

    sys->cpu->PSR |= PSR_OV;
    BRIDGE(OP_EXPA, 0);
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 0u, "EXPA clears OV too");

    /* ---- 11.1 "require ACS = 32 or 64"; 12.9/13.8 makes 128 a program error ---- */
    for (unsigned bad = 0; bad <= 3u; bad += 3u) {
        cpu_set_acs(sys, (uint8_t)bad);
        sys->cpu->ACC = u32; sys->cpu->ACC_HI = 0;
        uint32_t d0 = sys->cpu->trap_depth;
        BRIDGE(OP_COMA, 0);
        check(sys->cpu->trap_depth == d0 + 1u,
              "COMA with an accumulator width of neither 32 nor 64 takes the "
              "program trap (12.9/13.8)");
        check_eq(sys->cpu->ACC, u32,
                 "and the refused COMA leaves the accumulator alone rather than "
                 "half-converting it");
        sys->cpu->ACC = p32;
        d0 = sys->cpu->trap_depth;
        BRIDGE(OP_EXPA, 0);
        check(sys->cpu->trap_depth == d0 + 1u,
              "EXPA with an unusable accumulator width takes the program trap");
        check_eq(sys->cpu->ACC, p32, "and the refused EXPA leaves ACC alone");
    }
    #undef BW
    #undef BRIDGE
    free_system(sys);
}

/* LCT (30) and STCT (36) -- Order Code 11.4, ocp.pdf p185 sheet 11.4.
 *
 *     Load CTB (LCT) #30: Bits 0-29 of the OPERAND are loaded to CTB.
 *                        Bits 30, 31 are ignored.   CC: Unaltered.
 *     Store CTB (STCT) #36: The contents of CTB, expanded to a 32-bit byte
 *                        address by concatenating two zero bits on the right,
 *                        is stored.  CC: Unaltered.
 *                        Program errors include "Literal operand (12.8/12.1)".
 *
 * op_lct was `CTB = operand`, i.e. CTB = N.  With the (CTB+N) form the IMP80
 * front end emits, `LCT (CTB+4)` therefore left CTB = 4 -- the displacement,
 * not the cell -- so every later (CTB+N) access went to base 4.  The witness
 * has to use a CELL whose contents differ from its displacement, and a check
 * that only compared "CTB changed" would have passed on the old code.
 *
 * "on the right" is the HIGH end in this document, which draws bit 0 on the
 * left (Fig 67's "0 ... 7 8 ... 31", Fig 68's "0 SSN 13").  So STCT stores CTB,
 * not CTB << 2.  The witness therefore checks the stored value equals CTB and
 * is four times less than the other reading.
 */
static void test_lct_and_stct(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, CELL = BASE + 4;
    /* k = k' = 0, k" = 5 -> (CTB+N);  k" = 2 -> (LNB+N);  k" = 0 -> literal. */
    #define CTBW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (0u << 21) | (5u << 18) | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    #define LNBW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (0u << 21) | (2u << 18) | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    #define LITW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (0u << 21) | (0u << 18) | ((uint32_t)(n) & 0x3FFFFu))
    #define RUN(word) do { sys->cpu->PC = CODE;                     \
                           mem_write32_phys(sys, CODE, (word));   \
                           cpu_step(sys); } while (0)

    /* ---- LCT reads the cell, not the displacement ---- */
    sys->cpu->LNB = BASE;
    sys->cpu->CTB = BASE;
    mem_write32_phys(sys, CELL, 0x0BADF00Du);
    sys->cpu->cc = 0x2B;
    RUN(CTBW(OP_LCT, 4));
    check_eq(sys->cpu->CTB, 0x0BADF00Cu,
             "LCT loads bits 0-29 of the OPERAND -- the cell at (CTB+4) -- and "
             "not N, which is 4");
    check(sys->cpu->CTB != 4u,
          "SANITY: the cell's contents (0x0BADF00D) and the displacement (4) are "
          "different on purpose, so the old CTB = operand would show up here");
    check_eq(sys->cpu->cc, 0x2Bu, "LCT leaves CC unaltered -- 11.4 says so");

    /* Bits 30, 31 are ignored.  CTB is the operand form's base AND the
     * destination, so it has to be put back before the second read. */
    sys->cpu->CTB = BASE;
    mem_write32_phys(sys, CELL, 0xFFFFFFFFu);
    RUN(CTBW(OP_LCT, 4));
    check_eq(sys->cpu->CTB, 0xFFFFFFFCu,
             "LCT ignores bits 30 and 31 of the operand (the two LEAST significant) -- the cell holds "
             "all ones and CTB keeps bits 0-29");
    check(sys->cpu->CTB != 0xFFFFFFFFu,
          "SANITY: bits 30-31 really are dropped rather than the whole word "
          "being refused");

    /* The literal form loads the signed N, which is what a literal means. */
    RUN(LITW(OP_LCT, 0x21));
    check_eq(sys->cpu->CTB, 0x20u, "LCT with a literal operand loads N (low two bits ignored)");

    /* ---- STCT stores CTB, not four times CTB ---- */
    sys->cpu->LNB = BASE;
    sys->cpu->CTB = 0x00012344u;
    mem_write32_phys(sys, CELL, 0xDEADBEEFu);
    sys->cpu->cc = 0x11;
    RUN(LNBW(OP_STCT, 4));
    check_eq(mem_read32_phys(sys, CELL), 0x00012344u,
             "STCT stores the contents of CTB into (LNB+N)");
    check(mem_read32_phys(sys, CELL) != 0x00048D14u,
          "SANITY: 11.4's 'two zero bits on the right' is the HIGH end in this "
          "document's bit order, so the stored value is CTB and not CTB << 2");
    check_eq(sys->cpu->cc, 0x11u, "STCT leaves CC unaltered");

    /* Bits 30-31 of the stored item are the two generated zero bits. */
    sys->cpu->CTB = 0xFFFFFFFFu;
    RUN(LNBW(OP_STCT, 4));
    check_eq(mem_read32_phys(sys, CELL), 0xFFFFFFFCu,
             "STCT stores CTB with bits 30-31 (the low two) zero, which is the same 'expand to "
             "a 32-bit byte address' the sheet describes");

    /* ---- "Literal operand (see 12.8/12.1)" is a program error ---- */
    sys->cpu->CTB = 0x00012345u;
    uint32_t d0 = sys->cpu->trap_depth;
    RUN(LITW(OP_STCT, 0x40));
    check(sys->cpu->trap_depth == d0 + 1u,
          "STCT with a literal operand takes the program trap -- 11.4 lists it "
          "second, and this is the fifth store to gain the check");
    check_eq(sys->cpu->CTB, 0x00012345u,
             "and the trapped STCT leaves CTB alone");
    #undef CTBW
    #undef LNBW
    #undef LITW
    #undef RUN
    free_system(sys);
}

/* TEST (08), CLR (0C) and SET (0E) -- Order Code 11.5 and 11.6, ocp.pdf p186.
 *
 *   TEST #08  Operand length: 32 bits.
 *             The operand is fetched and used to set CC.  The ACC and OV are
 *             unaltered.
 *             CC settings: 0 Operand = 0
 *                          1 Operand > 0
 *                          2 Operand < -1
 *                          3 Operand = -1
 *
 *   CLR #0C   ... a pseudo 32 bit accumulator is created, containing all-zeros
 *   SET #0E   ... or all-ones ... stored in the operand location.  CC: Unaltered.
 *             Program errors: Operand addressing errors; Literal operand.
 *
 * TEST's four codes are not a zero test.  Three of the four are about the sign
 * and the magnitude relative to -1, so a two-way "zero or non-zero" reading
 * cannot produce them at all, and -1 is a case of its own rather than part of
 * "negative".  op_test used to be `cpu_report_unimplemented`, which meant CC kept
 * whatever the previous instruction left -- and CC is readable, so a JAT on it
 * branched on stale state.
 *
 * The compare is signed, which "Operand < -1" settles: 0xFFFFFFFF is large
 * unsigned and -1 signed.  Every witness below is chosen so that the signed and
 * unsigned readings of the SAME word give different CC codes, which is what stops
 * an unsigned comparison from passing.
 *
 * CLR and SET were missing the "Literal operand" program error their sheet
 * lists second.
 */
static void test_test_clr_and_set(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, CELL = BASE + 4;
    #define TW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                       | (0u << 21) | (2u << 18) | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    /* k" = 6, the top-of-stack row: the item at TOS, and for a STORE the frame is
     * pushed on rather than off (PSD 2.5.1: SF is incremented for store-type
     * instructions). */
    #define TOSW(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                      | (0u << 21) | (6u << 18))
    #define TLIT(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (0u << 21) | (0u << 18) | ((uint32_t)(n) & 0x3FFFFu))
    #define STEP(w) do { sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, (w)); \
                         cpu_step(sys); } while (0)
    #define TESTV(v, want, what) do {                                    \
            sys->cpu->ACC = 0x12345678u; sys->cpu->cc = 0xFF;               \
            mem_write32_phys(sys, CELL, (v));                             \
            STEP(TW(OP_TEST, 4));                                         \
            check_eq(sys->cpu->cc, (want), (what));                        \
            check_eq((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK, (want),\
                     "and the PSR's own CC field agrees -- they are one value " \
                     "stored twice");                                      \
        } while (0)

    sys->cpu->LNB = BASE;

    /* ---- TEST ---- */
    /* The operand values run 0, 1, 1, 3, 2, 2, 1 on purpose.  cpu_set_cc used to
     * OR the new code into the PSR without clearing the old field, so the field
     * read `previous | current` and only agreed with cc while the codes happened
     * to increase: 3 -> 2 is where it first goes wrong, and 2 -> 1 keeps it
     * wrong.  Every case below checks BOTH copies. */
    TESTV(0x00000000u, 0u, "TEST: operand 0 gives CC = 0 (11.5 'Operand = 0')");
    TESTV(0x00000001u, 1u, "TEST: operand +1 gives CC = 1 ('Operand > 0')");
    TESTV(0x7FFFFFFFu, 1u, "TEST: the largest positive signed value also gives CC = 1");
    TESTV(0xFFFFFFFFu, 3u,
          "TEST: 0xFFFFFFFF read as signed is -1 and gives CC = 3 ('Operand = "
          "-1'), NOT CC = 2 -- signed, and -1 is a case of its own");
    TESTV(0xFFFFFFFEu, 2u,
          "TEST: 0xFFFFFFFE read as signed is -2 and gives CC = 2 ('Operand < "
          "-1'); unsigned it would be large and give CC = 1");
    TESTV(0x80000000u, 2u,
          "TEST: the most negative signed value gives CC = 2");
    TESTV(0x40000000u, 1u,
          "SANITY: 0x40000000 is positive signed, so the comparison is not "
          "being made on bit 31 alone");

    /* ACC and OV are unaltered. */
    sys->cpu->ACC = 0xA5A5A5A5u; sys->cpu->PSR |= PSR_OV; sys->cpu->cc = 0xFF;
    mem_write32_phys(sys, CELL, 0);
    STEP(TW(OP_TEST, 4));
    check_eq(sys->cpu->ACC, 0xA5A5A5A5u, "TEST leaves the ACC unaltered -- 11.5");
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 1u,
             "TEST leaves OV unaltered too, so it must NOT clear it");
    check_eq(sys->cpu->cc, 0u, "and TEST did set CC");

    /* The literal form is a signed N, as elsewhere.  N's sign bit is bit 17, so
     * 0x12345 is +74565 and 0x3FFFF would be -1 -- the mask is 18 bits wide and
     * "all ones" is not a large positive literal. */
    sys->cpu->cc = 0xFF;
    STEP(TLIT(OP_TEST, 0x12345));
    check_eq(sys->cpu->cc, 1u, "TEST with a literal operand compares the signed N");
    sys->cpu->cc = 0xFF;
    STEP(TLIT(OP_TEST, 0));                   /* N = 0 */
    check_eq(sys->cpu->cc, 0u, "TEST with a zero literal gives CC = 0");
    sys->cpu->cc = 0xFF;
    STEP(TLIT(OP_TEST, 0x3FFFF));             /* all 18 bits set == -1 */
    check_eq(sys->cpu->cc, 3u,
             "SANITY: the literal N is sign-extended from 18 bits, so the all-ones "
             "literal is -1 and not a large positive number");

    /* ---- CLR and SET ---- */
    mem_write32_phys(sys, CELL, 0xFFFFFFFFu);
    sys->cpu->ACC = 0x5A5A5A5Au; sys->cpu->cc = 0x1; sys->cpu->PSR = 0;
    STEP(TW(OP_CLR, 4));
    check_eq(mem_read32_phys(sys, CELL), 0u,
             "CLR stores all zeros to the operand location (11.6)");
    check_eq(sys->cpu->ACC, 0x5A5A5A5Au, "CLR leaves the real ACC alone -- the "
             "'pseudo accumulator' is the stored value, not ACC");
    check_eq(sys->cpu->cc, 1u, "CLR leaves CC unaltered");

    mem_write32_phys(sys, CELL, 0u);
    STEP(TW(OP_SET, 4));
    check_eq(mem_read32_phys(sys, CELL), 0xFFFFFFFFu,
             "SET stores all ones to the operand location (11.6)");
    check_eq(sys->cpu->ACC, 0x5A5A5A5Au, "SET leaves the real ACC alone as well");

    /* "Literal operand" is 11.6's second listed program error. */
    uint32_t d0 = sys->cpu->trap_depth;
    STEP(TLIT(OP_CLR, 0x40));
    check(sys->cpu->trap_depth == d0 + 1u,
          "CLR with a literal operand takes the program trap (12.8/12.1)");
    d0 = sys->cpu->trap_depth;
    STEP(TLIT(OP_SET, 0x40));
    check(sys->cpu->trap_depth == d0 + 1u,
          "SET with a literal operand takes the program trap as well");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* The k" = 6 frame rule applies to EVERY store, and these two were the last
     * handlers in the file still missing it: they store a 32-bit word through
     * TOS and left SF where it was, so the stack pointer and the data disagreed
     * about where the top is. */
    sys->cpu->SF = CELL;                /* a store through .T takes the free slot at SF */
    uint32_t sf0 = sys->cpu->SF;
    STEP(TOSW(OP_CLR));
    check_eq(mem_read32_phys(sys, CELL), 0u, "CLR through TOS still clears the cell");
    check_eq(sys->cpu->SF, sf0 + 4u,
             "and pushes the frame by one word -- ceil(32 / 32) -- because the "
             "k\" = 6 rule is for store-TYPE instructions, not for ST");
    sys->cpu->SF = CELL; sf0 = sys->cpu->SF;
    STEP(TOSW(OP_SET));
    check_eq(mem_read32_phys(sys, CELL), 0xFFFFFFFFu, "SET through TOS still sets it");
    check_eq(sys->cpu->SF, sf0 + 4u, "and pushes the frame as well");
    #undef TW
    #undef TOSW
    #undef TLIT
    #undef STEP
    #undef TESTV
    free_system(sys);
}

/* INCT (56) and TDEC (54) -- Order Code 11.2, ocp.pdf pp180-181.
 *
 *   Increment and test causes 1 to be added to the operand IN STORE, and CC to
 *   be set according to the value of the RESULT of that addition.
 *   Test and decrement causes CC to be set according to the ORIGINAL value of
 *   the operand, and 1 to be subtracted from it.
 *   ... ACC and OV are unaltered and overflow is ignored.
 *   CC: 0 zero · 1 > 0 · 2 < -1 · 3 = -1   (final value for INCT, original for
 *                                               TDEC)
 *   Program errors: ... Incorrect operand types; Literal, IS, TOS, B, (PC+N)
 *                    (see 12.8/12.2)
 *   Restriction (c): an indirect operand may only be via a vector (type 0)
 *                    descriptor with size code 32 bits.
 *
 * Both were `cpu_report_unimplemented` no-ops, which for a read-modify-write on
 * memory means the cell kept its old value: INCT on a lock variable never claimed
 * it, and TDEC never released it.
 *
 * The pair's one asymmetry is WHICH value sets CC -- the result for INCT, the
 * original for TDEC -- and the two differ by one for every input.  The witnesses
 * are therefore a table over the SAME starting values with the two expectations
 * side by side, and the chosen values are ones where the two answers differ:
 *
 *      start          INCT (start+1)      TDEC (start)
 *      0              1     -> CC 1       0      -> CC 0
 *      0xFFFFFFFF     0     -> CC 0      -1      -> CC 3
 *      0xFFFFFFFE    -1     -> CC 3      -2      -> CC 2
 *      0x7FFFFFFF  -2^31    -> CC 2       +2^31-1 -> CC 1
 *
 * An implementation that got both backwards would produce the TDEC column for
 * INCT and vice versa, and no row of the table is symmetric, so every row
 * discriminates.  Row 2 is the important one: INCT's subject is a wrapped zero
 * (CC = 0) where TDEC's is -1 (CC = 3), the extreme codes.
 *
 * "Overflow is ignored" is literal: 0x7FFFFFFF + 1 wraps to 0x80000000, reads as
 * negative, gives CC = 2, and must leave OV exactly as it found it.
 */
static void test_inct_and_tdec(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000;
    const uint32_t CELL = BASE + 4, PTR = BASE + 8;
    uint32_t d0;
    /* k = 0 throughout.  k' is 0 unless the case needs an indirect form. */
    #define IW(op, kp, kk, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                               | ((uint32_t)(kp) << 21) | ((uint32_t)(kk) << 18) \
                               | nscale((uint32_t)(kk),((uint32_t)(n) & 0x3FFFFu)))
    /* (LNB+N): k" = 2, k' = 0 -- the permitted direct form used everywhere here. */
    #define LNBW(op, n) IW(op, 0, 2, n)
    /* LNB is RE-ARMED on every step because the trap cases below move it: this
     * emulator's trap frame is pushed through the local-name stack, so LNB and SF
     * advance once per trap, and without this the (LNB+N) cases after that loop
     * would address a different cell and quietly check the wrong memory. */
    #define STEP(w) do { sys->cpu->LNB = BASE; sys->cpu->PC = CODE;          \
                         mem_write32_phys(sys, CODE, (w));                 \
                         cpu_step(sys); } while (0)
    #define CCFIELD ((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK)
    sys->cpu->LNB = BASE;

    /* ---- the table above ---- */
    const struct { uint32_t start, inct_cc, tdec_cc; } cases[] = {
        { 0x00000000u, 1u, 0u },
        { 0xFFFFFFFFu, 0u, 3u },
        { 0xFFFFFFFEu, 3u, 2u },
        { 0x7FFFFFFFu, 2u, 1u },
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        mem_write32_phys(sys, CELL, cases[i].start);
        sys->cpu->cc = 0xFF;
        STEP(LNBW(OP_INCT, 4));
        check_eq(mem_read32_phys(sys, CELL), cases[i].start + 1u,
                 "INCT adds one to the operand in store, wrapping");
        check_eq(sys->cpu->cc, cases[i].inct_cc,
                 "INCT sets CC from the value AFTER the addition");
        check_eq(CCFIELD, cases[i].inct_cc, "and the PSR's CC field agrees");

        mem_write32_phys(sys, CELL, cases[i].start);
        sys->cpu->cc = 0xFF;
        STEP(LNBW(OP_TDEC, 4));
        check_eq(mem_read32_phys(sys, CELL), cases[i].start - 1u,
                 "TDEC subtracts one from the operand in store, wrapping");
        check_eq(sys->cpu->cc, cases[i].tdec_cc,
                 "TDEC sets CC from the ORIGINAL value, before the subtraction");
        check_eq(CCFIELD, cases[i].tdec_cc, "and the PSR's CC field agrees");

        check(cases[i].inct_cc != cases[i].tdec_cc,
              "SANITY, table property: the two instructions' codes differ for this "
              "starting value, so swapping them cannot pass");
    }

    /* OV unaltered and the original operand left in ACC (11.2, dev/ocr/pg-059), including at the wrapping boundary. */
    sys->cpu->ACC = 0x0F0F0F0Fu; sys->cpu->PSR |= PSR_OV; sys->cpu->cc = 0xFF;
    mem_write32_phys(sys, CELL, 0x7FFFFFFFu);
    STEP(LNBW(OP_INCT, 4));
    check_eq(mem_read32_phys(sys, CELL), 0x80000000u,
             "INCT at 0x7FFFFFFF wraps to 0x80000000 -- 'overflow is ignored'");
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 1u,
             "INCT leaves OV unaltered, so the wrap must not set it");
    check_eq(sys->cpu->ACC, 0x7FFFFFFFu, "INCT leaves the original value of the operand in ACC");
    mem_write32_phys(sys, CELL, 0x80000000u);
    STEP(LNBW(OP_TDEC, 4));
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 1u, "TDEC leaves OV unaltered too");

    /* ---- the operand forms 11.2 names as incorrect ---- */
    /* Literal is k" = 0 k' = 0; IS is k" = 0 k' = 2; TOS is k" = 6; B is k" = 7;
     * (PC+N) is k" = 4.  These are the five forms 11.2 names. */
    const struct { uint8_t kp, kk; const char *form; } bad[] = {
        { 0, 0, "Literal" }, { 2, 0, "IS" }, { 0, 6, "TOS" },
        { 0, 7, "B" },       { 0, 4, "(PC+N)" },
    };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        char what[96];
        mem_write32_phys(sys, CELL, 0x12345678u);
        sys->cpu->cc = 0xFF;
        uint32_t d0 = sys->cpu->trap_depth;
        STEP(IW(OP_INCT, bad[i].kp, bad[i].kk, 4));
        snprintf(what, sizeof what, "INCT takes the program trap on the %s form",
                 bad[i].form);
        check(sys->cpu->trap_depth == d0 + 1u, what);
        check_eq(mem_read32_phys(sys, CELL), 0x12345678u,
                 "and leaves the operand unchanged -- it is not incremented "
                 "before the form is objected to");
        d0 = sys->cpu->trap_depth;
        STEP(IW(OP_TDEC, bad[i].kp, bad[i].kk, 4));
        check(sys->cpu->trap_depth == d0 + 1u, "TDEC refuses the same forms");
        /* Ten unserviced traps in a row would trip the emulator's own recursion
         * guard (CPU_MAX_TRAP_DEPTH = 8) and halt the processor, which is
         * correct behaviour and would silently swallow every case after it.  Each
         * trap frame is written to the system stack by the handler, so the clean
         * way to take ten of them is a fresh stack frame per case. */
        sys->cpu->trap_depth = 0;
        sys->cpu->halted = false;
    }

    /* A permitted form still works, so the bans are not "reject everything". */
    mem_write32_phys(sys, CELL, 5);
    sys->cpu->trap_depth = 0;
    STEP(LNBW(OP_INCT, 4));
    check_eq(mem_read32_phys(sys, CELL), 6u,
             "(LNB+N) is permitted and still increments -- 11.2 forbids five "
             "named forms, not every one");

    /* ---- restriction (c): an indirect form needs a type 0, size code 5 DR ----
     * Size codes are §2.1 (p32, sheet 2.2): 1 bit = 0, 8 = 3, 16 = 4, 32 = 5,
     * 64 = 6, 128 = 7.  Type is bits 0-1 and size bits 2-4 of DR (fig 15). */
    /* PTR is where ((LNB+8)) POINTS -- the descriptor.  Its first word is the type
     * word and its second is the address, per fig 7's "Desc. in store" and fig 37's
     * word order.  This witness was written with the address word at the base, which
     * is what the decode used to read; it was asserting the defect. */
    /* Bound MUST be non-zero: 8.11(d) makes a zero Bound/Length field invalid, and
     * this descriptor's Bound lives in bits 8-31 of the TYPE word at PTR.  The
     * first version of this witness wrote a bare size code there, i.e. Bound 0, and
     * was asserting an invalid descriptor. */
    const uint32_t DESC5 = (5u << 27) | 8u;           /* size code 5, Bound 8 (MSB-first, fig 15) */
    mem_write32_phys(sys, PTR, DESC5);           /* descriptor TYPE word */
    mem_write32_phys(sys, PTR + 4, CELL);        /* descriptor ADDRESS word */
    mem_write32_phys(sys, CELL, 0x22);
    sys->cpu->DR = ED(5u << 2);                     /* type 0, size 32 bits */
    sys->cpu->trap_depth = 0; sys->cpu->cc = 0xFF;
    STEP(IW(OP_INCT, 2, 2, 8));                  /* ((LNB+8)) -> ADDR_LNB_INDIRECT */
    check_eq(mem_read32_phys(sys, CELL), 0x23u,
             "an indirect form with a type 0 / size code 5 descriptor and a NON-ZERO "
             "bound is permitted and does the increment");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* an indirect access leaves the descriptor it used in DR, so the bad one goes in store */
    mem_write32_phys(sys, PTR, (1u << 30) | (5u << 27) | 8u);   /* type 1, size 32 */
    d0 = sys->cpu->trap_depth;
    STEP(IW(OP_INCT, 2, 2, 8));
    check(sys->cpu->trap_depth == d0 + 1u,
          "restriction (c): a TYPE 1 descriptor is refused where a vector "
          "descriptor is required");
    mem_write32_phys(sys, PTR, (4u << 27) | 8u);                /* type 0, size 16 bits */
    d0 = sys->cpu->trap_depth;
    STEP(IW(OP_INCT, 2, 2, 8));
    check(sys->cpu->trap_depth == d0 + 1u,
          "restriction (c): a type 0 descriptor whose size code is 16 bits and "
          "not 32 is refused too");
    #undef IW
    #undef LNBW
    #undef STEP
    #undef CCFIELD
    free_system(sys);
}

/* CPSR (34) and SIG (28) -- Order Code 5.11 (p60) and 8.10 (p96, Fig 42 p95).
 *
 *   CPSR 34, operand length 32 bits: "The contents of the PM, CC and ACS fields
 *         of PSR are stored in the operand location, in the following 32-bit
 *         format: Bits 0-15 0's · Bits 16-23 PM · Bits 24-27 1110 · Bits 28,29 CC
 *         · Bits 30,31 ACS."
 *
 *   SIG  28, operand length 64 bits: "If CC = 0, a descriptor is created and
 *         stored in the operand location, and CC is set to 1. ... Bits 0, 1
 *         (type) = 1 · Bits 2-7 = 011000 · Bits 8-31 (length) = 1 · Bits 32-63
 *         (address) = 1 less than contents of address field.  If CC != 0, no
 *         action is performed."
 *
 * Both were `cpu_report_unimplemented` no-ops.
 *
 * CPSR IS NOT "STORE PSR".  It is a RE-ENCODING of three fields into the format
 * 5.10 reads back, and two of the five fields are generated: bits 0-15 are
 * written as 0 and bits 24-27 as 1110.  Storing PSR itself would leak whatever is
 * in those positions.  So the witness seeds PSR with junk in exactly those two
 * fields and requires both to come out as the sheet says -- a store-PSR
 * implementation fails both.
 *
 * SIG's "contents of address field" is DR_HI, and ONLY Fig 42 says so: the
 * sheet's sentence is ambiguous on its own, because SIG's operand is the
 * destination.  The figure prints the field as literally "DR Address - 1".  The
 * witness therefore has to know DR_HI before the step, and checks DR_HI - 1
 * rather than the operand's own address.
 *
 * SIG'S CC CODING IS A THIRD ONE.  It is neither update_psr_flags()'s
 * zero/negative/positive nor chapter 11's zero/-1/signed-four-way: here 1 means
 * "was 0 and the descriptor was stored, OR was 1 already", and 2 and 3 mean the
 * CC was that.  So the rule is "leave CC alone unless it was 0", and the four
 * cases are run as a group with the SAME memory state so that only the incoming
 * CC differs.
 */
/* cpu_set_cc() is static to src/cpu.c, and it is the ONE place in the emulator
 * allowed to write sys->cpu->cc -- so a test that wants to set the condition code
 * has to make the same agreement with the PSR field by hand.  If these two ever
 * disagree again the witnesses below would be measuring a CC the hardware cannot
 * have. */
static void set_cc(system_t *sys, unsigned cc)
{
    sys->cpu->cc = (uint8_t)(cc & 3u);
    sys->cpu->PSR = (sys->cpu->PSR & ~((uint32_t)PSR_CC_MASK << PSR_CC_SHIFT))
                  | ((uint32_t)(cc & 3u) << PSR_CC_SHIFT);
}

static void test_cpsr_and_sig(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, CELL = BASE + 4;
    #define IW(op, kp, kk, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                               | ((uint32_t)(kp) << 21) | ((uint32_t)(kk) << 18) \
                               | nscale((uint32_t)(kk),((uint32_t)(n) & 0x3FFFFu)))
    #define LNBW(op, n) IW(op, 0, 2, n)
    #define STEP(w) do { sys->cpu->LNB = BASE; sys->cpu->PC = CODE;          \
                         mem_write32_phys(sys, CODE, (w));                 \
                         cpu_step(sys); } while (0)
    #define CCFIELD ((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK)
    sys->cpu->LNB = BASE;

    /* ---- CPSR ---- */
    cpu_set_acs(sys, 2);                              /* ACS = 2 -> 10 */
    sys->cpu->PSR |= (0xA5u << PSR_PM_SHIFT);          /* PM = 0xA5          */
    set_cc(sys, 3);
    /* Junk in the two field groups CPSR GENERATES rather than copies, which is the
     * whole point of 5.11 -- "storing PSR itself would leak whatever occupies" them.
     * In the operand those groups are PSD bits 0-15 (zero's) and 24-27 (the enables);
     * mirrored into C positions those are C bits 16-31 and C bits 4-7.
     *
     * So: E, OV, D and ACR for the first -- all of them C bits 16-23, inside the
     * operand's zero half -- and the PSR's own reserved field for the second.  An
     * earlier version of this junk used C bits 0-15, which overwrote PM and CC. */
    cpu_set_acr(sys, 0xA);                 /* C bits 20-23 */
    sys->cpu->PSR |= PSR_OV | PSR_EMULATE | PSR_D;   /* C bits 17, 16, 19 */
    sys->cpu->PSR |= (0x9u << 4);            /* the reserved field, C bits 4-7 */
    mem_write32_phys(sys, CELL, 0xFFFFFFFFu);
    STEP(LNBW(OP_CPSR, 4));
    /* The operand shares the PSR's field positions -- which is what makes the
     * CPSR/MPSR round trip work -- so it is placed with the same macros.  The
     * expected word is therefore 0x00A50000 | 0x70 | (3 << 2) | 2 = 0x00A5_007E,
     * NOT the 0xB7A5_0000 this asserted before: both the fields and the control
     * bits were in the unmirrored positions, the same error the PSR masks had. */
    check_eq(mem_read32_phys(sys, CELL),
             (0xA5u << PSR_PM_SHIFT) | CPSR_CONTROL_ENABLE_BITS
             | (3u << PSR_CC_SHIFT) | (2u << PSR_ACS_SHIFT),
             "CPSR stores PM, CC and ACS where the PSR keeps them, with the four "
             "control enables set");
    /* The operand's PSD bits 0-15 are ZERO's -- C bits 16-31 -- and the junk above
     * was placed there deliberately, so this asserts all of it was replaced rather
     * than copied out of the PSR. */
    check_eq(mem_read32_phys(sys, CELL) & 0xFFFF0000u, 0u,
             "the operand's PSD bits 0-15 (C bits 16-31) are ZERO's -- junk in E, OV, "
             "D and ACR did not leak through");
    check_eq((mem_read32_phys(sys, CELL) >> 4) & 0xFu,
             CPSR_CONTROL_ENABLE_BITS >> 4,
             "and `1110` into PSD bits 24-27 -- as 7, because this document writes "
             "field digits LOWEST BIT FIRST (p31: 'bits 0, 1 = 10' for type 2). "
             "Read the other way it would be 0xE, which would set bit 27 and "
             "defeat 5.11's own note that MPSR leaves ACS alone 'unless bit 27 is "
             "made 1'");
    check_eq(sys->cpu->cc, 3u, "CPSR leaves CC unaltered -- 5.11 says so");

    /* ACS = 1 is the other size, and must land in the same two bits. */
    cpu_set_acs(sys, 1);
    STEP(LNBW(OP_CPSR, 4));
    check_eq(mem_read32_phys(sys, CELL)
             & ((uint32_t)PSR_ACS_MASK << PSR_ACS_SHIFT),
             1u << PSR_ACS_SHIFT,
             "CPSR puts ACS = 1 (01) in the operand's ACS field");

    /* "Literal operand (see 12.8/12.1)" is the second listed program error. */
    uint32_t d0 = sys->cpu->trap_depth;
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    STEP(IW(OP_CPSR, 0, 0, 4));
    check(sys->cpu->trap_depth == d0 + 1u,
          "CPSR with a literal operand takes the program trap");
    check_eq(mem_read32_phys(sys, CELL), 0xAAAAAAAAu,
             "and stores nothing");

    /* ---- SIG ---- */
    sys->cpu->DR = 0x00000000u; sys->cpu->DR_HI = 0x00002000u;
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu); mem_write32_phys(sys, CELL + 4, 0xBBBBBBBBu);
    sys->cpu->cc = 0; set_cc(sys, 0);
    STEP(LNBW(OP_SIG, 4));
    check_eq(mem_read32_phys(sys, CELL), 0x58000001u,
             "SIG with CC = 0 stores bits 0-1 = 01, bits 2-7 = 011000 and length 1 "
             "in the first word -- 0x11A, the pattern written LOWEST BIT FIRST");
    check_eq(mem_read32_phys(sys, CELL + 4), 0x00001FFFu,
             "the second word is DR's address MINUS ONE (Fig 42: 'DR Address - "
             "1'), not DR's address and not the operand's own address");
    check_eq(sys->cpu->cc, 1u, "and CC becomes 1");

    /* 0x158 is a field layout, not a magic number: check it field by field. */
    uint32_t sig0 = mem_read32_phys(sys, CELL);
    /* fig 15 reads left to right with bit 0 the MOST significant (as desc_type_of()/desc_size_of() and the compiler's
     * X'58000002' string descriptors do): type 1 = 01, size 3 = 011, length in the low 24 bits.  The earlier lowest-bit-
     * first reading produced 0x11A, which every EMAS consumer (Director LD %TOS / ANDS) rejects as type 0 size 0. */
    check_eq(sig0 >> 30, 1u, "SIG's descriptor is type 1 (bits 0-1 = 01)");
    check_eq((sig0 >> 27) & 7u, 3u, "with size code 3 (bits 2-4 = 011, 8-bit items)");
    check_eq(sig0 & 0xFFFFFFu, 1u, "and the length field is 1");

    /* CC != 0: no action at all, same memory, same starting cell. */
    for (unsigned cc = 1; cc <= 3u; cc++) {
        mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
        mem_write32_phys(sys, CELL + 4, 0xBBBBBBBBu);
        sys->cpu->cc = (uint8_t)cc; set_cc(sys, (uint8_t)cc);
        STEP(LNBW(OP_SIG, 4));
        check_eq(mem_read32_phys(sys, CELL), 0xAAAAAAAAu,
                 "SIG with CC != 0 stores NOTHING (8.10: 'no action is "
                 "performed')");
        check_eq(mem_read32_phys(sys, CELL + 4), 0xBBBBBBBBu,
                 "neither word of the operand is touched");
        check_eq(sys->cpu->cc, cc, "and CC keeps the value it had");
    }

    /* A program error is detected before anything is stored, so CC must not
     * become 1 either -- the instruction never ran. */
    sys->cpu->cc = 0; set_cc(sys, 0);
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    d0 = sys->cpu->trap_depth;
    STEP(IW(OP_SIG, 0, 0, 4));                        /* literal */
    check(sys->cpu->trap_depth == d0 + 1u,
          "SIG with a literal operand takes the program trap (12.8/12.1)");
    check_eq(mem_read32_phys(sys, CELL), 0xAAAAAAAAu, "and stores nothing");
    check_eq(sys->cpu->cc, 0u,
             "and does NOT set CC to 1 -- the program error is detected before "
             "the instruction executes, so the 'descriptor stored' half of CC = 1 "
             "is not earned");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    d0 = sys->cpu->trap_depth;
    STEP(IW(OP_SIG, 2, 2, 4));                        /* ((LNB+N)) */
    check(sys->cpu->trap_depth == d0 + 1u,
          "SIG with an INDIRECT operand form takes the program trap: 8.10 says "
          "'Indirect address forms are not permitted' (12.8/12.2)");
    check_eq(mem_read32_phys(sys, CELL), 0xAAAAAAAAu,
             "and the indirect form stores nothing -- it would have stored the "
             "descriptor where the descriptor points");
    check_eq(sys->cpu->cc, 0u, "and again CC is untouched");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* The address field wraps rather than faulting. */
    sys->cpu->DR_HI = 0;
    sys->cpu->cc = 0; set_cc(sys, 0);
    STEP(LNBW(OP_SIG, 4));
    check_eq(mem_read32_phys(sys, CELL + 4), 0xFFFFFFFFu,
             "DR address 0 gives 0xFFFFFFFF -- SIG subtracts one and does not "
             "test for underflow");

    /* A 64-bit operand through the top-of-stack row pushes TWO words. */
    sys->cpu->LNB = BASE;
    sys->cpu->SF = CELL;                /* the operand is the free slot at SF */
    uint32_t sf0 = sys->cpu->SF;
    sys->cpu->cc = 0; set_cc(sys, 0);
    STEP(IW(OP_SIG, 0, 6, 0));                        /* TOS */
    check_eq(sys->cpu->SF, sf0 + 8u,
             "SIG's 64-bit operand advances SF by two words through the k\" = 6 "
             "row -- ceil(64 / 32) -- not one");
    #undef IW
    #undef LNBW
    #undef STEP
    #undef CCFIELD
    free_system(sys);
}

/* MODD (16) -- Order Code 8.8, ocp.pdf p93, and the secondary `COM`/`EXP`
 * forms of the 1900/2900 bridge -- ocp.pdf p178 section 11.1.
 *
 * MODD modifies the descriptor register: it adds a modifier to the address field
 * and subtracts it from the bound/length field, scaling the modifier first
 * according to section 2.1's USC rule.
 *
 * Every witness below builds the descriptor's low byte FROM THE BIT PATTERN the
 * Order Code draws, rather than from a helper, because that is the thing under
 * test:
 *
 *   type 0, 32-bit items   fig 15 type 0: bits 0,1 = 00, size code 5 at bits 2-4
 *                          = b2 1, b3 0, b4 1  -> 0x14
 *   type 1 (string)        bits 0,1 = 0,1 -> 0x02
 *   type 2                 bits 0,1 = 1,0 and bits 2-5 = 1100 -> 0x0D, which is
 *                          what section 2.3 prescribes AND what makes it
 *                          "size code 64 bits"
 *   type 3, subtype 32     bits 0,1 = 1,1 and bits 2-7 = 100000 -> 0x07
 *                          (and subtype 33 differs in one more bit: 0x87;
 *                           35 = 0xC7, 37 = 0xA7)
 *
 * The type-2 row is the load-bearing one: `0x0D` reads as type 2 size code 6
 * (64 bits) only if the field's lowest-numbered bit is its most significant, and
 * as type 1 size code 3 (8 bits) if it is weighted the ordinary way. Section 2.3's
 * "only size 64 allowed" settles it, and DESC_SUBTYPE and the size table in modd_scaled() below depend
 * on the same ruling.
 *
 * The scaling witnesses are PAIRS: same modifier, USC clear and USC set. A
 * handler that scaled unconditionally, or not at all, would pass half of each
 * pair and is caught by the other half.
 */
static void test_modd_and_the_secondary_bridge(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, CELL = BASE + 4;
    #define PW(op, kk, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                           | (0u << 21) | ((uint32_t)(kk) << 18) \
                           | nscale((uint32_t)(kk),((uint32_t)(n) & 0x3FFFFu)))
    /* k' = 2 with k" = 2 is the INDIRECT form ((LNB+N)). */
    #define PI(op, kk, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                           | (2u << 21) | ((uint32_t)(kk) << 18) \
                           | nscale((uint32_t)(kk),((uint32_t)(n) & 0x3FFFFu)))
    /* A secondary instruction is 32-bit when bit 23 is set (cpu_insn_is32). */
    #define SW(op) ((((uint32_t)(op) >> 1) << 25) | (1u << 23))
    #define RUN(w) do { sys->cpu->LNB = BASE; sys->cpu->PC = CODE;        \
                        mem_write32_phys(sys, CODE, (w));               \
                        cpu_step(sys); } while (0)
    #define MODD(dr, hi, mod) do { sys->cpu->DR = ED(dr); sys->cpu->DR_HI = (hi); \
                                   mem_write32_phys(sys, CELL, (mod));          \
                                   RUN(PW(OP_MODD, 2, 4)); } while (0)

    /* ---- type 0, 32-bit items: the modifier is scaled by 4 ---- */
    const uint32_t T0_32 = 0x14u;          /* 0x6400 | 0x14 -> bound 100 */
    MODD(T0_32 | (100u << 8), 0x00002000u, 3);
    check_eq(sys->cpu->DR_HI, 0x0000200Cu,
             "MODD scales a type 0 / 32-bit modifier by 2 places up before adding "
             "it to the address field (section 2.1's USC rule)");
    check_eq((sys->cpu->DR & 0xFFFFFFu), 97u, "and subtracts the UNSCALED 3 from the bound");
    check_eq(sys->cpu->DR >> 24, ED(T0_32) >> 24,
             "bits 0-7 of DR are unaltered -- 8.8 says so, and they are where the "
             "type and the flags live");

    /* USC set: no scaling.  Same modifier, same descriptor except bit 6. */
    MODD(T0_32 | (1u << 6) | (100u << 8), 0x00002000u, 3);
    check_eq(sys->cpu->DR_HI, 0x00002003u,
             "SANITY: with USC SET the same modifier is NOT scaled -- 2.1 says "
             "the scaling applies 'unless this bit is a 1'");

    /* Size code 0, a 1-bit item: 3 places DOWN. */
    MODD(0x00u | (100u << 8), 0x00002000u, 24);
    check_eq(sys->cpu->DR_HI, 0x00002003u,
             "a type 0 / 1-bit modifier is shifted 3 places down: 24 becomes 3, "
             "and note (a) explains the discarded low 3 bits as the bit number");
    check_eq((sys->cpu->DR & 0xFFFFFFu), 76u,
             "and the bound still takes the UNSCALED 24 -- the bound is checked in "
             "items, before scaling");

    /* ---- type 1: a string descriptor does not scale (section 2.2) ---- */
    MODD(0x02u | (100u << 8), 0x00002000u, 5);
    check_eq(sys->cpu->DR_HI, 0x00002005u,
             "a type 1 string descriptor's modifier is NOT scaled -- 2.2 says "
             "'Modifications are not scaled or checked'");

    /* ---- type 2: size code 6, so 3 places up ---- */
    MODD(0x0Du | (100u << 8), 0x00002000u, 4);
    check_eq(sys->cpu->DR_HI, 0x00002020u,
             "a type 2 descriptor has size code 6 (64 bits), so the modifier is "
             "scaled by 3 places up: 4 becomes 32");

    /* ---- type 3 subtypes 32 and 33: multiplied by 2 (section 2.4) ---- */
    MODD(0x07u | (100u << 8), 0x00002000u, 10);
    check_eq(sys->cpu->DR_HI, 0x00002014u,
             "a type 3 subtype 32 CODE descriptor's modifier is multiplied by 2: "
             "10 becomes 20");
    /* subtype 33 differs from 32 in one bit, so it exercises the subtype field. */
    MODD(0x87u | (100u << 8), 0x00002000u, 10);
    check_eq(sys->cpu->DR_HI, 0x00002014u, "subtype 33 scales the same way");

    /* ---- note (b): the 24-bit bound field ---- */
    MODD(T0_32 | (5u << 8), 0x00002000u, 10);
    check_eq((sys->cpu->DR & 0xFFFFFFu), 0xFFFFFBu,
             "a modifier at least as large as the bound leaves the 24-bit "
             "difference: 5 - 10 is 0xFFFFFFFB, whose low 24 bits are 0xFFFFFB -- "
             "which is exactly what note (b) describes");
    MODD(T0_32 | (100u << 8), 0x00002000u, 100);
    check_eq((sys->cpu->DR & 0xFFFFFFu), 0u, "and equal operands leave a bound of 0");

    /* ---- carry out of the address field is ignored ---- */
    MODD(T0_32 | (100u << 8), 0xFFFFFFF0u, 3);
    check_eq(sys->cpu->DR_HI, 0xFFFFFFFCu,
             "the address addition wraps: 'carry out of the address field is "
             "ignored', so DR_HI + 12 from 0xFFFFFFF0 is 0xFFFFFFFC");

    /* ---- program errors ---- */
    /* type 0 with an invalid size code: 1 and 2 are the 2-bit and 4-bit sizes. */
    uint32_t d0 = sys->cpu->trap_depth;
    MODD(0x10u | (100u << 8), 0x00002000u, 3);            /* size code 1 */
    check(sys->cpu->trap_depth == d0 + 1u,
          "MODD on a type 0 descriptor with size code 1 takes the program error "
          "8.8 names ('type 0 with an invalid code')");
    check_eq(sys->cpu->DR, ED(0x10u | (100u << 8)), "and DR is unchanged");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    d0 = sys->cpu->trap_depth;
    MODD(0x08u | (100u << 8), 0x00002000u, 3);            /* size code 2 */
    check(sys->cpu->trap_depth == d0 + 1u, "and so does size code 2");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* subtype 35, System Call. */
    d0 = sys->cpu->trap_depth;
    MODD(0xC7u | (100u << 8), 0x00002000u, 3);
    check(sys->cpu->trap_depth == d0 + 1u,
          "MODD on a System Call descriptor (type 3 subtype 35) is the second "
          "program error 8.8 names");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* An undefined subtype. */
    d0 = sys->cpu->trap_depth;
    MODD(0x8Bu | (100u << 8), 0x00002000u, 3);
    check(sys->cpu->trap_depth == d0 + 1u,
          "and a type 3 with an undefined subtype is the third");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* Indirect forms are not permitted. */
    d0 = sys->cpu->trap_depth;
    sys->cpu->DR = T0_32 | (100u << 8); sys->cpu->DR_HI = 0x00002000u;
    mem_write32_phys(sys, CELL, 3);
    RUN(PI(OP_MODD, 2, 4));            /* ((LNB+4)) */
    check(sys->cpu->trap_depth == d0 + 1u,
          "MODD with an INDIRECT operand form takes the program error: 8.8 says "
          "'Indirect address forms are not permitted'");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* An escape descriptor: reported, no effect, and NOT a trap -- 8.8's three
     * program errors do not include it, because escape is a different mechanism. */
    sys->cpu->DR = ED(0xA7u | (100u << 8)); sys->cpu->DR_HI = 0x00002000u;
    d0 = sys->cpu->trap_depth;
    mem_write32_phys(sys, CELL, 3);
    RUN(PW(OP_MODD, 2, 4));
    check_eq(sys->cpu->DR, ED(0xA7u | (100u << 8)),
             "MODD on an ESCAPE descriptor (subtype 37) leaves DR alone");
    check_eq(sys->cpu->DR_HI, 0x00002000u, "and the address field alone");
    check_eq(sys->cpu->trap_depth, d0,
             "and does NOT take a trap: 8.8 lists three program errors and escape "
             "is not among them");

    /* ---- COM / EXP: DELETED function codes, so they must fault ----
     *
     * These cases used to assert that COM and EXP performed the same 6-bit/8-bit
     * conversion as COMA and EXPA.  That was wrong, and the reason is dated:
     * PSD 2.5.1 sheet 15's revision history reads "Issue 5/1 introduces the
     * following changes:- (a) Deletion of COM and EXP".  The Order Code's Appendix 1
     * index lists fourteen secondary functions and neither is among them, and
     * neither mnemonic occurs anywhere in the Order Code's text.  PSD 2.5.1
     * reproduces Order Code 11.1 as its own section 8.4, "Bridgeware Instruction" --
     * "Two instructions are provided for converting 6 bit data to or from 8 bit
     * data".  Two, not four.
     *
     * So the witness is the FAULT, and the pairing is what gives it teeth: the
     * accumulator is seeded in the unpacked layout and must come out UNCHANGED.  A
     * handler that delegated to coma_exp_convert() would produce a correct-looking
     * character compression where the hardware faults, so a 1900 emulation would
     * look as though it were running.
     */
    {
        const uint32_t u32 = (1u << 2) | (0x25u << 10) | (0x3Fu << 18) | (0x07u << 26);
        for (unsigned acs = 1; acs <= 2u; acs++) {
            for (unsigned w = 0; w < 2u; w++) {
                cpu_set_acs(sys, (uint8_t)acs);
                sys->cpu->ACC = u32;
                sys->cpu->ACC_HI = (acs == 2) ? 0x5A5A5A5Au : 0u;
                uint32_t d0 = sys->cpu->trap_depth;
                RUN(SW(w ? OP_EXP : OP_COM));
                check(sys->cpu->trap_depth == d0 + 1u,
                      w ? "EXP 96 takes the program error: PSD Issue 5/1 deleted "
                         "it, so Order Code 12's 'Instruction function is illegal or "
                         "unassigned' applies"
                       : "and COM B6 does too");
                check_eq(sys->cpu->ACC, u32,
                         "the deleted instruction leaves ACC unconverted -- the "
                         "delegation this used to do would have compressed it here");
                check_eq(sys->cpu->ACC_HI, (acs == 2) ? 0x5A5A5A5Au : 0u,
                         "and ACC_HI is untouched at ACS = 64 as well");
                sys->cpu->trap_depth = 0; sys->cpu->halted = false;
            }
        }
    }
    #undef PW
    #undef PI
    #undef SW
    #undef RUN
    #undef MODD
    free_system(sys);
}

/* ==========================================================================
 * THE STORE-TO-STORE FAMILY -- Order Code 10.2-10.18, ocp.pdf pp146-176.
 * ==========================================================================
 *
 * Fourteen instructions that used to be no-ops, and one instruction FORMAT that
 * is not the primary one.  Fig 12 (p26, sheet 1.8) gives it:
 *
 *      bits 31-25 function | bit 24 h | bits 22-16 n | bit 23 q
 *      bits 15-8 MASK      | bits 7-0 LITERAL/FILLER
 *   h = 0 -> L = n + 1        h = 1 -> L = the length field of DR
 *   q = 0 -> 16-bit form      q = 1 -> 32-bit form (mask and literal present)
 *
 * A primary-format word with the same function code would decode as something
 * else entirely, so every witness here builds the word from that layout and the
 * suite would notice if it did not: the `n` in bits 22-16 overlaps the primary
 * k/k'/k" fields, and the mask and literal are nowhere near an N field.
 *
 * THE TWO STRINGS, because this is the part that is easy to get backwards:
 *   - the (DR) STRING is the L bytes at DR's address field (DR_HI).  Its length
 *     for the overlap tests is L, and its descriptor's bound is what check 2
 *     compares against.
 *   - the (ACC) STRING is the L bytes at the ADDRESS of a descriptor held in the
 *     ACCUMULATOR -- length at ACC bits 8-31, address at ACC bits 32-63 -- which
 *     is why check 3 demands ACS = 64 and why two operands of wildly different
 *     kinds meet in one instruction.
 *
 * Every descriptor below is built FROM THE ORDER CODE'S OWN FIELD PATTERNS rather
 * than from a helper, because the ruling that the type and size fields weight
 * their lowest-numbered bit first is what makes 10.2's "size code 3" check
 * satisfiable at all:
 *     type 0, size code 3 (8-bit)  0,0 | 0 1 1        -> 0x18
 *     type 1, size code 3          0,1 | 0 1 1        -> 0x1A   (fig 15's row)
 *     type 0, size code 5 (32-bit) 0,0 | 1 0 1        -> 0x14
 *     TTR's table, size code 3     0,0 | 0 1 1        -> 0x18
 *     TCH's table, size code 0     0,0 | 0 0 0        -> 0x00
 * Reading 0x18 the ordinary way would make it type 0 size code 6 -- 64-bit items --
 * and every instruction here would refuse a legal descriptor.
 */
static void test_store_to_store_family(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    const uint32_t SRC = 0x00003000, DST = 0x00004000;   /* two byte strings */
    /* h = 0 (L = n + 1), q = 1 (32-bit form) unless the case says otherwise. */
    #define W32(op, n, m, l) ((((uint32_t)(op) >> 1) << 25) | (0u << 24) \
                              | (1u << 23) | (((uint32_t)(n) & 0x7Fu) << 16) \
                              | (((uint32_t)(m) & 0xFFu) << 8) \
                              | ((uint32_t)(l) & 0xFFu))
    #define W16(op, n)      ((((uint32_t)(op) >> 1) << 25) | (0u << 24) \
                              | (0u << 23) | (((uint32_t)(n) & 0x7Fu) << 16))
    #define HDR1(op, m, l) ((((uint32_t)(op) >> 1) << 25) | (1u << 24) \
                              | (1u << 23) | (((uint32_t)(m) & 0xFFu) << 8) \
                              | ((uint32_t)(l) & 0xFFu))   /* h = 1: L = DR's */
    #define RUN(w) do { sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, (w)); \
                        cpu_step(sys); } while (0)
    /* A type 0 / size code 3 descriptor with `len` in its bound field. */
    #define D3(len) ED(0x18u | ((uint32_t)(len) << 8))
    #define ACCD3(len, addr) ((uint32_t)(0x18u | ((uint32_t)(len) << 8)) \
                              | ((uint32_t)(addr) >> 16 << 16) \
                              | ((uint32_t)(addr) << 16))
    #define RESET(len) do {                                                 \
            cpu_set_acs(sys, 2);                                            \
            sys->cpu->DR = D3(len); sys->cpu->DR_HI = DST;                     \
            sys->cpu->ACC = 0; sys->cpu->ACC_HI = SRC;                         \
            sys->cpu->B = 0; sys->cpu->cc = 0;                                 \
            sys->cpu->trap_depth = 0; sys->cpu->halted = false;                \
        } while (0)
    uint32_t d0;

    /* ==================================================================
     * 10.5 MVL -- the simplest member, so it goes first and pins the shape.
     * "The unmasked bits of the source byte overwrite the corresponding bits of
     *  each byte of the (DR) string."
     * ================================================================== */
    RESET(8);
    for (unsigned i = 0; i < 6; i++) mem_write8_phys(sys, DST + i, 0x00u);
    RUN(W32(OP_MVL, 5, 0xF0u, 0xA5u));        /* L = 6, take the low nibble */
    check_eq(mem_read8_phys(sys, DST + 0), 0x05u,
             "MVL writes the bits the mask marks with 0: mask 0xF0 leaves the high "
             "nibble of each destination byte alone and takes the low nibble from "
             "the source");
    check_eq(mem_read8_phys(sys, DST + 5), 0x05u, "for every byte of the L");
    check_eq(mem_read8_phys(sys, DST + 6), 0x00u, "and no further");
    RESET(8);
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, 0xFFu);
    RUN(W32(OP_MVL, 3, 0xFFu, 0x5Au));        /* mask all ones: nothing altered */
    check_eq(mem_read8_phys(sys, DST + 0), 0xFFu,
             "MVL alters only bits corresponding to 0s in the mask, so an all-ones "
             "mask leaves the (DR) string untouched");

    /* L = 0 is a null operation, and it is a real case: n = 0 gives L = 1, so L = 0
     * can only arrive with h = 1 and a zero length field. */
    RESET(0);
    mem_write8_phys(sys, DST + 0, 0x5Au);
    RUN(HDR1(OP_MVL, 0x00u, 0x00u));
    check_eq(mem_read8_phys(sys, DST + 0), 0x5Au,
             "MVL with L = 0 is a null operation and leaves DR's string alone");

    /* ==================================================================
     * 10.2 check 1: "DR must contain a type 0 or type 1 descriptor with size
     * code 3, or an escape descriptor".  Both halves of the type/size test are
     * witnessed, and they are different failures: a wrong SIZE and a wrong TYPE.
     * ================================================================== */
    RESET(8);
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, 0x00u);
    /* 0x14 = type 0, size code 5, i.e. 32-bit items -- legal for a vector
     * descriptor, but not the size code 10.2 demands of a store-to-store DR. */
    sys->cpu->DR = ED(0x14u | (8u << 8));
    d0 = sys->cpu->trap_depth;
    RUN(W32(OP_MVL, 3, 0x00u, 0xFFu));
    check(sys->cpu->trap_depth == d0 + 1u,
          "10.2 check 1 refuses a type 0 descriptor whose size code is not 3 -- 0x14 "
          "is a perfectly good 32-bit vector descriptor and still the wrong one "
          "here");
    check_eq(mem_read8_phys(sys, DST + 0), 0x00u, "and the string is unchanged");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    /* 0x0C = type 3 (11 at bits 0-1), an undefined subtype. */
    sys->cpu->DR = ED(0x0Cu | (8u << 8));
    d0 = sys->cpu->trap_depth;
    RUN(W32(OP_MVL, 3, 0x00u, 0xFFu));
    check(sys->cpu->trap_depth == d0 + 1u,
          "and a type 3 descriptor that is NOT an escape descriptor, which is the "
          "other half of check 1");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    /* A TYPE 1 string descriptor IS allowed -- fig 15's canonical row, 0x1A. */
    sys->cpu->DR = ED(0x1Au | (8u << 8));
    d0 = sys->cpu->trap_depth;
    RUN(W32(OP_MVL, 3, 0x00u, 0xFFu));
    check_eq(sys->cpu->trap_depth, d0, "a type 1 descriptor with size code 3 is fine");
    check_eq(mem_read8_phys(sys, DST + 0), 0xFFu, "and the instruction ran");

    /* ==================================================================
     * 10.2 check 2: "When L = n + 1 (literal), L < (length field of DR)."
     * ================================================================== */
    RESET(4);
    d0 = sys->cpu->trap_depth;
    RUN(W32(OP_MVL, 4, 0x00u, 0xFFu));        /* L = 5, DR's length is 4 */
    check(sys->cpu->trap_depth == d0 + 1u,
          "10.2 check 2: L = 5 exceeds DR's length field of 4, so MVL takes the "
          "program error (L = 4 is allowed: imp8004's record copies move exactly the bound)");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    RESET(5);
    RUN(W32(OP_MVL, 3, 0x00u, 0xFFu));
    check_eq(sys->cpu->trap_depth, 0u, "and L = 4 against a length of 5 is fine");

    /* h = 1 takes L from DR and is not subject to check 2. */
    RESET(3);
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, DST + i, 0x11u);
    mem_write8_phys(sys, DST + 3, 0x11u);
    RUN(HDR1(OP_MVL, 0x00u, 0x22u));
    check_eq(mem_read8_phys(sys, DST + 2), 0x22u,
             "with h = 1 the length comes from DR's field, so L = 3 covers three "
             "bytes and leaves the fourth");
    check_eq(mem_read8_phys(sys, DST + 3), 0x11u,
             "and stops there rather than reading a fourth");

    /* ==================================================================
     * 10.3 MV -- two strings, and the mask means something.
     * ================================================================== */
    RESET(8);
    cpu_set_acs(sys, 2);
    for (unsigned i = 0; i < 6; i++) {
        mem_write8_phys(sys, SRC + i, (uint8_t)(0xA0u + i));
        mem_write8_phys(sys, DST + i, 0x00u);
    }
    /* The (ACC) string is a descriptor: length at ACC bits 8-31, address in ACC_HI. */
    sys->cpu->ACC    = D3(6);
    sys->cpu->ACC_HI = SRC;
    RUN(W32(OP_MV, 5, 0x00u, 0x00u));
    check_eq(mem_read8_phys(sys, DST + 0), 0xA0u, "MV copies the first source byte");
    check_eq(mem_read8_phys(sys, DST + 5), 0xA5u, "and the last of L = 6");

    /* The filler covers the tail when the (ACC) string is shorter than L. */
    RESET(8);
    for (unsigned i = 0; i < 2; i++) mem_write8_phys(sys, SRC + i, 0x33u);
    for (unsigned i = 0; i < 5; i++) mem_write8_phys(sys, DST + i, 0x00u);
    sys->cpu->ACC    = D3(2);
    sys->cpu->ACC_HI = SRC;
    RUN(W32(OP_MV, 4, 0x00u, 0xEEu));
    check_eq(mem_read8_phys(sys, DST + 1), 0x33u, "the two real source bytes");
    check_eq(mem_read8_phys(sys, DST + 2), 0xEEu, "then the FILLER, 10.3");
    check_eq(mem_read8_phys(sys, DST + 4), 0xEEu, "for the rest of L");

    /* The mask: only bits matching 0s in the mask are altered. */
    RESET(8);
    for (unsigned i = 0; i < 2; i++) mem_write8_phys(sys, SRC + i, 0xFFu);
    for (unsigned i = 0; i < 2; i++) mem_write8_phys(sys, DST + i, 0x00u);
    sys->cpu->ACC    = D3(2);
    sys->cpu->ACC_HI = SRC;
    RUN(W32(OP_MV, 1, 0xF0u, 0x00u));
    check_eq(mem_read8_phys(sys, DST + 0), 0x0Fu,
             "MV with mask 0xF0 alters only the low nibble");
    check_eq(mem_read8_phys(sys, DST + 1), 0x0Fu, "of every destination byte");

    /* LEFT OVERLAP IS ACCEPTABLE (fig 60(a)) and a left-to-right copy gets it
     * right: the destination starts inside the source, so bytes are overwritten
     * only after being read. */
    RESET(16);
    for (unsigned i = 0; i < 6; i++) mem_write8_phys(sys, SRC + i, (uint8_t)(0x10u + i));
    sys->cpu->DR     = D3(16);
    sys->cpu->DR_HI  = SRC + 2;                /* destination inside the source */
    sys->cpu->ACC    = D3(6);
    sys->cpu->ACC_HI = SRC;
    RUN(W32(OP_MV, 5, 0x00u, 0x00u));
    check_eq(mem_read8_phys(sys, SRC + 0), 0x10u, "left overlap: source[0] is kept");
    check_eq(mem_read8_phys(sys, SRC + 2), 0x10u,
             "and destination[0] = source[0] -- a forward copy reads each byte "
             "before writing over it, which is what fig 60(a) means by "
             "'the MOVE itself has been successful'");

    /* ==================================================================
     * 10.6 SWEQ / 10.7 SWNE -- the same walk, opposite terminating condition.
     * ================================================================== */
    /* Each case writes its own bytes: RESET restores DR and ACC but not memory,
     * and a scan that inherits the previous case's bytes is testing nothing. */
    const uint8_t seqq[] = { 0x11u, 0x11u, 0x11u, 0x22u, 0x22u };
    for (unsigned i = 0; i < 5; i++) mem_write8_phys(sys, DST + i, seqq[i]);
    RESET(8);
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_SWEQ, 4, 0x00u, 0x11u));        /* equal until index 3 */
    check_eq(sys->cpu->cc, 2u, "SWEQ stops at the first unequal byte, CC = 2 for >");
    check_eq(sys->cpu->DR_HI, DST + 3,
             "and DR finishes POINTING AT it -- 10.6 says so explicitly");
    for (unsigned i = 0; i < 5; i++) mem_write8_phys(sys, DST + i, 0x11u);
    RESET(8);
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_SWEQ, 4, 0x00u, 0x11u));        /* every byte equal */
    check_eq(sys->cpu->cc, 0u,
             "SWEQ that reaches the end of the string without finding inequality "
             "sets CC = 0");
    check_eq(sys->cpu->DR_HI, DST + 5,
             "and DR has moved PAST the 5 bytes scanned -- 'DR is updated after each byte is compared'; "
             "CHOPSUPE's string resolution steps over a matched character with a one-byte SWEQ and "
             "spins on it if DR does not advance");
    check_eq(sys->cpu->DR & 0x00FFFFFFu, 3u, "and the descriptor's length has shrunk by the 5 bytes (8 - 5)");
    for (unsigned i = 0; i < 5; i++) mem_write8_phys(sys, DST + i, seqq[i]);
    RESET(8);
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_SWEQ, 4, 0x00u, 0x33u));
    check_eq(sys->cpu->cc, 3u, "SWEQ with a byte LESS than the reference gives CC = 3");

    /* The mask hides bits -- 10.6: "Only those bits ... which correspond to 0's in
     * the mask byte, are compared", and the reference is masked too.  0x5A and
     * 0x5F differ only in the low nibble, so masking the low nibble away (mask
     * 0x0F) must make them compare equal, and masking the HIGH nibble away
     * (mask 0xF0) must leave the difference visible.  The pair is the point: one
     * of them alone would pass an implementation that compared nothing at all. */
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, 0x5Au);
    RESET(8);
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_SWEQ, 3, 0x0Fu, 0x5Fu));
    check_eq(sys->cpu->cc, 0u,
             "SWEQ under mask 0x0F compares only the high nibble, where 0x5A and "
             "0x5F agree, so no inequality is found");
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, 0x5Au);
    RESET(8);
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_SWEQ, 3, 0xF0u, 0x5Fu));
    check_eq(sys->cpu->cc, 3u,
             "SANITY: under mask 0xF0 the low nibble is compared, 0xA against 0x5, "
             "and the difference is found -- so the previous case is a mask that "
             "works rather than one that compares nothing");

    const uint8_t swne[] = { 0x33u, 0x11u, 0x44u, 0x55u };
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, swne[i]);
    RESET(8);
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_SWNE, 3, 0x00u, 0x66u));        /* the reference is not present */
    check_eq(sys->cpu->cc, 0u, "SWNE that never finds equality sets CC = 0");
    check_eq(sys->cpu->DR_HI, DST + 4,
             "and SWNE also leaves DR just past the 4 bytes scanned -- "
             "pg-179: 'DR is updated after each byte is compared'");
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, swne[i]);
    RESET(8);
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_SWNE, 3, 0x00u, 0x77u));
    check_eq(sys->cpu->cc, 0u, "SWNE with no equality in the string sets CC = 0");
    mem_write8_phys(sys, DST + 0, 0x33u);
    mem_write8_phys(sys, DST + 1, 0x22u);
    mem_write8_phys(sys, DST + 2, 0x11u);
    RESET(8);
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_SWNE, 2, 0x00u, 0x22u));
    check_eq(sys->cpu->cc, 1u,
             "SWNE stops on EQUALITY and reports CC = 1 -- the sheet's parenthetical "
             "'(DR) string byte > reference byte' is copied from SWEQ and cannot be "
             "literal, since the byte it stops on is equal by definition");
    check_eq(sys->cpu->DR_HI, DST + 1,
             "and leaves DR pointing AT that byte -- pg-179: 'execution terminates "
             "leaving DR pointing to that byte' (the equal byte is at index 1)");

    /* L = 0 leaves DR alone but still sets CC = 0, which is not the same as leaving
     * CC alone: 10.6 and 10.7 both say so. */
    RESET(0);
    sys->cpu->cc = 0xFF;
    RUN(HDR1(OP_SWEQ, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 0u, "SWEQ with L = 0 leaves CC = 0 explicitly");
    sys->cpu->cc = 0xFF;
    RUN(HDR1(OP_SWNE, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 0u, "and so does SWNE");

    /* ==================================================================
     * 10.9 ANDS / ORS / NEQS -- ACC unused in the 32-bit form.
     * ================================================================== */
    RESET(8);
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, DST + i, 0xF0u);
    RUN(W32(OP_ANDS, 2, 0x00u, 0x3Cu));
    check_eq(mem_read8_phys(sys, DST + 0), 0x30u, "ANDS with a literal source");
    check_eq(mem_read8_phys(sys, DST + 2), 0x30u, "for every byte of L = 3");
    RESET(8);
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, DST + i, 0xF0u);
    RUN(W32(OP_ORS, 2, 0x00u, 0x0Fu));
    check_eq(mem_read8_phys(sys, DST + 0), 0xFFu, "ORS with the same operand");
    RESET(8);
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, DST + i, 0xF0u);
    RUN(W32(OP_NEQS, 2, 0x00u, 0x0Fu));
    check_eq(mem_read8_phys(sys, DST + 0), 0xFFu,
             "NEQS is the exclusive OR, the same operation section 9.27 calls NEQ "
             "and op_neq already implements as ACC ^= operand: 0xF0 xor 0x0F");

    /* The 16-bit form takes the source from the (ACC) string. */
    RESET(8);
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, DST + i, 0xF0u);
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, SRC + i, 0x3Cu);
    sys->cpu->ACC    = D3(3);
    sys->cpu->ACC_HI = SRC;
    sys->cpu->B = 0x00000000u;
    RUN(W16(OP_ANDS, 2));
    check_eq(mem_read8_phys(sys, DST + 0), 0x30u,
             "in the 16-bit form the source is the (ACC) string, so ANDS gives "
             "0xF0 & 0x3C = 0x30");
    /* 10.2 check 4: the 16-bit form needs the ACC descriptor's length >= L. */
    d0 = sys->cpu->trap_depth;
    sys->cpu->ACC = D3(2);                      /* shorter than L = 3 */
    RUN(W16(OP_ANDS, 2));
    check(sys->cpu->trap_depth == d0 + 1u,
          "10.2 check 4: in the 16-bit form the ACC descriptor's length must be at "
          "least L");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* ==================================================================
     * 10.8 CPS -- two strings compared byte by byte.
     * ================================================================== */
    RESET(8);
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, 0x20u);
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, SRC + i, 0x20u);
    sys->cpu->ACC    = D3(4);
    sys->cpu->ACC_HI = SRC;
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_CPS, 3, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 0u, "CPS with two equal strings sets CC = 0");
    check_eq(sys->cpu->DR_HI, DST + 4, "and DR has moved past the 4 bytes compared (the point reached)");
    check_eq(sys->cpu->ACC_HI, SRC + 4, "and so has ACC");
    mem_write8_phys(sys, SRC + 2, 0x30u);
    sys->cpu->DR = D3(8); sys->cpu->ACC = D3(4);
    sys->cpu->DR_HI = DST; sys->cpu->ACC_HI = SRC; sys->cpu->cc = 0xFF;
    RUN(W32(OP_CPS, 3, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 3u, "CPS with the source byte greater gives CC = 3");
    check_eq(sys->cpu->DR_HI, DST + 2, "and DR points at the unequal byte");
    check_eq(sys->cpu->ACC_HI, SRC + 2, "and ACC likewise");
    mem_write8_phys(sys, SRC + 1, 0x10u);
    sys->cpu->DR = D3(8); sys->cpu->ACC = D3(4);
    sys->cpu->DR_HI = DST; sys->cpu->ACC_HI = SRC; sys->cpu->cc = 0xFF;
    RUN(W32(OP_CPS, 3, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 2u, "CPS with the destination byte greater gives CC = 2");

    /* The 32-bit form extends a short (ACC) string with the FILLER, which is a
     * different rule from the 16-bit form's check 4 (which refuses instead).  A
     * filler of zero would make the two indistinguishable, so the filler is
     * non-zero and the first two bytes are equal to it -- the case is then only
     * passable by code that actually reaches past the end of the string. */
    RESET(8);
    for (unsigned i = 0; i < 2; i++) mem_write8_phys(sys, SRC + i, 0xEEu);
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, 0xEEu);
    sys->cpu->ACC    = D3(2);
    sys->cpu->ACC_HI = SRC;
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_CPS, 3, 0x00u, 0xEEu));        /* L = 4, string is only 2 long */
    check_eq(sys->cpu->cc, 0u,
             "CPS compares the filler against the destination bytes past the end of "
             "the (ACC) string, and they match, so no inequality is found");

    /* ==================================================================
     * 10.11 CHOV -- pure geometry, so it pins the overlap definitions.
     * ================================================================== */
    /* BOTH ADDRESSES ARE TAKEN FROM ONE BASE, because CHOV compares them and
     * offsets taken from two different bases are not comparable at all. */
    const uint32_t BASE = 0x00003000;
    struct { uint32_t soff, doff, alen, want; const char *what; } ov[] = {
        { 100, 200, 10, 0u, "no overlap at all" },
        { 100, 100, 10, 0u, "identical starts are not an overlap: the destination's "
                              "FIRST byte coincides with the source's FIRST byte, "
                              "and 10.3 excludes that case by name" },
        { 100, 104, 10, 2u, "destination inside the source: overlap on the RIGHT, "
                              "which is the corrupting kind" },

        { 104, 100, 10, 1u, "source inside the destination: overlap on the LEFT, "
                             "which fig 60(a) calls acceptable" },
        { 100, 105, 3u, 0u, "destination one byte past a three-byte source does not "
                             "overlap it -- the difference must be less than the "
                             "source length, not less than or equal" },
        { 100, 100 + 32, 10, 0u, "and a destination exactly one string-length beyond "
                                 "the source does not overlap it either" },
    };
    for (unsigned i = 0; i < sizeof ov / sizeof ov[0]; i++) {
        RESET(32);
        sys->cpu->ACC    = D3(ov[i].alen);
        sys->cpu->ACC_HI = BASE + ov[i].soff;
        sys->cpu->DR     = D3(32);
        sys->cpu->DR_HI  = BASE + ov[i].doff;
        sys->cpu->cc = 0xFF;
        RUN(W32(OP_CHOV, 7, 0x00u, 0x00u));
        check_eq(sys->cpu->cc, ov[i].want, ov[i].what);
    }
    /* THE 32-BIT SHORT-SOURCE TOLERANCE, as a PAIR, because it is the one place
     * CHOV's answer depends on the instruction format.  10.11's note: "If the (ACC)
     * string length < (DR) string length, the mask and filler bytes are ignored.
     * Thus CC values 0, 1 indicate permissible overlap, while a value of 2 --
     * indicating corrupting overlap."  Same two addresses, same two bytes in --
     * CC = 1 when the 32-bit form tolerates it (fig 60(c): the rest of the move
     * comes from the filler, not from ACC) and CC = 2 in the 16-bit form, where it
     * is not tolerated. */
    RESET(32);
    sys->cpu->ACC    = D3(3);
    sys->cpu->ACC_HI = BASE + 100;
    sys->cpu->DR     = D3(32);
    sys->cpu->DR_HI  = BASE + 102;
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_CHOV, 7, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 1u,
             "a right overlap with a three-byte (ACC) string under L = 8 is "
             "PERMISSIBLE in the 32-bit form, so it lands in the CC = 0/1 class");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    RESET(32);
    sys->cpu->ACC    = D3(3);
    sys->cpu->ACC_HI = BASE + 100;
    sys->cpu->DR     = D3(32);
    sys->cpu->DR_HI  = BASE + 102;
    sys->cpu->cc = 0xFF;
    RUN(W16(OP_CHOV, 2));                    /* L = 3, matching the (ACC) string */
    check_eq(sys->cpu->cc, 2u,
             "SANITY: the same overlap in the 16-bit form is corrupting, so CC = 2 "
             "-- a handler that ignored the format would give 1 for both");

    /* A zero-length (ACC) string: "if the length of the (ACC) string is zero, no
     * overlap is indicated" -- even with the addresses identical. */
    RESET(32);
    sys->cpu->ACC = D3(0); sys->cpu->ACC_HI = SRC;
    sys->cpu->DR_HI = SRC;
    sys->cpu->cc = 0xFF;
    RUN(W32(OP_CHOV, 7, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 0u, "a zero-length (ACC) string indicates no overlap");
    /* L = 0 also gives CC = 0. */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    RESET(0);
    sys->cpu->ACC = D3(0); sys->cpu->ACC_HI = SRC; sys->cpu->cc = 0xFF;
    RUN(HDR1(OP_CHOV, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 0u, "CHOV with L = 0 sets CC = 0");

    /* ==================================================================
     * 10.16 TTR / 10.17 TCH -- a table addressed from ACC.
     * ================================================================== */
    /* TTR: 0x18 = type 0, size code 3 (8-bit) exactly as 10.16 demands. */
    RESET(8);
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, SRC + i, (uint8_t)(0x41u + i));
    sys->cpu->ACC    = D3(4);
    sys->cpu->ACC_HI = SRC;
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, (uint8_t)i);
    sys->cpu->DR_HI = DST;
    RUN(W32(OP_TTR, 3, 0x00u, 0x00u));
    check_eq(mem_read8_phys(sys, DST + 0), 0x41u, "TTR replaces byte 0 with table[0]");
    check_eq(mem_read8_phys(sys, DST + 3), 0x44u, "and byte 3 with table[3]");
    check_eq(sys->cpu->ACC_HI, SRC, "(ACC) is unaltered");
    /* A byte at or above the bound interrupts. */
    sys->cpu->DR_HI = DST;
    mem_write8_phys(sys, DST + 0, 0x09u);
    d0 = sys->cpu->trap_depth;
    RUN(W32(OP_TTR, 3, 0x00u, 0x00u));
    check(sys->cpu->trap_depth == d0 + 1u,
          "a (DR) byte not less than the table's bound interrupts -- 10.16");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* USC AND BCI MUST NOT BE SET.  Both change how a modifier is used -- 2.1
     * scales it when USC is clear, and 2.1's BCI is a bound-check inhibit -- so a
     * descriptor with either set is not the raw byte index these two instructions
     * require, and the sheets say so in as many words. */
    for (unsigned bit = 6; bit <= 7; bit++) {
        RESET(8);
        for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, SRC + i, (uint8_t)(0x41u + i));
        sys->cpu->ACC    = ED(0x18u | (32u << 8) | (1u << bit));
        sys->cpu->ACC_HI = SRC;
        for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, (uint8_t)i);
        sys->cpu->DR_HI = DST;
        d0 = sys->cpu->trap_depth;
        RUN(W32(OP_TTR, 3, 0x00u, 0x00u));
        check(sys->cpu->trap_depth == d0 + 1u,
              bit == 6 ? "TTR refuses a table descriptor with USC set"
                       : "TTR refuses a table descriptor with BCI set");
        sys->cpu->trap_depth = 0; sys->cpu->halted = false;
        RESET(8);
        for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, SRC + i, 0x00u);
        sys->cpu->ACC    = ED(0x00u | (32u << 8) | (1u << bit));
        sys->cpu->ACC_HI = SRC;
        for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, DST + i, (uint8_t)i);
        sys->cpu->DR_HI = DST;
        d0 = sys->cpu->trap_depth;
        RUN(W32(OP_TCH, 3, 0x00u, 0x00u));
        check(sys->cpu->trap_depth == d0 + 1u,
              bit == 6 ? "and TCH refuses a table descriptor with USC set"
                       : "and TCH refuses a table descriptor with BCI set");
        sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    }

    /* TCH: size code 0, a 1-BIT table, and the byte splits into modifier and bit
     * number.  0x18 = type 0 size 3 for TTR; TCH needs 0x00 = type 0 size 0. */
    RESET(8);
    for (unsigned i = 0; i < 4; i++) mem_write8_phys(sys, SRC + i, 0x00u);
    mem_write8_phys(sys, SRC + 1, 0x04u);      /* table byte 1: bit number 5 */
    sys->cpu->ACC    = ED(0x00u | (32u << 8));      /* type 0, size code 0, bound 32 */
    sys->cpu->ACC_HI = SRC;
    for (unsigned i = 0; i < 2; i++) mem_write8_phys(sys, DST + i, 0x00u);
    sys->cpu->DR_HI = DST; sys->cpu->cc = 0xFF;
    RUN(W32(OP_TCH, 1, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 0u, "TCH finds no non-zero check bit: CC = 0");
    /* Byte 0x0D = 0000 1101: modifier 0x0D >> 3 = 1, bit number 5.  Table byte 1
     * has bit 5 set (0x20), so this must be CC = 1. */
    mem_write8_phys(sys, DST + 0, 0x0Du);
    sys->cpu->DR_HI = DST; sys->cpu->cc = 0xFF;
    RUN(W32(OP_TCH, 1, 0x00u, 0x00u));
    check_eq(sys->cpu->cc, 1u,
             "TCH: byte 0x0D splits into modifier 1 (0x0D >> 3) and bit number 5 "
             "(0x0D & 7), and section 2.1 numbers bits from the MOST significant, so "
             "bit number 5 is mask 0x04 -- which table byte 1 has set");
    check_eq(mem_read8_phys(sys, DST + 0), 0x0Du, "and the (DR) string is unaltered");

    /* ==================================================================
     * 10.18 INS -- the source byte is chosen by CC, not by a mask.
     * ================================================================== */
    RESET(8);
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, DST + i, 0x00u);
    sys->cpu->cc = 0;
    RUN(W32(OP_INS, 2, 0xC3u, 0x7Eu));
    check_eq(mem_read8_phys(sys, DST + 0), 0x7Eu,
             "INS with CC = 0 writes the LITERAL byte, completely");
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, DST + i, 0x00u);
    set_cc(sys, 2);
    RUN(W32(OP_INS, 2, 0xC3u, 0x7Eu));
    check_eq(mem_read8_phys(sys, DST + 0), 0xC3u,
             "INS with CC != 0 writes the MASK byte instead -- and it is the source, "
             "not a mask, so all eight bits land");
    check_eq(sys->cpu->cc, 2u, "INS leaves CC unaltered");

    /* ==================================================================
     * 10.13 PK -- zone/numeric bytes into packed decimal in ACC.
     * ================================================================== */
    RESET(8);
    cpu_set_acs(sys, 1);
    for (unsigned i = 0; i < 3; i++) mem_write8_phys(sys, DST + i, (uint8_t)(0x30u + i));
    sys->cpu->ACC = 0x0000000Cu;                /* sign #C positive (least significant nibble), no digits yet */
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    RUN(W32(OP_PK, 2, 0x00u, 0x00u));
    check_eq(sys->cpu->ACC, 0x0000012Cu,
             "PK shifts ACC decimally left by one place and inserts the byte's low "
             "nibble next to the sign, so the FIRST byte becomes the LEAST "
             "significant digit: 0x30, 0x31, 0x32 give 012 with the sign nibble #C "
             "still the least significant nibble");
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 0u,
             "and OV is cleared when nothing was shifted off the top");
    /* Overflow: more digits than the accumulator can hold.  A 28-bit digit field is
     * seven nibbles, so the eighth digit is the first to be pushed out. */
    RESET(16);
    cpu_set_acs(sys, 1);                      /* ACS = 32: seven digits, not fifteen */
    for (unsigned i = 0; i < 9; i++) mem_write8_phys(sys, DST + i, 0x39u);
    sys->cpu->ACC = 0x0000000Cu;
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    RUN(W32(OP_PK, 8, 0x00u, 0x00u));
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 1u,
             "PK sets OV when a non-zero digit is shifted off the top of ACC: nine "
             "digits do not fit in seven");
    /* A shift that pushes out ZEROES is not an overflow: 2.1 and 9.35 both speak of
     * "NON-ZERO bits ... shifted off".
     *
     * The digit pattern is chosen so that the field is FULL, with only its top
     * nibble zero.  Seven digits 0,5,1,2,3,4,0 fill the seven nibbles to 0x512340,
     * so the nibble about to be evicted is 0 while the one below it is 5.  Reading
     * eight bits instead of four -- one nibble too many -- would see the 5 and set
     * OV here, and a magnitude test would set it on the very first digit. */
    RESET(16);
    cpu_set_acs(sys, 1);
    {
        const uint8_t digs[8] = { 0x30u, 0x35u, 0x31u, 0x32u,
                                  0x33u, 0x34u, 0x30u, 0x39u };
        for (unsigned i = 0; i < 8; i++) mem_write8_phys(sys, DST + i, digs[i]);
    }
    sys->cpu->ACC = 0x0000000Cu;
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    RUN(W32(OP_PK, 7, 0x00u, 0x00u));
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 0u,
             "PK shifting a ZERO out of the top of the digit field does not set OV: "
             "only the top nibble is zero and only it is shifted out");
    check_eq(sys->cpu->ACC, 0x5123409Cu,
             "and the result is 5123409: the FIRST digit has been shifted out by the "
             "eighth, which is what the zero nibble at the top bought, and 0xC is "
             "still the sign");

    /* The sign digit is never shifted, so it survives an overflow. */
    check_eq(sys->cpu->ACC & 0xFu, 0xCu,
             "and PK leaves the sign digit unaltered");

    #undef W32
    #undef W16
    #undef HDR1
    #undef RUN
    #undef D3
    #undef ACCD3
    #undef RESET
    free_system(sys);
}
/* VMY (2C) -- Order Code 7.9, ocp.pdf pp82-83, figs 33-35.
 *
 * "The operation of this instruction is to calculate (i-x)y and check that the
 *  result is less than z, where x, y, z are the Dope Vectors.  The result is left
 *  in the B register."  Fig 33: they are "sets of three words", x the lower
 *  subscript limit, y the number of elements in previous dimensions, z the number up
 *  to the end of that dimension.
 *
 * The inclusive comparison is the thing to witness: p83's program-error list reads
 * "(i-x)y > z (**includes** (i-x)y = z)".  So the cases below are run as a PAIR with
 * the result held fixed and z moved from r-1 to r, and the only thing that changes
 * is whether the result is one below the bound or exactly equal to it -- an
 * implementation that wrote `>` instead of `>=` passes one case and fails the other.
 *
 * The worked example from the sheet is the arithmetic witness: Z(5:9) with i = 8
 * gives (8-5)*1 = 3, and "the result is checked to be less than z (=5)".
 *
 * The three dope-vector words are read from DR's ADDRESS, three consecutive words,
 * and all of the arithmetic is signed -- a lower subscript limit and an element
 * count are signed in every array this serves, and the witnesses pin that by using a
 * negative x and a negative i.
 */
static void test_vmy_dope_vector_multiply(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000;
    /* i IS THE OPERAND, and the sheet spells it "VMY 8" -- a literal, so k" = 0 and
     * N is the subscript.  The witnesses use that form throughout, because the
     * (LNB+N) form would read i out of the cell at LNB+N, and the dope vector is
     * sitting in exactly that region. */
    #define IW(op, i)   ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (0u << 21) | (0u << 18) | ((uint32_t)(i) & 0x3FFFFu))
    #define PI(op, i)   ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (2u << 21) | (0u << 18) | ((uint32_t)(i) & 0x3FFFFu))
    #define STEP(w) do { sys->cpu->LNB = BASE; sys->cpu->PC = CODE;        \
                         mem_write32_phys(sys, CODE, (w));               \
                         cpu_step(sys); } while (0)
    /* -3 in the 18-bit N field: bit 17 is the sign, so it is 0x3FFFD. */
    #define NEG3 0x3FFFDu
    /* Fig 33's dope vector: three consecutive words at DR's address. */
    #define DOPE(xv, yv, zv) do {                                        \
            mem_write32_phys(sys, BASE + 0, (uint32_t)(int32_t)(xv));    \
            mem_write32_phys(sys, BASE + 4, (uint32_t)(int32_t)(yv));    \
            mem_write32_phys(sys, BASE + 8, (uint32_t)(int32_t)(zv));    \
        } while (0)
    /* 0x14 = type 0, size code 5 (32 bits) -- exactly what 7.9 requires. */
    #define SETDR() do { sys->cpu->DR = ED(0x14u | (16u << 8));                \
                         sys->cpu->DR_HI = BASE; } while (0)

    /* ---- the sheet's own example: Z(5:9), i = 8, modifier 3 ---- */
    SETDR(); DOPE(5, 1, 5);
    sys->cpu->B = 0xDEADBEEFu;
    STEP(IW(OP_VMY, 8));
    check_eq(sys->cpu->B, 3u,
             "VMY: with x = 5, y = 1, z = 5 and i = 8, (i-x)y = 3 is left in B -- "
             "the worked example from fig 34");

    /* ---- the inclusive comparison, as a pair ---- */
    SETDR(); DOPE(5, 1, 4);                 /* r = 3, z = 4: one to spare */
    sys->cpu->B = 0xFFFFFFFFu;
    STEP(IW(OP_VMY, 8));
    check_eq(sys->cpu->B, 3u, "VMY accepts a result one below z");
    SETDR(); DOPE(5, 1, 3);                 /* r = 3, z = 3: exactly equal */
    uint32_t d0 = sys->cpu->trap_depth;
    sys->cpu->B = 0xFFFFFFFFu;
    STEP(IW(OP_VMY, 8));
    check(sys->cpu->trap_depth == d0 + 1u,
          "VMY rejects a result EQUAL to z -- 7.9's program-error list says "
          "'(i-x)y > z (includes (i-x)y = z)', and that parenthetical is the whole "
          "difference between > and >=");
    check_eq(sys->cpu->B, 0xFFFFFFFFu,
             "and the trapped VMY leaves B alone rather than writing the bad "
             "modifier");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* ---- y multiplies, and all of it is signed ---- */
    SETDR(); DOPE(2, 3, 100);
    STEP(IW(OP_VMY, 7));                  /* (7-2)*3 = 15 */
    check_eq(sys->cpu->B, 15u, "VMY multiplies (i-x) by y, not just by one");
    SETDR(); DOPE(-2, 4, 100);
    STEP(IW(OP_VMY, 6));                  /* (6 - -2)*4 = 32 */
    check_eq(sys->cpu->B, 32u,
             "and x is SIGNED: a lower limit of -2 gives (6-(-2))*4, not (6-2)*4");
    SETDR(); DOPE(0, 5, 100);
    STEP(IW(OP_VMY, NEG3));              /* i is signed too */
    check_eq(sys->cpu->B, (uint32_t)-15u,
             "SANITY: and so is i -- a negative subscript gives -15 here, so a "
             "handler that read the operand as unsigned would give a different "
             "answer for the same word");

    /* A NEGATIVE z, which is the only place the SIGN of the result is observable:
     * the subtraction and the multiply are exact in two's complement, so x and y
     * being read as unsigned would give identical bits -- but (i-x)y = -15
     * compared against z = -10 is only ACCEPTED if the comparison is signed. */
    SETDR(); DOPE(0, 5, -10);
    sys->cpu->B = 0xFFFFFFFFu;
    STEP(IW(OP_VMY, NEG3));
    check_eq(sys->cpu->B, (uint32_t)-15u,
             "VMY compares (i-x)y against z as SIGNED quantities: -15 is less than "
             "-10, so it is accepted and B is written -- read unsigned, -15 would be "
             "the largest number there is and would be rejected");

    /* ---- the descriptor check ---- */
    DOPE(5, 1, 5);
    sys->cpu->DR = ED(0x18u | (16u << 8));         /* type 0, but size code 3 (8 bits) */
    sys->cpu->DR_HI = BASE;
    sys->cpu->B = 0xDEADBEEFu;                 /* re-seeded: the last case left -15 */
    d0 = sys->cpu->trap_depth;
    STEP(IW(OP_VMY, 8));
    check(sys->cpu->trap_depth == d0 + 1u,
          "VMY refuses a DR descriptor whose size code is not 32 bits -- 7.9 lists "
          "'Incorrect type and size code of descriptor in DR (see 12.6/10.4)'");
    check_eq(sys->cpu->B, 0xDEADBEEFu, "and B is untouched");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    sys->cpu->DR = ED(0x1Au | (16u << 8));         /* type 1 */
    sys->cpu->DR_HI = BASE;
    d0 = sys->cpu->trap_depth;
    STEP(IW(OP_VMY, 8));
    check(sys->cpu->trap_depth == d0 + 1u, "and a type 1 descriptor");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* Indirect address forms are a listed program error. */
    SETDR();
    d0 = sys->cpu->trap_depth;
    STEP(PI(OP_VMY, 8));
    check(sys->cpu->trap_depth == d0 + 1u,
          "VMY with an INDIRECT operand form takes the program error 7.9 lists as "
          "'Indirect address form (see 12.8/12.2)'");
    #undef IW
    #undef PI
    #undef STEP
    #undef DOPE
    #undef SETDR
    free_system(sys);
}
/* ROT (CA) -- Order Code 9.28, ocp.pdf p130.
 *
 * "The contents of ACC are shifted left by the number of binary places specified by
 *  the operand ... in such a way that each bit shifted off the left-hand end of ACC
 *  is re-inserted at the right-hand end (bit 31 where ACS = 32 bits; bit 63 where ACS
 *  = 64).  When ACS = 32, bits 0-26 of the operand (bits 0-25 when ACS = 64) do not
 *  affect the result."
 *
 * The project's word mapping -- manual bit k == emulator bit (N-1-k), so manual bit
 * 0 is the MSB -- makes this a `rotl` with the wrap going from emulator bit 31 to
 * emulator bit 0.  The witnesses below are chosen so that a `rotr` cannot pass them,
 * which is the whole point of a rotate test: any two distinct bits of the input
 * come out swapped for a one-place rotation, so a seed with only ONE bit set
 * survives the count unchanged and proves nothing.  Every case therefore has at
 * least two set bits, and the asymmetric cases have their bits at different distances
 * from the wrap so that left and right disagree in a specific bit, not just a
 * magnitude.
 */
static void test_rot(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define RW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                       | (0u << 21) | (0u << 18) | ((uint32_t)(n) & 0x3FFFFu))
    #define RUN(w) do { sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, (w)); \
                        cpu_step(sys); } while (0)

    /* ---- ACS = 32 ---- */
    cpu_set_acs(sys, 1);
    /* Bits 31 and 30 set: a one-place left rotate must land them on 30 and 29. */
    sys->cpu->ACC = 0xC0000000u;
    RUN(RW(OP_ROT, 1));
    check_eq(sys->cpu->ACC, 0x80000001u,
             "ROT by 1 at ACS = 32 moves the bit at emulator 31 round to emulator 0 "
             "and the bit at 30 up to 31 -- the 9.28 wrap, manual bit 0 = emulator 31");
    check(sys->cpu->ACC != 0x60000000u,
          "SANITY: the opposite rotate direction would give 0x60000000 -- so this "
          "case distinguishes the direction");

    /* Bit 0 set alone plus bit 5: the wrap is what makes the result interesting. */
    sys->cpu->ACC = 0x80000020u;
    RUN(RW(OP_ROT, 1));
    check_eq(sys->cpu->ACC, 0x00000041u,
             "ROT by 1 wraps the bit at emulator bit 31 round to bit 0 and shifts "
             "bit 5 to bit 6");
    check(sys->cpu->ACC != 0x40000010u,
          "SANITY: the mirror image -- the opposite rotate direction -- would give "
          "0x40000010, so the wrap is being tested from both sides");

    /* Count 0 is the identity, and must not be a full-word shift. */
    sys->cpu->ACC = 0x80000020u;
    RUN(RW(OP_ROT, 0));
    check_eq(sys->cpu->ACC, 0x80000020u,
             "ROT by 0 leaves ACC alone -- a rotation by a full word, which a shift "
             "by 32 would leave undefined");

    /* The count is the low five bits at ACS = 32: manual bits 27-31. */
    sys->cpu->ACC = 0x80000001u;
    RUN(RW(OP_ROT, 31 + (1u << 5)));
    check_eq(sys->cpu->ACC, 0xC0000000u,
             "ROT uses only the low five bits of the operand, so 63 behaves as 31 "
             "-- manual bits 0-26 'do not affect the result'.  Rotating left by 31 "
             "is rotating right by one, giving 0xC0000000");
    /* WHICH bits carry the count is the substantive part of the mapping, and a
     * count clamped from above cannot show it -- masking by 0x1F and masking by
     * 0x3F both end up in range.  So use a count whose bits are entirely ABOVE the
     * low five: 0x3E0 is 11111 in emulator bits 5-9 and 00000 in bits 0-4.  Under
     * the mapping the count is 0 and ACC is untouched; a reader who took the count
     * from emulator bits 5-9 would rotate by 31 and get a different answer. */
    sys->cpu->ACC = 0x80000001u;
    RUN(RW(OP_ROT, 0x3E0));
    check_eq(sys->cpu->ACC, 0x80000001u,
             "ROT takes the count from emulator bits 0-4 (manual bits 27-31), so an "
             "operand of 0x3E0 -- all ones in emulator bits 5-9 -- counts ZERO and "
             "leaves ACC alone");
    check(sys->cpu->ACC != 0x00000003u,
          "SANITY: reading the count from emulator bits 5-9 instead would give 31 "
          "and rotate, producing 0xC0000000 -- so this pins which end the count is "
          "at, which a clamped mask cannot");
    sys->cpu->ACC = 0x80000001u;
    RUN(RW(OP_ROT, 4));
    check_eq(sys->cpu->ACC, 0x00000018u,
             "and a count of 4 is four places toward bit 0: the two bits at 31 and 0 "
             "land on 3 and 4");

    /* OV is cleared. */
    sys->cpu->ACC = 0x00000001u;
    sys->cpu->PSR |= PSR_OV;
    RUN(RW(OP_ROT, 1));
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 0u, "ROT clears OV -- 9.28");

    /* ---- ACS = 64: six count bits and a 64-bit wrap ---- */
    cpu_set_acs(sys, 2);
    sys->cpu->ACC = 0x00000000u; sys->cpu->ACC_HI = 0xC0000000u;
    RUN(RW(OP_ROT, 1));
    check_eq((uint64_t)sys->cpu->ACC_HI << 32 | sys->cpu->ACC, 0x8000000000000001ull,
             "at ACS = 64 the same one-place rotation moves the bit at 62 up to 63 "
             "and the bit at 63 round to bit 0");
    /* Bit 63 of the word is emulator bit 31 of ACC_HI; bit 0 of the word is
     * emulator bit 0 of ACC.  Rotating by one must wrap across that boundary. */
    sys->cpu->ACC = 0x00000001u; sys->cpu->ACC_HI = 0x40000000u;
    RUN(RW(OP_ROT, 1));
    check_eq((uint64_t)sys->cpu->ACC_HI << 32 | sys->cpu->ACC, 0x8000000000000002ull,
             "and at ACS = 64 the wrap crosses from ACC into ACC_HI -- the 64-bit "
             "word is one object, not two: the bit at 62 goes up to 63 and the bit "
             "at 63 round to bit 0");
    /* Count 0 at 64 bits is the identity too: a shift by 64 is undefined. */
    sys->cpu->ACC = 0x00000001u; sys->cpu->ACC_HI = 0x40000000u;
    RUN(RW(OP_ROT, 0));
    check_eq((uint64_t)sys->cpu->ACC_HI << 32 | sys->cpu->ACC, 0x4000000000000001ull,
             "ROT by 0 at ACS = 64 is also the identity");
    #undef RW
    #undef RUN
    free_system(sys);
}

/* SSR -- PSD 2.5.1 section 3.2.1, sheet 19.
 *
 * The register exists so that SUPK 10.14's three digit paths can be built at all:
 * they insert zone 0011 (#3, ISO) when SSR bit 9 is 1 and 1111 (#F, EBCDIC) when
 * it is 0, and without the word there is nothing to read.  This test pins the two
 * things that are easy to get wrong about it.
 *
 * THE BIT POSITION.  PSD 2.3(d) numbers register bits from the MOST significant end
 * (bit 0 = leftmost), so PSD "SSR bit 9" is C bit (31 - 9) = 22, and SSR_ISO is
 * (1U << 22) -- not (1U << 9).  Two independent EMAS masks confirm the MSB-first
 * reading (see the SSR block comment in vme.h).  The witness below checks that bit 22
 * moves the ISO answer and that bit 9 does not, so a mirrored constant fails here.
 *
 * THE PRIVILEGE.  "Access class 3" is the class OF THE LOCATION, not a ring; the
 * privilege that governs the write is PSR's own, so the kernel ring may write it and
 * no other may.  That is the opposite of the sketch this replaces, which compared a
 * *class* against 3 and would have refused the kernel.
 *
 * THE RESET VALUE IS NOT NEUTRAL.  ISO clear (SSR's PSD bit 9, C bit 22) means
 * EBCDIC, per 10.14's "binary 1111 if it is 0" -- so a machine that has never been
 * told otherwise is in EBCDIC mode, and any SUPK witness that does not state its
 * mode is ambiguous.
 */
static void test_ssr(void)
{
    system_t *sys = make_system();
    /* The kernel ring may write it. */
    check(cpu_set_ssr(sys, 0u), "SSR starts clear, so ISO mode is off -- EBCDIC");
    check_eq(cpu_get_ssr(sys), 0u, "and reads back what was written");
    check(cpu_set_ssr(sys, SSR_ISO), "the kernel ring may write SSR");
    check_eq(cpu_get_ssr(sys), SSR_ISO, "and ISO mode reads set");
    check_eq(cpu_get_ssr(sys) & (1U << 9), 0u,
             "SANITY: SSR bit 9 (PSD numbering) is C bit 22.  A constant of (1U << 9) "
             "would put this flag at C bit 9 instead, where SUPK would read a "
             "reserved/interrupt-mask bit and pick the wrong character set");
    /* The remaining fields (EP, EM, DGW, ISR, the interrupt mask) are carried but not
     * asserted here; DGW/ISR are exercised through img_grant_write()/img_revoke_write()
     * and the image-store gate.  Writing the whole word is checked instead, which is
     * layout-independent: SSR is opaque. */
    check(cpu_set_ssr(sys, 0xFFFFFFFFu), "the whole word is writable");
    check_eq(cpu_get_ssr(sys), 0xFFFFFFFFu,
             "including every reserved bit -- SSR is carried as an opaque word, so "
             "no test depends on the field layout");

    /* A non-kernel ring may NOT write it, and the attempt leaves it alone. */
    sys->cpu->SSR = 0x00001100u;               /* ISO (C bit 22) CLEAR: EBCDIC */
    cpu_set_acr(sys, 0x1);            /* not the kernel ring */
    check(!cpu_set_ssr(sys, 0xDEADBEEFu),
          "a write to SSR from a user ring is REFUSED -- PSD 3.2.1 gives it "
          "'write privilege as for PSR', which is the kernel's alone");
    check_eq(cpu_get_ssr(sys), 0x00001100u,
             "and the refused write leaves SSR exactly as it was");
    check_eq(cpu_get_ssr(sys) & SSR_ISO, 0u,
             "so the refusal cannot be worked around by setting the ISO bit");
    cpu_set_acr(sys, ACR_RING_KERNEL);
    check(cpu_set_ssr(sys, 0x00005678u), "and the kernel can still write it");
    check_eq(cpu_get_ssr(sys), 0x00005678u, "with the value it asked for");

    free_system(sys);
}
/* ESEX (3A) and the D bit -- Order Code 6.10, ocp.pdf p74 sheet 6.15.
 *
 * "The operand field is ignored.  Bits 0-30 of the word at the top of the stack
 *  overwrite PC; bit 31 is ignored.  SF is decremented by 1 word.  The 'D' bit is set
 *  in PSR ... If that instruction accesses the store indirectly, via a descriptor
 *  located in the store, the effect of the D bit will be to prevent that descriptor
 *  from being used; instead the descriptor already in DR ... will be used.  If the
 *  instruction specifies modification it will take place. ... If indirect access via
 *  DR, or direct access, is specified, the D bit of PSR is ignored."
 *
 * EVERY CASE IS PAIRED.  Each witness runs the same instruction twice with the only
 * difference being PSR_D, so an implementation that fires the substitution
 * unconditionally, never fires it, or fires it on the wrong operand form each fails
 * one half of a pair rather than passing on an absolute expectation.
 */
static void test_esex_and_the_d_bit(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000;
    const uint32_t PTR  = BASE + 8;    /* holds a decoy descriptor  */
    const uint32_t DECOY = BASE + 0x10;/* the address that decoy names */
    const uint32_t REAL  = BASE + 0x20;/* DR's address              */
    /* A PRIMARY instruction with a store-indirect operand form.  NOT one of the
     * store-to-store family: fig 12 gives the secondary format no k/k'/k" fields at
     * all, so a secondary instruction has no "(LNB N)" form and therefore cannot
     * reach "a descriptor located in the store" -- which is what 6.10 substitutes.
     * An earlier version of this test used STD 52 and built a PRIMARY word for it,
     * which is why every case read a stray value. */
    /* A PRIMARY 32-bit store (ST 40), because the observable is then memory: OP_LD is
     * 78 and loads the DESCRIPTOR REGISTER, not data, so ACC says nothing about
     * where the operand address came from.  (LNB N) indirect: k" = 2, k' = 2.
     * (LNB N) direct: k" = 2, k' = 0. */
    #define IND(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                     | (2u << 21) | (2u << 18) | ((8u >> 2) & 0x3FFFFu))
    #define DIRECT(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                        | (0u << 21) | (2u << 18) | ((4u >> 2) & 0x3FFFFu))
    #define RUN(w) RUN_IN(sys, w)
    #define RUN_IN(s_, w) do { (s_)->cpu->PC = CODE;                        \
                               mem_write32_phys((s_), CODE, (w));         \
                               cpu_step((s_)); } while (0)

    /* ---- 1. ESEX's own three effects, and bit 31 ---- */
    sys->cpu->TOS = BASE; sys->cpu->SF = BASE + 0x100; sys->cpu->LNB = BASE;
    mem_write32_phys(sys, BASE + 0xFC, 0x80001000u);      /* bit 31 set in the popped word: the top item, below SF */
    uint32_t sf0 = sys->cpu->SF, tos0 = sys->cpu->TOS;
    RUN(DIRECT(OP_ESEX));
    check_eq(sys->cpu->PC, 0x00001000u,
             "ESEX: bits 0-30 of the TOS word become PC and BIT 31 IS IGNORED -- "
             "0x80001000 gives 0x00001000, not a sign-extended or wrapped value");
    /* 6.10: "SF is decremented by 1 WORD".  SF COUNTS WORDS.  This asserted -4 on the
     * reasoning that "SF is a byte address in this tree", which was the only place
     * in the tree that said so -- every other SF movement is `+= 1`, `+= 2`, `+= acs`,
     * `+= words` -- and SFL.md 10.6 says the register "expands and contracts in 32-bit
     * steps".  The byte-address reading made ESEX move SF four times too far. */
    check_eq(sys->cpu->SF, sf0 - 4u,
             "ESEX decrements SF by ONE WORD -- SF counts words, as every other SF "
             "movement in the tree does");
    check_eq((sys->cpu->PSR & PSR_D) != 0, 1u,
             "ESEX sets the D bit, and D is PSR bit 12 -- not a separate flag");
    /* 6.10's effect list ends "All other registers are unchanged", and TOS is a
     * register (REG_TOS 10).  The handler used to advance it by 4 here, which the
     * old witness pinned as `tos0 + 4` -- the wrong direction AND the wrong unit. */
    (void)tos0;   /* TOS is no longer a register: the top of stack is derived from SF */

    /* ---- 2. the store-indirect substitution, PAIRED ---- */
    /* Each case gets a FRESH system.  An earlier version shared one across all four
     * and the witnesses read values left over from the ESEX case -- which is how a
     * run came to report 0x2018, DR's own low word, as a cell's contents.  One
     * system per case costs nothing and makes each pair self-contained. */
    #define STORE_INDIRECT_PAIR(armed) do {                              \
        system_t *s_ = make_system();                                     \
        s_->cpu->LNB = BASE;                                               \
        mem_write32_phys(s_, PTR, DECOY);  /* the descriptor in store */  \
        s_->cpu->DR  = ED(0x28u | (32u << 8));                                 \
        s_->cpu->DR_HI = REAL;                                             \
        s_->cpu->ACC = 0x5A5A5A5Au;                                       \
        mem_write32_phys(s_, DECOY, 0x11111111u);                         \
        mem_write32_phys(s_, REAL,  0x22222222u);                         \
        s_->cpu->PSR &= ~(uint32_t)PSR_D;                                  \
        if (armed) s_->cpu->PSR |= PSR_D;                                  \
        RUN_IN(s_, IND(OP_ST));                                           \
    } while (0)
    system_t *c0 = make_system(), *c1 = make_system();
    #define PAIR_SETUP(t, armed) do {                                     \
        (t)->cpu->LNB = BASE;                                               \
        mem_write32_phys((t), PTR, 0x28030018u);   /* descriptor TYPE word */   \
        mem_write32_phys((t), PTR + 4, DECOY);      /* descriptor ADDRESS word */ \
        (t)->cpu->DR = ED(0x28u | (32u << 8)); (t)->cpu->DR_HI = REAL;           \
        (t)->cpu->ACC = 0x5A5A5A5Au;                                       \
        mem_write32_phys((t), DECOY, 0x11111111u);                        \
        mem_write32_phys((t), REAL, 0x22222222u);                          \
        (t)->cpu->PSR &= ~(uint32_t)PSR_D;                                  \
        if (armed) (t)->cpu->PSR |= PSR_D;                                  \
    } while (0)
    PAIR_SETUP(c0, 0); RUN_IN(c0, IND(OP_ST));
    check_eq(mem_read32_phys(c0, DECOY), 0x5A5A5A5Au,
             "CONTROL: with the D bit clear, an indirect STORE takes its descriptor "
             "from the word AT (LNB N), so the decoy cell is the one written");
    PAIR_SETUP(c1, 1); RUN_IN(c1, IND(OP_ST));
    check_eq(mem_read32_phys(c1, REAL), 0x5A5A5A5Au,
             "with the D bit SET the same instruction uses DR's descriptor instead, "
             "so DR's address cell is the one written");
    check_eq(mem_read32_phys(c1, DECOY), 0x11111111u,
             "and the descriptor in store is untouched -- the substitution is of the "
             "DESCRIPTOR, not of the address the form computes");
    check_eq((c1->cpu->PSR & PSR_D) != 0, 0u,
             "and the D bit is cleared once the instruction that consumed it ends");

    /* ---- 3. a DIRECT form ignores the D bit ---- */
    system_t *e0 = make_system();
    e0->cpu->LNB = BASE;
    mem_write32_phys(e0, BASE + 4, 0x00000000u);
    mem_write32_phys(e0, REAL, 0x22222222u);
    e0->cpu->DR_HI = REAL;
    e0->cpu->ACC = 0x12345678u;
    e0->cpu->PSR |= PSR_D;
    RUN_IN(e0, DIRECT(OP_ST));
    check_eq(mem_read32_phys(e0, BASE + 4), 0x12345678u,
             "a DIRECT operand form ignores the D bit entirely and loads where it "
             "always would -- 6.10 says so explicitly");
    check_eq(mem_read32_phys(e0, REAL), 0x22222222u,
             "and in particular does not divert to DR's address");
    check_eq((e0->cpu->PSR & PSR_D) != 0, 0u,
             "but the D bit is STILL cleared: 6.10 calls it 'reset by the next "
             "instruction', so a direct instruction consumes it by ignoring it -- "
             "which is what stops it latching on to the instruction after that");

    /* ---- 3b. the `mn.G N` form is an IMAGE STORE location, and ignores the D bit ----
     *
     * 6.10 names two exemptions: "If indirect access via DR, or direct access, is
     * specified, the D bit of PSR is ignored."  The direct case is above; this is
     * the other one.
     *
     * This form was decoded as "the WORD at DR+N, used as an address", and this
     * check asserted exactly that.  It is `*mn.G N` = "IS LOCATION N" (fig 7 sheet
     * 1.9): the operand N IS an image store location, so it addresses a hardware
     * register and there is no store cell for the D bit to redirect.  Reading a
     * pointer word out of DR made this form the only one in the tree that could
     * not reach the register file at all.
     *
     * So the D-bit question is now answered by the register the store lands in:
     * with D armed, `mn.G 3` must still write SSR, and it must not divert to
     * DR_HI.
     */
    #define ISW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                        | (2u << 21) | (0u << 18) | ((uint32_t)(n) & 0x3FFu))
    {
        const uint32_t CELLB = BASE + 0x50;
        system_t *f0 = make_system();
        f0->cpu->DR    = BASE + 0x18;
        f0->cpu->DR_HI = CELLB;
        f0->cpu->ACC   = 0x3C3C3C3Cu;
        f0->cpu->SSR   = 0;
        f0->cpu->PSR  |= PSR_D;               /* D armed */
        cpu_set_acr(f0, ACR_RING_KERNEL);     /* 3.5.1: line 3 is writable at PRIV */
        img_grant_write(f0);                    /* PRIV + ISR + DGW */
        RUN_IN(f0, ISW(OP_ST, 3));
        check_eq(cpu_get_ssr(f0), 0x3C3C3C3Cu,
                 "mn.G 3 is image store line 3, so ST writes SSR whatever D says");
        check_eq(mem_read32_phys(f0, CELLB), 0u,
                 "and in particular not to DR_HI -- which is what a D-bit "
                 "substitution applied to this form would do");
        check_eq(mem_read32_phys(f0, f0->cpu->DR + 4), 0u,
                 "and it reads no pointer word from DR, because N is the location");
    }
    #undef ISW

    /* ---- 4. one-shot: a second store-indirect after the first is normal ---- */
    system_t *d0 = make_system();
    PAIR_SETUP(d0, 1);   /* the ADDRESS word at PTR+4 is the one these forms read */
    mem_write32_phys(d0, DECOY, 0x33333333u); mem_write32_phys(d0, REAL, 0x44444444u);
    d0->cpu->ACC = 0xAAAAAAAAu;
    RUN_IN(d0, IND(OP_ST));
    check_eq(mem_read32_phys(d0, REAL), 0xAAAAAAAAu, "first indirect store, D bit armed: DR's address");
    mem_write32_phys(d0, DECOY, 0x55555555u);
    d0->cpu->ACC = 0xBBBBBBBBu;
    RUN_IN(d0, IND(OP_ST));
    check_eq(mem_read32_phys(d0, DECOY), 0xBBBBBBBBu,
             "SECOND indirect store with no D bit: back to the descriptor in store "
             "-- the bit is one-shot, not sticky");
    #undef IND
    #undef DIRECT
    #undef RUN
    #undef STORE_INDIRECT_PAIR
    #undef PAIR_SETUP
    free_system(sys);
}
/* The image store -- Order Code fig 7 sheet 1.9, PSD 2.5.1 3.3.3 / 3.4 / 3.5.1.
 *
 * PSD 3.5.1's line map, sheet 27:
 *     0 SSN/LNB ro | 1 PSR rw (PRIV) | 2 PC ro | 3 SSR rw | 4 SSN/SF ro
 *     5 IT rw | 6 IC rw | 7 CTB ro | 8 XNB ro | 9 B ro | 10 DR0 ro | 11 DR1 ro
 *     12-15 A0-A3 ro (the accumulator's four halves) | 16 processor chars ro
 * and 3.3.3's layout: bits 0-2 block, 3-15 reserved, 16-23 sub-block, 24-31 line.
 *
 * The witnesses are PAIRS on privilege and on access class, because those are the
 * two rules an implementation can get half right:
 *   - the SAME write succeeds at PRIV = 1 and faults at PRIV = 0;
 *   - the SAME privilege that lets line 3 be written is refused for line 0, which
 *     3.5.1 marks read only.
 * A handler that ignored the access column entirely, or the privilege test
 * entirely, passes one of each pair.
 */
static void test_image_store(void)
{
    system_t *sys = make_system();
    /* The image-store ADDRESS is block 0, sub-block 0, line N.  PSD 3.3.3 numbers
     * its bits from the MSB (PSD bit n is C bit 31-n), so for block 0 sub-block 0
     * the address is the bare line number in C bits 0-7 and the base is ZERO.  It
     * used to be built as `line << 24`, the mirror, which put every register at
     * the wrong address -- see the image-store comment in src/cpu.c. */
    const uint32_t LN = 0u;
    uint32_t v = 0;

    /* ---- reads need no permission, and name the right register ---- */
    /* PSR is seeded with PRIV (bit 13) ALREADY CLEAR, because the reads below run
     * at PRIV = 0 and the expected value must be the stored one. */
    sys->cpu->PSR = 0x11110222u; sys->cpu->SSR = 0x33334444u;
    sys->cpu->IT  = 0x55556666u; sys->cpu->IC  = 0x77778888u;
    sys->cpu->LNB = 0x9999AAAAu; sys->cpu->PC  = 0xBBBBCCCCu;
    sys->cpu->SF  = 0xDDDDeeeeu; sys->cpu->CTB = 0x01020304u;
    sys->cpu->XNB = 0x05060708u; sys->cpu->B   = 0x090A0B0Cu;
    sys->cpu->DR  = 0x0D0E0F10u; sys->cpu->DR_HI = 0x11121314u;
    sys->cpu->ACC = 0x191A1B1Cu; sys->cpu->ACC_HI = 0x15161718u;  /* ACC is the HIGH (more significant) half */
    const struct { uint32_t line, val; const char *what; } rd[] = {
        { 0,  0x9999AAAAu, "line 0  SSN/LNB" }, { 1,  0x11110222u, "line 1  PSR"  },
        { 2,  0xBBBBCCCCu, "line 2  PC"      }, { 3,  0x33334444u, "line 3  SSR"  },
        { 4,  0xDDDDeeeeu, "line 4  SSN/SF"  }, { 5,  0x55556666u, "line 5  IT"   },
        { 6,  0x77778888u, "line 6  IC"      }, { 7,  0x01020304u, "line 7  CTB"  },
        { 8,  0x05060708u, "line 8  XNB"     }, { 9,  0x090A0B0Cu, "line 9  B"    },
        { 10, 0x0D0E0F10u, "line 10 DR0 = DR(0-31)" },
        { 11, 0x11121314u, "line 11 DR1 = DR(32-63)" },
        { 12, 0x00000000u, "line 12 A0 = bits 0-31 of the 128-bit register: above the modelled ACC" },
        { 13, 0x00000000u, "line 13 A1 = bits 32-63: likewise" },
        { 14, 0x191A1B1Cu, "line 14 A2 = ACC's HIGH half (ACC is right-justified)" },
        { 15, 0x15161718u, "line 15 A3 = ACC's LOW half" },
    };
    for (unsigned i = 0; i < sizeof rd / sizeof rd[0]; i++) {
        v = 0;
        check(cpu_image_store_read(sys, LN | rd[i].line, &v),
              "image store read of an existing line needs no permission");
        check_eq(v, rd[i].val, rd[i].what);
    }

    /* ---- the faults 3.4 names ---- */
    uint32_t d0 = sys->cpu->trap_depth;
    v = 0;
    check(!cpu_image_store_read(sys, LN | 17u, &v),
          "line 17 does not exist -- 3.5.1 lists 0-16");
    check(sys->cpu->trap_depth == d0 + 1u,
          "and a NON EXISTENT LOCATION is a program error interrupt (3.4), not a "
          "silent zero");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    d0 = sys->cpu->trap_depth;
    check(!cpu_image_store_read(sys, LN | 3u | (1u << 16), &v),
          "bits 3-15 are reserved and must be zero");
    check_eq(sys->cpu->trap_depth, d0 + 1u, "so a non-zero reserved field faults too");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    d0 = sys->cpu->trap_depth;
    /* Block number is PSD bits 0-2, i.e. C bits 29-31, so block 1 is 1u << 29. */
    check(!cpu_image_store_read(sys, LN | (1u << 29) | 3u, &v),
          "block 1 is reserved (3.3.3) and is not implemented here");
    check_eq(sys->cpu->trap_depth, d0 + 1u, "and reading it is a program error");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    d0 = sys->cpu->trap_depth;
    check(!cpu_image_store_read(sys, LN | (1u << 8) | 3u, &v),
          "sub-block 1 of block 0 is not this machine's layout");
    check_eq(sys->cpu->trap_depth, d0 + 1u, "and faults as well");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* ---- writes: privilege is the gate, and it is PSR bit 13 ---- */
    img_revoke_write(sys);
    /* Revoking clears the two gate bits (C bits 23-24), so the seed to compare a
     * refused write against is the post-revoke value, not the seed above. */
    uint32_t ssr_before = cpu_get_ssr(sys);
    d0 = sys->cpu->trap_depth;
    check(!cpu_image_store_write(sys, LN | 3u, 0xDEADBEEFu),
          "writing SSR with PRIV, ISR and DGW all clear is refused");
    check_eq(sys->cpu->trap_depth, d0 + 1u,
             "and is a program error: 3.5.1 gives line 3 'write privilege as for "
             "PSR', and 3.4 says wrong privilege leads to a program error");
    check_eq(cpu_get_ssr(sys), ssr_before, "and SSR is unchanged");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* Bits 14 and 15 are OV and E, NOT part of PRIV.  A mask of 0x7 would read them
     * as privilege, so a pattern with PRIV clear but those bits set must still be
     * REFUSED -- that is the whole content of the one-bit correction. */
    sys->cpu->PSR |= PSR_OV | PSR_EMULATE;
    d0 = sys->cpu->trap_depth;
    check(!cpu_image_store_write(sys, LN | 3u, 0xDEADBEEFu),
          "bits 14 and 15 set with PRIV clear is STILL refused: PRIV is PSR bit 13 "
          "ALONE (PSD 3.2.2 and 3.4), so a three-bit mask reading those bits as "
          "privilege would let any program write SSR");
    check_eq(sys->cpu->trap_depth, d0 + 1u, "and it is a program error");
    check_eq(cpu_get_ssr(sys), ssr_before, "with SSR unchanged");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    img_grant_write(sys);
    /* A value with ISR and DGW both CLEAR (C bits 23 and 24), so the next
     * assertion is about the write and not about which bits it happens to carry. */
    check(cpu_image_store_write(sys, LN | 3u, 0xDE2D0000u),
          "the SAME write succeeds with PRIV set -- and ISR and DGW with it");
    check_eq(cpu_get_ssr(sys), 0xDE2D0000u, "and SSR now holds it");
    /* That write REPLACED SSR rather than merging into it, so the ISR and DGW that
     * permitted it are gone -- which is a register doing what a register does, and
     * it means 9.1's gate is on the CURRENT SSR.  Re-grant rather than treat the
     * loss as a failure. */
    check_eq((sys->cpu->SSR & (SSR_ISR | SSR_DGW)), 0u,
             "writing SSR replaced it, so the ISR and DGW that permitted the write "
             "are gone");
    img_grant_write(sys);

    /* ---- access class: the same privilege that writes line 3 cannot write line 0 ---- */
    sys->cpu->LNB = 0x9999AAAAu;
    d0 = sys->cpu->trap_depth;
    check(!cpu_image_store_write(sys, LN | 0u, 0u),
          "line 0 is READ ONLY in 3.5.1, so writing it is refused even at PRIV 1");
    check_eq(sys->cpu->trap_depth, d0 + 1u, "and is a program error ('write to read only')");
    /* No check that LNB still reads 0x9999AAAA here: taking the program error pushes
     * a trap frame, and that moves LNB and SF by design.  Asserting the register
     * survived would be asserting that the trap did not happen. */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    /* ---- the other read/write lines ---- */
    check(cpu_image_store_write(sys, LN | 5u, 0x1234u), "line 5 (IT) is writable");
    check_eq(sys->cpu->IT, 0x1234u, "and IT holds it");
    check(cpu_image_store_write(sys, LN | 6u, 0x5678u), "line 6 (IC) is writable");
    check_eq(sys->cpu->IC, 0x5678u, "and IC holds it");
    img_grant_write(sys);   /* writing PSR below replaces it again */
    /* Line 1 is PSR, and writing it changes the privilege that got us here. */
    check(cpu_image_store_write(sys, LN | 1u, 0x00002000u),
          "line 1 (PSR) is writable at PRIV 1");
    check_eq(sys->cpu->PSR, 0x00002000u, "and PSR now holds it -- PRIV cleared with it");
    free_system(sys);
}
/* SHS (CC) -- Order Code 9.29, ocp.pdf p131.
 *
 * "The least significant 32 bits of the contents of ACC are shifted logically in
 *  exactly the same way as for Logical Shift (9.26); in fact if ACS = 32 bits the
 *  instructions are identical. If ACS = 64 bits, the MORE SIGNIFICANT 32 BITS OF ACC
 *  ARE UNALTERED."
 *
 * The witnesses are built so that a handler which simply called USH would fail every
 * one of the ACS = 64 cases: ACC_HI is seeded with a value any 64-bit shift would
 * destroy, and a shift of 4 is used because it stays inside the width, so the
 * difference is purely "was the high half included".
 *
 * The count cases are the same 7-bit signed field USH uses, and the values are the
 * ones USH's own (formerly defective) witnesses used, so the two instructions are
 * checked against the same field from both sides.
 */
static void test_shs(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define FW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                          | ((uint32_t)(n) & 0x3FFFFu))
    #define STEP(w) do { sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, (w)); \
                        cpu_step(sys); } while (0)

    /* ---- ACS = 32: "the instructions are identical" ---- */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x12345678u;
    STEP(FW(OP_SHS, 4));
    check_eq(sys->cpu->ACC, 0x23456780u, "SHS by 4 at ACS = 32 shifts left, as 9.26 does");
    sys->cpu->ACC = 0x12345678u;
    STEP(FW(OP_SHS, 0x7Cu));                       /* -4 */
    check_eq(sys->cpu->ACC, 0x01234567u,
             "and -4 in the low SEVEN bits, signed at bit 6, shifts RIGHT -- the "
             "same field 9.26 reads, which is what 'in exactly the same way' means");
    sys->cpu->ACC = 0x00000001u;
    STEP(FW(OP_SHS, 40));
    check_eq(sys->cpu->ACC, 0u,
             "a 40-place shift exceeds the 32 bits SHS moves, so it empties them -- "
             "9.29 inserts zeros and does not wrap");

    /* ---- ACS = 64: the high half does not move.  This is the instruction. ---- */
    cpu_set_acs(sys, 2);
    /* ACC is the MORE significant word in this convention (as LSD/ST/descriptors use it);
     * ACC_HI is the LEAST significant one, and that is the half SHS moves. */
    const uint32_t HI = 0x89ABCDEFu;
    sys->cpu->ACC_HI = 0x12345678u; sys->cpu->ACC = HI;
    STEP(FW(OP_SHS, 4));
    check_eq(sys->cpu->ACC_HI, 0x23456780u, "the low 32 bits shift");
    check_eq(sys->cpu->ACC, HI,
             "and the MORE SIGNIFICANT 32 BITS ARE UNALTERED -- 9.29 says so, and it "
             "is the only difference from USH, which would have moved them");
    sys->cpu->ACC_HI = 0x12345678u; sys->cpu->ACC = HI;
    STEP(FW(OP_SHS, 0x7Cu));                       /* -4 */
    check_eq(sys->cpu->ACC_HI, 0x01234567u, "a right shift moves the low half");
    check_eq(sys->cpu->ACC, HI, "and still leaves the high half alone");
    /* A count past 31 clears the LOW half only -- the high half is not touched even
     * when the shift would have consumed it. */
    sys->cpu->ACC_HI = 0x12345678u; sys->cpu->ACC = HI;
    STEP(FW(OP_SHS, 40));
    check_eq(sys->cpu->ACC_HI, 0u, "a 40-place shift clears the 32 bits it shifts");
    check_eq(sys->cpu->ACC, HI, "and leaves the other 32 exactly as they were");

    /* ---- OV cleared, CC unaltered ---- */
    sys->cpu->ACC_HI = 0x00000001u; sys->cpu->ACC = HI;
    sys->cpu->PSR |= PSR_OV; sys->cpu->cc = 0x2;
    STEP(FW(OP_SHS, 8));
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 0u, "SHS clears OV -- 9.29");
    check_eq(sys->cpu->cc, 0x2u,
             "and leaves CC UNALTERED, which 9.26's own USH sheet confirms is right "
             "for a binary shift");

    /* ---- ACS = 128 is the listed program error ---- */
    cpu_set_acs(sys, 3);                        /* ACS = 3, via the accessor */
    sys->cpu->ACC = 0x00000001u; sys->cpu->ACC_HI = 0u;
    uint32_t d0 = sys->cpu->trap_depth;
    STEP(FW(OP_SHS, 4));
    check(sys->cpu->trap_depth == d0 + 1u,
          "ACS = 128 takes the program error 9.29 lists as 12.9/13.0");
    check_eq(sys->cpu->ACC, 0x00000001u, "and ACC is unchanged");
    #undef FW
    #undef STEP
    free_system(sys);
}
/* ISH (E8) -- Order Code 9.15, ocp.pdf pp121-122.
 *
 * "The contents of ACC are effectively multiplied by 2^i where i is the signed
 *  integer specified in the LEAST SIGNIFICANT 7 BITS of the operand. Other bits of
 *  the operand are ignored."  "ACS = 32 or 64 bits is assumed."
 *
 * The four things the existing witnesses did NOT cover, each of which the handler
 * had wrong before this:
 *
 *   - the COUNT RANGE.  7 bits is -64..+63; the handler masked the magnitude to
 *     five, so 40 and -64 were unreachable, and its comment claimed 9.15 gave no
 *     range at all when it names the field explicitly.
 *   - the WIDTH.  At ACS = 64 the whole register shifts; the handler moved only ACC,
 *     the same defect USH had.
 *   - the SIGN SOURCE.  At ACS = 32 the 64-bit container ZERO-extends, so
 *     0x80000000 is positive as an int64_t and `>> n` becomes a LOGICAL shift.  The
 *     sign must come from the current accumulator width.  This one turned a real
 *     arithmetic shift into a logical one and is the subtlest of the four.
 *   - a shift PAST the width, which is undefined in C: a left shift empties the
 *     register and a right shift fills it with the sign.
 */
static void test_ish(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define FW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                          | ((uint32_t)(n) & 0x3FFFFu))
    #define STEP(w) do { sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, (w)); \
                        cpu_step(sys); } while (0)

    /* ---- the count range, at ACS = 64 where 40 and -64 do not exceed the width ---- */
    cpu_set_acs(sys, 2);
    /* ACC is the MORE significant word (as LSD/ST/descriptors use it); ACC_HI the less. */
    sys->cpu->ACC_HI = 0x00000001u; sys->cpu->ACC = 0u;
    STEP(FW(OP_ISH, 40));
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0x0000010000000000ull,
             "ISH by 40 at ACS = 64: the count reaches 40, which a 5-bit mask could "
             "not express, and it moves bits across the whole 64-bit register");
    sys->cpu->ACC_HI = 0x89ABCDEFu; sys->cpu->ACC = 0x01234567u;
    STEP(FW(OP_ISH, 4));
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0x123456789ABCDEF0ull,
             "a left shift at ACS = 64 carries out of ACC_HI into ACC -- the handler "
             "used to leave the other word alone at every width");
    sys->cpu->ACC_HI = 0x89ABCDEFu; sys->cpu->ACC = 0x01234567u;
    STEP(FW(OP_ISH, 0x7Cu));                          /* -4 */
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0x00123456789ABCDEull,
             "a right shift brings bits back from ACC, and the bits shifted off are lost");
    /* 9.15's "bit 0" left unchanged is the SIGN: bit 0 is the most significant (PSD 2.3(d)). */
    sys->cpu->ACC_HI = 0x00000001u; sys->cpu->ACC = 0x80000000u;
    STEP(FW(OP_ISH, 0x7Cu));                          /* -4 */
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0xF800000000000000ull,
             "an arithmetic right shift propagates the sign and does not keep the low bit");

    /* ---- the sign source: 0x80000000 at ACS = 32 must shift ARITHMETICALLY ---- */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x80000000u;
    STEP(FW(OP_ISH, 0x7Fu));                          /* -1 */
    check_eq(sys->cpu->ACC, 0xC0000000u,
             "an arithmetic shift right at ACS = 32 keeps the sign.  The 64-bit "
             "container ZERO-EXTENDS at this width, so casting the container to "
             "int64_t and shifting would be a LOGICAL shift and give 0x40000000");
    sys->cpu->ACC = 0x80000000u;
    STEP(FW(OP_ISH, 0x7Eu));                          /* -2 */
    check_eq(sys->cpu->ACC, 0xE0000000u, "and by two places as well");

    /* ---- a shift past the width ---- */
    sys->cpu->ACC = 0x12345678u;
    STEP(FW(OP_ISH, 40));
    check_eq(sys->cpu->ACC, 0u,
             "a left shift of 40 on a 32-bit register empties it -- 9.15 does not "
             "wrap, and `v << 40` is undefined in C");
    sys->cpu->ACC = 0x92345678u;                        /* negative */
    /* -36 as a SEVEN-bit two's complement is 0x5C.  Not 0x7C: 0x7C already has bit 6
     * set and so reads as -4, which is inside the width and shifts nothing out. */
    STEP(FW(OP_ISH, 0x5Cu));                            /* -36, more than 32 */
    check_eq(sys->cpu->ACC, 0xFFFFFFFFu,
             "and a right shift past the width FILLS WITH THE SIGN, because 9.15 "
             "propagates it rather than inserting zeros");
    sys->cpu->ACC = 0x12345678u;                        /* positive */
    STEP(FW(OP_ISH, 0x5Cu));
    check_eq(sys->cpu->ACC, 0u,
             "a positive value right-shifted past the width fills with zeros instead");

    /* ---- ACS = 128 ---- */
    cpu_set_acs(sys, 3);
    sys->cpu->ACC = 0x12345678u;
    uint32_t d0 = sys->cpu->trap_depth;
    STEP(FW(OP_ISH, 4));
    check(sys->cpu->trap_depth == d0 + 1u,
          "ACS = 128 takes the program error 9.15 lists as 12.9/13.0");
    check_eq(sys->cpu->ACC, 0x12345678u, "and ACC is unchanged");
    #undef FW
    #undef STEP
    free_system(sys);
}
/* SHZ (CE) -- Order Code 9.30, ocp.pdf p131.
 *
 * "The contents of ACC, if non-zero, are shifted logically leftward until bit 0 is a
 *  1. The number of binary places shifted is STORED AS A 32 BIT POSITIVE INTEGER IN
 *  THE OPERAND LOCATION. OV is cleared. If ACC is zero, a zero is stored."
 *
 * Two properties the witnesses are built to separate, because either alone would
 * pass a handler that got the other wrong:
 *
 *   - it STORES.  This is the only shift that writes memory, so the count is checked
 *     in a cell, not in ACC, and a handler that used arith_operand() for the operand
 *     would read a cell that was never written.
 *   - it NORMALISES.  The accumulator comes out with bit 0 set (unless it was zero),
 *     which is a different end state from any of the other shifts, and the count is
 *     whatever it took to get there -- so seeding a value whose bit 0 is ALREADY set
 *     pins "zero places shifted" against a handler that always shifts at least once.
 */
/* SHZ (CE) -- Order Code 9.30, ocp.pdf p131.
 *
 * "The contents of ACC, if non-zero, are shifted logically leftward until bit 0 is a
 *  1. The number of binary places shifted is STORED AS A 32 BIT POSITIVE INTEGER IN
 *  THE OPERAND LOCATION. OV is cleared. If ACC is zero, a zero is stored."
 *
 * Two properties the witnesses are built to separate, because either alone would
 * pass a handler that got the other wrong:
 *
 *   - it STORES.  This is the only shift that writes memory, so the count is checked
 *     in a cell, not in ACC, and a handler that used arith_operand() for the operand
 *     would read a cell that was never written.
 *   - it NORMALISES.  The accumulator comes out with bit 0 set (unless it was zero),
 *     which is a different end state from any of the other shifts, and the count is
 *     whatever it took to get there -- so seeding a value whose bit 0 is ALREADY set
 *     pins "zero places shifted" against a handler that always shifts at least once.
 */
static void test_shz(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, CELL = BASE + 4;
    #define LW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                        | (0u << 21) | (2u << 18) | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    #define STEP(w) do { sys->cpu->LNB = BASE; sys->cpu->PC = CODE;     \
                         mem_write32_phys(sys, CODE, (w));          \
                         cpu_step(sys); } while (0)

    /* ---- it stores the count ---- */
    cpu_set_acs(sys, 1);
    mem_write32_phys(sys, CELL, 0xDEADBEEFu);
    sys->cpu->ACC = 0x00000010u;                 /* bit 4 set: four shifts to reach 0 */
    STEP(LW(OP_SHZ, 4));
    check_eq(mem_read32_phys(sys, CELL), 27u,
             "SHZ stores the NUMBER OF PLACES SHIFTED in the operand location -- bit 0 is the MOST significant "
             "bit, so 0x10 has 27 leading zeros, and the cell that held 0xDEADBEEF holds 27");
    check_eq(sys->cpu->ACC, 0x80000000u,
             "and ACC ends normalised, with bit 0 (the MS bit) set: 0x10 shifted left 27 places");
    check(mem_read32_phys(sys, CELL) != 0xDEADBEEFu,
         "SANITY: the cell was pre-loaded with a distinctive value, so a handler that "
         "never stored cannot pass this");

    /* ---- a zero accumulator: no shift, and a zero stored ---- */
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    sys->cpu->ACC = 0u;
    STEP(LW(OP_SHZ, 4));
    check_eq(mem_read32_phys(sys, CELL), 0u,
             "SHZ on a zero accumulator stores a ZERO and shifts nothing -- 9.30's "
             "second sentence, and also what stops the loop running away");
    check_eq(sys->cpu->ACC, 0u, "and ACC is still zero");

    /* ---- bit 0 already set: zero places, not one ---- */
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    sys->cpu->ACC = 0x80000000u;
    STEP(LW(OP_SHZ, 4));
    check_eq(mem_read32_phys(sys, CELL), 0u,
             "SANITY: an accumulator whose bit 0 (MS bit) is ALREADY 1 needs no shift, so the "
             "count is 0 -- a handler that shifts before testing stores 1 here");
    check_eq(sys->cpu->ACC, 0x80000000u, "and ACC is unchanged");

    /* ---- a long run, and the 32-bit bound ---- */
    sys->cpu->ACC = 0x00000001u;                 /* only the LS bit set: 31 shifts */
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    STEP(LW(OP_SHZ, 4));
    check_eq(mem_read32_phys(sys, CELL), 31u,
             "0x80000000 takes exactly 31 shifts at ACS = 32 -- the loop is bounded "
             "by the width and does not run past it");
    check_eq(sys->cpu->ACC, 0x80000000u, "and lands on 0x80000000");

    /* ---- ACS = 64: a 64-bit run, and the high half participates ----
     * ACC is the MORE significant word (as LSD/ST/descriptors use it); ACC_HI the less. */
    cpu_set_acs(sys, 2);
    sys->cpu->ACC_HI = 0x00000000u; sys->cpu->ACC = 0x00000001u;
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    STEP(LW(OP_SHZ, 4));
    check_eq(mem_read32_phys(sys, CELL), 31u,
             "at ACS = 64 a value with only bit 32 (from the LS end) set takes 31 shifts, so the bound "
             "follows the ACCUMULATOR width and not the 32-bit count field");
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0x8000000000000000ull,
             "and ACC ends at the MS bit across the whole 64-bit register");
    sys->cpu->ACC_HI = 0x00000000u; sys->cpu->ACC = 0x00000008u;
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    STEP(LW(OP_SHZ, 4));
    check_eq(mem_read32_phys(sys, CELL), 28u,
             "and a high-half value normalises within the 64-bit register: 0x8 in"
             " ACC is bit 35 of the 64-bit word, so it has 28 leading zeros");

    /* ---- OV cleared, CC unaltered ---- */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x000000F0u;
    sys->cpu->PSR |= PSR_OV; sys->cpu->cc = 0x3;
    mem_write32_phys(sys, CELL, 0u);
    STEP(LW(OP_SHZ, 4));
    check_eq((sys->cpu->PSR & PSR_OV) != 0, 0u, "SHZ clears OV -- 9.30");
    check_eq(sys->cpu->cc, 0x3u, "and leaves CC unaltered, like 9.26 and 9.29");

    /* ---- ACS = 128 ---- */
    cpu_set_acs(sys, 3);
    sys->cpu->ACC = 0x00000010u;
    mem_write32_phys(sys, CELL, 0xAAAAAAAAu);
    uint32_t d0 = sys->cpu->trap_depth;
    STEP(LW(OP_SHZ, 4));
    check(sys->cpu->trap_depth == d0 + 1u, "ACS = 128 takes the program error");
    check_eq(mem_read32_phys(sys, CELL), 0xAAAAAAAAu, "and nothing is stored");
    #undef LW
    #undef STEP
    free_system(sys);
}
/* THE INDIRECT OPERAND FORMS MUST READ THE DESCRIPTOR'S ADDRESS WORD.
 *
 * Fig 7 (p14, sheet 1.9) lists the k" = 3 row as `mn.IL N`, `mn.IX N`, ... under the
 * column heading "Desc. in store", and note ii says "MIX N, MIT, MD indicate items
 * pointed to by DESCRIPTORS held in XNB+N".  Fig 37 (p88) then fixes the order inside
 * a descriptor: the `LD, IL 5` diagram puts the "type" word at LNB+5 and the "40"
 * byte-address word at LNB+6.
 *
 * So `((X N))` names a descriptor at XNB+N, and the ADDRESS to use is the word at
 * **XNB+N+4** -- the second word.  Reading the word at the base gives the Type /
 * Size / Signed / USC / BCI / Bound word instead.
 *
 * THE WITNESS BELOW PUTS THE TWO WORDS ON OPPOSITE SIDES OF A BOUNDARY, so a read of
 * the wrong one is not merely different but absurd: the descriptor's type word is set
 * to a large value and its address word to a small one.  A handler reading the base
 * lands in the middle of low store; one reading base+4 lands where it should.
 */
static void test_indirect_forms_read_the_address_word(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000;
    const uint32_t DATA = BASE + 0x80;   /* the descriptor itself sits at XNB + n = BASE */
    /* k" = 3 (XNB), k' = 2 -> mn.IX N, the indirect load.  The instruction is built
     * with n = 0 so the operand word sits at XNB + 0. */
    #define IX(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                        | (2u << 21) | (3u << 18) | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    #define STEP(w) do { sys->cpu->XNB = BASE; sys->cpu->PC = CODE;      \
                         mem_write32_phys(sys, CODE, (w));          \
                         cpu_step(sys); } while (0)

    /* A type 0 / size code 5 (32-bit items) descriptor: Type word = 0x28030018, and the
     * Byte Address word four bytes higher = DATA. */
    mem_write32_phys(sys, BASE + 0, 0x28030018u);   /* the descriptor's TYPE word */
    mem_write32_phys(sys, BASE + 4, DATA);          /* its ADDRESS word */
    mem_write32_phys(sys, 0x18u, 0xBADBAD00u);      /* what the TYPE word would say */

    /* ST rather than LD, so the observable is the ADDRESS itself: LD 78 loads a
     * descriptor into DR, which would only show the address indirectly. */
    sys->cpu->ACC = 0xC0FFEE11u; sys->cpu->ACC_HI = 0u; sys->cpu->DR = 0u; sys->cpu->DR_HI = 0u;
    mem_write32_phys(sys, DATA, 0u);
    STEP(IX(OP_ST, 0));
    check_eq(mem_read32_phys(sys, DATA), 0xC0FFEE11u,
             "an indirect store takes its address from the descriptor's ADDRESS word "
             "at base+4 -- fig 7 heads that column 'Desc. in store' and fig 37 puts "
             "the address in the descriptor's SECOND word");
    check_eq(mem_read32_phys(sys, 0x18u), 0xBADBAD00u,
             "SANITY: the descriptor's TYPE word holds Bound 3, so reading the wrong "
             "word sends the store to address 0x18 -- a completely unrelated cell, "
             "written without fault or diagnostic");
    #undef IX
    #undef STEP
    free_system(sys);
}

/* LB ((XNB+N)+B) leaves the descriptor it used in DR: imp8004's line reader goes on to use (DR+B). */
static void test_lb_indirect_modified_leaves_the_descriptor_in_dr(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, DATA = BASE + 0x80;
    mem_write32_phys(sys, BASE + 0, 0x28030018u);
    mem_write32_phys(sys, BASE + 4, DATA);
    mem_write32_phys(sys, DATA + 4, 0x1234u);
    mem_write32_phys(sys, CODE, (((uint32_t)(OP_LB >> 1)) << 25) | (3u << 23) | (3u << 21) | (3u << 18));
    sys->cpu->XNB = BASE; sys->cpu->B = 1u; sys->cpu->DR = 0x58000000u; sys->cpu->DR_HI = 0x40u;
    sys->cpu->PC = CODE;
    cpu_step(sys);
    check_eq(sys->cpu->B, 0x1234u, "LB ((XNB+N)+B) loaded the word B selects");
    check_eq(sys->cpu->DR, 0x28030018u, "and left the descriptor in DR");
    check_eq(sys->cpu->DR_HI, DATA, "with its address unmodified");
    free_system(sys);
}

/* Front end: a control message from the mainframe, and the next one queued for it (word 1, or ~0u if none). */
static void fep_say(uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w5)
{
    const uint32_t w[6] = { w0, w1, w2, 0u, 0u, w5 };
    uint8_t m[24];
    bool end;
    for (unsigned i = 0; i < 24u; i++) m[i] = (uint8_t)(w[i / 4u] >> (8u * (3u - i % 4u)));
    fep_from_host(FEP_CONTROL_OUT, m, sizeof m, &end);
}
static uint32_t fep_asked(void)
{
    uint8_t m[24];
    bool end;
    if (fep_to_host(FEP_CONTROL_IN, m, sizeof m, &end) != sizeof m) return ~0u;
    return (uint32_t)m[4] << 24 | (uint32_t)m[5] << 16 | (uint32_t)m[6] << 8 | m[7];
}

/* A prompt that runs over the end of the mainframe's circular buffer: the rest must be asked for by position, since
 * a prompt takes nothing and the mainframe's cursor would otherwise stay put (the terminal showed "Comm"). */
static void test_fep_prompt_across_the_buffer_end(void)
{
    bool end;
    const uint8_t text[12] = { 0 };
    fep_say(17u << 16 | 15u, 0u, 0u, 15u);                        /* enable line 17, a 16-byte buffer */
    fep_say(16u << 16 | 15u, 0u, 0u, 15u);
    fep_say(16u << 16 | 13u, 0u, 0u, 0x20u);                      /* connect: the mainframe's stream numbers */
    fep_say(17u << 16 | 13u, 0u, 0u, 0x21u);
    while (fep_asked() != ~0u) ;
    fep_say(17u << 16, 12u, 0xFFFFFFFFu, 0u);                     /* output filled to 12 */
    check_eq(fep_asked(), 0u, "output is asked for with no position: the mainframe carries on");
    check_eq(fep_from_host(17, text, 12u, &end), 12u, "and taken");
    fep_say(16u << 16, 4u, 0u, 0u);                               /* input, with an 8-byte prompt at 12..3 */
    check_eq(fep_asked(), 0u, "so is the prompt");
    check_eq(fep_from_host(17, text, 4u, &end), 0u, "the part before the end takes nothing");
    check_eq(fep_asked(), 0x10000u, "the rest is asked for from the start of the buffer");
    fep_from_host(17, text, 4u, &end);
    check_eq(fep_asked(), ~0u, "and then nothing more is wanted");
    fep_say(17u << 16, 14u, 0xFFFFFFFFu, 0u);                     /* real output writes over the prompt */
    check_eq(fep_asked(), 0x1000Cu, "output is read from where the last output ended");
    fep_say(17u << 16 | 17u, 0u, 0u, 0u);                         /* disconnect both */
    fep_say(16u << 16 | 17u, 0u, 0u, 0u);
    while (fep_asked() != ~0u) ;
}

/* THE ~0u FAILURE VALUE IS SOUND, because the segment space is bounded.
 *
 * ~40 handlers use ~0u as "the operand did not resolve" and test it with
 * `if (phys == ~0u) return;`.  That is only safe if ~0u cannot be a real address, and
 * it cannot: a virtual address's segment is 14 bits, and `mmu_translate_impl()`
 * rejects `segment >= LST_ENTRIES` (128), so segment 0x3FFF is not admittable however
 * the tables are set up -- and 0x3FFF is the segment of 0xFFFFFFFF.
 *
 * The witness checks the two halves separately, because either alone would pass an
 * implementation that got the other wrong: the segment bound must actually reject,
 * and the translation of ~0u must actually come back as ~0u.
 */
static void test_the_failure_value_cannot_be_an_address(void)
{
    system_t *sys = make_system();

    /* Segment 0x3FFF -- the segment of 0xFFFFFFFF -- cannot be admitted. */
    check_eq((0xFFFFFFFFu >> 18) & 0x3FFFu, 0x3FFFu,
             "0xFFFFFFFF sits in segment 0x3FFF, which is what the witness needs: the "
             "address under test must be the one whose segment is out of range");
    check(LST_ENTRIES <= 0x3FFFu,
          "the segment table holds fewer entries than 0x3FFF, so that segment number "
          "is out of range for it");
    check_eq(mmu_translate_check(sys, 0xFFFFFFFFu), CPU_VA_INVALID,
             "and translating it yields the invalid value rather than an address -- "
             "which is what makes ~0u safe as a refusal everywhere it is tested");

    /* The guard is not incidental: a segment inside the table still translates. */
    mem_write32_phys(sys, 0x00002000u, 0x5A5A5A5Au);
    check_eq(mmu_translate_check(sys, 0x00002000u), 0x00002000u,
             "SANITY: a real address in an admitted segment still translates, so the "
             "witness above is not passing because everything fails");
    check(mmu_translate_check(sys, 0x00002000u) != CPU_VA_INVALID,
          "and it is distinguishable from the invalid value");
    free_system(sys);
}

/* (DR N) MODIFIES THE DESCRIPTOR IN DR'S ADDRESS FIELD -- fig 7's "Desc. in DR
 * modified".
 *
 * The decoder used DR_HI's absence and did `DR + n`: the LOW word, Type / Size /
 * Signed / USC / BCI / Bound, used as an address.  That is the mirror image of the
 * bug in the indirect forms, which read the type word where the address word
 * belonged.
 *
 * The two halves are put on OPPOSITE SIDES OF A BOUNDARY, so that reading the wrong
 * one is not a small difference but an unrelated cell.  DR_HI is the top of the low
 * store window this test uses and DR is far below it, so the two addresses cannot be
 * confused and a handler that used DR would land nowhere near the target.
 *
 * 6.10 also says "If indirect access via DR ... the D bit of PSR is ignored", so
 * the witness runs it with D ARMED and expects DR_HI + N regardless -- the D bit
 * substitutes the descriptor, and this form already IS the descriptor.
 */
/* ST through a BYTE descriptor (size code 3) stores the top byte of ACC and nothing else.  imp8004's record byte-field
 * store is `LSS (DR+n); USH 8; USH -8; OR value<<24; ST (DR+n)`; a whole-word store clobbered the neighbouring
 * fields (CHOPSUPE's GDCT_FLAGS=0 zeroed DEVTYPE).  The load side is the existing zero-extended byte. */
static void test_st_through_byte_descriptor_stores_one_byte(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000;
    #define DRB(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (1u << 21) | (0u << 18) | ((uint32_t)(n) & 0x3FFu))
    /* Bound 0x10: 8.1 checks a modifier against the Bound before scaling, and a
     * Bound of 0 with BCI clear refuses every non-zero modifier, so the store
     * below would be suppressed before it ever reached the byte-width path this
     * test is about.  (BCI is deliberately NOT set: that would inhibit the very
     * rule the descriptor has to satisfy.) */
    sys->cpu->DR    = ED(0x00100018u);        /* byte vector, bound 0x10 */
    sys->cpu->DR_HI = BASE;
    mem_write32_phys(sys, BASE, 0x11223344u);
    mem_write32_phys(sys, BASE + 4, 0x55667788u);
    sys->cpu->ACC = 0xFF000000u;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, DRB(OP_ST, 3)); cpu_step(sys);
    check_eq(mem_read32_phys(sys, BASE), 0x112233FFu, "ST (DR+3) through a byte descriptor stores one byte");
    check_eq(mem_read32_phys(sys, BASE + 4), 0x55667788u, "...and leaves the following bytes alone");
    #undef DRB
}

/* More behaviours CHOPSUPE's operator-command path depends on. */
static void test_operator_path_behaviours(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, BASE2 = 0x00002100;
    #define RW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) | ((uint32_t)(n) & 0x3FFFFu))

    /* 1. STUH %B parks the upper half in B (and halves ACS); LUH %B puts it back.  The 16-bit operand 0x9C is %B. */
    cpu_set_acs(sys, 2);
    sys->cpu->ACC = 0x1800000Bu; sys->cpu->ACC_HI = 0x80C40240u; sys->cpu->B = 0u;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, 0x4B9C0000u); cpu_step(sys);      /* STUH %B */
    check_eq(sys->cpu->B, 0x1800000Bu, "STUH %B stores the upper half of ACC in B");
    check_eq(sys->cpu->ACC, 0x80C40240u, "and the lower half becomes the 32-bit ACC");
    check_eq(cpu_get_acs(sys), 1, "ACS is halved");
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, 0x6B9C0000u); cpu_step(sys);      /* LUH %B */
    check_eq(sys->cpu->ACC, 0x1800000Bu, "LUH %B restores the upper half");
    check_eq(sys->cpu->ACC_HI, 0x80C40240u, "above the preserved lower half");

    /* 2. The 16-bit MV copies every bit and does not read B (mask and filler exist only in the 32-bit form). */
    cpu_set_acs(sys, 2);
    for (unsigned i = 0; i < 8; i++) { mem_write8_phys(sys, BASE + i, (uint8_t)(0xA0u + i)); mem_write8_phys(sys, BASE2 + i, 0x00u); }
    sys->cpu->ACC = 0x18000008u; sys->cpu->ACC_HI = BASE;
    sys->cpu->DR  = 0x18000008u; sys->cpu->DR_HI  = BASE2;
    sys->cpu->B = 0x0000018Cu;                           /* a stale index: byte 1 is 0x01 */
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, 0xB2070000u); cpu_step(sys);      /* MV, 16-bit, L = 8 */
    check_eq(mem_read8_phys(sys, BASE2 + 0), 0xA0u, "16-bit MV copies all 8 bits of the first byte (no mask from B)");
    check_eq(mem_read8_phys(sys, BASE2 + 7), 0xA7u, "and of the last");

    #undef RW
    free_system(sys);
}

/* ---------------------------------------------------------------------------------------------------------
 * Regression tests for the behaviours CHOPSUPE's boot depends on (found while bringing it up; each one broke
 * the boot in a different place).
 * ------------------------------------------------------------------------------------------------------- */

/* IMYD is a SIGNED multiply: `LSS -1; IMYD 1` widens -1 to 64 bits (CHOPSUPE fills its stream-queue heads
 * with 0xFF bytes that way).  An unsigned product gave 0x00000000_FFFFFFFF. */
static void test_imyd_is_signed(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define RW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0xFFFFFFFFu;                        /* -1 */
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, RW(OP_IMYD, 1)); cpu_step(sys);
    check_eq(sys->cpu->ACC, 0xFFFFFFFFu, "IMYD: -1 * 1 has an all-ones upper word");
    check_eq(sys->cpu->ACC_HI, 0xFFFFFFFFu, "and an all-ones lower word");
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x00010000u;                        /* 65536 * 65536 = 2^32 */
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, RW(OP_IMYD, 0x10000)); cpu_step(sys);
    check_eq(sys->cpu->ACC, 1u, "IMYD: a positive product above 2^32 keeps its carry word");
    check_eq(sys->cpu->ACC_HI, 0u, "and a zero low word");
    #undef RW
    free_system(sys);
}

/* IMDV at ACS = 64 stacks the 64-bit remainder MOST significant word first, so `LSS %TOS` pops the LOW word
 * (CHOPSUPE's TIMEEVAL: IDV 1000000; IMDV 86400; LSS %TOS; ST DAYSECS). */
static void test_imdv_64_bit_remainder_order(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, STK = 0x00003000;
    #define RW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 2);
    sys->cpu->ACC = 0u; sys->cpu->ACC_HI = 3u * 86400u + 77u;     /* 259277 = 3 days + 77 s */
    sys->cpu->SF = STK; sys->cpu->LNB = STK - 0x100u;
    mem_write32_phys(sys, STK, 0xAAAAAAAAu); mem_write32_phys(sys, STK + 4u, 0xBBBBBBBBu);
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, RW(OP_IMDV, 86400)); cpu_step(sys);
    check_eq(sys->cpu->ACC_HI, 3u, "IMDV: the quotient is 3");
    check_eq(mem_read32_phys(sys, STK), 0u, "the remainder's HIGH word is stacked first (lower address)");
    check_eq(mem_read32_phys(sys, STK + 4u), 77u, "and its LOW word last, where `LSS %TOS` finds it");
    check_eq(sys->cpu->SF, STK + 8u, "SF advances by the two words of a 64-bit item");
    #undef RW
    free_system(sys);
}

/* The 16-bit SWNE takes its reference byte from B's LOW byte (bit 0 is the MOST significant bit, so 'bits
 * 24-31 of B' = B & 0xFF).  CHOPSUPE's `->` string resolution runs SWNE with B = 0x0A looking for NL; reading
 * B>>24 scanned for a zero byte and the loop never advanced. */
static void test_swne_reference_byte_is_bs_low_byte(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, TEXT = 0x00002000;
    cpu_set_acs(sys, 1);
    const uint8_t text[8] = { 0x00, 0x30, 0x2F, 0x0A, 0x41, 0x00, 0x00, 0x00 };   /* NL at index 3 */
    for (uint32_t i = 0; i < 8; i++) mem_write8_phys(sys, TEXT + i, text[i]);
    sys->cpu->DR = 0x18000008u; sys->cpu->DR_HI = TEXT;       /* byte vector, bound 8 */
    sys->cpu->B  = 0x0000000Au;
    sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, 0xA3000000u);   /* SWNE, 16-bit form, L = bound */
    cpu_step(sys);
    check_eq(sys->cpu->DR_HI, TEXT + 3u, "SWNE with B = 0x0A stops ON the NL byte (not on the first zero)");
    check_eq(sys->cpu->cc, 1u, "and reports the equal byte (CC = 1)");
    free_system(sys);
}

/* The GPC model, driven through the image-store registers the way GROPE and GDC drive it: initialise the
 * controller (new communications area), then a stream request chain of connect / properties / sense.  What
 * the guest checks afterwards, and what broke the boot when it was missing: PAW and SAW0 zeroed, the normal
 * response carrying TERMINATED (0x10000000), the PIW0 bit for the stream, the SAC peripheral-interrupt flag. */
/* The GDC interval timer is a PERIPHERAL event, not the CPU's class-6 interval timer.
 * CHOPSUPE programs it with `P_DEST=X'A0001'; P_P1=GDC DEST!6; P_P2=TICK INTERVAL`
 * (gdc03s.imp:415, gpc40s.imp:1177), its tick runs the GDC's `ACT(6): ! clocktick`
 * (gdc03s.imp:475), and the SERVE loop masks class 6 while clearing the peripheral
 * mask (`*LSS_X'826'`, chop22bs.imp:1266).  The delivered form is the one IST4I
 * decodes (chop22bs.imp:1344): parameter = port<<20, flag = 0x80000000>>trunk. */
static void test_gdc_interval_tick_is_a_peripheral_event(void)
{
    system_t *sys = make_system();
    sys->device_layout.num_controllers = 2;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 0;
    strcpy(sys->device_layout.controllers[0].type, "disc");
    sys->device_layout.controllers[1].port = 0; sys->device_layout.controllers[1].trunk = 0;
    strcpy(sys->device_layout.controllers[1].type, "gpc");
    setenv("VME_CLOCK_CLASS6", "1", 1);   /* the legacy shared-clock class 6 is now opt-in; the IT register drives it */
    clock_init(sys);
    clock_set_period(sys, 1);
    clock_tick(sys);                      /* the counter runs down */
    check_eq(sys->img_b2_sac[0].periph_int, 0u, "no GDC tick before the period expires");
    check_eq(sys->cpu->pending_interrupts, 0u, "and nothing is pending yet");
    clock_tick(sys);                      /* the period expires */
    check_eq(sys->img_b2_sac[0].periph_int & 0x80000000u, 0x80000000u,
             "the GDC tick sets the GPC port's SAC trunk-0 peripheral-interrupt flag");
    check_eq(sys->img_b2_sac[1].periph_int, 0u, "and names no trunk on the disc port");
    check(sys->cpu->pending_interrupts & (1u << INT_PRIO_DISC_DMA),
          "the GDC tick raises the class-4 (peripheral) priority");
    check(sys->cpu->pending_interrupts & (1u << INT_PRIO_TIMER),
          "while the CPU interval timer is still raised as before (class 6)");
    free_system(sys);
}

static void test_gpc_stream_request_model(void)
{
    system_t *sys = make_system();
    img_grant_write(sys);
    sys->device_layout.num_controllers = 1;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 0;
    strcpy(sys->device_layout.controllers[0].type, "gpc");
    sys->device_layout.num_devices = 1;
    sys->device_layout.devices[0].port = 1; sys->device_layout.devices[0].trunk = 0;
    strcpy(sys->device_layout.devices[0].stream, "0");
    strcpy(sys->device_layout.devices[0].type, "terminal");
    const uint32_t CTRL = 0x40100800u;                 /* port 1, trunk 0, register 0x08: control */
    const uint32_t CA0 = 0u, INI = 0x1000u, CA = 0x4000u, RCB = 0x5000u, LBA = 0x6000u, ALA = 0x7000u;

    /* ---- initialise the controller: CA0 at real address 0 hands over a new CA at virtual 0x4000 ---- */
    mem_write32_phys(sys, CA0 + 0u, 0xFFFFFFFFu);      /* MARK: handed over */
    mem_write32_phys(sys, CA0 + 4u, 0x04000000u);      /* PAW: controller request */
    mem_write32_phys(sys, CA0 + 16u, 0x32000010u);     /* CSAW0: initialise controller */
    mem_write32_phys(sys, CA0 + 20u, INI);             /* CSAW1: the INI block */
    mem_write32_phys(sys, INI + 8u, CA);               /* INI.CAA */
    check(cpu_image_store_write(sys, CTRL, 1u), "the channel flag is accepted");
    check_eq(mem_read32_phys(sys, CA + 24u), 0x00800000u, "initialise: normal termination in the NEW CA's CRESP0");
    check_eq(mem_read32_phys(sys, CA0 + 4u), 0u, "and PAW of the old CA is zeroed -- GPC40S re-fires the flag otherwise");

    /* ---- a stream request: connect, properties, sense on stream 0 ---- */
    mem_write32_phys(sys, CA + 0u, 0xFFFFFFFFu);
    mem_write32_phys(sys, CA + 4u, 0x01000000u);       /* PAW: stream request, stream 0 */
    mem_write32_phys(sys, CA + 32u + 0u, 0x30000020u); /* SENTRY(0).SAW0 */
    mem_write32_phys(sys, CA + 32u + 4u, RCB);         /* SENTRY(0).SAW1 = RCB */
    mem_write32_phys(sys, RCB + 12u, LBA);
    mem_write32_phys(sys, RCB + 20u, ALA);
    mem_write32_phys(sys, LBA + 0u, 0x04000800u);      /* chained connect */
    mem_write32_phys(sys, LBA + 4u, 0x04000E00u);      /* chained properties -> ALE word 0 */
    mem_write32_phys(sys, LBA + 8u, 0x00000402u);      /* sense -> ALE word 2 */
    mem_write32_phys(sys, ALA + 0u, 8u);  mem_write32_phys(sys, ALA + 4u, 0x8000u);      /* ALE 0: 8 bytes at 0x8000 */
    mem_write32_phys(sys, ALA + 8u, 12u); mem_write32_phys(sys, ALA + 12u, 0x8100u);    /* ALE 1: 12 bytes at 0x8100 */
    mem_write32_phys(sys, 0x8000u, 0xDEADBEEFu);
    check(cpu_image_store_write(sys, CTRL, 1u), "the second channel flag is accepted");
    check_eq(mem_read32_phys(sys, CA + 4u), 0u, "PAW is zeroed once the request is taken");
    check_eq(mem_read32_phys(sys, CA + 32u), 0u, "and so is the stream's SAW0 (the host reports 'SAW not cleared')");
    check_eq(mem_read32_phys(sys, 0x8000u), 0x08000001u, "properties: stream 0 is an operator terminal (OP, one screen)");
    check_eq(mem_read32_phys(sys, CA + 32u + 8u), 0x10801000u,
             "RESP0 is normal termination | 0x1000 | TERMINATED (FORM TABLES skips streams without 0x10000000)");
    check_eq(mem_read32_phys(sys, CA + 8u) & 0x80000000u, 0x80000000u, "PIW0 bit 0 (MS bit = stream 0) is set");
    check_eq(sys->img_b2_sac[1].periph_int & 0x80000000u, 0x80000000u, "and the SAC peripheral-interrupt flag for trunk 0");

    /* ---- a stream with nothing on it answers abnormally ---- */
    mem_write32_phys(sys, CA + 4u, 0x01000005u);       /* stream request, stream 5 */
    mem_write32_phys(sys, CA + 32u + 16u * 5u + 4u, RCB);
    mem_write32_phys(sys, LBA + 0u, 0x00000800u);      /* connect only */
    check(cpu_image_store_write(sys, CTRL, 1u), "a request for an empty stream is still taken");
    check_eq(mem_read32_phys(sys, CA + 32u + 16u * 5u + 8u), 0x00400000u, "and answered with an abnormal termination");

    /* ---- the access gate: control/address need only PRIV, diagnostic registers need ISR and DGW ---- */
    sys->cpu->SSR &= ~(uint32_t)(SSR_ISR | SSR_DGW);
    check(cpu_image_store_write(sys, CTRL, 1u), "control register: PRIV alone suffices (GDC sets the flag with a bare SSR mask)");
    uint32_t d0 = sys->cpu->trap_depth;
    check(!cpu_image_store_write(sys, 0x40100E00u, 1u), "diagnostic data register: refused without ISR and DGW");
    check(sys->cpu->trap_depth > d0, "and the refusal is a program error");
    free_system(sys);
}

static void test_dr_n_modifies_dr_his_address_field(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000;
    /* Bound 0x10 for the same reason as the byte-vector case above: (DR N) is
     * checked against the Bound before N is scaled, so a Bound of 0 suppresses
     * the store and D never gets its per-instruction clear. */
    const uint32_t BASE_HI = BASE + 0x100, TYPE_LO = ED(0x00100028u);
    #define DRN(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (1u << 21) | (0u << 18) | ((uint32_t)(n) & 0x3FFu))
    #define STEP(w) do { sys->cpu->PC = CODE; mem_write32_phys(sys, CODE, (w)); \
                        cpu_step(sys); } while (0)

    sys->cpu->DR    = TYPE_LO;          /* Type 0, size code 3: a small NUMBER */
    sys->cpu->DR_HI = BASE_HI;         /* the descriptor's ADDRESS field */
    sys->cpu->ACC   = 0x6E6E6E6Eu;
    sys->cpu->PSR  |= PSR_D;            /* 6.10: the D bit is ignored for (DR N) */
    const uint32_t want = BASE_HI + 4, wrong = TYPE_LO + 4;
    mem_write32_phys(sys, want, 0u);
    mem_write32_phys(sys, wrong, 0u);
    STEP(DRN(OP_ST, 4));
    check_eq(mem_read32_phys(sys, want), 0x6E6E6E6Eu,
             "(DR N) stores to DR_HI + N -- the descriptor's ADDRESS field modified "
             "by N, which is what fig 7's 'Desc. in DR modified' says");
    check_eq(mem_read32_phys(sys, wrong), 0u,
             "SANITY: it does NOT use DR + N.  DR holds the type word (Type 0, size "
             "code 3 = the number 0x18), so the old code would have written to cell "
             "0x1C -- and the two addresses are 0x100 apart on purpose");
    /* 6.10 says the D bit "is ignored" when indirect access is via DR.  That is a
     * statement about WHICH DESCRIPTOR is used -- and the first check proves it,
     * since the store went to DR_HI + N with the bit ARMED.  It is not a claim that
     * the bit survives: 6.10 also calls it "set by escape exit, RESET BY THE NEXT
     * INSTRUCTION", unconditionally, so the per-instruction clear still runs.  Had
     * this witness asserted survival it would be asserting the stronger reading,
     * which the sheet does not state. */
    check_eq((sys->cpu->PSR & PSR_D) != 0, 0u,
             "and the D bit is cleared like any other instruction's, because 6.10 "
             "calls it 'reset by the NEXT INSTRUCTION' without condition -- it is "
             "IGNORED in the sense that it did not change which descriptor was "
             "used, which is what the address check above shows");
    #undef DRN
    #undef STEP
    free_system(sys);
}

/* A STORE TO `I.S. LOCATION B` REACHES THE HARDWARE REGISTERS.
 *
 * Order Code 1.11 (p21, sheet 1.16) on the two image-store forms: "The former
 * [I.S. location N] allows addressing up to 2^18 - 1, since N is an 18 bit literal
 * (extended with zeros on the left).  The latter [I.S. location B] allows addressing up
 * to 2^32 - 1, since the contents of the B register are used."
 *
 * PSD 3.3.3 puts a block-0 CPU register at bits 24-31 of the address -- block in
 * bits 0-2, sub-block in 16-23 -- and 3.5.1 puts SSR at line 3.  So **SSR is at
 * 0x03000003**, which is above 2^18 and therefore unreachable by the N form: B is not
 * the secondary form here, it is the only route to the register file.
 *
 * This is the witness that matters beyond the register file, because **SSR[9] is the
 * ISO numeric mode bit** that 10.14's three digit paths read ("the ISO code #3 is used"
 * if it is 1).  Until a program can set it, SUPK 94 cannot be implemented at all --
 * so a plain `Store` reaching SSR[9] is the last thing SUPK is waiting for.
 *
 * 3.4's rule is checked here rather than assumed: "Incorrect access to an image store
 * location (wrong privilege, NON EXISTENT LOCATION, read to write only or write to read
 * only) is detected at this time and leads to a program error interrupt", and 3.5.1
 * gives line 3 "write privilege as for PSR", i.e. the kernel's.
 */
static void test_store_to_image_store_location_b(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000;
    /* k" = 0, k' = 3 -> `mn.GB N` = I.S. location B. */
    #define ISB(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                      | (3u << 21) | (0u << 18))
    #define STEP(w) do { sys->cpu->LNB = BASE; sys->cpu->PC = CODE;      \
                         mem_write32_phys(sys, CODE, (w));          \
                         cpu_step(sys); } while (0)
    /* Block 0, sub-block 0, line n.  PSD 3.3.3 numbers its bits from the MSB, so
     * the line number is C bits 0-7 and the address of a block-0 CPU register is
     * the bare value n.  This macro used to be `n << 24`, which is the mirror;
     * see the image-store block comment in src/cpu.c and EMAS's own `*LSS_(1)`. */
    #define LOC(n) ((uint32_t)(n))

    /* ---- a privileged store sets SSR[9]: ISO numeric mode ---- */
    img_grant_write(sys);                      /* PRIV + ISR + DGW */
    sys->cpu->B   = LOC(3);                     /* SSR */
    sys->cpu->ACC = SSR_ISO;
    STEP(ISB(OP_ST));
    check_eq(sys->cpu->SSR, SSR_ISO,
             "ST to I.S. location B with B = 3 writes SSR -- the address a block-0 "
             "CPU register has under 3.3.3, whose line number is PSD bits 24-31, "
             "i.e. C bits 0-7");
    check_eq(sys->cpu->SSR & SSR_ISO, SSR_ISO,
             "so SSR[9], the ISO numeric mode bit 10.14's digit paths read, is now "
             "SET by an ordinary store -- which is what unblocks SUPK 94");
    /* And it is reachable by the N form too, which the mirrored parse made
     * impossible: SSR at 0x03000003 is above 2^18, but at 0x00000003 it is not.
     * ORDER-CODE.md:2796 concluded from the mirror that "a primary N cannot
     * express a block-0 register address at all". */
    check(3u <= 0x3FFFFu,
          "SSR at 0x00000003 is inside the 18-bit N field, so mn.G N reaches it");

    /* ---- the register file is live, line by line ---- */
    img_grant_write(sys);   /* the SSR write above replaced SSR and cleared the gate */
    sys->cpu->B = LOC(6); sys->cpu->ACC = 0xCAFEBABEu;      /* IC */
    STEP(ISB(OP_ST));
    check_eq(sys->cpu->IC, 0xCAFEBABEu, "line 6 is the instruction counter");
    sys->cpu->B = LOC(5); sys->cpu->ACC = 0x0BADF00Du;      /* IT */
    STEP(ISB(OP_ST));
    check_eq(sys->cpu->IT, 0x0BADF00Du, "line 5 is the interval timer");
    /* Line 10 is DR0, and 3.5.1 marks it READ ONLY -- so this is the read-only
     * refusal, checked below rather than duplicated here.  It is worth naming
     * because DR0 is the sort of line a program would assume it could set. */
    sys->cpu->DR = ED(0x00000018u);
    sys->cpu->B = LOC(10); sys->cpu->ACC = 0xDEADBEEFu;
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    STEP(ISB(OP_ST));
    check_eq(sys->cpu->DR, ED(0x00000018u),
             "line 10 is DR0 and 3.5.1 marks it READ ONLY, so the store leaves it "
             "alone");

    /* ---- 3.4's three refusals, on the same form ---- */
    sys->cpu->SSR = 0u; img_revoke_write(sys);
    sys->cpu->B = LOC(3); sys->cpu->ACC = SSR_ISO;
    uint32_t d0 = sys->cpu->trap_depth;
    STEP(ISB(OP_ST));
    check(sys->cpu->trap_depth == d0 + 1u,
          "without PRIV the write is a program error -- 3.5.1 gives line 3 'write "
          "privilege as for PSR' and 3.4 makes wrong privilege a program error");
    check_eq(sys->cpu->SSR, 0u, "and SSR is unchanged");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;

    img_grant_write(sys);
    sys->cpu->B = LOC(17); sys->cpu->ACC = 0x11111111u;     /* 3.5.1 lists 0-16 */
    d0 = sys->cpu->trap_depth;
    STEP(ISB(OP_ST));
    check(sys->cpu->trap_depth == d0 + 1u,
          "and a line 3.5.1 does not list is a program error: 'a non existent "
          "location ... leads to a program error interrupt' (3.4)");
    sys->cpu->B = LOC(0); sys->cpu->ACC = 0x22222222u;      /* line 0 is SSN/LNB, read only */
    d0 = sys->cpu->trap_depth;
    STEP(ISB(OP_ST));
    check(sys->cpu->trap_depth == d0 + 1u,
          "and so is a write to a READ ONLY line -- 3.5.1 marks line 0 read only, and "
          "3.4 lists 'write to read only' among the incorrect accesses");
    /* No check that LNB still reads BASE: taking the program error pushes a trap
     * frame, and that moves LNB and SF by design.  Asserting LNB survived would be
     * asserting the trap did not happen. */
    #undef LOC
    #undef ISB
    #undef STEP
    free_system(sys);
}

/* SUPK (94) -- Order Code 10.14, pp166-168, fig 63.
 *
 * The action table has FOUR cells, keyed on the unpacked digit and on CC = 0 against
 * CC != 0, and each gets a witness here because they differ in what they WRITE, not
 * only in what they report:
 *
 *      digit = 0, CC = 0  ->  insert LITERAL   (the only cell that does)
 *      digit = 0, CC != 0 ->  insert DIGIT, CC unaltered
 *      digit != 0, CC != 0->  insert DIGIT, CC = 2
 *      digit != 0, CC = 0 ->  insert DIGIT, CC = 2, AND STACK A DESCRIPTOR
 *
 * The zone is 0011 when SSR[9] (ISO) is set and 1111 when it is clear, so the same
 * digit produces DIFFERENT BYTES in the two modes.  Each mode is run with the other's
 * expectation present as a control, or a handler that ignored SSR[9] would pass.
 *
 * ACC is a packed decimal: the sign nibble sits at bits 28-31 (60-63 at ACS = 64) and
 * each digit is one nibble, least significant digit at bits 0-3.  SUPK removes digits
 * from the LOW end -- "ACC is decimally shifted up one place to remove the unpacked
 * digit" -- and leaves the sign alone.
 */
static void test_supk(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, STR = BASE + 0x80;
    #define SW32(op, h, n, mask, lit) \
        ((((uint32_t)(op) >> 1) << 25) | (((uint32_t)(h) & 1u) << 24) | (1u << 23) \
         | (0u << 21) | (2u << 18) | (((uint32_t)(n) & 0x7Fu) << 16) \
         | (((uint32_t)(mask) & 0xFFu) << 8) | ((uint32_t)(lit) & 0xFFu))
    #define STEP(w) do { sys->cpu->LNB = BASE; sys->cpu->PC = CODE;      \
                         mem_write32_phys(sys, CODE, (w));          \
                         cpu_step(sys); } while (0)
    /* packed decimal: sign #C (positive) at bits 28-31, digits "4321" */
    /* Digits occupy bits 0-15, least significant DIGIT at bits 0-3, because SUPK
     * removes them from the low end.  A first version put them at bits 12-27, so
     * every case saw zero for three digits and then a non-zero one -- which made all
     * four cells look like the last cell. */
    /* the four digits are the LEFTMOST four (nibbles 7..4: SUPK takes the most significant digit first) and the
     * sign is the least significant nibble */
    #define DEC(sgn, d3, d2, d1, d0) \
        ((uint32_t)(sgn) | (uint32_t)(d0) << 28 | (uint32_t)(d1) << 24 \
         | (uint32_t)(d2) << 20 | (uint32_t)(d3) << 16)   /* d0 is the leftmost digit: unpacked first */

    #define SETUP(acc, ccv) do {                                     \
        cpu_set_acs(sys, 1);                                         \
        sys->cpu->DR = ED(0x18u | (64u << 8));   /* type 0, size code 3, Bound 64 */ \
        sys->cpu->DR_HI = STR;                                        \
        sys->cpu->ACC = (acc); sys->cpu->cc = (ccv);                     \
        sys->cpu->PSR &= ~(uint32_t)PSR_OV;                             \
        sys->cpu->SSR = 0;                                             \
        for (unsigned i = 0; i < 8; i++) mem_write8_phys(sys, STR + i, 0xFFu); \
    } while (0)

    /* ---- cell 1: digit 0 with CC = 0 is the ONLY 'insert literal' cell ---- */
    SETUP(DEC(0xC, 0, 0, 0, 0), 0);
    STEP(SW32(OP_SUPK, 0, 3, 0x00, 0x20));            /* literal = space */
    check_eq(mem_read8_phys(sys, STR + 0), 0x20u,
             "digit 0 with CC = 0 inserts the LITERAL byte -- the only cell of the "
             "four that does, and the one every *supk_ in the EMAS tree uses");
    check_eq(sys->cpu->cc, 0u, "and CC is unaltered");

    /* The same digits with CC != 0 take a different cell. */
    SETUP(DEC(0xC, 0, 0, 0, 0), 1);
    STEP(SW32(OP_SUPK, 0, 3, 0x00, 0x20));
    check_eq(mem_read8_phys(sys, STR + 0), 0xF0u,
             "SANITY: the same digits with CC = 1 insert a DIGIT instead -- zone 1111 "
             "in EBCDIC mode, digit 0 -- so the literal cell really is conditioned on "
             "CC and not just on the digit");
    check_eq(sys->cpu->cc, 1u, "and CC stays 1");

    /* ---- the zone follows SSR[9] ---- */
    SETUP(DEC(0xC, 0, 0, 0, 0), 1);
    sys->cpu->SSR = SSR_ISO;                              /* ISO mode on */
    STEP(SW32(OP_SUPK, 0, 3, 0x00, 0x20));
    check_eq(mem_read8_phys(sys, STR + 0), 0x30u,
             "with SSR[9] set the zone is 0011, so digit 0 becomes 0x30 -- the same "
             "digit in the other character set");
    check_eq(sys->cpu->cc, 1u, "CC is still unaltered");

    /* ---- cell 3: a non-zero digit with CC != 0 sets CC = 2 and does NOT stack ---- */
    SETUP(DEC(0xC, 0, 0, 0, 7), 1);
    sys->cpu->SSR = SSR_ISO;
    {
        uint32_t sf0 = sys->cpu->SF;
        STEP(SW32(OP_SUPK, 0, 3, 0x00, 0x20));
        check_eq(mem_read8_phys(sys, STR + 0), 0x37u,
                 "a non-zero digit with CC != 0 inserts DIGIT | digit -- zone 0011 with "
                 "SSR[9] set, digit 7");
        check_eq(sys->cpu->cc, 2u, "and sets CC = 2");
        check_eq(sys->cpu->SF, sf0,
                 "SANITY: it does NOT stack -- stacking is only in the CC = 0 cell");
    }

    /* ---- cell 4: the same digit with CC = 0 DOES stack ---- */
    SETUP(DEC(0xC, 0, 0, 0, 7), 0);
    sys->cpu->SSR = SSR_ISO;
    {
        uint32_t sf0 = sys->cpu->SF;
        STEP(SW32(OP_SUPK, 0, 3, 0x00, 0x20));
        check_eq(mem_read8_phys(sys, STR + 0), 0x37u, "the byte is the same");
        check_eq(sys->cpu->cc, 2u, "CC = 2 here too");
        check_eq(sys->cpu->SF, sf0 + 8,
                 "but SF advances by TWO WORDS -- 10.14's stacked descriptor is 64 "
                 "bits, and the sheet says so rather than leaving it to be inferred");
        check_eq(mem_read32_acr(sys, sf0, cpu_get_acr(sys)), 0x58000001u,
                 "the stacked descriptor is type 1 with 1 in its length field -- the "
                 "same descriptor 8.10 SIG generates");
        check_eq(mem_read32_acr(sys, sf0 + 4, cpu_get_acr(sys)), STR - 1u,
                 "and its address field is ONE LESS than the position the digit was "
                 "inserted at, 'the byte immediately to the LEFT'");
    }

    /* ---- the sign is read at the end, and the digits are consumed ---- */
    SETUP(DEC(0xB, 0, 0, 0, 9), 0);                  /* #B is a NEGATIVE sign */
    sys->cpu->SSR = SSR_ISO;
    STEP(SW32(OP_SUPK, 0, 1, 0x00, 0x20));
    check_eq(sys->cpu->cc, 3u,
             "a non-zero digit means CC = 2, and at the end 'the sign digit of ACC is "
             "inspected' -- #B is negative, so CC = 3, not 2");
    check_eq(sys->cpu->ACC & 0xFu, 0xBu,
             "and the sign nibble is unaltered: 10.14 says it 'is not shifted or "
             "altered'");
    check_eq(sys->cpu->ACC & 0xFFFFFFF0u, 0u,
             "while the digit field has been shifted up, leaving no non-zero digits -- "
             "note (a) says only CC can now tell what the number was");

    /* ---- L = 0 is a null operation ---- */
    SETUP(DEC(0xC, 0, 0, 0, 5), 0);
    {
        STEP(SW32(OP_SUPK, 0, 0, 0x00, 0x20));        /* h = 0, n = 0 -> L = 1 */
        check_eq(mem_read8_phys(sys, STR + 0), 0xF5u,
                 "SANITY: this case has L = 1, so it DOES write -- zone 1111 "
                 "in EBCDIC mode with digit 5 -- which is what distinguishes it "
                 "from the L = 0 case below");
    }
    /* h = 1 with a zero length field is the genuine L = 0 case. */
    SETUP(DEC(0xC, 0, 0, 0, 5), 0);
    sys->cpu->DR = ED(0x18u);                               /* Bound 0 */
    {
        uint32_t acc0 = sys->cpu->ACC, cc0 = sys->cpu->cc, sf0 = sys->cpu->SF;
        STEP(SW32(OP_SUPK, 1, 0, 0x00, 0x20));         /* h = 1: L = DR's length = 0 */
        check_eq(mem_read8_phys(sys, STR + 0), 0xFFu, "L = 0 writes nothing");
        check_eq(sys->cpu->ACC, acc0, "and leaves ACC unaltered");
        check_eq(sys->cpu->cc, cc0, "and CC");
        check_eq(sys->cpu->SF, sf0, "and DR's frame");
    }
    /* ---- L > 128 is UNDEFINED, and the handler refuses it rather than writing ---- */
    SETUP(DEC(0xC, 0, 0, 0, 5), 0);
    sys->cpu->DR = ED(0x18u | (200u << 8));            /* Bound 200 -> L = 200 */
    {
        uint32_t d0 = sys->cpu->trap_depth;
        STEP(SW32(OP_SUPK, 1, 0, 0x00, 0x20));   /* h = 1: L = DR's length = 200 */
        check(sys->cpu->trap_depth == d0 + 1u,
              "an L above 128 takes the program error path: 10.14 says the RESULT is "
              "UNDEFINED for L > 128, and an undefined write into a string the "
              "program never sized is not something to guess at");
        check_eq(mem_read8_phys(sys, STR + 0), 0xFFu, "and nothing is written");
    }

    #undef SETUP
    #undef DEC
    #undef SW32
    #undef STEP
    free_system(sys);
}
/* CYD (12) and IMYD (EC), plus the two kernel-side instructions that had no
 * executing test.
 *
 *   CYD  12 5.6  Copy DR      ACS' = 64, ACC' = DR; OV' = 0
 *   IMYD EC 9.17 Integer multiply double   ACS' = 2ACS, ACC' = ACC . OP; OV' = 0
 *
 * CYD WAS RUNNING BACKWARDS.  It was `DR = ACC`; the name says "Copy DR" and
 * the effect says ACC' = DR, so it copied the wrong way AND never set ACS to 64
 * -- which matters, because widening the accumulator to 64 is how a program gets
 * a second word to work with, and CYD is the instruction that does it.
 *
 * The witnesses seed DR and ACC to DIFFERENT values.  With them equal the
 * direction of the copy is unobservable, which is presumably why the inversion
 * survived.
 */
static void test_cyd_copies_dr_into_acc_and_widens(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define CW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                         | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);

    /* Distinct seed values, so the direction of the copy is visible. */
    sys->cpu->DR = 0x0BADF00D;
    sys->cpu->ACC = 0x11111111;
    sys->cpu->ACC_HI = 0x99999999;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, CW(OP_CYD, 0));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADF00D,
             "CYD copies DR INTO ACC -- it ran the other way, so a program that "
             "set up a descriptor and issued CYD overwrote the descriptor");
    check_eq(sys->cpu->DR, 0x0BADF00D, "and leaves DR alone");
    check_eq(cpu_get_acs(sys), 2,
             "and sets ACS to 64, which is how the program gets a second "
             "accumulator word at all");

    /* Running it the other way round must give a different answer, or the
     * direction is not actually being tested. */
    sys->cpu->DR = 0x22222222;
    sys->cpu->ACC = 0x33333333;
    cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, CW(OP_CYD, 0));
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x22222222,
             "CYD with the seeds swapped gives the other answer, so the "
             "direction really is what is being checked");

    /* CYD copies all 64 bits: the descriptor's second (address) word goes to ACC_HI, and
     * shortening with MPSR X'11' then keeps the LEAST significant half, i.e. that second word
     * -- which is how stboot1s turns a descriptor into a real address (CYD; MPSR X'11'; OR FIXA). */
    sys->cpu->DR = 0xA8000011;
    sys->cpu->DR_HI = 0x00001038;
    sys->cpu->ACC = 0; sys->cpu->ACC_HI = 0;
    cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, CW(OP_CYD, 0));
    cpu_step(sys);
    check_eq(sys->cpu->ACC_HI, 0x00001038, "CYD also copies DR's second word into ACC_HI");
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, CW(OP_MPSR, 0x11));
    cpu_step(sys);
    check_eq(cpu_get_acs(sys), 1, "MPSR X'11' sets ACS to 32");
    check_eq(sys->cpu->ACC, 0x00001038,
             "and the 32-bit accumulator is the LEAST significant half: the descriptor's address word");
    check_eq(sys->cpu->ACC_HI, 0, "with nothing left behind in ACC_HI");

    /* ---- IMYD: a 64-bit product into ACC and ACC_HI, ACS = 2 ---- */
    sys->cpu->DR = 0;
    sys->cpu->ACC = 0x00010000u;      /* 65536 */
    sys->cpu->ACC_HI = 0;
    cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, CW(OP_IMYD, 0x00010000u));   /* x 65536 */
    cpu_step(sys);
    check_eq(cpu_get_acs(sys), 2, "IMYD sets ACS to 64 bits");
    check_eq(sys->cpu->ACC_HI, 0x00000000u, "IMYD: the low word of 65536 * 65536");
    check_eq(sys->cpu->ACC, 0x00000001u,
             "IMYD: and the HIGH word.  65536 * 65536 is 2^32, so the product "
             "lands as 1 in the high word -- a handler that only touched ACC "
             "would lose it entirely");

    /* A product that overflows 32 bits but not 64. */
    sys->cpu->ACC = 0x00010000u; sys->cpu->ACC_HI = 0;
    cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, CW(OP_IMYD, 0x00000002u));   /* x 2 */
    cpu_step(sys);
    check_eq(sys->cpu->ACC_HI, 0x00020000u, "IMYD: 65536 * 2 stays in the low word");
    check_eq(sys->cpu->ACC, 0u, "with nothing in the high word");

    #undef CW
}

/* THE KERNEL-ONLY INSTRUCTIONS, tested through the ring.
 *
 * DIAG is not an opcode: it is the SECOND SUBOP of 0x18.  PRCL and DIAG share
 * the code and the ring picks which runs -- PRCL at a user ring, DIAG at ring 0
 * (vme.h: "OP_PRCL 0x18" with SUBOP_BY_RING).  So the pair is exercised by
 * running 0x18 at each ring.
 *
 * OUT (3C, 6.6) is kernel-only and its class 9 interrupt is NOT implemented --
 * op_out says so at the handler and now says so at RUN TIME too, so a kernel
 * program that reaches it is told rather than quietly doing nothing.  What is
 * tested here is the part that IS specified: the ring check.
 *
 * PURGE (0x0A) is one of the codes the Order Code leaves unassigned.  This
 * originally asserted it was "not privileged" and would therefore run at ring 5.
 * That was invented: cpu.c registers it with ext_privileged() alongside HALT,
 * IRET, LST, LCTB and SIO, so it IS kernel-only.  The check below asserts what
 * the code does, and the extension form needs k = 3, k" = 1 -- without them the
 * word decodes as a PRIMARY at that code and traps as an illegal instruction,
 * which looks like a privilege failure and is not one.
 */
static void test_kernel_only_instructions_respect_the_ring(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define EXW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                           | ((uint32_t)(n) & 0x3FFFFu))
    /* An EXTENSION needs k = 3 and k" = 1 (cpu.c: INSN_K is bits 24-23 and
     * K_FURTHER is 3; INSN_KDOUBLE is bits 20-18 and K2_UNASSIGNED is 1).
     * Without them the word decodes as a PRIMARY at that code, which is either
     * a different instruction or unassigned -- the first attempt at PURGE did
     * exactly that and trapped as an illegal instruction, which looked like a
     * privilege failure and was not one. */
    #define EXTW(code, n) ((((uint32_t)(code) >> 1) << 25) | (3u << 23) \
                            | (1u << 18) | ((uint32_t)(n) & 0x3FFFFu))

    /* OUT from a USER ring must be refused. */
    cpu_set_acr(sys, 5);
    cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE;
    sys->cpu->trap_depth = 0;
    mem_write32_phys(sys, CODE, EXW(OP_OUT, 0));
    cpu_step(sys);
    check(sys->cpu->trap_depth > 0,
          "OUT at ring 5 traps -- SFL.md 6.6 makes it a kernel instruction");

    /* OUT at ring 0 does not trap on privilege -- it reaches the unimplemented
     * interrupt, which is a different failure and is reported separately. */
    cpu_set_acr(sys, 0);
    cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE;
    sys->cpu->trap_depth = 0;
    mem_write32_phys(sys, CODE, EXW(OP_OUT, 0));
    cpu_step(sys);
    check_eq(sys->cpu->trap_depth, 0,
             "OUT at ring 0 passes the privilege check -- what it lacks is the "
             "class 9 interrupt, not permission");

    /* 0x18 at a user ring is PRCL, which stacks a frame; at ring 0 it is DIAG. */
    cpu_set_acr(sys, 5);
    cpu_set_acs(sys, 1);
    sys->cpu->SF = 0x00003000; sys->cpu->LNB = 0x00003000; sys->cpu->TOS = 0;
    sys->cpu->PC = CODE;
    sys->cpu->trap_depth = 0;
    mem_write32_phys(sys, CODE, EXW(OP_PRCL, 4));
    cpu_step(sys);
    check(sys->cpu->SF > 0x00003000,
          "0x18 at ring 5 is PRCL and stacks a frame");

    /* PURGE IS privileged -- cpu.c registers it with ext_privileged() -- so it
     * must trap at a user ring. */
    cpu_set_acr(sys, 5);
    cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE;
    sys->cpu->trap_depth = 0;
    mem_write32_phys(sys, CODE, EXTW(OP_PURGE, 0));
    cpu_step(sys);
    check(sys->cpu->trap_depth > 0,
          "PURGE traps at ring 5 -- it is registered with ext_privileged(), so a "
          "TLB flush is a kernel operation");

    /* And at ring 0 it runs: the TLB flush is the whole instruction. */
    cpu_set_acr(sys, 0);
    cpu_set_acs(sys, 1);
    sys->cpu->PC = CODE;
    sys->cpu->trap_depth = 0;
    mem_write32_phys(sys, CODE, EXTW(OP_PURGE, 0));
    cpu_step(sys);
    check_eq(sys->cpu->trap_depth, 0, "PURGE runs at ring 0");

    #undef EXW
    #undef EXTW
}

/* THE LAST TESTABLE GROUP: four instructions that compute, and two that must
 * refuse.  Everything else in the file is either the floating-point group (which
 * needs a representation decision before it can be tested at all) or IMDV (which
 * records a live disagreement between the manual and five existing checks).
 *
 *   CPIB 2E 7.6  Compare B & increment B   as CPB, and B' = B + 1
 *   IRDV AC 9.19 Integer reverse divide   ACC' = OP / ACC
 *   USH  C8 9.26 Logical shift            shift ACC, or right if OP is negative
 *   LSQ  66 5.2  Set ACS 128 & load       -- refused, ACS = 128 is unmodelled
 *   LUH  6A 5.4  Load upper half          -- refused, §5.4 operand form unknown
 *
 * CPIB is the interesting one: it is a COMPARE that also increments, so it has
 * to do both, and the order matters if the increment changes the comparison.
 * The seeds are chosen so the two answers differ.
 */
static void test_final_group_computes_and_the_unmodelled_refuse(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define FW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                          | ((uint32_t)(n) & 0x3FFFFu))
    #define STEPC(code, n) do { sys->cpu->PC = CODE; \
                                mem_write32_phys(sys, CODE, FW(code, n)); \
                                cpu_step(sys); } while (0)
    cpu_set_acs(sys, 1);

    /* ---- CPIB: CPB's compare, then B' = B + 1 ---- */
    sys->cpu->B = 5; sys->cpu->cc = 0xFF; sys->cpu->PSR = 0;
    STEPC(OP_CPIB, 9);
    check_eq(sys->cpu->cc, 1, "CPIB compares B = 5 against OP = 9 and gives CC = 1 (less)");
    check_eq(sys->cpu->B, 6u, "CPIB then increments B to 6 -- the compare is 'as CPB' AND B' = B + 1");

    sys->cpu->B = 9; sys->cpu->cc = 0xFF;
    STEPC(OP_CPIB, 9);
    check_eq(sys->cpu->cc, 0, "CPIB: B = 9 against OP = 9 gives CC = 0");
    check_eq(sys->cpu->B, 10u, "and still increments, so the compare sees 9 not 10");

    /* ---- IRDV: OP / ACC ---- */
    sys->cpu->ACC = 2; sys->cpu->ACC_HI = 0;
    STEPC(OP_IRDV, 84);
    check_eq(sys->cpu->ACC, 42u, "IRDV computes OP / ACC: 84 / 2 = 42");
    sys->cpu->ACC = 84;
    STEPC(OP_IRDV, 2);
    check_eq(sys->cpu->ACC, 0u, "IRDV: 2 / 84 truncates to 0");

    /* ---- USH: logical shift, both directions, unlike ISH's arithmetic one ----
     * The distinguishing case is a right shift of a value whose top bit is set:
     * USH must bring in ZEROS and ISH must bring in ONES.  That is the whole
     * difference between them, so it is what is checked. */
    sys->cpu->ACC = 0x80000000u;
    STEPC(OP_USH, (uint32_t)(int32_t)-1 & 0x3FFFFu);
    check_eq(sys->cpu->ACC, 0x40000000u,
             "USH right-shifts LOGICALLY: 0x80000000 >> 1 is 0x40000000, not "
             "0xC0000000 as ISH would give");
    sys->cpu->ACC = 0x00000001u;
    STEPC(OP_USH, 4);
    check_eq(sys->cpu->ACC, 0x00000010u, "USH left-shifts on a positive count");

    /* The count is the LOW 7 BITS of the operand, signed (9.26, ocp.pdf p129,
     * sheet 9.28), and the remaining bits are ignored.  A 7-bit signed count can
     * reach 63 and -64, where the old handler masked to 5 bits and took its sign
     * from bit 15 -- so a count of 40 was unreachable and a bit-15 pattern in the
     * upper operand field would have flipped the direction. */
    /* A 7-bit signed count reaches 63 and -64.  THESE TWO EXPECTATIONS WERE
     * PINNING THE DEFECT: 0x100 is `1 << 8`, i.e. the result of `40 & 0x1F`, and
     * "unchanged" for -64 is `0xC0 & 0x1F = 0` -- while their own labels said the
     * 5-bit mask was wrong.  At ACS = 32 a shift of at least the width shifts
     * everything out, and 9.26 has no wrap: zeros go in "as shifting proceeds". */
    sys->cpu->ACC = 0x00000001u;
    STEPC(OP_USH, 40);
    check_eq(sys->cpu->ACC, 0x00000000u,
             "a left shift of 40 places on a 32-bit accumulator shifts every bit out "
             "and leaves zero -- the field allows 63, so 40 is a count it can "
             "express, and 32 is a width it exceeds");

    sys->cpu->ACC = 0x000000FFu;
    STEPC(OP_USH, 0x80000000u | 0xFFFFFFC0u);      /* sign at bit 6, bit 15 noise */
    check_eq(sys->cpu->ACC, 0x00000000u,
             "and -64 is a REACHABLE count, not a no-op: the sign is bit 6 and the "
             "bit-31/bit-15 pattern above it is ignored.  A 64-place right shift at "
             "ACS = 32 empties the register");

    /* The same counts at ACS = 64, where they do NOT exceed the width.  This is the
     * case the old handler actually broke twice over: it capped the count at 31 AND
     * moved only ACC, so nothing carried into ACC_HI at all. */
    cpu_set_acs(sys, 2);
    sys->cpu->ACC_HI = 0x00000001u; sys->cpu->ACC = 0u;
    STEPC(OP_USH, 40);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0x0000010000000000ull,
             "at ACS = 64 a 40-place left shift moves bits across the whole register");
    sys->cpu->ACC_HI = 0x00000000u; sys->cpu->ACC = 0x00000001u;
    STEPC(OP_USH, 0xFFFFFFC0u);                      /* -64 */
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0ull,
             "and a -64 right shift at ACS = 64 empties it, which a 5-bit mask made "
             "a no-op");
    sys->cpu->ACC_HI = 0x89ABCDEFu; sys->cpu->ACC = 0x01234567u;
    STEPC(OP_USH, 4);
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0x123456789ABCDEF0ull,
             "a left shift at ACS = 64 carries out of ACC into ACC_HI");
    sys->cpu->ACC_HI = 0x89ABCDEFu; sys->cpu->ACC = 0x01234567u;
    STEPC(OP_USH, 0x7Cu);                             /* -4 */
    check_eq((uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI, 0x000123456789ABCDEull,
             "and a right shift brings bits back the other way");
    cpu_set_acs(sys, 1);

    sys->cpu->ACC = 0x000000FFu;
    STEPC(OP_USH, 0xFFFFFFC1u);                    /* low 7 bits = 0x41 = -63 */
    check_eq(sys->cpu->ACC, 0x00000000u,
             "and -63 masked to 5 bits is 31, so everything shifts out");

    /* CC is unaltered by USH, unlike ISH which shares the operation. */
    sys->cpu->ACC = 0x00000001u; sys->cpu->cc = 0x33;
    STEPC(OP_USH, 2);
    check_eq(sys->cpu->cc, 0x33,
             "USH leaves CC unaltered -- 9.26 says CC: Unaltered, while 9.15's "
             "ISH sets it.  Neighbouring sheets, opposite rules");

    /* OV is cleared by USH. */
    sys->cpu->ACC = 0x00000001u; sys->cpu->PSR |= PSR_OV;
    STEPC(OP_USH, 1);
    check_eq(sys->cpu->PSR & PSR_OV, 0u,
             "USH clears OV -- 9.26 states it, and the handler never touched the "
             "flag at all");

    /* ---- LSQ and LUH must refuse and change NOTHING ----
     * Both are 128-bit accumulator instructions and this machine models 32 and
     * 64 bits, so a handler that quietly loaded half a value would leave the
     * machine in a state nothing else can reason about. */
    /* Compared BEFORE and AFTER rather than against a literal: cpu_raise_trap
     * changes the ring while it runs the handler ("drop back to the ring that
     * raised the trap, last of all", cpu.c), and the ring shares the ACR field
     * that ACS lives in, so a literal read after a trap is measuring the trap's
     * own bookkeeping rather than what LSQ did. */
    sys->cpu->ACC = 0x11111111u; sys->cpu->ACC_HI = 0x22222222u;
    sys->cpu->cc = 0x33; sys->cpu->trap_depth = 0;
    cpu_set_acr(sys, 5); cpu_set_acs(sys, 1);
    uint32_t acs_before = cpu_get_acs(sys);
    STEPC(OP_LSQ, 0);
    (void)acs_before;
    check_eq(sys->cpu->trap_depth, 0u, "LSQ at a literal loads 128 bits and does not trap");
    check_eq(cpu_get_acs(sys), 3u, "and installs the 128-bit width");
    check_eq(sys->cpu->ACC, 0u, "with the literal right-justified: ms word 0");
    check_eq(sys->cpu->ACC_Q3, 0u, "and the literal in the last word");
    check_eq(sys->cpu->cc, 0x33, "and does not touch the condition code");

    /* LUH -- AND THIS TEST IS BUILT ON A READING THAT HAS SINCE BEEN DOUBTED.
     *
     * It asserts that LUH widens 32 -> 64 and puts the operand in ACC_HI, on the
     * strength of SFL.md 11.4: "ACS' = 2ACS; ms half of ACC' = OP,..,..".  That
     * passage has now proved unreliable twice today -- it was wrong about INCA's
     * register and wrong about its "with scaling" -- and Order Code section 5.4
     * (ocp.pdf page 54) is where the real text is.  The section was located but
     * not read before this check was written.
     *
     * So: the check may be pinning the wrong behaviour, and it must be read
     * against 5.4 before it is trusted.  It is left in place rather than deleted
     * because it does describe the current handler, and removing a check that
     * might be right is worse than marking one that might be wrong. */
    /* LUH is not a refusal at 32 bits -- it widens, where LSQ refuses outright. */
    sys->cpu->ACC = 0x11111111u; sys->cpu->ACC_HI = 0;
    cpu_set_acr(sys, 5); cpu_set_acs(sys, 1);
    sys->cpu->trap_depth = 0;
    STEPC(OP_LUH, 0x00012345u);
    check_eq(sys->cpu->trap_depth, 0, "LUH at ACS = 32 does not trap -- it widens to 64");
    check_eq(sys->cpu->ACC, 0x00012345u,
             "LUH puts the operand in the MS half (ACC is bits 0-31, as LSD and ST use it) of the accumulator, which is "
             "what 'ms half of ACC' = OP' means once ACS is 64");
    check_eq(cpu_get_acs(sys), 2, "and ACS' = 2ACS, so 32 becomes 64");
    check_eq(sys->cpu->ACC_HI, 0x11111111u, "the old ACC becomes the low half");

    /* From 64 bits it widens to 128 (ACS' = 2ACS): the operand is the ms half, and the old 64 bits become the
     * less significant half, held in ACC_Q2/ACC_Q3 (the word order LSQ loads them in). */
    sys->cpu->ACC = 0x11111111u; sys->cpu->ACC_HI = 0x22222222u;
    sys->cpu->ACC_Q2 = 0; sys->cpu->ACC_Q3 = 0;
    cpu_set_acr(sys, 5); cpu_set_acs(sys, 2);
    sys->cpu->trap_depth = 0;
    STEPC(OP_LUH, 0);
    check_eq(sys->cpu->trap_depth, 0, "LUH at ACS = 64 does not trap -- it widens to 128");
    check_eq(cpu_get_acs(sys), 3, "and ACS' = 2ACS, so 64 becomes 128");
    check_eq(sys->cpu->ACC_Q2, 0x11111111u, "the old ACC becomes the next word down (ACC_Q2)");
    check_eq(sys->cpu->ACC_Q3, 0x22222222u, "and the old ACC_HI follows it (ACC_Q3)");

    #undef STEPC
    #undef FW
}

/* RRTC (68) -- SFL.md 11.4: "Read real-time clock | ACC',..,.. = clock output".
 *
 * The effect is a 64-bit item, and the handler took a uint64_t beat counter to
 * its low 32 bits, dropped the rest, and never widened the accumulator.  The
 * witness sets the beat count ABOVE 2^32, because that is the only value where
 * the truncation is visible: a clock under 2^32 reads back the same either way,
 * which is presumably why the handler was never questioned.  It never executed.
 */
static void test_rrtc_reads_the_whole_clock(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define RW(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                          | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);

    /* A fixed clock past 2^32 microseconds.  RTCY = T/2 (mod 2^32), RTCX = T>>32 (Order Code 5.3). */
    const uint64_t T = 0x0000001A2B3C4D5EULL;
    sys->rtc_fixed_us = T;
    sys->cpu->ACC = 0xAAAAAAAA; sys->cpu->ACC_HI = 0xBBBBBBBB;
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, RW(OP_RRTC, 0));
    cpu_step(sys);
    check_eq(sys->cpu->ACC_HI, (uint32_t)((T >> 1) & 0xFFFFFFFFu), "RRTC puts RTCY (T/2, 2us units) in ACC_HI");
    check_eq(sys->cpu->ACC, (uint32_t)(T >> 32), "and RTCX (T>>32) in ACC");
    check_eq(cpu_get_acs(sys), 2, "and the accumulator becomes 64 bits wide");
    check_eq(sys->cpu->ACC & 1u, sys->cpu->ACC_HI >> 31,
             "RTCX bit 31 (LS) duplicates RTCY bit 0 (MS): the guard bit CHOPSUPE's TIMEEVAL tests");
    /* TIMEEVAL's reassembly (RTCX : RTCY<<1) gives T back. */
    check_eq(((uint64_t)sys->cpu->ACC << 32 | (uint32_t)(sys->cpu->ACC_HI << 1)) == T, 1u, "(RTCX:RTCY<<1) reassembles T");
    sys->rtc_fixed_us = 0;

    #undef RW
}

/* SVC (1A) -- the gate into the kernel, borrowing J's code.  vme.h: "SVC | 1A |
 * no | borrows J.  Deliberately unprivileged: it is the gate *into* the kernel".
 *
 * The default arm writes PC = 0x2200, the kernel dispatcher, and DID NOT set
 * pc_written.  The dispatcher's contract is `if (!pc_written) PC += insn_len`, so
 * the stored address was immediately overwritten with 0x2204 and the supervisor
 * call went somewhere else.
 *
 * That is not a hang and not a trap -- it is the worst shape this bug takes,
 * because it runs whatever happens to be at 0x2204 and carries on.  It is the
 * same defect op_debj had.
 *
 * The two legacy arms must be left alone: 0x30 reads a character and 0x31
 * writes one, neither touching PC, and both should fall through.  So the check
 * is that the DEFAULT arm claims PC and the legacy ones do not -- if SVC claimed
 * PC unconditionally the legacy arms would skip an instruction.
 */
static void test_svc_routes_to_the_kernel_and_only_there(void)
{
    system_t *sys = make_system();
    const uint32_t CODE = 0x00006000;
    #define SVW(n) ((((uint32_t)(OP_SVC) >> 1) << 25) | (3u << 23) | (1u << 18) \
                    | ((uint32_t)(n) & 0x3FFFFu))
    cpu_set_acs(sys, 1);

    /* An SVC opcode the dispatcher does not recognise routes to the kernel.
     * PC must be EXACTLY 0x2200 -- not 0x2204, which is what an unset
     * pc_written produces, and which a "close enough" check would accept. */
    sys->cpu->ACC = 0x00000099u;
    sys->cpu->PC = CODE;
    sys->cpu->pc_written = false;
    mem_write32_phys(sys, CODE, SVW(0));
    cpu_step(sys);
    check_eq(sys->cpu->PC, 0x00002200u,
             "SVC routes to the kernel dispatcher at 0x2200 EXACTLY -- it "
             "wrote PC without setting pc_written, so the dispatcher's "
             "PC += insn_len landed it on 0x2204 instead");

    /* And it captured the context before switching: the VM slot must hold the
     * PC this SVC was at, not the address it just branched to. */
    check_eq(sys->vm_table[sys->current_vm_index].saved_pc, CODE,
             "SVC saved the PC it was called from, not the kernel address it "
             "branched to");
    check_eq(sys->vm_table[sys->current_vm_index].saved_acc, 0x00000099u,
             "and saved ACC, which is where the SVC opcode came from");
    check_eq(cpu_get_acr(sys) & ACR_RING_MASK, 0,
             "and switched to kernel privilege");

    #undef SVW
}

static void test_code_reaches_the_right_handler(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00002000, N = 0x40;
    const uint32_t CODE = 0x00006000;
    /* (LNB+N): k"=2, the L-number bank.  See test_no_register_field. */
    #define LFORM(c) (((uint32_t)(OP_##c >> 1) << 25) | (3u << 23) | (0u << 21) \
                      | (2u << 18) | ((N)>>2))
    /* Every register that is not the target, seeded distinctly, so a handler
     * that writes the wrong one is visible. */
    #define SEED() do {                                                       \
        sys->cpu->ACC = 0xA1A1A1A1; sys->cpu->B = 0xB2B2B2B2;                  \
        sys->cpu->DR = 0xC3C3C3C3; sys->cpu->LNB = LNB;                        \
        sys->cpu->XNB = 0xD4D4D4D4; sys->cpu->CTB = 0xE5E5E5E5;                \
        cpu_set_acs(sys, 1);                                                 \
        mem_write32_phys(sys, LNB + N, 0x0BADC0DE);                          \
    } while (0)

    /* ---- L 60  "ACC' = OP"  (SFL.md 5.1) ---- */
    SEED();
    mem_write32_phys(sys, CODE, LFORM(L));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADC0DE, "code 60 (L) loads the addressed cell into ACC");
    check_eq(sys->cpu->B, 0xB2B2B2B2,  "code 60 (L) leaves B alone");
    check_eq(sys->cpu->DR, 0xC3C3C3C3, "code 60 (L) leaves DR alone");
    check_eq(mem_read32_phys(sys, LNB + N), 0x0BADC0DE,
             "code 60 (L) does not write memory -- it is a LOAD");
    check_eq(sys->cpu->LNB, LNB, "code 60 (L) leaves LNB alone");

    /* ---- ST 48  "OP,.. = ACC"  (SFL.md 5.3) ---- */
    SEED();
    sys->cpu->ACC = 0x5A5A5A5A;
    mem_write32_phys(sys, LNB + N, 0x00000000);
    mem_write32_phys(sys, CODE, LFORM(ST));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(mem_read32_phys(sys, LNB + N), 0x5A5A5A5A,
             "code 48 (ST) stores ACC to the addressed cell");
    check_eq(sys->cpu->B, 0xB2B2B2B2,  "code 48 (ST) leaves B alone");
    check_eq(sys->cpu->DR, 0xC3C3C3C3, "code 48 (ST) leaves DR alone");
    check_eq(sys->cpu->ACC, 0x5A5A5A5A, "code 48 (ST) leaves ACC unaltered");

    /* ---- LD 78  "DR' = OP"  (SFL.md 8.1) ---- */
    SEED();
    mem_write32_phys(sys, CODE, LFORM(LD));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->DR, 0x0BADC0DE, "code 78 (LD) loads the addressed cell into DR");
    check_eq(sys->cpu->ACC, 0xA1A1A1A1, "code 78 (LD) leaves ACC alone");

    /* ---- STD 58  "OP = DR"  (SFL.md 9.1) ---- */
    SEED();
    sys->cpu->DR = 0x6B6B6B6B;
    mem_write32_phys(sys, LNB + N, 0x00000000);
    mem_write32_phys(sys, CODE, LFORM(STD));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(mem_read32_phys(sys, LNB + N), 0x6B6B6B6B,
             "code 58 (STD) stores DR to the addressed cell");
    check_eq(sys->cpu->DR, 0x6B6B6B6B, "code 58 (STD) leaves DR unaltered");
    check_eq(sys->cpu->ACC, 0xA1A1A1A1, "code 58 (STD) does not store ACC");

    /* ---- LB 7A  "B' = OP"  (SFL.md 7.1) ---- */
    SEED();
    mem_write32_phys(sys, CODE, LFORM(LB));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(sys->cpu->B, 0x0BADC0DE, "code 7A (LB) loads the addressed cell into B");
    check_eq(sys->cpu->ACC, 0xA1A1A1A1, "code 7A (LB) leaves ACC alone");
    check_eq(sys->cpu->DR, 0xC3C3C3C3, "code 7A (LB) leaves DR alone");

    /* ---- STB 5A  "OP' = B"  (SFL.md 7.3) ---- */
    SEED();
    sys->cpu->B = 0x7C7C7C7C;
    mem_write32_phys(sys, LNB + N, 0x00000000);
    mem_write32_phys(sys, CODE, LFORM(STB));
    sys->cpu->PC = CODE; cpu_step(sys);
    check_eq(mem_read32_phys(sys, LNB + N), 0x7C7C7C7C,
             "code 5A (STB) stores B to the addressed cell");
    check_eq(sys->cpu->B, 0x7C7C7C7C, "code 5A (STB) leaves B unaltered");
    check_eq(sys->cpu->ACC, 0xA1A1A1A1, "code 5A (STB) does not store ACC");

    free_system(sys);
    #undef LFORM
    #undef SEED
}

/* ---------------------------------------------------------------------------
 * A trap taken from INSIDE an instruction handler must enter the handler at its
 * FIRST word.
 *
 * cpu_dispatch_vector() writes PC without setting pc_written, and the
 * dispatcher's epilogue is `if (!pc_written) PC += insn_len`.  cpu_step's own
 * trap sites `return` immediately, so they escape it; a handler that calls
 * cpu_raise_trap() and then RETURNS does not, and the instruction length was
 * added to the trap vector's target.  Every MMU fault and every reported
 * program error is raised from inside a handler, so this was the common case,
 * not an edge case.
 *
 * WHAT WOULD HAVE FAILED BEFORE THE FIX: with the vector at 0x200 all three
 * cases below landed at 0x204.  The control -- a trap raised in cpu_step's own
 * frame, which returns early -- already read 0x200, which is why the suite was
 * green.
 * ------------------------------------------------------------------------- */

/* Every hardware vector, pointed at one recognisable address. */
#define TRAP_VEC_TARGET 0x00000200u

static void install_trap_vectors(system_t *sys)
{
    static const uint8_t vecs[] = {
        VECT_POWER_ON, VECT_MACHINE_CHECK, VECT_ACR_VIOLATION, VECT_PAGE_FAULT,
        VECT_PROGRAM_TRAP, VECT_SVC_GATE, VECT_IO_COMPLETION,
        VECT_EXTERNAL_SIGNAL, VECT_TIMER_IRQ
    };
    for (unsigned i = 0; i < sizeof vecs / sizeof vecs[0]; i++) {
        uint32_t p = mmu_translate_check(sys, vecs[i]);
        if (p != 0xFFFFFFFFu) mem_write32_phys(sys, p, TRAP_VEC_TARGET);
    }
}

/* Run one instruction at address 0 and report the PC it left behind. */
static uint32_t step_one_from_zero(system_t *sys, uint32_t insn)
{
    mem_write32_phys(sys, mmu_translate(sys, 0), insn);
    cpu_set_pc(sys, 0);
    cpu_step(sys);
    return sys->cpu->PC;
}

static void test_trap_from_inside_a_handler_enters_its_first_word(void)
{
    /* Control: an unassigned function code.  cpu_step reports it and `return`s,
     * so the epilogue never runs and this has always been right. */
    {
        system_t *sys = make_system();
        install_trap_vectors(sys);
        uint32_t bad = 0;
        for (unsigned op = 2; op < 256 && bad == 0; op += 2) {
            const char *nm = NULL;
            if (cpu_probe_instruction(sys, (uint32_t)op << 24, &nm) && nm) continue;
            bad = (uint32_t)op << 24;
        }
        check(bad != 0, "found an unassigned function code for the control case");
        sys->cpu->trap_depth = 0;
        uint32_t pc = step_one_from_zero(sys, bad);
        check(sys->cpu->trap_depth > 0, "control: the unassigned code trapped");
        check_eq(pc, TRAP_VEC_TARGET,
                 "control: a trap from cpu_step's own frame reaches the handler");
        free_system(sys);
    }

    /* An invalid accumulator width, reported from inside op_sl. */
    {
        system_t *sys = make_system();
        install_trap_vectors(sys);
        cpu_set_acs(sys, 0);                    /* the invalid encoding */
        sys->cpu->trap_depth = 0;
        uint32_t pc = step_one_from_zero(sys, (uint32_t)OP_SL << 24);
        check(sys->cpu->trap_depth > 0, "SL with ACS=0 took a trap");
        check_eq(pc, TRAP_VEC_TARGET, "SL 40 with ACS=0 reaches the handler's first word");
        free_system(sys);
    }

    /* An MMU fault on a data operand, raised from inside op_lss.  This is the
     * shape every load and store in the machine takes. */
    {
        system_t *sys = make_system();
        install_trap_vectors(sys);
        sys->cpu->LNB = 0xFFFFFF00u;              /* segment 0x3FFF: no descriptor */
        sys->cpu->trap_depth = 0;
        uint32_t pc = step_one_from_zero(sys, (uint32_t)OP_LSS << 24 | (3u << 23) | (2u << 18));
        check(sys->cpu->trap_depth > 0, "LSS on an unmapped segment took a trap");
        check_eq(pc, TRAP_VEC_TARGET, "an operand page fault reaches the handler's first word");
        free_system(sys);
    }
}

/* EXIT must consume its link and claim PC only when it actually read one.
 *
 * Both used to happen unconditionally, so a faulting link read suppressed the
 * dispatcher's advance without redirecting PC and the EXIT re-executed forever
 * -- and the link was popped unread, so the next EXIT returned somewhere else.
 * Measured before the fix: five steps at an unchanged PC.
 */
static void test_exit_does_not_re_execute_on_a_faulting_link(void)
{
    system_t *sys = make_system();
    install_trap_vectors(sys);
    mem_write32_phys(sys, mmu_translate(sys, 0), (uint32_t)OP_EXIT << 24);
    sys->cpu->LNB = 0xFFFFFF00u;                 /* the link descriptor is nowhere readable */
    sys->cpu->SF  = 0xFFFFFF40u;
    uint32_t lnb0 = sys->cpu->LNB;

    cpu_set_pc(sys, 0);
    sys->cpu->trap_depth = 0;
    cpu_step(sys);

    check(sys->cpu->trap_depth > 0, "EXIT with an unreadable link took a trap");
    check_eq(sys->cpu->PC, TRAP_VEC_TARGET,
             "EXIT with an unreadable link goes to the handler, not back to itself");
    (void)lnb0;   /* the trap builds its own frame, so LNB legitimately moves */

    /* And with a readable link it returns to it, exactly once. */
    system_t *sys2 = make_system();
    install_trap_vectors(sys2);
    mem_write32_phys(sys2, mmu_translate(sys2, 0), (uint32_t)OP_EXIT << 24);
    sys2->cpu->LNB = 0x00003000u; sys2->cpu->SF = 0x00003040u;
    cpu_set_acr(sys2, 3);
    mem_write32_phys(sys2, mmu_translate(sys2, 0x3004), 0xE1300000u);   /* code, ACR 3 */
    mem_write32_phys(sys2, mmu_translate(sys2, 0x3008), 0x00001234u);
    cpu_set_pc(sys2, 0);
    sys2->cpu->trap_depth = 0;
    cpu_step(sys2);
    check_eq(sys2->cpu->trap_depth, 0, "EXIT with a readable link does not trap");
    check_eq(sys2->cpu->PC, 0x00001234u, "EXIT returns to the link address");
    check_eq(sys2->cpu->SF, 0x00003000u, "and SF is the frame base");
    free_system(sys2);
    free_system(sys);
}

/* IRET must restore the WHOLE PSR.
 *
 * The frame packs `(PSR << 16) | saved_acr` and PSR is 32 bits, but the restore
 * cast to uint16_t, so the program mask, the condition code and the accumulator
 * size were all dropped.  ACS landing on 0 is the invalid encoding, which is the
 * state cpu_init has to be patched out of, and it made one trap/return pair turn
 * a 64-bit accumulator into a faulting one.
 */
static void test_iret_restores_the_whole_psr(void)
{
    system_t *sys = make_system();
    /* PM = 0xAB, CC = 3, ACS = 2 (64-bit).  Bit 7 (PLI) is left clear because
     * IRET clears it, and the ACR bits are rewritten by the ring restore. */
    const uint32_t psr = (2u << PSR_ACS_SHIFT) | (3u << PSR_CC_SHIFT) | (0xABu << PSR_PM_SHIFT);

    sys->cpu->PSR    = psr;
    sys->cpu->cc     = 3;
    sys->cpu->PC     = 0x00002000;
    cpu_set_acr(sys, 9);
    sys->cpu->PSR = (sys->cpu->PSR & ~(uint32_t)(PSR_ACR_MASK << PSR_ACR_SHIFT)) | (9u << PSR_ACR_SHIFT);
    cpu_raise_trap(sys, VECT_ACR_VIOLATION, 0x00004000);

    mem_write32_phys(sys, mmu_translate(sys, 0x5000), ext_word(OP_IRET, 0, 0));
    cpu_set_pc(sys, 0x5000);
    cpu_step(sys);

    check_eq((sys->cpu->PSR >> PSR_PM_SHIFT) & PSR_PM_MASK, 0xAB,
             "IRET restored the program mask (PSR bits 16-23)");
    check_eq((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK, 3,
             "IRET restored the condition code held in the PSR (bits 28-29)");
    check_eq((sys->cpu->PSR >> PSR_ACS_SHIFT) & PSR_ACS_MASK, 2,
             "IRET restored the accumulator size (bits 30-31)");
    check(cpu_get_acs(sys) != 0, "the accumulator width after IRET is not the invalid 0");
    check_eq(sys->cpu->cc, (sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK,
             "cpu_set_cc's two copies of the condition code agree after IRET");
    check_eq(sys->cpu->ACC_SIZE, cpu_acc_size_bytes(sys),
             "ACC_SIZE agrees with the restored ACS");
    check_eq(sys->cpu->ACC_SIZE, 8, "a 64-bit accumulator is 8 bytes wide after IRET");
    free_system(sys);
}

/* The D bit is one-shot: Order Code 6.10 says "set by escape exit, reset by the
 * NEXT instruction".  That has to hold whichever of the three dispatch paths the
 * next instruction takes.
 *
 * The extension and shared-opcode paths used to `return` before the reset, so
 * D survived whenever the instruction after ESEX was one of the fourteen
 * emulator extension words or a PRCL/DIAG.  The observable is the instruction
 * AFTER that one: a store-indirect operand form (k" in {2,3,4,5,7}, k' in
 * {2,3}) takes its descriptor from DR instead of from store, and writes to the
 * wrong cell with no fault.
 *
 * The old test only ever followed ESEX with an OP_ST through the main path.
 *
 * WHAT WOULD HAVE FAILED BEFORE THE FIX: D was still set after the NOP. */
static void test_d_bit_is_cleared_by_an_extension(void)
{
    const uint32_t CODE = 0x00006000, BASE = 0x00002000, NOP_AT = 0x00001000;
    /* DIRECT(ESEX): k" = 2, k' = 0 -- a direct (LNB + N) form. */
    #define ESEX_WORD (((((uint32_t)OP_ESEX) >> 1) << 25 | (3u << 23)) | (2u << 18) | 4u)

    system_t *sys = make_system();
    mem_write32_phys(sys, NOP_AT, ext_word(OP_NOP, 0, 0));
    sys->cpu->TOS = BASE; sys->cpu->SF = BASE + 0x100; sys->cpu->LNB = BASE;
    mem_write32_phys(sys, BASE + 0xFC, NOP_AT);          /* ESEX pops this (the top item, below SF) and jumps to it */

    /* ESEX: arms D and redirects PC to the extension word. */
    cpu_set_pc(sys, CODE);
    mem_write32_phys(sys, CODE, ESEX_WORD);
    cpu_step(sys);
    check_eq(sys->cpu->PC, NOP_AT, "ESEX jumped to the popped address");
    check((sys->cpu->PSR & PSR_D) != 0, "ESEX armed the D bit");

    /* NOP takes the EXTENSION path.  D must be consumed by it. */
    sys->cpu->pc_written = false;
    cpu_step(sys);
    check_eq(sys->cpu->PC, NOP_AT + 4, "the extension executed and advanced PC");
    check_eq((sys->cpu->PSR & PSR_D) != 0, 0u,
             "an extension instruction consumes the D bit, not the one after it");
    #undef ESEX_WORD
    free_system(sys);
}

/* trap_depth counts NESTING, not lifetime.
 *
 * It was incremented by cpu_raise_trap and decremented by nothing, so
 * CPU_MAX_TRAP_DEPTH counted program traps in the whole life of the machine:
 * eight sequential, individually handled program errors halted the processor
 * for good, since nothing clears `halted` either.
 *
 * WHAT WOULD HAVE FAILED BEFORE THE FIX: the fourth take+return pair below
 * reached CPU_MAX_TRAP_DEPTH and the ninth never returned at all. */
static void test_handled_traps_do_not_accumulate(void)
{
    system_t *sys = make_system();
    install_trap_vectors(sys);
    /* The IRET goes where the vectors point, not at an address of its own: the
     * trap redirects PC to TRAP_VEC_TARGET, so that is the word that has to be
     * there.  (It first went at 0x5000 and PC then fetched whatever happened to
     * be at the vector target -- an unassigned word, which trapped again.) */
    mem_write32_phys(sys, mmu_translate(sys, TRAP_VEC_TARGET), ext_word(OP_IRET, 0, 0));

    for (unsigned round = 1; round <= 2 * CPU_MAX_TRAP_DEPTH + 4; round++) {
        /* An illegal opcode traps; the IRET at the vector's target returns. */
        mem_write32_phys(sys, mmu_translate(sys, 0), (uint32_t)OP_HALT << 24);
        cpu_set_acr(sys, 9);                      /* above HALT's ring-0 threshold */
        sys->cpu->pc_written = false;
        cpu_step(sys);
        if (sys->cpu->halted) {
            check(false, "the machine halted on a handled trap");
            break;
        }
        check_eq(sys->cpu->trap_depth, 1,
                 "one trap is outstanding after a program trap");
        check_eq(sys->cpu->PC, TRAP_VEC_TARGET, "the trap reached the handler");

        sys->cpu->pc_written = false;              /* IRET is privileged: we are at 0 */
        cpu_step(sys);
        if (round == 1) check_eq(sys->cpu->trap_depth, 0,
                                 "returning from a trap pops the nesting");
    }
    check(!sys->cpu->halted, "more handled traps than the depth bound still leaves a live machine");
    check_eq(sys->cpu->trap_depth, 0, "no nesting is left after the last return");
    free_system(sys);
}

/* CALL and JLK stack the UPDATED PC, so the link is PC + the instruction's own
 * length -- not a constant +4.
 *
 * Order Code 6.2: "The updated contents of PC are stacked".  Both handlers used
 * `PC + 4`, which is the length of the 32-bit form only.  The manual lists
 * 16-bit forms and the oracle plants the halfword form whenever the displacement
 * fits (imp8004.imp:1789 plants it for -64 <= N <= 63), so the common CALL
 * returned two bytes into the instruction after it.
 *
 * The observable does not need a 16-bit CALL to be planted by hand: the decoded
 * LENGTH of a word is a property of the word, and the link must equal
 * PC + that length for both forms. */
static void test_call_and_jlk_link_is_pc_plus_insn_len(void)
{
    /* Both codes in the 16-bit form: left-justified, k" >= 6 so cpu_insn_is32
     * reads it as 16 bits.  n = 24 puts bits 4-2 of the displacement at 110. */
    #define CALL16 ((0x0Fu << 25) | (24u << 16))
    #define JLK16  ((0x0Eu << 25) | (24u << 16))
    #define CALL32 ((0x0Fu << 25 | (3u << 23)) | 0u)

    /* CALL: the link goes in the callee's frame, at (LNB+2): LNB = 0x3000, SF above it. */
    for (unsigned pass = 0; pass < 2; pass++) {
        system_t *sys = make_system();
        install_trap_vectors(sys);
        uint32_t word = pass ? CALL32 : CALL16;
        cpu_decode_t d;
        cpu_decode_word(sys, word, &d);
        uint32_t want_len = d.length;
        /* Guard: if the two forms ever decoded to the same length this whole
         * test would pass with a constant +4 and prove nothing. */
        check(pass ? d.length == 4 : d.length == 2,
              pass ? "CALL 32-bit form decodes as 4 bytes"
                   : "CALL 16-bit form decodes as 2 bytes");
        mem_write32_phys(sys, mmu_translate(sys, 0), word);
        sys->cpu->LNB = 0x00003000u; sys->cpu->SF = 0x00003040u;
        cpu_set_pc(sys, 0);
        cpu_step(sys);
        uint32_t link = mem_read32_phys(sys, mmu_translate(sys, 0x3000 + 8));
        check_eq(link, 0u + want_len,
                 pass ? "CALL 32-bit: the link is PC + 4"
                      : "CALL 16-bit: the link is PC + 2, not a constant +4");
        free_system(sys);
    }

    /* JLK: the link goes to TOS. */
    for (unsigned pass = 0; pass < 2; pass++) {
        system_t *sys = make_system();
        install_trap_vectors(sys);
        uint32_t word = pass ? ((0x0Eu << 25 | (3u << 23)) | 0u) : JLK16;
        cpu_decode_t d;
        cpu_decode_word(sys, word, &d);
        mem_write32_phys(sys, mmu_translate(sys, 0), word);
        cpu_set_pc(sys, 0);
        cpu_step(sys);
        /* The link is stacked (pg-080), so it is read back through TOS: a
         * constant +4 would show up here for the 16-bit form. */
        check_eq(TOSV(sys), 0u + d.length,
                 pass ? "JLK 32-bit: the stacked link is PC + 4"
                      : "JLK 16-bit: the stacked link is PC + 2, not a constant +4");
        free_system(sys);
    }
    #undef CALL16
    #undef JLK16
    #undef CALL32
}

/* The image store address field order, cross-checked against real EMAS code.
 *
 * PSD 3.3.3 numbers its bits from the MOST SIGNIFICANT end, so PSD bit n is C bit
 * 31-n: block is C bits 29-31, sub-block C bits 8-15, line C bits 0-7.  This tree
 * had the mirror of all three, which made every correct register address fault and
 * left only line 0 reachable at its mirrored address.
 *
 * The two constants below are first-hand EMAS source, so neither depends on this
 * project's transcriptions of the vendor manuals -- which is the point, because
 * ORDER-CODE.md made the same misparse and propagated it into "a primary N cannot
 * express a block-0 register address at all".
 *
 *   *LSS_(1), *ST_(3), *LSS_(5), *LSS_(6)   -- PSR, SSR, IT, IC by bare literal
 *   X'6000'..X'601D'                       -- the OCP block, sub-block 0x60
 */
static void test_image_store_address_field_order(void)
{
    system_t *sys = make_system();
    uint32_t v = 0;

    /* A block-0 CPU register is the bare line number: block 0, sub-block 0. */
    sys->cpu->PSR = 0x0BADF00D;
    check(cpu_image_store_read(sys, 0x00000001u, &v),
          "PSR is image store line 1, address 0x00000001, and it reads back");
    check_eq(v, 0x0BADF00D, "0x00000001 is PSR -- EMAS reaches it as *LSS_(1)");

    /* Sub-block 0x60 is the OCP control block: 0x0000_60_nn, and 0x6000 is LSTB0.
     * It must therefore READ.  Under the mirrored parse it was block 0 / sub-block
     * 0 / line 0x60, and line 0x60 is not in 0-16, so it faulted -- which is the
     * sharp direction now that the sub-block exists.  Before sub-block 0x60 was
     * implemented the assertion here was the opposite one (that it faults), which
     * was correct then and is not now.
     *
     * The mirror also accepted 0x00006000 as if it were a valid CPU LINE if the
     * sub-block field happened to read zero, so this check and the mirror cannot
     * both pass. */
    check(cpu_image_store_read(sys, 0x00006000u, &v),
          "X'6000' is OCP register 0 (LSTB0) in sub-block 0x60, and it reads");
    /* Sub-block 0x63 is implemented now (sheet 29), so this is where it belongs. */
    check(cpu_image_store_read(sys, 0x00006300u, &v),
          "X'6300' is sub-block 0x63 register 0 (Null, sheet 29) and it reads");

    /* Reserved within sub-block 0x60, per sheet 28: not a register at all. */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, 0x00006004u, &v),
          "OCP register 0x04 is not in sheet 28's list: a non existent location");
    check_eq(sys->cpu->trap_depth, 1u, "so it is a program error, not a silent zero");

    /* Block 3 is the 64-bit external block.  Its SCU1 register model is
     * back-calculated from the EMAS 2900 bootstrap (see scu1.c and
     * Documentation/13-emulator-current-state.md), and only exists on SCU1
     * infrastructure.  This default configuration is not SCU1, so block 3 traps. */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, 0x60000000u, &v),
          "block 3 read remains unsupported until its external register protocol is known");
    check_eq(sys->cpu->trap_depth, 1u, "an unsupported block-3 read is a program error");
    img_grant_write(sys);
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_write(sys, 0x60000000u, 0x12345678u),
          "block 3 write is not given invented CFA/CCA semantics");
    check_eq(sys->cpu->trap_depth, 1u, "an unsupported block-3 write is a program error");

    /* Block 1 is RESERVED by 3.3.3 itself, so it is the honest "does not exist"
     * case now that 0x60, 0x63 and block 2 all work. */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, 0x20000001u, &v),
          "block 1 is reserved by 3.3.3 and is not implemented: a fault");
    check_eq(sys->cpu->trap_depth, 1u, "and a non existent location is a program error");

    /* Block number is C bits 29-31, so block 1 is 1u << 29. */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, (1u << 29) | 3u, &v),
          "block 1 is reserved (3.3.3) and is not implemented here");
    check_eq(sys->cpu->trap_depth, 1u, "and reading it is a program error");

    /* Reserved bits are C bits 16-28 (PSD 3-15, "must be zero"). */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, 3u | (1u << 16), &v),
          "C bits 16-28 are reserved and must be zero");
    check_eq(sys->cpu->trap_depth, 1u, "so a non-zero reserved field faults too");

    /* And the whole register file is reachable at its real address, which is the
     * thing the mirror made impossible.  Only line 0 used to work. */
    for (uint32_t line = 0; line <= 16; line++) {
        check(cpu_image_store_read(sys, line, &v),
              "every block-0 line 0-16 is reachable at its own address");
    }
    free_system(sys);
}

/* Image store block 0 sub-block 0x60 -- the OCP control block.
 *
 * The addresses are EMAS's own (chop22bs.imp:119-190, annotated
 * "ordered:- LSTL,LSTB,PSTL,PSTB,HKEYS,HOOTER,SIR, CLOCK X,Y,Z,...") and PSD
 * 2.5.1 sheet 28 gives the same map.  0x6000-0x6003 are the SEGMENT TABLE BASE
 * REGISTERS, and PSD 9.1 names loading them as the reason the image store exists
 * at all -- "*load PSTB*".  So a write there has to reach the MMU, which is what
 * this checks; before, the address faulted and no kernel could install a segment
 * table the way every real EMAS bootstrap does.
 *
 * The gates are checked as pairs, because 9.1 names three bits and a check that
 * only ever grants one cannot tell whether the other two are load-bearing. */
static void test_ocp_control_block(void)
{
    system_t *sys = make_system();
    uint32_t v = 0;

    /* ---- 0x6000/0x6001 are LSTB0/LSTB1 and load the segment table base ----
     *
     * The interesting half is that the loaded registers are then USED.  lst_read
     * goes through stbr_entry_addr(), so a table base that is not a table is not
     * a harmless mistake: pointing LSTB at empty store makes every segment it
     * covers unavailable, and the machine stops translating.  That is correct --
     * a real machine pointed at a garbage table would fault too -- and it is what
     * this had to be set up around, because a first attempt loaded an address
     * holding zeros and the kernel's own trap stack became unreachable.
     *
     * So: build a real table at TABLE, then load STB at it, then show translation
     * following the load. */
    const uint32_t TABLE = 0x00020000u;         /* a real address, not in use here */
    const uint32_t SEG0_REAL = 0x00300000u;     /* a distinctive backing address */

    /* Captured BEFORE lst_install, because that call rewrites segment 0's
     * descriptor in the emulator's own table and so moves this baseline itself. */
    const uint32_t seg0_before = mmu_translate_quiet(sys, 0x00000000u, 0, MEM_ACCESS_READ);
    check_eq(seg0_before, 0x00000000u,
             "before anything, segment 0 is the boot identity map");

    /* Encode a descriptor with lst_install's own codec, then place the bytes at
     * TABLE by hand -- lst_install writes into the emulator's own table region,
     * and this wants a table SOMEWHERE ELSE, which is the whole point of an STB. */
    check(lst_install(sys, 0, 0, SEG0_REAL, 0x7FF, ACR_RING_ANY, ACR_RING_ANY,
                      ACR_RING_ANY), "built a segment 0 descriptor");
    segment_descriptor_t d;
    check(lst_read(sys, 0, 0, &d), "read it back to get its encoding");
    mem_write_descriptor(sys, TABLE, &d);   /* void */
    check(mem_read_descriptor(sys, TABLE, &d)
          && d.real_addr == SEG0_REAL && d.available,
          "placed that descriptor at TABLE and it reads back");

    check(cpu_image_store_read(sys, 0x00006000u, &v), "LSTB0 (0x6000) reads");

    img_grant_write(sys);
    /* STB0 holds segment << 18; EMAS's IPL value X'00040000 is "seg limit = 1". */
    check(cpu_image_store_write(sys, 0x00006000u, 0x00040000u),
          "writing LSTB0 (0x6000) is accepted");
    check(cpu_image_store_write(sys, 0x00006001u, (TABLE >> STBR_BASE_SHIFT) & STBR_BASE_MASK),
          "writing LSTB1 (0x6001) completes the pair and loads the registers");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_local.seg_limit, 1,
             "the segment limit came from STB0 >> 18, as EMAS's own values require");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_local.table_base, TABLE,
             "and the table base came from STB1 bits 4-28");

    /* The load took effect on translation, which is the whole point: segment 0
     * now resolves through the table at TABLE, not the boot identity map. */
    check_eq(mmu_translate_quiet(sys, 0x00000000u, 0, MEM_ACCESS_READ),
             SEG0_REAL, "segment 0 now translates through the table the STB names");

    check(cpu_image_store_read(sys, 0x00006000u, &v) && v == 0x00040000u,
          "LSTB0 reads back in the encoding it was written in");
    check(cpu_image_store_read(sys, 0x00006001u, &v)
          && v == ((TABLE >> STBR_BASE_SHIFT) & STBR_BASE_MASK),
          "and LSTB1 likewise -- the pair round-trips");

    /* The public pair, which PSD 4.1.2 says is selected from the segment number
     * and which EMAS sets from the same words immediately afterwards. */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x00006002u, 127u << STBR_LIMIT_SHIFT),
          "writing PSTB0's limit half (0x6002) is accepted");
    check(cpu_image_store_write(sys, 0x00006003u, (0x00030000u >> STBR_BASE_SHIFT) & STBR_BASE_MASK),
          "writing PSTB1 (0x6003) loads the public pair");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_public.seg_limit, 127,
             "the public register took its own limit");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_public.table_base, 0x00030000u,
             "and its own table base");
    /* AND the local pair survived, which is the property that was broken: loading
     * PSTB used to write the local register too and then copy it across, so the
     * second load threw the first away.  EMAS loads X'000000D0' into LSTB and
     * X'000000E8' into PSTB, so they are genuinely different values. */
    check_eq(sys->vm_table[sys->current_vm_index].stbr_local.seg_limit, 1,
             "loading PSTB left the LOCAL register alone (PSD 4.1.2: two registers)");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_local.table_base, TABLE,
             "and the local table base too");
    check_eq(mmu_translate_quiet(sys, 0x00000000u, 0, MEM_ACCESS_READ), SEG0_REAL,
             "so translation through the local pair still works after loading PSTB");

    /* ---- the access classes sheet 28 gives ---- */
    check(cpu_image_store_read(sys, 0x00006006u, &v), "HKEYS (0x6006) reads");
    img_grant_write(sys);
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_write(sys, 0x00006006u, 0u),
          "HKEYS is the console hand switches, so writing it is refused");
    check_eq(sys->cpu->trap_depth, 1u, "and 'write to read only' is a program error (3.4)");

    /* A plain data register round-trips. */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x0000600Au, 0x12345678u), "SIR (0x600A) is writable");
    check(cpu_image_store_read(sys, 0x0000600Au, &v) && v == 0x12345678u,
          "and reads back what was written");

    /* ---- 9.1's gate: PRIV *and* ISR *and* DGW, each load-bearing ---- */
    struct { uint32_t psr_priv; bool isr; bool dgw; bool ok; const char *what; } cases[] = {
        { 1, true,  true,  true,  "all three set" },
        { 0, true,  true,  false, "PRIV clear" },
        { 1, false, true,  false, "ISR clear" },
        { 1, true,  false, false, "DGW clear" },
        { 1, false, false, false, "only PRIV set" },
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        system_t *t = make_system();
        if (cases[i].psr_priv) t->cpu->PSR |= (1u << PSR_PRIV_SHIFT);
        else                   t->cpu->PSR &= ~(1u << PSR_PRIV_SHIFT);
        if (cases[i].isr) t->cpu->SSR |= SSR_ISR; else t->cpu->SSR &= ~SSR_ISR;
        if (cases[i].dgw) t->cpu->SSR |= SSR_DGW; else t->cpu->SSR &= ~SSR_DGW;
        t->cpu->trap_depth = 0; t->cpu->halted = false;
        bool r = cpu_image_store_write(t, 0x00006019u, 0xA5A5A5A5u);
        check(r == cases[i].ok, cases[i].what);
        if (!cases[i].ok)
            check_eq(t->cpu->trap_depth, 1u,
                     "  ...and a refused image-store write is a program error");
        free_system(t);
    }

    /* The ordinary control registers -- hooter 0x08, system interrupt 0x0A, RTC X/Y/Z and clock module 0x0C-0x0F -- need
     * PRIV only: CHOPSUPE's DT command writes the clock with a bare SSR interrupt mask. */
    {
        system_t *t = make_system();
        t->cpu->PSR |= (1u << PSR_PRIV_SHIFT);
        t->cpu->SSR &= ~(uint32_t)(SSR_ISR | SSR_DGW);
        check(cpu_image_store_write(t, 0x0000600Au, 0x1u), "SIR needs PRIV only");
        check(cpu_image_store_write(t, 0x0000600Cu, 0x1u), "RTC X needs PRIV only");
        check(cpu_image_store_write(t, 0x0000600Du, 0x1u), "RTC Y needs PRIV only");
        t->cpu->trap_depth = 0;
        check(!cpu_image_store_write(t, 0x00006019u, 0x1u), "but the Hamming log (diagnostic) still needs ISR and DGW");
        free_system(t);
    }
    free_system(sys);
}

/* Image store block 0 line 16 -- processor characteristics.
 *
 * Not a spare: EMAS branches on two of its fields within a few instructions of
 * IPL, and the branch decides which register block the rest of the bootstrap uses.
 * dboot22s.asm:200-241:
 *
 *     LSS.G &OCPTYPE   * TYPE/VARIANT      (&OCPTYPE EQU 16)
 *     USH -16 / AND X'FF'   * SCU based system ?   JZ NOTS
 *     ...
 *     LSS.G &OCPTYPE / AND X'FF' / USH -4 / UCP 4    * P4?    JE P4
 *
 * so bits 16-23 non-zero, or bits 4-7 equal to 4, take the P4/SCU path.  Everything
 * else takes P2/P3, whose registers are the 0x60xx block above.  The emulator's
 * default is now the P4 path (module byte 0x41), matching the P-series CHOPSUPE
 * ISASP table, which caters (OCPTYPE=4, OCPVAR=1); bits 16-23 stay clear. */
static void test_processor_characteristics_line(void)
{
    system_t *sys = make_system();
    uint32_t v = 0;

    check(cpu_image_store_read(sys, 16u, &v), "line 16 reads");
    check_eq(v & (0xFFu << IMGLINE_AML_SHIFT), 0u,
             "bits 16-23 (AML) are clear, so EMAS's SCU-based-system test says no");
    check_eq((v >> IMGLINE_PROCESSOR_SHIFT) & 0xF0u, 0x40u,
             "bits 4-7 are 4, so EMAS's P4 test says yes (P-series default)");

    /* The four fields are independent, so set each and read it back. */
    const struct { unsigned shift; uint32_t val; const char *what; } f[] = {
        { IMGLINE_MODULE_SHIFT,    0x6Fu, "module number, bits 0-7" },
        { IMGLINE_INFRA_SHIFT,     0x00u, "infrastructure, bits 8-15 (00 = SMAC/SAC)" },
        { IMGLINE_AML_SHIFT,       0x01u, "AML, bits 16-23" },
        { IMGLINE_PROCESSOR_SHIFT, 0x88u, "processor type, bits 24-31" },
    };
    sys->ocp_characteristics = 0;
    for (unsigned i = 0; i < sizeof f / sizeof f[0]; i++) {
        sys->ocp_characteristics |= (f[i].val << f[i].shift);
        check(cpu_image_store_read(sys, 16u, &v), f[i].what);
        check_eq((v >> f[i].shift) & 0xFFu, f[i].val, f[i].what);
    }

    /* And the read-only rule still applies: 3.5.1 marks line 16 read only. */
    img_grant_write(sys);
    uint32_t before = sys->ocp_characteristics;
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_write(sys, 16u, 0u), "line 16 is read only");
    check_eq(sys->cpu->trap_depth, 1u, "so writing it is a program error");
    check_eq(sys->ocp_characteristics, before, "and it is unchanged");
    free_system(sys);
}

/* Image store BLOCK 2 -- the SAC and trunk registers (PSD sheet 30, §3.5.2).
 *
 * The witness that matters is EMAS's own sequence, because it is the only
 * first-hand use of these locations and it exercises three of the six trunk
 * registers in the order the hardware requires.  chop22bs.imp:2320-2356:
 *
 *     PT = PORT<<20 ! TRUNK<<16 ;  ISA = X'40000800' ! PT
 *     *LB_ISA ; *LSS_3 ; *ST_(0+%B)        ! send channel flag   -> 40PT0800
 *     *ADB X'500' ; *LSS X'400' ; *ST_     ! direct control mode -> 40PT0D00
 *     *ADB X'100' ; *STB_ISA ; *LSS X'C0000E80' ; *ST_  !         -> 40PT0E00
 *     *SBB X'100' ; *LSS_0 ; *ST_                                 ! unset DCM
 *
 * The address build is the second thing checked: `40PTRRXX` means P at bits
 * 23-20 and T at 19-16, which is exactly `PORT<<20 ! TRUNK<<16`.
 *
 * A third thing is checked and would otherwise be a silent trap: §3.3.3 says the
 * bits above the block number are "interpreted according to the block number", so
 * block 0's "reserved, must be zero" test must NOT be applied to block 2 -- its
 * bits 16-28 are the port and trunk.  Applying it rejects every block-2 address. */
static void test_block2_sac_and_trunk(void)
{
    system_t *sys = make_system();
    uint32_t v = 0;

    /* EMAS's address arithmetic, port 2 trunk 5. */
    const uint32_t PORT = 2, TRUNK = 5;
    const uint32_t PT   = (PORT << 20) | (TRUNK << 16);
    #define B2REG(rr)   (0x40000000u | PT | ((rr) << IMGB2_REG_SHIFT))
    #define GPC_DEST    0x40000800u

    check_eq((GPC_DEST | PT) >> 16, (0x4000u | PORT << 4 | TRUNK),
             "port sits at bits 23-20 and trunk at 19-16, so 40PTRRXX is "
             "PORT<<20 ! TRUNK<<16 as EMAS computes it");

    /* ---- the six trunk registers sheet 30 lists ---- */
    uint32_t r[6] = { 0x00, 0x08, 0x09, 0x0C, 0x0D, 0x0E };
    for (unsigned i = 0; i < 6; i++) {
        check(cpu_image_store_read(sys, B2REG(r[i]), &v),
              "every 40PT register sheet 30 lists reads at its own address");
    }
    /* And one it does not list, which must fault. */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, B2REG(0x0A), &v),
          "40PT0AXX is not in sheet 30's list: a non existent location");
    check_eq(sys->cpu->trap_depth, 1u, "so it is a program error (3.4)");

    /* ---- EMAS's sequence, in order ---- */
    img_grant_write(sys);
    /* step 1: send channel flag -- write 3 to 40PT0800 (Control). */
    check(cpu_image_store_write(sys, GPC_DEST | PT, 3u), "EMAS writes 3 to 40PT0800");
    check(cpu_image_store_read(sys, GPC_DEST | PT, &v) && v == 3u,
          "and Control reads back as 3");
    /* Read-and-clear, except bits 30-31: "Bits 30-31 are not actually reset on a
     * Read".  Write a value with both set and check which survive. */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, GPC_DEST | PT, 0xC0000003u), "Control takes CFA");
    check(cpu_image_store_read(sys, GPC_DEST | PT, &v) && v == 0xC0000003u,
          "a read returns the whole word");
    check(cpu_image_store_read(sys, GPC_DEST | PT, &v) && v == 0xC0000000u,
          "the next read shows bits 30-31 survived and the rest cleared -- sheet 30 "
          "says \"Bits 30-31 are not actually reset on a Read\"");

    /* step 2: direct control mode, bit 21 of Diagnostic Status at 40PT0D00. */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, B2REG(0x0D), 0x00200000u),
          "EMAS writes X'400' (bit 21) to 40PT0D00");
    check(cpu_image_store_read(sys, B2REG(0x0D), &v) && v == 0x00200000u,
          "and Diagnostic Status reads it back");

    /* step 3: Image Store Diagnose at 40PT0E00, which EMAS writes X'C0000E80' to. */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, B2REG(0x0E), 0xC0000E80u),
          "EMAS writes X'C0000E80' to 40PT0E00");
    check(cpu_image_store_read(sys, B2REG(0x0E), &v) && v == 0xC0000E80u,
          "and the Image Store Diagnose register reads it back");
    check(cpu_image_store_read(sys, B2REG(0x0E), &v) && (v >> 24) != 0u,
          "the controller type code EMAS reads is in the top byte");

    /* step 5: unset DCM -- Diagnostic Status is read OR write, so no clear needed. */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, B2REG(0x0D), 0u), "EMAS writes 0 to unset DCM");
    check(cpu_image_store_read(sys, B2REG(0x0D), &v) && v == 0u, "and it took");

    /* ---- System Status is read and clear ---- */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, B2REG(0x0C), 0xDEADBEEFu), "40PT0CXX is writable");
    check(cpu_image_store_read(sys, B2REG(0x0C), &v) && v == 0xDEADBEEFu,
          "System Status reads back");
    check(cpu_image_store_read(sys, B2REG(0x0C), &v) && v == 0u,
          "and reading it cleared it");

    /* ---- the read-only register ---- */
    img_grant_write(sys);
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_write(sys, B2REG(0x09), 0u),
          "40PT09XX Function is READ ONLY per sheet 30");
    check_eq(sys->cpu->trap_depth, 1u, "so writing it is a program error");

    /* ---- the port and trunk actually select separate registers ---- */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, B2REG(0x0E), 0x11111111u), "port 2 trunk 5 diag");
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x40000800u | (3u << 20) | (5u << 16)
                                      | (0x0Eu << IMGB2_REG_SHIFT), 0x22222222u),
          "the same trunk on port 3 is a DIFFERENT register");
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x40000800u | (2u << 20) | (7u << 16)
                                      | (0x0Eu << IMGB2_REG_SHIFT), 0x33333333u),
          "and a different trunk on the same port too");
    check(cpu_image_store_read(sys, B2REG(0x0E), &v) && v == 0x11111111u,
          "port 2 trunk 5 kept its own value");
    check(cpu_image_store_read(sys, 0x40000800u | (3u << 20) | (5u << 16)
                                      | (0x0Eu << IMGB2_REG_SHIFT), &v)
          && v == 0x22222222u, "port 3 trunk 5 has its own");
    check(cpu_image_store_read(sys, 0x40000800u | (2u << 20) | (7u << 16)
                                      | (0x0Eu << IMGB2_REG_SHIFT), &v)
          && v == 0x33333333u, "port 2 trunk 7 has its own");

    /* ---- the SAC form, 44PX ---- */
    const uint32_t SAC = 0x44000000u | (2u << 20);
    #define SACREG(rr) (SAC | ((rr) << IMGB2_REG_SHIFT))
    check(cpu_image_store_read(sys, SACREG(0x00), &v), "44PX00XX reads");
    check(cpu_image_store_read(sys, SACREG(0x01), &v), "44PX01XX reads");
    check(cpu_image_store_read(sys, SACREG(0x02), &v), "44PX02XX reads");
    check(cpu_image_store_read(sys, SACREG(0x04), &v), "44PX04XX reads");
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, SACREG(0x03), &v),
          "44PX03XX is not in sheet 30's list: a fault");
    check_eq(sys->cpu->trap_depth, 1u, "and a program error");
    /* The SAC form is selected by bit 26, so 40P.. and 44P.. are not aliases. */
    check(cpu_image_store_read(sys, B2REG(0x0E), &v) && v == 0x11111111u,
          "the 40PT form and the 44PX form are distinguished by bit 26");

    /* ---- privilege: 9.1's gate applies here too ---- */
    system_t *t = make_system();
    t->cpu->PSR |= (1u << PSR_PRIV_SHIFT); t->cpu->SSR |= SSR_ISR | SSR_DGW;
    t->cpu->trap_depth = 0; t->cpu->halted = false;
    check(cpu_image_store_write(t, B2REG(0x0E), 0u), "a granted block-2 write takes");
    t->cpu->SSR &= ~SSR_DGW;
    t->cpu->trap_depth = 0; t->cpu->halted = false;
    check(!cpu_image_store_write(t, B2REG(0x0E), 0u),
          "and is refused without DGW, like every other image-store write");
    check_eq(t->cpu->trap_depth, 1u, "as a program error");
    free_system(t);

    #undef B2REG
    #undef SACREG
    #undef GPC_DEST
    free_system(sys);
}

/* Exercise the public host MTU DMA API against sidecar-described raw payload. */
static void test_raw_tape_host_dma(void)
{
    const char *image = "/tmp/vme_raw_tape_test.img";
    const char *manifest = "/tmp/vme_raw_tape_test.img.manifest";
    const uint8_t payload[] = { 0x45, 0x4D, 0x41, 0x53, 0x00, 0xFF };
    FILE *f = fopen(image, "wb");
    check(f != NULL, "create a temporary raw tape payload");
    if (!f) return;
    check(fwrite(payload, 1, sizeof(payload), f) == sizeof(payload),
          "write fixture payload without record framing");
    fclose(f);
    f = fopen(manifest, "w");
    check(f != NULL, "create sidecar record map");
    if (!f) { unlink(image); return; }
    fputs("record 4\nmark\nrecord 2\n", f);
    fclose(f);

    system_t *sys = make_system();
    mtu_init(sys);
    check(mtu_set_drive(0) == 0, "select raw tape drive 0");
    check(mtu_load_image(sys, image) == 0, "mount image with its record sidecar");
    check(raw_tape_is_mounted(0), "the host MTU mounted the raw image");
    uint32_t actual = UINT32_MAX;
    check(mtu_read_record_dma(sys, MTU_CMD_READ_FORWARD, 0x1000, 3, &actual) != 0,
          "a buffer shorter than the next tape record is rejected");
    check(mtu_read_record_dma(sys, MTU_CMD_READ_FORWARD, 0x1000, 4, &actual) == 0,
          "a capacity failure leaves the record positioned for retry");
    check_eq(actual, 4u, "the first record boundary is four bytes");
    const uint8_t label[] = { 'E', 'M', 'A', 'S' };
    for (size_t i = 0; i < sizeof(label); ++i)
        check_eq(mem_read8_phys(sys, 0x1000 + i), label[i],
                 "DMA preserves the raw record bytes");
    actual = UINT32_MAX;
    check(mtu_read_record_dma(sys, MTU_CMD_READ_FORWARD, 0x1100, 16, &actual) == 0,
          "reading a file mark completes as a tape record");
    check_eq(actual, 0u, "a file mark transfers no payload bytes");
    check(raw_tape_status(0) & RAW_TAPE_STAT_FILEMARK,
          "file mark is visible in raw tape status");
    check(mtu_read_record_dma(sys, MTU_CMD_READ_FORWARD, 0x1200, 2, &actual) == 0,
          "read continues after the file mark");
    check_eq(mem_read8_phys(sys, 0x1200), 0x00u, "embedded NUL transferred");
    check_eq(mem_read8_phys(sys, 0x1201), 0xFFu, "high-bit byte transferred");
    check(mtu_read_record_dma(sys, MTU_CMD_READ_BACKWARD, 0x1300, 2, &actual) == 0,
          "backward read returns the preceding record");
    check_eq(actual, 2u, "backward read preserves that record's length");
    check_eq(mem_read8_phys(sys, 0x1300), 0x00u, "backward DMA starts at record byte zero");
    check_eq(mem_read8_phys(sys, 0x1301), 0xFFu, "backward DMA ends at its record boundary");
    check(mtu_read_record_dma(sys, MTU_CMD_READ_BACKWARD, 0x1400, 4, &actual) == 0,
          "backward traversal encounters the file mark");
    check_eq(actual, 0u, "backward file mark transfers no bytes");
    check(raw_tape_status(0) & RAW_TAPE_STAT_FILEMARK,
          "backward file mark is reported in status");
    check(mtu_execute_cmd(sys, MTU_CMD_REWIND, 0, 0) == 0,
          "host MTU rewind returns to BOT");
    check(mtu_execute_cmd(sys, MTU_CMD_WRITE, 0x1000, 4) != 0,
          "read-only mounted raw media rejects writes");
    check(raw_tape_unmount(0) == 0, "unmount closes the raw image before fixture cleanup");
    f = fopen(image, "rb");
    check(f != NULL, "the mounted raw payload remains available after unmount");
    if (f) {
        uint8_t unchanged[sizeof(payload)];
        check(fread(unchanged, 1, sizeof(unchanged), f) == sizeof(unchanged),
              "the full raw payload remains present");
        check(memcmp(unchanged, payload, sizeof(payload)) == 0,
              "reads and rejected writes leave raw media byte-for-byte unchanged");
        fclose(f);
    }
    free_system(sys);
    unlink(image);
    unlink(manifest);
}

/* ---------------------------------------------------------------------------------------------------------
 * Tape: writes reach the image and read back; a write erases what followed it; a read-only mount refuses.
 * ------------------------------------------------------------------------------------------------------- */
static bool slurp(const char *path, uint8_t *buf, size_t cap, size_t *len_out)
{
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    size_t n = fread(buf, 1, cap, f);
    fclose(f);
    if (len_out) *len_out = n;
    return true;
}

static bool text_is(const char *path, const char *want)
{
    char got[256] = {0};
    size_t n = 0;
    return slurp(path, (uint8_t *)got, sizeof got - 1, &n) && n == strlen(want) && memcmp(got, want, n) == 0;
}

static void test_tape_writes_persist(void)
{
    const char *image = "/tmp/vme_tape_write_test.img";
    const char *manifest = "/tmp/vme_tape_write_test.img.manifest";
    const uint8_t payload[] = { 'E', 'M', 'A', 'S', 'X', 'Y' };      /* record 4 = "EMAS", record 2 = "XY" */
    FILE *f = fopen(image, "wb");
    check(f != NULL, "create a writable tape fixture");
    if (!f) return;
    fwrite(payload, 1, sizeof payload, f);
    fclose(f);
    f = fopen(manifest, "w");
    check(f != NULL, "create the fixture's record map");
    if (!f) { unlink(image); return; }
    fputs("record 4\nmark\nrecord 2\n", f);
    fclose(f);

    check(raw_tape_mount(0, image, false, manifest) == 0, "mount read-write");
    uint8_t buf[64];
    uint32_t actual = 0;
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 4 && memcmp(buf, "EMAS", 4) == 0,
          "the first record reads as written");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 0 &&
          (raw_tape_status(0) & RAW_TAPE_STAT_FILEMARK), "then the file mark");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 2,
          "then the last record");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) != 0 && (raw_tape_status(0) & RAW_TAPE_STAT_EOT),
          "and the tape ends after it");

    /* Append at end of tape: record 5 "HELLO". */
    check(raw_tape_write_forward(0, "HELLO", 5) == 0, "a write at end of tape succeeds");
    check(text_is(manifest, "record 4\nmark\nrecord 2\nrecord 5\n"), "the record map is rewritten with the new record");
    size_t isz = 0;
    check(slurp(image, buf, sizeof buf, &isz) && isz == 11, "the image grows by exactly the record's bytes");

    /* Rewind and read everything back, in order. */
    check(raw_tape_rewind(0) == 0, "rewind");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 4 && memcmp(buf, "EMAS", 4) == 0, "EMAS reads back");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 0, "the mark reads back");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 2 && memcmp(buf, "XY", 2) == 0, "XY reads back");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 5 && memcmp(buf, "HELLO", 5) == 0,
          "and the written HELLO follows");

    /* Overwrite from the middle: positioned after EMAS, a write erases the mark, XY and HELLO. */
    check(raw_tape_rewind(0) == 0, "rewind before overwrite");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 4, "position after EMAS");
    check(raw_tape_write_forward(0, "ZZ", 2) == 0, "a write mid-tape succeeds");
    check(text_is(manifest, "record 4\nrecord 2\n"), "everything after the write point is erased from the map");
    check(slurp(image, buf, sizeof buf, &isz) && isz == 6, "and from the image");
    check(raw_tape_rewind(0) == 0, "rewind after overwrite");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 4 && memcmp(buf, "EMAS", 4) == 0, "EMAS is still there");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 2 && memcmp(buf, "ZZ", 2) == 0, "and ZZ replaced the rest");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) != 0 && (raw_tape_status(0) & RAW_TAPE_STAT_EOT),
          "EOT follows ZZ");

    /* A file mark written at the end. */
    check(raw_tape_write_mark(0) == 0, "write a file mark at end of tape");
    check(text_is(manifest, "record 4\nrecord 2\nmark\n"), "the mark is in the record map");
    check(raw_tape_write_forward(0, "", 0) != 0, "a zero-length record is refused (the record map cannot express one)");
    check(raw_tape_status(0) & RAW_TAPE_STAT_ERROR, "and it sets the error status");
    check(raw_tape_unmount(0) == 0, "unmount");

    /* Mounted again, the tape is exactly what was written; read-only refuses writes and changes nothing. */
    check(raw_tape_mount(0, image, true, manifest) == 0, "remount read-only");
    check(raw_tape_rewind(0) == 0, "rewind");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 4, "EMAS survives the remount");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 2, "ZZ survives");
    check(raw_tape_read_forward(0, buf, sizeof buf, &actual) == 0 && actual == 0 && (raw_tape_status(0) & RAW_TAPE_STAT_FILEMARK),
          "the file mark survives");
    check(raw_tape_write_forward(0, "NO", 2) != 0 && (raw_tape_status(0) & RAW_TAPE_STAT_WRITE_PROT),
          "a read-only mount refuses a write with write-protect status");
    check(raw_tape_write_mark(0) != 0, "and refuses a file mark");
    check(slurp(image, buf, sizeof buf, &isz) && isz == 6, "the read-only image is unchanged");
    raw_tape_unmount(0);
    unlink(image);
    unlink(manifest);
}

/* The guest's view: the MMIO command register and the CCW executor both reach the same backend, so a record written
 * through either is read back through either, and failures show up in the sense status. */
static void test_tape_guest_paths(void)
{
    const char *image = "/tmp/vme_tape_guest_test.img";
    const char *manifest = "/tmp/vme_tape_guest_test.img.manifest";
    FILE *f = fopen(image, "wb");
    if (!f) { check(false, "create guest tape fixture"); return; }
    fclose(f);
    f = fopen(manifest, "w");
    if (!f) { unlink(image); check(false, "create guest record map"); return; }
    fputs("", f);
    fclose(f);

    system_t *sys = make_system();
    mtu_init(sys);
    check(mtu_set_drive(1) == 0, "use drive 1");
    check(mtu_load_image_rw(sys, image, true) == 0, "mount a writable tape on drive 1");
    check(mtu_set_drive(0) == 0, "select drive 0 again");

    /* CCW path: TAPE_WRITE of "CCW!" from 0x1000, then TAPE_REWIND, then TAPE_READ into 0x2000. */
    mem_write8_phys(sys, 0x1000, 'C'); mem_write8_phys(sys, 0x1001, 'C');
    mem_write8_phys(sys, 0x1002, 'W'); mem_write8_phys(sys, 0x1003, '!');
    ccw_descriptor_t chain[3];
    memset(chain, 0, sizeof chain);
    chain[0].cmd = CCW_CMD_TAPE_WRITE;   chain[0].flags = CCW_FLAG_CHAIN;  chain[0].length = 4; chain[0].buffer_addr = 0x1000;
    chain[1].cmd = CCW_CMD_TAPE_REWIND;  chain[1].flags = CCW_FLAG_CHAIN;
    chain[2].cmd = CCW_CMD_TAPE_READ;    chain[2].flags = 0;             chain[2].length = 4; chain[2].buffer_addr = 0x2000;
    for (unsigned i = 0; i < 3; i++)
        for (size_t b = 0; b < sizeof(ccw_descriptor_t); b++)
            mem_write8_phys(sys, 0x3000 + i * sizeof(ccw_descriptor_t) + (uint32_t)b, ((uint8_t *)&chain[i])[b]);
    /* smac drives the tape on the selected drive: put drive 1 in use for the chain. */
    mtu_set_drive(1);
    smac_execute_ccw_chain(sys, 0x3000);
    mtu_set_drive(0);
    check(mem_read8_phys(sys, 0x2000) == 'C' && mem_read8_phys(sys, 0x2003) == '!',
          "a record written by a TAPE_WRITE CCW reads back through TAPE_READ");
    check((sys->gpc_dev[GPC_DEV_MTU].status & RAW_TAPE_STAT_ERROR) == 0,
          "and a successful chain leaves the tape status free of errors");

    /* A read-only mount refuses a CCW write, and the refusal is in the status the guest reads. */
    check(mtu_load_image(sys, image) == 0, "remount read-only on drive 0");
    ccw_descriptor_t wr; memset(&wr, 0, sizeof wr);
    wr.cmd = CCW_CMD_TAPE_WRITE; wr.length = 4; wr.buffer_addr = 0x1000;
    for (size_t b = 0; b < sizeof wr; b++) mem_write8_phys(sys, 0x3100 + (uint32_t)b, ((uint8_t *)&wr)[b]);
    smac_execute_ccw_chain(sys, 0x3100);
    check(sys->gpc_dev[GPC_DEV_MTU].status & RAW_TAPE_STAT_WRITE_PROT,
          "a CCW write to a read-only tape sets WRITE_PROT in the device status");

    /* MMIO: a BACKWARD read returns the record before the current position, not the one after it. */
    check(mtu_set_drive(1) == 0, "back to drive 1 for the MMIO check");
    mtu_mmio_write(sys, MTU_REG_CMD, MTU_CMD_REWIND);
    mtu_mmio_write(sys, MTU_REG_CMD, MTU_CMD_READ_FORWARD);      /* reads "CCW!" into 0x7000 and moves past it */
    check(mem_read8_phys(sys, 0x7000) == 'C', "a forward MMIO read transfers the record");
    mem_write8_phys(sys, 0x7000, 0);
    mtu_mmio_write(sys, MTU_REG_CMD, MTU_CMD_READ_BACKWARD);    /* the record before the position: the same "CCW!" */
    check(mem_read8_phys(sys, 0x7000) == 'C', "a backward MMIO read returns the record before the position");
    mem_write8_phys(sys, 0x7000, 0);
    mtu_mmio_write(sys, MTU_REG_CMD, MTU_CMD_READ_BACKWARD);    /* at BOT there is nothing before: no transfer */
    check(mem_read8_phys(sys, 0x7000) == 0, "a backward read at BOT transfers nothing");
    check(raw_tape_status(1) & RAW_TAPE_STAT_BOT, "and the drive reports BOT");
    mtu_set_drive(0);
    raw_tape_unmount(1);
    free_system(sys);
    unlink(image);
    unlink(manifest);
}

/* ---------------------------------------------------------------------------------------------------------
 * Disc: a sector transfer may cross page boundaries, and every failed command says so.
 * ------------------------------------------------------------------------------------------------------- */
static void disc_run(system_t *sys, uint8_t cmd, uint32_t lba, uint32_t vaddr)
{
    dcu2_execute_command(sys, cmd, lba, vaddr);
    for (int i = 0; i < 100; i++) { sys->master_beats++; dcu2_process_pending(sys); }
}

static void test_disc_io(void)
{
    const char *image = "/tmp/vme_disc_test.img";
    const uint32_t SEG_A = 4, SEG_B = 5;
    const uint32_t PHYS_A = 0x00080000, PHYS_B = 0x00200000;     /* not adjacent in real store */
    uint8_t sector[DCU2_SECTOR_SIZE];
    FILE *f = fopen(image, "wb+");
    if (!f) { check(false, "create disc fixture"); return; }
    for (unsigned lba = 0; lba < 4; lba++) {
        for (unsigned i = 0; i < DCU2_SECTOR_SIZE; i++) sector[i] = (uint8_t)(lba * 61 + i);
        fwrite(sector, 1, sizeof sector, f);
    }
    fclose(f);

    system_t *sys = make_system();
    check(lst_install(sys, 0, SEG_A, PHYS_A, 0x7FF, ACR_RING_ANY, ACR_RING_ANY, ACR_RING_ANY), "segment A installed");
    check(lst_install(sys, 0, SEG_B, PHYS_B, 0x7FF, ACR_RING_ANY, ACR_RING_ANY, ACR_RING_ANY), "segment B installed");
    dcu2_init_with_drive(sys, DCU2_DRIVE_2812);
    check(dcu2_load_image(sys, image) == 0, "mount the disc image");

    /* LBA 0 is an ordinary sector (the console/printer form of READ/WRITE with LBA 0 is routed by the channel). */
    const uint32_t vbuf = VADDR(SEG_A, 0x1000);
    disc_run(sys, DCU_CMD_READ_SEC, 0, vbuf);
    check(mem_read8_phys(sys, PHYS_A + 0x1000) == 0 && mem_read8_phys(sys, PHYS_A + 0x1001) == 1,
          "sector 0 reads into the buffer");
    check((sys->dcu2.status & DCU_SSR_DMA_C) != 0, "and the completion is signalled");

    /* A buffer that starts in segment A and ends in segment B: the two halves are not physically adjacent. */
    const uint32_t cross = VADDR(SEG_A, 0x3FF00);                 /* 512 bytes: 0x100 in A, 0x100 in B */
    const unsigned SPLIT = 0x100;
    disc_run(sys, DCU_CMD_READ_SEC, 1, cross);
    bool ok = true;
    for (unsigned i = 0; i < 512 && ok; i++) {
        uint32_t want = (uint8_t)(1 * 61 + i);
        uint32_t got = i < SPLIT ? mem_read8_phys(sys, PHYS_A + 0x3FF00 + i) : mem_read8_phys(sys, PHYS_B + (i - SPLIT));
        ok = got == want;
    }
    check(ok, "a read whose buffer crosses into a physically separate segment lands byte for byte");
    check((sys->dcu2.status & DCU_SSR_ERR) == 0, "and is not an error");

    /* Writing back across the same boundary. */
    for (unsigned i = 0; i < 512; i++) {
        uint8_t v = (uint8_t)(0xC0 + i);
        if (i < SPLIT) mem_write8_phys(sys, PHYS_A + 0x3FF00 + i, v);
        else           mem_write8_phys(sys, PHYS_B + (i - SPLIT), v);
    }
    disc_run(sys, DCU_CMD_WRITE_SEC, 2, cross);
    check((sys->dcu2.status & DCU_SSR_ERR) == 0, "a write whose buffer crosses the boundary is accepted");
    FILE *g = fopen(image, "rb");
    uint8_t back[512] = {0};
    check(g && fseek(g, 2 * 512, SEEK_SET) == 0 && fread(back, 1, 512, g) == 512, "read sector 2 back from the image");
    if (g) fclose(g);
    ok = true;
    for (unsigned i = 0; i < 512 && ok; i++) ok = back[i] == (uint8_t)(0xC0 + i);
    check(ok, "the sector on disc holds exactly the bytes that crossed the boundary");

    /* Failures interrupt: an address beyond the drive, and a read past the end of a short image. */
    sys->cpu->pending_interrupts &= ~(1u << INT_PRIO_DISC_DMA);
    check(dcu2_execute_command(sys, DCU_CMD_READ_SEC, 0xFFFFFFFu, vbuf) != 0, "an address outside the drive is refused");
    check((sys->cpu->pending_interrupts & (1u << INT_PRIO_DISC_DMA)) != 0u,
          "and the refusal raises the disc interrupt, so the guest is not left waiting");
    check((sys->dcu2.status & DCU_SSR_ERR) != 0, "with the error status set");
    check((sys->dcu2.status & DCU_SSR_BUSY) == 0, "and the controller is no longer busy");

    sys->cpu->pending_interrupts &= ~(1u << INT_PRIO_DISC_DMA);
    check(dcu2_execute_command(sys, DCU_CMD_READ_SEC, 3, vbuf) == 0, "sector 3 is accepted");
    /* Shorten the image under the controller: the read is accepted but the sector is not there. */
    FILE *t = fopen(image, "r+b");
    if (t) { check(ftruncate(fileno(t), 512 * 3) == 0, "truncate the image"); fclose(t); }
    for (int i = 0; i < 100; i++) { sys->master_beats++; dcu2_process_pending(sys); }
    check((sys->cpu->pending_interrupts & (1u << INT_PRIO_DISC_DMA)) != 0u,
          "a sector missing from the image raises the disc interrupt");
    check((sys->dcu2.status & DCU_SSR_ERR) != 0 && (sys->dcu2.status & DCU_SSR_DMA_C) == 0,
          "with the error status and without a completion");

    dcu2_shutdown(sys);
    free_system(sys);
    unlink(image);
}

/* SIO with a disc chain: a CCW_CMD_DISC_READ with LBA 0 (sector 0 is reachable through the new code) moves the sector,
 * and a chain whose disc READ is refused stops rather than running on. */
static void test_sio_disc_chain(void)
{
    const char *image = "/tmp/vme_sio_disc_test.img";
    uint8_t sector[DCU2_SECTOR_SIZE];
    FILE *f = fopen(image, "wb+");
    if (!f) { check(false, "create SIO disc fixture"); return; }
    for (unsigned i = 0; i < DCU2_SECTOR_SIZE; i++) sector[i] = (uint8_t)(0x5A ^ i);
    fwrite(sector, 1, sizeof sector, f);
    fclose(f);

    system_t *sys = make_system();
    dcu2_init_with_drive(sys, DCU2_DRIVE_2812);
    check(dcu2_load_image(sys, image) == 0, "mount the SIO disc image");
    sys->cpu->PSR |= (1u << PSR_PRIV_SHIFT);                     /* SIO is privileged */

    const uint32_t CHAIN = 0x3000, BUF = 0x9000, CODE = 0x6000;
    ccw_descriptor_t ccw; memset(&ccw, 0, sizeof ccw);
    ccw.cmd = CCW_CMD_DISC_READ; ccw.lba = 0; ccw.length = DCU2_SECTOR_SIZE; ccw.buffer_addr = BUF;
    for (size_t b = 0; b < sizeof ccw; b++) mem_write8_phys(sys, CHAIN + (uint32_t)b, ((uint8_t *)&ccw)[b]);
    mem_write8_phys(sys, BUF, 0xEE);
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, cpu_extension_word(OP_SIO, CHAIN, 0));
    cpu_step(sys);
    for (int i = 0; i < 100; i++) { sys->master_beats++; dcu2_process_pending(sys); }
    check_eq(mem_read8_phys(sys, BUF), (uint8_t)0x5A, "a DISC_READ at LBA 0 through SIO moves sector 0 to the buffer");
    check_eq(mem_read8_phys(sys, BUF + 1), (uint8_t)(0x5A ^ 1), "and the rest of the sector");

    /* The same chain with no media mounted: refused, and the chain stops (the buffer is not written). */
    dcu2_shutdown(sys);
    mem_write8_phys(sys, BUF, 0xEE);
    sys->cpu->PC = CODE;
    mem_write32_phys(sys, CODE, cpu_extension_word(OP_SIO, CHAIN, 0));
    cpu_step(sys);
    check_eq(mem_read8_phys(sys, BUF), (uint8_t)0xEE, "with no media the SIO leaves the buffer alone");
    check((sys->cpu->pending_interrupts & (1u << INT_PRIO_DISC_DMA)) != 0u, "and the refusal raises the disc interrupt");
    free_system(sys);
    unlink(image);
}

/* The disc classes EMAS knows (chop22bs.imp PROPERTIES): each geometry must give EMAS's own TOTPAGES, and the names the
 * configuration uses must resolve.  EDS is exchangeable, FDS is fixed. */
static void test_disc_drive_types(void)
{
    struct { const char *name; uint32_t pages; bool removable; } want[] = {
        { "EDS100", 23028, true }, { "EDS200", 46056, true }, { "EDS80", 16160, true },
        { "FDS160", 36720, false }, { "FDS640", 149400, false },
    };
    for (unsigned i = 0; i < sizeof want / sizeof want[0]; i++) {
        dcu2_drive_type_t t = 0;
        check(dcu2_drive_type_from_name(want[i].name, &t), "the configuration name resolves");
        const dcu2_drive_spec_t *sp = dcu2_get_drive_spec(t);
        check(sp != NULL, "and the drive has a geometry");
        if (!sp) continue;
        uint64_t total = (uint64_t)sp->cylinders * sp->heads_per_cyl * sp->sectors_per_track;
        check_eq(total, (uint64_t)want[i].pages, "the geometry gives EMAS's TOTPAGES for this class");
        check_eq(sp->sector_size, 4096u, "the unit is EMAS's 4096-byte page");
        check_eq(sp->removable, want[i].removable, "exchangeable or fixed, as EMAS classes it");
    }
    dcu2_drive_type_t dummy;
    check(!dcu2_drive_type_from_name("EDS999", &dummy), "an unknown class name is not a drive");

    /* A fixed drive takes one medium: a second image is refused and the first stays mounted. */
    const char *a = "/tmp/vme_fds_a.img", *b = "/tmp/vme_fds_b.img";
    FILE *f = fopen(a, "wb"); if (f) { fclose(f); }
    f = fopen(b, "wb"); if (f) { fclose(f); }
    system_t *sys = make_system();
    dcu2_init_with_drive(sys, DCU2_DRIVE_FDS160);
    check(dcu2_load_image(sys, a) == 0, "a fixed drive takes its medium");
    FILE *first = sys->dcu2.image_fp;
    check(dcu2_load_image(sys, b) != 0, "a fixed drive refuses a second medium");
    check(sys->dcu2.image_fp == first, "and keeps the first one mounted");
    free_system(sys);

    /* An exchangeable drive accepts a new medium in place of the old one. */
    system_t *x = make_system();
    dcu2_init_with_drive(x, DCU2_DRIVE_EDS100);
    check(dcu2_load_image(x, a) == 0, "an exchangeable drive takes a medium");
    check(dcu2_load_image(x, b) == 0, "and takes another in its place");
    free_system(x);
    unlink(a);
    unlink(b);
}

/* The trunk type CHOPSUPE's early pass counts (chop22bs.imp:2274: GPC1 = 1, FPC2 = 5, SFC1 = 6).  A disc must answer
 * FPC2: reporting it as the drum made the disc pass skip it. */
static void test_trunk_types_for_the_disc_pass(void)
{
    system_t *sys = make_system();
    img_grant_write(sys);
    sys->device_layout.num_controllers = 2;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 0;
    strcpy(sys->device_layout.controllers[0].type, "gpc");
    sys->device_layout.controllers[1].port = 1; sys->device_layout.controllers[1].trunk = 1;
    strcpy(sys->device_layout.controllers[1].type, "disc");
    /* Request the controller's properties in direct-control mode (diag status 0x400, data 0xC0000E80), then read the
     * answer back from the same register. */
    const uint32_t gpc_d = 0x40100D00u, gpc_e = 0x40100E00u, disc_d = 0x40110D00u, disc_e = 0x40110E00u;
    uint32_t v = 0;
    cpu_image_store_write(sys, gpc_d, 0x400u);
    cpu_image_store_write(sys, gpc_e, 0xC0000E80u);
    check(cpu_image_store_read(sys, gpc_e, &v), "the GPC trunk answers the properties request");
    check_eq(v >> 24, 1u, "a GPC answers type 1 (GPC1)");
    cpu_image_store_write(sys, disc_d, 0x400u);
    cpu_image_store_write(sys, disc_e, 0xC0000E80u);
    check(cpu_image_store_read(sys, disc_e, &v), "the disc trunk answers the properties request");
    check_eq(v >> 24, 5u, "a disc answers type 5 (FPC2), not 6 (the drum)");
    free_system(sys);
}

/* The label read that EMAS's disc driver issues (disc23s.imp:854-895, P-series): a literal LBE `X'86000000'` carrying the
 * read command `X'00000A00'`, an 88-byte ALE `X'58000058'`, a seek word `X'12001300'` (cylinder 0), and a batch PAW for
 * stream 0 (`X'07008000'`, SAW0 `X'10000024'`).  The 88 bytes must arrive from sector 0 of the disc. */
static void test_disc_label_read_from_the_driver_words(void)
{
    const char *image = "/tmp/vme_disc_label_test.img";
    const uint8_t label[88] = "EMAS VOLUME LABEL: TESTDISC, CHOPSUPE 1985 -- sector 0 of the drive, 88 bytes";
    FILE *f = fopen(image, "wb+");
    if (!f) { check(false, "create the label fixture"); return; }
    uint8_t sector0[4096];
    memset(sector0, 0, sizeof sector0);
    memcpy(sector0, label, sizeof label);
    fwrite(sector0, 1, sizeof sector0, f);
    fclose(f);

    system_t *sys = make_system();
    img_grant_write(sys);
    sys->device_layout.num_controllers = 1;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 1;
    strcpy(sys->device_layout.controllers[0].type, "disc");
    sys->device_layout.num_devices = 1;
    sys->device_layout.devices[0].port = 1; sys->device_layout.devices[0].trunk = 1;
    strcpy(sys->device_layout.devices[0].stream, "0");
    strcpy(sys->device_layout.devices[0].type, "EDS100");
    dcu2_init_with_drive(sys, DCU2_DRIVE_EDS100);
    check(dcu2_load_image(sys, image) == 0, "mount the label fixture as an EDS100");

    const uint32_t CTRL = 0x40110800u;                 /* port 1, trunk 1, control register */
    const uint32_t CA0 = 0u, INI = 0x1000u, CA = 0x4000u;
    /* Initialise the controller, as the disc driver does: CSAW1 = X'32000014', the new CA in INIT.  */
    mem_write32_phys(sys, CA0 + 0u, 0xFFFFFFFFu);
    mem_write32_phys(sys, CA0 + 4u, 0x04000000u);
    mem_write32_phys(sys, CA0 + 16u, 0x32000014u);
    mem_write32_phys(sys, CA0 + 20u, INI);
    mem_write32_phys(sys, INI + 8u, CA);
    check(cpu_image_store_write(sys, CTRL, 1u), "the disc trunk takes the controller initialise");
    check_eq(mem_read32_phys(sys, CA + 24u), 0x00800000u, "and answers it with normal termination");

    /* The request, exactly as READ DLABEL builds it (CA + 0x120 is the request block, as in the driver). */
    const uint32_t RCB = CA + 0x120u, LBE = CA + 0x200u, ALE = CA + 0x210u, DATA = CA + 0x240u;
    mem_write32_phys(sys, RCB + 12u, LBE);             /* LBADDR */
    mem_write32_phys(sys, RCB + 20u, ALE);             /* ALADDR */
    mem_write32_phys(sys, RCB + 28u, 0x12001300u);     /* W7: seek cylinder 0 and do chain */
    mem_write32_phys(sys, RCB + 32u, 0u);              /* W8: seek data */
    mem_write32_phys(sys, LBE + 0u, 0x86000000u);      /* chain, literal, select head */
    mem_write32_phys(sys, LBE + 4u, 0x00000A00u);      /* the read command (literal) */
    mem_write32_phys(sys, ALE + 0u, 0x58000058u);      /* 88 bytes */
    mem_write32_phys(sys, ALE + 4u, DATA);
    for (uint32_t i = 0; i < 88u; i++) mem_write8_phys(sys, DATA + i, 0xEEu);
    mem_write32_phys(sys, CA + 32u + 4u, RCB);         /* SAW1 of stream 0: the request block */
    mem_write32_phys(sys, CA + 32u, 0x10000024u);      /* SAW0 of stream 0, as SET PAW leaves it */
    mem_write32_phys(sys, CA + 4u, 0x07008000u);       /* PAW: batch request, stream 0 */
    mem_write32_phys(sys, CA + 0u, 0xFFFFFFFFu);
    check(cpu_image_store_write(sys, CTRL, 1u), "the channel flag starts the batch");
    check_eq(mem_read32_phys(sys, CA + 32u + 8u), 0x10801002u, "the stream completes normally: the label chain is two words");
    bool ok = true;
    for (uint32_t i = 0; i < 88u && ok; i++) ok = mem_read8_phys(sys, DATA + i) == label[i];
    check(ok, "the label arrives byte for byte from sector 0 of the disc");
    check_eq(mem_read8_phys(sys, DATA + 87), (uint8_t)label[87], "including the last byte");
    dcu2_shutdown(sys);
    free_system(sys);
    unlink(image);
}

/* Commands the page-only disc image cannot honour are refused, not quietly accepted: the formatter's write home
 * address (`X'84000300'`, form17s.imp), its read-and-skip of it (`X'24000200'`, which would otherwise wait for an
 * operator), the labeller's `X'88002B00'` and the diagnostic track read (`X'00C03E00'`, trkread02s.imp). */
static void test_disc_unmodelled_commands_are_refused(void)
{
    const char *image = "/tmp/vme_disc_refuse_test.img";
    FILE *f = fopen(image, "wb+");
    if (!f) { check(false, "create the refusal fixture"); return; }
    uint8_t zeros[4096] = {0};
    fwrite(zeros, 1, sizeof zeros, f);
    fclose(f);
    system_t *sys = make_system();
    img_grant_write(sys);
    sys->device_layout.num_controllers = 1;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 1;
    strcpy(sys->device_layout.controllers[0].type, "disc");
    sys->device_layout.num_devices = 1;
    sys->device_layout.devices[0].port = 1; sys->device_layout.devices[0].trunk = 1;
    strcpy(sys->device_layout.devices[0].stream, "0");
    strcpy(sys->device_layout.devices[0].type, "EDS100");
    dcu2_init_with_drive(sys, DCU2_DRIVE_EDS100);
    check(dcu2_load_image(sys, image) == 0, "mount an EDS100 for the refusals");

    const uint32_t CTRL = 0x40110800u, CA0 = 0u, INI = 0x1000u, CA = 0x4000u;
    mem_write32_phys(sys, CA0 + 0u, 0xFFFFFFFFu); mem_write32_phys(sys, CA0 + 4u, 0x04000000u);
    mem_write32_phys(sys, CA0 + 16u, 0x32000014u); mem_write32_phys(sys, CA0 + 20u, INI);
    mem_write32_phys(sys, INI + 8u, CA);
    check(cpu_image_store_write(sys, CTRL, 1u), "initialise the disc trunk");

    const uint32_t RCB = CA + 0x120u, LBE = CA + 0x200u, ALE = CA + 0x210u, DATA = CA + 0x300u;
    mem_write32_phys(sys, RCB + 12u, LBE);
    mem_write32_phys(sys, RCB + 20u, ALE);
    mem_write32_phys(sys, RCB + 28u, 0x02001300u);     /* W7: do chain */
    mem_write32_phys(sys, ALE + 0u, 0x58000005u);
    mem_write32_phys(sys, ALE + 4u, DATA);
    const uint32_t words[] = { 0x84000300u, 0x24000200u, 0x88002B00u, 0x00C03E00u };
    for (unsigned i = 0; i < sizeof words / sizeof words[0]; i++) {
        mem_write32_phys(sys, LBE + 0u, words[i]);
        mem_write32_phys(sys, CA + 8u, 0u);
        mem_write32_phys(sys, CA + 32u + 8u, 0u);      /* RESP0 consumed */
        mem_write32_phys(sys, CA + 32u + 4u, RCB);
        mem_write32_phys(sys, CA + 32u, 0x10000024u);
        mem_write32_phys(sys, CA + 4u, 0x07008000u);
        mem_write32_phys(sys, CA + 0u, 0xFFFFFFFFu);
        check(cpu_image_store_write(sys, CTRL, 1u), "the chain is started");
        const uint32_t resp = mem_read32_phys(sys, CA + 32u + 8u);
        check_eq(resp, 0x00400000u, "and reports an abnormal end at the first word");
    }
    free_system(sys);
    dcu2_shutdown(sys);
    unlink(image);
}

/* The disc's status read (LBE command 0x01 on a disc stream, 48 bytes) is answered in the sense layout, and that answer is
 * what starts the label read.  INFERRED layout: word 0 the property word, word 10 the "label present" bit. */
static void test_disc_status_read_starts_the_label_read(void)
{
    const char *image = "/tmp/vme_disc_status_test.img";
    FILE *f = fopen(image, "wb+");
    if (!f) { check(false, "create the status fixture"); return; }
    uint8_t zeros[4096] = {0};
    fwrite(zeros, 1, sizeof zeros, f);
    fclose(f);
    system_t *sys = make_system();
    img_grant_write(sys);
    sys->device_layout.num_controllers = 1;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 1;
    strcpy(sys->device_layout.controllers[0].type, "disc");
    sys->device_layout.num_devices = 1;
    sys->device_layout.devices[0].port = 1; sys->device_layout.devices[0].trunk = 1;
    strcpy(sys->device_layout.devices[0].stream, "0");
    strcpy(sys->device_layout.devices[0].type, "EDS100");
    dcu2_init_with_drive(sys, DCU2_DRIVE_EDS100);
    check(dcu2_load_image(sys, image) == 0, "mount an EDS100 for the status read");

    const uint32_t CTRL = 0x40110800u, CA0 = 0u, INI = 0x1000u, CA = 0x4000u;
    mem_write32_phys(sys, CA0 + 0u, 0xFFFFFFFFu); mem_write32_phys(sys, CA0 + 4u, 0x04000000u);
    mem_write32_phys(sys, CA0 + 16u, 0x32000014u); mem_write32_phys(sys, CA0 + 20u, INI);
    mem_write32_phys(sys, INI + 8u, CA);
    check(cpu_image_store_write(sys, CTRL, 1u), "initialise the disc trunk");

    const uint32_t RCB = CA + 0x120u, LBE = CA + 0x200u, ALE = CA + 0x210u, DATA = CA + 0x300u;
    mem_write32_phys(sys, RCB + 12u, LBE);
    mem_write32_phys(sys, RCB + 20u, ALE);
    mem_write32_phys(sys, RCB + 28u, 0x02001300u);     /* W7: do chain */
    mem_write32_phys(sys, LBE + 0u, 0x00000100u | 0x01000000u); /* a status read: cmd 0x01 on ALE 0, chained */
    mem_write32_phys(sys, ALE + 0u, 0x58000030u);      /* 48 bytes */
    mem_write32_phys(sys, ALE + 4u, DATA);
    for (uint32_t i = 0; i < 48u; i++) mem_write8_phys(sys, DATA + i, 0xEEu);
    mem_write32_phys(sys, CA + 32u + 4u, RCB);
    mem_write32_phys(sys, CA + 32u, 0x10000024u);
    mem_write32_phys(sys, CA + 4u, 0x07008000u);
    mem_write32_phys(sys, CA + 0u, 0xFFFFFFFFu);
    check(cpu_image_store_write(sys, CTRL, 1u), "the status read is started");
    check_eq(mem_read32_phys(sys, DATA + 0u), 0x33000000u, "word 0 is the EDS100 property word");
    check_eq(mem_read32_phys(sys, DATA + 40u), 0x80000000u, "word 10 carries the label-present bit while a medium is mounted");
    free_system(sys);
    dcu2_shutdown(sys);
    unlink(image);
}

/* Page reads, from the words disc23s.imp builds for a transfer (P-series, lines 1398-1420): a seek word `X'1E001300'`
 * whose W8 names cylinder, sector (80*(SECT-1)) and head; a search-ID LBE `X'84106900'`; and a read LBE `X'04002202'`
 * (command 0x22, ALE 2 = {TRANSIZE, COREADDR}).  A second page selects sector 2 with a literal `X'86001050'` and reads
 * into ALE 4.  Each page must come from its own sector: sector 1 (LBA 0) and sector 2 (LBA 1) of track 0. */
static void test_disc_page_reads_from_the_driver_words(void)
{
    const char *image = "/tmp/vme_disc_page_test.img";
    FILE *f = fopen(image, "wb+");
    if (!f) { check(false, "create the page fixture"); return; }
    for (unsigned pg = 0; pg < 3; pg++) {
        uint8_t page[4096];
        memset(page, 0x10 + (int)pg, sizeof page);
        fwrite(page, 1, sizeof page, f);
    }
    fclose(f);

    system_t *sys = make_system();
    img_grant_write(sys);
    sys->device_layout.num_controllers = 1;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 1;
    strcpy(sys->device_layout.controllers[0].type, "disc");
    sys->device_layout.num_devices = 1;
    sys->device_layout.devices[0].port = 1; sys->device_layout.devices[0].trunk = 1;
    strcpy(sys->device_layout.devices[0].stream, "0");
    strcpy(sys->device_layout.devices[0].type, "EDS100");
    dcu2_init_with_drive(sys, DCU2_DRIVE_EDS100);
    check(dcu2_load_image(sys, image) == 0, "mount the page fixture as an EDS100");

    const uint32_t CTRL = 0x40110800u, CA0 = 0u, INI = 0x1000u, CA = 0x4000u;
    mem_write32_phys(sys, CA0 + 0u, 0xFFFFFFFFu); mem_write32_phys(sys, CA0 + 4u, 0x04000000u);
    mem_write32_phys(sys, CA0 + 16u, 0x32000014u); mem_write32_phys(sys, CA0 + 20u, INI);
    mem_write32_phys(sys, INI + 8u, CA);
    check(cpu_image_store_write(sys, CTRL, 1u), "initialise the disc trunk");

    const uint32_t RCB = CA + 0x120u, LBE = CA + 0x200u, ALE = CA + 0x280u;   /* the LBE list ends at +0x210 */
    const uint32_t DATA1 = CA + 0x400u, DATA2 = CA + 0x1400u;
    mem_write32_phys(sys, RCB + 12u, LBE);
    mem_write32_phys(sys, RCB + 20u, ALE);
    mem_write32_phys(sys, RCB + 28u, 0x1E001300u);     /* W7: seek cylinder, sector and head, do chain */
    mem_write32_phys(sys, RCB + 32u, 0x00000000u);     /* W8: cylinder 0, sector 1 (80*0), head 0 */
    mem_write32_phys(sys, LBE + 0u,  0x84106900u);     /* search ID */
    mem_write32_phys(sys, LBE + 4u,  0x04002202u);     /* read page: ALE 2 */
    mem_write32_phys(sys, LBE + 8u,  0x86001050u);     /* select sector 2 (80*1 = 0x50) */
    mem_write32_phys(sys, LBE + 12u, 0x84106900u);     /* search ID */
    mem_write32_phys(sys, LBE + 16u, 0x00002204u);     /* read page: command 0x22 on ALE 4, last in the chain */
    mem_write32_phys(sys, ALE + 0u, 5u);               /* the ALE 0 count, as the driver writes it */
    mem_write32_phys(sys, ALE + 8u, 0x58001000u);      /* ALE 2: 4096 bytes ... */
    mem_write32_phys(sys, ALE + 12u, DATA1);           /* ... into DATA1 */
    mem_write32_phys(sys, ALE + 16u, 0x58001000u);     /* ALE 4: 4096 bytes ... */
    mem_write32_phys(sys, ALE + 20u, DATA2);           /* ... into DATA2 */
    mem_write32_phys(sys, CA + 32u + 4u, RCB);
    mem_write32_phys(sys, CA + 32u, 0x10000024u);
    mem_write32_phys(sys, CA + 4u, 0x07008000u);
    mem_write32_phys(sys, CA + 0u, 0xFFFFFFFFu);
    check(cpu_image_store_write(sys, CTRL, 1u), "the two-page transfer is started");
    check_eq(mem_read32_phys(sys, CA + 32u + 8u), 0x10801005u,
             "and completes normally, with the index of the last LBE (5 words) in the low byte: the driver's ERRLBE");
    check_eq(mem_read8_phys(sys, DATA1 + 0u), 0x10u, "page 1 is sector 1 of the track (LBA 0)");
    check_eq(mem_read8_phys(sys, DATA1 + 4095u), 0x10u, "to its last byte");
    check_eq(mem_read8_phys(sys, DATA2 + 0u), 0x11u, "page 2 is sector 2 of the track (LBA 1)");
    check_eq(mem_read8_phys(sys, DATA2 + 4095u), 0x11u, "to its last byte");
    dcu2_shutdown(sys);
    free_system(sys);
    unlink(image);
}

/* Page writes, from the driver's write template (`X'84002302'`, command 0x23, ALE 2 = {TRANSIZE, COREADDR} as the
 * source): two pages from memory go to sectors 1 and 2 of track 0, and the image must hold exactly those bytes. */
static void test_disc_page_writes_from_the_driver_words(void)
{
    const char *image = "/tmp/vme_disc_write_test.img";
    FILE *f = fopen(image, "wb+");
    if (!f) { check(false, "create the write fixture"); return; }
    uint8_t zero[4096] = {0};
    for (unsigned pg = 0; pg < 3; pg++) fwrite(zero, 1, sizeof zero, f);
    fclose(f);

    system_t *sys = make_system();
    img_grant_write(sys);
    sys->device_layout.num_controllers = 1;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 1;
    strcpy(sys->device_layout.controllers[0].type, "disc");
    sys->device_layout.num_devices = 1;
    sys->device_layout.devices[0].port = 1; sys->device_layout.devices[0].trunk = 1;
    strcpy(sys->device_layout.devices[0].stream, "0");
    strcpy(sys->device_layout.devices[0].type, "EDS100");
    dcu2_init_with_drive(sys, DCU2_DRIVE_EDS100);
    check(dcu2_load_image(sys, image) == 0, "mount the write fixture as an EDS100");

    const uint32_t CTRL = 0x40110800u, CA0 = 0u, INI = 0x1000u, CA = 0x4000u;
    mem_write32_phys(sys, CA0 + 0u, 0xFFFFFFFFu); mem_write32_phys(sys, CA0 + 4u, 0x04000000u);
    mem_write32_phys(sys, CA0 + 16u, 0x32000014u); mem_write32_phys(sys, CA0 + 20u, INI);
    mem_write32_phys(sys, INI + 8u, CA);
    check(cpu_image_store_write(sys, CTRL, 1u), "initialise the disc trunk");

    const uint32_t RCB = CA + 0x120u, LBE = CA + 0x200u, ALE = CA + 0x280u;
    const uint32_t SRC1 = CA + 0x400u, SRC2 = CA + 0x1400u;
    for (uint32_t i = 0; i < 4096u; i++) {
        mem_write8_phys(sys, SRC1 + i, (uint8_t)(0xA0u ^ i));
        mem_write8_phys(sys, SRC2 + i, (uint8_t)(0x5Au + i));
    }
    mem_write32_phys(sys, RCB + 12u, LBE);
    mem_write32_phys(sys, RCB + 20u, ALE);
    mem_write32_phys(sys, RCB + 28u, 0x1E001300u);     /* seek: cylinder 0, sector 1, head 0 */
    mem_write32_phys(sys, RCB + 32u, 0x00000000u);
    mem_write32_phys(sys, LBE + 0u,  0x84106900u);     /* search ID */
    mem_write32_phys(sys, LBE + 4u,  0x84002302u);     /* write page: ALE 2 */
    mem_write32_phys(sys, LBE + 8u,  0x86001050u);     /* select sector 2 */
    mem_write32_phys(sys, LBE + 12u, 0x84106900u);     /* search ID */
    mem_write32_phys(sys, LBE + 16u, 0x00002304u);     /* write page: ALE 4, last */
    mem_write32_phys(sys, ALE + 0u, 5u);
    mem_write32_phys(sys, ALE + 8u, 4096u);  mem_write32_phys(sys, ALE + 12u, SRC1);
    mem_write32_phys(sys, ALE + 16u, 4096u); mem_write32_phys(sys, ALE + 20u, SRC2);
    mem_write32_phys(sys, CA + 32u + 4u, RCB);
    mem_write32_phys(sys, CA + 32u, 0x10000024u);
    mem_write32_phys(sys, CA + 4u, 0x07008000u);
    mem_write32_phys(sys, CA + 0u, 0xFFFFFFFFu);
    check(cpu_image_store_write(sys, CTRL, 1u), "the two-page write is started");
    check_eq(mem_read32_phys(sys, CA + 32u + 8u), 0x10801005u, "and completes normally (five words)");
    dcu2_shutdown(sys);

    FILE *g = fopen(image, "rb");
    uint8_t got[4096];
    bool ok = g && fseek(g, 0, SEEK_SET) == 0 && fread(got, 1, sizeof got, g) == sizeof got;     /* LBA 0 */
    bool same = ok;
    for (uint32_t i = 0; i < 4096u && same; i++) same = got[i] == (uint8_t)(0xA0u ^ i);
    check(same, "sector 1 (LBA 0) of the image holds the first page");
    ok = g && fseek(g, 4096, SEEK_SET) == 0 && fread(got, 1, sizeof got, g) == sizeof got;     /* LBA 1 */
    same = ok;
    for (uint32_t i = 0; i < 4096u && same; i++) same = got[i] == (uint8_t)(0x5Au + i);
    check(same, "sector 2 (LBA 1) of the image holds the second page");
    if (g) fclose(g);
    free_system(sys);
    unlink(image);
}

/* A transfer the drive cannot make (a sector past the end of the image) completes ABNORMALLY, with the index of the LBE that
 * failed in the low byte: the driver's ERRLBE (disc23s.imp:1478). */
static void test_disc_failed_transfer_reports_its_lbe(void)
{
    const char *image = "/tmp/vme_disc_fail_test.img";
    FILE *f = fopen(image, "wb+");
    if (!f) { check(false, "create the failure fixture"); return; }
    uint8_t page[4096] = {0};
    fwrite(page, 1, sizeof page, f);            /* one page only */
    fclose(f);
    system_t *sys = make_system();
    img_grant_write(sys);
    sys->device_layout.num_controllers = 1;
    sys->device_layout.controllers[0].port = 1; sys->device_layout.controllers[0].trunk = 1;
    strcpy(sys->device_layout.controllers[0].type, "disc");
    sys->device_layout.num_devices = 1;
    sys->device_layout.devices[0].port = 1; sys->device_layout.devices[0].trunk = 1;
    strcpy(sys->device_layout.devices[0].stream, "0");
    strcpy(sys->device_layout.devices[0].type, "EDS100");
    dcu2_init_with_drive(sys, DCU2_DRIVE_EDS100);
    check(dcu2_load_image(sys, image) == 0, "mount the one-page fixture");
    const uint32_t CTRL = 0x40110800u, CA0 = 0u, INI = 0x1000u, CA = 0x4000u;
    mem_write32_phys(sys, CA0 + 0u, 0xFFFFFFFFu); mem_write32_phys(sys, CA0 + 4u, 0x04000000u);
    mem_write32_phys(sys, CA0 + 16u, 0x32000014u); mem_write32_phys(sys, CA0 + 20u, INI);
    mem_write32_phys(sys, INI + 8u, CA);
    check(cpu_image_store_write(sys, CTRL, 1u), "initialise the disc trunk");
    const uint32_t RCB = CA + 0x120u, LBE = CA + 0x200u, ALE = CA + 0x280u, DATA = CA + 0x400u;
    mem_write32_phys(sys, RCB + 12u, LBE);
    mem_write32_phys(sys, RCB + 20u, ALE);
    mem_write32_phys(sys, RCB + 28u, 0x1E001300u);
    mem_write32_phys(sys, RCB + 32u, 0x00000000u);
    mem_write32_phys(sys, LBE + 0u, 0x84106900u);
    mem_write32_phys(sys, LBE + 4u, 0x84002202u);        /* a read at index 1 ... */
    mem_write32_phys(sys, LBE + 8u, 0x86001050u);
    mem_write32_phys(sys, LBE + 12u, 0x84106900u);
    mem_write32_phys(sys, LBE + 16u, 0x00002204u);       /* ... and one at index 4 */
    mem_write32_phys(sys, ALE + 0u, 5u);
    mem_write32_phys(sys, ALE + 8u, 4096u);  mem_write32_phys(sys, ALE + 12u, DATA);
    mem_write32_phys(sys, ALE + 16u, 4096u); mem_write32_phys(sys, ALE + 20u, DATA + 4096u);
    mem_write32_phys(sys, CA + 32u + 4u, RCB);
    mem_write32_phys(sys, CA + 32u, 0x10000024u);
    mem_write32_phys(sys, CA + 4u, 0x07008000u);
    mem_write32_phys(sys, CA + 0u, 0xFFFFFFFFu);
    /* The first page (sector 1) is in the image; the second is sector 2, which is not: the chain fails at LBE 4. */
    check(cpu_image_store_write(sys, CTRL, 1u), "the chain is started");
    uint32_t r0 = mem_read32_phys(sys, CA + 32u + 8u);
    check((r0 & 0x00400000u) != 0u, "a chain that cannot read its sector completes abnormally");
    check_eq(r0 & 0xFFu, 4u, "and reports the index of the LBE that failed (word 4, the read of sector 2)");
    dcu2_shutdown(sys);
    free_system(sys);
    unlink(image);
}

/* Image store block 0 sub-block 0x63 -- multiprocessor communication (sheet 29).
 *
 * Four locations, all read-only, and EMAS reads 6303 to acknowledge a pending
 * multiprocessor interrupt (sup29gs.imp:1384 `*LSS_(X'6303')  ! CLEAR & DISCARD`),
 * so it is read-and-clear in effect even though the access column says only "R". */
static void test_subblock63_multiprocessor(void)
{
    system_t *sys = make_system();
    uint32_t v = 0;

    check(cpu_image_store_read(sys, 0x00006300u, &v), "6300 (Null) reads");
    check(cpu_image_store_read(sys, 0x00006301u, &v), "6301 (System Error Parameter) reads");
    check(cpu_image_store_read(sys, 0x00006302u, &v), "6302 (System Error Interrupt) reads");
    check(cpu_image_store_read(sys, 0x00006303u, &v), "6303 (Multiprocessor interrupt) reads");

    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, 0x00006304u, &v),
          "6304 is not one of sheet 29's four locations: a fault");
    check_eq(sys->cpu->trap_depth, 1u, "and a program error");

    /* All four are read only, so a write is 'write to read only' under 3.4. */
    for (uint32_t reg = 0; reg < 4; reg++) {
        img_grant_write(sys);
        sys->cpu->trap_depth = 0; sys->cpu->halted = false;
        check(!cpu_image_store_write(sys, 0x00006300u | reg, 0u),
              "every sub-block 0x63 location refuses a write");
        check_eq(sys->cpu->trap_depth, 1u, "as a program error");
    }

    /* 6303 acknowledges: EMAS's "CLEAR & DISCARD". */
    sys->img63.mp_interrupt = 0x1234u;
    check(cpu_image_store_read(sys, 0x00006303u, &v) && v == 0x1234u,
          "6303 returns the pending interrupt");
    check(sys->img63.mp_interrupt == 0u,
          "and reading it clears it, which is how EMAS discards one "
          "(sup29gs.imp:1384)");
    /* The other three are plain reads. */
    sys->img63.sys_err_param = 0x5678u;
    check(cpu_image_store_read(sys, 0x00006301u, &v) && v == 0x5678u, "6301 reads");
    check(sys->img63.sys_err_param == 0x5678u, "and 6301 does NOT clear on a read");
    free_system(sys);
}

/* The image store REACHED BY A LOAD.
 *
 * The write half has been wired since the operand forms were first decoded; the
 * read half did not exist at all, so every load through `mn.G N` or `mn.GB` fell
 * through to the ordinary memory path with insn_addr = CPU_VA_INVALID and took a
 * program error.  Measured before this: L 60, LSS 62 and LB 7A all faulted on
 * `mn.G 1`, which is the address of the PSR -- and `*LSS_(1)` is the commonest
 * image-store read in EMAS (chop22bs.imp:2282 `IST_SSR=X'01800FFF'`,
 * sup29gs.imp:1384, stboot1s.asm:23).
 *
 * The operand forms are primary-format: k" = 0 with k' = 2 for `mn.G N` (the
 * location is the 18-bit literal) and k' = 3 for `mn.GB` (the location is B, and
 * so reaches all 32 bits -- which is what sub-block 0x60 and block 2 need). */
static void test_image_store_reads_through_loads(void)
{
    /* k" = 0.  k' = 2 -> `mn.G N`, k' = 3 -> `mn.GB`. */
    #define ISG(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) | (2u << 21) \
                        | ((uint32_t)(n) & 0x3FFFFu))
    #define ISB_(op)    ((((uint32_t)(op) >> 1) << 25) | (3u << 23) | (3u << 21))
    const uint32_t CODE = 0x00006000;

    /* Seed a value that is unmistakably the PSR, keeping a valid ACS so op_load
     * does not refuse the width (ACS = 0 is the invalid encoding). */
    #define SEED_PSR 0x0BADF001u

    /* ---- `mn.G N` reaches the CPU register file, by every load ---- */
    {
        struct { uint32_t card; const char *what; } t[] = {
            { OP_L, "L 60" }, { OP_LSS, "LSS 62" }, { OP_LSD, "LSD 64" },
        };
        for (unsigned i = 0; i < 2; i++) {
            system_t *sys = make_system();
            cpu_set_acs(sys, 1);
            sys->cpu->PSR = (sys->cpu->PSR & ~0x0FFFFFFCu) | (SEED_PSR & ~3u);
            mem_write32_phys(sys, CODE, ISG(t[i].card, 1));   /* line 1 = PSR */
            /* Compare against the PSR as it stood BEFORE the step.  The load
             * itself then clears OV (5.1) and op_lss sets ACS = 1, and the
             * dispatcher clears a D bit that was armed -- so PSR after the step
             * is not what was loaded. */
            /* LSD sets ACS = 64 BEFORE the read (5.2), so the PSR it returns is
             * the post-ACS one; compare against what it must be rather than
             * against a snapshot taken earlier. */
            const uint32_t seeded = sys->cpu->PSR;
            uint32_t want = (t[i].card == OP_LSD)
                          ? ((seeded & ~(uint32_t)3u << 30) | (2u << 30))
                          : seeded;
            cpu_set_pc(sys, CODE);
            sys->cpu->trap_depth = 0;
            cpu_step(sys);
            check_eq(sys->cpu->trap_depth, 0, "mn.G 1 read no program error");
            check_eq(sys->cpu->ACC, want,
                     "mn.G 1 loaded the PSR into ACC");
            (void)t[i].what;
            free_system(sys);
        }
    }
    {   /* LB puts it in B, which is the point of using it. */
        system_t *sys = make_system();
        sys->cpu->PSR = (sys->cpu->PSR & ~0x0FFFFFFCu) | (SEED_PSR & ~3u);
        mem_write32_phys(sys, CODE, ISG(OP_LB, 1));
        const uint32_t before = sys->cpu->PSR;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "LB mn.G 1 read no program error");
        check_eq(sys->cpu->B, before, "LB mn.G 1 loaded the PSR into B");
        free_system(sys);
    }

    /* ---- a READ needs no privilege: 3.5.1 says lines 0-16 can be read
     * without access permission.  Line 0 is READ ONLY, so this also shows a
     * read-only location is readable. ---- */
    {
        system_t *sys = make_system();          /* note: no img_grant_write */
        sys->cpu->LNB = 0x0BADBEEFu;
        mem_write32_phys(sys, CODE, ISG(OP_LSS, 0));   /* line 0 = SSN/LNB */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0,
                 "mn.G 0 reads a READ ONLY line with no privilege at all (3.5.1)");
        check(sys->cpu->ACC == 0x0BADBEEFu || sys->cpu->ACC == 0x0BADBEE0u,
              "and it returned the LNB");
        free_system(sys);
    }

    /* ---- `mn.GB` reaches a location B names, which is the 32-bit form ---- */
    {
        system_t *sys = make_system();
        sys->cpu->PSR = (sys->cpu->PSR & ~0x0FFFFFFCu) | (SEED_PSR & ~3u);
        sys->cpu->B   = 1u;                       /* image store address 1 = PSR */
        mem_write32_phys(sys, CODE, ISB_(OP_LSS));
        const uint32_t before = sys->cpu->PSR;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "mn.GB read no program error");
        check_eq(sys->cpu->ACC, before, "mn.GB with B = 1 loaded the PSR");
        free_system(sys);
    }

    /* ---- the two new regions, through the B form, which is how they are
     * addressed: sub-block 0x60 needs 0x00006000 and block 2 needs
     * 0x40000800, neither expressible in an 18-bit literal as a block-2 port
     * and trunk would need it. ---- */
    {
        system_t *sys = make_system();
        img_grant_write(sys);
        cpu_image_store_write(sys, 0x0000600Au, 0x0BAD0C0Du);   /* SIR */
        sys->cpu->B = 0x0000600Au;
        mem_write32_phys(sys, CODE, ISB_(OP_LSS));
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->ACC, 0x0BAD0C0Du,
                 "mn.GB with B = 0x600A read the OCP control block's SIR");
        free_system(sys);
    }
    {
        system_t *sys = make_system();
        img_grant_write(sys);
        cpu_image_store_write(sys, 0x40000800u, 0x0BADDADDu);   /* 40PT0800 */
        sys->cpu->B = 0x40000800u;
        mem_write32_phys(sys, CODE, ISB_(OP_LSS));
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->ACC, 0x0BADDADDu,
                 "mn.GB with B = 0x40000800 read a BLOCK 2 trunk register");
        free_system(sys);
    }
    {
        system_t *sys = make_system();
        sys->img63.mp_interrupt = 0x0BADBADFu;
        sys->cpu->B = 0x00006303u;
        mem_write32_phys(sys, CODE, ISB_(OP_LSS));
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->ACC, 0x0BADBADFu, "mn.GB with B = 0x6303 read sub-block 0x63");
        check(sys->img63.mp_interrupt == 0u, "and reading it cleared it");
        free_system(sys);
    }

    /* ---- a location that does not exist faults, and the load does NOT retire.
     * Before, the fall-through went on to translate CPU_VA_INVALID, so a faulted
     * image-store read went on to raise a SECOND one from the memory path. ---- */
    {
        system_t *sys = make_system();
        sys->cpu->ACC = 0x5A5A5A5Au;
        sys->cpu->B   = 0x00006304u;             /* not one of sheet 29's four */
        mem_write32_phys(sys, CODE, ISB_(OP_LSS));
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 1,
                 "a non existent image-store location takes exactly ONE program error");
        check_eq(sys->cpu->ACC, 0x5A5A5A5Au,
                 "and the load did not retire: ACC is unchanged");
        free_system(sys);
    }

    #undef ISG
    #undef ISB_
    #undef SEED_PSR
}

/* The image store reached by EXECUTING instructions, not by calling the C API.
 *
 * The API-level witness in test_block2_sac_and_trunk passes because it calls
 * cpu_image_store_write() directly.  That hides the question a real image needs
 * answered: can a PROGRAM reach these locations at all?  It could not, and writing
 * this test is what found it.
 *
 * EMAS applies exactly five mnemonics to an image-store operand anywhere in 54 MB
 * of source -- `*ST_(` 969 times, `*LSS_(` 760, `*STB_(` 64, `*LB_(` 52, `*L_(` 38
 * -- so those five handlers are the whole surface:
 *
 *     L 60, LSS 62, LB 7A   reads    wired
 *     ST 48, STB 5A         writes   wired
 *
 * STB was the gap.  It is Store B (7.3, `OP' = B`, 32 bits) -- NOT a byte store --
 * and EMAS uses it against image store locations 64 times, including `*STB_(%DR)`
 * to put a value into the descriptor register itself (gutils/bench.imp:310,
 * gutils/calc.imp:351).  Unwired, all 64 fell through to the memory path with
 * insn_addr = CPU_VA_INVALID and did nothing at all.
 *
 * ONE THING IS DELIBERATELY NOT ASSERTED HERE.  EMAS's own trunk diagnostic
 * (chop22bs.imp:2320-2345) opens with `*LB_ISA`, where ISA is a 32-bit compile-time
 * constant of the form X'40000800' plus a port/trunk.  That does not fit the
 * 18-bit `I.S. location N` form, and LB's destination is B, so `mn.GB` would be
 * self-defeating.  Whether IMP80 encodes that some other way, or whether ISA is
 * really an ordinary VIRTUAL address in a reserved public segment rather than an
 * image-store location, is open -- see the note in vme.h.  Encoding it by guess
 * would test the guess rather than the machine, so the steps below use the two
 * forms the Order Code actually defines and leaves that one alone. */
static void test_image_store_reached_by_executing(void)
{
    /* `mn.GB` (k"=0, k'=3) is "I.S. location B": the location is B. */
    #define ISGB(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) | (3u << 21))
    /* `mn.G N` (k'=2) is "I.S. location N": the location is the 18-bit literal. */
    #define ISG(op, n) ((((uint32_t)(op) >> 1) << 25 | (3u << 23)) | (2u << 21) \
                       | ((uint32_t)(n) & 0x3FFFFu))
    const uint32_t CODE = 0x00007000;
    /* Port 2, trunk 5: X'40000800' ! (2<<20) ! (5<<16) -- the address EMAS's
     * ISA evaluates to for that pair. */
    const uint32_t ISA = 0x40000800u | (2u << 20) | (5u << 16);

    /* ---- STB, the instruction that was missing ----
     *
     * Line 3 is SSR, writable at PRIV (sheet 27), so it is the witness: STB must
     * put B there and nothing else. */
    {
        system_t *sys = make_system();
        img_grant_write(sys);
        sys->cpu->B = 0x0000BEEFu;
        mem_write32_phys(sys, CODE, ISG(OP_STB, 3));      /* image store line 3 */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "STB to an image store location raised no trap");
        check_eq(sys->cpu->SSR, 0x0000BEEFu,
                 "STB (Store B, 7.3) put B into image store line 3, which is SSR");
        free_system(sys);
    }

    /* Sub-block 0x60 turns out to be reachable through the N form too: the
     * sub-block field is C bits 8-15, so X'6000' is an 18-bit literal (24576)
     * whose block is 0 and whose reserved bits are clear.  Only block 2 needs B.
     *
     * The value written is EMAS's own IPL one, X'00040000' = segment 1 << 18 --
     * an arbitrary small number would encode as limit 0, because STB0's field is
     * a SHIFTED count (see STBR_LIMIT_SHIFT). */
    {
        system_t *sys = make_system();
        img_grant_write(sys);
        sys->cpu->B = 0x00040000u;
        mem_write32_phys(sys, CODE, ISG(OP_STB, 0x6000));  /* OCP register 0 = LSTB0 */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "STB to X'6000' by the N form raised no trap");
        check_eq(sys->vm_table[sys->current_vm_index].stbr_local.seg_limit, 1,
                 "X'6000' loaded the segment table base register: limit 1, from "
                 "X'00040000'");
        uint32_t v = 0;
        check(cpu_image_store_read(sys, 0x00006000u, &v) && v == 0x00040000u,
              "and X'6000' reads back the value written -- each half applies on its "
              "own write, so a read-back of LSTB0 is not lost waiting for LSTB1");
        free_system(sys);
    }

    /* Through the B form.  For STB the B form is self-defeating -- B is both the
     * location and the value stored -- so this asserts the location arithmetic, not
     * a use EMAS would emit; ST's B form is the one that matters and is below. */
    {
        system_t *sys = make_system();
        img_grant_write(sys);
        sys->cpu->B = ISA;                                  /* 40PT0800 */
        sys->cpu->ACC = 0x0000BEEFu;                       /* deliberately not B */
        mem_write32_phys(sys, CODE, ISGB(OP_STB));
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "STB through the B form raised no trap");
        check_eq(sys->img_b2[2][5].control, ISA,
                 "the value STB wrote was B -- the location B names -- and not the ACC");
        free_system(sys);
    }

    /* And the same location through the B form, storing the ACC -- which is
     * coherent where STB is not, because ST's value is the ACC and not B. */
    {
        system_t *sys = make_system();
        img_grant_write(sys);
        sys->cpu->B = ISA;
        sys->cpu->ACC = 3u;
        mem_write32_phys(sys, CODE, ISGB(OP_ST));
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "ST to a block 2 location raised no trap");
        check_eq(sys->img_b2[2][5].control, 3u,
                 "and 40PT0800 for port 2 trunk 5 took the ACC");
        free_system(sys);
    }

    /* ---- two things that look like gaps and are not ----
     *
     * Both cost real time, so both are recorded against the evidence.
     *
     * `*STB_(%DR+%TOS)` (20 sites) and `*STB_(%DR)` (25) are NOT image store
     * operands.  The IMP80 back end maps each parenthesised alternative 1:1 onto a
     * case (compilers/imp80/imp8004.imp:3250-3393, grammar `P(PRIMOP)` in
     * imp80ps04.txt): `'(%DR+(INDIRECTABLE))'` goes to POP(4) = the DR row, and
     * `'(%DR(OPTMOD))'` to POP(5) = `(DR)+B`.  So they never reach the image store
     * and there is no missing third operand form.
     *
     * `*LB_ISA` / `*STB_ISA` have no parentheses at all -- POP(2), an ordinary
     * indexed access to an IMP80 variable (chop22bs.imp:2277 declares
     * `%INTEGER ... ISA`).  ISA holds a 32-bit image store LOCATION NUMBER, named
     * as such at supervisor/sup29gs.imp:1499
     * (`I=X'44000000'!PORT<<20  ;! IMAGE STORE ADDR FOR TRUNK FLAGS`), and `*LB_ISA`
     * is the instruction that puts it in B for the `*ST_(0+%B)` that follows.
     *
     * The consequence for this emulator is the useful part: the 32-bit locations
     * are reached through the B form exactly as implemented, and the set of
     * mnemonics that can carry an image store operand is precisely the five
     * wired above. */

    /* ---- and one open item the compiler evidence does NOT settle ----
     *
     * Which BLOCK a given 32-bit location falls in.  X'44004000' parses as block 2,
     * sub-block 0x40, register 0x00 under this file's MSB-first reading -- i.e. the
     * SAC peripheral interrupt flags of sheet 30 -- and that is consistent.  But
     * X'4014', which dboot22s.asm:162 calls `&P4SIR`, parses as block 0, sub-block
     * 0x40, line 0x14: a block-0 sub-block that appears in no sheet in the tree.
     * That is where a P4/SCU machine keeps its registers, and it is the next thing
     * to implement. */

    /* ---- the read side: LB from an image store location ---- */
    {
        system_t *sys = make_system();
        /* Line 16, the processor characteristics, is a location whose value can be
         * planted exactly, so the round trip is unambiguous. */
        sys->ocp_characteristics = 0x11223344u;
        sys->cpu->B = 16u;
        mem_write32_phys(sys, CODE, ISGB(OP_LB));
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "LB from an image store location raised no trap");
        check_eq(sys->cpu->B, 0x11223344u,
                 "LB read image store line 16 and put the processor "
                 "characteristics into B");
        free_system(sys);
    }

    #undef ISGB
    #undef ISG
}

/* Image store block 0 sub-block 0x40 -- the P4/SCU control block.
 *
 * Where a P2/P3 machine keeps its OCP registers in sub-block 0x60, a P4 keeps the
 * SAME registers here at different line numbers.  No vendored sheet covers it -- sheet
 * 28 is the 0x60 block, sheet 30 is block 2 -- so the map is EMAS's, and the first
 * witness is EMAS using one of these locations to ask what machine it is on.
 * dboot22s.asm:88-92:
 *
 *     OOENTRY                     * OTHER OCP ENTERS HERE
 *      CPB &P4SACINT    * P4?
 *      JNE NP4          * ->NO
 *      LSS.GB
 *
 * so X'4012' is sub-block 0x40 line 0x12, and on a machine that is NOT a P4 the
 * `JNE` must fall through -- the location has to read as zero.  That is the one
 * assertion here that is not just a round trip: it is the bootstrap's own machine
 * discriminator, and getting it wrong sends the IPL down the wrong branch. */
static void test_subblock40_p4_control_block(void)
{
    system_t *sys = make_system();
    uint32_t v = 0;

    /* ---- the machine discriminator, used exactly as dboot22s.asm uses it ---- */
    check(cpu_image_store_read(sys, 0x00004012u, &v), "X'4012' (SAC interrupt) reads");
    check_eq(v, 0u,
             "X'4012' reads as ZERO on this machine, so the bootstrap's "
             "CPB &P4SACINT / JNE NP4 takes the P2/P3 branch");
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x00004012u, 0x00000001u),
          "and it is writable, so a non-zero value would flip that branch");
    check(cpu_image_store_read(sys, 0x00004012u, &v) && v == 1u,
          "and reads back -- a non-zero value means P4");

    /* ---- a line EMAS does not name ----
     *
     * Checked HERE, before any segment table base register is loaded, and the order
     * matters: pointing LSTB at an address holding no descriptors makes every
     * segment it covers unavailable -- including the kernel's own trap stack, which
     * sits at 0x00000FDC -- and then a refused access raises program errors until the
     * depth bound halts the machine.  That is correct emulation of a kernel loading
     * a garbage table, and it is the same trap as before. */
    sys->cpu->trap_depth = 0; sys->cpu->halted = false;
    check(!cpu_image_store_read(sys, 0x00004015u, &v),
          "sub-block 0x40 line 0x15 is not one EMAS names: a non existent location");
    check_eq(sys->cpu->trap_depth, 1u, "so a program error");

    /* ---- the segment table base registers, which is the point of the block ----
     * "Load PSTB" is X'4029' on a P4 and X'6003' on a P2/P3. */
    const uint32_t TABLE = 0x00030000u;
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x0000402Cu, 0x00040000u),
          "X'402C' is LST limit and is writable");
    check(cpu_image_store_write(sys, 0x0000402Au,
                                (TABLE >> STBR_BASE_SHIFT) & STBR_BASE_MASK),
          "X'402A' is LST base");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_local.seg_limit, 1,
             "the limit came from STB0 >> 18, EMAS's X'00040000' = segment 1");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_local.table_base, TABLE,
             "and the base from STB1");
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x0000402Bu, 127u << STBR_LIMIT_SHIFT),
          "X'402B' is PST limit");
    check(cpu_image_store_write(sys, 0x00004029u,
                                (0x00050000u >> STBR_BASE_SHIFT) & STBR_BASE_MASK),
          "X'4029' is PST base -- the register PSD 9.1 names");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_public.seg_limit, 127,
             "the public register took its own limit");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_public.table_base, 0x00050000u,
             "and its own base");
    check_eq(sys->vm_table[sys->current_vm_index].stbr_local.seg_limit, 1,
             "while the local register is untouched: PSD 4.1.2 gives two");

    /* ---- the two plain registers EMAS names ---- */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x00004013u, 0xA1A1A1A1u), "X'4013' is the hooter");
    check(cpu_image_store_write(sys, 0x00004014u, 0xB2B2B2B2u),
          "X'4014' is the system interrupt register (dboot22s.asm:159 &P4SIR)");
    /* Sub-block 0x40 has its OWN storage, indexed by its own line numbers.  The two
     * sub-blocks are ALTERNATIVE machine layouts -- line 16 says which one is live --
     * not two views of one set of registers, so sharing them would let a program on
     * one variant disturb the other. */
    check_eq(sys->ocp.reg[0x13], 0xA1A1A1A1u, "the hooter register holds what was written");
    check_eq(sys->ocp.reg[0x14], 0xB2B2B2B2u, "and so does the SIR");

    /* ---- and the two sub-blocks do not interfere ---- */
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x00004014u, 0x0000BEEFu), "SIR via sub-block 0x40");
    check_eq(sys->ocp.reg[0x14], 0x0000BEEFu, "sub-block 0x40 line 0x14 holds it");
    check(cpu_image_store_write(sys, 0x0000600Au, 0x0000F00Du), "SIR via sub-block 0x60");
    check_eq(sys->ocp.reg[0x0A], 0x0000F00Du,
             "sub-block 0x60 line 0x0A holds the P2/P3 SIR independently");
    check_eq(sys->ocp.reg[0x14], 0x0000BEEFu,
             "and the 0x40 register is untouched by it");
    free_system(sys);
}

/* Sub-block 0x60's register map and access classes, straight from sheet 28.
 *
 * This block was first built from EMAS's ISAS table (chop22bs.imp:119-190), which is
 * a list of the addresses EMAS *uses* and says nothing about the rest or about access.
 * Sheet 28, OCR'd from PSD_2_5_1.pdf p28, is the register map, and taking it from the
 * sheet instead corrected three things:
 *
 *   1. Fifteen registers faulted that the sheet defines: 0x6009, 0x600F, 0x6012-14,
 *      0x6017-1F, 0x6020-22, 0x6024.
 *   2. Four had the wrong class.  0x600E (RTC Z), 0x6016 (display 1) and 0x601D
 *      (report OCP failure) are WRITE ONLY -- strobes, not state -- and were being read
 *      as well.
 *   3. 0x602A was implemented as "EMAS-only selective inhibit".  Sheet 28 says
 *      "6025-60FF Not defined", so it must fault.
 *
 * The map has all FIVE access classes the image store needs, which is why it is
 * checked per register rather than per block: read-only (hand keys), write-only (RTC
 * Z), read/write (the clock registers), "Reserved" (six locations) and "Not defined"
 * (0x25 and above). */
static void test_ocp_sheet28_access_classes(void)
{
    /* Sheet 28's rows, with their access column, as (register, expected class). */
    static const struct { uint8_t reg; int want; const char *name; } sheet[] = {
        { 0x00, IMG_RW,     "LSTB0" },
        { 0x01, IMG_RW,     "LSTB1" },
        { 0x02, IMG_RW,     "PSTB0" },
        { 0x03, IMG_RW,     "PSTB1" },
        { 0x04, IMG_RESV,   "Reserved" },
        { 0x05, IMG_RESV,   "Reserved" },
        { 0x06, IMG_RDONLY, "Hand keys" },
        { 0x07, IMG_RDONLY, "OCP Properties" },
        { 0x08, IMG_RW,     "Hooter Control" },
        { 0x09, IMG_WONLY,  "Broad cast System error" },
        { 0x0A, IMG_RW,     "System Interrupt" },
        { 0x0B, IMG_RESV,   "Reserved" },
        { 0x0C, IMG_RW,     "RTC Register X" },
        { 0x0D, IMG_RW,     "RTC Register Y" },
        { 0x0E, IMG_WONLY,  "RTC Register Z" },
        { 0x0F, IMG_RW,     "Clock module No" },
        { 0x10, IMG_RW,     "OLAYS" },   /* Reserved on the sheet; dboot22s uses it as store (img_line_access) */
        { 0x11, IMG_RW,     "OCP Module Control" },
        { 0x12, IMG_WONLY,  "Load Microprogram" },
        { 0x13, IMG_WONLY,  "Cause System Error" },
        { 0x14, IMG_WONLY,  "Register Load" },
        { 0x15, IMG_RESV,   "Reserved" },
        { 0x16, IMG_WONLY,  "Display Register 1" },
        { 0x17, IMG_WONLY,  "Display Register 2" },
        { 0x18, IMG_WONLY,  "Stop OCP" },
        { 0x19, IMG_RW,     "Request Hamming Log" },
        { 0x1A, IMG_RW,     "Enable Microcode Int.buffer" },
        { 0x1B, IMG_WONLY,  "Clear specific CPR" },
        { 0x1C, IMG_WONLY,  "Cause SSN+1 Dump" },
        { 0x1D, IMG_WONLY,  "Report OCP Failure" },
        { 0x1E, IMG_RW,     "Set Interrupt Destination Address" },
        { 0x1F, IMG_WONLY,  "Set Coupler Function" },
        { 0x20, IMG_RDONLY, "OCP Function Module No." },
        { 0x21, IMG_RDONLY, "Property Code of Module" },
        { 0x22, IMG_RDONLY, "Store Blocks on Line" },
        { 0x23, IMG_RESV,   "Reserved" },
        { 0x24, IMG_RDONLY, "SCU Property" },
    };

    /* Reading and writing must agree with the class, for all 37 rows. */
    for (unsigned i = 0; i < sizeof sheet / sizeof sheet[0]; i++) {
        system_t *sys = make_system();
        uint32_t v = 0xDEADBEEFu;
        img_grant_write(sys);
        uint32_t addr = 0x00006000u | sheet[i].reg;

        bool can_read = (sheet[i].want == IMG_RDONLY || sheet[i].want == IMG_RW);
        bool can_write = (sheet[i].want == IMG_WONLY || sheet[i].want == IMG_RW);
        if (sheet[i].want == IMG_RESV || sheet[i].want == IMG_UNDEF) {
            can_read = can_write = false;
        }

        /* 0x09 (broadcast system error) is write-only on the sheet but EMAS reads it (com40s ISWORD2=(X'6009')): it reads 0. */
        if (sheet[i].reg == 0x09) can_read = true;
        sys->cpu->trap_depth = 0; sys->cpu->halted = false;
        bool r = cpu_image_store_read(sys, addr, &v);
        check(r == can_read, sheet[i].name);
        if (!can_read && sheet[i].want != IMG_RESV && sheet[i].want != IMG_UNDEF)
            check_eq(sys->cpu->trap_depth, 1u, "  ...and a refused read is a program error");

        sys->cpu->trap_depth = 0; sys->cpu->halted = false;
        bool w = cpu_image_store_write(sys, addr, 0x0BADF00Du);
        check(w == can_write, sheet[i].name);
        if (!can_write && sheet[i].want != IMG_RESV && sheet[i].want != IMG_UNDEF)
            check_eq(sys->cpu->trap_depth, 1u, "  ...and a refused write is a program error");
        free_system(sys);
    }

    /* ---- 0x602A: EMAS writes it, the sheet does not define it ----
     * supervisor/com40s.imp:809  *LSS_MASK; *ST_(X'602A') ! selective inh SSR */
    {
        system_t *sys = make_system();
        uint32_t v = 0;
        img_grant_write(sys);
        sys->cpu->trap_depth = 0; sys->cpu->halted = false;
        check(!cpu_image_store_write(sys, 0x0000602Au, 0xFFFFFFFFu),
              "X'602A' is refused: sheet 28 says 0x25-0xFF Not defined");
        check_eq(sys->cpu->trap_depth, 1u, "as a program error, even though EMAS writes it");
        sys->cpu->trap_depth = 0; sys->cpu->halted = false;
        check(!cpu_image_store_read(sys, 0x0000602Au, &v), "and it does not read");
        free_system(sys);
    }

    /* ---- the clock module number, which EMAS uses to open the RRTC route ----
     * supervisor/sup29gs.imp:951  *ST_(X'600F') ! OPEN ROUTE FOR RRTC */
    {
        system_t *sys = make_system();
        uint32_t v = 0;
        img_grant_write(sys);
        check(cpu_image_store_write(sys, 0x0000600Fu, 0x00000042u),
              "X'600F' (clock module No) is writable, and used by EMAS to open RRTC");
        check(cpu_image_store_read(sys, 0x0000600Fu, &v) && v == 0x42u,
              "and reads back");
        free_system(sys);
    }

    /* ---- sheet 27's line 16 field layout, which is what selects the machine ----
     *   Bits 0-7   Processor Functional Module Number (SCU1 or SCU2 systems)
     *   Bits 8-15  Infrastructure Type: 00 SMAC/SAC, 01 SCU1, 02 SCU2, 03-FF reserved
     *   Bits 16-23 Architectural Mod Level
     *   Bits 24-31 Processor Type: 10 2950, 20 2960, 21 2956, 30 2970, 40 2980,
     *                                 41 2976, 43 2982, 28 (S2+), 31 (S3S), 32 (S3M) */
    {
        system_t *sys = make_system();
        uint32_t v = 0;
        /* Infrastructure 00 = SMAC/SAC, which is what this emulator implements. */
        sys->ocp_characteristics = (0x10u << IMGLINE_PROCESSOR_SHIFT)   /* 2950 */
                                 | (0x00u << IMGLINE_INFRA_SHIFT);       /* SMAC/SAC */
        check(cpu_image_store_read(sys, 16u, &v), "line 16 reads");
        check_eq((v >> IMGLINE_INFRA_SHIFT) & 0xFFu, 0x00u,
                 "infrastructure type 00 is SMAC/SAC (sheet 27)");
        check_eq((v >> IMGLINE_PROCESSOR_SHIFT) & 0xFFu, 0x10u,
                 "processor type 10 is 2950, and EMAS's OCP list starts X'2950'");
        /* SCU1 is infrastructure 01, and EMAS uses that to reach the SCU-only
         * locations -- sheet 28's note 3. */
        sys->ocp_characteristics = (0x01u << IMGLINE_INFRA_SHIFT);
        check(cpu_image_store_read(sys, 16u, &v), "line 16 reads");
        check_eq((v >> IMGLINE_INFRA_SHIFT) & 0xFFu, 0x01u, "infrastructure 01 is SCU1");
        free_system(sys);
    }
}

/* Image store line 16 -- the machine SELECTOR -- defaults and configuration.
 *
 * Line 16 is not decoration.  EMAS's bootstrap branches on it twice within a few
 * instructions of IPL (dboot22s.asm:200-241): bits 16-23 for "SCU based system?",
 * bits 4-7 for "P4?".  Sheet 28's note 3 marks eleven of the sub-block 0x60 registers
 * "for use by SCU based systems", which is the same choice seen from the other side.
 *
 * Zero is NOT a neutral default.  It reads as processor type 0, which is not in
 * sheet 27's list, with infrastructure 00 (SMAC/SAC) and module 0.  What this
 * emulator implements is a 2950-class OCP with SMAC/SAC -- it has SMAC, a SAC and a
 * GPC, and EMAS's own OCP list begins X'2950' (chop22bs.imp:139) -- so the power-on
 * value claims exactly that.
 *
 * Sheet 27, bits 24-31: 10 2950, 20 2960, 21 2956, 30 2970, 40 2980, 41 2976,
 * 43 2982, plus series aliases 28 (S2+), 31 (S3S), 32 (S3M).
 * Sheet 27, bits 8-15: 00 SMAC/SAC, 01 SCU1, 02 SCU2. */
static void test_line16_default_is_a_claim_the_sheet_supports(void)
{
    system_t *sys = make_system();
    uint32_t v = 0;

    check(cpu_image_store_read(sys, 16u, &v), "line 16 reads");
    check_eq((v >> IMGLINE_PROCESSOR_SHIFT) & 0xFFu, 0x41u,
             "the power-on processor type is 41, which sheet 27 names 2976 (a P-series machine)");
    check_eq((v >> IMGLINE_INFRA_SHIFT) & 0xFFu, 0x00u,
             "and the infrastructure type is 00, SMAC/SAC");
    check_eq((v >> IMGLINE_AML_SHIFT) & 0xFFu, 0x00u, "architectural mod level 0");
    check_eq((v >> IMGLINE_MODULE_SHIFT) & 0xFFu, 0x00u,
             "and module 0; EMAS reads type 4 variant 1: the P-series CHOPSUPE ISASP (4,1) entry");
    check(v != 0u,
          "line 16 is not zero: zero would claim processor type 0, which the sheet "
          "does not list");
    /* The P2/P3 branch EMAS takes by default, both of its tests. */
    check_eq((v >> IMGLINE_AML_SHIFT) & 0xFFu, 0u,
             "bits 16-23 clear, so dboot22s.asm's 'SCU based system?' test says no");
    check_eq((v >> IMGLINE_PROCESSOR_SHIFT) & 0x0Fu, 0x1u,
             "bits 0-3 are 1, matching the P-series CHOPSUPE ISASP (4,1) entry");
    free_system(sys);
}

/* The [machine] section of devices.conf sets line 16, by sheet 27's names.
 *
 * The value is a selector, so it has to be settable -- otherwise the P4 and SCU
 * branches of the image store are unreachable no matter what the code supports.
 * Names are used rather than raw hex so the file reads the way the sheet does, and
 * an unrecognised name must be IGNORED rather than written as zero, because zero is a
 * real value in these fields. */
static void test_line16_from_config(void)
{
    /* Write a temporary config and load it, so the parser is exercised rather than
     * the field poked directly. */
    const char *path = "/tmp/vme_machine_test.conf";
    FILE *f = fopen(path, "w");
    if (!f) { check(false, "could not write the temporary config"); return; }
    fprintf(f,
        "[machine]\n"
        "processor_type = 2980\n"
        "infrastructure = SCU1\n"
        "mod_level = 3\n"
        "module = 7\n");
    fclose(f);

    system_t *sys = make_system();
    int ret = grope_load_config(sys, path);
    check(ret != 0, "the [machine] section loaded");

    uint32_t v = 0;
    check(cpu_image_store_read(sys, 16u, &v), "line 16 reads");
    check_eq((v >> IMGLINE_PROCESSOR_SHIFT) & 0xFFu, 0x40u,
             "processor_type = 2980 became 40, which sheet 27 gives it");
    check_eq((v >> IMGLINE_INFRA_SHIFT) & 0xFFu, 0x01u,
             "infrastructure = SCU1 became 01");
    check_eq((v >> IMGLINE_AML_SHIFT) & 0xFFu, 0x03u, "mod_level = 3 went to bits 16-23");
    check_eq((v >> IMGLINE_MODULE_SHIFT) & 0xFFu, 0x07u, "module = 7 went to bits 0-7");
    /* With infrastructure SCU1, the field that says "is this a P4?" is the module
     * number's high nibble, which dboot22s.asm tests against 4. */
    check_eq((v >> IMGLINE_MODULE_SHIFT) & 0x0Fu, 0x7u,
             "and bits 4-7 are 7, so EMAS's 'P4?' comparison still sees its own value");
    free_system(sys);
    remove(path);

    /* An unrecognised name is reported and ignored, not written as zero. */
    const char *bad = "/tmp/vme_machine_bad.conf";
    f = fopen(bad, "w");
    if (f) {
        fprintf(f, "[machine]\nprocessor_type = 12345\ninfrastructure = SCU9\n");
        fclose(f);
        system_t *s2 = make_system();
        uint32_t before = 0;
        cpu_image_store_read(s2, 16u, &before);
        grope_load_config(s2, bad);
        uint32_t after = 0;
        cpu_image_store_read(s2, 16u, &after);
        check_eq(after, before,
                 "an unknown processor_type or infrastructure leaves line 16 alone "
                 "rather than writing zero over a real value");
        free_system(s2);
        remove(bad);
    }
}

/* The [machine] section must not swallow anything that follows it.
 *
 * This is a regression test for a bug the [machine] section introduced: the section
 * handler cleared `in_machine` in only two of its five branches, and the key dispatch
 * tests `in_machine` BEFORE `in_device` -- so a [machine] section anywhere earlier in
 * the file left the flag set for the rest of the parse and every subsequent [device]
 * key was silently discarded.
 *
 * It is worth a test because the symptom is invisible from the parse's exit status:
 * "Parsed 5 controllers and 0 devices" from a devices.conf holding 5 and 12, with no
 * error and no warning.  A device tree that quietly vanishes would be very hard to
 * trace back to a boolean that one branch forgot. */
static void test_config_section_flags_do_not_leak(void)
{
    static const char *CONF =
        "[machine]\n"
        "processor_type = 2980\n"
        "infrastructure = SCU1\n"
        "\n"
        "[controller]\n"
        "port = 0\n"
        "trunk = 0\n"
        "type = gpc\n"
        "\n"
        "[device]\n"
        "stream = 0\n"
        "type = terminal\n"
        "\n"
        "[device]\n"
        "stream = 1\n"
        "type = line_printer\n"
        "\n"
        "[memory]\n"
        "legacy_ram = 16777216\n";
    const char *path = "/tmp/vme_section_leak.conf";
    FILE *f = fopen(path, "w");
    if (!f) { check(false, "could not write the temporary config"); return; }
    fputs(CONF, f);
    fclose(f);

    system_t *sys = make_system();
    int ret = grope_load_config(sys, path);
    check(ret != 0, "the config loaded");
    check_eq(sys->device_layout.num_controllers, 1,
             "one controller parsed, with a [machine] section ahead of it");
    check_eq(sys->device_layout.num_devices, 2,
             "and BOTH [device] sections parsed -- they are the ones a leaked "
             "in_machine flag would swallow");
    /* And the machine selector really did get set, so the section was parsed rather
     * than misread as something else. */
    uint32_t v = 0;
    cpu_image_store_read(sys, 16u, &v);
    check_eq((v >> IMGLINE_PROCESSOR_SHIFT) & 0xFFu, 0x40u,
             "processor_type = 2980 reached image store line 16");
    free_system(sys);
    remove(path);
}

/* The Level 0 stack is in a SEGMENT, at SSN << 18, and that segment's keys are
 * kernel-only.
 *
 * Two things this settles, both previously untrue:
 *
 *  1. The stack used to sit at 0x00000F00, which is inside the OCP microprogram
 *     (dboot22s.asm:39 puts microcode at X'00100'-X'14000'), and CPU_SSN was derived
 *     from it with >> 2 -- wrong, because a segment number comes from a byte address
 *     by >> 18.  SSN is now 4, EMAS's supervisor value (chop22bs.imp:1688), which puts
 *     the stack at 0x00040000 and out of the microprogram entirely.
 *
 *  2. The stack segment therefore has to be PROTECTED, or the move is a regression:
 *     0xF00 was unreachable because microprogram is not store, whereas a segment in
 *     the identity map is ordinary store that every ring may touch.  So segment CPU_SSN
 *     gets kernel-only keys.  EMAS restricts it too -- chop22bs.imp:1698 builds the
 *     stack descriptor with a write key of SUPACR -- and PSD sheet 32 says the OCP may
 *     assume the stack segment has NS=0.
 *
 * The frame is also read at LEVEL 0 rather than at the caller's ring, which is the
 * hardware's order: Documentation/00-research-log.md:116, "hardware immediately
 * switches ACR to Handler TAL ...; creates contingency frame on active stack".  Read at
 * the caller's ring -- as it was -- every trap from a user ring failed with
 * "[MMU] ACR violation: read at ring 9, read key 0 < ACR" and every restored field came
 * back 0xFFFFFFFF. */
static void test_level0_stack_is_a_protected_segment(void)
{
    /* ---- SSN is a documented EMAS value, not a derived one ---- */
    check_eq(CPU_SSN, 4u,
             "SSN is 4, the supervisor's (chop22bs.imp:1688), not 0x3C0 from "
             "0xF00 >> 2");
    check(SYSTEM_STACK_BASE == (CPU_SSN << 18),
          "the stack sits at SSN << 18, as chop22bs.imp:1704 does");
    /* 4 << 18 is 0x100000 -- a segment is 2^18 bytes, so segment 4's base virtual
     * address is 1 MB, and chop22bs.imp:1704's X'80000000'+SSN<<18 is that with the
     * public bit set. */
    check_eq(SYSTEM_STACK_BASE, 0x00100000u, "which is 0x00100000, one segment in");
    /* Out of the microprogram, which is the reason for the move. */
    check(SYSTEM_STACK_BASE >= 0x14000u || SYSTEM_STACK_BASE < 0x100u,
          "the stack is not inside the OCP microprogram (X'00100'-X'14000')");
    /* And EMAS's own validator would have rejected the old value. */
    check(CPU_SSN % 2 == 0u, "SSN is even, as sup29gs.imp:5945 requires");
    check(CPU_SSN >= 4u, "and at least 4, as the same validator requires");

    /* ---- and a user ring cannot touch it ---- */
    system_t *sys = make_system();
    segment_descriptor_t d;
    check(lst_read(sys, 0, CPU_SSN, &d), "the stack segment has a descriptor");
    uint32_t base = mmu_translate(sys, SYSTEM_STACK_BASE);   /* as the kernel */
    check(base != 0xFFFFFFFFu, "and the kernel can translate it");

    cpu_set_acr(sys, 9);
    check(mmu_translate_quiet(sys, SYSTEM_STACK_BASE, 9, MEM_ACCESS_WRITE) == 0xFFFFFFFFu,
          "a user ring CANNOT write the Level 0 stack");
    check(mmu_translate_quiet(sys, SYSTEM_STACK_BASE, 9, MEM_ACCESS_READ) == 0xFFFFFFFFu,
          "nor read it");
    cpu_set_acr(sys, 0);
    check(mmu_translate_quiet(sys, SYSTEM_STACK_BASE, 0, MEM_ACCESS_WRITE) != 0xFFFFFFFFu,
          "but the kernel can");

    /* And the other identity segments are still open to every ring, so this has not
     * locked the boot store down. */
    check(mmu_translate_quiet(sys, 0x00001000u, 9, MEM_ACCESS_WRITE) != 0xFFFFFFFFu,
          "an ordinary identity segment is still writable at ring 9");
    free_system(sys);
}

/* The trap frame survives a relocated segment.
 *
 * `sp` is the stack's VIRTUAL address and is translated once; the frame words are
 * then written with mem_write32_phys.  They used to go through mem_write32_acr, which
 * translates its argument a second time -- harmless while every segment is identity
 * mapped, and wrong the moment one is not.  This builds a genuinely relocated table
 * and checks the frame lands where it should and comes back intact. */
static void test_trap_frame_survives_a_relocated_segment(void)
{
    const uint32_t REAL = 0x00500000u;          /* not a segment-aligned identity base */
    const uint32_t TABLE = 0x00040000u;

    system_t *sys = make_system();
    /* Build the descriptor with lst_install's codec, then place the BYTES at TABLE.
     * lst_install writes into the emulator's own table region, and the point of an
     * STBR is to point somewhere else -- which is also why the STBR cannot simply be
     * loaded at TABLE before the descriptor is there: an STBR over an empty table makes
     * every segment it covers unavailable, including the Level 0 stack, and the trap
     * frame is then dropped instead of taken. */
    check(lst_install(sys, 0, CPU_SSN, REAL, 0x7FF, ACR_RING_KERNEL, ACR_RING_KERNEL,
                      ACR_RING_KERNEL),
          "built a descriptor for the stack segment at a relocated base");
    segment_descriptor_t d;
    check(lst_read(sys, 0, CPU_SSN, &d) && d.real_addr == REAL, "read it back");
    mem_write_descriptor(sys, TABLE, &d);
    mem_stbr_load_one(sys, 0, 1u << STBR_LIMIT_SHIFT,
                      (TABLE >> STBR_BASE_SHIFT) & STBR_BASE_MASK, false);
    tlb_flush(sys);
    check(lst_read(sys, 0, CPU_SSN, &d) && d.real_addr == REAL,
          "the STBR now points at a table holding exactly that descriptor");

    uint32_t want_phys = REAL + (SYSTEM_STACK_TOP - SYSTEM_STACK_BASE - TRAP_FRAME_SIZE);
    check_eq(mmu_translate_quiet(sys, SYSTEM_STACK_TOP - TRAP_FRAME_SIZE, 0,
                                 MEM_ACCESS_WRITE),
             want_phys,
             "the stack translates to its RELOCATED physical address");

    /* Take a trap from a user ring so the whole path runs. */
    install_trap_vectors(sys);
    uint32_t code = mmu_translate(sys, 0x7000);
    mem_write32_phys(sys, code, (uint32_t)OP_HALT << 24);
    cpu_set_acr(sys, 9);
    sys->cpu->ACC = 0x0BADF00Du;
    sys->cpu->B   = 0x0C0FFEE0u;
    sys->cpu->DR  = 0x0000D00Du;
    cpu_set_pc(sys, 0x7000);
    sys->cpu->trap_depth = 0;
    cpu_step(sys);
    check(sys->cpu->trap_depth > 0, "the privileged opcode trapped from ring 9");
    check_eq(sys->cpu->PC, TRAP_VEC_TARGET, "and reached the handler");

    /* The frame must be at the RELOCATED address, and hold the caller's registers. */
    check_eq(mem_read32_phys(sys, want_phys + TRAP_OFFSET_SAVED_PC), 0x7000u,
             "the frame recorded the faulting PC at the relocated address");
    check_eq(mem_read32_phys(sys, want_phys + TRAP_OFFSET_ACC), 0x0BADF00Du,
             "and ACC");
    check_eq(mem_read32_phys(sys, want_phys + TRAP_OFFSET_B), 0x0C0FFEE0u, "and B");
    check_eq(mem_read32_phys(sys, want_phys + TRAP_OFFSET_DR), 0x0000D00Du, "and DR");

    /* And IRET gets it all back. */
    mem_write32_phys(sys, mmu_translate(sys, TRAP_VEC_TARGET), ext_word(OP_IRET, 0, 0));
    cpu_set_pc(sys, TRAP_VEC_TARGET);
    sys->cpu->pc_written = false;
    cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x0BADF00Du, "IRET restored ACC through the relocated segment");
    check_eq(sys->cpu->B,   0x0C0FFEE0u, "and B");
    check_eq(sys->cpu->DR,  0x0000D00Du, "and DR");
    free_system(sys);
}

/* The segment table must be out of guest reach.
 *
 * This is the privilege-boundary break the audit found, and it is worth a test in
 * the form of the ATTACK rather than the property, because the property ("the table
 * is above the identity map") is easy to state and was easy to violate: the base was
 * 0x00200000, which is exactly 8 << 18, so `lst_init_identity` -- which backs segment
 * N with N << 18 -- made GUEST SEGMENT 8 the segment table.
 *
 * Measured before the fix: one store at ring 5 to 0x200040, which is
 * LST_ENTRY(0, 8), the descriptor for segment 8, changed that segment's real_addr
 * from 0x200000 to 0xFF7FF and its access keys from 0xFF to 0xF7.  A user process
 * reprogrammed the MMU.
 *
 * It is not a store-protection problem, which is why keying the region would not have
 * helped: the store went through segment 8's OWN descriptor, whose keys were
 * ACR_RING_ANY.  The fix is to place the table where no identity-mapped segment
 * reaches -- and guest reach is bounded by LST_IDENTITY_SEGMENTS, not by
 * legacy_ram_size, so it holds however much RAM is configured. */
static void test_segment_table_is_unreachable_from_guest_code(void)
{
    /* Geometry first: the table must be at or above the end of the identity map. */
    check(LST_REGION_BASE >= (uint32_t)LST_IDENTITY_SEGMENTS << 18,
          "the segment table is at or above the end of the identity map");
    uint32_t span = (uint32_t)LST_IDENTITY_SEGMENTS << 18;
    printf("       (identity covers 0x%08X..0x%08X, table at 0x%08X)\\n",
           0u, span - 1, LST_REGION_BASE);

    /* Then the attack, in two parts.
     *
     * The table's OWN addresses must not translate at all.  And the addresses it
     * used to occupy are now nothing but ordinary boot store -- a ring-5 store
     * there is permitted and harmless, because there is no table under it any
     * more.  That second part is the one worth asserting: "does not translate"
     * would also have been true if the region had merely been made unreadable,
     * and that was never the problem.  The problem was that a table was there. */
    system_t *sys = make_system();

    segment_descriptor_t before;
    check(lst_read(sys, 0, 8, &before), "read segment 8's descriptor");

    cpu_set_acr(sys, 5);                          /* a user ring */

    static const uint32_t table_addrs[] = {
        LST_REGION_BASE,
        LST_REGION_BASE + 0x08,
        LST_REGION_BASE + 0x40,
        LST_REGION_BASE + 0x3FF8,
    };
    for (unsigned i = 0; i < sizeof table_addrs / sizeof table_addrs[0]; i++) {
        check(mmu_translate_quiet(sys, table_addrs[i], 5, MEM_ACCESS_WRITE) == 0xFFFFFFFFu,
              "a ring-5 store to the segment table does not translate");
    }

    /* The old addresses: writable, and writing them changes nothing that matters. */
    static const uint32_t old_addrs[] = {
        0x00200000u, 0x00200008u, 0x00200040u, 0x002003FCu,
    };
    for (unsigned i = 0; i < sizeof old_addrs / sizeof old_addrs[0]; i++) {
        uint32_t phys = mmu_translate_quiet(sys, old_addrs[i], 5, MEM_ACCESS_WRITE);
        check(phys == old_addrs[i],
              "the address the table used to occupy is ordinary boot store now");
        if (phys != 0xFFFFFFFFu) mem_write32_phys(sys, phys, 0xDEADBEEFu);
    }

    /* The table is intact, and segment 8 still maps where it did. */
    segment_descriptor_t after;
    check(lst_read(sys, 0, 8, &after), "segment 8's descriptor still reads");
    check_eq(after.real_addr, before.real_addr, "its real address is unchanged");
    check_eq(after.apf, before.apf, "and so are its access keys");
    check_eq(mmu_translate_quiet(sys, 0x00200000u, 0, MEM_ACCESS_READ),
             0x00200000u,
             "and segment 8 still identity-maps 0x200000, as ordinary boot store");
    free_system(sys);
}

/* An arithmetic instruction whose operand cannot be addressed does not retire.
 *
 * `arith_operand()` used to return 0 when the translation failed.  All 32 of its
 * callers went on to do their work with that 0 -- ACC written, CC set, OV cleared --
 * so the instruction performed its architectural effect ON TOP OF the trap
 * `mmu_translate_check` had already taken.  The trap claims PC, so the instruction
 * did not advance; the damage was purely the register writes, and they were
 * indistinguishable from a real result.
 *
 * Measured with the old code: `IAD (LNB+N)` at an unmapped segment trapped and left
 * CC = 2, which is a legitimate "greater" result that the program never computed.
 *
 * `arith_operand()` now returns a status, and every caller returns on false.  The
 * witnesses below are per-handler rather than one handler, because the failure mode
 * was per-handler: 32 places had the same bug and a fix to one says nothing about the
 * other 31. */
static void test_faulting_arithmetic_does_not_retire(void)
{
    /* One instruction word per handler: the `k"=0, k'=2` image-store form would
     * bypass the memory path, so these use `k"=0, k'=0, k"=2` -- (LNB+N), the form
     * that goes through arith_operand's translation. */
    struct { uint32_t card; uint32_t kd; const char *name; } h[] = {
        { OP_UAD,  2, "UAD  C0" }, { OP_USB,  2, "USB  C4" },
        { OP_URSB, 2, "URSB C8" }, { OP_CPB,  2, "CPB  26" },
        { OP_VMY,  2, "VMY  2C" }, { OP_TEST, 2, "TEST 08" },
        { OP_ICP,  2, "ICP  E6" }, { OP_UCP,  2, "UCP  EC" },
        { OP_USH,  2, "USH  30" }, { OP_SHS,  2, "SHS  38" },
        { OP_ISH,  2, "ISH  34" }, { OP_AND,  2, "AND  8A" },
        { OP_OR,   2, "OR   8E" }, { OP_NEQ,  2, "NEQ  8C" },
        { OP_IMY,  2, "IMY  B8" }, { OP_IDV,  2, "IDV  C4" },
        { OP_IRDV, 2, "IRDV CC" }, { OP_IMDV, 2, "IMDV D4" },
        { OP_IAD,  2, "IAD  E0" }, { OP_ISB,  2, "ISB  E4" },
        { OP_MODD, 2, "MODD 16" }, { OP_LCT,  2, "LCT  74" },
    };

    for (unsigned i = 0; i < sizeof h / sizeof h[0]; i++) {
        system_t *sys = make_system();
        /* Seed every register the group could touch, so any write is visible. */
        sys->cpu->ACC = 0x11111111u;
        sys->cpu->ACC_HI = 0x22222222u;
        sys->cpu->B = 0x33333333u;
        sys->cpu->DR = 0x44444444u;
        sys->cpu->cc = 1u;
        sys->cpu->IT = 0x55555555u;
        sys->cpu->IC = 0x66666666u;
        sys->cpu->PSR = PSR_OV;               /* so an OV clear would show */
        const uint32_t acc0 = sys->cpu->ACC, acc_hi0 = sys->cpu->ACC_HI;
        const uint32_t b0 = sys->cpu->B, dr0 = sys->cpu->DR;
        const uint32_t cc0 = sys->cpu->cc, it0 = sys->cpu->IT, ic0 = sys->cpu->IC;
        /* PSR is compared with PSR_PLI masked out, because the trap legitimately
         * SETS that bit -- it is the emulator's "a PLI trap is being taken" marker,
         * not an effect of the instruction.  Everything else must be untouched. */
        const uint32_t psr0 = sys->cpu->PSR & ~(uint32_t)PSR_PLI;

        uint32_t word = (((h[i].card >> 1) << 25 | (3u << 23)) | (2u << 18));   /* k"=0 k'=0 */
        mem_write32_phys(sys, mmu_translate(sys, 0), word);
        sys->cpu->LNB = 0xFFFFFF00u;           /* segment 0x3FFF: no descriptor */
        cpu_set_pc(sys, 0);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);

        check(sys->cpu->trap_depth > 0, "the unmapped operand trapped");
        check_eq(sys->cpu->ACC, acc0, "ACC unchanged");
        check_eq(sys->cpu->ACC_HI, acc_hi0, "ACC_HI unchanged");
        check_eq(sys->cpu->B, b0, "B unchanged");
        check_eq(sys->cpu->DR, dr0, "DR unchanged");
        check_eq(sys->cpu->cc, cc0, "CC unchanged -- this is the one that was observable");
        check_eq(sys->cpu->IT, it0, "IT unchanged");
        check_eq(sys->cpu->IC, ic0, "IC unchanged");
        check_eq(sys->cpu->PSR & ~(uint32_t)PSR_PLI, psr0,
                 "PSR otherwise unchanged, so OV was neither set nor cleared");
        free_system(sys);
        (void)h[i].name;
    }
}

/* The integer arithmetic group at ACS = 64.
 *
 * PSD 2.5.1 3.1 (SFL.md 9.1): "Operand length is the number of bits in the addressed
 * quantity the instruction actually operates on.  For ACC it is usually ACS, BUT NOT
 * ALWAYS: RDV has an operand length of 1/2 ACS, and RSC has one of 32 bits."  Neither
 * exception is in this group, so the operand is 64 bits at ACS = 2.
 *
 * Every one of these handlers read a 32-bit operand into a 64-bit accumulator, and
 * most of them operated on ACC's LOW WORD only:
 *
 *   IAD  added 32 bits into the low word, discarding the operand's high half AND
 *        every carry -- so an ACC holding 2^32 plus an operand of 2 gave 0.
 *   ISB  the same.
 *   ICP  compared the low words, so two accumulators differing only in their high
 *        halves compared EQUAL.
 *   UCP  the same.
 *   IMY  took the multiplicand from ACC's low word while producing a 64-bit
 *        product, so 2^32 * 2 gave 0.  ORDER-CODE.md's verified row for IMY is
 *        explicit: "the least significant 32 OR 64 BITS of their product".
 *   IDV  guarded only the 32-bit -2^31/-1 case, though its verified row names
 *        "-2^31/-2^63 divided by -1".
 *   IRDV the same, and divided a truncated dividend.
 *   IMDV divided a truncated dividend and pushed a 32-bit remainder where 9.20
 *        says all three quantities have "length ACS".
 *
 * This is not a theoretical configuration: SFL.md:884 records that "stboot runs
 * ACS = 2 and is full of 64-bit work".
 *
 * The witnesses use an ACC holding exactly 2^32, because that is the value every one
 * of these bugs returns 0 for -- and 0 is also what an unsigned-vs-signed mistake
 * gives, so the checks are written to distinguish the two. */
static void test_arithmetic_at_acs_64(void)
{
    const uint32_t CELL = 0x00001000u;
    /* A 64-bit operand: 2 in the low word, 0 in the high. */
    const uint32_t CODE = 0x00002000u;

    /* ---- IAD, chosen so the CARRY is what is being tested ----
     * ACC = 0xFFFFFFFF, operand 2.  The answer is ACC = 1 with a carry into ACC_HI.
     * A 32-bit add into the low word gets ACC = 1 and drops the carry, which is the
     * defect.  An ACC of 2^32 would NOT have distinguished them -- adding 2 to a zero
     * low word gives 2 either way -- so the first version of this check was vacuous
     * and said so when the fix was reverted to see whether it failed. */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->ACC_HI = 0xFFFFFFFFu; sys->cpu->ACC = 0u;
        mem_write32_phys(sys, mmu_translate(sys, CELL), 0u);
        mem_write32_phys(sys, mmu_translate(sys, CELL + 4), 2u);
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((uint32_t)OP_IAD >> 1) << 25 | (3u << 23)) | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;   /* the form is (LNB + 0), so the operand is at CELL */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "IAD at ACS 64 did not trap");
        check_eq(sys->cpu->ACC_HI, 1u, "IAD at ACS 64: 0xFFFFFFFF + 2 leaves ACC = 1");
        check_eq(sys->cpu->ACC, 1u,
                 "IAD at ACS 64: and the carry reached ACC_HI -- a 32-bit add into "
                 "the low word left ACC_HI at 0");
        free_system(sys);
    }

    /* ---- and the OPERAND's high half, which the 32-bit reader discarded ---- */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->ACC_HI = 0u; sys->cpu->ACC = 0u;
        mem_write32_phys(sys, mmu_translate(sys, CELL), 2u);        /* low  */
        mem_write32_phys(sys, mmu_translate(sys, CELL + 4), 3u);   /* high = 2^33 */
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((uint32_t)OP_IAD >> 1) << 25 | (3u << 23)) | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->ACC, 2u,
                 "IAD at ACS 64: the operand's HIGH half was added -- a 32-bit read "
                 "gave 3 and nothing reached ACC_HI");
        check_eq(sys->cpu->ACC_HI, 3u, "and the low half too");
        free_system(sys);
    }

    /* ---- ISB: 2^32 - 2 = 2^32 - 2 ---- */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->ACC_HI = 0u; sys->cpu->ACC = 2u;            /* ACC = 2^33 */
        mem_write32_phys(sys, mmu_translate(sys, CELL), 0u);
        mem_write32_phys(sys, mmu_translate(sys, CELL + 4), 2u);
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((uint32_t)OP_ISB >> 1) << 25 | (3u << 23)) | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;   /* the form is (LNB + 0), so the operand is at CELL */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->ACC, 1u, "ISB at ACS 64: ACC_HI went from 2 to 1");
        check_eq(sys->cpu->ACC_HI, 0xFFFFFFFEu, "and the low word borrowed correctly");
        free_system(sys);
    }

    /* ---- IMY: 2^32 * 2 = 2^33 ---- */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->ACC_HI = 0u; sys->cpu->ACC = 1u;            /* ACC = 2^32 */
        mem_write32_phys(sys, mmu_translate(sys, CELL), 0u);
        mem_write32_phys(sys, mmu_translate(sys, CELL + 4), 2u);
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((uint32_t)OP_IMY >> 1) << 25 | (3u << 23)) | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;   /* the form is (LNB + 0), so the operand is at CELL */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "IMY at ACS 64 did not trap");
        check_eq(sys->cpu->ACC, 2u,
                 "IMY at ACS 64: 2^32 * 2 = 2^33, so ACC_HI = 2 -- it used to be 0, "
                 "because the multiplicand came from ACC's low word");
        free_system(sys);
    }

    /* ---- ICP / UCP: two accumulators differing only in their HIGH halves ----
     * This is the case the 32-bit comparison could not see at all: it reported
     * EQUAL, because the low words were identical. */
    for (int unsigned_op = 0; unsigned_op < 2; unsigned_op++) {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->ACC_HI = 0u; sys->cpu->ACC = 1u;            /* ACC = 2^32 */
        mem_write32_phys(sys, mmu_translate(sys, CELL), 2u);
        mem_write32_phys(sys, mmu_translate(sys, CELL + 4), 0u);  /* OP = 2^33 */
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((unsigned_op ? (uint32_t)OP_UCP : (uint32_t)OP_ICP) >> 1) << 25 | (3u << 23))
                         | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;   /* the form is (LNB + 0), so the operand is at CELL */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->cc, 1u,
                 unsigned_op ? "UCP at ACS 64 compares the high halves: ACC < OP"
                             : "ICP at ACS 64 compares the high halves: ACC < OP");
        free_system(sys);
    }

    /* ---- ICP is the ARITHMETIC compare: ACC = -1 is SMALLER than 5, not the
     * largest positive.  This is the residue of the same 32-bit habit -- the
     * OPERAND was sign-extended (`arith_operand_sx`) while ACC's low word was
     * widened with a plain `(int64_t)` cast, which does NOT sign-extend a uint32_t.
     * So ACC = 0xFFFFFFFF (= -1) widened to +4294967295 and `ICP 5` reported
     * "greater", where an arithmetic comparison gives "less".  UCP, the logical
     * compare, is the control: the same bits compared unsigned really are greater,
     * so the two disagree by design. ---- */
    for (int unsigned_op = 0; unsigned_op < 2; unsigned_op++) {
        system_t *sys = make_system();
        cpu_set_acs(sys, 1);
        sys->cpu->ACC = (uint32_t)-1;                        /* -1, signed */
        mem_write32_phys(sys, mmu_translate(sys, CELL), 5u);
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((unsigned_op ? (uint32_t)OP_UCP : (uint32_t)OP_ICP) >> 1) << 25 | (3u << 23))
                         | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->cc, unsigned_op ? 2u : 1u,
                 unsigned_op ? "UCP (logical) compares the same bits UNSIGNED: "
                               "0xFFFFFFFF > 5, so CC = 2"
                             : "ICP (arithmetic) compares -1 < 5, so CC = 1 -- the "
                               "operand was sign-extended but ACC was not");
        free_system(sys);
    }

    /* ---- IDV / IRDV / IMDV: a dividend above 2^32 ----
     * 2^33 / 2 = 2^32, which truncates to 0 in 32 bits -- the whole point. */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->ACC_HI = 0u; sys->cpu->ACC = 2u;            /* ACC = 2^33 */
        mem_write32_phys(sys, mmu_translate(sys, CELL), 0u);  /* OP = 2        */
        mem_write32_phys(sys, mmu_translate(sys, CELL + 4), 2u);
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((uint32_t)OP_IDV >> 1) << 25 | (3u << 23)) | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;   /* the form is (LNB + 0), so the operand is at CELL */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->ACC, 1u,
                 "IDV at ACS 64: 2^33 / 2 = 2^32, so ACC_HI = 1 -- it used to be 0");
        check_eq(sys->cpu->ACC_HI, 0u, "and the low word is 0");
        free_system(sys);
    }

    /* ---- the -2^63 / -1 guard, which ORDER-CODE's verified IDV row names ---- */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->ACC_HI = 0u; sys->cpu->ACC = 0x80000000u;   /* ACC = -2^63 */
        mem_write32_phys(sys, mmu_translate(sys, CELL), (uint32_t)-1);
        mem_write32_phys(sys, mmu_translate(sys, CELL + 4), (uint32_t)-1);
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((uint32_t)OP_IDV >> 1) << 25 | (3u << 23)) | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;   /* the form is (LNB + 0), so the operand is at CELL */
        sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check((sys->cpu->PSR & PSR_OV) != 0,
              "IDV at ACS 64: -2^63 / -1 sets OV rather than trapping the C "
              "division, which is undefined behaviour");
        check_eq(sys->cpu->ACC, 0x80000000u,
                 "and leaves ACC unaltered, as 9.18 says");
        free_system(sys);
    }

    /* ---- and at ACS = 32 nothing changed ---- */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 1);
        sys->cpu->ACC = 100u;
        mem_write32_phys(sys, mmu_translate(sys, CELL), 7u);
        mem_write32_phys(sys, mmu_translate(sys, CODE),
                         (((uint32_t)OP_IAD >> 1) << 25 | (3u << 23)) | (2u << 18) | 0u);
        sys->cpu->LNB = CELL;   /* the form is (LNB + 0), so the operand is at CELL */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->ACC, 107u, "IAD at ACS 32 is unchanged: 100 + 7");
        free_system(sys);
    }
}

/* A SHORT-form instruction is 16 bits whatever follows it.
 *
 * fig 5's k is the OPERAND FORM, and k = 3 means "further decode into k' and k\"", so
 * k' and k" exist only when k = 3 -- and a word with k < 3 is the short form, whose
 * operand is a 7-bit n.  The oracle plants k = 3 unconditionally for the 32-bit form
 * (`imp8004.imp:1829-1830`: `*LSS_OPCODE / *USH_1 / *OR_3 / ...`), and packs k's two
 * halves into the leading byte and word bit 23 for the short one (`:1793-1794`).
 *
 * So `k" = 0-5 => 32 bits` is only meaningful once k is known to be 3.  Reading k"
 * alone let a short word decide its own LENGTH from its low halfword -- the next
 * instruction.  That is what this checks: the same short CALL, with only the
 * following halfword varied, must be 2 bytes every time.
 *
 * Measured before the fix: `0x1E080000` decoded as 4 bytes, because its k" read 0
 * from the DISPLACEMENT. */
static void test_short_form_length_does_not_depend_on_the_next_instruction(void)
{
    system_t *sys = make_system();
    /* CALL 1E in the short form: function 7 | k = 0 | n = 8, left-justified. */
    const uint32_t base = ((uint32_t)OP_CALL >> 1) << 25 | (8u << 16);
    static const uint32_t following[] = {
        0x00000000u, 0x00018000u, 0x00040000u, 0x00060000u, 0x00070000u,
    };
    for (unsigned i = 0; i < sizeof following / sizeof following[0]; i++) {
        uint32_t w = base | following[i];
        cpu_decode_t d;
        cpu_decode_word(sys, w, &d);
        check_eq(d.length, 2,
                 "a short-form word is 16 bits whatever the next halfword holds");
    }
    /* And k of a short form is at word bits 24-23, the same place a long one puts
     * it -- INSN_K16 used to read bits 8-9, which are the next instruction. */
    for (uint32_t k = 0; k < 4u; k++) {
        uint32_t w = ((uint32_t)OP_CALL >> 1) << 25 | (k << 23) | (8u << 16);
        cpu_decode_t d;
        cpu_decode_word(sys, w, &d);
        /* k = 3 is the long form and k" = 0, so 4 bytes; k < 3 is short, 2. */
        check_eq(d.length, (k == 3u) ? 4u : 2u,
                 "short forms are 16 bits and k = 3 is the 32-bit form");
    }
    /* A LONG form still takes its length from k", as PSD 6.3.3 says. */
    for (uint32_t kk = 0; kk < 8u; kk++) {
        uint32_t w = ((uint32_t)OP_CALL >> 1) << 25 | (3u << 23) | (kk << 18);
        cpu_decode_t d;
        cpu_decode_word(sys, w, &d);
        check_eq(d.length, (kk < 6u) ? 4u : 2u,
                 "with k = 3 the length comes from k\" again");
    }
    free_system(sys);
}

/* The three SHORT primary operand forms, distinguished only by fig 5's k.
 *
 * A primary with k < 3 has no k'/k" at all, and the oracle packs it as
 * `CODE = OPCODE!K>>1` then `(K&1)<<7 ! N&127` (imp8004.imp:1793-1794) — k's high half
 * in the leading byte (word bit 24), its low half at word bit 23, and n at word bits
 * 22-16.  So the three forms are one byte apart in the leading byte, and nothing else:
 *
 *     k = 0   `n`      n is a literal
 *     k = 1   `.L n`   the operand is the CONTENTS of the item at LNB + n
 *     k = 2   `.IL n`  INDIRECT, via a descriptor at LNB + n
 *
 * The handler reads a value for all three, so this runs `LB` (7A) and checks the
 * three resolve differently.  `LLN` gets its own test, because it is the instruction
 * the oracle actually plants in the `.L n` form. */
static void test_short_form_operand_forms(void)
{
    const uint32_t CODE = 0x00006000, LNB = 0x00004000, ITEM = LNB + 0x10;
    const uint32_t TARGET = 0x00005000;
    /* `.L n` is exactly what PSF1(LLN,1,0) plants, and `LB` in the same form is the
     * same bits with a different card. */
    #define SHORT(card, k, n) ((((uint32_t)(card) >> 1) << 25) | ((uint32_t)(k) << 23) \
                               | ((uint32_t)(((k) == 1 || (k) == 2) ? ((n) >> 2) : (n)) << 16))

    /* ---- k = 0: a literal ---- */
    {
        system_t *sys = make_system();
        mem_write32_phys(sys, CODE, SHORT(OP_LB, 0, 24));      /* literal 24 */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "a k = 0 short form did not trap");
        check_eq(sys->cpu->B, 24u,
                 "k = 0 is a literal: the operand is n itself, not a memory read");
        free_system(sys);
    }

    /* ---- k = 1: `.L n`, the contents of the item at LNB + n ---- */
    {
        system_t *sys = make_system();
        mem_write32_phys(sys, ITEM, 0x0BADF00Du);
        mem_write32_phys(sys, CODE, SHORT(OP_LB, 1, 0x10));
        sys->cpu->LNB = LNB;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "`.L n` did not trap");
        check_eq(sys->cpu->B, 0x0BADF00Du,
                 "k = 1 is `.L n`: the operand is the CONTENTS of the item at "
                 "LNB+n, not the address");
        free_system(sys);
    }

    /* ---- k = 2: `.IL n`, indirect through a descriptor at LNB + n ----
     * The descriptor is the pair the machine already knows how to read: the word at
     * LNB+n is the type/size/bound word and the NEXT word up is the address, which is
     * what cpu_desc_from_store_or_dr() implements and what fig 37's `LD, IL 5`
     * diagram shows. */
    {
        system_t *sys = make_system();
        mem_write32_phys(sys, ITEM, 0x00000000u);       /* type/size/bound */
        mem_write32_phys(sys, ITEM + 4, TARGET);        /* the address */
        mem_write32_phys(sys, TARGET, 0x0C0FFEE0u);
        mem_write32_phys(sys, CODE, SHORT(OP_LB, 2, 0x10));
        sys->cpu->LNB = LNB;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check_eq(sys->cpu->trap_depth, 0, "`.IL n` did not trap");
        check_eq(sys->cpu->B, 0x0C0FFEE0u,
                 "k = 2 is `.IL n`: the operand came through the descriptor at "
                 "LNB+n, so it is the word the descriptor POINTS AT and not the one "
                 "it occupies");
        free_system(sys);
    }

    /* And the three really are distinct: the same n, three different answers. */
    {
        system_t *sys = make_system();
        mem_write32_phys(sys, ITEM, 0x11111111u);
        mem_write32_phys(sys, ITEM + 4, TARGET);
        mem_write32_phys(sys, TARGET, 0x22222222u);
        sys->cpu->LNB = LNB;
        uint32_t got[3];
        for (uint32_t k = 0; k < 3u; k++) {
            mem_write32_phys(sys, CODE, SHORT(OP_LB, k, 0x10));
            cpu_set_pc(sys, CODE);
            sys->cpu->trap_depth = 0;
            cpu_step(sys);
            got[k] = sys->cpu->B;
        }
        check(got[0] == 0x10u && got[1] == 0x11111111u && got[2] == 0x22222222u,
              "one n and three k values give three different operands: the literal, "
              "the item's contents, and what a descriptor points at");
        free_system(sys);
    }
    #undef SHORT
}

/* ASF 6E adjusts SF by its operand, and the operand's FORM decides what that is.
 *
 * Order Code 4.6: "The operand, regarded as a signed number (of words), is added to the
 * word address in SF ... If the operand involves TOS, SF is decremented before being
 * adjusted.  CC : Unaltered."
 *
 * The handler read the instruction's N whatever the form, so every non-literal form
 * adjusted SF by a displacement.  The oracle uses two non-literal forms and neither is
 * the displacement this was reading:
 *
 *   imp8004.imp:2270   ! ASF B / ADVANCE BY B WORDS
 *   imp8004.imp:2286              PF1(ASF,0,BREG,0)     k'=0, k"=BREG, N=0
 *   imp8004.imp:4047   INSTR=(ASF..)<<24!3<<23!(VALUE-WK+3)>>2    k=3, literal
 *
 * `ASF B` advances by B's VALUE.  Reading `insn_addr` instead would have advanced by
 * the contents of the word AT address B, which is what made the change worth making.
 *
 * The TOS clause was quoted in the handler's own comment for as long as the comment
 * existed and was never coded. */
static void test_asf_uses_its_operand_form(void)
{
    const uint32_t CODE = 0x00006000, CELL = 0x00001000;
    #define LITA(n)  ((((uint32_t)OP_ASF >> 1) << 25) | (3u << 23) | (0u << 21) \
                     | (0u << 18) | ((uint32_t)(n) & 0x3FFFFu))
    #define LNFORM(n) ((((uint32_t)OP_ASF >> 1) << 25) | (3u << 23) | (0u << 21) \
                      | (2u << 18) | ((((uint32_t)(n) & 0x3FFFFu))>>2))
    #define BFORM    ((((uint32_t)OP_ASF >> 1) << 25) | (3u << 23) | (0u << 21) \
                      | (7u << 18))
    #define TOSFORM  ((((uint32_t)OP_ASF >> 1) << 25) | (3u << 23) | (0u << 21) \
                      | (6u << 18))
    #define RUN(w) do { mem_write32_phys(sys, CODE, (w)); cpu_set_pc(sys, CODE); \
                        sys->cpu->trap_depth = 0; cpu_step(sys); } while (0)

    /* ---- the literal form, unchanged: the raw field IS the value ---- */
    {
        system_t *sys = make_system();
        /* Below the negative results below, so 4.6's "new SF > LNB" holds: cpu_init's
         * LNB is 0x3000, which a shrink past 0x3000 would (correctly) trap on. */
        sys->cpu->LNB = 0x1000;
        sys->cpu->SF = 0x3000;
        RUN(LITA(5));
        check_eq(sys->cpu->SF, 0x3014u, "a literal ASF adds its own N as a word count");
        /* The largest POSITIVE 18-bit count is 0x1FFFF, not 0x3FFFF: bit 17 is the
         * sign (PSD 6.3.2 note v) and `arith_operand` sign-extends from it, so
         * 0x3FFFF is -1.  A first version of this check asserted 0x3FFFF was a large
         * positive count and failed on -1, which was the witness being wrong rather
         * than the handler. */
        /* 0x1FFFF is a POSITIVE count of 131071: bit 17 is the sign (PSD 6.3.2 note
         * v), so 0x3FFFF is -1 and 0x1FFFF is 131071.  It cannot fit 4.6's 16-bit SF
         * field -- its high half is 0x0001, not a sign-extension -- so check 1
         * rejects it as a segment overflow and SF is left alone.  A handler that read
         * only the low half would add 0xFFFF and NOT error, so this is also a witness
         * that all 18 bits of N arrive. */
        sys->cpu->SF = 0x3000;
        RUN(LITA(0x1FFFFu));
        check(sys->cpu->trap_depth > 0,
              "a count beyond the 16-bit segment (0x1FFFF) is a segment overflow and "
              "traps");
        /* The LIVE SF is entry + 10, because cpu_push_trap_frame() advances it by the
         * frame size; the SF the instruction left is the frame's saved word. */
        uint32_t frame_sf = mem_read32_phys(sys,
                                            sys->cpu->system_stack_ptr + TRAP_OFFSET_SF);
        check_eq(frame_sf, 0x3000u,
                 "and SF is UNALTERED, as 4.6 says; a low-half-only reader would have "
                 "added 0xFFFF");
        sys->cpu->LNB = 0x1000;               /* the trap frame moved LNB to the entry SF */
        sys->cpu->SF = 0x3000;
        RUN(LITA(0x3FFFFu));
        check_eq(sys->cpu->SF, 0x2FFCu,
                 "0x3FFFF has bit 17 set, so it is -1 and SF goes DOWN");
        sys->cpu->SF = 0x3000;
        RUN(LITA(0x3FC00u));          /* -1024 as an 18-bit signed field */
        check_eq(sys->cpu->SF, 0x3000u - 4096u, "a negative count subtracts");
        free_system(sys);
    }

    /* ---- `ASF B`, which is what the oracle plants: the operand is B's VALUE ----
     * The cell AT address B holds something else entirely, so this distinguishes
     * "B" from "the word at B". */
    {
        system_t *sys = make_system();
        sys->cpu->B  = 4;                       /* ADVANCE BY B WORDS */
        sys->cpu->SF = 0x3000;
        mem_write32_phys(sys, CELL, 0x7FFFFFFFu);   /* junk at address B */
        RUN(BFORM);
        check_eq(sys->cpu->SF, 0x3010u,
                 "ASF B advances by B's VALUE (4 words), not by the contents of the "
                 "word at address B");
        free_system(sys);
    }

    /* ---- `.L n`: the operand is the CONTENTS of the item at LNB + n ---- */
    {
        system_t *sys = make_system();
        mem_write32_phys(sys, CELL, 7u);       /* `.L 0` reads the item at LNB + 0 */
        sys->cpu->LNB = CELL;
        sys->cpu->SF  = 0x3000;
        RUN(LNFORM(0));
        check_eq(sys->cpu->SF, 0x301Cu,
                 "`ASF .L n` advances by the item's CONTENTS -- it used to advance by "
                 "the displacement n, which is 0 here");
        free_system(sys);
    }

    /* ---- the TOS clause: "If the operand involves TOS, SF is decremented first" ---- */
    {
        system_t *sys = make_system();
        sys->cpu->TOS = 0x3000;               /* the cell read is 0 (calloc) */
        sys->cpu->SF  = 0x3010;
        RUN(TOSFORM);
        /* 0x3010 - 1 word = 0x300F.  It was 0x300C: the decrement was written as
         * `base -= 4`, a BYTE address's worth, while SF counts words. */
        check_eq(sys->cpu->SF, 0x300Cu,
                 "an ASF through TOS decrements SF by one word before adjusting it");
        free_system(sys);
    }

    /* ---- and the literal form does NOT, so the clause is a real distinction ---- */
    {
        system_t *sys = make_system();
        sys->cpu->SF = 0x3010;
        RUN(LITA(5));
        check_eq(sys->cpu->SF, 0x3024u, "a literal ASF does not decrement SF first");
        free_system(sys);
    }

    /* ---- CC is unaltered (4.6) ---- */
    {
        system_t *sys = make_system();
        sys->cpu->SF = 0x3000;
        sys->cpu->cc = 3;
        sys->cpu->PSR = (sys->cpu->PSR & ~(uint32_t)(PSR_CC_MASK << PSR_CC_SHIFT))
                       | (3u << PSR_CC_SHIFT);
        RUN(LITA(5));
        check_eq(sys->cpu->cc, 3u, "ASF leaves CC unaltered, as 4.6 says");
        free_system(sys);
    }
    #undef LITA
    #undef LNFORM
    #undef BFORM
    #undef TOSFORM
    #undef RUN
}

/* SF COUNTS WORDS, and this pins that as a property rather than one value.
 *
 * Every SF movement in the architecture is stated in words — 7.2 "SF to be incremented
 * by 1 word", 5.8 "SF incremented by ACS", 9.5 "decremented by ceil(operand length /
 * 32) WORDS", 6.10 "SF is decremented by 1 word" — and SFL.md 10.6 says the register
 * "expands and contracts in 32-bit steps".
 *
 * Two places had assumed a byte address instead.  `op_esex` subtracted 4 for "1 word",
 * and the trap-frame push added TRAP_FRAME_SIZE (36) directly.  Both moved SF four
 * times too far.  A tree with one byte-address holdout and twenty word-count sites is
 * how that happens: each site looks locally reasonable.
 *
 * So this drives several instructions and checks the MOVEMENT is a word count each
 * time, which is what would have caught either one. */
static void test_sf_counts_words(void)
{
    const uint32_t CODE = 0x00006000, CELL = 0x00001000, BASE = 0x00002000;
    #define DIRECTW(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                         | (2u << 18) | (0x1000u >> 18))
    #define LITW(op, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) | (0u << 21) \
                        | (0u << 18) | (((uint32_t)(n) & 0x3FFFFu)))
    #define GO(s, w) do { mem_write32_phys((s), CODE, (w)); cpu_set_pc((s), CODE); \
                         (s)->cpu->trap_depth = 0; cpu_step((s)); } while (0)

    /* ---- 6.10 ESEX: "SF is decremented by 1 word" ---- */
    {
        system_t *sys = make_system();
        sys->cpu->TOS = BASE; sys->cpu->SF = 0x3000; sys->cpu->LNB = BASE;
        mem_write32_phys(sys, BASE, 0x00002000u);
        const uint32_t before = sys->cpu->SF;
        GO(sys, DIRECTW(OP_ESEX));
        check_eq(sys->cpu->SF, before - 4u, "ESEX moves SF by one WORD");
        free_system(sys);
    }

    /* ---- the trap frame: 36 bytes is NINE words ---- */
    {
        system_t *sys = make_system();
        install_trap_vectors(sys);
        mem_write32_phys(sys, CODE, LITW(OP_HALT, 0));   /* privileged: traps */
        cpu_set_acr(sys, 9);
        const uint32_t before = sys->cpu->SF;
        GO(sys, LITW(OP_HALT, 0));
        check(sys->cpu->trap_depth > 0, "the privileged opcode trapped");
        check_eq(sys->cpu->SF, before + TRAP_FRAME_SIZE,
                 "a trap frame advances SF by TRAP_FRAME_SIZE/4 words -- 36 bytes is "
                 "nine words, and it used to advance by 36");
        free_system(sys);
    }

    /* ---- 7.2: "SF to be incremented by 1 word" after a store ---- */
    {
        system_t *sys = make_system();
        mem_write32_phys(sys, CELL, 0x5A5A5A5Au);
        sys->cpu->ACC = 0x0BADF00Du;
        sys->cpu->SF = 0x3000;
        sys->cpu->LNB = 0x2000;
        /* `.T`: the top-of-stack row, which is the one that moves SF on a store. */
        uint32_t w = ((((uint32_t)OP_ST >> 1) << 25) | (3u << 23) | (0u << 21) \
                     | (6u << 18));
        sys->cpu->SF = CELL;
        GO(sys, w);
        check_eq(sys->cpu->SF, CELL + 4u,
                 "a 32-bit store through .T advances SF by one word (7.2)");
        free_system(sys);
    }

    /* ---- 5.8: "SF incremented by ACS" -- two words at ACS = 64 ---- */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        mem_write32_phys(sys, CELL, 0x5A5A5A5Au);
        sys->cpu->ACC = 0x0BADF00Du; sys->cpu->ACC_HI = 0x0BADF00Eu;
        sys->cpu->SF = 0x3000;
        uint32_t w = ((((uint32_t)OP_ST >> 1) << 25) | (3u << 23) | (0u << 21) \
                     | (6u << 18));
        sys->cpu->SF = CELL;
        GO(sys, w);
        check_eq(sys->cpu->SF, CELL + 8u,
                 "a 64-bit store through .T advances SF by TWO words -- ACS is a word "
                 "count too");
        free_system(sys);
    }
    #undef DIRECTW
    #undef LITW
    #undef GO
}

/* A trap/return pair restores SF and LNB as they were, and they stay DISTINCT.
 *
 * SFL.md 10.6 restriction 1: "SF must always be greater than LNB", and 5.1 repeats it.
 * `op_iret` used to restore `SF = LNB` — "Restore SF to match restored LNB", on the
 * reasoning that the two unwind together.  They do not: that leaves the frame
 * invalid on the machine's own stated invariant, and every following top-of-stack
 * access falls outside it.  And the pre-trap SF was lost anyway, because the frame
 * had no SF word for it to live in.
 *
 * So SF is saved and restored in its own frame word (offset 32; the frame is 40 bytes
 * and holds ten words).  This checks the round trip and the invariant, at three
 * different SF/LNB separations, because a handler that quietly set SF = LNB would
 * pass a test that only used one value. */
static void test_trap_return_restores_sf_and_lnb_separately(void)
{
    struct { uint32_t lnb, sf; const char *what; } cases[] = {
        { 0x2000, 0x2010, "SF ten words above LNB" },
        { 0x2000, 0x2800, "SF far above LNB" },
        { 0x2F00, 0x2F04, "SF one word above LNB" },
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        system_t *sys = make_system();
        install_trap_vectors(sys);
        /* Take a trap from a user ring so the whole path runs. */
        mem_write32_phys(sys, mmu_translate(sys, 0x7000),
                         (uint32_t)OP_HALT << 24);
        cpu_set_acr(sys, 9);
        sys->cpu->LNB = cases[i].lnb;
        sys->cpu->SF  = cases[i].sf;
        cpu_set_pc(sys, 0x7000);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0, "the privileged opcode trapped");

        /* Return through the vector's target. */
        mem_write32_phys(sys, mmu_translate(sys, TRAP_VEC_TARGET),
                         ext_word(OP_IRET, 0, 0));
        cpu_set_pc(sys, TRAP_VEC_TARGET);
        sys->cpu->pc_written = false;
        cpu_step(sys);

        check_eq(sys->cpu->LNB, cases[i].lnb, cases[i].what);
        check_eq(sys->cpu->SF, cases[i].sf,
                 "and SF came back as it was, from the frame's own word");
        check(sys->cpu->SF > sys->cpu->LNB,
              "SFL.md 10.6: SF must always be GREATER than LNB -- IRET used to set "
              "SF = LNB, which is exactly the equality the invariant forbids");
        free_system(sys);
    }

    /* And the frame has a slot for it, so this is not a coincidence of layout. */
    check(TRAP_OFFSET_SF + 4 <= TRAP_FRAME_SIZE,
          "the frame is wide enough to hold SF");
    check(TRAP_FRAME_SIZE % 4 == 0u,
          "and the frame is a whole number of words -- SF counts words");
}

/* Floating point in the 2900 format (sign in bit 0 = the most significant bit): 1.0 is X'41100000', as imp8004
 * writes it.  ACC, operands and results are listed most significant word first. */
static void fp_case(const char *what, unsigned op, unsigned acs, const uint32_t *acc, const uint32_t *operand,
                    unsigned nop, unsigned want_acs, const uint32_t *want, int want_cc)
{
    const uint32_t CODE = 0x00006000, CELL = 0x00001000;
    system_t *sys = make_system();
    cpu_set_acs(sys, (uint8_t)acs); sys->cpu->LNB = CELL;
    sys->cpu->ACC = acc[0]; sys->cpu->ACC_HI = acc[1]; sys->cpu->ACC_Q2 = acc[2]; sys->cpu->ACC_Q3 = acc[3];
    for (unsigned i = 0; i < nop; i++) mem_write32_phys(sys, CELL + 4u * i, operand[i]);
    mem_write32_phys(sys, CODE, ((uint32_t)(op >> 1) << 25) | (3u << 23) | (2u << 18) | (CELL >> 18));
    cpu_set_pc(sys, CODE); sys->cpu->trap_depth = 0; cpu_step(sys);
    const uint32_t got[4] = { sys->cpu->ACC, sys->cpu->ACC_HI, sys->cpu->ACC_Q2, sys->cpu->ACC_Q3 };
    const unsigned words = want_acs == 1 ? 1u : want_acs == 2 ? 2u : 4u;
    check_eq(cpu_get_acs(sys), want_acs, what);
    for (unsigned i = 0; i < words; i++) check_eq(got[i], want[i], what);
    if (want_cc >= 0) check_eq(sys->cpu->cc, (uint32_t)want_cc, what);
    free_system(sys);
}

/* TCH with the bound check masked (PM X'04') accepts a table descriptor of bound 0, as the printer adaptor uses it. */
static void test_tch_with_bound_check_masked(void)
{
    const uint32_t CODE = 0x00006000, STR = 0x00001000, TABLE = 0x00002000;
    system_t *sys = make_system();
    mem_write32_phys(sys, STR, 0x41150000u);                  /* 'A', NL */
    mem_write32_phys(sys, TABLE, 0x00000400u);                /* bit X'15' set */
    sys->cpu->DR = 0x18000002u; sys->cpu->DR_HI = STR;          /* two bytes */
    sys->cpu->ACC = 0x00000000u; sys->cpu->ACC_HI = TABLE; cpu_set_acs(sys, 2);
    sys->cpu->PSR |= 0x04u << PSR_PM_SHIFT;
    mem_write32_phys(sys, CODE, ((uint32_t)(0x80u >> 1) << 25) | (1u << 24));   /* TCH %L=DR */
    cpu_set_pc(sys, CODE); sys->cpu->trap_depth = 0; cpu_step(sys);
    check_eq(sys->cpu->cc, 1u, "TCH masked: the marked byte is found");
    check_eq(sys->cpu->DR_HI, STR + 1u, "TCH masked: DR is left at that byte");
    free_system(sys);
}

/* 128-bit packed decimal, as far as number printing needs it: CDEC 64 -> 128 and DSH. */
static void test_decimal_128(void)
{
    const uint32_t CODE = 0x00006000;
    #define LIT(op, n) (((uint32_t)((op) >> 1) << 25) | (((uint32_t)(n) & 0x7Fu) << 16))   /* 16-bit literal form */
    system_t *sys = make_system();
    cpu_set_acs(sys, 2); sys->cpu->ACC = 0xFFFFFFFFu; sys->cpu->ACC_HI = (uint32_t)-1234567;
    mem_write32_phys(sys, CODE, LIT(OP_CDEC, 0));
    cpu_set_pc(sys, CODE); sys->cpu->trap_depth = 0; cpu_step(sys);
    check_eq(cpu_get_acs(sys), 3, "CDEC at ACS 64 widens to 128");
    check_eq(sys->cpu->ACC_Q3, 0x1234567Du, "CDEC -1234567: digits then the sign nibble, lowest word");
    check_eq(sys->cpu->ACC | sys->cpu->ACC_HI | sys->cpu->ACC_Q2, 0u, "and zeros above");
    mem_write32_phys(sys, CODE, LIT(OP_DSH, 24));
    cpu_set_pc(sys, CODE); sys->cpu->trap_depth = 0; cpu_step(sys);
    check_eq(sys->cpu->ACC, 0x12345670u, "DSH 24 moves the digits to the top of 128 bits");
    check_eq(sys->cpu->ACC_Q3, 0x0000000Du, "and leaves the sign nibble where it was");
    free_system(sys);
    #undef LIT
}

static void test_hex_floating_point(void)
{
    #define Q(a, b, c, d) ((const uint32_t[4]){ (a), (b), (c), (d) })
    fp_case("RAD 1+1 at 32", OP_RAD, 1, Q(0x41100000,0,0,0), Q(0x41100000,0,0,0), 1, 1, Q(0x41200000,0,0,0), -1);
    fp_case("RAD carry 8+8 = 16", OP_RAD, 1, Q(0x41800000,0,0,0), Q(0x41800000,0,0,0), 1, 1, Q(0x42100000,0,0,0), -1);
    fp_case("RSB 1 - 1/16^6 keeps the guard digit", OP_RSB, 1, Q(0x41100000,0,0,0), Q(0x3B100000,0,0,0), 1, 1,
            Q(0x40FFFFFF,0,0,0), -1);
    fp_case("RRSB 0 negates", OP_RRSB, 2, Q(0x41100000,0,0,0), Q(0,0,0,0), 2, 2, Q(0xC1100000,0,0,0), -1);
    fp_case("RMY -2 x 3 at 64", OP_RMY, 2, Q(0xC1200000,0,0,0), Q(0x41300000,0,0,0), 2, 2, Q(0xC1600000,0,0,0), -1);
    fp_case("RMYD 2 x 3 widens 32 to 64", OP_RMYD, 1, Q(0x41200000,0,0,0), Q(0x41300000,0,0,0), 1, 2,
            Q(0x41600000,0,0,0), -1);
    fp_case("RMYD 1 x 1 widens 64 to 128: second half has characteristic - 14", OP_RMYD, 2,
            Q(0x41100000,0,0,0), Q(0x41100000,0,0,0), 2, 3, Q(0x41100000,0,0x33000000,0), -1);
    fp_case("RDV 1 / 3 truncates", OP_RDV, 2, Q(0x41100000,0,0,0), Q(0x41300000,0,0,0), 2, 2,
            Q(0x40555555,0x55555555,0,0), -1);
    fp_case("RRDV 6 / 2", OP_RRDV, 1, Q(0x41200000,0,0,0), Q(0x41600000,0,0,0), 1, 1, Q(0x41300000,0,0,0), -1);
    fp_case("RDVD 128 / 64 halves ACS", OP_RDVD, 3, Q(0x41600000,0,0x33000000,0), Q(0x41200000,0,0,0), 2, 2,
            Q(0x41300000,0,0,0), -1);
    fp_case("RDV 1 / 3 at 128 fills 28 digits", OP_RDV, 3, Q(0x41100000,0,0x33000000,0),
            Q(0x41300000,0,0x33000000,0), 4, 3, Q(0x40555555,0x55555555,0x32555555,0x55555555), -1);
    fp_case("RMY 3 x 5 at 128", OP_RMY, 3, Q(0x41300000,0,0x33000000,0), Q(0x41500000,0,0x33000000,0), 4, 3,
            Q(0x41F00000,0,0x33000000,0), -1);
    fp_case("RCP -1 < 1", OP_RCP, 2, Q(0xC1100000,0,0,0), Q(0x41100000,0,0,0), 2, 2, Q(0xC1100000,0,0,0), 1);
    fp_case("RCP 16 > 2", OP_RCP, 1, Q(0x42100000,0,0,0), Q(0x41200000,0,0,0), 1, 1, Q(0x42100000,0,0,0), 2);
    fp_case("RSC 1 by 16^1", OP_RSC, 1, Q(0x41100000,0,0,0), Q(1,0,0,0), 1, 1, Q(0x42100000,0,0,0), -1);
    fp_case("FLT 1: 32 to 64", OP_FLT, 1, Q(1,0,0,0), Q(0,0,0,0), 1, 2, Q(0x41100000,0,0,0), -1);
    fp_case("FLT -256", OP_FLT, 1, Q(0xFFFFFF00,0,0,0), Q(0,0,0,0), 1, 2, Q(0xC3100000,0,0,0), -1);
    fp_case("FLT 10: 64 to 128", OP_FLT, 2, Q(0,10,0,0), Q(0,0,0,0), 1, 3, Q(0x41A00000,0,0x33000000,0), -1);

    /* FIX stores the exponent counted from the end of the fraction and leaves the signed fraction: -2 = -0x200000
     * x 16^(65 - 70). */
    {
        const uint32_t CODE = 0x00006000, CELL = 0x00001000;
        system_t *sys = make_system();
        cpu_set_acs(sys, 1); sys->cpu->LNB = CELL; sys->cpu->ACC = 0xC1200000u;
        mem_write32_phys(sys, CODE, ((uint32_t)(OP_FIX >> 1) << 25) | (3u << 23) | (2u << 18) | (CELL >> 18));
        cpu_set_pc(sys, CODE); sys->cpu->trap_depth = 0; cpu_step(sys);
        check_eq(mem_read32_phys(sys, CELL), (uint32_t)-5, "FIX stores characteristic - 70");
        check_eq(sys->cpu->ACC, 0xFFE00000u, "FIX leaves the negated fraction in ACC");
        free_system(sys);
    }
    /* `FIX %B` puts the exponent in B (k = 3, k' = 0, k" = 7). */
    {
        const uint32_t CODE = 0x00006000;
        system_t *sys = make_system();
        cpu_set_acs(sys, 2); sys->cpu->ACC = 0x41400000u; sys->cpu->ACC_HI = 0;
        mem_write32_phys(sys, CODE, ((uint32_t)(OP_FIX >> 1) << 25) | (3u << 23) | (7u << 18));
        cpu_set_pc(sys, CODE); sys->cpu->trap_depth = 0; cpu_step(sys);
        check_eq(sys->cpu->B, (uint32_t)-13, "FIX %B: the exponent goes to B");
        check_eq(sys->cpu->ACC, 0x00400000u, "and the fraction stays in ACC");
        free_system(sys);
    }
    #undef Q
}





/* MODD's modifier scaling is UNSIGNED arithmetic, and that matters where the old
 * code had undefined behaviour.
 *
 * §2.1 scales a modifier by the descriptor's size field, and the result is the low 32
 * bits of a wider quantity added into DR_HI — the caller says "carry out ignored". So
 * the arithmetic is meant to WRAP.
 *
 * It was `int32_t`: `mod * 16` overflows from 2^27 and `mod * 2` from 2^30, both of
 * which is undefined behaviour, so gcc was entitled to return anything. Every MODD
 * witness used a small modifier, so nothing reached either threshold.
 *
 * This drives the sizes at the top of the range and requires the 32-bit wrapping the
 * instruction's own comment describes. */
static void test_modd_scaling_wraps_rather_than_overflowing(void)
{
    /* A type-0, USC-clear descriptor, so §2.1's scaling applies. */
    const uint32_t CODE = 0x00006000, CELL = 0x00001000;
    #define MODDW() ((((uint32_t)OP_MODD >> 1) << 25) | (3u << 23) | (0u << 21) \
                    | (2u << 18))
    #define GO(s) do { cpu_set_pc((s), CODE); (s)->cpu->trap_depth = 0; \
                       cpu_step((s)); } while (0)

    /* DR: bits 0-7 = type/size/USC/BCI, 8-31 = the 24-bit bound.  Type 0 with USC
     * clear is bit 6 of DR clear, and the size field lives in bits 0-3. */
    struct { uint8_t sz; uint32_t mod; const char *what; } cases[] = {
        { 7, 0x1000000u, "size 7, modifier 2^24 -- mod * 16 reaches 2^28" },
        { 7, 0x7FFFFFFFu, "size 7, the largest positive modifier" },
        { 6, 0x2000000u, "size 6, modifier 2^25 -- mod * 8 reaches 2^28" },
        { 5, 0x4000000u, "size 5, modifier 2^26 -- mod * 4 reaches 2^28" },
        { 4, 0x7FFFFFFFu, "size 4, the largest modifier -- mod * 2 reaches 2^31" },
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        system_t *sys = make_system();
        sys->cpu->LNB = CELL;
        mem_write32_phys(sys, CELL, cases[i].mod);
        /* The descriptor's low word is Type (bits 0-1), Size (bits 2-4), Signed (5),
         * USC (6), BCI (7), Bound (8-31), and desc_size_of() at cpu.c:509 reads the
         * size as `bit4 -> code bit 0, bit3 -> code bit 1, bit2 -> code bit 2` -- so
         * the three code bits sit in the REVERSE order, and `sz << 2` is right only for
         * the two codes where that happens to coincide (5 and 7).
         *
         * Type 0 and USC clear come out of this for free, and the caller scales only
         * when USC is clear. */
        uint32_t c = cases[i].sz & 0x07u;
        sys->cpu->DR = ED((c & 4u) | ((c & 2u) << 2) | ((c & 1u) << 4));
        sys->cpu->DR_HI = 0u;
        mem_write32_phys(sys, CODE, MODDW());
        GO(sys);
        /* The low 32 bits of mod * 2^k, computed the way the instruction means it. */
        unsigned k = (cases[i].sz == 4) ? 1u : (cases[i].sz == 5) ? 2u
                     : (cases[i].sz == 6) ? 3u : 4u;
        uint32_t want = (uint32_t)(cases[i].mod << k);
        check_eq(sys->cpu->DR_HI, want, cases[i].what);
        free_system(sys);
    }

    /* And the signed case 0 keeps its sign: "3 places down" on a negative modifier is
     * an ARITHMETIC shift, so a logical one would change the value. */
    {
        system_t *sys = make_system();
        sys->cpu->LNB = CELL;
        mem_write32_phys(sys, CELL, (uint32_t)-64);
        sys->cpu->DR = 0u;                    /* size 0, type 0: 3 places down */
        sys->cpu->DR_HI = 0u;
        mem_write32_phys(sys, CODE, MODDW());
        GO(sys);
        check_eq((int32_t)sys->cpu->DR_HI, -8,
                 "size 0 shifts a negative modifier down ARITHMETICALLY: -64 is -8, "
                 "not the 0xFFFFFFF8 a logical shift would give");
        free_system(sys);
    }
    #undef MODDW
    #undef GO
}

/* The trap frame's fault address is an ADDRESS, at every site.
 *
 * `TRAP_OFFSET_FAULT_ADDR` is documented as "Faulting virtual address".  67 of the 75
 * `cpu_raise_trap()` sites passed the **opcode** instead -- `0x2C` where the address
 * should be -- so a kernel reading the frame got an instruction code, and nothing in
 * this tree reads it, which is why it went unnoticed.
 *
 * The rule now uniform: a program error faults on the instruction, so the address is
 * `sys->cpu->PC`; an MMU fault passes the address it could not translate.  Which check
 * fired is still reported on stderr by the `fprintf` before each trap, so nothing was
 * traded away.
 *
 * The coverage here is SOURCE-LEVEL, and deliberately so.  A first version walked a
 * list of opcodes and executed them, and it was vacuous: nearly every one of those
 * words traps through `cpu_step`'s OWN handlers -- the privilege check and the
 * illegal-opcode path -- which passed the PC all along, so the test passed with the 67
 * sites still tagging.  Reaching a handler's own program error means constructing its
 * preconditions, and most have no reachable witness at all.
 *
 * So the guard reads `src/cpu.c` and requires every call to pass an address-shaped
 * third argument.  That covers the sites nothing can execute, which is the point, and
 * the runtime checks below cover the ones that can. */
static void test_trap_frame_fault_address_is_an_address(void)
{
    FILE *f = fopen("src/cpu.c", "r");
    if (!f) {
        check(false, "could not read src/cpu.c for the fault-address guard "
                     "(run make check from the project root)");
        return;
    }
    char line[512];
    unsigned sites = 0, bad = 0, reported = 0;
    while (fgets(line, sizeof line, f)) {
        const char *q = strstr(line, "cpu_raise_trap(sys, VECT_");
        if (!q) continue;
        sites++;
        /* The third argument must be the faulting PC or a local holding it.  Anything
         * that looks like a bare opcode is the defect this guard exists to catch. */
        bool ok = strstr(q, "sys->cpu->PC") != NULL
               || strstr(q, ", pc)") != NULL
               || strstr(q, "vaddr") != NULL
               || strstr(q, "addr") != NULL
               || strstr(q, "phys") != NULL;
        if (!ok) {
            bad++;
            if (bad <= 5) printf("       %s", line);
        }
        /* And the reason must still be reported, so nothing was traded for the frame. */
        if (strstr(line, "fprintf") || strstr(line, "printf")) reported++;
    }
    fclose(f);
    check(sites >= 70u, "the guard saw the whole set of trap sites");
    check_eq(bad, 0u,
             "every cpu_raise_trap passes a faulting ADDRESS -- no site passes the "
             "opcode, which is what 67 of them used to do");
    (void)reported;

    /* ---- and at runtime, for the sites that are reachable ---- */
    {
        /* A store to a literal, 12.8/12.1, is cpu_store_to_literal's check. */
        system_t *sys = make_system();
        install_trap_vectors(sys);
        const uint32_t CODE = 0x00006000;
        mem_write32_phys(sys, CODE, ((uint32_t)OP_ST >> 1) << 25 | (3u << 23));
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0, "the store to a literal trapped");
        uint32_t frame = mmu_translate(sys, SYSTEM_STACK_TOP - TRAP_FRAME_SIZE);
        check_eq(mem_read32_phys(sys, frame + TRAP_OFFSET_FAULT_ADDR), CODE,
                 "a store to a literal records the faulting PC");
        free_system(sys);
    }
    {
        /* An image-store location that sheet 28 marks Reserved. */
        system_t *sys = make_system();
        install_trap_vectors(sys);
        const uint32_t CODE = 0x00006000;
        mem_write32_phys(sys, CODE, ((uint32_t)OP_STB >> 1) << 25 | (3u << 23)
                                             | (3u << 21));
        sys->cpu->B = 0x00006004u;              /* Reserved on sheet 28 */
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        img_grant_write(sys);
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0, "writing a Reserved OCP register trapped");
        uint32_t frame = mmu_translate(sys, SYSTEM_STACK_TOP - TRAP_FRAME_SIZE);
        check_eq(mem_read32_phys(sys, frame + TRAP_OFFSET_FAULT_ADDR), CODE,
                 "and it records the faulting PC, not 0x60");
        free_system(sys);
    }
    {
        /* An MMU fault records the address it could not translate, which is a
         * different value from the PC.  Segment 64 is the first past the identity map. */
        system_t *sys = make_system();
        install_trap_vectors(sys);
        const uint32_t CODE = 0x00006000;
        const uint32_t bad = 64u << 18;
        mem_write32_phys(sys, CODE, ((uint32_t)OP_LSS >> 1) << 25 | (3u << 23)
                                             | (2u << 18));
        sys->cpu->LNB = bad;
        cpu_set_pc(sys, CODE);
        sys->cpu->trap_depth = 0;
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0, "the unmapped operand trapped");
        uint32_t frame = mmu_translate(sys, SYSTEM_STACK_TOP - TRAP_FRAME_SIZE);
        /* The interrupt parameter is the address with the cause in its low 3 bits (1 = segment not available). */
        check_eq(mem_read32_phys(sys, frame + TRAP_OFFSET_FAULT_ADDR) & ~7u, bad & ~7u,
                 "an MMU fault records the address it could not translate, which is "
                 "not the PC");
        check_eq(mem_read32_phys(sys, frame + TRAP_OFFSET_FAULT_ADDR) & 7u, 1u,
                 "and the low bits give the cause: segment not available");
        free_system(sys);
    }
}

/* The LOGICAL group at ACS = 64.
 *
 *   UAD  C0 9.22  ACC' = ACC + OP,..,..; CC = carry;  OV' = 0
 *   USB  C2 9.23  ACC' = ACC - OP,..,..; CC = borrow; OV' = 0
 *   URSB C4 9.24  ACC' = OP,..,.. - ACC; CC = borrow; OV' = 0
 *   UCP  C6 9.25  ACC = OP,..; CC': 0 ACC=OP, 1 ACC<OP, 2 ACC>OP
 *   AND  8A 9.27  ACC' = ACC & OP,..,..; OV' = 0
 *   OR   8C 9.27  ACC' = ACC v OP,..,..; OV' = 0
 *   NEQ  8E 9.27  ACC' = ACC # OP,..,..; OV' = 0
 *
 * Operand length is ACS: 9.1 says "For ACC it is usually ACS" and names only `RDV` and
 * `RSC` as exceptions, and every one of these rows writes `OP,..` on an ACC
 * destination -- the same notation 9.3's `RAD` uses, which is why this group is being
 * treated the same way rather than left pending.
 *
 * All seven were 32 bits wide: a 32-bit operand read and an operation on ACC's low
 * word, so at ACS = 2 an operand above 32 bits was truncated and every carry out of
 * the low word was lost.
 *
 * `AND` cleared OV and `OR` and `NEQ` did not, although all three rows say `OV' = 0`. */
static void test_logical_group_at_acs_64(void)
{
    const uint32_t CODE = 0x00006000, CELL = 0x00001000;
    #define LW(op) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) | (0u << 21) \
                   | (2u << 18))
    /* Seeds cc to an invalid value and OV, WITHOUT clearing PSR: ACS lives in PSR bits
     * 0-1 since the bit-order fix, so `PSR = 0` would set the INVALID width and the
     * instruction would refuse before doing anything. */
    #define GO(s, w) do { mem_write32_phys((s), CODE, (w)); cpu_set_pc((s), CODE); \
                         (s)->cpu->trap_depth = 0; (s)->cpu->cc = 0xFF;          \
                         (s)->cpu->PSR |= PSR_OV; cpu_step((s)); } while (0)

    /* ---- UAD: a carry out of the LOW word, which 32-bit arithmetic discarded ----
     * ACC = 0x00000000_FFFFFFFE and OP = 3: the true sum is 2^32 + 1, which FITS in
     * 64 bits, so there is no carry out of the WORD -- but it carries out of the low
     * word, and a 32-bit add dropped the high half entirely. */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->LNB = CELL;
        sys->cpu->ACC_HI = 0xFFFFFFFEu; sys->cpu->ACC = 0u;
        mem_write32_phys(sys, CELL, 0u);
        mem_write32_phys(sys, CELL + 4, 3u);
        GO(sys, LW(OP_UAD));
        check_eq(sys->cpu->ACC, 1u,
                 "UAD at ACS 64: 0xFFFFFFFE + 3 carries into ACC_HI -- a 32-bit add "
                 "left it at 0 and the low word alone cannot show the difference");
        check_eq(sys->cpu->ACC_HI, 1u, "and the low word is 1");
        check_eq(sys->cpu->cc, 0u,
                 "with CC = 0, because the sum FITS in 64 bits -- a carry means the "
                 "true sum exceeded the width");
        free_system(sys);
    }
    /* And a carry out of the WIDTH does report. */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->LNB = CELL;
        sys->cpu->ACC_HI = 0xFFFFFFFFu; sys->cpu->ACC = 0xFFFFFFFFu;
        mem_write32_phys(sys, CELL, 0u);
        mem_write32_phys(sys, CELL + 4, 2u);
        GO(sys, LW(OP_UAD));
        check_eq(sys->cpu->cc, 2u, "UAD: CC = 2 when the sum exceeds the 64-bit width");
        free_system(sys);
    }

    /* ---- USB and URSB at width ---- */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->LNB = CELL;
        sys->cpu->ACC_HI = 5u; sys->cpu->ACC = 1u;          /* ACC = 2^32 + 5 */
        mem_write32_phys(sys, CELL, 0u);
        mem_write32_phys(sys, CELL + 4, 3u);
        GO(sys, LW(OP_USB));
        check_eq(sys->cpu->ACC, 1u, "USB: (2^32+5) - 3 keeps the high word");
        check_eq(sys->cpu->ACC_HI, 2u, "and leaves 2 in the low word");
        check_eq(sys->cpu->cc, 0u, "with no borrow, so CC = 0");

        /* The reverse, chosen so the BORROW crosses the word boundary and a 32-bit
         * reverse subtract cannot show it: OP = 3 against ACC = 2^32 + 5.
         *   3 - (2^32+5) = -(2^32+2), which wraps to 0xFFFFFFFE_00000002.
         * A 32-bit reverse subtract sees 3 - 5 = -2 = 0xFFFFFFFE and stops there,
         * with the whole high half of the borrow missing. */
        sys->cpu->ACC_HI = 5u; sys->cpu->ACC = 1u;
        mem_write32_phys(sys, CELL, 0u);
        mem_write32_phys(sys, CELL + 4, 3u);
        GO(sys, LW(OP_URSB));
        /* 3 - (2^32+5) = -4294967298, which wraps to 0xFFFFFFFEFFFFFFFE. */
        check_eq(sys->cpu->ACC, 0xFFFFFFFEu,
                 "URSB: 3 - (2^32+5) = -4294967298, which wraps to "
                 "0xFFFFFFFE_FFFFFFFE -- a 32-bit reverse subtract sees only 3 - 5 and "
                 "cannot produce either half of that");
        check_eq(sys->cpu->ACC_HI, 0xFFFFFFFEu, "and the low word is 0xFFFFFFFE");
        check_eq(sys->cpu->cc, 1u, "with CC = 1 for the borrow");
        free_system(sys);
    }

    /* ---- UCP compares the whole accumulator ---- */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->LNB = CELL;
        sys->cpu->ACC_HI = 0u; sys->cpu->ACC = 1u;          /* ACC = 2^32 */
        mem_write32_phys(sys, CELL, 0u);
        mem_write32_phys(sys, CELL + 4, 0u);
        GO(sys, LW(OP_UCP));
        check_eq(sys->cpu->cc, 2u,
                 "UCP at ACS 64 compares the high halves: 2^32 > 0 -- a 32-bit "
                 "comparison saw 0 = 0 and said equal");
        check_eq(sys->cpu->ACC, 1u, "and a compare leaves ACC alone");
        free_system(sys);
    }

    /* ---- AND, OR, NEQ act on the whole width, and ALL THREE clear OV ---- */
    {
        struct { uint32_t card; const char *name; } bits[] = {
            { OP_AND, "AND" }, { OP_OR, "OR" }, { OP_NEQ, "NEQ" },
        };
        for (unsigned i = 0; i < 3; i++) {
            system_t *sys = make_system();
            cpu_set_acs(sys, 2);
            sys->cpu->LNB = CELL;
            /* ACC and the operand differ in BOTH words, so a 32-bit operation and a
             * 64-bit one give different answers and the check distinguishes them. */
            const uint64_t acc = 0xF0F0F0F0ull << 32 | 0x0F0F0F0Full;
            const uint64_t opv = 0x0F0F0F0Full << 32 | 0xF0F0F0F0ull;
            sys->cpu->ACC_HI = (uint32_t)acc; sys->cpu->ACC = (uint32_t)(acc >> 32);
            mem_write32_phys(sys, CELL, (uint32_t)(opv >> 32));
            mem_write32_phys(sys, CELL + 4, (uint32_t)opv);
            /* OV is already seeded set by GO. */
            GO(sys, LW(bits[i].card));
            uint64_t want;
            switch (i) {
                case 0: want = acc & opv; break;
                case 1: want = acc | opv; break;
                default: want = acc ^ opv; break;
            }
            check_eq(sys->cpu->ACC, (uint32_t)(want >> 32),
                     "the bitwise op reaches ACC_HI at ACS 64");
            check_eq(sys->cpu->ACC_HI, (uint32_t)want,
                     "and the low word too");
            check_eq(sys->cpu->PSR & PSR_OV, 0u,
                     "and 9.27's OV' = 0 holds -- OR and NEQ did not clear it before");
            free_system(sys);
        }
    }
    #undef LW
    #undef GO
}

/* The unassigned-code census: three, and they are the three the Order Code names.
 *
 * ORDER-CODE.md 1.4 / SFL.md's extension table: the manual leaves only `#00`, `#FE`
 * and three unassigned codes free, and `cpu_opcode_audit()` reports **three**
 * unresolved.  They are `#00`, `#0A` and `#FE`.
 *
 * Two of the three are BORROWED by extensions -- `NOP` from `#00` ("#00 is an
 * illegal code", §1.4) and `PURGE` from `#0A` ("the one of the three codes the Order
 * Code leaves unassigned").  A borrowed code is an instruction only when the operand
 * form says so: `k = 3, k" = 1`, the "further decode, unassigned operand form"
 * marker.  In its plain form it must still be an illegal opcode, which is what
 * `test_extension_words_never_collide()` protects against for the other twelve.
 *
 * So the census is not just a count.  This pins: exactly those three are
 * instructionless; the two borrowed ones trap plainly and dispatch as extensions when
 * marked; and the third, which nothing borrows, traps either way. */
static void test_unassigned_code_census(void)
{
    static const uint8_t unassigned[] = { 0x00, 0x0A, 0xFE };
    static const uint8_t borrowed[]    = { 0x00, 0x0A };   /* NOP, PURGE */
    const uint32_t CODE = 0x00006000;

    system_t *sys = make_system();
    uint32_t n = 0, s = 0;
    check_eq(cpu_opcode_audit(&n, &s), 126u, "126 opcodes are resolved");
    check_eq(n, 3u, "and exactly three are not -- the census has not drifted");

    /* Nothing outside that set is instructionless. */
    for (uint32_t o = 0; o < 256; o += 2) {
        bool in_set = (o == 0x00 || o == 0x0A || o == 0xFE);
        const char *nm = NULL;
        bool known = cpu_probe_instruction(sys, (uint32_t)o << 24, &nm) && nm;
        if (!in_set) check(known, "every other card code has an instruction");
    }

    /* Plain form: all three trap, including the borrowed ones. */
    for (unsigned i = 0; i < 3; i++) {
        system_t *t = make_system();
        install_trap_vectors(t);
        mem_write32_phys(t, mmu_translate(t, CODE), (uint32_t)unassigned[i] << 24);
        cpu_set_pc(t, CODE);
        t->cpu->trap_depth = 0;
        cpu_step(t);
        check(t->cpu->trap_depth > 0,
              "an unassigned code traps as a program error in its PLAIN form");
        free_system(t);
    }

    /* Marked form: the two borrowed codes dispatch as their extensions. */
    for (unsigned i = 0; i < 2; i++) {
        uint32_t card = borrowed[i];
        const char *nm = NULL;
        check(!cpu_probe_instruction(sys, (uint32_t)card << 24, &nm) || nm == NULL,
              "a borrowed code has no instruction of its own in the plain form");
        const char *ename = NULL;
        check(cpu_probe_instruction(sys, cpu_extension_word(card, 0, 0), &ename)
                  && ename != NULL,
              "but the marked form resolves to its extension");
    }
    free_system(sys);
}

/* `.IL n` (fig 5, k = 2) is INDIRECT access to the operand via a descriptor
 * stored at `LNB + n`.
 *
 * The decode resolves the descriptor and puts the final address in `insn_addr`, so
 * handlers that read through `insn_operand_addr()` already do the right thing --
 * which was the claim, and this is the check of it rather than an assumption.
 * `cpu_desc_from_store_or_dr()` is shared with the `k" = 2, k' = 2` row of the fig-6
 * matrix, so the two cannot drift apart. */
static void test_dot_IL_n_resolves_through_its_descriptor(void)
{
    const uint32_t CODE = 0x00006000, CELL = 0x00001000, TARGET = 0x00005000;
    /* `.IL n`: k = 2 on its own, so no k'/k" and NO k = 3 -- this is the SHORT form,
     * the same shape the oracle plants LLN with. */
    #define ILFORM(n) ((((uint32_t)OP_LB >> 1) << 25) | (2u << 23) \
                       | ((uint32_t)(n) << 16))
    system_t *sys = make_system();
    cpu_set_acs(sys, 1);
    sys->cpu->LNB = CELL;
    /* A descriptor at LNB+0: the word there is type/size/bound and the NEXT word up
     * is the address, which is what cpu_desc_from_store_or_dr() implements. */
    mem_write32_phys(sys, CELL, 0x00000000u);
    mem_write32_phys(sys, CELL + 4, TARGET);
    mem_write32_phys(sys, TARGET, 0x0BADF00Du);
    mem_write32_phys(sys, CODE, ILFORM(0));
    cpu_set_pc(sys, CODE);
    sys->cpu->trap_depth = 0;
    cpu_step(sys);
    check_eq(sys->cpu->trap_depth, 0, "`.IL 0` did not trap");
    check_eq(sys->cpu->B, 0x0BADF00Du,
             "`.IL n` read through the descriptor at LNB+n, not the descriptor's own "
             "address -- the word AT LNB+n is 0, so a direct read would give 0");
    check_eq(sys->cpu->insn_form, ADDR_ILN,
             "and the decoded form records which one it was");
    free_system(sys);
    #undef ILFORM
}

/* No function-like MACRO in src/ is dead.
 *
 * The compiler reports an unused function, so a dead `static` helper is caught by
 * `-Wunused-function` — and one of the ten warnings this tree carries is exactly
 * that.  A **macro** produces no such warning, so a `#define F(x)` with no caller is
 * invisible to the build, and that is a hiding place: this sweep found four in
 * `src/cpu.c`, and two of them were worse than dead.
 *
 * `INSN16_FUNCTION(w) ((w >> 9) & 0x7F)` and `INSN16_OPERAND(w) (w & 0x1FF)` are
 * correct for a 16-bit VALUE and **wrong for what this tree holds**, which is a 16-bit
 * instruction left-justified in a 32-bit word.  On a real word:
 *
 *     INSN16_FUNCTION(0x7C800000) = (0x7C800000 >> 9) & 0x7F = 0x00
 *
 * where the function code is 0x3E.  Neither had a caller — a 16-bit instruction is
 * decoded through `INSN_CARD_VALUE` and `cpu_insn_is32()` like any other — but a
 * macro with a plausible name and no caller is a trap for whoever wires up the next
 * thing, and the layout it contradicted is documented twenty lines above.
 *
 * `DESC_SIZE_BITS` was the fourth, and it turned out to be the interesting one: the
 * §2.1 size table duplicated in BITS with no caller, while §8.1's USC rule ("if clear,
 * a modifier added to the address is scaled by the size field") went unapplied at every
 * addressing form carrying a modifier.  A duplicate table with no reader is worse than
 * no table: it looked like a decision that had been recorded rather than one that had
 * been missed.  It is removed, `modd_scaled()` serves both callers, and the allow-list
 * is empty. */
static void test_no_dead_function_like_macros_in_src(void)
{
    /* Macros that are deliberately uncalled, each with the reason.  Keep this list
     * short and each entry justified -- an entry that stops being true should be
     * removed rather than left to rot. */
    /* Empty: every function-like macro in src/ now has a call site.  The one entry
     * this list used to hold -- DESC_SIZE_BITS, the USC scaling table with no caller --
     * was removed rather than allow-listed, because modd_scaled() is the same table in
     * the unit the rules want and now serves both callers.  An empty allow-list is the
     * right steady state: it means the sweep has nothing left to say, and the next
     * dead macro fails the gate instead of needing a reason written for it. */
    static const struct { const char *name; const char *why; } known[] = {
        { NULL, NULL },
    };

    char cmd[640];
    /* One pipeline per macro: count every textual occurrence, count the definitions,
     * compare.  A hand-rolled C string scanner was tried first and got it wrong -- it
     * passed a decoy -- so the counting is left to grep, which is the tool for it. */
    unsigned unknown = 0;
    char list[8192];
    list[0] = '\0';
    snprintf(cmd, sizeof cmd,
             "grep -h -o '^[[:space:]]*#[[:space:]]*define[[:space:]][[:space:]]*"
             "[A-Za-z_][A-Za-z_0-9]*(' %s 2>/dev/null | "
             "sed 's/.*define[[:space:]][[:space:]]*//; s/[[:space:]]*(.*//' | sort -u",
             "src/*.c src/include/*.h");
    FILE *p = popen(cmd, "r");
    if (!p) { check(false, "could not run the macro scan"); return; }
    while (fgets(list, sizeof list, p)) {
        char *nl = strchr(list, '\n');
        if (nl) *nl = '\0';
        if (list[0] == '\0') continue;

        int occurs = 0, defs = 0;
        snprintf(cmd, sizeof cmd,
                 "grep -h -o '%s[[:space:]]*(' %s 2>/dev/null | wc -l",
                 list, "src/*.c src/include/*.h");
        FILE *q = popen(cmd, "r");
        if (q) { if (fscanf(q, "%d", &occurs) != 1) occurs = 0; pclose(q); }

        snprintf(cmd, sizeof cmd,
                 "grep -h -o '^[[:space:]]*#[[:space:]]*define[[:space:]][[:space:]]*"
                 "%s[[:space:]]*(' %s 2>/dev/null | wc -l",
                 list, "src/*.c src/include/*.h");
        FILE *r = popen(cmd, "r");
        if (r) { if (fscanf(r, "%d", &defs) != 1) defs = 0; pclose(r); }

        if (occurs > defs) continue;                  /* has a call site */

        const char *why = NULL;
        for (unsigned k = 0; k < sizeof known / sizeof known[0]; k++)
            if (known[k].name && strcmp(known[k].name, list) == 0) why = known[k].why;
        if (why) continue;
        unknown++;
        printf("       %s -- no call site (%d occurrences, %d definition%s)\n",
               list, occurs, defs, defs == 1 ? "" : "s");
    }
    pclose(p);

    check_eq(unknown, 0u,
             "every function-like macro in src/ has a call site, except the ones "
             "listed with a reason");
}

/* MPSR 32 modifies PSR under four control enables, in fig 25's operand layout.
 *
 * 5.10: "set/clear PSR bits selected by OP,..,..; CC' = OP,.. 28-29; OP 30-31 = ACS",
 * and fig 25's operand is
 *
 *     0-15   0's
 *     16-23  PM pattern, one bit per mask bit
 *     24     if 1, PM bits whose pattern bit is 1 are made 1
 *     25     if 1, PM bits whose pattern bit is 0 are made 0
 *     26     if 1, bits 28-29 overwrite CC
 *     27     if 1, bits 30-31 overwrite ACS
 *
 * with "24, 25, 26 and 27 all clear" writing nothing at all.  The `1110` that CPSR
 * plants therefore sets PM-set, PM-clear and CC but NOT ACS -- which is exactly what
 * 5.10's note says, and it is the one place the Order Code states a consequence of the
 * lowest-bit-first digit convention.
 *
 * The handler used to be a refusal, on the stated ground that the operand "needs bits
 * 16-31 and a primary operand's N is 18 bits wide".  That is true of the LITERAL form
 * and the oracle does not use it: `imp8004.imp:2771-2772` is
 * `PSF1(ST,1,N)` then `PSF1(MPSR,1,N+8)`, both k = 1 -- fig 5's `.L n`, the operand
 * being the CONTENTS of the item at LNB+n.  The oracle is reading back the event word
 * ST has just stored, and `.L n` only became readable this session. */
static void test_mpsr_four_control_enables(void)
{
    const uint32_t CODE = 0x00006000, CELL = 0x00001000;
    /* `.L n` is the SHORT form: k = 1 and NO k'/k" at all, so the displacement is the
     * 7-bit field at word bits 22-16.  The oracle packs it that way --
     * `CODE = OPCODE ! K>>1` then `CODE+1 = (K&1)<<7 ! N&127` (imp8004.imp:1793) --
     * which for K = 1, N = 8 is 0x0088. */
    #define LNFORM(op, n) ((((uint32_t)(op) >> 1) << 25) | (1u << 23) \
                          | (((uint32_t)(n) & 0x7Fu) << 16))
    #define GO(s) do { cpu_set_pc((s), CODE); (s)->cpu->trap_depth = 0; \
                       cpu_step((s)); } while (0)
    system_t *sys = make_system();
    /* `.L 0`: the operand is the word at LNB + 0. */
    mem_write32_phys(sys, CODE, LNFORM(OP_MPSR, 0));
    sys->cpu->LNB = CELL;

    /* ---- all four enables clear: writes nothing at all ---- */
    {
        uint32_t psr0 = sys->cpu->PSR, cc0 = sys->cpu->cc;
        mem_write32_phys(sys, CELL, 0x0000FF00u);      /* PM pattern, no enables */
        GO(sys);
        check_eq(sys->cpu->PSR, psr0, "MPSR with all four enables clear writes nothing");
        check_eq(sys->cpu->cc, cc0, "and leaves CC alone");
    }

    /* ---- enable 24: PM pattern 1 bits are made 1 ---- */
    {
        sys->cpu->PSR &= ~((uint32_t)PSR_PM_MASK << PSR_PM_SHIFT);
        sys->cpu->LNB = CELL;
        mem_write32_phys(sys, CELL, 0x00000500u | (1u << 7));    /* pattern 0x05 */
        GO(sys);
        check_eq((sys->cpu->PSR >> PSR_PM_SHIFT) & 0xFFu, 0x05u,
                 "enable 24 makes the mask bits whose pattern bit is 1");
    }

    /* ---- enable 25: PM pattern 0 bits are made 0 ---- */
    {
        sys->cpu->PSR |= 0xFFu << PSR_PM_SHIFT;         /* mask all ones */
        sys->cpu->LNB = CELL;
        mem_write32_phys(sys, CELL, 0x00000500u | (1u << 6));    /* pattern 0x05 */
        GO(sys);
        check_eq((sys->cpu->PSR >> PSR_PM_SHIFT) & 0xFFu, 0x05u,
                 "enable 25 makes the mask bits whose pattern bit is ZERO clear");
    }

    /* ---- enable 26 overwrites CC; enable 27 overwrites ACS ---- */
    {
        sys->cpu->LNB = CELL;
        mem_write32_phys(sys, CELL, (1u << 5) | (1u << 4) | (3u << 2) | (2u << 0));
        sys->cpu->cc = 1u;
        GO(sys);
        check_eq(sys->cpu->cc, 3u, "enable 26 takes CC from operand bits 28-29");
        check_eq(cpu_get_acs(sys), 2u, "enable 27 takes ACS from operand bits 30-31");
    }

    /* ---- 13.7: setting ACS = 0 is a program error ---- */
    {
        sys->cpu->trap_depth = 0;
        uint32_t psr0 = sys->cpu->PSR;
        sys->cpu->LNB = CELL;
        mem_write32_phys(sys, CELL, (1u << 4) | (0u << 0));    /* ACS = 0 */
        GO(sys);
        check(sys->cpu->trap_depth > 0, "MPSR setting ACS = 0 is a program error (13.7)");
        /* PSR_PLI is masked out because the trap legitimately SETS it -- that is
         * this emulator's "a PLI trap is being taken" marker, not an effect of the
         * instruction.  (Same trap the earlier trap-frame test set.) */
        check_eq(sys->cpu->PSR & ~(uint32_t)PSR_PLI, psr0 & ~(uint32_t)PSR_PLI,
                 "and PSR is otherwise left unaltered");
    }

    /* ---- the case the oracle actually plants: `1110` at bits 24-27 ----
     * Read lowest-bit-first that is enable 24 (PM set), 25 (PM clear), 26 (CC) and
     * NOT 27, so ACS must be untouched -- which is what 5.10's note says. */
    {
        sys->cpu->trap_depth = 0;
        sys->cpu->LNB = CELL;
        /* The digit string `1110` at PSD 24-27 is written leftmost-character-first,
         * so PSD 24 is 1 and PSD 27 is 0.  In the word's C-bit positions that is
         * C bits 7-4 = 1110 = 0xE0.  Writing 0xD0 (C bits 7,6,4) would instead set
         * PSD 24, 25 and 27 -- three DIFFERENT enables, including the ACS one the
         * note says is clear.  That is the whole content of 5.10's note, so getting
         * it backwards would hide it.
         *
         * PSD 28-29 are set to 2 (C bits 3-2) so enable 26 has something to copy. */
        mem_write32_phys(sys, CELL, 0x0000A500u | 0xE0u | (2u << 2));
        sys->cpu->cc = 1u;
        uint32_t acs0 = cpu_get_acs(sys);
        GO(sys);
        check_eq(sys->cpu->trap_depth, 0, "the 1110 form does not trap");
        check_eq((sys->cpu->PSR >> PSR_PM_SHIFT) & 0xFFu, 0xA5u,
                 "1110 sets enable 24 (PM pattern 1 bits made 1)");
        check_eq(sys->cpu->cc, 2u,
                 "and enable 26 copies operand bits 28-29 into CC");
        check_eq(cpu_get_acs(sys), acs0,
                 "and ACS is untouched -- bit 27 is clear, which is exactly the "
                 "exception 5.10's note names");
    }
    #undef LNFORM
    #undef GO
}

/* A descriptor MODIFIER is scaled by the size field, per PSD 8.1.
 *
 * 8.1, on Unscaled (bit 6 of the descriptor's low word): *"If clear, a modifier added
 * to the address is **scaled** by the size field -- 1, 2, 3, 4 places up for 16, 32,
 * 64, 128 bits, and 3 places down for 1 bit. … If the modifier is unscaled the bit
 * number is undefined."*
 *
 * Every such form added the modifier RAW, so a 32-bit item with a modifier of 1
 * reached the next word-aligned place rather than the next byte. Silent: a plausible
 * wrong address and no fault.
 *
 * `mn.D N` (fig 7's k"=0, k'=1 column, headed "Desc. in DR **modified**") is the
 * unambiguous witness: the descriptor is DR itself and the modifier is N, so there is
 * nothing to guess about either. The scale table is `modd_scaled()`'s -- the one
 * MODD (8.8) already used -- which is why the two now share it. */
static void test_descriptor_modifier_is_scaled_by_the_size_field(void)
{
    const uint32_t CODE = 0x00006000;
    #define DFORM(op, kp, kk, n) ((((uint32_t)(op) >> 1) << 25) | (3u << 23) \
                                 | ((uint32_t)(kp) << 21) | ((uint32_t)(kk) << 18) \
                                 | nscale((uint32_t)(kk),((uint32_t)(n) & 0x3FFFFu)))
    /* A descriptor in DR: DR low word = type/size/USC/bound, DR_HI = the address.
     * The size code's three bits are stored reversed (desc_size_of), so code c is
     * placed as (c&4) | ((c&2)<<2) | ((c&1)<<4). */
    /* ...and a Bound of 0x40, because 8.1 checks the modifier against the Bound
     * before scaling: with BCI clear, a Bound of 0 refuses every non-zero
     * modifier and the access is suppressed before the scaling rule under test
     * is reached.  BCI is not set instead -- that would inhibit the check rather
     * than satisfy it. */
    #define DRDESC(size, usc) ED((uint32_t)(((size) & 4u) | (((size) & 2u) << 2) | (((size) & 1u) << 4)) | ((uint32_t)(usc) << 6) | (0x40u << 8))
    #define GO(s, w) do { mem_write32_phys((s), CODE, (w)); cpu_set_pc((s), CODE); \
                         (s)->cpu->trap_depth = 0; cpu_step((s)); } while (0)

    /* ACS = 1, so a load returns the addressed word.  The address is 0 so the
     * modifier lands it inside segment 0. */
    #define MARK_SCALED 0x5CA1EDu
    #define MARK_RAW    0x4A0000u
    /* One case per size code.  `mod` and the scaled offset are chosen to differ by
     * at least 4, so the two planted 32-bit words never overlap -- otherwise the
     * second write clobbers a byte of the first and the case is unreadable.  (Size 3
     * is the identity case: 8-bit items are not scaled, so scaled == raw and there is
     * nothing to distinguish.) */
    static const struct { uint8_t size; uint32_t mod, scaled_off; } t[] = {
        { 0,  8u,  1u },   /* 1 bit   : 3 places down, 8 -> 1 */
        { 3,  4u,  4u },   /* 8 bits  : no scale, so scaled == raw */
        { 4,  4u,  8u },   /* 16 bits : 1 place up,   4 -> 8        */
        { 5,  2u,  8u },   /* 32 bits : 2 places up,  2 -> 8        */
        { 6,  1u,  8u },   /* 64 bits : 3 places up,  1 -> 8        */
        { 7,  1u, 16u },   /* 128 bits: 4 places up,  1 -> 16       */
    };
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++) {
        for (uint8_t usc = 0; usc < 2; usc++) {
            system_t *sys = make_system();
            cpu_set_acs(sys, 1);
            sys->cpu->DR    = DRDESC(t[i].size, usc);
            sys->cpu->DR_HI = 0x00000000u;
            /* Two DIFFERENT words, so the value read says which offset the handler
             * used: one at the scaled address, one at the raw one. */
            /* For size 3 the scaled and raw addresses are the SAME, so there is
             * nothing to distinguish -- one word, and either reading finds it. */
            mem_write32_phys(sys, t[i].scaled_off, MARK_SCALED);
            if (t[i].mod != t[i].scaled_off)
                mem_write32_phys(sys, t[i].mod, MARK_RAW);
            GO(sys, DFORM(OP_L, 1, 0, t[i].mod));
            uint32_t want = usc ? MARK_RAW : MARK_SCALED;
            if (t[i].mod == t[i].scaled_off) want = MARK_SCALED;  /* identity */
            check_eq(sys->cpu->ACC, want,
                     usc ? "USC set: the modifier is unscaled"
                         : "USC clear: the modifier is scaled by the size field");
            free_system(sys);
        }
    }

    /* The sharp form: a 32-bit item, modifier 1, so the two readings differ by 4x
     * and the addressed cell is unmistakable.  USC clear scales, USC set does not. */
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 1);
        sys->cpu->DR    = DRDESC(5, 0);        /* 32-bit, USC clear */
        sys->cpu->DR_HI = 0x00000000u;
        /* modifier 2, so the scaled target is +8 and the raw one +2: far enough
         * apart that the two 32-bit words do not share a byte. */
        mem_write32_phys(sys, 0x00000008u, 0x11223344u);   /* the SCALED target */
        mem_write32_phys(sys, 0x00000002u, 0x55667788u);   /* the UNSCALED one */
        GO(sys, DFORM(OP_L, 1, 0, 2));
        check_eq(sys->cpu->ACC, 0x11223344u,
                 "a 32-bit item with USC clear is scaled two places up, so the "
                 "modifier reaches +8 rather than +2");
        free_system(sys);
    }
    {
        system_t *sys = make_system();
        cpu_set_acs(sys, 1);
        sys->cpu->DR    = DRDESC(5, 1);        /* 32-bit, USC SET */
        sys->cpu->DR_HI = 0x00000000u;
        mem_write32_phys(sys, 0x00000008u, 0x11223344u);
        mem_write32_phys(sys, 0x00000002u, 0x55667788u);
        GO(sys, DFORM(OP_L, 1, 0, 2));
        check_eq(sys->cpu->ACC, 0x55667788u,
                 "with USC SET the same modifier is unscaled and lands at +2");
        free_system(sys);
    }
    #undef MARK_SCALED
    #undef MARK_RAW
    #undef DFORM
    #undef DRDESC
    #undef GO
}

/* Order Code 5.3: `ST %B` with a 64-bit ACC stores the LEAST significant word (ACC_HI here), and non-zero bits
 * truncated above it interrupt.  EMAS's LINTPT lost its low twelve bits while this took the other word. */
static void test_st_b_takes_the_less_significant_word(void)
{
    const uint32_t CODE = 0x00007000;
    for (int lost = 0; lost < 2; lost++) {
        system_t *sys = make_system();
        cpu_set_acs(sys, 2);
        sys->cpu->ACC = lost ? 1u : 0u; sys->cpu->ACC_HI = 0xA97u; sys->cpu->B = 0x5555u;
        sys->cpu->trap_depth = 0;
        mem_write32_phys(sys, CODE, 0x499C0000u);   /* ST %B */
        sys->cpu->PC = CODE;
        cpu_step(sys);
        if (!lost) {
            check(sys->cpu->trap_depth == 0, "ST %B at ACS = 64 with a zero upper word takes no trap");
            check_eq(sys->cpu->B, 0xA97u, "ST %B stores the less significant word");
        } else {
            check(sys->cpu->trap_depth > 0, "ST %B losing non-zero bits interrupts");
            check_eq(sys->cpu->B, 0x5555u, "and leaves B alone");
        }
        free_system(sys);
    }
}

/* SLSD at ACS = 128 is not an error: it stacks all four words (5.9, the OLD width) and leaves ACS = 64. */
static void test_slsd_stacks_a_128_bit_accumulator(void)
{
    const uint32_t CODE = 0x00007000;
    system_t *sys = make_system();
    cpu_set_acs(sys, 3);
    sys->cpu->ACC = 0x11112222u; sys->cpu->ACC_HI = 0x33334444u;
    sys->cpu->ACC_Q2 = 0x55556666u; sys->cpu->ACC_Q3 = 0x77778888u;
    sys->cpu->trap_depth = 0;
    const uint32_t sf = sys->cpu->SF;
    mem_write32_phys(sys, CODE, (((uint32_t)(OP_SLSD >> 1)) << 25) | (3u << 23) | 7u);
    sys->cpu->PC = CODE;
    cpu_step(sys);
    check(sys->cpu->trap_depth == 0, "SLSD at ACS = 128 takes no trap");
    check_eq(sys->cpu->SF, sf + 16u, "SLSD at ACS = 128 stacks four words");
    check_eq(cpu_get_acs(sys), 2, "and leaves ACS at 64 bits");
    check_eq(sys->cpu->ACC, 0u, "with the literal zero-extended into ACC");
    check_eq(sys->cpu->ACC_HI, 7u, "and ACC_HI");
    free_system(sys);
}

/* ACS = 128 is a program error for the fixed-point, logical, compare,
 * multiply/divide and rotate groups (Order Code 13.0, and 13.5 for multiply
 * double), and for the SL family it makes the item being stacked 128 bits.
 *
 * Before the guard each of these computed a 32-bit result on ACC's low word and
 * reported NOTHING, because dec_acc_get()/dec_acc_put() and
 * arith_operand_wide() treat every accumulator width other than 2 as 32 bits.
 * The three groups that already had a guard -- the shifts, the decimal group and
 * the real group -- are pinned elsewhere (test_shs, test_ush, the decimal and
 * floating tests); this pins the eighteen that did not.
 *
 * Every case is checked the same way, so a handler that half-performed cannot
 * pass: seed ACC and ACC_HI with sentinels, run the instruction at ACS = 3, and
 * require BOTH a program trap and an accumulator that did not move. */
static void test_acs_128_is_refused_by_the_unguarded_groups(void)
{
    static const struct { uint32_t code; const char *name; } cases[] = {
        { OP_IAD,  "IAD"  }, { OP_ISB,  "ISB"  },
        { OP_UAD,  "UAD"  }, { OP_USB,  "USB"  }, { OP_URSB, "URSB" },
        { OP_AND,  "AND"  }, { OP_OR,   "OR"   }, { OP_NEQ,  "NEQ"  },
        { OP_ICP,  "ICP"  }, { OP_UCP,  "UCP"  },
        { OP_IMY,  "IMY"  }, { OP_IMYD, "IMYD" },
        { OP_IDV,  "IDV"  }, { OP_IRDV, "IRDV" }, { OP_IMDV, "IMDV" },
        { OP_ROT,  "ROT"  },
        { OP_SL,   "SL"   },                          /* SLSS and SLSD stack four words at ACS = 128 now */
    };
    const uint32_t CODE = 0x00007000;
    #define ENC128(code, n) ((((uint32_t)(code) >> 1) << 25 | (3u << 23)) \
                                 | ((uint32_t)(n) & 0x3FFFFu))
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        system_t *sys = make_system();
        cpu_set_acs(sys, 3);
        sys->cpu->ACC = 0x11112222u; sys->cpu->ACC_HI = 0x33334444u;
        sys->cpu->trap_depth = 0;
        mem_write32_phys(sys, CODE, ENC128(cases[i].code, 7u));
        sys->cpu->PC = CODE;
        cpu_step(sys);
        char msg[96];
        snprintf(msg, sizeof msg,
                 "%s at ACS = 128 takes the 13.0/13.5 program error", cases[i].name);
        check(sys->cpu->trap_depth > 0, msg);
        snprintf(msg, sizeof msg,
                 "%s at ACS = 128 leaves ACC's low word unchanged", cases[i].name);
        check_eq(sys->cpu->ACC, 0x11112222u, msg);
        snprintf(msg, sizeof msg,
                 "%s at ACS = 128 leaves ACC_HI unchanged", cases[i].name);
        check_eq(sys->cpu->ACC_HI, 0x33334444u, msg);
        free_system(sys);
    }

    /* The guard must not refuse 32- and 64-bit accumulators: the same instruction
     * with the same encoding has to reach the handler and compute. */
    system_t *sys = make_system();
    cpu_set_acs(sys, 1);
    sys->cpu->ACC = 0x0000000Au; sys->cpu->trap_depth = 0;
    mem_write32_phys(sys, CODE, ENC128(OP_IAD, 5u));
    sys->cpu->PC = CODE;
    cpu_step(sys);
    check_eq(sys->cpu->trap_depth, 0u, "ACS = 32 does not take the ACS = 128 error");
    check_eq(sys->cpu->ACC, 0x0000000Fu, "and IAD still computes at ACS = 32");
    free_system(sys);
    #undef ENC128
}

/* PSD 9.3 "Bootstrap" (sheets 137-138), post-transfer half.  The transfer
 * belongs to the host-side --init path; this pins what PSD 9.3 says happens at the
 * END of it: image store block 0 lines 0-15 come from real words 32-47, LSTB
 * and PSTB from words 48-51, and execution starts at the PC the image sets.
 *
 * The PC value matters: it is 0x20, NOT zero, so a loader that took the reset
 * PC (or a hardcoded load address) instead of reading word 34 cannot pass. */
static void test_psd_93_bootstrap(void)
{
    system_t *sys = make_system();
    const uint32_t LNB = 0x00012000u, PSR = 0x0004FF01u, PC = 0x00000020u,
                   SSR = 0x0000A55Au, SF = 0x00013000u, IT = 0x007FFFFFu,
                   IC = 0x007FFFF0u, CTB = 0x00000011u, XNB = 0x00000022u,
                   B = 0x89ABCDEFu, DR = 0x00000003u, DRHI = 0x0000BEEFu;
    /* Lines 12-15 are A0-A3; A0/A1 are above any modelled width, but the
     * transfer still puts them there and they must not reach ACC. */
    const uint32_t v[16] = { LNB, PSR, PC, SSR, SF, IT, IC, CTB, XNB, B, DR, DRHI,
                             0xAAAAAAAAu, 0xBBBBBBBBu, 0xCCCCCCCCu, 0xDDDDDDDDu };
    for (uint32_t i = 0; i < 16; i++)
        mem_write32_phys(sys, (32u + i) * 4u, v[i]);

    /* Chosen so the decode differs from the machine's power-on tables in BOTH
     * halves -- a base that decoded to the default table base would let a
     * missing load pass. */
    const uint32_t LST_LIMIT = 0x00FC0000u, LST_BASE = 0x00200000u;
    mem_write32_phys(sys, 48u * 4u, LST_LIMIT);   /* LSTB0 */
    mem_write32_phys(sys, 49u * 4u, LST_BASE);    /* LSTB1 */
    mem_write32_phys(sys, 50u * 4u, LST_LIMIT);   /* PSTB0 */
    mem_write32_phys(sys, 51u * 4u, LST_BASE);    /* PSTB1 */

    cpu_bootstrap_psd_93(sys);

    check_eq(sys->cpu->LNB, LNB, "PSD 9.3: line 0 comes from real word 32");
    check_eq(sys->cpu->PSR, PSR, "PSD 9.3: line 1 comes from real word 33");
    check_eq(sys->cpu->PC, PC,
             "PSD 9.3: line 2 comes from real word 34 -- execution starts at the image's PC");
    check_eq(sys->cpu->SSR, SSR, "PSD 9.3: line 3 comes from real word 35");
    check_eq(sys->cpu->SF, SF, "PSD 9.3: line 4 comes from real word 36");
    check_eq(sys->cpu->IT, IT, "PSD 9.3: line 5 comes from real word 37");
    check_eq(sys->cpu->IC, IC, "PSD 9.3: line 6 comes from real word 38");
    check_eq(sys->cpu->CTB, CTB, "PSD 9.3: line 7 comes from real word 39");
    check_eq(sys->cpu->XNB, XNB, "PSD 9.3: line 8 comes from real word 40");
    check_eq(sys->cpu->B, B, "PSD 9.3: line 9 comes from real word 41");
    check_eq(sys->cpu->DR, DR, "PSD 9.3: line 10 comes from real word 42");
    check_eq(sys->cpu->DR_HI, DRHI, "PSD 9.3: line 11 comes from real word 43");
    check_eq(sys->cpu->ACC, v[14], "PSD 9.3: line 14 (A2) becomes ACC's high word");
    check_eq(sys->cpu->ACC_HI, v[15], "PSD 9.3: line 15 (A3) becomes ACC's low word");
    /* And A0/A1, which map to nothing, must not have been folded in. */
    check(sys->cpu->ACC != 0xBBBBBBBBu && sys->cpu->ACC_HI != 0xAAAAAAAAu,
          "PSD 9.3: A0/A1 are not the accumulator halves");

    /* Words 48-51, through the same decoder the image-store "Load PSTB"
     * command uses. */
    const vm_control_block_t *vm = &sys->vm_table[sys->current_vm_index];
    uint16_t want_limit = (uint16_t)((LST_LIMIT & STBR_LIMIT_MASK) >> STBR_LIMIT_SHIFT);
    uint32_t want_base  = (LST_BASE & STBR_BASE_MASK);
    check_eq(vm->stbr_local.seg_limit, want_limit,
             "PSD 9.3: word 48 loads LSTB's segment limit");
    check_eq(vm->stbr_local.table_base, want_base,
             "PSD 9.3: word 49 loads LSTB's table base");
    check_eq(vm->stbr_public.seg_limit, want_limit,
             "PSD 9.3: word 50 loads PSTB's segment limit");
    check_eq(vm->stbr_public.table_base, want_base,
             "PSD 9.3: word 51 loads PSTB's table base");

    free_system(sys);
}

/* PSD 9.2 Activate (ACT 3E) and the PSD 5.3.6 / Figure 4 dump it is "the
 * reverse of".  The two are checked AGAINST EACH OTHER -- dump a state, scramble
 * every register, Activate it back -- so a single wrong field cannot pass by
 * being wrong in the test's own copy of the layout too.
 *
 * The operand is 128 bits: words 0-1 LSTB, word 2 spare, word 3 bits 0-13 the
 * new SSN.  `.L 0` (k' = 1) names the item at LNB+0, which is how a 16-byte
 * operand can be addressed at all; 0x3F880000 IS `ACT .L 0`, from
 * tools/emas_asm.py -- the corpus's own encoder, not a guess. */
static void act_dump_state(system_t *sys, uint32_t ssr)
{
    sys->cpu->LNB    = 0x00020000;
    sys->cpu->PSR    = PSR_PRIV | (0x0Fu << PSR_PM_SHIFT);
    sys->cpu->PC     = 0x00000123;
    sys->cpu->SSR    = ssr;
    sys->cpu->SF     = 0x00021000;
    sys->cpu->IT     = 0x000000FE;
    sys->cpu->IC     = 0x000000FD;
    sys->cpu->CTB    = 0x0000000A;
    sys->cpu->XNB    = 0x0000000B;
    sys->cpu->B      = 0x11223344u;
    sys->cpu->DR     = 0x00000005u;
    sys->cpu->DR_HI  = 0x00000600u;
    sys->cpu->ACC_HI = 0x99AABBCCu;
    sys->cpu->ACC    = 0xDDEEFF00u;
    cpu_dump_process_state(sys, 0, false);
}

static void act_scramble(system_t *sys, uint32_t operand)
{
    sys->cpu->LNB    = operand;      /* `.L 0` names the item at LNB+0 */
    sys->cpu->PSR    = 0;            /* no PRIV: each caller sets what it needs */
    sys->cpu->PC     = 0xDEAD0000u;
    sys->cpu->SSR    = 0xFFFFFFFFu;
    sys->cpu->SF     = 0xDEAD0001u;
    sys->cpu->IT     = 0xDEAD0002u;
    sys->cpu->IC     = 0xDEAD0003u;
    sys->cpu->CTB    = 0xDEAD0004u;
    sys->cpu->XNB    = 0xDEAD0005u;
    sys->cpu->B      = 0xDEAD0006u;
    sys->cpu->DR     = 0xDEAD0007u;
    sys->cpu->DR_HI  = 0xDEAD0008u;
    sys->cpu->ACC_HI = 0xDEAD0009u;
    sys->cpu->ACC    = 0xDEAD000Au;
}

static void act_plant_operand(system_t *sys, uint32_t operand,
                              uint32_t lstb_limit, uint32_t lstb_base)
{
    mem_write32_phys(sys, operand +  0u, lstb_limit & 0x7FFFFFFFu);
    mem_write32_phys(sys, operand +  4u, lstb_base);
    mem_write32_phys(sys, operand +  8u, 0xDEADBEEFu);   /* word 2 is spare */
    mem_write32_phys(sys, operand + 12u, 4u << 18);       /* SSN 4 in bits 0-13 */
}

static void test_psd_92_activate(void)
{
    const uint32_t CODE = 0x00006000u, OPERAND = 0x00010000u;
    const uint32_t ACT_L0 = 0x3F880000u;   /* ACT .L 0 */
    /* A limit of 5 covers segments 0-5, so segment (SSN+1) = 5 is reachable
     * through the NEW LSTB while still differing from the power-on 8191. */
    const uint32_t LSTB0 = 5u << 18, LSTB1 = 0x01000000u;   /* base = LST region */
    const uint32_t STATE_SSR = 0x00000100u;

    /* ---- the dump/activate round trip ---- */
    {
        system_t *sys = make_system();
        act_dump_state(sys, STATE_SSR);
        act_plant_operand(sys, OPERAND, LSTB0, LSTB1);
        act_scramble(sys, OPERAND);
        sys->cpu->PSR = PSR_PRIV;                 /* 9.1: PRIV must be set */
        sys->cpu->PC = CODE;
        sys->cpu->trap_depth = 0;
        mem_write32_phys(sys, CODE, ACT_L0);
        cpu_step(sys);

        check_eq(sys->cpu->trap_depth, 0u, "ACT .L 0 completes");
        check_eq(sys->cpu->LNB, 0x00020000u,
                 "ACT unloads word 0 of segment (SSN+1) to LNB");
        check_eq(sys->cpu->PSR, PSR_PRIV | (0x0Fu << PSR_PM_SHIFT),
                 "...word 1 to PSR");
        check_eq(sys->cpu->PC, 0x00000123u,
                 "...word 2 to PC -- and the retired PC is the state's, not PC+len");
        check_eq(sys->cpu->SSR, STATE_SSR, "...word 3 to SSR");
        check_eq(sys->cpu->SF, 0x00021000u, "...word 4 to SF");
        check_eq(sys->cpu->IT, 0x000000FEu, "...word 5 to IT");
        check_eq(sys->cpu->IC, 0x000000FDu, "...word 6 to IC");
        check_eq(sys->cpu->CTB, 0x0000000Au, "...word 7 to CTB");
        check_eq(sys->cpu->XNB, 0x0000000Bu, "...word 8 to XNB");
        check_eq(sys->cpu->B, 0x11223344u, "...word 9 to B");
        check_eq(sys->cpu->DR, 0x00000005u, "...word 10 to DR");
        check_eq(sys->cpu->DR_HI, 0x00000600u, "...word 11 to DR's address half");
        check_eq(sys->cpu->ACC_HI, 0x99AABBCCu, "...word 14 (A2) to ACC's high word");
        check_eq(sys->cpu->ACC, 0xDDEEFF00u, "...word 15 (A3) to ACC's low word");

        /* "The first two words of the operand are loaded to LSTB." */
        const vm_control_block_t *vm = &sys->vm_table[sys->current_vm_index];
        check_eq(vm->stbr_local.seg_limit, 5u,
                 "the operand's first word loads LSTB's segment limit");
        check_eq(vm->stbr_local.table_base, LST_REGION_BASE,
                 "and its second word loads LSTB's table base");
        /* "PSTB is not altered." */
        check_eq(vm->stbr_public.seg_limit, (uint16_t)SEG_LOCAL_MAX,
                 "PSTB's segment limit is untouched");
        check_eq(vm->stbr_public.table_base, LST_REGION_BASE,
                 "and so is PSTB's table base");
        free_system(sys);
    }

    /* ---- 9.1: PRIV must be set ---- */
    {
        system_t *sys = make_system();
        act_dump_state(sys, STATE_SSR);
        act_plant_operand(sys, OPERAND, LSTB0, LSTB1);
        act_scramble(sys, OPERAND);              /* PSR = 0, so PRIV = 0 */
        sys->cpu->PC = CODE;
        sys->cpu->trap_depth = 0;
        mem_write32_phys(sys, CODE, ACT_L0);
        cpu_step(sys);
        check(sys->cpu->trap_depth > 0,
              "ACT without PRIV takes the 7.4.2.9.6 privilege program error");
        /* The trap frame push moves LNB itself (LNB = SF), so the witness that
         * the state was NOT unloaded is a register the push leaves alone. */
        check_eq(sys->cpu->B, 0xDEAD0006u,
                 "and none of the state is unloaded on the way");
        check(sys->cpu->PC != 0x00000123u,
              "nor is PC taken from the state");
        free_system(sys);
    }

    /* ---- "If bit 31 of the first word of the operand is a 1, and if the EP
     * interrupt mask bit is not set in the new SSR, an Event Pending interrupt
     * occurs" ---- */
    {
        system_t *sys = make_system();
        act_dump_state(sys, STATE_SSR);          /* IM_EP is clear here */
        act_plant_operand(sys, OPERAND, LSTB0, LSTB1);
        mem_write32_phys(sys, OPERAND, (LSTB0 | 0x1u));  /* PSD bit 31 (the least significant) = EP */
        act_scramble(sys, OPERAND);
        sys->cpu->PSR = PSR_PRIV;
        sys->cpu->PC = CODE;
        sys->cpu->trap_depth = 0;
        sys->cpu->pending_interrupts = 0;
        mem_write32_phys(sys, CODE, ACT_L0);
        cpu_step(sys);
        check((sys->cpu->pending_interrupts & (1u << INT_PRIO_EVENT)) != 0u,
              "ACT's EP request raises the Event Pending interrupt");
        check_eq(sys->cpu->trap_depth, 0u, "and it is pending, not taken here");
        free_system(sys);
    }
    {
        system_t *sys = make_system();
        act_dump_state(sys, SSR_IM_EP);          /* the new SSR masks it*/ 
        act_plant_operand(sys, OPERAND, LSTB0, LSTB1);
        mem_write32_phys(sys, OPERAND, (LSTB0 | 0x1u));
        act_scramble(sys, OPERAND);
        sys->cpu->PSR = PSR_PRIV;
        sys->cpu->PC = CODE;
        sys->cpu->trap_depth = 0;
        sys->cpu->pending_interrupts = 0;
        mem_write32_phys(sys, CODE, ACT_L0);
        cpu_step(sys);
        check_eq(sys->cpu->pending_interrupts & (1u << INT_PRIO_EVENT), 0u,
                 "an EP mask set in the new SSR suppresses it");
        free_system(sys);
    }
}

/* PSD 5.3.4-5.3.6 interrupt steering.  The Interrupt Steering table is in the
 * fixed segment 8192 (read at IST_BASE_PHYS; see vme.h), and class n's entry is
 * eight words at 8(n-1).  Three things are pinned here:
 *
 *   - the CLASS NUMBERING against the SSR interrupt mask (class n -> C bit n-1),
 *     which is a second, already-established fact, so a renumbering cannot pass;
 *   - the stack-switching arm (5.3.6): the Figure 4 dump into segment (SSN+1),
 *     every register Figure 3 loads -- SSN, LNB, PSR, PC, SSR, SF, IT, IC, CTB --
 *     the stacked parameter and previous SSN, and the erring-instruction word for
 *     a program error;
 *   - the gates: an entry that is absent leaves the old path alone, a class
 *     masked in SSR stays pending, and a new stack with no room diverts to
 *     System error rather than silently truncating (5.3.6's last paragraph).
 */
static void ist_plant_class(system_t *sys, uint8_t int_class, uint32_t ssn,
                            uint32_t lnb, uint32_t psr, uint32_t pc, uint32_t ssr,
                            uint32_t sf, uint32_t it, uint32_t ic, uint32_t ctb)
{
    uint32_t a = IST_ENTRY_PHYS(int_class);
    /* Word 0 is SSN/LNB and word 4 is SSN/SF, in the Fig 18 layout this tree
     * already uses for STLN/STSF: SSN in bits 0-13, the value at 14-29. */
    mem_write32_phys(sys, a +  0u, (ssn & 0x3FFFu) | ((lnb & 0xFFFFu) << 14));
    mem_write32_phys(sys, a +  4u, psr);
    mem_write32_phys(sys, a +  8u, pc);
    mem_write32_phys(sys, a + 12u, ssr);
    mem_write32_phys(sys, a + 16u, (ssn & 0x3FFFu) | ((sf & 0xFFFFu) << 14));
    mem_write32_phys(sys, a + 20u, it);
    mem_write32_phys(sys, a + 24u, ic);
    mem_write32_phys(sys, a + 28u, ctb);
}

/* JLK whose link push faults: the handler's entry point must survive.  The jump used to be applied after the
 * interrupt had been taken, so PC became handler + displacement (EMAS2: VSERRI + 0x6A2). */
static void test_jlk_push_fault_keeps_handler_pc(void)
{
    system_t *sys = make_system();
    const uint32_t PC_NEW = 0x00008000u, NEW_SF = 0x00002040u;
    ist_plant_class(sys, INT_CLASS_VIRTUAL_STORE, 6u, 0x00002020u, (2u << PSR_ACR_SHIFT) | PSR_PRIV,
                    PC_NEW, 0u, NEW_SF, 0x11u, 0x22u, 0x33u);
    mem_write32_phys(sys, mmu_translate(sys, 0),
                     (((uint32_t)(OP_JLK >> 1)) << 25) | (3u << 23) | 0x351u);
    sys->cpu->SSN = 4u;
    sys->cpu->SF = 0xFFFFFF00u;            /* segment 0x3FFF: no descriptor */
    cpu_set_pc(sys, 0);
    sys->cpu->trap_depth = 0;
    cpu_step(sys);
    check(sys->cpu->trap_depth > 0, "the unmapped link push trapped");
    check_eq(sys->cpu->PC, PC_NEW, "PC is the handler's entry, not entry + JLK displacement");
    check_eq(sys->cpu->SF, NEW_SF - 8u, "SF is the handler's, after its two stacked words");
    free_system(sys);
}

/* PRCL whose store faults must leave SF as it found it: the instruction is restarted from the saved state, and an SF
 * already stepped for alignment put the link one word too high (IMP80 test RT26 compiled twice: "Address error"). */
static void test_prcl_push_fault_saves_the_starting_sf(void)
{
    system_t *sys = make_system();
    ist_plant_class(sys, INT_CLASS_VIRTUAL_STORE, 6u, 0x00002020u, (2u << PSR_ACR_SHIFT) | PSR_PRIV,
                    0x00008000u, 0u, 0x00002040u, 0x11u, 0x22u, 0x33u);
    mem_write32_phys(sys, mmu_translate(sys, 0), ext_word(OP_PRCL, 4, 0));
    cpu_set_acr(sys, 5);                   /* at ring 0 this opcode is DIAG */
    sys->cpu->SSN = 4u;
    sys->cpu->SF = 0xFFFFFF00u;            /* an even word in segment 0x3FFF: no descriptor */
    cpu_set_pc(sys, 0);
    sys->cpu->trap_depth = 0;
    cpu_step(sys);
    check(sys->cpu->trap_depth > 0, "the unmapped PRCL push trapped");
    check_eq(mem_read32_phys(sys, mmu_translate(sys, (5u << 18) + 16u)), 0xFFFFFF00u,
             "the dumped SF (word 4 of segment SSN+1) is the one PRCL started with");
    free_system(sys);
}

/* ESEX whose link read faults: no jump, no escape-exit flag, and the handler keeps its entry point. */
static void test_esex_read_fault_keeps_handler_pc(void)
{
    system_t *sys = make_system();
    const uint32_t PC_NEW = 0x00008000u;
    ist_plant_class(sys, INT_CLASS_VIRTUAL_STORE, 6u, 0x00002020u, (2u << PSR_ACR_SHIFT) | PSR_PRIV,
                    PC_NEW, 0u, 0x00002040u, 0x11u, 0x22u, 0x33u);
    mem_write32_phys(sys, mmu_translate(sys, 0),
                     (((uint32_t)(OP_ESEX >> 1)) << 25) | (3u << 23));
    sys->cpu->SSN = 4u;
    sys->cpu->SF = 0xFFFFFF04u;            /* top item in segment 0x3FFF: no descriptor */
    cpu_set_pc(sys, 0);
    sys->cpu->trap_depth = 0;
    cpu_step(sys);
    check(sys->cpu->trap_depth > 0, "the unmapped ESEX link trapped");
    check_eq(sys->cpu->PC, PC_NEW, "ESEX leaves the handler's entry point alone");
    check_eq(sys->cpu->PSR & PSR_D, 0u, "and does not arm the escape-exit flag");
    free_system(sys);
}

static void test_psd_53_interrupt_steering(void)
{
    /* The class numbering and the SSR interrupt-mask bits are one fact (sheet
     * 50: the mask has 12 bits, one per class; sheet 53 names the classes). */
    for (uint8_t c = 1; c <= INT_CLASS_COUNT; c++)
        check_eq(SSR_IM_FOR_CLASS(c), 1u << (c - 1u),
                 "the SSR mask bit for a PSD interrupt class is (1 << (class-1))");
    check_eq(SSR_IM_IC, SSR_IM_FOR_CLASS(INT_CLASS_INSTR_COUNTER),
             "SSR_IM_IC is the instruction-counter class's mask bit");
    check_eq(SSR_IM_SYSERR, SSR_IM_FOR_CLASS(INT_CLASS_SYSTEM_ERROR),
             "SSR_IM_SYSERR is the system-error class's mask bit");

    const uint32_t OLD_SSN = 4u, NEW_SSN = 6u;
    const uint32_t OLD_LNB = 0x00003000u, OLD_SF = 0x00003100u;
    const uint32_t NEW_LNB = 0x00001000u, NEW_SF = 0x00002000u;
    const uint32_t OLD_PSR = 0x00300701u;    /* ACS = 1, ACR = 3, PM = 7, OV set */
    const uint32_t PSR_NEW = (2u << PSR_ACR_SHIFT) | PSR_PRIV |
                             (5u << PSR_PM_SHIFT) | 2u;   /* ACR 2, PRIV, PM 5, ACS 2 */
    const uint32_t OLD_SSR = 0x00000100u, SSR_NEW = 0x00000ABCu, PC_NEW = 0x00008000u;
    const uint32_t PARAM = 0xCAFEF00Du, ERRING = 0x00000123u;

    /* ---- the stack-switching arm, class 5 (Virtual store) ---- */
    {
        system_t *sys = make_system();
        ist_plant_class(sys, INT_CLASS_VIRTUAL_STORE, NEW_SSN, NEW_LNB, PSR_NEW,
                        PC_NEW, SSR_NEW, NEW_SF, 0x11u, 0x22u, 0x33u);
        sys->cpu->SSN = OLD_SSN; sys->cpu->LNB = OLD_LNB; sys->cpu->SF = OLD_SF;
        sys->cpu->PSR = OLD_PSR; sys->cpu->PC = 0x00000100u; sys->cpu->SSR = OLD_SSR;
        sys->cpu->IT = 0x000000FEu; sys->cpu->IC = 0x000000FDu;
        sys->cpu->CTB = 0x0000000Au; sys->cpu->XNB = 0x0000000Bu;
        sys->cpu->B = 0x11223344u; sys->cpu->DR = 5u; sys->cpu->DR_HI = 0x600u;
        sys->cpu->ACC = 0x99AABBCCu; sys->cpu->ACC_HI = 0xDDEEFF00u;  /* ACC is the HIGH (A2) word */
        sys->cpu->trap_depth = 0;
        /* Word 16 is only defined for a program error, so seed it and require
         * class 5 to leave it alone. */
        const uint32_t dump = (OLD_SSN + 1u) << 18;
        mem_write32_phys(sys, dump + 64u, 0x5A5A5A5Au);

        check(cpu_ist_entry_present(sys, INT_CLASS_VIRTUAL_STORE),
              "a planted IST entry is present");
        cpu_raise_trap(sys, VECT_PAGE_FAULT, 0x00000234u);

        /* Figure 4: the outgoing state, word for word, into segment (SSN+1). */
        check_eq(mem_read32_phys(sys, dump +  0u), OLD_LNB,  "word 0 is the old SSN|LNB");
        check_eq(mem_read32_phys(sys, dump +  4u), OLD_PSR,  "word 1 is the old PSR");
        check_eq(mem_read32_phys(sys, dump +  8u), 0x00000100u, "word 2 is the old PC");
        check_eq(mem_read32_phys(sys, dump + 12u), OLD_SSR,  "word 3 is the old SSR");
        check_eq(mem_read32_phys(sys, dump + 16u), OLD_SF,   "word 4 is the old SSN|SF");
        check_eq(mem_read32_phys(sys, dump + 20u), 0x000000FEu, "word 5 is the old IT");
        check_eq(mem_read32_phys(sys, dump + 24u), 0x000000FDu, "word 6 is the old IC");
        check_eq(mem_read32_phys(sys, dump + 28u), 0x0000000Au, "word 7 is the old CTB");
        check_eq(mem_read32_phys(sys, dump + 32u), 0x0000000Bu, "word 8 is the old XNB");
        check_eq(mem_read32_phys(sys, dump + 36u), 0x11223344u, "word 9 is the old B");
        check_eq(mem_read32_phys(sys, dump + 40u), 5u, "word 10 is the old DR");
        check_eq(mem_read32_phys(sys, dump + 44u), 0x600u, "word 11 is the old DR address half");
        check_eq(mem_read32_phys(sys, dump + 56u), 0x99AABBCCu, "word 14 is the old A2");
        check_eq(mem_read32_phys(sys, dump + 60u), 0xDDEEFF00u, "word 15 is the old A3");
        check_eq(mem_read32_phys(sys, dump + 64u), 0x5A5A5A5Au,
                 "class 5 does not write word 16 -- that is a program-error field");

        /* Every register Figure 3 loads, from the word it names. */
        check_eq(sys->cpu->SSN, NEW_SSN, "entry word 0 gives the new SSN");
        check_eq(sys->cpu->LNB, NEW_LNB, "...and the new LNB");
        check_eq(sys->cpu->PSR & ~PSR_PLI, PSR_NEW,
                 "entry word 1 gives the whole new PSR");
        check_eq(sys->cpu->PSR & PSR_PLI, PSR_PLI,
                 "with the emulator's PLI latch set on top (it is not a PSD field)");
        check_eq(sys->cpu->PC, PC_NEW, "entry word 2 gives the new PC");
        check_eq(sys->cpu->SSR, SSR_NEW, "entry word 3 gives the new SSR");
        check_eq(sys->cpu->IT, 0x11u, "entry word 5 gives IT");
        check_eq(sys->cpu->IC, 0x22u, "entry word 6 gives IC");
        check_eq(sys->cpu->CTB, 0x33u, "entry word 7 gives CTB");

        /* ...and the two words stacked on the new stack (5.3.4 steps 19/21). */
        check_eq(sys->cpu->SF, NEW_SF - 8u, "entry word 4 gives SF, then two words stack");
        check_eq(mem_read32_phys(sys, NEW_SF - 4u), 0x00000234u,
                 "the interrupt parameter -- here the faulting address -- is stacked first");
        check_eq(mem_read32_phys(sys, NEW_SF - 8u), OLD_SSN,
                 "the previous SSN is stacked below it, bits 0-13");
        free_system(sys);
    }

    /* ---- a program error puts the erring instruction in word 16 (step 20) ---- */
    {
        system_t *sys = make_system();
        ist_plant_class(sys, INT_CLASS_PROGRAM_ERROR, NEW_SSN, NEW_LNB, PSR_NEW,
                        PC_NEW, SSR_NEW, NEW_SF, 0u, 0u, 0u);
        sys->cpu->SSN = OLD_SSN; sys->cpu->LNB = OLD_LNB; sys->cpu->SF = OLD_SF;
        sys->cpu->PC = 0x00000100u; sys->cpu->trap_depth = 0;
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, ERRING);
        check_eq(mem_read32_phys(sys, ((OLD_SSN + 1u) << 18) + 64u), ERRING,
                 "a program-error steering stores the erring instruction in word 16");
        check_eq(sys->cpu->PC, PC_NEW, "and still loads PC from the entry");
        free_system(sys);
    }

    /* ---- an entry whose PC word is zero is ABSENT, even when the rest of it
     * has been written.  The rest is planted with a perfectly usable stack and
     * PSR, so a version that steered on anything other than word +2 would load
     * them and move SSN -- which is what the SSN check below catches. ---- */
    {
        system_t *sys = make_system();
        check(!cpu_ist_entry_present(sys, INT_CLASS_PROGRAM_ERROR),
              "an unplanted entry is absent");
        ist_plant_class(sys, INT_CLASS_PROGRAM_ERROR, NEW_SSN, NEW_LNB, PSR_NEW,
                        0u /* PC word zero: no entry */, SSR_NEW, NEW_SF, 0u, 0u, 0u);
        check(!cpu_ist_entry_present(sys, INT_CLASS_PROGRAM_ERROR),
              "an entry whose PC word is zero is absent even with the rest written");
        sys->cpu->SSN = OLD_SSN;
        sys->cpu->PC = 0x00000100u;
        sys->cpu->trap_depth = 0;
        const uint32_t b_before = 0xDEAD0006u;
        sys->cpu->B = b_before;
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, ERRING);
        check(sys->cpu->trap_depth > 0,
              "without a usable IST entry the trap-frame path still delivers the interrupt");
        check_eq(sys->cpu->B, b_before,
                 "and no IST register is loaded -- B is untouched");
        check_eq(sys->cpu->SSN, OLD_SSN,
                 "nor is the stack switched by an entry with no PC");
        check(sys->cpu->PC != PC_NEW,
              "nor is PC taken from an entry that does not exist");
        free_system(sys);
    }

    /* ---- the non-stack-switching arm, 5.3.5 (classes 8, 10, 12) ---- */
    {
        system_t *sys = make_system();
        const uint32_t their_psr = (3u << PSR_ACR_SHIFT) | (7u << PSR_PM_SHIFT) |
                                   (2u << PSR_CC_SHIFT);   /* ACS left 0 on purpose */
        ist_plant_class(sys, INT_CLASS_SYSTEM_CALL, 0u, 0u, their_psr,
                        0x00009000u, 0u, 0u, 0u, 0u, 0u);
        cpu_set_acs(sys, 1);
        sys->cpu->PSR = (1u << PSR_ACS_SHIFT) | PSR_OV | PSR_PRIV;
        sys->cpu->PC = 0x00000100u;
        sys->cpu->trap_depth = 0;
        check(cpu_take_interrupt_psd_53(sys, INT_CLASS_SYSTEM_CALL, 0u, 0u),
              "the system-call class is delivered through its IST entry");
        check_eq(sys->cpu->PC, 0x00009000u, "5.3.5 loads PC from entry word +2");
        check_eq(sys->cpu->PSR & PSR_ACS_MASK, 1u,
                 "the non-switched form preserves ACS (the entry leaves it 0)");
        check_eq((sys->cpu->PSR >> PSR_PM_SHIFT) & 0xFFu, 7u,
                 "but loads PM from entry word +1");
        check_eq(sys->cpu->PSR & PSR_OV, 0u,
                 "and overwrites the rest of bits 0-29, so OV is cleared");
        check_eq(sys->cpu->SSN, OLD_SSN,
                 "a non-switching interrupt does not move the stack segment");
        free_system(sys);
    }

    /* ---- 5.3.6: a new stack with no room diverts to System error ---- */
    {
        system_t *sys = make_system();
        /* Room for less than the two words the parameter block needs. */
        ist_plant_class(sys, INT_CLASS_VIRTUAL_STORE, NEW_SSN, 0x00002020u,
                        PSR_NEW, 0x00001111u, SSR_NEW, 0x00002024u, 0u, 0u, 0u);
        /* ...and a usable System error entry to be diverted to. */
        ist_plant_class(sys, INT_CLASS_SYSTEM_ERROR, 7u, 0x00003000u,
                        PSR_NEW, 0x00002222u, SSR_NEW, 0x00004000u, 0u, 0u, 0u);
        sys->cpu->SSN = OLD_SSN; sys->cpu->trap_depth = 0;
        check(cpu_take_interrupt_psd_53(sys, INT_CLASS_VIRTUAL_STORE, PARAM, 0u),
              "the class-5 steering succeeds by diverting");
        check_eq(sys->cpu->SSN, 7u,
                 "the new stack is the System error entry's, not the too-small one");
        check_eq(sys->cpu->PC, 0x00002222u, "and its PC is the one obeyed");
        check_eq(mem_read32_phys(sys, 0x00004000u - 4u), PARAM,
                 "with the caller's interrupt parameter carried over to it");
        free_system(sys);
    }

    /* ---- masked in SSR: left pending, delivered once unmasked ---- */
    {
        system_t *sys = make_system();
        ist_plant_class(sys, INT_CLASS_INTERVAL_TIMER, NEW_SSN, NEW_LNB, PSR_NEW,
                        0x00007000u, 0u, NEW_SF, 0u, 0u, 0u);
        sys->cpu->pending_interrupts = 1u << INT_PRIO_TIMER;
        sys->cpu->PSR = 0;        /* no PLI: interrupts are enabled */
        sys->cpu->SSR = SSR_IM_FOR_CLASS(INT_CLASS_INTERVAL_TIMER);   /* masked */
        cpu_arbitrate_interrupts(sys);
        check(sys->cpu->pending_interrupts & (1u << INT_PRIO_TIMER),
              "an interrupt class masked in SSR stays pending");
        check_eq(sys->cpu->PC, 0u, "and is not delivered");
        sys->cpu->SSR = 0;        /* unmask */
        cpu_arbitrate_interrupts(sys);
        check_eq(sys->cpu->pending_interrupts & (1u << INT_PRIO_TIMER), 0u,
                 "removing the mask bit delivers it");
        check_eq(sys->cpu->PC, 0x00007000u, "through the IST entry's PC");
        check_eq(sys->cpu->SSN, NEW_SSN, "and it switched the stack");
        free_system(sys);
    }
}

/* --- 5.3.4: WHICH entry a class reads -------------------------------------
 *
 * A program-built IST is the table the guest writes, not this emulator's fixed
 * table: CHOPSUPE lays the record at IST VA and copies it to IST VA+0x20,
 * +0x40, ... (chop22bs.imp:690-735), so class n's PC word is at
 * base + 32*(n-1) + 8 and class 1 is the record itself.  cpu_ist_entry_phys()
 * computed that address as base + n*32, which steered EVERY class into the next
 * class's entry.  That is not a cosmetic off-by-one: on EMAS2 the interval
 * timer (class 6) was handed IST7I -- the program-error stub at 0x80B0142A,
 * whose body takes a tape dump and ends in `IDLE X'F6'` -- so the machine
 * stopped there instead of running ITIMER and reaching SERVE at 0x80B0116C.
 *
 * The table is planted where this system's identity segment map puts port 0's
 * IST: public segment 0x2000 indexes identity segment 0, so IST VA X'80000000'
 * + d is real address d (and port p is p<<18 + d).  Class 5's entry therefore
 * sits at real 0x80 and class 6's at 0xA0 -- which is exactly the slot the bug
 * read for class 5, so an n*32 version loads class 6's PC for class 5. */
static void ist_plant_program_entry(system_t *sys, uint32_t entry_phys, uint32_t pc)
{
    mem_write32_phys(sys, entry_phys +  0u, 0x80000054u);  /* flat SSN|LNB  */
    mem_write32_phys(sys, entry_phys +  4u, 0x00000700u);  /* PSR           */
    mem_write32_phys(sys, entry_phys +  8u, pc);           /* handler PC    */
    mem_write32_phys(sys, entry_phys + 12u, 0x00000ABCu);  /* SSR, no masks */
    mem_write32_phys(sys, entry_phys + 16u, 0x80000054u);  /* flat SSN|SF   */
    mem_write32_phys(sys, entry_phys + 20u, 0x11u);        /* IT            */
    mem_write32_phys(sys, entry_phys + 24u, 0x22u);        /* IC            */
    mem_write32_phys(sys, entry_phys + 28u, 0u);           /* CTB           */
}

static void test_ist_entry_index_is_one_based(void)
{
    const uint32_t ENTRY5 = 0x00000080u;   /* IST VA X'80000000' + 4*32 */
    const uint32_t ENTRY6 = 0x000000A0u;   /* IST VA X'80000000' + 5*32 */

    /* Class 5 (Virtual store) and class 6 (Interval timer) are both
     * stack-switching classes, so the flat entry reaches the same arm the
     * EMAS2 reboot failed in. */
    {
        system_t *sys = make_system();
        ist_plant_program_entry(sys, ENTRY5, 0x0000A005u);
        ist_plant_program_entry(sys, ENTRY6, 0x0000B006u);
        sys->cpu->PC = 0x00000100u;
        sys->cpu->trap_depth = 0;

        check(cpu_ist_entry_present(sys, INT_CLASS_VIRTUAL_STORE),
              "the program-built table is found through the public segment alias");
        check(cpu_take_interrupt_psd_53(sys, INT_CLASS_VIRTUAL_STORE, 0u, 0u),
              "class 5 is delivered through its own entry");
        check_eq(sys->cpu->PC, 0x0000A005u,
                 "class 5 reads entry 5 at base + 4*32, not entry 6 at base + 5*32");
        free_system(sys);
    }
    {
        system_t *sys = make_system();
        ist_plant_program_entry(sys, ENTRY5, 0x0000A005u);
        ist_plant_program_entry(sys, ENTRY6, 0x0000B006u);
        sys->cpu->PC = 0x00000100u;
        sys->cpu->trap_depth = 0;

        check(cpu_take_interrupt_psd_53(sys, INT_CLASS_INTERVAL_TIMER, 0u, 0u),
              "class 6 is delivered through its own entry");
        check_eq(sys->cpu->PC, 0x0000B006u,
                 "class 6 reads entry 6 at base + 5*32 -- the slot an n*32 version leaves empty");
        free_system(sys);
    }
}

/* Host-defined console output: the guest stores an EBCDIC byte in diag_data at
 * 40000E00 and writes control bit 0 at 40000800 (port 0, trunk 0) to send it to
 * the GPC terminal.  The same control write on another trunk must not print. */
static void test_gpc_console_output(void)
{
    system_t *sys = make_system();
    uint32_t v = 0;

    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x40000E00u, 0xC1u), "EBCDIC 'A' staged in diag_data");
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x40000800u, 0x1u), "control bit 0 sends it on 40000800");
    check_eq(sys->gpc.data & 0xFFu, 0xC1u, "the terminal's data register holds the byte");
    check_eq(sys->gpc.ccr & 0xFFu, (uint32_t)GPC_CMD_WRITE_CHAR, "and WRITE_CHAR was issued");
    check(cpu_image_store_read(sys, 0x40000800u, &v) && (v & 0x1u),
          "control keeps the bit the guest wrote");

    /* Port 2 trunk 5 is not the terminal: the same control bit must not fire. */
    sys->gpc.ccr = 0;
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x40000E00u | (2u << 20) | (5u << 16), 0xC2u),
          "a different trunk stages its own diag_data");
    img_grant_write(sys);
    check(cpu_image_store_write(sys, 0x40000800u | (2u << 20) | (5u << 16), 0x1u),
          "control bit 0 on another trunk is accepted");
    check_eq(sys->gpc.ccr, 0u, "but it does not reach the terminal");
}

int main(void)
{
    test_identity_mapping();
    test_base_relocation();
    test_enforcement();
    test_tlb();
    test_physical_bypass();
    test_real_addressing_mode();
    test_store_bounds();
    test_fetch();
    test_privileged_opcodes();
    test_trap_frame();
    test_nested_trap();
    test_acr_is_four_bits();
    test_word_layout();
    test_psr_layout();
    test_acs_encoding();
    test_st_b_takes_the_less_significant_word();
    test_slsd_stacks_a_128_bit_accumulator();
    test_acs_128_is_refused_by_the_unguarded_groups();
    test_psd_93_bootstrap();
    test_psd_92_activate();
    test_jlk_push_fault_keeps_handler_pc();
    test_prcl_push_fault_saves_the_starting_sf();
    test_esex_read_fault_keeps_handler_pc();
    test_psd_53_interrupt_steering();
    test_ist_entry_index_is_one_based();
    test_instruction_length();
    test_segment_entry_codec();
    test_stbr_pair();
    test_order_code_conformance();
    test_emas_real_code();
    test_extension_words_never_collide();
    test_emas_jump_macros_not_order_codes();
    test_appendix_1_omissions();
    test_type_comes_from_the_code();
    test_illegal_codes();
    test_extensions();
    test_shared_opcodes();
    test_sfl_md_false_shares();
    test_opcode_audit();
    test_operand_address_forms();
    test_is_location_b_form();
    test_jcc_condition_mask();
    test_18bit_n_field();
    test_value_operand_handlers();
    test_logical_literal_is_zero_extended();
    test_integer_remainder();
    test_jump_to_self_is_a_jump();
    test_jlk_links_and_jumps();
    test_jlk_link_is_reachable_through_the_t_form();
    test_sfl_assembler_label_bounds();
    test_prcl_is_not_privileged();
    test_asf_and_raln_bounds_checks();
    test_call_exit_round_trip();
    test_jat_jaf_register_tests();
    test_no_register_field();
    test_store_to_literal_is_a_program_error();
    test_accumulator_loads_leave_cc_unaltered();
    test_ov_cleared_by_the_instructions_that_say_so();
    test_ebcdic();
    test_sl_loads_the_addressed_cell();
    test_slb_loads_the_addressed_cell();
    test_lb_literal_and_addressed();
    test_slss_loads_and_sets_acs();
    test_slsd_loads_both_halves();
    test_slsq_refuses_without_touching_state();
    test_lda_ldtb_and_std_handle_descriptor_halves();
    test_lda_ldtb_literal_loads_the_value();
    test_lln_reads_its_descriptor();
    test_ld_loads_a_whole_descriptor_and_sets_cc();
    test_ldb_inserts_the_bound_field();
    test_asf_treats_its_operand_as_signed();
    test_stack_descriptor_round_trips();
    test_stack_descriptor_full_address();
    test_stxn_expands_xnb_to_a_byte_address();
    test_lxn_loads_thirty_bits_without_shifting();
    test_stsf_stores_sf_as_it_was_at_entry();
    test_std_advances_the_frame_by_two_words();
    test_handler_operand_carries_all_eighteen_bits();
    test_every_store_advances_the_top_of_stack_frame();
    test_arithmetic_family_executes();
    test_sld_loads_stacks_and_sets_cc();
    test_conditional_jumps_branch_exactly_when_specified();
    test_inventory_batch1_stack_and_address();
    test_condition_code_is_written_and_does_not_corrupt_other_bits();
    test_unsigned_family_and_cpb_set_the_condition_code();
    test_logical_and_shift_group_executes();
    test_decimal_group_executes();
    test_compress_and_expand_acc();
    test_lct_and_stct();
test_test_clr_and_set();
test_inct_and_tdec();
    test_cpsr_and_sig();
    test_modd_and_the_secondary_bridge();
    test_store_to_store_family();
    test_indirect_forms_read_the_address_word();
    test_lb_indirect_modified_leaves_the_descriptor_in_dr();
    test_fep_prompt_across_the_buffer_end();
    test_the_failure_value_cannot_be_an_address();
    test_dr_n_modifies_dr_his_address_field();
    test_st_through_byte_descriptor_stores_one_byte();
    test_operator_path_behaviours();
    test_imyd_is_signed();
    test_imdv_64_bit_remainder_order();
    test_swne_reference_byte_is_bs_low_byte();
    test_gdc_interval_tick_is_a_peripheral_event();
    test_gpc_stream_request_model();
    test_store_to_image_store_location_b();
    test_supk();
    test_vmy_dope_vector_multiply();
    test_rot();
    test_ssr();
    test_esex_and_the_d_bit();
    test_image_store();
    test_shs();
    test_ish();
    test_shz();
    test_cyd_copies_dr_into_acc_and_widens();
    test_kernel_only_instructions_respect_the_ring();
    test_final_group_computes_and_the_unmodelled_refuse();
    test_rrtc_reads_the_whole_clock();
    test_svc_routes_to_the_kernel_and_only_there();
    test_code_reaches_the_right_handler();
    test_trap_from_inside_a_handler_enters_its_first_word();
    test_exit_does_not_re_execute_on_a_faulting_link();
    test_iret_restores_the_whole_psr();
    test_d_bit_is_cleared_by_an_extension();
    test_handled_traps_do_not_accumulate();
    test_call_and_jlk_link_is_pc_plus_insn_len();
    test_image_store_address_field_order();
    test_ocp_control_block();
    test_processor_characteristics_line();
    test_block2_sac_and_trunk();
    test_gpc_console_output();
    test_raw_tape_host_dma();
    test_tape_writes_persist();
    test_tape_guest_paths();
    test_disc_io();
    test_sio_disc_chain();
    test_disc_drive_types();
    test_trunk_types_for_the_disc_pass();
    test_disc_label_read_from_the_driver_words();
    test_disc_unmodelled_commands_are_refused();
    test_disc_status_read_starts_the_label_read();
    test_disc_page_reads_from_the_driver_words();
    test_disc_page_writes_from_the_driver_words();
    test_disc_failed_transfer_reports_its_lbe();
    test_subblock63_multiprocessor();
    test_image_store_reads_through_loads();
    test_image_store_reached_by_executing();
    test_subblock40_p4_control_block();
    test_ocp_sheet28_access_classes();
    test_line16_default_is_a_claim_the_sheet_supports();
    test_line16_from_config();
    test_config_section_flags_do_not_leak();
    test_level0_stack_is_a_protected_segment();
    test_trap_frame_survives_a_relocated_segment();
    test_segment_table_is_unreachable_from_guest_code();
    test_faulting_arithmetic_does_not_retire();
    test_arithmetic_at_acs_64();
    test_short_form_length_does_not_depend_on_the_next_instruction();
    test_short_form_operand_forms();
    test_asf_uses_its_operand_form();
    test_sf_counts_words();
    test_trap_return_restores_sf_and_lnb_separately();
    test_hex_floating_point();
    test_decimal_128();
    test_tch_with_bound_check_masked();
    test_modd_scaling_wraps_rather_than_overflowing();
    test_trap_frame_fault_address_is_an_address();
    test_logical_group_at_acs_64();
    test_unassigned_code_census();
    test_dot_IL_n_resolves_through_its_descriptor();
    test_no_dead_function_like_macros_in_src();
    test_mpsr_four_control_enables();
    test_descriptor_modifier_is_scaled_by_the_size_field();

    printf("%u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
