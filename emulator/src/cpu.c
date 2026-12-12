#include "fep.h"
#include "include/vme.h"
#include "include/tape_controller.h"
static bool g_credit_armed = false;   /* steered-entry depth credit, applied after a clean step */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include "include/scu1.h"
#include "hexfp.h"


/* The program error interrupt parameter (PSD 2.5.1 7.4.1): the error identifier in the low 7 bits (4 zero divide,
 * 5 bound check), a sub-identifier in the byte above (all ones where there is none).  A detecting instruction records
 * it with PE_NOTE; where none is recorded the parameter is the address, as before. */
static uint32_t g_pe_param;
static bool g_pe_noted;
#define PE_NOTE(p) (g_pe_param = (p), g_pe_noted = true)
#define PE_ZERO_DIVIDE   0xFF04u
#define PE_VMY_RANGE     0x0605u
#define PE_BOUND         0x0005u
#define PM_ZERO_DIVIDE   0x08u               /* program mask bit 4 */

/* Set by cpu_take_interrupt_psd_53 when it steered through an IST entry a PROGRAM wrote (flat addresses).  Such a
 * handler leaves by an ordinary jump, never IRET, and its SSR (from the entry) already masks lower interrupts, so
 * the old 'interrupt in progress' PSR_PLI -- which only IRET clears -- must not be set or no later interrupt is
 * ever delivered. */
static bool g_ist_flat_taken;
static bool g_steered_depth_credit = false;
static uint32_t cpu_current_insn_len(const system_t *sys);
static bool cpu_is_scu1(system_t *sys) {
    uint32_t infra = (sys->ocp_characteristics >> IMGLINE_INFRA_SHIFT) & 0xFFu;
    return infra == 0x01u;
}

typedef struct {
    bool busy;
    uint64_t cflaga;
    uint32_t tcbr;
} scu1_state_t;

static scu1_state_t scu1_state = {0};


/* The operand parameter is 32 bits WIDE, and carries the full 18-bit N field of
 * a 32-bit function (PSD 2.5.1 6.1: "function 7 | k 2 | k' 2 | k\" 3 | N 18").
 *
 * It was uint16_t, which silently dropped bits 16-17 from every 32-bit
 * instruction.  That single truncation was behind the whole family of "raw
 * operand" defects the 2026-10-01 audit found and this session fixed one at a
 * time -- op_sl, op_slb, op_lb, op_raln, op_lxn and op_asf were each corrected
 * individually by reading sys->cpu->insn_n instead.  With the parameter this wide
 * that workaround is no longer needed anywhere, and handlers that take a literal
 * can simply use `operand`.
 *
 * The WIDTH being 32 does not mean the VALUE ever exceeds 18 bits: the
 * dispatcher passes the N field, masked.  It means nothing is lost on the way
 * out. */
typedef void (*opcode_handler_t)(system_t *sys, uint8_t reg, uint32_t operand);

static opcode_handler_t g_opcode_matrix_primary[256];
static opcode_handler_t g_opcode_matrix_secondary[256];
static opcode_handler_t g_opcode_matrix_tertiary[256];
static int g_matrix_built = 0;

extern void smac_execute_ccw_chain(system_t *sys, uint32_t ccw_head_addr);
extern int dcu2_execute_command(system_t *sys, uint8_t cmd, uint32_t lba, uint32_t ram_addr);
extern void dcu2_process_pending(system_t *sys);



/* The 2900 has 16 rings: 0 is the kernel ring, 15 the least privileged.
 * Privileged opcodes carry a threshold that the decode stage checks before
 * any micro-op runs; see the privilege matrix further down. */
/* A process is privileged when it runs at ring 0 or has the PRIV bit of its PSR set (Order Code 9.1;
 * CHOPFIX starts CHOPSUPE at ACR 1 with PRIV = 1). */
static inline bool is_kernel_mode(system_t *sys) {
    return (cpu_get_acr(sys) & ACR_RING_MASK) == ACR_RING_KERNEL || (sys->cpu->PSR & PSR_PRIV) != 0;
}

static inline bool require_kernel(system_t *sys, const char *instr_name) {
    if (!is_kernel_mode(sys)) {
        printf("[CPU] Privileged instruction '%s' attempted at ring %d — trapping\n", instr_name, cpu_get_acr(sys));
        sys->cpu->acr_fault_kind = ACR_FAULT_PRIVILEGED;
        cpu_raise_trap(sys, VECT_ACR_VIOLATION, sys->cpu->PC);
        return false;
    }
    return true;
}

static void cpu_init_privilege_matrix(system_t *sys);

/* The address a memory-accessing instruction should use.
 *
 * cpu_decode_operand() has already resolved the operand form of the
 * instruction in flight, so any form that NAMES AN ADDRESS -- (LNB+N), (PC+N),
 * ((XNB+N)), (DR+B) and the rest of Order Code 1.8 -- has to use the decoded
 * effective address.  Only k"=0 k'=0, the plain literal, keeps the raw n.
 *
 * Handlers were being handed the raw n field as their `operand` argument and
 * using it for both jobs, so every load/store with a base register went to the
 * wrong place and op_lss returned a constant instead of reading the store.  A
 * handler that genuinely wants the raw n -- an immediate, a shift count, a
 * character code -- must keep using its `operand`, not this.
 */
/* The 18-bit N as a SIGNED value.  The literal and jump-relative forms both
 * interpret N as signed (PSD 6.3.2 notes (v) and (vi)): an arithmetic literal
 * of 0x3FFF8 is -8, not 262136, and `J -8` in a %while loop must branch
 * backwards.  Reading the raw field as a positive int makes every backward
 * jump and every negative literal a wildly wrong forward one. */
static inline int32_t insn_n_signed(system_t *sys) {
    /* A 16-bit form's N is 7 bits (-64..63): `J 1A76` is J -10, the %CYCLE back-jump, not +118. */
    if (sys->cpu->insn_short) {
        int32_t i = (int32_t)(sys->cpu->insn_n & 0x7Fu);
        return (i & 0x40) ? i - 0x80 : i;
    }
    uint32_t n = sys->cpu->insn_n & 0x3FFFFu;
    return (n & 0x20000u) ? (int32_t)(n | 0xFFFC0000u) : (int32_t)n;
}

/* The signed value of a LITERAL operand.  A long form's literal is the 18-bit
 * N, sign-extended from bit 17.  A SHORT form's literal is a 7-bit signed field
 * (SFL.md 5.1, -64..+63), held unextended in insn_n, so it is sign-extended from
 * bit 6.  Without this, `IAD -1` in the short form added +127. */
static inline int32_t literal_operand_signed(system_t *sys) {
    if (sys->cpu->insn_short) {
        int32_t i = (int32_t)(sys->cpu->insn_n & 0x7Fu);
        return (i & 0x40) ? i - 0x80 : i;
    }
    return insn_n_signed(sys);
}

/* The same 18-bit N read as a UNSIGNED value.
 *
 * insn_n_signed() sign-extends bit 17, which is what a signed arithmetic
 * operand wants and what IAD, ISB, ICP, IDV and IRDV now use.  The LOGICAL
 * operations must not: SFL.md 11.4 gives UCP as "Logical compare" and USH as
 * "Logical shift", and an unsigned compare of ACC against 0x1FFFF is against
 * 131071, not against -1.  The raw 16-bit `operand` they used to take has the
 * same defect from the other end -- 0x1FFFF arrives as 0xFFFF -- so an unsigned
 * compare against a large literal was comparing against 65535. */
static inline uint32_t insn_n_unsigned(system_t *sys) {
    return sys->cpu->insn_n & 0x3FFFFu;
}
/* A literal LOADED into a register: a 16-bit form's 7-bit N is signed (-64..63, imp8004's PSF1 range test),
 * so `LB -1` is -1, not 127; a 32-bit form keeps the 18-bit unsigned reading the tests pin. */
static inline uint32_t insn_lit_load(system_t *sys) {
    if (sys->cpu->insn_short) {
        int32_t i = (int32_t)(sys->cpu->insn_n & 0x7Fu);
        return (uint32_t)((i & 0x40) ? i - 0x80 : i);
    }
    return (uint32_t)insn_n_signed(sys);   /* 18-bit N sign-extended (imp8004 emits X'FFFF0015' as an 18-bit literal) */
}

/* The byte displacement of a relative jump: N half-words, and PC counts
 * bytes, so the multiply by 2 is the unit conversion.  Omitting it halved
 * every jump reach and sent a taken JCC to the middle of the gap. */
static inline int32_t jump_rel_bytes(system_t *sys) {
    return 2 * insn_n_signed(sys);
}

/* THE k" = 6 STORE FRAME ADVANCE, in one place.
 *
 * SFL.md 5.3 (Order Code 1.8 / PSD 2.5.1): "k" = 6: the item at the top of
 * stack, and SF is decremented by ceil(operand length / 32) words.  FOR
 * STORE-TYPE INSTRUCTIONS SF IS INCREMENTED INSTEAD."
 *
 * So every STORE through the top-of-stack row pushes the frame on, not just ST.
 * This was first put in op_st alone, which left the rule half-implemented: STD,
 * STB, STSF, STLN, STUH and STXN all still missed it, and any of them storing
 * through `.T` would silently not build a frame.
 *
 * Call it AFTER the store, so the item written is the one at the pre-store SF.
 * 32-bit items advance by one word, which is ceil(32/32); a 64-bit or byte store
 * needs its own figure and must not be routed through here silently.
 */
static bool g_insn_active;
static uint32_t g_insn_sf_before, g_insn_tos_pop;    /* the running instruction's `.T` pop */
static uint32_t g_trap_sf, g_trap_pc; static bool g_trap_sf_valid;   /* SF and PC the steered handler started with */
static uint64_t g_trap_seq, g_insn_trap_seq0;   /* bumped by every interrupt/trap taken; sampled at instruction decode */
static inline void store_advance_frame_if_top_of_stack(system_t *sys,
                                                        uint32_t words) {
    /* A store that faulted has already switched stacks (the handler's SF is now in force); raising THAT by a word
     * left the local controller's VS handler popping one word too high and reading a stale parameter. */
    if (g_trap_seq != g_insn_trap_seq0) return;
    if (sys->cpu->insn_form == ADDR_TOS ||
        sys->cpu->insn_form == ADDR_TOS_INDIRECT ||
        sys->cpu->insn_form == ADDR_TOS_INDIRECT_B)
        sys->cpu->SF += words * 4u;      /* SF is a byte address; a stacked word is four of them */
}

/* ---- The stack lives in store ------------------------------------------------------------
 * SF is the byte address of the first FREE word of the stack (CALL: "if SF <= LNB + 2 the link
 * descriptor is not stored", so LNB+1 and LNB+2 lie below SF).  A push writes at SF and then
 * adds 4; the `.T` operand form (k" = 6) of a load reads the item below SF and SF falls by
 * the operand's length in words first, and for a store-type instruction the operand is the
 * free slot at SF and SF rises afterwards (SFL.md 5.3 / 10.6).  cpu_step resolves the `.T` forms
 * from SF before the operand is decoded, so the handlers see a plain address.  The old model
 * kept the stacked value in a REGISTER (cpu.TOS) and never wrote it to store, so a pushed
 * parameter or saved XNB read back as whatever the segment held before. */
static inline bool cpu_op_is_store(uint8_t op) {
    switch (op) {
        case OP_ST: case OP_STUH: case OP_STXN: case OP_STCT: case OP_STLN: case OP_STSF:
        case OP_STD: case OP_STB: case OP_SIG: case OP_CPSR: case OP_CLR: case OP_SET:
        case OP_SHZ:        /* the count is stored in the operand: `SHZ .T` pushes it (airout02s ISQRT) */
            return true;
        default: return false;
    }
}
/* Instructions that handle k" = 6 themselves (they pop or read the top item explicitly). */
static inline bool cpu_op_tos_self_managed(uint8_t op) {
    return op == OP_ASF || op == OP_J || op == OP_ESEX || op == OP_RALN;
}
/* How many words a load through `.T` removes: the operand's length. */
static inline uint32_t cpu_op_operand_words(system_t *sys, uint8_t op) {
    switch (op) {
        case OP_LSD: case OP_LD: case OP_SLSD: case OP_SLD:
        case OP_DAD: case OP_DSB: case OP_DRSB: case OP_DMY: case OP_DMYD: case OP_DDV:
        case OP_DRDV: case OP_DMDV: case OP_DCP:
            return 2;
        case OP_LSQ: case OP_SLSQ:
        case OP_ACT:        /* ACT's operand is 128 bits: `ST .T x4; ACT .T` (sup29gs's OCP start) must read all four words */
            return 4;
        case OP_LUH:        /* the operand is HALF the widened accumulator: 1 word at ACS 1, 2 at ACS 2 */
            return cpu_get_acs(sys) == 2 ? 2u : 1u;
        /* SLSS sets ACS 32: its operand is one word whatever the ACS was (the OLD ACS only sets how much is stacked) --
         * `LSD x; SLSS .T` is the compiler's exchange idiom for a 32-bit left operand under a 64-bit sum. */
        case OP_SLSS: case OP_LSS:   /* both set ACS 32: the operand is one word whatever the ACS was (`LSD x; ...; LSS .T`) */
            return 1;
        case OP_L:          /* "Load": ACS unchanged, so it takes the accumulator's width -- com40s SYSTEMCALL's `L .T` */
        case OP_IAD: case OP_ISB: case OP_IRSB: case OP_IMY:
        case OP_IMYD: case OP_IDV: case OP_IRDV: case OP_IMDV: case OP_ICP: case OP_AND:
        case OP_OR: case OP_NEQ: case OP_UAD: case OP_USB: case OP_URSB: case OP_UCP:
        case OP_SL: case OP_RAD: case OP_RSB: case OP_RRSB: case OP_RMY: case OP_RMYD:
        case OP_RDV: case OP_RRDV: case OP_RCP: {
            uint8_t a = cpu_get_acs(sys);
            return a == 0 ? 1u : a == 3 ? 4u : a;      /* ACS code 3 is 128 bits */
        }
        case OP_RDVD: return cpu_get_acs(sys) == 3 ? 2u : 1u;   /* half the accumulator */
        default:
            return 1;
    }
}
static uint32_t g_opva;
/* Translate the destination of a STORE: checks the write key and sets the written mark in the descriptor or page
 * table entry.  A store translated as a read left the page looking clean, so the guest's page-out discarded it. */
static inline uint32_t mmu_translate_write(system_t *sys, uint32_t va) {
    return mmu_translate_access(sys, va, cpu_get_acr(sys), MEM_ACCESS_WRITE);
}   /* the last operand virtual address evaluated (for page-crossing doublewords) */
static inline uint32_t insn_operand_addr(system_t *sys, uint32_t literal) {
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        return (g_opva = literal);
    return (g_opva = sys->cpu->insn_addr);
}
/* Write a word at SF + byte_off: one of the pushes (SF itself is advanced by the caller). */
static inline void cpu_stack_put(system_t *sys, uint32_t byte_off, uint32_t v) {
    uint32_t phys = mmu_translate_write(sys, sys->cpu->SF + byte_off);
    if (phys != ~0u) mem_write32_xlated(sys, phys, v);
}

/* Physical address of word `i` of a multi-word operand whose first word is at `phys`.  An operand that crosses a
 * page (e.g. STD to 0x105FFC, or a 128-bit ST at 0x105FF8) continues in a DIFFERENT frame, so phys + 4*i would hit
 * whatever follows the first frame.  Paged segments have 1K pages, hence the 1K test (harmless for the others).
 * Returns ~0u if the later page faults. */
static inline uint32_t pword(system_t *sys, uint32_t phys, uint32_t i, mem_access_t access) {
    const uint32_t off = 4u * i;
    if ((phys & 0x3FFu) + off < 0x400u) return phys + off;
    if (mmu_translate_quiet(sys, g_opva, cpu_get_acr(sys), MEM_ACCESS_READ) != phys)
        return phys + off;                               /* g_opva is not the address of this access */
    return mmu_translate_access(sys, g_opva + off, cpu_get_acr(sys), access);
}
static inline uint32_t pnext(system_t *sys, uint32_t phys) {
    uint32_t p = pword(sys, phys, 1, MEM_ACCESS_READ);
    return p == ~0u ? phys + 4u : p;                     /* the trap is already taken */
}
/* Store the second word of a doubleword; nothing is written if its page faults. */
static inline void store_second(system_t *sys, uint32_t phys, uint32_t v) {
    uint32_t p = pword(sys, phys, 1, MEM_ACCESS_WRITE);
    if (p != ~0u) mem_write32_xlated(sys, p, v);
}

/* Read the operand an arithmetic or compare instruction acts on.
 *
 * These handlers were adding the raw `operand` (the low 16 bits of the word)
 * regardless of the addressing fields, so `IAD` with a (LNB+N) operand added
 * the DISPLACEMENT instead of the cell's contents.  The load/store family had
 * this same bug fixed already (see op_lss): the operand form, not the opcode,
 * decides whether the raw field is a value.  Only the literal form (k" = 0,
 * k' = 0) keeps the raw field, and it is sign-extended from the 18-bit N per
 * PSD 6.3.2 note (v), because the literal N is a SIGNED quantity and `IAD -4`
 * is a subtraction. */
/* Resolve an arithmetic operand, or report that it cannot be read.
 *
 * THE RETURN IS A STATUS, NOT A VALUE.  It used to return 0 when the translation
 * failed, and every one of its 32 callers went on to do its work with that 0: ACC
 * was written, CC was set, OV was cleared.  So an instruction whose operand could
 * not be addressed still performed its architectural effect, on top of the trap
 * mmu_translate_check had already taken -- measured with IAD (LNB+N) at an unmapped
 * segment, which trapped and left CC = 2.  The trap has claimed PC, so the
 * instruction does not advance; the damage was purely the register writes, and
 * returning false is what says "do not perform them".
 *
 * Every caller must therefore return immediately on false.  None of them may fall
 * through to a default.
 *
 * `phys` is already a PHYSICAL address, so the read uses mem_read32_phys.  It used to
 * pass it to mem_read32_acr, which translates its argument again -- harmless while
 * every segment is identity mapped, and wrong the moment one is not, which is the
 * same mistake the trap frame was making. */
#define ITEM_BIT 16u      /* cpu.insn_item for a 1-bit item: ITEM_BIT + bit number (0 = most significant) */
#define ITEM_STR4 8u      /* a 4-byte string (X'58000004'): four bytes from any byte address */
static inline bool item_is_narrow(const system_t *sys)
{
    return sys->cpu->insn_item == 1u || sys->cpu->insn_item == 2u || sys->cpu->insn_item == ITEM_STR4 || sys->cpu->insn_item >= ITEM_BIT;
}
static inline void mem_write_bit(system_t *sys, uint32_t vaddr, uint32_t value)
{
    const uint8_t mask = (uint8_t)(0x80u >> (sys->cpu->insn_item - ITEM_BIT));
    const uint8_t old = mem_read8_acr(sys, vaddr, cpu_get_acr(sys));
    mem_write8_acr(sys, vaddr, (uint8_t)((value & 1u) ? (old | mask) : (old & ~mask)), cpu_get_acr(sys));
}

/* Read the operand item the decoded form names.  An indirect access through a descriptor whose size
 * code is 8 or 16 bits reaches ONE byte or halfword (cpu.insn_item, set by cpu_indirect_item), zero
 * extended into the 32-bit register -- not the whole word at that address.  imp8004's string
 * parameters rely on it: `SLB (DR)` with DR a byte-string descriptor loads the length byte. */
static inline uint32_t mem_read_item(system_t *sys, uint32_t vaddr, uint32_t phys)
{
    if (sys->cpu->insn_item >= ITEM_BIT)
        return (mem_read8_acr(sys, vaddr, cpu_get_acr(sys)) >> (7u - (sys->cpu->insn_item - ITEM_BIT))) & 1u;
    if (sys->cpu->insn_item == ITEM_STR4) {
        uint32_t v = 0u;
        for (uint32_t i = 0; i < 4u; i++) v = v << 8 | mem_read8_acr(sys, vaddr + i, cpu_get_acr(sys));
        return v;
    }
    if (sys->cpu->insn_item == 1u)
        return mem_read8_acr(sys, vaddr, cpu_get_acr(sys));
    if (sys->cpu->insn_item == 2u)
        return ((uint32_t)mem_read8_acr(sys, vaddr, cpu_get_acr(sys)) << 8) |
               mem_read8_acr(sys, vaddr + 1u, cpu_get_acr(sys));
    return mem_read32_phys(sys, phys);
}

/* Did THIS image-store read raise the program error?  trap_depth cannot say: a steered handler that leaves by an
 * ordinary jump leaves it above zero for as long as it runs (see cpu_step), and the supervisor's own PSTB read-modify-write
 * (`*LB_PSTB; *LSS_(0+%B); *ST_(0+%B)`) then read nothing and wrote back a stale ACC over the public table base. */
static bool g_is_read_trapped;
bool cpu_image_store_read(system_t *sys, uint32_t n, uint32_t *out);
static void is_read_checked(system_t *sys, uint32_t *out) {
    uint8_t d0 = sys->cpu->trap_depth;
    cpu_image_store_read(sys, sys->cpu->is_operand_loc, out);
    g_is_read_trapped = (sys->cpu->trap_depth != d0);
}
static bool arith_operand(system_t *sys, uint32_t operand, uint32_t *out) {
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        *out = (uint32_t)literal_operand_signed(sys);
        return true;
    }
    /* The `B` operand form (k" = 7, k' = 0) names the B register itself: its value is the
     * operand, not the word of store whose address B holds (`LDB %B` in MOVE). */
    if (sys->cpu->insn_form == ADDR_B) {
        *out = sys->cpu->B;
        return true;
    }
    /* An image-store operand (`mn.G N` / `mn.GB`) names a HARDWARE REGISTER,
     * not a store address, so it is resolved here the same way the load and
     * store handlers resolve it.  cpu_image_store_read() raises the program
     * error itself, so a refused access returns false and the caller performs
     * no architectural effect. */
    if (sys->cpu->is_operand_valid) {
        is_read_checked(sys, out);
        return !g_is_read_trapped;
    }
    /* `.L n` (fig 5, k = 1): the operand is the CONTENTS of the item at LNB+n, so
     * the address is read rather than named.  Only the LITERAL form keeps the raw
     * field, which is the rule every handler already follows. */
    uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) return false;        /* the trap is taken; PC is claimed */
    *out = mem_read_item(sys, insn_operand_addr(sys, operand), phys);
    return true;
}

/* The accumulator at its own width.  Named for the decimal group that introduced
 * them; the shifts and now the integer arithmetic group use them too. */
/* 64-bit accumulator access in the MS-word-first convention (ACC = bits 0-31, ACC_HI = bits 32-63) that LSD, ST, LUH,
 * descriptors and the stack use.  dec_acc_get/put (ACC_HI:ACC) predate it and still serve the integer/decimal arithmetic. */
static inline uint64_t acc64_ms_get(const system_t *sys) { return ((uint64_t)sys->cpu->ACC << 32) | sys->cpu->ACC_HI; }
static inline void acc64_ms_put(system_t *sys, uint64_t v) { sys->cpu->ACC = (uint32_t)(v >> 32); sys->cpu->ACC_HI = (uint32_t)v; }
static inline uint64_t accm_get(const system_t *sys, uint8_t acs) { return acs == 2 ? acc64_ms_get(sys) : (uint64_t)sys->cpu->ACC; }
static inline void accm_put(system_t *sys, uint8_t acs, uint64_t v) { if (acs == 2) acc64_ms_put(sys, v); else sys->cpu->ACC = (uint32_t)v; }
static inline uint64_t dec_acc_get(system_t *sys, uint8_t acs);
static inline void    dec_acc_put(system_t *sys, uint8_t acs, uint64_t v);

/* THE SAME OPERAND, AT THE INSTRUCTION'S OWN WIDTH.
 *
 * PSD 2.5.1 3.1: "Operand length is the number of bits in the addressed quantity
 * the instruction actually operates on.  For ACC it is usually ACS, BUT NOT ALWAYS."
 * The named exceptions are RSC (32 bits regardless of ACS, 9.6) and RDVD, whose
 * operand is "Half acs" (9.11).
 *
 * SFL.md:690 and SFL.md:1211 say instead that the half-ACS operand belongs to RDV.
 * That is a transcription slip: RDV's own sheet (dev/ocr/pg-146.txt) says "Terminal
 * operand length: acs", its permissible-ACS list (32, 64, 128) forbids a half-width
 * read at ACS = 32, and it is the RDVD sheet one row later (pg-147) that says "Half
 * acs".  So RDV takes arith_operand_wide() like the rest of the group and RDVD does
 * not -- see op_rdv and op_rdvd.
 *
 * Neither exception is in this group, so for its callers the operand is ACS bits --
 * 64 at ACS = 2.
 *
 * `arith_operand` reads 32, which is right for the register file and for the literal
 * form (N is 18 bits and sign-extended, so it is never wider).  It silently truncated
 * the addend for every MEMORY form at ACS = 2, and SFL.md:884 records that "stboot
 * runs ACS = 2 and is full of 64-bit work", so this is a live configuration and not a
 * theoretical one.  Measured before this: with ACC = 2^32 in the low word pair and an
 * operand of 2, IAD computed 0.
 *
 * A 64-bit operand spans two words, and EACH IS TRANSLATED ON ITS OWN -- a word
 * boundary can be a segment boundary, so one translation of the pair would be wrong.
 * If the second word does not translate the instruction does not retire, exactly as
 * when the first does not.
 *
 * The LOGICAL group (UAD USB URSB AND OR NEQ) once had its own 32-bit path, on the
 * argument that 9.22-9.24 had not been diffed against the handlers; it is now on this
 * one too, each handler carrying the 9.1 reasoning above.  MODD and DCP do not scale
 * with ACS in that way (a descriptor modifier and a packed-decimal compare). */
static bool arith_operand_wide(system_t *sys, uint32_t operand, uint8_t acs,
                               uint64_t *out)
{
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        *out = (uint64_t)(int64_t)literal_operand_signed(sys);
        return true;
    }
    /* The `%B` form (k" = 7, k' = 0) names the B register itself, as arith_operand has it. */
    if (sys->cpu->insn_form == ADDR_B) { *out = sys->cpu->B; return true; }
    /* ADDR_LN lands here too: insn_addr is LNB+n and the word there IS the
     * operand, so the wide read is the same read at the instruction's own width. */
    uint32_t addr = insn_operand_addr(sys, operand);
    uint32_t phys = mmu_translate_check(sys, addr);
    if (phys == ~0u) return false;
    /* An operand reached through a descriptor of 8- or 16-bit items is that ITEM, zero-extended to the accumulator width
     * (Order Code 9.1), whatever ACS is -- not the 64 bits that happen to follow it in store.  imp8004's truncating string
     * assignment relies on it (`IRSB (DR)` on the length byte at ACS = 64). */
    if (item_is_narrow(sys)) { *out = mem_read_item(sys, addr, phys); return true; }
    *out = mem_read32_phys(sys, phys);
    if (acs == 2) {
        uint32_t hi = mmu_translate_check(sys, addr + 4);
        if (hi == ~0u) return false;
        *out = ((uint64_t)*out << 32) | mem_read32_phys(sys, hi);   /* the first word in store is the most significant */
    }
    return true;
}

/* logical_operand_wide: like arith_operand_wide but ZERO-extends 18-bit literals
 * (the logical group: UAD USB URSB UCP AND OR NEQ). */
static bool logical_operand_wide(system_t *sys, uint32_t operand, uint8_t acs,
                               uint64_t *out)
{
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        /* A SHORT-form literal is a signed 7-bit field (-64..63): `AND (\7)` is encoded as 0x78 and must mask with
         * 0xFFFFFFF8, not 0x78.  Long forms keep the zero-extended 18-bit field the tests pin. */
        *out = sys->cpu->insn_short ? (uint64_t)(int64_t)literal_operand_signed(sys)
                                   : (uint64_t)insn_n_unsigned(sys);
        return true;
    }
    if (sys->cpu->insn_form == ADDR_B) { *out = sys->cpu->B; return true; }
    uint32_t addr = insn_operand_addr(sys, operand);
    uint32_t phys = mmu_translate_check(sys, addr);
    if (phys == ~0u) return false;
    /* An operand reached through a descriptor of 8- or 16-bit items is that ITEM, zero-extended to the accumulator width
     * (Order Code 9.1), whatever ACS is -- not the 64 bits that happen to follow it in store.  imp8004's truncating string
     * assignment relies on it (`IRSB (DR)` on the length byte at ACS = 64). */
    if (item_is_narrow(sys)) { *out = mem_read_item(sys, addr, phys); return true; }
    *out = mem_read32_phys(sys, phys);
    if (acs == 2) {
        uint32_t hi = mmu_translate_check(sys, addr + 4);
        if (hi == ~0u) return false;
        *out = ((uint64_t)*out << 32) | mem_read32_phys(sys, hi);   /* the first word in store is the most significant */
    }
    return true;
}

/* Sign- or zero-extend a wide operand to the width the instruction works in, which
 * is ACS.  9.1: "if it is shorter it is zero-extended on the left after being read" --
 * so a 32-bit store read at ACS = 2 is zero-extended, not sign-extended, and the
 * arithmetic is done on the extended value. */
static inline int64_t arith_operand_sx(system_t *sys, uint8_t acs, uint64_t raw)
{
    (void)sys;
    if (acs == 2) return (int64_t)raw;
    return (int64_t)(int32_t)(uint32_t)raw;
}
static inline uint64_t arith_operand_zx(uint8_t acs, uint64_t raw)
{
    if (acs == 2) return raw;
    return (uint64_t)(uint32_t)raw;
}

/* THE CONDITION CODE, in one place.
 *
 * `cc` and the PSR's own CC field (bits 28-29, PSR_CC_SHIFT) are the same
 * quantity stored twice, and five handlers were writing the first while nothing
 * ever wrote the second -- so they could drift, and would.  cpu_set_cc sets
 * both; nothing else should assign sys->cpu->cc.
  *
 *  The layout note in vme.h is the reason this matters: the condition code is
 * 2 bits at 28-29, and the accumulator size 2 bits at 30-31, the same positions
 * the MPSR/CPSR operand format uses (PSD 6.1, Order Code fig 25).
 *
 * THE CLEAR MASK WAS NOT SHIFTED, so the two writes disagreed and the PSR's CC
 * field could only ever GROW:
 *
 *     sys->cpu->PSR & ~(uint32_t)PSR_CC_MASK      <- clears bits 0 and 1
 *     | (cc << PSR_CC_SHIFT)                     <- ORs bits 28-29
 *
 * Bits 0-1 are documented unused (vme.h: "bits 0-7 unused"), so nothing
 * complained, and bits 28-29 were never cleared -- the field became
 * `old | new`.  A program that compared to zero (CC = 0) and then compared to
 * -1 (CC = 3) left the field reading 3 forever after, because 0b11 | 0b11 is
 * 0b11.  It happened to agree with `cc` for any strictly increasing sequence of
 * codes, which is why the one existing PSR-CC witness -- a fresh PSR per case,
 * so only ever one OR -- never saw it.  The mask has to be shifted the same way
 * the value is, exactly as cpu_set_acs and cpu_set_acr already do. */
static void cpu_set_cc(system_t *sys, uint8_t cc) {
    sys->cpu->cc = (uint8_t)(cc & 3u);
    sys->cpu->PSR = (sys->cpu->PSR & ~((uint32_t)PSR_CC_MASK << PSR_CC_SHIFT))
                  | (((uint32_t)sys->cpu->cc & PSR_CC_MASK) << PSR_CC_SHIFT);
}

/* Set the condition implied by a single RESULT value.
 *
 * Codes follow SFL.md 9.14 -- 0 equal, 1 ACC<OP, 2 ACC>OP, 3 unordered -- with
 * "equal to zero" and "less than zero" standing in for the comparisons, since
 * there is no second operand here.
 *
 * It used to do this:
 *
 *     PSR &= ~(PSR_ZERO | PSR_NEG);
 *     if (val == 0)     PSR |= PSR_ZERO;      -- PSR_ZERO == PSR_D   == bit 12
 *     if (val < 0)      PSR |= PSR_NEG;       -- PSR_NEG  == PSR_OV  == bit 14
 *
 * and those three names are aliases, so "the result is zero" set the
 * ESCAPE-EXIT FLAG and "the result is negative" set the OVERFLOW bit.  Neither is
 * the condition code, and no caller wanted either.  So the condition code was
 * never set by any arithmetic instruction, and two unrelated PSR bits were
 * being set instead.
 *
 * NOT SET HERE, and still missing: OV', overflow, which most of these callers'
 * spec rows also name ("OV' = overflow").  Overflow is a property of the
 * OPERANDS, and this function only ever sees the result, so it cannot detect it.
 * The handlers that need it have to test it themselves; see op_iad for the
 * shape of that. */
static void update_psr_flags(system_t *sys, uint32_t val) {
    cpu_set_cc(sys, (val == 0) ? 0u : ((((int32_t)val) < 0) ? 1u : 2u));
}

/* THE SIGN-PAIR CONDITION CODE, which is a different encoding from
 * update_psr_flags above and is not interchangeable with it.
 *
 * Two sheets in chapter 9 set CC from the signs of TWO values rather than from
 * the sign of a result, and they use the same four codes:
 *
 *   9.17 Multiply Double (IMYD), p123 sheet 9.22 --
 *        "CC is set to indicate the signs of the original contents of ACC and
 *        the operand in case unsigned arithmetic has to be implemented by
 *        software."
 *        0 ACC and operand both positive    2 ACC negative, operand positive
 *        1 ACC positive, operand negative    3 ACC and operand both negative
 *
 *   Fig 49, REMAINder DIVIDE (IMDV), p124 sheet 9.23 --
 *        0 Remainder = 0 or Remainder > 0, divisor > 0
 *        1 Remainder > 0, divisor < 0
 *        2 Remainder < 0, divisor > 0
 *        3 Remainder < 0, divisor < 0
 *
 * Both tables are (first value negative) * 2 + (second value negative), so one
 * helper serves both -- but the SECOND value differs, and that is the part worth
 * stating.  IMYD signs the operand; IMDV signs the DIVISOR, and its first value
 * is the REMAINDER, not ACC.  IMDV passes its own zero case separately, because
 * the table makes Remainder = 0 report CC = 0 whatever the divisor's sign, which
 * the arithmetic form of the encoding would not do.
 *
 * update_psr_flags cannot express any of this: it reads one value, and returns
 * 0/1/2 with no code 3 at all.  A handler that wanted code 3 -- both operands
 * negative -- could not produce it, which is why IMYD and IMDV were wrong rather
 * than merely imprecise. */
static uint8_t cc_sign_pair(int32_t first, int32_t second) {
    return (uint8_t)((first < 0 ? 2u : 0u) | (second < 0 ? 1u : 0u));
}

/* "OV IS CLEARED" -- the other half of the sentence nearly every one of these
 * sheets ends with, and the half that was universally ignored.
 *
 * Dozens of instructions state that overflow is cleared: the loads (§5.1 L, §5.2
 * LSS/LSD/LSQ, §5.4 LUH, §5.6 CYD, §5.8 SL, §5.9 SLSS/SLSD/SLSQ), the B loads
 * (§7.1 LB, §7.2 SLB), the logical group (§9.23 USB, §9.24 URSB, §9.26 USH,
 * §9.27 AND/OR/NEQ), and more.  `update_psr_flags` cannot do it -- that function
 * is `cpu_set_cc` and touches nothing else -- and the loads do not write the PSR
 * at all, so until this helper existed there were exactly three places in the
 * file that set or cleared OV, all of them arithmetic.
 *
 * The consequence is not cosmetic.  `OV` is readable: M = 15 in the JAT/JAF mask
 * field is defined as "OV set" (see the mask switch in op_jat), so a JAT testing
 * M = 15 would branch on an overflow flag left over from whatever arithmetic ran
 * last.  Once any instruction set OV, nothing in the instruction set ever cleared
 * it again.
 *
 * Not modelled, and deliberately so: raising the interrupt.  Most of these sheets
 * add "this will cause an interrupt if the condition is not masked", and this
 * machine has no masked-overflow interrupt vector -- the same gap noted at
 * op_idv.  The flag is kept correct because that IS observable; the interrupt is
 * not raised because there is nothing to raise it into. */
/* "Store to literal" IS a program error, and the citation resolves.
 *
 * Five sheets end their program-error list with "Literal operand (see
 * 12.8/12.1)" -- 4.3 STLN, 4.5 STXN, 5.3 ST, 5.5 STUH, 7.3 STB -- and the
 * cross-reference was unreadable until chapter 12 was.  §12.8 is "Operand
 * Addressing Errors" and its first sub-item, on ocp.pdf p191 (sheet 12.4), is
 *
 *     12.1  Store to literal.
 *
 * so a store whose operand is the literal form is an error, not an address.  All
 * five handlers resolved `insn_operand_addr` unconditionally, so the literal form
 * silently stored to whatever that decode produced -- and a store to the wrong
 * cell is not a fault, it just loses the datum.
 *
 * `ADDR_UNASSIGNED` counts as literal here, as it does throughout this file: a
 * word with no assigned addressing form is read as its N.  Being strict about
 * that would make an unassigned form a silent no-op instead, which is the failure
 * mode this is here to remove.
 *
 * Routed to VECT_PROGRAM_TRAP because that is the vector this file already uses
 * for the other §12 program errors (illegal opcode, invalid ACS, unimplemented
 * instruction).  Note this adds trap SITES; the masked-interrupt work deferred in
 * ORDER-CODE.md is a different mechanism and is untouched. */
static inline bool cpu_store_to_literal(system_t *sys, uint8_t opcode) {
    if (sys->cpu->insn_form != ADDR_LITERAL &&
        sys->cpu->insn_form != ADDR_UNASSIGNED) return false;
    fprintf(stderr, "[CPU] %02X with a literal operand: 12.8/12.1 Store to "
            "literal -- program error\n", opcode);
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
    return true;
}

static inline void cpu_clear_ov(system_t *sys) {
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
}

/* AN INSTRUCTION THAT IS NOT IMPLEMENTED SAYS SO.
 *
 * Handlers used to advance the beat counter and do nothing else, so a guest using one computed garbage without any
 * report.  This is the report.  Every 2900 order code the EMAS sources use now has a real handler (checked 2026-12-10
 * against every `*OP` in emas2/, IBM-hosted emas3 code apart); SCMP, an emulator extension no source uses, is the only
 * caller.  Handlers that cannot do part of their job (the T/DT/IT/MIT forms of SL, indirect-form refusal) say so in their
 * own comments, and the 128-bit forms (LSQ SLSQ STUH ACS=3) are implemented with ACC_Q2/ACC_Q3.
 */
static void cpu_report_unimplemented(system_t *sys, const char *mn, uint8_t code)
{
    printf("[CPU] %s is NOT IMPLEMENTED: it decoded at PC=0x%08X and was "
           "executed as a no-op, so no architectural effect took place and "
           "nothing else will report it.  Any program using it is computing "
           "garbage from here on.\n", mn, sys->cpu->PC);
    (void)code;
}

/* The System Status Register (PSD 2.5.1 3.2.1, sheet 19).
 *
 * PSD 3.2 lists SSR among the "'Invisible' registers" as ONE IMAGE STORE WORD with
 * "Read/write, write privilege **as for PSR**", set "by image store command if
 * privileged".  Two consequences worth stating, because the sketch this replaces
 * got both wrong:
 *
 *   - "ACCESS CLASS 3" is the class OF THE LOCATION, not a ring.  The privilege that
 *     governs a write is PSR's own -- kernel only -- so the test below is on the
 *     RING, not on a class number compared with 3.
 *   - It is per-process image state, so it lives in sys->cpu beside PSR rather than
 *     in a file-scope static; a static would be shared by every system_t the process
 *     ever creates.
 *
 * The reset value is 0, which puts SSR[9] clear, and that matters: 10.14 says the
 * zone code "is binary 0011 if the ISO mode bit in SSR is 1, binary 1111 if it is 0",
 * so a machine that has never been told otherwise is in **EBCDIC** mode.  Every
 * witness for SUPK's digit paths must say which mode it is in for that reason.
 */
uint32_t cpu_get_ssr(const system_t *sys) { return sys->cpu->SSR; }

/* SSR bits 26-27 are the processor identifier -- the OCP port this processor sits on (PSD 3.2.1, "PI"); they come from the
 * hardware, not from what a program stores.  CHOPSUPE reads it as `(SSR>>26)&3` for IPL OCP PORT, and the supervisor derives
 * its per-OCP segment numbers from it (I = 2*port+8 for a P-series machine, whose OCPs are ports 2 and 3 -- port 0 would put
 * the OCP's stack at the loader's code segment 8).  A 2950-class OCP with SMAC/SAC is port 2: the front end sets sys->cpu->ocp_port (0 = bare tests). */
static inline uint32_t cpu_ssr_keep_pi_for(const system_t *sys, uint32_t val) {
    if (sys->cpu->ocp_port == 0u) return val;       /* no port supplied (bare tests): SSR is an opaque word */
    return (val & ~SSR_PI_MASK) | ((uint32_t)(sys->cpu->ocp_port & 3u) << 26);
}

/* Returns false -- and leaves SSR untouched -- when the caller is not privileged
 * enough to write it, which is what "write privilege as for PSR" means. */
bool cpu_set_ssr(system_t *sys, uint32_t val)
{
    /* PRIV (PSR bit 13) grants what the kernel ring does -- CHOPSUPE runs at ACR 1 with PRIV set. */
    if (cpu_get_acr(sys) != ACR_RING_KERNEL && !(sys->cpu->PSR & PSR_PRIV)) {
        fprintf(stderr, "[CPU] a store to the System Status Register at ring %u: SSR is "
                "access class 3 with 'write privilege as for PSR', so only the "
                "kernel ring may write it (PSD 3.2.1) -- unchanged\n",
                cpu_get_acr(sys));
        return false;
    }
    sys->cpu->SSR = cpu_ssr_keep_pi_for(sys, val);
    return true;
}

/* The condition code two chapter-11 sheets mean, which is NOT the coding
 * update_psr_flags() uses.
 *
 *   TEST 11.5 (p186):  0 Operand = 0 · 1 Operand > 0 · 2 Operand < -1
 *                      3 Operand = -1
 *   INCT/TDEC 11.2 (pp180-181): the same four codes
 *
 * Three of the four are about the operand's sign and its size relative to -1, so
 * this is not a zero test, and -1 is a code of its own rather than part of
 * "negative".  The compare is SIGNED, which "Operand < -1" settles: 0xFFFFFFFF
 * read as unsigned is large and read as signed is -1.
 *
 * update_psr_flags() above is a DIFFERENT encoding -- "0 equal, 1 ACC<OP,
 * 2 ACC>OP, 3 unordered" from SFL.md 9.14, with "zero" and "negative" standing in
 * -- and the two must not be interchanged. */
static void inct_tdec_set_cc(system_t *sys, int32_t v) {
    cpu_set_cc(sys, (v == 0) ? 0u : (v > 0) ? 1u : (v == -1) ? 3u : 2u);
}

/* DESCRIPTOR WORD 0 -- Order Code fig 15, bits numbered from the LEFT (bit 0 is the most significant):
 *
 *      bits 0-1   Type       bits 2-4  Size     bit 5  S    bit 6  USC    bit 7  BCI
 *      bits 8-31  Bound / Length (the low 24 bits)
 *
 * Every field has its ordinary weight.  The words that exist in store confirm it: the
 * descriptor-descriptor X'B1000000' is type `10` = 2, its bits 2-5 are `1100` (size 6, S 0, the
 * "should be set to 1100" of section 2.3) and BCI = 1; X'E1000000' is type 3 with subtype `100001`
 * = 33 (unbounded code); a 32-bit vector is X'28...' (type 0, size `101` = 5); a byte string is
 * X'18...' (type 0, size `011` = 3).  An earlier reading took bit 0 as the LEAST significant bit and
 * then "weighted the fields backwards" to make section 2.3 come out, which put the type in the
 * low bits of the word and the bound in the high 24 -- the mirror image of every descriptor the
 * compiler, the loader and CHOPFIX produce.
 *
 * The two halves take a descriptor's first word, so the same code reads DR and a descriptor
 * sitting in ACC -- which the store-to-store family needs, since its source string is described
 * by a descriptor in the accumulator. */
static inline uint8_t desc_type_of(uint32_t w) { return (uint8_t)(w >> 30); }
static inline uint8_t desc_size_of(uint32_t w) { return (uint8_t)((w >> 27) & 7u); }
#define DESC_S_BIT    (1u << 26)
#define DESC_USC_BIT  (1u << 25)
#define DESC_BCI_BIT  (1u << 24)
#define DESC_BOUND(w) ((w) & 0x00FFFFFFu)
static inline uint8_t desc_type(const system_t *sys) { return desc_type_of(sys->cpu->DR); }
static inline uint8_t desc_size(const system_t *sys) { return desc_size_of(sys->cpu->DR); }
static inline uint32_t desc_bound(const system_t *sys)
{ return DESC_BOUND(sys->cpu->DR); }              /* bits 8-31: the low 24 bits */
/* §2.1's size codes: 1 bit = 0, 8 = 3, 16 = 4, 32 = 5, 64 = 6, 128 = 7.
 *
 * There is ONE table and it is `modd_scaled()`, above, expressed in PLACES rather
 * than bits -- which is the unit both rules want.  8.1 scales an ADDRESS MODIFIER
 * "1, 2, 3, 4 places up for 16, 32, 64, 128 bits, and 3 places down for 1 bit", and
 * 8.8's MODD scales a word COUNT by the size field.
 *
 * This table used to be duplicated here as `DESC_SIZE_BITS`, in BITS, **with no
 * caller**.  A macro produces no unused warning, so nothing pointed at it: it read
 * like the record of a decision that had not been taken, and 8.1's USC rule went
 * unapplied at every addressing form that carries a modifier -- `((LNB+n))+B` and its
 * five siblings, and `mn.D N`.  Each added the modifier RAW, so a 32-bit item with a
 * modifier of 1 reached the next word-aligned place instead of the next byte.  Silent:
 * a plausible wrong address and no fault.
 *
 * `modd_scaled()` now serves the addressing path as well as MODD: the `mn.D N`
 * decode path at cpu_decode_operand() case 1 applies it directly to DR's size
 * field and N, and the `+B` / store-indirect rows apply it to a descriptor fetched
 * from store via cpu_desc_from_store_or_dr() and desc_size_of().  The old
 * cpu_desc_addr_scaled() helper was removed because the decode path computes the
 * scaled address inline -- DR is the descriptor and N is the modifier, so there
 * is no separate function needed.  The duplication is gone rather than
 * merely reachable.  ORDER-CODE.md still records the bound CHECK as deferred, which is
 * a separate rule and a separate risk: it would introduce a new way for a legal access
 * to fault, rather than compute a wrong address. */
#define DESC_SIZE_8  3u
/* DESC_SIZE_32 is declared up beside op_vmy, which needs it too. */

/* Section 2.1's size codes (p32, sheet 2.2), as the ruled weighting of the size
 * field produces them: 8 bits = 3, 32 bits = 5. */
#define DESC_SIZE_8  3u
#define DESC_SIZE_32 5u

/* 11.2's two operand restrictions.  Returns false when the caller should stop.
 *
 * The forbidden set is exactly the five forms 11.2 names -- "Incorrect operand
 * types; Literal, IS, TOS, B, (PC+N)" -- and NOT the whole family each of them
 * belongs to.  So (IS N)+B is *not* treated as forbidden, because it is not
 * listed; it is accessed indirectly and therefore falls under restriction (c)
 * like any other indirect form.  Inventing a wider ban than the sheet lists would
 * refuse programs the sheet permits. */
static bool inct_tdec_operand_ok(system_t *sys, uint8_t opcode)
{
    switch (sys->cpu->insn_form) {
        case ADDR_LITERAL: case ADDR_UNASSIGNED:
        case ADDR_IS:       case ADDR_TOS:
        case ADDR_B:        case ADDR_PC:
            fprintf(stderr, "[CPU] %02X with this operand form: 11.2 lists "
                    "Literal, IS, TOS, B and (PC+N) as incorrect operand types "
                    "(12.8/12.2) -- the operand is left unchanged\n", opcode);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        default: break;
    }
    /* Restriction (c): "If the operand is accessed indirectly it may only be via
     * a vector (type 0) descriptor with size code 32 bits."  Every indirect form
     * is listed explicitly, because the enum's order is grouped by BASE register
     * rather than by directness and a range test would wrongly catch (XNB+N). */
    switch (sys->cpu->insn_form) {
        case ADDR_LNB_INDIRECT: case ADDR_LNB_INDIRECT_B:
        case ADDR_XNB_INDIRECT: case ADDR_XNB_INDIRECT_B:
        case ADDR_PC_INDIRECT:  case ADDR_PC_INDIRECT_B:
        case ADDR_CTB_INDIRECT: case ADDR_CTB_INDIRECT_B:
        case ADDR_TOS_INDIRECT: case ADDR_TOS_INDIRECT_B:
        case ADDR_B_INDIRECT:   case ADDR_B_INDIRECT_B:
        case ADDR_ISB:
            if (desc_type(sys) != 0u || desc_size(sys) != DESC_SIZE_32) {
                fprintf(stderr, "[CPU] %02X indirect: 11.2 restriction (c) "
                        "requires a type 0 vector descriptor with size code 32 bits "
                        "(= %u), and DR holds type %u size %u -- the operand is "
                        "left unchanged\n",
                        opcode, DESC_SIZE_32, desc_type(sys), desc_size(sys));
                cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
                return false;
            }
            break;
        default: break;
    }
    return true;
}

static void gpc_fep_poll(system_t *sys);
static void gpc_tape_poll(system_t *sys);
static void gpc_card_poll(system_t *sys);
static void op_nop(system_t *sys, uint8_t reg, uint32_t operand) { (void)sys; (void)reg; (void)operand; }
__attribute__((unused))
static void op_unknown(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    printf("[CPU] Illegal opcode at PC=0x%08X — trapping to VECT_PROGRAM_TRAP\n", sys->cpu->PC);
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
}
static void op_halt(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand; sys->cpu->halted = true; sys->master_beats += 2;
}
/* L 60 (5.1) "ACC' = OP,..,..; OV' = 0".  The destination is the ACC because
 * the OPCODE says so -- the instruction word carries no register field (see the
 * decode).  This handler used get_reg(reg) with a reg built from bits 23-16,
 * which are k" (20-18), k' (22-21), k (23) and the top of N (17-16).
 *
 * It also used to load `operand` raw: with the (LNB+N) address form, that
 * loaded the DISPLACEMENT, not the cell -- a store followed by a load through
 * the same address then reloaded the displacement instead of the value. The
 * address the operand form names is what L is specified to load, so the literal
 * form is the exception, not the rule (the same shape as op_lss below, which
 * had the identical bug and a comment recording it). */
/* L (60) is the accumulator load and its OPERAND LENGTH IS ACS (Order Code
 * 5.1: "Operand length: ACS ... The operand is loaded to ACC, OV is cleared").
 * So it loads as many words as the accumulator is currently wide -- one at
 * ACS = 1, two at ACS = 2 -- and it does not change ACS.
 *
 * It loaded exactly one word whatever ACS said, so a 64-bit value could not be
 * loaded by L.  The width-selecting instructions (LSS, LSD, LSQ) set ACS first
 * and load their own operand at the new width; this one uses the width already
 * in force.
 *
 * 128 bits is not modelled (see op_luh), so ACS = 3 is reported rather than
 * three-quarters loaded.  A literal operand cannot be 64 bits wide -- N is 18 --
 * so a wide load is necessarily from the store.
 */
/* Defined just before op_lss, which is the first handler to use it; declared here
 * because op_load comes first in the file. */
static bool cpu_image_store_operand(system_t *sys, uint32_t *out);

static void op_load(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (acs == 0 || acs == 3) {
        fprintf(stderr, "[CPU] L 60 with ACS = %u: the accumulator width is not "
                "modelled -- ACC unchanged\n", acs);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    /* ACC is the MORE significant word.  At ACS = 2, a value narrower than 64 bits
     * (a 32-bit image-store word; a literal, which cannot reach 64 bits at all) is
     * zero-extended by clearing ACC and placing the value in ACC_HI, the LESS
     * significant word -- the same rule op_lsd's literal form follows. */
    if (acs == 2) sys->cpu->ACC = 0; else sys->cpu->ACC_HI = 0;
    uint32_t is_loc;
    if (cpu_image_store_operand(sys, &is_loc)) {
        /* An image-store word is 32 bits whatever ACS says, so the upper half is
         * left as the zero just set.  A faulted read does not retire. */
        if (g_is_read_trapped) { sys->master_beats += 2; return; }
        if (acs == 2 && IMG_BLOCK(sys->cpu->is_operand_loc) == 3u && cpu_is_scu1(sys)) {
            uint64_t v = scu1_block3_read64(sys, sys->cpu->is_operand_loc);
            sys->cpu->ACC    = (uint32_t)(v >> 32);
            sys->cpu->ACC_HI = (uint32_t)(v & 0xFFFFFFFFULL);
        } else if (acs == 2) {
            sys->cpu->ACC_HI = is_loc;
        } else {
            sys->cpu->ACC = is_loc;
        }
    } else if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        if (acs == 2) sys->cpu->ACC_HI = insn_lit_load(sys);
        else          sys->cpu->ACC    = insn_lit_load(sys);
    } else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        sys->cpu->ACC = mem_read32_phys(sys, phys);
        if (acs == 2)
            sys->cpu->ACC_HI = mem_read32_phys(sys, pnext(sys, phys));
    }
    /* CC unaltered: 5.1 (ocp.pdf p52, sheet 5.1) says "CC : Unaltered" for
     * Load (L) #60.  The call this replaces was `update_psr_flags`, i.e.
     * cpu_set_cc, annotated in this file as though it cleared OV -- the effect
     * 5.1 does state ("OV is cleared").  It set neither. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* LSS 60 - "Load single", a 32-bit load.  The operand is an ADDRESS FORM, not a constant, so this
 * reads the store; only the literal form (k"=0, k'=0) loads a value.  It was
 * assigning `operand` straight into the register, which made LSS --
 * 47 of the 196 instructions in the EMAS IPL bootstrap -- return a constant and
 * never touch memory at all. */
/* An image-store operand names a HARDWARE REGISTER, not a store address, so it is
 * resolved by the handler rather than translated.
 *
 * Returns true when the access was an image-store one -- whether or not it
 * succeeded.  That distinction matters: a failed access has already raised the
 * program error (3.4) and claimed PC, so the handler must NOT then fall through to
 * the memory path, which would go on to translate an address that was never
 * meaningful.  `*out` is only meaningful when the return is true AND no trap was
 * taken, which is why every caller re-checks trap_depth rather than the flag alone.
 *
 * The WRITE half of this has always been wired (op_st); the READ half did not
 * exist, so every load through `mn.G N` or `mn.GB` fell through to the ordinary
 * path with insn_addr = CPU_VA_INVALID and took a program error.  Measured before
 * this: L 60, LSS 62 and LB 7A all faulted on `mn.G 1`, which should read PSR --
 * and `*LSS_(1)` is the commonest image-store read in EMAS
 * (chop22bs.imp:2282 `IST_SSR=X'01800FFF'`, sup29gs.imp:1384). */
static bool cpu_image_store_operand(system_t *sys, uint32_t *out)
{
    if (!sys->cpu->is_operand_valid) return false;
    is_read_checked(sys, out);
    return true;
}

static void op_lss(system_t *sys, uint8_t reg, uint32_t operand) {
    uint32_t v = (sys->cpu->insn_form == ADDR_LITERAL ||
                sys->cpu->insn_form == ADDR_UNASSIGNED)
               ? insn_lit_load(sys)     /* N: signed 7 bits in a short form (LSS -1 is -1), 18 bits in a long one */
               : 0;
    uint32_t is_loc;
    if (cpu_image_store_operand(sys, &is_loc)) {
        /* The read may have raised the program error; if so the instruction does
         * not retire and ACC is untouched. */
        if (g_is_read_trapped) { sys->master_beats += 2; return; }
        v = is_loc;
    } else if (sys->cpu->insn_form == ADDR_B) {
        v = sys->cpu->B;               /* `LSS %B`: the operand is the B register itself */
    } else if (sys->cpu->insn_form != ADDR_LITERAL &&
        sys->cpu->insn_form != ADDR_UNASSIGNED) {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        if (0) {
            v = 0;
        } else if (sys->cpu->insn_item == 1u) {   /* an indirect 8-bit vector item, zero-extended */
            v = mem_read8_acr(sys, insn_operand_addr(sys, operand), cpu_get_acr(sys));
        } else if (sys->cpu->insn_item >= ITEM_BIT || sys->cpu->insn_item == ITEM_STR4) {   /* a 1-bit item or 4-byte string */
            v = mem_read_item(sys, insn_operand_addr(sys, operand), phys);
        } else if (sys->cpu->insn_item == 2u) {   /* a 16-bit item */
            v = ((uint32_t)mem_read8_acr(sys, insn_operand_addr(sys, operand), cpu_get_acr(sys)) << 8) |
                mem_read8_acr(sys, insn_operand_addr(sys, operand) + 1u, cpu_get_acr(sys));
        } else
            /* A 32-bit operand is a WORD: the low two bits of its byte address are ignored.  `INTEGER(X'80C0008F')` (the
             * Imp ATRANS/COM_TRANS idiom, a byte-vector descriptor indexed by an odd byte address) reads the word at ...8C. */
            v = mem_read32_phys(sys, phys & ~3u);
    }
    (void)reg;
    sys->cpu->ACC = v;
    sys->cpu->ACC_HI = 0;          /* a 32-bit load leaves no upper half */
    cpu_set_acs(sys, 1);
    /* CC unaltered: 5.2 (ocp.pdf p52, sheet 5.1) says "CC : Unaltered" for the
     * LSS/LSD/LSQ group.  See op_load for why the call was there. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* LSD 64 - "Load double", a 64-bit load.  The operand is an ADDRESS FORM, not a constant, so this
 * reads the store; only the literal form (k"=0, k'=0) loads a value.  It was
 * assigning `operand` straight into the register, which made LSD --
 * 47 of the 196 instructions in the EMAS IPL bootstrap -- return a constant and
 * never touch memory at all. */
/* LSD (64) is "Set ACS 64 & Load": "A new value is loaded to ACS, and the
 * operand (whose length is determined by the NEW VALUE OF ACS) is loaded to
 * ACC" (Order Code 5.2).  So it sets ACS = 64 and then loads SIXTY-FOUR BITS --
 * two words -- not 32.  It loaded one 32-bit word, so a 64-bit value could not
 * be brought in with the instruction whose entire purpose is to make the
 * accumulator 64 bits.
 *
 * A literal operand cannot be 64 bits wide: N is 18 bits (Order Code 1.8), so a
 * 64-bit LSD is necessarily a store load, and the literal form zero-extends.
 */
static void op_lsd(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    cpu_set_acs(sys, 2);
    /* ACC is the MORE significant word (as a double-word memory item has it: addr is MS,
     * addr+4 is LS).  A 32-bit value being zero-extended to 64 bits -- the literal and
     * image-store forms below -- therefore clears ACC (the upper half) and places the
     * value in ACC_HI (the lower half), not the other way round. */
    sys->cpu->ACC = 0;
    uint32_t is_loc;
    if (cpu_image_store_operand(sys, &is_loc)) {
        /* An image-store word is 32 bits, so at ACS = 64 the upper half stays the
         * zero just set.  The read happens after the ACS = 2 above, so `mn.G 1`
         * returns the PSR as it now stands -- which is the sheet's order. */
        if (g_is_read_trapped) { sys->master_beats += 2; return; }
        if (IMG_BLOCK(sys->cpu->is_operand_loc) == 3u && cpu_is_scu1(sys)) {
            uint64_t v = scu1_block3_read64(sys, sys->cpu->is_operand_loc);
            sys->cpu->ACC    = (uint32_t)(v >> 32);
            sys->cpu->ACC_HI = (uint32_t)(v & 0xFFFFFFFFULL);
        } else {
            sys->cpu->ACC_HI = is_loc;
        }
    } else if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        sys->cpu->ACC_HI = insn_lit_load(sys);
    } else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        sys->cpu->ACC    = mem_read32_phys(sys, phys);
        sys->cpu->ACC_HI = mem_read32_phys(sys, pnext(sys, phys));
    }
    /* CC unaltered: 5.2 (ocp.pdf p52, sheet 5.1) says "CC : Unaltered" for the
     * LSS/LSD/LSQ group.  See op_load for why the call was there. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* LSQ 66 - "Load quad", a 128-bit load.  The operand is an ADDRESS FORM, not a constant, so this
 * reads the store; only the literal form (k"=0, k'=0) loads a value.  It was
 * assigning `operand` straight into the register, which made LSQ --
 * 47 of the 196 instructions in the EMAS IPL bootstrap -- return a constant and
 * never touch memory at all. */
/* Lines 12-15 of a process state are A0-A3, the 128-bit accumulator.  At ACS 32 and 64 the accumulator is ACC and
 * ACC_HI in A2 and A3 (A0/A1 zero); at ACS 128 all four words are in use.  The width comes from the PSR, which the
 * caller has set.  Dropping A0/A1 broke Director's send-by-user-name, which does OUT with the name in a 128-bit ACC. */
uint8_t cpu_get_acs(system_t *sys);
static void cpu_save_accumulator(system_t *sys, uint32_t a[4])
{
    if (cpu_get_acs(sys) == 3) {
        a[0] = sys->cpu->ACC; a[1] = sys->cpu->ACC_HI; a[2] = sys->cpu->ACC_Q2; a[3] = sys->cpu->ACC_Q3;
    } else {
        a[0] = 0; a[1] = 0; a[2] = sys->cpu->ACC; a[3] = sys->cpu->ACC_HI;
    }
}
static void cpu_load_accumulator(system_t *sys, const uint32_t a[4])
{
    if (cpu_get_acs(sys) == 3) {
        sys->cpu->ACC = a[0]; sys->cpu->ACC_HI = a[1]; sys->cpu->ACC_Q2 = a[2]; sys->cpu->ACC_Q3 = a[3];
    } else {
        sys->cpu->ACC = a[2]; sys->cpu->ACC_HI = a[3];
    }
}

/* LSQ (66) is "Set ACS 128 & Load" (Order Code 5.2): ACS = 128 and a 128-bit operand, held in ACC, ACC_HI, ACC_Q2, ACC_Q3. */
static void op_lsq(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t w[4] = {0, 0, 0, 0};
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED) {
        w[3] = insn_n_unsigned(sys);                 /* a literal is right-justified */
    } else {
        uint32_t addr = insn_operand_addr(sys, operand);
        for (int i = 0; i < 4; i++) {
            uint32_t phys = mmu_translate_check(sys, addr + 4u * (uint32_t)i);
            if (phys == ~0u) { sys->master_beats += 2; return; }
            w[i] = mem_read32_phys(sys, phys);
        }
    }
    sys->cpu->ACC = w[0]; sys->cpu->ACC_HI = w[1]; sys->cpu->ACC_Q2 = w[2]; sys->cpu->ACC_Q3 = w[3];
    cpu_set_acs(sys, 3);
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* LUH 6A - "Load upper half".  Order Code Appendix 2: "ACS' = 2ACS; ms half
 * of ACC' = OP,..,..; OV' = 0".  So the accumulator size doubles and the most
 * significant half of the widened accumulator takes the operand; the low half
 * is unchanged because the value is only right justified in the *new* width,
 * and the old ACC's low half is preserved.  Program error 13.4 rejects ACS =
 * 128 and ACS = 32. */
/* LUH (6A) loads the MOST SIGNIFICANT half of the accumulator and doubles the
 * width: "ACS' = 2ACS; ms half of ACC' = OP" (SFL.md 5.4).
 *
 * This assembled the 64-bit value in a temporary and assigned it to a
 * `uint32_t ACC`, so everything above bit 31 was discarded and the instruction
 * was a silent no-op -- the low half was left alone and the operand went
 * nowhere.  `ACC_HI` (src/include/vme.h) is where the upper half lives.
 *
 * The width ladder is ACS = 1 -> 2 -> 3 (SFL.md 10.4: 0 invalid, 1 is 32 bits,
 * 2 is 64, 3 is 128), so a 32-bit ACC becomes 64-bit and a 64-bit one becomes
 * 128-bit.  128 bits is NOT modelled: it would need four accumulator words and
 * nothing in this tree produces or consumes one, so ACS = 3 is reported as a
 * program error -- which is what it already did, and now for a stated reason
 * rather than the misleading "32 and 128 bits are rejected".
 */
static void op_luh(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (acs == 0) {
        printf("[OCP] LUH 6A with ACS = 0 is a program error (13.4)\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    if (acs == 1) {                      /* 32 -> 64 bits */
        /* The operand is an address form: read the word it names (a literal keeps its
         * value).  This used the raw N field, so `LUH (PC+n)` loaded the displacement n. */
        uint32_t v;
        if (!arith_operand(sys, operand, &v)) { sys->master_beats += 2; return; }
        /* ACC is bits 0-31 (the word at the lower address) and ACC_HI bits 32-63, as LSD
         * and ST use them: the operand becomes the MS word and the old ACC the LS word. */
        sys->cpu->ACC_HI = sys->cpu->ACC;
        sys->cpu->ACC = v;
        cpu_set_acs(sys, 2);
        cpu_clear_ov(sys);
    sys->master_beats += 2;
        return;
    }
    if (acs == 2) {                      /* 64 -> 128 bits: ms half of ACC' = OP,.. (two words) */
        uint32_t w0 = 0, w1 = 0;
        if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED) {
            w1 = insn_n_unsigned(sys);   /* a literal is right-justified */
        } else {
            uint32_t base = insn_operand_addr(sys, operand);
            uint32_t p0 = mmu_translate_check(sys, base);
            uint32_t p1 = (p0 == ~0u) ? ~0u : mmu_translate_check(sys, base + 4u);
            if (p0 == ~0u || p1 == ~0u) { sys->master_beats += 2; return; }
            w0 = mem_read32_phys(sys, p0);
            w1 = mem_read32_phys(sys, p1);
        }
        /* The old 64 bits become the less significant half (ACC_Q2, ACC_Q3). */
        sys->cpu->ACC_Q2 = sys->cpu->ACC;
        sys->cpu->ACC_Q3 = sys->cpu->ACC_HI;
        sys->cpu->ACC    = w0;
        sys->cpu->ACC_HI = w1;
        cpu_set_acs(sys, 3);
        cpu_clear_ov(sys);
        sys->master_beats += 2;
        return;
    }
    /* acs == 3: 13.4 rejects ACS = 128 */
    printf("[OCP] LUH 6A with ACS = %u is a program error (13.4)\n", acs);
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
}
/* CYD (12) -- SFL.md 11.4: "Copy DR | ACS' = 64, ACC' = DR; OV' = 0".
 *
 * It was running the copy BACKWARDS: `DR = ACC`.  The name is the giveaway --
 * "Copy DR" reads DR and writes the accumulator, not the other way round, and
 * the effect column says ACC' = DR explicitly.  As written, a program that set
 * up a descriptor and issued CYD to load it into the accumulator instead
 * overwrote the descriptor with whatever the accumulator happened to hold.
 *
 * It also never set ACS, which the same effect names (ACS' = 64): CYD is what
 * widens the accumulator to 64 bits, so the value it copies is the ONLY half the
 * accumulator had before.  The instruction is a register-to-register move with
 * a width change bolted on, and both halves were missing.
 *
 * DR_HI is not copied: the effect says ACC' = DR and ACC is widened to 64 here,
 * so the upper half of the new accumulator comes from DR_HI only if the
 * instruction says so, and it does not.  ACC_HI is therefore left alone, which
 * is the one part of this that is a judgement rather than a reading -- it is
 * noted here rather than asserted silently. */
static void op_cyd(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    sys->cpu->ACC = sys->cpu->DR;          /* ACC' = DR, not the reverse */
    sys->cpu->ACC_HI = sys->cpu->DR_HI;    /* all 64 bits: the descriptor's second word too */
    cpu_set_acs(sys, 2);                 /* ACS' = 64 */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* RRTC (68) -- SFL.md 11.4: "Read real-time clock | ACC',..,.. = clock output".
 *
 * The effect is written ACC',..,.. -- a 64-bit item -- so the clock goes into
 * BOTH words of the accumulator and the accumulator becomes 64 bits wide.  The
 * handler was
 *
 *     ACC = (uint32_t)sys->master_beats;
 *
 * which took a uint64_t beat counter, kept its low 32 bits and threw the rest
 * away, and never touched ACS.  So the clock read back as a 32-bit value in a
 * 32-bit accumulator, and any program that ran long enough for the beat count
 * to pass 2^32 read a wrapped time.
 *
 * The 64-bit form is the one op_sld, op_slsd, op_imyd and op_lsd use: low word
 * in ACC, high word in ACC_HI, ACS = 2.  Nothing says ACS' here, so the width
 * is set by the write itself rather than merely implied.
 *
 * CORRECTED AGAIN, from Order Code section 5.3 (ocp.pdf PDF page 54).  The
 * SHAPE is right -- "ACS is set to 64 bits and the value of the hardware
 * real-time clock is loaded to ACC" -- but the VALUE is not `master_beats`.  The
 * manual names the source: "there are two 32 bit registers RTCX and RTCY",
 * RTCY being "a hardware binary counter" whose "resolution at bit 31 ... is 2
 * microseconds", and RTCX "a continuation of RTCY with bit 31 of RTCX
 * duplicating bit 0 of RTCY".  It then depends on which OCP the processor sits
 * at: for AMLO the X register goes to bits 0-31 and Y to bits 32-63, while for
 * AML1 a 63-bit value is assembled by
 *
 *     ACC = 2.(x(0-31) + (x31 + y0)) + 2.y(1-31)
 *
 * which is a different number from the same two registers.
 *
 * So the beat counter is a STAND-IN, not the clock, and it is now recorded as
 * one.  Getting it right needs RTCX/RTCY as state and a decision about which OCP
 * variant this machine is -- neither is in the tree.  The earlier version of
 * this comment claimed SFL.md's `ACC',..,.. = clock output` settled it; it does
 * not, and neither did my own reading of "the whole 64-bit clock".
 *
 * NOTE: this was written, verified by mutation, and then lost -- a
 * `git checkout -- src/cpu.c` used to undo a deliberate mutation restored the
 * file to HEAD, which predated the fix.  The test that caught it is in
 * tests/mmu_tlb_test.c and failed loudly, which is the only reason this was
 * noticed rather than shipped as a no-op edit. */
/* The machine's real-time clock as microseconds since 1 January 1900 -- the epoch CHOPSUPE's TIMEEVAL/KDATE use
 * ("K is days since 1st Jan 1900").  It follows the host's wall clock; VME_RTC_START="YYYY-MM-DD HH:MM:SS"
 * (UTC) starts it at that date instead, and sys->rtc_fixed_us pins it for tests. */
static int64_t g_rtc_offset;          /* microseconds added to the host clock (VME_RTC_START, or the operator's DT command) */
static bool    g_rtc_inited;
static int64_t g_rtc_start_us;        /* the guest's start time: VME_RTC_START, else the host clock at first use */
static int64_t rtc_host_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return ((int64_t)ts.tv_sec + 2208988800LL) * 1000000LL + (int64_t)(ts.tv_nsec / 1000);
}
static void rtc_init_offset(const system_t *sys)
{
    if (g_rtc_inited) return;
    g_rtc_inited = true;
    g_rtc_start_us = rtc_host_us();
    const char *e = sys->config.clock;
    int Y, M, D, h, m, sec;
    if (e[0] && sscanf(e, "%d-%d-%d %d:%d:%d", &Y, &M, &D, &h, &m, &sec) == 6) {
        struct tm tm; memset(&tm, 0, sizeof tm);
        tm.tm_year = Y - 1900; tm.tm_mon = M - 1; tm.tm_mday = D; tm.tm_hour = h; tm.tm_min = m; tm.tm_sec = sec;
        g_rtc_start_us = ((int64_t)timegm(&tm) + 2208988800LL) * 1000000LL;
        g_rtc_offset = g_rtc_start_us - rtc_host_us();
    }
}
/* VME_RTC_BEAT_NS=n: a virtual clock.  The RTC advances n nanoseconds per master beat instead of following the host's
 * wall clock, so a run does not depend on host speed or load.  Off by default. */
static int64_t g_rtc_beat_ns = -1;
static int64_t g_rtc_base_us;
static void rtc_virtual_init(const system_t *sys)
{
    if (g_rtc_beat_ns >= 0) return;
    rtc_init_offset(sys);
    const char *e = getenv("VME_RTC_BEAT_NS");
    g_rtc_beat_ns = (e && *e) ? strtoll(e, NULL, 10) : 0;
    g_rtc_base_us = g_rtc_start_us;
}
static uint64_t rtc_now_us(const system_t *sys)
{
    if (sys->rtc_fixed_us) return sys->rtc_fixed_us;
    rtc_virtual_init(sys);
    if (g_rtc_beat_ns > 0) return (uint64_t)(g_rtc_base_us + (int64_t)((sys->master_beats * (uint64_t)g_rtc_beat_ns) / 1000u));
    return (uint64_t)(rtc_host_us() + g_rtc_offset);
}
/* The operator's DT command (and TIMEEVAL's overflow repair) write RTC X then RTC Y.  Y completes the new time:
 * T = X<<32 | (Y<<1 mod 2^32); the clock then runs on from there. */
static uint32_t g_rtc_x_written;
/* RTC Z (Order Code 5.3, image-store register 0x0E): the supervisor writes 13 ("interrupt every 2 secs approx",
 * sup29gs.imp:650).  RTCY bit 31 is 2 us, so a change of the Z-selected bit every 2^(33-Z) units = 2^(34-Z) us
 * gives 2.1 s for Z=13.  The interrupt is the EXTERNAL one (class 2: IST2I "EXTERNAL INTS (CLOCK+DAP)"), which
 * drives ELAPSED INT, the supervisor's delay queue; without it nothing delayed (screen updates, disc
 * logging, scheduling kicks) ever runs. */
static uint32_t g_rtc_z;
static uint64_t g_rtc_z_deadline;
static void rtc_z_poll(system_t *sys);
static void rtc_register_write(system_t *sys, uint32_t reg, uint32_t val)
{
    if (reg == 0x0Eu) { g_rtc_z = val & 31u; g_rtc_z_deadline = 0; return; }
    if (reg == 0x0Cu) { g_rtc_x_written = val; return; }
    if (reg == 0x0Du) {
        rtc_init_offset(sys);
        const uint64_t t = ((uint64_t)g_rtc_x_written << 32) | (uint64_t)(uint32_t)(val << 1);
        g_rtc_offset = (int64_t)t - rtc_host_us();
        rtc_virtual_init(sys);
        g_rtc_base_us = (int64_t)t - (int64_t)((sys->master_beats * (uint64_t)(g_rtc_beat_ns > 0 ? g_rtc_beat_ns : 0)) / 1000u);
    }
}

/* RRTC: ACC (the MORE significant word) = RTCX, ACC_HI = RTCY, ACS = 64.  Order Code 5.3: RTCY is a binary counter
 * whose bit 31 (least significant) is 2 microseconds, and RTCX continues it with its bit 31 (least significant)
 * duplicating bit 0 (the MOST significant) of RTCY -- the guard bit TIMEEVAL checks.  So for T microseconds,
 * RTCY = T/2 (mod 2^32) and RTCX = T>>32, whose low bit is RTCY's top bit.  TIMEEVAL reassembles (RTCX:RTCY<<1). */
static void rtc_z_poll(system_t *sys)
{
    if (g_rtc_z == 0u || g_rtc_z > 31u) return;
    const uint64_t period = 1ull << (34u - g_rtc_z);
    const uint64_t now = rtc_now_us(sys);
    if (g_rtc_z_deadline == 0u) { g_rtc_z_deadline = (now / period + 1u) * period; return; }
    if (now < g_rtc_z_deadline) return;
    g_rtc_z_deadline = (now / period + 1u) * period;
    cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
}
static void op_rrtc(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    const uint64_t t = rtc_now_us(sys);
    sys->cpu->ACC    = (uint32_t)(t >> 32);
    sys->cpu->ACC_HI = (uint32_t)((t >> 1) & 0xFFFFFFFFu);
    cpu_set_acs(sys, 2);                 /* the effect is a 64-bit item */
    sys->master_beats += 2;
}
/* ACS = 3 (128 bits) is the one accumulator width this machine does not model
 * -- ACC and ACC_HI cover 32 and 64 (src/include/vme.h).  The integer, logical,
 * compare, multiply/divide and rotate groups do not own a width guard, and
 * dec_acc_get()/dec_acc_put() and arith_operand_wide() treat every width other
 * than 2 as 32 bits, so an unchecked 128-bit call computes a 32-bit result and
 * reports nothing.  Order Code program errors 13.0 ("ACS = 128 bits and fixed
 * point or logical") and 13.5 ("ACS = 128, or 64 if fixed, and Multiply
 * double") make it a program error instead, so these handlers refuse it the way
 * fp_acs_ok() and dec_acs_ok() do for chapters 9 and 10: report, raise a
 * program trap, leave ACC and ACS unaltered, and do not retire.  Returns false
 * when the caller should stop.
 *
 * Only ACS = 3 is refused here.  ACS = 0 is the invalid encoding (SFL.md 10.4),
 * but this machine boots with it and the whole tree treats any width other than
 * 2 as 32 bits, so refusing it would be a behaviour change well beyond 13.0 and
 * is left alone -- a real machine cannot reach it, since MPSR and EXIT refuse to
 * set it (13.7).
 *
 * The shift, decimal and real groups have their own guards and are not routed
 * through here.  The SL family applies it to the OLD ACS, which is the width of
 * the item being stacked. */
static bool int_acs_ok(system_t *sys, uint8_t acs, uint8_t opcode) {
    if (acs != 3) return true;
    if (opcode == 0x42 || opcode == 0x44) return true;   /* SLSS, SLSD stack the four words */
    fprintf(stderr, "[CPU] %02X with ACS = 128: 13.0/13.5 make a 128-bit "
            "accumulator a program error here and this machine does not model "
            "it -- ACC unchanged\n", opcode);
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
    return false;
}
/* SL (40) -- Order Code section 5.8 (ocp.pdf PDF page 55, sheet 5.4):
 *
 *     5.8  Stack and Load (SL) #40 (see fig 24)
 *          Operand length : ACS
 *          Description    : The contents of ACC are copied to an intermediate
 *          register.  The operand is loaded to ACC, and the contents of the
 *          intermediate register are stacked, CAUSING SF TO BE INCREMENTED BY
 *          ACS.  The intermediate register ensures that the operand forms T, DT,
 *          IT and MIT are valid.  OV IS CLEARED.
 *          CC             : Unaltered.
 *          NOTE           : If the operand is the top of stack item, i.e. SL/T,
 *          then the contents of ACC are interchanged with the item at the top of
 *          stack.  OV is cleared.  The operand length equals ACS.
 *
 * THREE THINGS WERE WRONG, and SFL.md 11.4 gave none of them -- its row reads
 * only "TOS',... = ACC, ACC' = OP,..,..; OV' = 0", with no ACS anywhere.
 *
 *   1. SF WAS NEVER ADVANCED.  It is a STACK instruction: it pushes the old
 *      accumulator and the frame moves by ACS words.  It did not move SF at
 *      all, so a program using SL to build a frame silently built nothing --
 *      the same defect op_slsd had before this was read.
 *   2. THE OPERAND IS ACS WIDE.  At ACS = 1 that is 32 bits, but at ACS = 2 it
 *      is 64 and ACC_HI takes the second word.  The handler read one word
 *      always.
 *   3. THE CONDITION CODE WAS BEING SET.  5.8 says CC is UNALTERED and OV is
 *      CLEARED; the handler called update_psr_flags, which writes the CC.  So SL
 *      was the one load in this family that reported a condition it does not
 *      report -- and it did so for every program that used it.
 *
 * OV being cleared is not implemented: overflow on a load with no arithmetic is
 * not something this machine can currently express, and nothing here has been
 * able to clear OV deliberately.  Flagged rather than faked.
 *
 * The T/DT/IT/MIT forms and the SL/T interchange are not implemented either --
 * both need the operand form inspected at execution, and the note's interchange
 * is a special case of it. */
static void op_sl(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (acs == 0) {                     /* the invalid encoding (SFL.md 18.1) */
        fprintf(stderr, "[CPU] SL 40 with ACS = 0 is a program error (13.4)\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    if (!int_acs_ok(sys, acs, 0x40)) return;   /* 13.0: no 128-bit accumulator */
    uint32_t old_acc = sys->cpu->ACC;
    uint32_t v, vhi = 0;
    bool narrow = false;        /* a literal or %B: a 32-bit value to zero-extend at ACS = 2 */
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        v = insn_lit_load(sys); narrow = true;
    } else if (sys->cpu->insn_form == ADDR_B) {
        v = sys->cpu->B; narrow = true;  /* `SL %B`: the B register itself */
    } else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        v   = mem_read32_phys(sys, phys);
        if (acs == 2) vhi = mem_read32_phys(sys, pnext(sys, phys));
    }
    /* ACC is the MORE significant word, so zero-extending a 32-bit value at ACS = 2
     * clears ACC and places the value in ACC_HI, the LESS significant word. */
    if (narrow && acs == 2) { vhi = v; v = 0; }
    cpu_stack_put(sys, 0, old_acc);        /* the intermediate register, stacked */
    if (acs == 2) cpu_stack_put(sys, 4, sys->cpu->ACC_HI);
    sys->cpu->ACC    = v;
    if (acs == 2) sys->cpu->ACC_HI = vhi; /* operand length = ACS */
    sys->cpu->SF   += acs * 4u;           /* 5.8: SF incremented by ACS words */
    /* CC unaltered: nothing here may call cpu_set_cc. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* SLB (52) -- SFL.md 11.4: "SLB | 52 | P | 7.2 | Stack & load B | TOS' = B,
 * B' = OP,..,..; OV' = 0".
 *
 * Read at the source as well, because SFL.md's row is again only the summary.
 * Order Code 7.2, "Stack and Load B (SLB) #52" (ocp.pdf PDF p76, sheet 7.1):
 *
 *     Operand length : 32 bits
 *     Description    : The contents of B are copied to an intermediate
 *     register, and the operand is loaded to B.  OV is cleared.  The contents
 *     of the intermediate register are stacked, CAUSING SF TO BE INCREMENTED
 *     BY 1 WORD.  The intermediate register ensures that the operand forms T,
 *     DT, IT and MIT are valid.  The previous contents of B may be used as a
 *     modifier in fetching this operand.
 *     CC             : Unaltered.
 *
 * Two further defects, both the same two as op_slss and op_slsd one chapter ago:
 *
 *   1. SF WAS NEVER ADVANCED.  §7.2 stacks the intermediate register, so a
 *      program using SLB to build a frame silently built nothing.  Note the
 *      figure here is a CONSTANT 1 word -- B is 32 bits and has no ACS, so
 *      unlike §5.9 there is no old-value/new-value asymmetry to get backwards.
 *   2. THE CONDITION CODE WAS BEING SET.  §7.2 says CC: Unaltered.  The call
 *      was annotated "OV' = 0", which described a different effect than the one
 *      it performed: update_psr_flags is cpu_set_cc and clears no overflow.
 *
 * The contents page puts chapter 7 at pp47-53, where no sheet mentions SLB; the
 * section is on p76.  Another instance of the sheet order not following the
 * chapter list, which is why that page is cited here rather than a range.
 *
 * The sibling of the defect just fixed in op_sl, and the same shape: the
 * handler was `B = operand`, i.e. the raw N assigned straight into the register.
 * `OP,..` is a memory reference, so every form that names an address must load
 * the cell's CONTENTS.  The old code handed back the displacement that names
 * the cell -- an address where the program meant data -- and for the literal
 * form it handed back a value truncated to 16 bits, losing N's bits 16-17.
 *
 * The oracle plants SLB in THREE operand forms, which is what makes this
 * unambiguously a live defect rather than a hypothetical one:
 *
 *     PSF1(SLB,0,0)                 imp8004.imp:6242   literal
 *     PF1 (SLB,0,TOS,0)                            literal
 *     PSF1(SLB,1,DVDISP+12)          imp8004.imp:4651  register-indirect
 *     PF1 (SLB,1,0,1+3*(J-1))       imp8004.imp:8453  register-indirect
 *     PF1 (SLB,2,7,0)               imp8004.imp:10040 a third form
 *
 * Under the old handler only the two k=0 sites could have produced the right
 * answer, and then only by coincidence, since the value there happens to be 0.
 *
 * The ordering in `TOS' = B` matters and is easy to get wrong: TOS receives the
 * register's PREVIOUS contents, so B is captured before B is replaced.  SFL.md
 * writes the two effects in that order for the same reason.
 *
 * Note `TOS' = B` and not `TOS',... =` as SL has: TOS holds one word here, so
 * there is no upper half to consider and nothing to zero.  The accumulator width
 * is likewise not imposed -- SLB has no ACS-setting suffix, and this loads at
 * whatever width the PSR already carries rather than inventing one. */
static void op_slb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* The operand is read BEFORE B is stacked: for `SLB .T` the popped item's slot is the one B is about to be
     * written to (imp8004 computes a dynamic array base with `SLB lb; MYB size; SLB .T; SBB .T`, an exchange). */
    uint32_t v;
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        v = insn_lit_load(sys);       /* N is 18 bits; the plain literal */
    else if (sys->cpu->insn_form == ADDR_B)
        v = sys->cpu->B;                 /* `SLB %B`: the B register itself */
    else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        v = mem_read_item(sys, insn_operand_addr(sys, operand), phys);
    }
    cpu_stack_put(sys, 0, sys->cpu->B);  /* TOS' = B, before B is replaced */
    sys->cpu->B = v;
    sys->cpu->SF += 4;                    /* 7.2: "SF to be incremented by 1 word" */
    /* CC unaltered: 7.2 says so.  The call this replaces was labelled
     * "OV' = 0", which misdescribed it -- update_psr_flags is cpu_set_cc
     * and clears no overflow.  The overflow half of 7.2 stays a note. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* SLD (50) -- Order Code section 8.3 (ocp.pdf PDF page 89, read directly):
 *
 *     8.3  Stack and Load DR (SLD) #50
 *          Operand length : 64 bits
 *          Description : The contents of DR are copied to an intermediate
 *          register.  The operand is loaded to DR, and the contents of the
 *          intermediate register are stacked, CAUSING SF TO BE INCREMENTED BY 2
 *          WORDS.  The intermediate register ensures that the operand forms T,
 *          DT, IT and MIT are valid.
 *          "If accessed indirectly, the operand, rather than the descriptor
 *           used to load it, is left in DR.  CC is set to indicate the type of
 *           descriptor loaded."
 *
 * Four effects, and the handler had one of them.  It was
 *
 *     TOS = DR; DR = operand;
 *
 * which gets TOS right and everything else wrong:
 *
 *   1. DR' = OP was the RAW N, not a load.  A memory form did not read memory;
 *      a literal came from the operand field rather than the operand proper.
 *   2. It was 32 bits wide where the manual says 64 -- the same half-descriptor
 *      defect op_ld had, and DR_HI now exists to make the fix possible.
 *   3. SF was not incremented AT ALL, let alone by 2.  SLD stacks a 64-bit
 *      item, so the frame moves two words; not moving it is what left PRCL the
 *      only instruction in the file that knew how to build a frame.
 *   4. CC was never set.  The type table is the same one sheets 8.1 and 8.2
 *      give -- CC 0/1/2/3 for descriptor types 0/1/2/3 -- so CC = DR & 3, the
 *      same line op_ld uses.
 *
 * The intermediate register is why TOS gets the OLD DR even though DR is loaded
 * first, and it is not observable: stacking the pre-load value and reloading it
 * afterwards is the same thing.  It matters only because it is what makes the
 * T/DT/IT/MIT operand forms valid, and this handler does not accept them. */
static void op_sld(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t old_dr = sys->cpu->DR;      /* the intermediate register */
    uint32_t old_dr_hi = sys->cpu->DR_HI;
    uint32_t v, vhi;
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        v = insn_lit_load(sys);        /* N is 18 bits; the high word is 0 */
        vhi = 0;
    } else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        v    = mem_read32_phys(sys, phys);
        vhi  = mem_read32_phys(sys, pnext(sys, phys));
    }
    cpu_stack_put(sys, 0, old_dr);       /* stacked AFTER the load, per 8.3 */
    cpu_stack_put(sys, 4, old_dr_hi);
    sys->cpu->DR     = v;
    sys->cpu->DR_HI  = vhi;
    cpu_set_cc(sys, desc_type_of(sys->cpu->DR));   /* type of descriptor */
    sys->cpu->SF    += 8;                /* a 64-bit item stacks two words */
    sys->master_beats += 2;
}
/* SLSS (42) -- SFL.md 11.4: "SLSS | 42 | P | 5.9 | Stack, set ACS 32 & load |
 * TOS' = ACC, ACS' = 32, ACC' = OP,..,..".
 *
 * Three effects, and the handler had one of them plus noise:
 *
 *     { (void)reg; sys->cpu->TOS = sys->cpu->ACC;
 *       sys->cpu->ACC = operand;
 *       cpu_set_acs(sys, 32 == 32 ? 1 : (32 == 64 ? 2 : 3));   <- always 1
 *       ... }
 *
 *   1. `TOS' = ACC` was right, and must happen BEFORE ACC is replaced.
 *   2. `ACS' = 32` was right, but arrived as a constant-folded ternary --
 *      `32 == 32 ? 1 : (32 == 64 ? 2 : 3)` -- whose dead branches read like
 *      three selectable widths when there is only one.  It is just `1`, and
 *      that is what cpu_set_acs is given now.  The same shape in op_slsd and
 *      op_slsq selects a real width, so it was at least consistent there; here
 *      it was obscuring a literal.
 *   3. `ACC' = OP,..,..` was WRONG: the raw N was assigned to the accumulator,
 *      the same defect fixed in op_sl and op_slb.  This is a LOAD -- it has to
 *      read the store for every form that names a cell.
 *
 * It is live in three operand forms in the oracle:
 *
 *     PSF1 (SLSS,0,LINE)                     imp8004.imp:5100  literal
 *     PSF1 (SLSS,1,20)                       imp8004.imp:9836  (LNB+N)
 *     PF1   (SLSS,2,AREA,DISP+8)             imp8004.imp:7686  (!"LWB TO ACC")
 *
 * `PF1`'s third argument is KPP, so :7686 plants a register-based form -- which
 * means SLSS has to go through insn_operand_addr like every other addressing
 * form, not just the two SFL source notations.
 *
 * The literal reading is the one already established for this family and pinned
 * by the corrected LB check: `op_load` and `op_lss` both branch on k"=0 and load
 * the value.  ACC_HI is cleared because ACS' = 32 means the accumulator is 32
 * bits wide afterwards and a 32-bit load leaves no upper half -- the same
 * treatment op_lss gives it.
 *
 * Section 5.9 read at the source (ocp.pdf PDF p57, sheet 5.6) supplies two
 * effects this handler did not have, and corrects one it had wrongly:
 *
 *     Operand length : New value of ACS
 *     Description    : The contents of ACC (length determined by the ORIGINAL
 *     value of ACS) are copied to an intermediate register.  ...  The operand,
 *     of length determined by the NEW value of ACS, is loaded to ACC; and the
 *     contents of the intermediate register are stacked (causing SF to be
 *     incremented by the OLD value of ACS).  ...
 *     OV : is cleared.      CC : Unaltered.
 *
 * So: SF IS incremented, and by the OLD ACS -- the handler never moved it at
 * all, which is the defect op_sl and op_slsd had in the same family.  And CC is
 * UNALTERED, so the `update_psr_flags` this handler used to call has gone: that
 * call is `cpu_set_cc`, and it was the one load in this family reporting a
 * condition the manual says it does not report.  Note the sheet is silent on
 * OV and the summary row in Appendix 2 (p199) says "OV' = 0"; clearing OV is
 * still not expressible here and stays a note.
 *
 * The old-ACS/new-ACS asymmetry is why `old_acs` is read before `cpu_set_acs`:
 * the item pushed is OLD-ACS wide, the item loaded is NEW-ACS wide.
 *
 * One width the handler cannot show: at the old ACS = 2 the intermediate
 * register holds 64 bits and TOS is one word, so the upper half is discarded.
 * SF still advances by the full two, which is the observable part.
 *
 * SLSD and SLSQ are the same instruction at 64 and 128 bits.  SLSD is fixed by
 * this reading in its own right; SLSQ still needs an ACS this machine does not
 * model, and still refuses rather than half-installing one. */
static void op_slss(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t old_acs = cpu_get_acs(sys); /* the width of what gets stacked */
    if (!int_acs_ok(sys, old_acs, 0x42)) return;  /* 13.0: no 128-bit accumulator */
    /* The operand is read BEFORE ACC is stacked.  For `SLSS .T` the decode has already popped the top item, so
     * the operand's slot is the very slot ACC is about to be written to; stacking first made the load read ACC
     * back and lost the old item (the exchange idiom `SLSS .T` = ACC <-> TOS). */
    uint32_t v;
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        v = insn_lit_load(sys);       /* k"=0: N is the value, 18 bits wide */
    else if (sys->cpu->insn_form == ADDR_B)
        v = sys->cpu->B;                 /* `SLSS %B`: the B register itself */
    else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        v = mem_read_item(sys, insn_operand_addr(sys, operand), phys);   /* an 8/16-bit item through a descriptor is zero-extended */
    }
    cpu_stack_put(sys, 0, sys->cpu->ACC);   /* TOS' = ACC, before ACC is replaced */
    if (old_acs >= 2) cpu_stack_put(sys, 4, sys->cpu->ACC_HI);
    if (old_acs == 3) { cpu_stack_put(sys, 8, sys->cpu->ACC_Q2); cpu_stack_put(sys, 12, sys->cpu->ACC_Q3); }
    cpu_set_acs(sys, 1);                /* ACS' = 32 */
    sys->cpu->ACC_HI = 0;                /* a 32-bit load leaves no upper half */
    sys->cpu->ACC = v;
    sys->cpu->SF += (old_acs == 3 ? 16u : old_acs * 4u);   /* 5.9: SF incremented by the OLD ACS words */
    /* CC unaltered: 5.9 says so, and update_psr_flags is cpu_set_cc. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* SLSD (44) -- SFL.md 11.4: "SLSD | 44 | P | 5.9 | Stack, set ACS 64 & load |
 * TOS' = ACC, ACS' = 64, ACC' = OP,..,..".
 *
 * Identical to LSD (SFL.md 1101: "Set ACS 64 & load | ACS = 64,
 * ACC' = OP,..,..; OV' = 0") with one extra effect at the front, so this is
 * op_lsd with `TOS' = ACC` taken FIRST -- and first matters, because the link
 * must capture the accumulator's contents before ACC and ACC_HI are replaced.
 * SFL.md writes the effects in that order for the same reason.
 *
 * The old handler had none of the 64-bit half:
 *
 *     { TOS = ACC; ACC = operand; cpu_set_acs(sys, 64 == 32 ? 1 : (64 == 64 ? 2 : 3)); ... }
 *
 * so it set the width and then loaded 32 bits of it -- ACC_HI was never written,
 * leaving a register that claims to be 64 bits wide and holds a stale upper
 * half.  That is the same half-perform op_slsq commits at 128 bits, and the
 * reason op_stuh reports instead of guessing.
 *
 * The load itself was also the wrong one: `ACC' = OP,..,..` is a memory
 * reference, and the raw N was assigned to the accumulator.
 *
 * The oracle writes SLSD in both forms --
 *
 *     PSF1(SLSD,0,1)         imp8004.imp:7012   literal
 *     PF1 (SLSD,0,TOS,0)     imp8004.imp:9925   TOS-relative, and again at
 *                                                    :9928, :9932, :9957
 *
 * so the literal branch is live rather than theoretical.  The literal form
 * zero-extends, which is op_lsd's established behaviour and the only sensible
 * reading: N is 18 bits and cannot fill 64 of them.
 *
 * ASKED FOR AND ANSWERED.  An earlier session left the question open here --
 * "update_psr_flags is called because op_lsd calls it, though the SLSD row does
 * not mention OV' -- the set-ACS rows (5.9) are silent on it where the plain rows
 * (5.8, 7.1, 7.2) say 'OV' = 0'.  Flagged rather than invented: if the manual
 * says the 64-bit stack-and-load leaves OV alone, this one call is the thing to
 * remove."  Section 5.9 has since been read at the source (ocp.pdf PDF p57,
 * sheet 5.6) and it settles both halves:
 *
 *     5.9 Stack, Set ACS 32 & Load (SLSS) #42
 *         Stack, Set ACS 64 & Load (SLSD) #44
 *         Stack, Set ACS 128 & Load (SLSQ) #46
 *     Operand length : New value of ACS
 *     Description    : The contents of ACC (length determined by the ORIGINAL
 *     value of ACS) are copied to an intermediate register.  ACS is set in a way
 *     depending on which of three versions of the instructions are used.  The
 *     operand, of length determined by the NEW value of ACS, is loaded to ACC;
 *     and the contents of the intermediate register are stacked (causing SF to
 *     be incremented by the OLD value of ACS).  ...
 *     OV : is cleared.
 *     CC : Unaltered.
 *
 * Two things follow, and both were wrong here.
 *
 *   1. CC IS UNALTERED, so `update_psr_flags` -- which is `cpu_set_cc` and
 *      nothing else -- must go.  The silence this comment used to cite was in
 *      Appendix 2's one-line summary row (p199), not in the section body.
 *   2. SF IS INCREMENTED BY THE OLD ACS.  The handler never moved SF at all,
 *      so SLSD stacked the old accumulator and left the frame where it was --
 *      the identical defect op_sl had, in the same family, one page earlier.
 *
 * The asymmetry between the two ACS values is the whole point of the sheet and
 * is easy to get backwards: the item pushed is OLD-ACS wide, the item loaded is
 * NEW-ACS wide.  So the figure added to SF is the accumulator width BEFORE
 * `cpu_set_acs`, and it must be read before, not after.
 *
 * OV being cleared is not implemented, for the reason given in op_sl: nothing
 * here can clear OV deliberately.
 *
 * 64-bit items are two words (PSD 2.5.1 4.1.3, "The entry is a 64-bit double
 * word"), hence ACC_HI = mem[phys + 4]. */
static void op_slsd(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t old_acs = cpu_get_acs(sys); /* the width of what gets stacked */
    if (!int_acs_ok(sys, old_acs, 0x44)) return;  /* 13.0: no 128-bit accumulator */
    /* Read the operand BEFORE stacking ACC: for `SLSD .T` the operand's slots are the ones ACC is about to
     * be written to (see op_slss). */
    uint32_t n_acc = 0, n_hi = 0;
    /* ACC is the MORE significant word; zero-extending a literal clears it and places
     * the value in ACC_HI, the LESS significant word -- the mirror image of op_lsd's
     * same literal form. */
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        n_hi = insn_lit_load(sys);   /* N is 18 bits; zero-extends */
    else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        n_acc = mem_read32_phys(sys, phys);
        n_hi  = mem_read32_phys(sys, pnext(sys, phys));
    }
    cpu_stack_put(sys, 0, sys->cpu->ACC);   /* TOS' = ACC, before ACC is replaced */
    if (old_acs >= 2) cpu_stack_put(sys, 4, sys->cpu->ACC_HI);
    if (old_acs == 3) { cpu_stack_put(sys, 8, sys->cpu->ACC_Q2); cpu_stack_put(sys, 12, sys->cpu->ACC_Q3); }
    cpu_set_acs(sys, 2);                /* ACS' = 64 */
    sys->cpu->ACC    = n_acc;
    sys->cpu->ACC_HI = n_hi;
    sys->cpu->SF += (old_acs == 3 ? 16u : old_acs * 4u);   /* 5.9: SF incremented by the OLD ACS words */
    /* CC unaltered: 5.9 says so, and update_psr_flags is cpu_set_cc. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* SLSQ (46) -- Order Code 5.9: "TOS' = ACC, ACS' = 128, ACC' = OP,..,..".  The 128-bit accumulator is ACC, ACC_HI, ACC_Q2, ACC_Q3. */
static void op_slsq(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* SLSQ (5.9): TOS' = ACC (the OLD width: 1, 2 or 4 words), ACS' = 128, ACC' = the 128-bit operand.  The operand is
     * read BEFORE ACC is stacked (for `SLSQ .T` its slots are the ones ACC is about to be written to). */
    uint8_t old_acs = cpu_get_acs(sys);
    uint32_t w[4] = {0, 0, 0, 0};
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED) {
        w[3] = insn_lit_load(sys);                   /* a literal is right-justified */
    } else {
        uint32_t addr = insn_operand_addr(sys, operand);
        for (int i = 0; i < 4; i++) {
            uint32_t phys = mmu_translate_check(sys, addr + 4u * (uint32_t)i);
            if (phys == ~0u) { sys->master_beats += 2; return; }
            w[i] = mem_read32_phys(sys, phys);
        }
    }
    cpu_stack_put(sys, 0, sys->cpu->ACC);
    if (old_acs >= 2) cpu_stack_put(sys, 4, sys->cpu->ACC_HI);
    if (old_acs == 3) { cpu_stack_put(sys, 8, sys->cpu->ACC_Q2); cpu_stack_put(sys, 12, sys->cpu->ACC_Q3); }
    sys->cpu->SF += (old_acs == 3 ? 4u : old_acs) * 4u;
    sys->cpu->ACC = w[0]; sys->cpu->ACC_HI = w[1]; sys->cpu->ACC_Q2 = w[2]; sys->cpu->ACC_Q3 = w[3];
    cpu_set_acs(sys, 3);
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* LD (78) -- Order Code sheet 8.1, read directly from ocp.pdf (PDF page 87):
 *
 *     8.1  Load DR (LD) #78
 *          Operand length : 64 bits
 *          Description    : The operand is transferred to DR.  If it is accessed
 *                           indirectly the operand, rather than the descriptor
 *                           used to access it, is left in DR.  CC is set to
 *                           indicate the type of descriptor loaded.
 *          CC : 0 Type 0 ... 1 Type 1 ... 2 Type 2 ... 3 Type 3
 *
 * So this handler is wrong in BOTH respects, and not by a small margin:
 *
 *   1. It loads 32 bits.  A descriptor is 64 (Order Code section 2: "All
 *      descriptors are 64 bits in length"), so the second word is dropped and
 *      DR is left holding half a descriptor.  `system_t` has no DR_HI, which is
 *      why this cannot simply be widened here -- see op_lda, which refuses for
 *      the same reason and says so.
 *   2. It never sets CC.  The CC = descriptor-type clause is Fig 37, not a stray
 *      sentence, and SFL.md:1095 attributes it to this instruction.
 *
 * `op_ldrl` below is currently the same body as this, which makes both wrong the
 * same two ways at once.
 *
 * The layout inside the 64-bit descriptor is settled -- op_lda carries it, read
 * from the primary source: Type is bits 0-1, so CC = DR & 3.  What is not yet
 * pinned is whether the descriptor's m.s word is the lower-addressed word in
 *
 *
 * Fig 37 then settles the in-store order as well: it draws DR as two words
 * with Type in the FIRST, and that first word going to the LOWER stack
 * address (LNB+5) with the second at LNB+6.  So the descriptor at `phys`
 * has DR = mem[phys] and DR_HI = mem[phys+4], and the missing condition
 * code is `DR & 3` -- Type is bits 0-1 and nothing else claims them.
 *
 * "If it is accessed indirectly the operand, rather than the descriptor used
 * to access it, is left in DR" is why this reads the operand's ADDRESS rather
 * than the descriptor that points at it: insn_operand_addr has already done the
 * descriptor evaluation. */
static void op_ld(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) { sys->master_beats += 2; return; }
    /* A descriptor is two words, first word low: DR = bits 0-31, DR_HI = bits
     * 32-63 (fig 37 puts the Type word at the lower address). */
    sys->cpu->DR    = mem_read32_phys(sys, phys);
    sys->cpu->DR_HI = mem_read32_phys(sys, pnext(sys, phys));
    cpu_set_cc(sys, desc_type_of(sys->cpu->DR));   /* CC' = (DR)' type */
    sys->master_beats += 2;
}
/* LDRL (70) -- Order Code sheet 8.2 (PDF page 87-88) and fig 38 (page 88):
 *
 *     8.2  Load Relative (LDRL) #70 (see fig 38)
 *          Operand length : 64 bits
 *          Description    : The operand is transferred to DR, with its least
 *                           significant 32 bits (the address field) augmented by
 *                           the value of its own byte address.  Carry out of the
 *                           address field resulting from this addition is
 *                           ignored.  Thus, if the operand (the item in store)
 *                           starts in byte x and is a descriptor pointing at
 *                           location y, that descriptor is left in DR with its
 *                           address adjusted to point at location (x+y) -- x need
 *                           not be a multiple of 4.
 *
 * This is why the instruction is called "load RELATIVE", and the handler does
 * no addition at all: it loads the descriptor's address field unchanged, which
 * points at y instead of at x+y.  SFL.md:1098 records it as
 * "DR' = OP,.. + OP address; CC' = descriptor type" -- both halves missing, and
 * the body identical to op_ld.
 *
 * "x need not be a multiple of 4" also means the operand's own byte address is
 * the value that is added, not the translated physical address and not a word
 * address -- so this is not expressible with insn_operand_addr() alone.
 *
 * What was missing, and is now done.  The augmentation is on DR's ADDRESS field, which is bits 32-63 -- that is,
 * DR_HI -- and the value added is "the operand's own byte address", i.e. the
 * byte address the operand was fetched from.  "x need not be a multiple of 4"
 * means that is not the translated physical address and not a word address, so
 * this needs the pre-translation address as well as the post-translation one.
 * "Carry out of the address field resulting from this addition is ignored",
 * which a uint32_t wrap does for free.
 *
 * The descriptor is loaded and then adjusted -- it is the same 64 bits as LD
 * loads, with DR_HI replaced. */
static void op_ldrl(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* The operand's own byte address, BEFORE translation: the manual is explicit
     * that it need not be a multiple of 4, so it is the virtual address. */
    uint32_t self_addr = insn_operand_addr(sys, operand);
    uint32_t phys = mmu_translate_check(sys, self_addr);
    if (phys == ~0u) { sys->master_beats += 2; return; }
    sys->cpu->DR    = mem_read32_phys(sys, phys);
    sys->cpu->DR_HI = mem_read32_phys(sys, pnext(sys, phys))
                   + self_addr;        /* address field augmented by it */
    cpu_set_cc(sys, desc_type_of(sys->cpu->DR));   /* CC' = (DR)' type */
    sys->master_beats += 2;
}
/* LDA (72) -- Order Code section 8.5 (ocp.pdf PDF page 90):
 *
 *     8.5  Load Address (LDA) #72
 *          Operand length : 32 bits
 *          Description    : The operand is loaded to the LESS significant 32
 *                           bits of DR.  The MORE significant 32 bits are
 *                           unaltered unless an indirect form is used, in which
 *                           case they will be replaced by the corresponding bits
 *                           of the descriptor used to access the operand.
 *          CC : Unaltered.
 *
 * So this is a 32-bit load into DR's low half -- the byte-address half, which is
 * what "load ADDRESS" should fetch -- and the classification half (Type, Size,
 * Signed, USC, BCI, Bound/Length) is left alone.
 *
 * This CORRECTS an earlier note here. It refused, on the grounds that
 * SFL.md:1096 writes the effect as `DR',..,.. = OP,..` and that a 64-bit load
 * would not fit a one-word DR. The Order Code says "Operand length: 32 bits",
 * and it is LDRL and LD -- not these -- that are 64-bit. The refusal reached
 * the right verdict for the wrong reason, and the reason was wrong in a way
 * that would have misled whoever implemented it from here.  SFL.md's row is
 * simply inaccurate; the manual is not.
 *
 * NOT implemented here: the indirect-form clause. "Replaced by the corresponding
 * bits of the descriptor used to access the operand" needs the descriptor itself,
 * and insn_operand_addr() returns the operand's final address with the
 * descriptor already consumed.  The direct case below is exact; an indirect
 * operand leaves the classification half stale, which is better than the old
 * behaviour and still short of the spec.  CC is deliberately not touched --
 * "Unaltered" is stated, and update_psr_flags() would alter it. */
static void op_lda(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED) {
        sys->cpu->DR_HI = insn_lit_load(sys);     /* a literal is the value (sign-extended like every load), not an address */
        sys->master_beats += 2;
        return;
    }
    if (sys->cpu->insn_form == ADDR_B) {          /* `LDA %B`: the operand is the B register itself */
        sys->cpu->DR_HI = sys->cpu->B;
        sys->master_beats += 2;
        return;
    }
    uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) { sys->master_beats += 2; return; }
    sys->cpu->DR_HI = mem_read32_phys(sys, phys);  /* low 32 bits */
    sys->master_beats += 2;
}

/* LDTB (74) -- Order Code section 8.6 (ocp.pdf PDF page 91):
 *
 *     8.6  Load Type and Bound (LDTB) #74 (see fig 39)
 *          Operand length : 32 bits
 *          Description    : The operand is loaded to the MORE significant 32
 *                           bits of DR.  The LESS significant 32 bits are
 *                           unaltered unless an indirect address form is used,
 *                           in which case they will be replaced by the address
 *                           (unmodified) from the descriptor used to access the
 *                           operand.
 *          CC : Unaltered.
 *
 * The mirror of LDA: this loads the CLASSIFICATION half -- Type, Size, Signed,
 * USC, BCI, Bound/Length -- and leaves the byte-address half alone.  "Load Type
 * and Bound" beside "Load Address", each fetching one half of a descriptor, only
 * makes sense once you know a descriptor is two words (section 2).
 *
 * CORRECTS an earlier refusal here. SFL.md:1099 writes `DR',..,.. = OP,..` and
 * this used to refuse on that basis -- 64 bits will not fit a one-word DR.  The
 * manual says "Operand length: 32 bits", and it is LD and LDRL that are 64-bit.
 * The refusal reached the right verdict for the wrong reason.
 *
 * CC is deliberately NOT touched: "Unaltered" is stated, and update_psr_flags()
 * would alter it.
 *
 * Not implemented: the indirect-form clause, as at op_lda. */

static void op_ldtb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED) {
        sys->cpu->DR = insn_n_unsigned(sys);      /* a literal is the value, not an address */
        sys->master_beats += 2;
        return;
    }
    if (sys->cpu->insn_form == ADDR_B) {          /* `LDTB %B`: the operand is the B register itself, as for LDA */
        sys->cpu->DR = sys->cpu->B;
        sys->master_beats += 2;
        return;
    }
    uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) { sys->master_beats += 2; return; }
    sys->cpu->DR = mem_read32_phys(sys, phys);     /* m.s 32 bits */
    sys->master_beats += 2;
}
/* LDB (76) -- Order Code section 8.7 (ocp.pdf PDF page 92):
 *
 *     8.7  Load Bound (LDB) (see fig 40)
 *          Operand length : 32 bits
 *          Description    : The least significant 24 bits of the operand are
 *                           loaded to bits 8-31 of DR.  The remaining bits of DR
 *                           are unaltered unless an indirect address form is
 *                           used, in which case they will be replaced by the
 *                           corresponding bits (address field unmodified) of the
 *                           descriptor used to access the operand.  Bits 0-7 of
 *                           the operand are ignored.
 *          CC : Unaltered.
 *
 * AN AUDIT FINDING THAT DID NOT SURVIVE CONTACT WITH THE SOURCE.  The 2026-10-01
 * audit called this handler's `(val & 0xFFFFFF) << 8` a defect with "no
 * derivation on record", on the strength of SFL.md:1097 carrying its own warning
 * that the "OCR of the effect field is unclear".  Read against section 8.7 the
 * shift is exactly what the manual asks for: operand bits 0-23 go to DR bits
 * 8-31, which is what `<< 8` does.  The `& 0xFF` preserves DR bits 0-7, and the
 * `& 0xFFFFFF` drops operand bits 24-31, which is "bits 0-7 of the operand are
 * ignored" after the shift.  All three terms are right.
 *
 * The one term that IS dead is the leading `(DR & 0xFFFFFF0000000000ULL)`, and
 * it is dead harmlessly rather than harmfully: DR is a uint32_t, the usual
 * arithmetic conversions promote it to uint64_t, and no value of DR has a bit
 * above 31, so the term is always 0 -- and it is OR-ed in, so it contributes
 * nothing to the result.  The handler is unchanged; it is pinned by
 * test_ldb_inserts_the_bound_field so a later edit cannot "tidy" the dead term
 * into something that stops OR-ing in zero.
 *
 * Not implemented, as at op_lda/op_ldtb: the indirect-form clause. */
static void op_ldb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t val = 0;
    if (!arith_operand(sys, operand, &val)) { sys->master_beats += 2; return; }   /* literal, B, or store */
    /* The bound is the LOW 24 bits of the descriptor's first word ("bits 8-31", numbered from the
     * left) and the type byte above it is kept: `LDTB X'18000000'; LDB %B` builds the byte-string
     * descriptor X'18000000'|B.  This put the operand's low 24 bits at DR bits 8-31 counted from
     * the right, which wiped the type byte and shifted the bound up a byte.  CC untouched --
     * the manual says "Unaltered". */
    sys->cpu->DR = (sys->cpu->DR & 0xFF000000u) | (val & 0x00FFFFFFu);
    sys->master_beats += 2;
}
/* STD (58) -- Order Code section 8.4 (ocp.pdf PDF page 90):
 *
 *     8.4  Store DR (STD) #58
 *          Operand length : 64 bits
 *          Description    : The contents of DR are stored in the operand
 *                           location.  Indirect address forms are NOT permitted.
 *          CC : Unaltered.
 *
 * So this stores BOTH words.  It wrote DR alone, so the byte-address half of
 * whatever it stored kept whatever was already there -- the same half-descriptor
 * defect op_ld had, in the other direction.
 *
 * "Indirect address forms are not permitted" is NOT enforced: refusing one needs
 * the operand form distinguishable from a direct one here, and
 * insn_operand_addr() has already evaluated whatever was there.  An indirect form
 * currently stores through the descriptor it names, rather than raising the
 * program error the manual specifies.  Flagged rather than guessed at. */

/* STD (58) -- SFL.md 11.4: "Store DR | OP' = DR,..,.." (a 64-bit descriptor, now
 * that DR_HI exists), and SFL.md 5.3 for the frame rule: a store through the
 * k"=6 row increments SF by ceil(operand length / 32) WORDS.
 *
 * 64 bits is TWO words, not one.  op_std wrote both halves and advanced the
 * frame by nothing at all, so a `.T`-form STD left SF where it was while
 * consuming two words of frame -- the stack pointer and the data disagreeing
 * about where the top is.
 *
 * ST (48) is 32 bits and advances by 1; this is the same rule with the item's
 * own length, which is what the ceiling in 5.3 is for.  STB is a byte and will
 * need its own figure; it is deliberately not routed through here. */
static void op_std(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    if (sys->cpu->is_operand_valid) {
        uint64_t val = (((uint64_t)sys->cpu->DR << 32) | (uint64_t)sys->cpu->DR_HI);
        cpu_image_store_write(sys, sys->cpu->is_operand_loc, val);
        sys->master_beats += 2;
        return;
    }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u) {
        mem_write32_xlated(sys, phys,     sys->cpu->DR);
        store_second(sys, phys, sys->cpu->DR_HI);
    }
    store_advance_frame_if_top_of_stack(sys, 2);   /* ceil(64 / 32) */
    sys->master_beats += 2;
}
/* The k"=6 frame advance (SFL.md 5.3: a store through the top-of-stack row
 * increments SF by ceil(operand length / 32) words) applies to EVERY store-type
 * instruction, not just ST.  It was implemented in op_st and then in op_stsf and
 * op_std, leaving these five writing through `.T` without moving the frame: the
 * data went in at the frame top while SF stayed where it was, so the two
 * disagreed about where the top was.
 *
 * All five store a single 32-bit word through mem_write32_acr, so the figure is
 * ceil(32/32) = 1 for each.  op_stuh's trap paths store nothing and return
 * early, so they never reach the call -- which is correct: a refused store must
 * not push a frame. */

static void op_stb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; if (cpu_store_to_literal(sys, 0x5A)) { sys->master_beats += 2; return; }
    /* An image-store operand names a hardware register, so it is resolved here
     * rather than translated -- the same shape as op_st, and for the same reason.
     *
     * This is Store B (7.3, `OP' = B`, 32 bits), not a byte store, and EMAS uses it
     * against image store locations 64 times: `*STB_ISA` in the block-2 trunk
     * diagnostic (chop22bs.imp:2343), `*STB_(%DR)` to put a value into the
     * descriptor register itself (gutils/bench.imp:310, gutils/calc.imp:351).  With
     * this missing, all 64 fell through to the memory path with insn_addr =
     * CPU_VA_INVALID and silently did nothing. */
    if (sys->cpu->is_operand_valid) {
        cpu_image_store_write(sys, sys->cpu->is_operand_loc, sys->cpu->B);
        sys->master_beats += 2;
        return;
    }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u && sys->cpu->insn_item >= ITEM_BIT) {
        mem_write_bit(sys, insn_operand_addr(sys, operand), sys->cpu->B);
    } else if (phys != ~0u && (sys->cpu->insn_item == 1u || sys->cpu->insn_item == 2u)) {
        /* A byte or halfword item reached through a descriptor takes the low-order bits of B, as for ST: the
         * subsystem's `STB (DR+0)` writes a string's length byte. */
        const uint32_t va = insn_operand_addr(sys, operand), n = sys->cpu->insn_item;
        for (uint32_t i = 0; i < n; i++)
            mem_write8_acr(sys, va + i, (uint8_t)(sys->cpu->B >> (8u * (n - 1u - i))), cpu_get_acr(sys));
    } else if (phys != ~0u) mem_write32_xlated(sys, phys, sys->cpu->B);
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 2;
}
/* STCT (36) and LCT (30) -- Order Code 11.4, ocp.pdf p185 sheet 11.4.
 *
 *     Store CTB (STCT) #36
 *       Operand length : 32 bits
 *       Description: The contents of CTB, expanded to a 32-bit byte address by
 *                     concatenating two zero bits on the right, is stored.
 *       CC : Unaltered.
 *       Program errors: Operand addressing errors; Literal operand (12.8/12.1);
 *                       Non-zero bits of stored item truncated.
 *
 *     Load CTB (LCT) #30 (see fig 69)
 *       Operand length : 32 bits
 *       Description: Bits 0-29 of the operand are loaded to CTB.  Bits 30, 31
 *                     are ignored.
 *       CC : Unaltered.
 *       Program errors: Operand addressing errors.
 *
 * "ON THE RIGHT" IS THE HIGH END.  The sheet means it, because this document
 * draws its bit fields with bit 0 on the LEFT: Fig 67's accumulator diagrams run
 * "0 ... 7 8 ... 31" and Fig 68's ACT operand runs "0 SSN 13" then "4 ... 29 31"
 * left to right.  So the two zero bits go at bits 30-31 and the stored word is
 * CTB itself -- not CTB shifted left by two, which is what "on the right" means
 * in the ordinary reading and which would store four times the address.
 *
 * The listed "Non-zero bits of stored item truncated" error is unreachable here
 * and is deliberately NOT faked: op_lct is the only writer of CTB in this tree
 * and 11.4 tells it to drop bits 30-31, so the condition cannot arise.  The
 * store below still masks, so that a value arriving some other way is not
 * silently truncated either.
 *
 * BOTH HANDLERS HAD THE SAME TWO DEFECTS.  op_lct assigned its `operand`
 * argument -- the raw 18-bit N -- straight to CTB, where 11.4 says "bits 0-29 of
 * the OPERAND": with the (CTB+N) form, `CTB' = (CTB+4)` stored the displacement
 * 4 and every later (CTB+N) access went to base 4, which is the identical bug
 * op_load and op_lss had.  And it kept bits 30-31, which
 * the sheet says are ignored.  op_stct was missing the store-to-literal program
 * error the sheet lists second, so `STCT 'n'` wrote to whatever the literal
 * decode produced and reported nothing. */
static void op_stct(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; if (cpu_store_to_literal(sys, 0x36)) { sys->master_beats += 2; return; }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u)
        mem_write32_xlated(sys, phys, sys->cpu->CTB & ~3u);
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 2;
}
/* SSN, the system stack number, in the low 14 bits of a stack descriptor
 * (Order Code Fig 22: "bits 0-13 SSN, bits 14-29 SF, bits 30-31 00").  It is
 * compared against by LLN (Order Code 4.2) and stored by STLN/STSF, so it has to be a
 * fixed value; CPU_SSN is 4 and is defined in vme.h beside SYSTEM_STACK_BASE, with the
 * EMAS evidence.  It used to be derived here as SYSTEM_STACK_BASE >> 2, which is
 * wrong twice over -- a segment number comes from a byte address by >> 18, and the
 * address it was derived from (0xF00) was itself inside the OCP microprogram. */
#define CPU_SSN_FIELD_MASK 0x3FFFu

/* The 32-bit STACK DESCRIPTOR that STLN, STSF and PRCL write, and that LLN's
 * operand carries: "The contents of SF, expanded to a 32-bit byte address by
 * concatenating the contents of SSN on the left and 2 zero bits on the right,
 * is stored" (Order Code 4.7, and 4.8c for LNB).
 *
 * So SSN is the HIGH part and the word's low two bits are always zero, because
 * `value` is a word address and a word occupies four bytes:
 *
 * Order Code Fig 18, "STORE LNB (STLN)" (ocp.pdf PDF page 46, Sheet 4.3), shows
 * the item STLN writes:
 *
 *          0 ───────────── 13 | 14 ───────────── 29 | 30  31
 *          [      SSN       ] | [       LNB        ] | [ 0  0 ]
 *
 * SSN IN THE LOW 14 BITS, LNB AT 14-29, bits 30-31 zero.  That is what
 * op_lln reads (ssn_field = operand & 0x3FFF, lnb_field = (operand >> 14)), so
 * the two halves now agree.
 *
 * THIS WAS WRONG AND THE PREVIOUS COMMENT WAS WRONG TOO.  It said the layout had
 * been "built the other way round once -- SSN in the low 14 bits and the value
 * at 14-31" -- and that it was changed because "the prose in 4.7 settles the
 * direction".  It was changed AWAY from the correct layout on the strength of a
 * reading of Fig 22 that the figure itself contradicts.  Fig 18 is the figure
 * that governs the STORED item, it is unambiguous, and it agrees with the
 * reader.  So the direction is now the other way, and this function had been the
 * wrong half of the pair: op_lln and cpu_stack_descriptor were exact byte-swaps
 * of one another, which is the conflict handover section 4.1 records.
 *
 * Recovered: LNB = (descriptor >> 14) & 0xFFFF, SSN = descriptor & 0x3FFF.
 * Fig 18 also notes "Literal operands not permitted", which is why this builds
 * the pair rather than passing one through.
 */
/* LNB and SF are BYTE addresses: `SSN<<18 | displacement` once a process has been started by ACT or
 * the PSD 9.3 load (Figure 4 words 0 and 4; CHOPFIX writes `R_LNB=STACKSEG<<18`), or just the
 * displacement for the IPL-constant stack and the older tests.  A stacked word is four bytes, so
 * everything that moves SF by a word count multiplies by four.
 *
 * STLN and STSF store the item Figure 18 describes: SSN in bits 0-13 -- the TOP fourteen -- and
 * the displacement below it, so the program takes the stack segment with `& X'FFFC0000'` and the
 * displacement with `& X'3FFFF'` (chop22bs.imp ENTER does both).  The earlier layout put SSN in the
 * low bits, reading "bits 0-13" from the wrong end. */
static inline uint32_t cpu_stack_descriptor(system_t *sys, uint32_t reg) {
    return ((sys->cpu->SSN & CPU_SSN_FIELD_MASK) << 18) | (reg & 0x3FFFFu);
}

/* A SECOND, DIFFERENT descriptor -- and the reason the first one kept being
 * wrong.
 *
 * Order Code 4.7 (STSF) says, in the words the e2e suite transcribes: "The
 * contents of SF, expanded to a 32-bit byte address by concatenating the
 * contents of SSN on the left and 2 zero bits on the right, is stored."  That
 * is SSN HIGH and the value shifted up by two -- the SEGMENT:BYTE form.
 *
 * Fig 18 (STLN), by contrast, is SSN in the LOW 14 bits and the LNB at 14-29.
 *
 * They are different instructions storing different things -- an SSN/LNB pair
 * versus an SSN-qualified byte address -- and the emulator routed BOTH through
 * one helper.  That is where the byte-swap conflict in handover section 4.1 came
 * from: one function was being asked to be two layouts, and whichever it was
 * given, one of the two instructions was wrong.  They are now separate.
 *
 * Not derived by inference: Fig 18 was read from ocp.pdf page 46, and the 4.7
 * wording is quoted verbatim in tests/e2e_run_test.py. */
static inline uint32_t cpu_stack_frame_descriptor(system_t *sys, uint32_t reg) {
    /* STSF and STLN store the same item; they were two layouts only because of the misreading. */
    return cpu_stack_descriptor(sys, reg);
}


/* STLN (5C) and STSF (5E) store a STACK DESCRIPTOR, not a bare register: Order
 * Code Fig 22 lays the 32-bit word out as
 *
 *     bits 0-13   SSN
 *     bits 14-29  LNB (STLN) or SF (STSF)
 *     bits 30-31  00
 *
 * so a stored LNB is recovered by shifting right 14, and the same shift is what
 * LLN's operand needs on the way in -- which is the "bits 14-29 of the operand go
 * to LNB; bits 0-13 must equal SSN" of Order Code 4.2.  Both stored the bare
 * register, so a word written by STLN read back through an LLN's operand layout
 * as a different value entirely, and the two halves of the stack-descriptor
 * convention did not meet.
 *
 * SSN is the stack's identity in the low 14 bits.  The document treats it
 * symbolically throughout -- Fig 23's PRECALL diagram labels it "SSN" without a
 * number -- so CPU_SSN is this machine's system stack number, derived from
 * SYSTEM_STACK_BASE below and stated here rather than left implicit.
 */
static void op_stln(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; if (cpu_store_to_literal(sys, 0x5C)) { sys->master_beats += 2; return; }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u)
        mem_write32_xlated(sys, phys, cpu_stack_descriptor(sys, sys->cpu->LNB));
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 2;
}
static void op_stsf(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* Order Code 4.7 (ocp.pdf PDF page 49, Sheet 4.8), read directly:
     *
     *   "The contents of SF, expanded to a 32-bit byte address by concatenating
     *    the contents of SSN on the left and 2 zero bits on the right, is
     *    stored.  IN ALL CASES, INCLUDING THOSE WHERE THE OPERAND FORM INVOLVES
     *    THE TOP OF STACK, the value of SF AS IT WAS AT THE BEGINNING OF THE
     *    INSTRUCTION is stored."
     *
     * The last sentence is why SF is snapshotted here.  It is not defensive
     * coding: a store through the k"=6 row now increments SF (SFL.md 5.3, "For
     * store-type instructions SF is incremented instead"), so reading SF after
     * the address was resolved would store the POST-increment value -- one
     * word too high -- for exactly the `.T` case the manual singles out.  Before
     * op_st started moving SF that could not happen, and the clause was
     * vacuous; it is not vacuous now, and this handler has to honour it.
     *
     * SSN on the left and two zero bits on the right is the layout
     * cpu_stack_frame_descriptor builds -- STSF's own, distinct from STLN's
     * (fig 18).  CC is unaltered, per the same section, and nothing here
     * touches it. */
    uint32_t sf_at_entry = sys->cpu->SF;
    if (sys->cpu->insn_form == ADDR_B) {          /* `STSF %B`: the operand is the B register itself, as for ST */
        sys->cpu->B = cpu_stack_frame_descriptor(sys, sf_at_entry);
        sys->master_beats += 2;
        return;
    }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u)
        mem_write32_xlated(sys, phys, cpu_stack_frame_descriptor(sys, sf_at_entry));
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 2;
}
/* STXN (4C) -- Order Code section 4.5 (ocp.pdf PDF page 47, read directly):
 *
 *     Store XNB (STXN) #4C
 *       Operand length : 32 bits
 *       "The contents of XNB, expanded to a 32-bit byte address by concatenating
 *        two zero bits on the right, is stored."
 *
 * So the operand of the STORE is a BYTE address, and XNB holds a word address:
 * the expansion is a left shift by two.  The handler wrote XNB unmodified, so
 * every STXN stored an address a quarter of the intended one -- and silently,
 * because nothing else in the path looks at it.
 *
 * SFL.md:1149 gives the effect as `OP' = XNB`, which is where the shift was
 * lost: the transcription does not carry it.  This is the same information the
 * manual gives for STSF at 4.7 ("expanded to a 32-bit byte address by
 * concatenating the contents of SSN on the left and 2 zero bits on the right"),
 * and STSF's shift is pinned by tests/e2e_run_test.py:410-420, so the shape is
 * verified rather than assumed.
 *
 * Note this is a STORE-side expansion only.  LXN (4.5, "Load XNB") is not
 * changed here: whether it shifts on the way back in is a separate reading, and
 * op_lxn's operand is still the truncated uint16_t rather than the 18-bit N, so
 * it has its own outstanding defect that should be settled with the same care
 * rather than folded in here. */
static void op_stxn(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    if (cpu_store_to_literal(sys, 0x4C)) { sys->master_beats += 2; return; }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    /* Concatenating two zero bits on the right == shifting the word address up
     * two places to make a byte address. */
    if (phys != ~0u) mem_write32_xlated(sys, phys, sys->cpu->XNB);   /* already a byte address */
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 2;
}
/* STUH (4A) is "Store upper half": OP,.. = ms half of ACC, ACS' = half ACS
 * (SFL.md 11.4, row 5.5).  WHERE the most significant half is depends on ACS,
 * and this machine cannot place it:
 *
 *     ACS = 1 (32 bits)   there is no upper half at all
 *     ACS = 2 (64 bits)   bits 32..63
 *     ACS = 3 (128 bits)  bits 64..127
 *
 * and `system_t.ACC` is a `uint32_t` (src/include/vme.h:853).  So none of the
 * three is available.  This used to store `ACC >> 16`, which is bits 16..31 --
 * the upper half of a 32-bit register.  That is not any of the three cases: for
 * ACS = 2 it is the LOW half shifted, not the high half, and for ACS = 1 it
 * invents a half that does not exist.
 *
 * `ACC_SIZE` is computed once per step (src/cpu.c:1735) and read by NOTHING --
 * the width is a number nobody consults, so no instruction in this file honours
 * ACS.  The corpus shows what that costs: emas2/enginr/rand03s.imp:66 is
 *
 *     *LSS_RCONST
 *     *IMYD_65539
 *     *STUH_%B
 *     *AND_X'7FFFFFFF'
 *
 * a Lehmer generator, `I = (RCONST * 65539) & 0x7FFFFFFF`, whose product is 64
 * bits wide.  IMYD ("Integer multiply double", SFL.md 9.17) is the instruction
 * that produces it, and it is a stub -- correctly so, because a 32-bit ACC
 * cannot hold a double-word product.
 *
 * So rather than store a half that is not the upper half, this reports.  A
 * silent wrong store is worse than a loud one, and the same reasoning as the
 * divide-by-zero cases above. */
/* STUH (4A) is "OP,.. = ms half of ACC, ACS' = half ACS" (SFL.md 5.5).
 *
 * It stored `ACC >> 16`, which is bits 16-31 -- the upper half of a 32-BIT
 * register.  That is not the most significant half at any width: for ACS = 2 it
 * is the low half shifted up, and for ACS = 1 it invents a half that does not
 * exist.  With ACC_HI (src/include/vme.h) the most significant half is a real
 * register, so this stores it:
 *
 *     ACS = 1 (32 bits)   there is no upper half; ACS' = 1 is a program error
 *     ACS = 2 (64 bits)   bits 32-63, and ACS' = 1
 *     ACS = 3 (128 bits)  bits 96-127, not modelled -- reported
 *
 * The oracle's call sequence uses exactly this, storing a double-word result's
 * high half: imp8004.imp:9930-9937 plants a SLSD, a PRCL and a CALL around it,
 * and emas2/enginr/rand03s.imp:65 uses `*STUH_%B` on the product of IMYD.
 */
static void op_stuh(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (acs == 1) {
        printf("[OCP] STUH 4A with ACS = 1: a 32-bit accumulator has no upper "
               "half -- nothing written\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    if (acs == 3) {
        /* Order Code 5.5: operand length = HALF ACS, ms half of ACC -> OP,.., ACS halved,
         * lower half unaltered.  ACS = 128: the ms 64 bits (ACC, ACC_HI) go to two
         * consecutive words, and the less significant 64 bits (ACC_Q2, ACC_Q3) remain. */
        if (cpu_store_to_literal(sys, 0x4A)) { sys->master_beats += 2; return; }
        uint32_t base = insn_operand_addr(sys, operand);
        uint32_t p0 = mmu_translate_write(sys, base);
        uint32_t p1 = (p0 == ~0u) ? ~0u : mmu_translate_write(sys, base + 4u);
        if (p0 != ~0u && p1 != ~0u) {
            mem_write32_xlated(sys, p0, sys->cpu->ACC);
            mem_write32_xlated(sys, p1, sys->cpu->ACC_HI);
        }
        sys->cpu->ACC    = sys->cpu->ACC_Q2;
        sys->cpu->ACC_HI = sys->cpu->ACC_Q3;
        cpu_set_acs(sys, 2);             /* "ACS' = half ACS": 128 -> 64 */
        store_advance_frame_if_top_of_stack(sys, 2);
        sys->master_beats += 2;
        return;
    }
    if (cpu_store_to_literal(sys, 0x4A)) { sys->master_beats += 2; return; }
    /* `STUH %B`: the operand is the B register itself (imp8004 uses it to park the upper half of a descriptor
     * while the lower half is worked on; LUH %B puts it back).  Same as ST %B. */
    if (sys->cpu->insn_form == ADDR_B) {
        sys->cpu->B = sys->cpu->ACC;
        sys->cpu->ACC = sys->cpu->ACC_HI;
        sys->cpu->ACC_HI = 0;
        cpu_set_acs(sys, 1);
        sys->master_beats += 2;
        return;
    }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    /* ACC is the MORE significant word: that is the half STUH stores. */
    if (phys != ~0u) mem_write32_xlated(sys, phys, sys->cpu->ACC);
    /* ACS' = half ACS, and the 32-bit register that survives is the LESS significant
     * word -- the same move op_cbin's shortening makes when ACS drops from 64 to 32. */
    sys->cpu->ACC = sys->cpu->ACC_HI;
    sys->cpu->ACC_HI = 0;                 /* a 32-bit accumulator carries no upper half (ST at ACS = 1 checks it) */
    cpu_set_acs(sys, 1);                 /* "ACS' = half ACS": 64 -> 32 */
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 2;
}
/* ST (48) is "OP,.. = ACC" (SFL.md 5.3) -- the `,..` is the point: it writes as
 * many words as the accumulator is wide.  It always wrote one, so with ACS = 2
 * the upper half was unreachable through the ordinary store and there was no
 * way to get a 64-bit value back out of the machine.
 *
 * The width is 1, 2 or 4 words for ACS 1, 2 or 3 (SFL.md 10.4).  Only 1 and 2
 * are modelled, for the reason on op_luh: ACS = 3 is reported rather than
 * half-written, because a 128-bit store that wrote two words would corrupt
 * whatever follows in the store. */
/* ST (48) is "The contents of ACC are transferred to the operand location.  If
 * the length of the latter is less than ACS, AND ANY OF THE TRUNCATED MORE
 * SIGNIFICANT BITS OF THE FORMER ARE NON-ZERO, AN INTERRUPT OCCURS, ACC IS
 * UNALTERED" (Order Code 5.3).
 *
 * So the store width is the DESTINATION's, it is usually narrower than the
 * accumulator, and losing bits is a program error rather than a silent
 * truncation.  This wrote one word, and wrote it whatever was in the high half,
 * which is the quiet version of the same mistake: a 64-bit value stored to a
 * 32-bit cell lost its top half without complaint.
 *
 * The destination's width is not a field of the instruction, so the only width
 * this can honour is the store's natural one -- one word, or two at ACS = 2 --
 * and the truncation test is made against that.  A narrower destination cannot
 * be expressed in this encoding, so it is not invented.
 */
static void op_st(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (cpu_store_to_literal(sys, 0x48)) { sys->master_beats += 2; return; }
    if (sys->cpu->insn_form == ADDR_B) {          /* `ST %B`: the operand is the B register itself */
        /* Order Code 5.3: B is shorter than a 64 or 128-bit ACC, so it receives the LEAST significant word, and
         * non-zero bits truncated above it are an interrupt.  EMAS's LINT/LINTPT build a result with `ST %B` then
         * `OR %B` at ACS = 64. */
        uint32_t low = sys->cpu->ACC, lost = 0u;
        if (acs == 2)      { low = sys->cpu->ACC_HI; lost = sys->cpu->ACC; }
        else if (acs == 3) { low = sys->cpu->ACC_Q3; lost = sys->cpu->ACC | sys->cpu->ACC_HI | sys->cpu->ACC_Q2; }
        if (lost != 0u) {
            fprintf(stderr, "[CPU] ST 48 %%B at 0x%08X: the truncated bits are non-zero -- interrupt, ACC unaltered\n",
                    sys->cpu->PC);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return;
        }
        sys->cpu->B = low;
        sys->master_beats += 2;
        return;
    }
    /* An `I.S. location B` operand names a HARDWARE REGISTER, not an address, so it
     * is resolved here rather than translated.  1.11: the image store is "a method of
     * addressing hardware registers in the system ... which for reasons of privilege,
     * timing or level of control could not be performed at a software level".
     *
     * This is what makes SSR[9] -- the ISO numeric mode bit that 10.14's digit paths
     * read -- settable by a program, which is the last thing SUPK 94 is waiting for.
     * cpu_image_store_write() applies 3.5.1's access column and 3.4's privilege rule
     * and raises the program error itself, so this does not re-check them. */
    if (sys->cpu->is_operand_valid) {
        uint64_t val = (acs == 2)
            ? (((uint64_t)sys->cpu->ACC << 32) | (uint64_t)sys->cpu->ACC_HI)
            : (uint64_t)sys->cpu->ACC;
        cpu_image_store_write(sys, sys->cpu->is_operand_loc, val);
        sys->master_beats += 2;
        return;
    }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) { sys->master_beats += 2; return; }
    /* k" = 6 is the TOP OF STACK row, and it is the one operand form that moves
     * the frame as a side effect of the access.  SFL.md 5.3 (Order Code 1.8, and
     * PSD 2.5.1): "k" = 6: the item at the top of stack, and SF is decremented by
     * ceil(operand length / 32) words.  FOR STORE-TYPE INSTRUCTIONS SF IS
     * INCREMENTED INSTEAD.  A program error occurs if SF falls below LNB."
     *
     * op_prcl's comment had recorded that a per-argument cursor "is code the
     * generated program writes and is not modelled here".  The frame movement is
     * not code: it is this instruction, and it is now modelled.
     *
     * PARTIAL, and deliberately flagged rather than completed by guessing.  SF
     * now advances, but the STORE ADDRESS for this form is still the TOS
     * register (cpu_decode_operand: `case 0: *out_addr = sys->cpu->TOS; return
     * ADDR_TOS;`), and op_prcl sets `TOS = SF` exactly once before advancing SF
     * itself.  So two successive `ST TOS` still write to the SAME word: the
     * frame pointer moves and the store does not follow it.
     *
     * Measured: after the fix, two successive `ST TOS` leave SF at 0x3002 as the
     * manual requires, but memory[0x3000] and memory[0x3001] both read 0.
     *
     * So the remaining question is whether the k"=6 store address is meant to
     * be SF (the frame top, which moves) rather than TOS (a register latched
     * once), or whether CRCALL re-establishes TOS between parameters.  SFL.md
     * calls the form "the item at the top of stack", which reads as SF; the
     * decode currently resolves it to TOS.  One reading of Order Code 1.8
     * settles it.  NOT changed here: a half-applied frame rule that silently
     * stores in the wrong place is exactly the failure this project has been
     * removing.
     *
     * Only the STORE direction and only a 32-bit item (ceil(32/32) = 1 word).
     * STD is 64 bits and would need +2, and STB is a byte; neither is written
     * through this path yet. */
    if (acs == 3) {                       /* 128 bits: four words, most significant first */
        const uint32_t v[4] = { sys->cpu->ACC, sys->cpu->ACC_HI, sys->cpu->ACC_Q2, sys->cpu->ACC_Q3 };
        uint32_t p[4] = { phys };
        for (uint32_t i = 1; i < 4; i++)
            if ((p[i] = pword(sys, phys, i, MEM_ACCESS_WRITE)) == ~0u) { sys->master_beats += 2; return; }
        for (uint32_t i = 0; i < 4; i++) mem_write32_xlated(sys, p[i], v[i]);
    } else if (sys->cpu->insn_item >= ITEM_BIT && acs <= 2) {
        mem_write_bit(sys, insn_operand_addr(sys, operand), acs == 2 ? sys->cpu->ACC_HI : sys->cpu->ACC);
    } else if (acs == 2 && sys->cpu->insn_item != 0u && (sys->cpu->DR >> 30) == 1u &&
               (sys->cpu->DR & 0x00FFFFFFu) == 8u) {
        /* An 8-byte string receives all of ACC at any byte address: imp8004's TOAR8 stores a real constant through
         * X'58000008' (the size code says bytes, which is not the length). */
        const uint32_t va = insn_operand_addr(sys, operand), n = sys->cpu->DR & 0x00FFFFFFu;
        const uint64_t v = (uint64_t)sys->cpu->ACC << 32 | sys->cpu->ACC_HI;
        for (uint32_t i = 0; i < n; i++)
            mem_write8_acr(sys, va + i, (uint8_t)(v >> (8u * (n - 1u - i))), cpu_get_acr(sys));
    } else if (acs == 2 && (sys->cpu->insn_item == 1u || sys->cpu->insn_item == 2u)) {
        /* A byte/halfword item reached through a descriptor (`ST (DR)`) at ACS = 64 stores the LOW-ORDER bits of the
         * accumulator (its least significant word is ACC_HI), not the whole pair: imp8004's truncating string assignment
         * (`IRSB (DR); ST (DR)` on the length byte) writes 8, and the 64-bit store was zeroing W8 and its length. */
        const uint32_t va = insn_operand_addr(sys, operand), n = sys->cpu->insn_item;
        for (uint32_t i = 0; i < n; i++)
            mem_write8_acr(sys, va + i, (uint8_t)(sys->cpu->ACC_HI >> (8u * (n - 1u - i))), cpu_get_acr(sys));
    } else if (acs == 2) {
        mem_write32_xlated(sys, phys, sys->cpu->ACC);
        store_second(sys, phys, sys->cpu->ACC_HI);
    } else {
        /* ACS = 1: the destination is narrower than the accumulator only if the
         * accumulator still holds high bits, and then the truncated bits being
         * non-zero is the condition the manual names. */
        if (sys->cpu->ACC_HI != 0) {
            fprintf(stderr, "[CPU] ST 48 at 0x%08X: the accumulator is wider "
                    "than the destination and the truncated bits are non-zero "
                    "(high half 0x%08X) -- interrupt, ACC unaltered\n",
                    insn_operand_addr(sys, operand), sys->cpu->ACC_HI);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return;
        }
        const uint32_t dr_bound = sys->cpu->DR & 0x00FFFFFFu;
        if (sys->cpu->insn_item != 0u && (sys->cpu->DR >> 30) == 1u && dr_bound >= 1u && dr_bound <= 4u) {
            /* A STRING descriptor of 1-4 bytes (CHOPSUPE's SETAD: `LDTB X'58000002'; LDA AD; ST (DR)`): the
             * value is right-justified, so the string receives the LOW-ORDER `bound` bytes of ACC.  (A byte-VECTOR
             * element, type 0, is the top-byte case below.) */
            uint32_t va = insn_operand_addr(sys, operand);
            for (uint32_t i = 0; i < dr_bound; i++)
                mem_write8_acr(sys, va + i, (uint8_t)(sys->cpu->ACC >> (8u * (dr_bound - 1u - i))), cpu_get_acr(sys));
        } else if (sys->cpu->insn_item == 1u || sys->cpu->insn_item == 2u) {
            /* An 8/16-bit item.  Two idioms reach here and they put the value in different ends of ACC:
             *   - `(DR+n)` (the record-field read-modify-write `LSS (DR+n); USH 8; USH -8; OR v<<24; ST (DR+n)`)
             *     has the value in the TOP bits -- store those;
             *   - a plain `(DR)` store, e.g. HTOS's `LD S; LSS PLACES; ST (DR)` writing a string's length byte,
             *     has it right-justified.  When nothing is in the top byte (or halfword) the value is in the
             *     low end, so store that. */
            const uint32_t va = insn_operand_addr(sys, operand);
            const uint32_t n = sys->cpu->insn_item;
            const uint32_t topmask = n == 1u ? 0xFF000000u : 0xFFFF0000u;
            /* OCP 3.2: an operand written to a narrower item is truncated on the LEFT, so the low-order bits
             * are the ones stored.  The top-byte form is kept only where the top bits carry the value. */
            /* A byte store through the (DR)+B form (ADDR_B_INDIRECT_B, the form the EMAS message copy loop and the
             * record-field byte stores use) is truncated on the left like the (DR) form: the low-order bits are the
             * ones stored. */
            /* A byte stored through (DR+n) whose value sits entirely in the low byte is a plain right-justified store
             * (`LSS v; LD desc; ST (DR+n)`): the read-modify-write idiom always has its value in the top byte. */
            const bool dr_small = (n == 1u && sys->cpu->insn_form == ADDR_DR && (sys->cpu->ACC & 0xFFFFFF00u) == 0u);
            /* Audit (every narrow store of a 100M-step loader boot, by addressing form): the value is always in the
             * low end of ACC -- never only in the top byte.  The one idiom that puts it in the top is the record-field
             * read-modify-write, which is `ST (DR+n)` (ADDR_DR) only.  So every form other than ADDR_DR stores the low
             * bits whenever the top part of ACC is clear, and ADDR_DR does so for a halfword or a byte below 256. */
            const addr_form_t f = sys->cpu->insn_form;
            const bool top_clear = (sys->cpu->ACC & topmask) == 0u;
            const bool low = top_clear && (f != ADDR_DR || n == 2u || dr_small);
            for (uint32_t i = 0; i < n; i++) {
                uint32_t sh = low ? 8u * (n - 1u - i) : 24u - 8u * i;
                mem_write8_acr(sys, va + i, (uint8_t)(sys->cpu->ACC >> sh), cpu_get_acr(sys));
            }
        } else {
            mem_write32_xlated(sys, phys, sys->cpu->ACC);
        }
    }
    /* Store through the top-of-stack row pushes the frame on.  Done after the
     * store so the item written is the one at the pre-store SF. */
    /* 5.8: "SF incremented by ACS".  It was a CONSTANT 1, so a 64-bit store advanced
     * SF by one word and left the top half of the accumulator unaccounted for.  The
     * figure is the item's own length in words, which is ceil(ACS/32) -- and
     * op_std and op_sig already computed it that way, so this was the odd one out
     * rather than the rule. */
    store_advance_frame_if_top_of_stack(sys, acs == 3u ? 4u : acs == 2u ? 2u : 1u);
    sys->master_beats += 2;
}
/* INCA (14) -- Order Code section 8.9 (ocp.pdf PDF page 94, read directly):
 *
 *     8.9  Increment Address (INCA) #14
 *          Operand length : 32 bits
 *          Description    : The operand is added to BITS 32-63 OF DR.
 *                           Bits 0-31 of DR are unaltered.
 *                           INDIRECT ADDRESS FORMS ARE NOT PERMITTED.
 *          CC             : Unaltered.
 *          Program errors : Operand addressing errors.
 *                            Indirect address form (see 12.8/12.2)
 *
 * THE WRONG REGISTER.  The handler did `DR += operand`, on the LOW word.  The
 * instruction is called "Increment Address" and DR holds a 64-bit descriptor whose
 * high word IS the address -- so INCA increments the ADDRESS, and the manual says
 * so twice: the operand goes to bits 32-63, and bits 0-31 are explicitly
 * "unaltered".  As written it corrupted the descriptor's classification half
 * (Type, Size, BCI, Bound/Length) and left the address alone, which is the exact
 * inverse of what the instruction is for.
 *
 * There is no scaling.  SFL.md 11.4 reads "DR',..,.. = DR + OP,.. with scaling",
 * and the "with scaling" is a transcription artefact -- the manual has no such
 * phrase.  SFL.md was the only place the idea appeared, and this handler's comment
 * spent a while treating it as an open question because of that.
 *
 * Indirect forms are a program error and are not implemented here: refusing them
 * needs the operand form to be distinguishable at the point of execution, and
 * this handler is reached with the form already decoded but not validated.  The
 * literal is taken unsigned, which is the plain reading of "the operand is
 * added" for an instruction that counts in addresses.
 *
 * CC is unaltered, so nothing here may call cpu_set_cc or update_psr_flags. */
static void op_inca(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    /* N is a SIGNED 18-bit quantity: every routine's external entry starts `INCA -offset` to turn the
     * descriptor's address into the GLA base.  Zero-extending it added 0x3FC70 where -0x390 was meant. */
    /* The operand is an address FORM (INCA (LNB+n), INCA TOS, INCA %B...), so read it through
     * arith_operand; a literal is still its signed value. */
    uint32_t inc;
    if (!arith_operand(sys, operand, &inc)) { sys->master_beats += 2; return; }
    sys->cpu->DR_HI += inc;                    /* bits 32-63: the address */
    sys->master_beats += 2;                   /* DR_HI only; DR is untouched */
}
/* VAL 10 -- 8.11, "Validate address": check validity of DR by OP,..,..;
 * OK CC' = 0, read only CC' = 1, write only CC' = 2, invalid CC' = 3.
 *
 * REFUSED, and unlike MPSR -- whose stated reason turned out to be wrong and which is
 * now implemented above -- this one's holds up.  It is recorded here rather than left
 * as a bare `cpu_report_unimplemented`, because that is exactly what MPSR had and it
 * hid a fixable instruction for a session.
 *
 * WHAT IT IS BLOCKED ON, specifically:
 *
 *  - 8.11(d) makes a ZERO Bound an invalidity, so the check needs the Bound field.
 *  - §2.1 makes Bound a count of **items**, not bytes, and the check is on the
 *    modifier BEFORE scaling.  So "modifier < Bound" is only meaningful once the
 *    modifier is converted to items -- which needs the size code (bits 2-4 of the very
 *    word being read) and USC, which says whether it is scaled at all and which §2.2
 *    says is ignored for type 1.
 *
 * Both of those are the SAME piece as 8.1's USC modifier scaling, which no
 * addressing path applied until the `mn.D N` decode started applying the scaling
 * `modd_scaled()`: with the modifier unscaled, "modifier < Bound" is not even a
 * comparison of like things, so no bound check or validity test could be written
 * correctly.  That is now done, so both of these are reachable.
 * Getting the units wrong rejects legal accesses or permits illegal ones, and both are
 * silent.
 *
 * So this is one gap, not two, and fixing the scaling unblocks this and the descriptor
 * bound check together.  ORDER-CODE.md:1651 records the same dependency. */
bool mmu_segment_permits(system_t *sys, uint32_t vaddr, uint8_t acr, mem_access_t access);
static void op_val(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    /* 8.11 (sheets 8.11 and 8.12).  The descriptor is in DR (type 0, 1 or 2, bounded); operand bits 8-11 (PSD
     * numbering, i.e. the PSR's ACR field) are the CALLER's access key; the rest of the operand is ignored.
     * CC' = 0 read and write, 1 read only, 2 write only, 3 invalid.  DR and ACR are unaltered. */
    uint32_t op;
    if (!arith_operand(sys, operand, &op)) { sys->master_beats += 2; return; }
    const uint8_t key = (uint8_t)((op >> PSR_ACR_SHIFT) & PSR_ACR_MASK);
    const uint32_t w0 = sys->cpu->DR, first = sys->cpu->DR_HI;
    const uint8_t type = desc_type_of(w0), size = desc_size_of(w0);
    const uint32_t bound = DESC_BOUND(w0);
    sys->master_beats += 2;

    /* Invalidity: (a) type 0/2 with BCI set, (b) type 3, (c) type 0 with an invalid size code, (d) zero bound. */
    if (type == 3u || ((type == 0u || type == 2u) && (w0 & DESC_BCI_BIT)) || bound == 0u ||
        (type == 0u && (size == 1u || size == 2u))) {
        cpu_set_cc(sys, 3u);
        return;
    }
    /* Address of the last byte of the field.  Type 0: bound-1 items (scaled unless USC), then a 64-bit item adds
     * 4 and a 128-bit item adds 12 (word alignment assumed).  Type 1: bound-1 bytes.  Type 2: type 0 at 64 bits. */
    uint32_t sz = (type == 2u) ? 6u : size;                 /* 64 bits for type 2 */
    uint32_t last = first;
    if (type == 1u) {
        last += bound - 1u;
    } else {
        uint32_t item_bytes = (sz == 4u) ? 2u : (sz == 5u) ? 4u : (sz == 6u) ? 8u : (sz == 7u) ? 16u : 1u;
        uint32_t span = bound - 1u;
        if (w0 & DESC_USC_BIT) last += span;                 /* unscaled: a byte count */
        else if (sz == 0u) last += span >> 3;                /* 1-bit items: bits to bytes */
        else last += span * item_bytes;
        if (sz == 6u) last += 4u; else if (sz == 7u) last += 12u;
    }
    /* The field must lie in one segment, within its limit. */
    if ((last >> 18) != (first >> 18) ||
        (mmu_translate_quiet(sys, last, 0, MEM_ACCESS_READ) == ~0u && !mmu_segment_permits(sys, last, 0, MEM_ACCESS_READ))) {
        cpu_set_cc(sys, 3u);
        return;
    }
    /* In the stack segment the field must lie below the current frame (LNB); then it is simply valid. */
    if ((last >> 18) == (sys->cpu->LNB >> 18)) {
        if (last >= sys->cpu->LNB) { cpu_set_cc(sys, 3u); return; }
        cpu_set_cc(sys, 0u);
        return;
    }
    const bool rd = mmu_translate_quiet(sys, first, key, MEM_ACCESS_READ)  != ~0u ||
                    mmu_segment_permits(sys, first, key, MEM_ACCESS_READ);
    const bool wr = mmu_translate_quiet(sys, first, key, MEM_ACCESS_WRITE) != ~0u ||
                    mmu_segment_permits(sys, first, key, MEM_ACCESS_WRITE);
    cpu_set_cc(sys, rd && wr ? 0u : rd ? 1u : wr ? 2u : 3u);
}
/* SIG (28) -- Order Code 8.10, ocp.pdf p96 sheet 8.20, Fig 42 on p95.
 *
 *   Operand length: 64 bits
 *   Description: If CC = 0, a descriptor is created and stored in the operand
 *                 location, and CC is set to 1.  The descriptor is made up as
 *                 follows:
 *                     Bits 0, 1 (type)   = 1
 *                     Bits 2-7           = 011000
 *                     Bits 8-31 (length) = 1
 *                     Bits 32-63 (address) = 1 less than contents of address
 *                                               field
 *                 If CC != 0, no action is performed.
 *   Indirect address forms are not permitted.
 *   Note: This instruction is designed for use in conjunction with 'Suppress and
 *         Unpack' (10.12).
 *   CC : 0 Not Used
 *        1 CC originally 0, and descriptor stored, or CC originally 1
 *        2 CC originally 2
 *        3 CC originally 3
 *   Program errors: Operand addressing errors; Literal operand (12.8/12.1);
 *                   Indirect operand form (12.8/12.2); Significant part of
 *                   operand truncated (12.3/6.0)
 *
 * "CONTENTS OF ADDRESS FIELD" IS DR_HI, and only Fig 42 says so.  The sheet's
 * sentence is ambiguous on its own -- the operand is the destination, so its own
 * address field cannot be the source -- and the figure prints the field as
 * literally "DR Address - 1".  So this instruction writes into a caller-supplied
 * cell a one-character string descriptor pointing one byte BELOW wherever DR
 * already points, which is what makes it useful to SUPK: the -1 is the offset
 * SUPK then advances past.
 *
 * `011000` AT BITS 2-7 IS WRITTEN LOWEST BIT FIRST, and this is worth stating
 * because it is the opposite of the ordinary convention and it is NOT obvious.
 *
 * THE DOCUMENT PUTS BIT 0 ON THE LEFT -- fig 67's accumulator runs "0 ... 7
 * 8 ... 31", fig 15's own field labels do the same, and §11.4's "two zero bits on
 * the right" means bits 30-31.  A digit string written inside such a box or field
 * follows the box: the leftmost character is the LOWEST-numbered bit.
 *
 * The proof is 5.11, which is the one place the Order Code states a CONSEQUENCE of
 * one of these patterns.  CPSR writes `1110` at bits 24-27 and its note says the
 * operand makes MPSR (5.10) overwrite PM and CC "but not ACS, unless bit 27 is
 * made 1".  Read lowest-bit-first, `1110` gives bit 24 = 1, bit 25 = 1, bit 26 = 1,
 * bit 27 = 0 -- and 5.10 acts on exactly those: bit 24 sets PM bits, bit 25 clears
 * PM bits, bit 26 overwrites CC, bit 27 overwrites ACS.  All three claims of the
 * note come out right and the fourth is the stated exception.  Read the other way
 * round, bit 27 would be 1, ACS would always be overwritten and bit 24 would be 0,
 * so PM would NOT be overwritten -- the note would be wrong about two of the three
 * effects it names.
 *
 * So the descriptor is: bits 0,1 = 0,1; bit 2 = 0, bit 3 = 1, bit 4 = 1, bits 5,
 * 6, 7 = 0; bits 8-31 = 1.  Which is 0x0000011A.  Fig 15's canonical Type 1 row
 * draws exactly "0 1 | 0 1 1 0 0 0 | Length", so the six field bits are corroborated
 * independently -- and so are §2.2's three statements for a type 1 descriptor,
 * "Size ... should be set to 011" and "USC BCI ... should be set to 00", which are
 * those same bits.
 *
 * WHAT THAT MEANS FOR THE SIZE CODE IS *NOT* SETTLED, and SIG does not need it to
 * be: the sheet specifies BITS, and the bits are what is written.  §2.1's table
 * (1 bit = 0, 8 = 3, 16 = 4, 32 = 5, 64 = 6, 128 = 7) numbers the Size field as a
 * plain 3-bit quantity, and ordinary weighting of the drawn pattern 0,1,1 at bits
 * 2-4 gives 6, not the 3 that §2.2's "checked by store-to-store" and §10.2's
 * "size code 3" both call it.  That inconsistency is real and is recorded in
 * ORDER-CODE.md as something chapter 10 has to settle; guessing here would put a
 * wrong claim in a comment on the strength of a field this instruction does not
 * interpret.
 *
 * The CC coding is stated explicitly and is NOT the coding of the two chapter-11
 * sheets: here 1 means "CC was 0 and the descriptor was stored, or CC was 1", and
 * 2 and 3 mean the CC was that already.  It is written as "leave CC alone unless
 * it was 0", which is the same rule stated once.
 *
 * The listed "Significant part of operand truncated" cannot arise: the operand is
 * 64 bits and both words are written.  Not faked. */
static void op_sig(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    /* "Literal operand (12.8/12.1)" and "Indirect operand form (12.8/12.2)" are
     * two of the four listed program errors, and they are two different rules:
     * the literal form has no address to store a descriptor in at all, and an
     * indirect form would store it where the descriptor points. */
    if (cpu_store_to_literal(sys, 0x28)) { sys->master_beats += 2; return; }
    switch (sys->cpu->insn_form) {
        case ADDR_LNB_INDIRECT: case ADDR_LNB_INDIRECT_B:
        case ADDR_XNB_INDIRECT: case ADDR_XNB_INDIRECT_B:
        case ADDR_PC_INDIRECT:  case ADDR_PC_INDIRECT_B:
        case ADDR_CTB_INDIRECT: case ADDR_CTB_INDIRECT_B:
        case ADDR_TOS_INDIRECT: case ADDR_TOS_INDIRECT_B:
        case ADDR_IS: case ADDR_ISB:
        case ADDR_B_INDIRECT:   case ADDR_B_INDIRECT_B:
            fprintf(stderr, "[CPU] SIG 28 indirect: 8.10 states 'Indirect address "
                    "forms are not permitted' (12.8/12.2) -- nothing is stored\n");
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return;
        default: break;
    }
    if (sys->cpu->cc == 0) {
        uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
        if (phys != ~0u) {
            mem_write32_xlated(sys, phys,     0x58000001u);   /* type 1, size 3, length 1: fig 15 reads left to right, so the byte is 0x58 */
            store_second(sys, phys, sys->cpu->DR_HI - 1u);
        }
        cpu_set_cc(sys, 1);
    }
    store_advance_frame_if_top_of_stack(sys, 2);   /* ceil(64 / 32) */
    sys->master_beats += 2;
}
static void op_ldd(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u) {
        sys->cpu->DR = mem_read32_phys(sys, phys);
        sys->cpu->ACC = mem_read32_phys(sys, pnext(sys, phys));
    }
    sys->master_beats += 2;
}
static void op_lst(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* LST: load a 64-bit segment table entry (PSD 2.5.1 4.1.3).  ACC receives
     * the real address and DR the segment limit. */
    uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) return;
    segment_descriptor_t d;
    if (!mem_read_descriptor(sys, phys, &d)) return;
    sys->cpu->ACC = d.real_addr;
    sys->cpu->DR  = d.limit;
    sys->master_beats += 2;
}

static void op_scmp(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand; cpu_report_unimplemented(sys, "SCMP", 0); sys->master_beats += 2;
}


static void op_lsl(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; sys->cpu->ACC = sys->cpu->ACC << (operand & 0x1F);
    update_psr_flags(sys, sys->cpu->ACC);
    sys->master_beats += 2;
}
/* LB (7A) -- SFL.md 11.4: "LB | 7A | P | 7.1 | Load B | B' = OP,..,..; OV' = 0".
 *
 * Order Code 7.1, "Load B (LB) #7A" (ocp.pdf PDF p76, sheet 7.1) -- the sheet
 * above SLB's, read for the same reason:
 *
 *     Operand length : 32 bits
 *     Description    : The operand is loaded to B.  OV is cleared.  The previous
 *     contents of B may be used as a modifier in fetching the operand.
 *     CC             : Unaltered.
 *
 * So CC is unaltered, and the handler's `update_psr_flags(sys, sys->cpu->B)` --
 * annotated "OV' = 0" -- was setting the condition code on every load.  That is
 * the same mislabelled call op_slb had, one function up, and the same defect
 * class as ICP and UCP: the comment named the effect the manual states, and the
 * code below it did something else.  LB is not a stack instruction, so unlike
 * SLB it has no SF effect; the single defect here is CC.
 *
 * Clearing OV remains a note -- update_psr_flags never did that, so nothing is
 * lost by removing it, but nothing is gained either.
 *
 * `OP,..` is an operand resolved through the instruction's addressing mode, and
 * this handler resolved it as an address UNCONDITIONALLY -- there was no literal
 * branch at all.  So a literal-form `LB` did not load the literal: it read
 * memory at ADDRESS N and loaded that.  It is the mirror image of the defect
 * just fixed in op_slb, which always used the raw N; LB always used an address.
 *
 * WHICH FORM IS "LITERAL" WAS SETTLED FROM THE ORACLE, not assumed, because the
 * two readings cannot be told apart from a hand-written test alone.  The
 * oracle's own plant routine settles it, imp8004.imp:1781:
 *
 *     %ROUTINE PSF1(%INTEGER OPCODE,K,N)
 *     ...
 *     %IF K=0 %THEN KPP=0 %ELSE KPP=2
 *
 * KPP is the k" field.  So K=0 plants k"=0, the plain literal, and K=1 or K=2
 * plant k"=2, the (LNB+N) form.  That is the same mapping this file uses, so
 * ADDR_LITERAL is the right test and the k"=0 branch is the right fix.
 *
 * This matters because the oracle writes LB in both forms:
 *
 *     PSF1(LB,0,WKAREA)     imp8004.imp:3856   literal   (!"BYTE DISP FROM LNB")
 *     PSF1(LB,0,INITVAL)    imp8004.imp:5564   literal
 *     PSF1(LB,0,INITVAL)    imp8004.imp:5573   literal
 *     PSF1(LB,1,AUXSBASE(LEVEL)+8)   :4029    (LNB+N)
 *     PF1 (LB,0,PC,D1)             :4630    KPP=PC, so (PC+N)
 *     PF1 (LB,3,XYNB,GWRDD)        :5224    (XYNB+N)
 *
 * The comment on :3856 reads "BYTE DISP FROM LNB" and looks at first like
 * evidence that a k=0 LB means a displacement from LNB.  It is not: the
 * *value* of WKAREA is a byte displacement, and the instruction loads that
 * value; the program then adds LNB itself.  Under the old handler that site
 * loaded the contents of address WKAREA instead of the value WKAREA stands for.
 *
 * A failed translation leaves B untouched, as it did before: the old code's
 * `if (phys != ~0u)` guard had that effect and it is preserved. */
static void op_lb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t v;
    uint32_t is_loc;
    if (cpu_image_store_operand(sys, &is_loc)) {
        if (g_is_read_trapped) { sys->master_beats += 2; return; }
        v = is_loc;
    } else if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        v = insn_lit_load(sys);       /* k"=0: N is the value, 18 bits wide */
    else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        v = mem_read_item(sys, insn_operand_addr(sys, operand), phys);
    }
    sys->cpu->B = v;
    /* CC unaltered: 7.1 says so.  The call this replaces was labelled
     * "OV' = 0", which misdescribed it -- update_psr_flags is cpu_set_cc
     * and clears no overflow.  The overflow half of 7.1 stays a note. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* ADB (20), SBB (22), MYB (2A) -- Order Code 7.4, PSD 8.1.4.4:
 *
 *     "The arithmetic operation indicated is performed between the operand and
 *      the contents of B ... Both are treated as signed 32-bit integers.  The
 *      least significant 32 bits of the resulting sum, difference or product is
 *      left in B.  If overflow occurs, i.e. the sum, difference or product is
 *      less than -2^31 or greater than 2^31-1, OV is set; otherwise OV is
 *      cleared.  Overflow will also cause interrupt to occur if not masked.
 *      CC : Unaltered"
 *
 * THE TWO FLAGS WERE SWAPPED.  All three called update_psr_flags(), which sets
 * CC from the value and never touches OV -- so a B overflow was invisible AND
 * the condition code moved for an instruction that says it is unaltered.  PSD
 * 3.1.7 states the requirement for B by name: "Positive or negative overflow out
 * of B during arithmetic operations on it sets OV and generates a maskable
 * interrupt condition", and 7.4.2.7 is the listed "B overflow" program error.
 * SFL.md's own rows agree -- ADB 1147, SBB 1238 and MYB 1217 all read
 * "OV' = overflow" and name no CC.
 *
 * The test is on the exact 64-bit signed result, which cannot overflow itself, so
 * `r != (int32_t)r` is the whole of it.  The wrap is produced either way, which
 * is the documented shape for an arithmetic overflow (not a trap).
 *
 * The interrupt is not raised: this machine has no masked-overflow interrupt
 * model -- the same gap recorded at op_imy and op_idv -- so OV is reported in the
 * PSR and the wrapped result is still left in B.
 *
 * A literal operand is signed: 7 bits in a short form, 18 bits in a long one.  imp8004 emits `SBB X'3FFB4'` for
 * `SBB -76` (SPOOLR's array base, which came out X'40000' low while the long form was read unsigned).
 */
static void op_adb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* the operand is an address FORM (ADB TOS, ADB (LNB+n), ADB %B ...), not the raw N field */
    uint32_t opv = operand;
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED)
        opv = (uint32_t)literal_operand_signed(sys);
    if (sys->cpu->insn_form != ADDR_LITERAL && sys->cpu->insn_form != ADDR_UNASSIGNED &&
        !arith_operand(sys, operand, &opv)) { sys->master_beats += 2; return; }
    int64_t r = (int64_t)(int32_t)sys->cpu->B + (int64_t)(int32_t)opv;
    sys->cpu->B = (uint32_t)r;
    if (r != (int64_t)(int32_t)(uint32_t)r) sys->cpu->PSR |= PSR_OV;
    else                                    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->master_beats += 4;
}
static void op_sbb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* the operand is an address FORM (ADB TOS, ADB (LNB+n), ADB %B ...), not the raw N field */
    uint32_t opv = operand;
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED)
        opv = (uint32_t)literal_operand_signed(sys);
    if (sys->cpu->insn_form != ADDR_LITERAL && sys->cpu->insn_form != ADDR_UNASSIGNED &&
        !arith_operand(sys, operand, &opv)) { sys->master_beats += 2; return; }
    int64_t r = (int64_t)(int32_t)sys->cpu->B - (int64_t)(int32_t)opv;
    sys->cpu->B = (uint32_t)r;
    if (r != (int64_t)(int32_t)(uint32_t)r) sys->cpu->PSR |= PSR_OV;
    else                                    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->master_beats += 4;
}
static void op_myb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* the operand is an address FORM (ADB TOS, ADB (LNB+n), ADB %B ...), not the raw N field */
    uint32_t opv = operand;
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED)
        opv = (uint32_t)literal_operand_signed(sys);
    if (sys->cpu->insn_form != ADDR_LITERAL && sys->cpu->insn_form != ADDR_UNASSIGNED &&
        !arith_operand(sys, operand, &opv)) { sys->master_beats += 2; return; }
    int64_t r = (int64_t)(int32_t)sys->cpu->B * (int64_t)(int32_t)opv;
    sys->cpu->B = (uint32_t)r;
    if (r != (int64_t)(int32_t)(uint32_t)r) sys->cpu->PSR |= PSR_OV;
    else                                    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->master_beats += 4;
}
/* CC = carry / borrow, and WHICH CODE.
 *
 * SFL.md names the condition ("CC = carry", "CC = borrow") but not the code, so
 * the code comes from the section 9.14 table -- 0 equal, 1 ACC<OP, 2 ACC>OP,
 * 3 unordered -- read as a statement about magnitude:
 *
 *   CARRY  the true sum exceeded 32 bits, so the result is "greater" than the
 *          word can hold                                              -> CC = 2
 *   BORROW the true difference went below zero, so the result is "less"
 *          than zero                                                -> CC = 1
 *   neither overflowed, and the result is exact                       -> CC = 0
 *
 * These are the LOGICAL (unsigned) instructions of chapter 9.22-9.24, so the
 * comparison is unsigned throughout -- a negative-looking ACC is a large
 * unsigned value, not a small one -- and they deliberately do NOT go through
 * update_psr_flags, which reasons about the sign.  That function is for the
 * arithmetic of chapter 9.13 and the ACC result conditions, where the CC comes
 * from the result being zero, negative or positive.
 */

/* UAD (C0) -- SFL.md 11.4: "Logical add | ACC' = ACC + OP,..,..; CC = carry;
 * OV' = 0".  Unsigned, so the carry test is on the UNSIGNED result falling below
 * the addend -- a negative-looking sum is a large sum, not a small one. */
/* UAD C0 -- 9.22, "Logical add": ACC' = ACC + OP,..,..; CC = carry; OV' = 0.
 *
 * Operand length is ACS (9.1: "For ACC it is usually ACS", and the only named
 * exceptions are RDV and RSC), and the row says `OP,..` on an ACC destination --
 * the same notation 9.3's RAD uses, which is why this is being treated the same way.
 *
 * It was 32 bits wide: a 32-bit read of the operand and an add into ACC's low word.
 * At ACS = 2 an operand above 32 bits was silently truncated and every carry out of
 * the low word was discarded, so a sum that fit 64 bits reported the low 32.
 *
 * CC: a carry means the true sum exceeded the width -- "greater", 2 -- and an exact
 * result is 0.  Those codes are not stated in SFL.md, only the names; they are read
 * from 9.14's table (1 is less, 2 is greater) and pinned by
 * test_unsigned_family_and_cpb_set_the_condition_code so a different reading is a
 * visible disagreement. */
static void op_uad(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xC0)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t v;
    if (!logical_operand_wide(sys, operand, acs, &v)) return;
    uint64_t a = dec_acc_get(sys, acs);
    uint64_t b = arith_operand_zx(acs, v);
    uint64_t r = a + b;
    /* The carry test is on the value AS STORED, i.e. the WRAPPED one.  Testing the
     * unwrapped sum instead can never report a carry -- `r < a` is false whenever r
     * has simply grown -- so UAD of 0xFFFFFFFE + 3 said "no carry". */
    uint64_t stored = (acs == 2u) ? r : (uint64_t)(uint32_t)r;
    cpu_set_cc(sys, (stored < a) ? 2u : 0u);      /* carry -> "greater" */
    dec_acc_put(sys, acs, r);
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;            /* 9.22: OV' = 0 */
    sys->master_beats += 2;
}

/* USB (C2) -- "Logical subtract | ACC' = ACC - OP,..,..; CC = borrow; OV' = 0". */
/* USB C2 -- 9.23, "Logical subtract": ACC' = ACC - OP,..,..; CC = borrow; OV' = 0.
 * ACS-wide for the reason UAD gives. */
static void op_usb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xC2)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t v;
    if (!logical_operand_wide(sys, operand, acs, &v)) return;
    uint64_t b = arith_operand_zx(acs, v);
    uint64_t a = dec_acc_get(sys, acs);
    uint64_t r = a - b;
    cpu_set_cc(sys, (a < b) ? 1u : 0u);          /* borrow -> "less" */
    dec_acc_put(sys, acs, r);
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}

/* URSB (C4) -- "Logical reverse subtract | ACC' = OP,..,.. - ACC; CC = borrow;
 * OV' = 0".  The operands are the other way round from USB, so the borrow test
 * is on OP < ACC. */
/* URSB C4 -- 9.24, "Logical reverse subtract": ACC' = OP,..,.. - ACC;
 * CC = borrow; OV' = 0.  ACS-wide for the reason UAD gives. */
static void op_ursb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xC4)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t v;
    if (!logical_operand_wide(sys, operand, acs, &v)) return;
    uint64_t b = arith_operand_zx(acs, v);
    uint64_t a = dec_acc_get(sys, acs);
    uint64_t r = b - a;
    cpu_set_cc(sys, (b < a) ? 1u : 0u);          /* borrow -> "less" */
    dec_acc_put(sys, acs, r);
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}

/* CPB (26) -- SFL.md 11.4: "Compare B | B = OP,..,..; CC': 0 B=OP, 1 B<OP,
 * 2 B>OP".
 *
 * It set PSR_ZERO and PSR_NEG, which are aliases for bit 12 (the escape-exit
 * flag) and bit 14 (OVERFLOW) -- so "B is less than OP" set the overflow bit, and
 * the condition code itself was never touched.  It now goes through cpu_set_cc
 * like everything else.
 *
 * Chapter 7 is the B register, whose arithmetic is unsigned, so the comparison
 * is unsigned: a B that looks negative is a large B. */
static void op_cpb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t v;
    if (!arith_operand(sys, operand, &v)) return;
    uint32_t b = sys->cpu->B;
    cpu_set_cc(sys, (b == v) ? 0u : ((int32_t)b < (int32_t)v) ? 1u : 2u);   /* arithmetic compare */
    sys->master_beats += 2;
}
/* CPIB (2E) -- "as CPB, and B' = B + 1" (SFL.md 1159); PSD 8.1.4.6 spells out the
 * overflow rule: "OV is set if this causes B to overflow (i.e. if the contents of
 * B go from 2^31-1 to -2^31); OV is cleared if overflow does not occur."
 *
 * Two defects in the two-line handler this replaces:
 *
 *   - It called op_cpb() and then incremented B UNCONDITIONALLY.  op_cpb returns
 *     early when the operand read faults (the trap is taken and PC is claimed),
 *     so an increment happened on top of a fault -- the "faulting instruction
 *     still retires its register writes" shape.  The read is done here instead, so
 *     a fault returns before any register moves.
 *   - The increment's overflow was never reported, so the one B value at which
 *     the "B overflow" program error can arise never set OV.
 *
 * CC is from the ORIGINAL contents of B (PSD: "0 B (original contents) = operand,
 * 1 B less than operand, 2 B greater than operand"), so the compare precedes the
 * increment.  The comparison itself is unsigned here, matching op_cpb; PSD calls
 * it signed, which is the open item noted at op_adb. */
static void op_cpi_b(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t v;
    if (!arith_operand(sys, operand, &v)) return;   /* trap taken; do not retire */
    uint32_t b = sys->cpu->B;
    cpu_set_cc(sys, (b == v) ? 0u : ((int32_t)b < (int32_t)v) ? 1u : 2u);   /* an ARITHMETIC compare: -1 < 15 */
    if (b == 0x7FFFFFFFu) sys->cpu->PSR |= PSR_OV;    /* 2^31-1 -> -2^31 */
    else                  sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->cpu->B = b + 1u;
    sys->master_beats += 4;
}
/* The descriptor accessors are defined with chapter 10's code, far below here,
 * because MODD was the first handler to need them; VMY is the second.  DESC_SIZE_32
 * is repeated as 5 here for the same reason: it is section 2.1's "32 bits -> 5". */
static inline uint8_t desc_type(const system_t *sys);
static inline uint8_t desc_size(const system_t *sys);

/* VMY (2C) -- Order Code 7.9, ocp.pdf pp82-83 sheet 7.7, figs 33-35.
 *
 * Fig 34, which is the whole definition: "The operation of this instruction is to
 * calculate (i-x)y and check that the result is less than z, where x, y, z are the
 * Dope Vectors.  The result is left in the B register."  Fig 33 defines them: "DOPE
 * VECTORS are sets of three words ... x = lower subscript limit for that dimension.
 * y = number of elements in previous dimensions ... z = number of elements up to
 * the end of that dimension."  And "The descriptor register must contain a type 0
 * descriptor with size code 32-bits - the address field of the descriptor points at
 * x."
 *
 * So x, y and z are three consecutive 32-bit words at DR's address, in that order,
 * and all the arithmetic is SIGNED -- a lower subscript limit and an element count
 * are both signed in every array this serves, and the worked example computes
 * (8-5)*1 = 3.
 *
 * THE ONE COMPARISON IS INCLUSIVE: p83's program-error list says "(i-x)y > z
 * (**includes** (i-x)y = z)", so a result exactly equal to z is an error, not an
 * acceptance.  That parenthetical is the only thing distinguishing the check from an
 * ordinary `<`, and it is easy to read past -- so the witnesses below pair z = r-1
 * against z = r.
 *
 * NOT MODELLED: the four further conditions p83 lists as separate program errors --
 * "i-x unless (12.2/5.3)", "(i-x) bound (12.2/5.2)", "y < 0 check (12.2/5.4)" and
 * "z < 0 masked (12.2/5.5)" -- all of them interrupt-MASKABLE, and all of them
 * cross-referenced to sub-items of 12.2 that this tree has never decoded.  Two are
 * checkable in principle (y < 0, and a bound on i-x) and one is explicitly masked,
 * so guessing which mask governs each would produce a machine that faults where the
 * real one does not.  Recorded rather than invented; the main effect and the
 * inclusive z check -- the two things every worked example in the section exercises
 * -- are implemented.
 *
 * SFL.md's one-line summary of this instruction is wrong in a way worth noting:
 * "B' = (OP,..,.. - x) . y) . y" -- a stray parenthesis and a doubled product. */
static bool bound_check_masked(const system_t *sys);
static void op_vmy(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    switch (sys->cpu->insn_form) {
        case ADDR_LNB_INDIRECT: case ADDR_LNB_INDIRECT_B:
        case ADDR_XNB_INDIRECT: case ADDR_XNB_INDIRECT_B:
        case ADDR_PC_INDIRECT:  case ADDR_PC_INDIRECT_B:
        case ADDR_CTB_INDIRECT: case ADDR_CTB_INDIRECT_B:
        case ADDR_TOS_INDIRECT: case ADDR_TOS_INDIRECT_B:
        case ADDR_IS: case ADDR_ISB:
        case ADDR_B_INDIRECT:   case ADDR_B_INDIRECT_B:
            fprintf(stderr, "[CPU] VMY 2C indirect: 7.9 lists 'Indirect address form "
                    "(see 12.8/12.2)' as a program error -- nothing changed\n");
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return;
        default: break;
    }
    /* "Incorrect type and size code of descriptor in DR (see 12.6/10.4)": a type 0
     * descriptor with size code 5, i.e. 32-bit items. */
    if (desc_type(sys) != 0u || desc_size(sys) != DESC_SIZE_32) {
        fprintf(stderr, "[CPU] VMY 2C: 7.9 requires DR to hold a type 0 descriptor "
                "with size code 32 bits (= %u), and it holds type %u size %u -- "
                "nothing changed\n", DESC_SIZE_32, desc_type(sys), desc_size(sys));
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    uint8_t  acr  = cpu_get_acr(sys);
    uint32_t base = sys->cpu->DR_HI;
    uint32_t i_raw;
    if (!arith_operand(sys, operand, &i_raw)) return;
    int32_t  i = (int32_t)i_raw;
    int32_t  x = (int32_t)mem_read32_acr(sys, base, acr);
    int32_t  y = (int32_t)mem_read32_acr(sys, base + 4, acr);
    int32_t  z = (int32_t)mem_read32_acr(sys, base + 8, acr);
    int32_t  r = (int32_t)((uint32_t)(i - x) * (uint32_t)y);
    /* A bound check is maskable (program mask bit 5): masked, the product is used as it stands.  The Director's signal
     * stack runs so, and indexes STF(0:127) with the user stack's segment 190. */
    if (r >= z && !bound_check_masked(sys)) {
        fprintf(stderr, "[CPU] VMY 2C: (i-x)y = (%d-%d)*%d = %d is not less than "
                "z = %d, and 7.9's program-error list INCLUDES equality -- B "
                "unchanged (PC %08X)\n", i, x, y, r, z, sys->cpu->PC);
        PE_NOTE(PE_VMY_RANGE);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    sys->cpu->B = (uint32_t)r;
    /* Order Code 7.9 (ocp p.194): "As each of x, y and z are accessed the address in DR is
     * incremented by 4 and the bound decreased by 1 ... after execution of the function the
     * address will be increased by 12 and the bound decreased by 3."  This is how the next
     * dimension's VMY finds its triplet without the compiler reloading DR. */
    sys->cpu->DR_HI += 12u;
    {
        uint32_t bound = sys->cpu->DR & 0x00FFFFFFu;
        bound = bound >= 3u ? bound - 3u : 0u;
        sys->cpu->DR = (sys->cpu->DR & 0xFF000000u) | bound;
    }
    sys->master_beats += 2;
}
/* LLN (7C) loads the LOCAL NAME BASE, and the manual is unusually specific
 * about it (SFL.md 11.4, row 4.2):
 *
 *     bits 14-29 of the operand go to LNB; bits 0-13 must equal SSN;
 *     new LNB must be < SF
 *
 * with condition codes for both failures (SFL.md 1224-1227):
 *
 *     8.2   load LNB or exit: bits 0-13 of new LNB != SSN (LNB unaltered)
 *     8.3   load LNB or exit: new LNB >= SF
 *
 * This took the operand as the LNB outright -- neither the shift nor either
 * condition -- so `LLN 0` installed LNB = 0 and every LNB-relative access after
 * it addressed segment zero.  That is what made the rest of the stack family
 * look broken when the real cause was this one instruction; found by running a
 * program (tests/e2e_run_test.py), since the word decodes fine either way.
 *
 * The shift and the SF test are implemented.  The SSN test is NOT, and that is
 * a gap in the documentation rather than a decision: the field is 14 bits, so
 * SSN < 16384, and SFL.md:944 only says "if SSN < 8192" about stack-protection
 * exemption and never gives its value.  Nothing in src/ or SFL.md says what SSN
 * is for the system stack, and a wrong constant here would reject every LLN in
 * a working program -- the more dangerous direction.  So LNB is loaded when the
 * SF test passes and the SSN field is whatever it is, and this comment is the
 * record of what is missing.
 */
/* LLN 7C -- "load L-number base", Order Code 4.2.
 *
 * THE OPERAND IS A DESCRIPTOR READ FROM MEMORY, NOT THE INSTRUCTION'S N.
 *
 * fig 5's k-decode gives three forms that do not use k'/k" at all, and the oracle
 * plants LLN in one of them:
 *
 *     imp8004.imp:2371   PSF1(LLN,1,0)   ! RESET TO CALLING FRAME
 *
 * PSF1's second parameter is k (`%ROUTINE PSF1(%INTEGER OPCODE,K,N)`,
 * `ABORT %UNLESS 0<=K<=2`), so k = 1, which is `.L n`: "operand is the CONTENTS of the
 * item at LNB + n" (PSD 2.5.1 6.3.2, SFL.md 5.1).  PSF1 packs the short form as
 * `(K&1)<<7` of the second byte for k's low half and `N&127` at word bits 22-16, and
 * for K = 1 with N = 0 that is a 16-bit instruction with k = 1 and n = 0.
 *
 * This handler used to read bits 0-13 and 14-29 of `operand` -- the displacement --
 * and its own comment worked out why that cannot be right: a descriptor is 30 bits
 * (14 of SSN + 16 of LNB) and a primary operand's N is 18, so the operand cannot be
 * the literal.  It concluded that correctly and then read the literal anyway, which is
 * why the condition-code checks below fired on a zero field and LLN could never load
 * LNB.
 *
 * The descriptor is now READ, as the form says.  Fig 22 puts SSN in bits 0-13 and LNB
 * in 14-29 of the stored item, and SFL.md 5.4 confirms a descriptor is a whole word
 * here: `STLN`'s effect row is `OP' = SSN/LNB` as a PAIR.  Both checks below are
 * Order Code 4.2's own conditions and are unchanged; what changed is where the item
 * comes from. */
static void op_lln(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    uint32_t item = 0;
    if (!arith_operand(sys, operand, &item)) return;   /* trap taken; do not retire */

    uint32_t ssn_field = (item >> 18) & 0x3FFFu;    /* bits 0-13: the top fourteen */
    uint32_t lnb_field = item & 0x3FFFFu;           /* the displacement, in bytes */

    /* BOTH CONDITIONS ARE PROGRAM ERRORS, not condition codes.  SFL.md 1333 lists
     * them as such --
     *
     *     8.2  load LNB or exit: bits 0-13 of new LNB != SSN (LNB unaltered)
     *     8.3  load LNB or exit: new LNB >= SF
     *
     * -- and PSD 7.4.2.8 gives the same two as sub-errors 2 and 3 of the "Stack"
     * program error.  The handler read "8.2"/"8.3" as condition codes and only
     * reported; they are the program-error INDICES, so each takes the trap.  LNB is
     * left unaltered by the instruction (the trap push then moves it, which is the
     * interrupt, not the instruction).  CPU_SSN is 4 -- EMAS's supervisor value,
     * chop22bs.imp:1688 -- so a descriptor carrying any other SSN is refused. */
    if (ssn_field != (sys->cpu->SSN & CPU_SSN_FIELD_MASK)) {
        fprintf(stderr, "[CPU] LLN 7C: descriptor SSN field 0x%X is not the current "
                "stack number 0x%X -- program error (SFL.md 1333 / PSD 7.4.2.8.2), "
                "LNB unaltered\n", ssn_field, sys->cpu->SSN & CPU_SSN_FIELD_MASK);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    if (lnb_field >= (sys->cpu->SF & 0x3FFFFu)) {
        fprintf(stderr, "[CPU] LLN 7C: descriptor LNB 0x%X is not below SF 0x%08X "
                "-- program error (SFL.md 1333 / PSD 7.4.2.8.3), LNB unaltered\n",
                lnb_field, sys->cpu->SF);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    /* Both conditions hold, so this is the load.  SFL.md 5.1: "Addressing below LNB is
     * not possible: LNB is always <= SF", and the check above is that inequality, so
     * the value installed is a valid frame base rather than the 0-3 the old code
     * managed to produce. */
    sys->cpu->LNB = (sys->cpu->LNB & ~0x3FFFFu) | lnb_field;   /* keep a segment already in the register */
    sys->master_beats += 2;
}

/* RALN (6C) sets LNB to SF minus its operand, and the operand counts STACK
 * CELLS.  Order Code Fig 19, sheet 4.5, says it outright in its own heading:
 *
 *     RAISE LNB (RALN)   RALN, 5 sets LNB equal to the value of SF minus 5
 *
 * and the figure draws five cells between LNB' and SF, labelled "operand = 5".
 *
 * This handler multiplied the operand by 4, on the reasoning that LNB had to be
 * word aligned and that a byte-address base made that necessary.  Neither holds:
 * SF holds "the word address" (Order Code 4.6) and the operand is "a signed
 * number (of words)", so the two are in the same units and the sum needs no
 * scaling.  A word address need not be a multiple of four -- 0x2FFB addresses
 * bytes 0x2FFB-0x2FFE perfectly well.
 *
 * The multiplication was introduced to make a call-and-return round trip work,
 * and the test that "verified" it asserted that LNB was word aligned -- which
 * was the false premise, so the test could not fail.  The 5-cells-in-the-figure
 * reading is what a byte-oriented reading would predict, and the figure says
 * otherwise.
 */
/* RALN (6C) -- Order Code Fig 19 (ocp.pdf PDF page 46): "RALN.5 sets LNB equal
 * to the value of SF minus 5."  The operand is a count of WORDS, SUBTRACTED --
 * the same units as ASF's, which section 4.6 states outright: "The operand,
 * regarded as a signed number (of words), is added to the WORD ADDRESS in SF".
 * So SF is a word address, the operand is a word count, and there is no scaling.
 * RALN's own sheet (dev/ocr/pg-144.txt) agrees without qualification: "LNB is
 * changed to the value of (SF - terminal operand).  The operand is regarded as a
 * number of words which must be less than the current value of SF".
 *
 * What WAS wrong: the raw uint16_t `operand`.  A primary operand's N is 18 bits
 * (PSD 2.5.1 6.1: "function 7 | k 2 | k' 2 | k\" 3 | N 18"), so bits 16-17 were
 * being lost -- the same truncation fixed in op_sl, op_slb, op_lb and op_asf.
 * RALN now goes through arith_operand() like ASF and the rest of the family, so
 * the FORM decides whether the raw field is a value -- only the literal form
 * keeps it.
 *
 * THE TWO CHECKS pg-144 LISTS ARE NOW MADE.  Its program-error list is "1 Operand
 * addressing errors, 2 Operand < 0, 3 Operand > (SF-LNB)", and its summary says
 * "The potential new value of LNB must not be less than the old.  If either check
 * fails, LNB is unchanged."  So the operand must be non-negative AND no larger
 * than SF-LNB, which is exactly "the new LNB must not be less than the old".
 * Neither check was made before this; a RALN whose operand exceeded the frame was
 * applied anyway and put LNB below its previous value -- the mistake the sheet's
 * second program error names.  Detecting "Operand < 0" needs the signed reading,
 * which is why the operand is not "just unsigned": a negative count is an error,
 * not a huge positive one.
 *
 * The one clause not acted on is pg-144's parenthetical "(so operand bits 0 to 15
 * must be zero)", which contradicts its own "number of words" in the same
 * sentence -- a word count of 5 has bits 0-15 = 0x0005, not zero.  It is not read
 * as evidence for byte or nibble units, because the unbeatable sentence is the
 * one calling SF a "word address" (section 4.6 above).  Recorded, not guessed. */
/* RALN (6C) -- see the sheet citation above.  ADDR_B is special-cased for the
 * same reason op_asf special-cases it: `RALN B` raises by B's VALUE, and reading
 * insn_addr there would read the CONTENTS of the word at address B instead. */
static void op_raln(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    int32_t words;
    if (sys->cpu->insn_form == ADDR_B) {
        words = (int32_t)sys->cpu->B;               /* the operand IS B */
    } else {
        uint32_t raw;
        if (!arith_operand(sys, operand, &raw)) return;  /* trap taken; do not retire */
        words = (int32_t)raw;                      /* a count of words */
    }
    uint32_t room = (sys->cpu->SF - sys->cpu->LNB) >> 2;   /* SF >= LNB is invariant; in words */
    if (words < 0) {
        fprintf(stderr, "[CPU] RALN 6C: operand %d is negative and 4.5's "
                "program-error list names 'Operand < 0' -- LNB unchanged\n", words);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    if ((uint32_t)words > room) {
        fprintf(stderr, "[CPU] RALN 6C: operand %d exceeds SF-LNB (%u), which "
                "4.5's program-error list names 'Operand > (SF-LNB)'; the new "
                "LNB would be below the old -- LNB unchanged\n", words, room);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    sys->cpu->LNB = sys->cpu->SF - (uint32_t)words * 4u;
    sys->master_beats += 2;
}
/* ASF (6E) -- Order Code section 4.6 (ocp.pdf PDF page 47):
 *
 *     4.6  Adjust SF (ASF) #6E (see fig 21)
 *          Operand length : 32 bits
 *          "The operand, regarded as a signed number (of words), is added to
 *           the word address in SF."   CC : Unaltered.
 *          Program errors : Operand addressing errors.  New SF < LNB causes
 *           Program error interrupt (see fig 21).
 *
 * SIGNED, and of WORDS.  The handler was `SF += operand` on the raw uint16_t,
 * which has two defects:
 *
 *   1. It is unsigned.  A negative displacement -- which is the ordinary way to
 *      shrink a stack frame, and what PRCL's own sequence needs -- came out as a
 *      huge positive addition.  `SF += 0xFFFF` is `SF - 1` in two's complement
 *      and so the unsigned form wraps to the same answer by accident for small
 *      negatives, but `ASF -10` encoded as an 18-bit literal arrives as 0x3FFF6
 *      and moves SF forwards by 262134 instead of back by 10.
 *   2. It ignores that the operand is a count of WORDS while SF is a word
 *      address, so no scaling is needed -- but it also ignores that a primary
 *      operand's N is 18 bits, and the raw uint16_t has already lost bits 16-17.
 *      insn_n_signed() sign-extends bit 17, which is what a signed displacement
 *      wants.
 *
 * "New SF < LNB causes Program error interrupt" is NOW implemented (see the tail
 * of the handler): Fig 21's caption on page 48 spells the condition out, and the
 * sheet that continues 4.6, dev/ocr/pg-011.txt, says explicitly that a failed check
 * "occurs [as] an error" and leaves SF unaltered -- which is the decision the fix
 * was waiting on. */
static void op_asf(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* Order Code 4.6, "Adjust SF (ASF) #6E" (ocp.pdf p47, sheet 4.6):
     *
     *     The operand, regarded as a signed number (of words), is added to the
     *     word address in SF.  Bits 0-15 of the operand must be all the same and
     *     must equal the carry out of the most significant bit of SF when
     *     performing the sum, i.e. segment overflow is not permitted.  The
     *     result must be greater than LNB, SF IS NOT ADJUSTED if these checks
     *     are not satisfied.  New stack locations are not cleared.  If the
     *     operand involves TOS, SF is decremented before being adjusted.  If the
     *     location pointed at by SF, after adjustment, lies beyond the stack
     *     segment limit, or lies in a page which is not available in main store,
     *     a virtual store condition occurs ... In this case SF is not adjusted
     *     but the adjusted address must be left in the VSI parameter.
     *     CC : Unaltered.
     *
     * THE OPERAND WAS THE INSTRUCTION'S N, REGARDLESS OF THE FORM.  It now goes
     * through the same reader every other arithmetic instruction uses, so the form
     * decides whether the raw field is a value -- the LITERAL form only.
     *
     * The oracle uses three forms and none of them is the literal displacement this
     * was reading:
     *
     *   imp8004.imp:2270  ! ASF B / ADVANCE BY B WORDS
     *   imp8004.imp:2286             PF1(ASF,0,BREG,0)      k'=0, k"=BREG(7), N=0
     *   imp8004.imp:4047  INSTR=(ASF+..)<<24!3<<23!(VALUE-WK+3)>>2
     *                                                             k=3, literal N
     *
     * So `ASF B` advances by B's VALUE, which is what `ADDR_B` means -- not by the
     * contents of the word at address B, which is what reading `insn_addr` would have
     * done.  That is why ADDR_B is special-cased below rather than left to the
     * memory reader.
     *
     * The sheet's TOS clause is implemented too: "If the operand involves TOS, SF is
     * decremented before being adjusted".  It was quoted in this handler's own comment
     * for as long as the comment existed and never coded.
     *
     * BOTH of 4.6's checks are now made, and the "bits 0-15" clause that looked like
     * it rejected `ASF 5` does not: the PSD numbers bits from the MOST significant
     * end, so "bits 0-15 of the operand" are the operand's HIGH half.  See the
     * segment-overflow check below.  The only clause still not made is the
     * virtual-store condition, which needs a VSI parameter this cpu_state_t does not
     * have.  The TOS decrement, once four words, is now the one word §11.4's k" = 6
     * row gives: ceil(32 / 32). */
    int32_t amount;
    if (sys->cpu->insn_form == ADDR_B) {
        amount = (int32_t)sys->cpu->B;              /* the operand IS B */
    } else {
        uint32_t raw;
        if (!arith_operand(sys, operand, &raw)) return;   /* trap taken; do not retire */
        amount = (int32_t)(int32_t)raw;            /* a signed count of words */
    }
    /* "If the terminal operand is TOS, SF is decremented as the operand is accessed
     * before being adjusted" (pg-010).  THE AMOUNT IS A WORD, and it was written as
     * four: `base -= 4` is a byte address's worth, while SF counts words -- SFL.md
     * 10.6, and §11.4's k" = 6 row, which says the access decrements SF by
     * ceil(operand length / 32) WORDS.  4.6's operand length is fixed at 32 (pg-010,
     * "Terminal operand length: 32"), so the decrement is exactly one word and
     * `ASF .T` used to drop SF by four.  The operand was read through
     * `arith_operand` above, which does not move SF -- for every other instruction a
     * k" = 6 operand leaves SF alone and only a STORE through TOS advances it
     * (store_advance_frame_if_top_of_stack) -- so 4.6's decrement is applied here, by
     * the instruction that consumes the item. */
    uint32_t base = sys->cpu->SF;
    switch (sys->cpu->insn_form) {
        case ADDR_TOS: case ADDR_DR_TOS:
        case ADDR_TOS_INDIRECT: case ADDR_TOS_INDIRECT_B:
            base -= 4;                     /* ceil(32 / 32) words */
            break;
        default:
            break;
    }
    uint32_t new_sf = (uint32_t)((int32_t)base + amount * 4);
    /* BOTH OF 4.6'S CHECKS ARE NOW MADE.  The sheet that continues 4.6
     * (dev/ocr/pg-011.txt) spells them out and says what a failure does:
     *
     *     The following checks are made:  1 That the adjustment would not cause
     *     the stack to overflow into another segment   2 That the new value of SF
     *     would be greater than LNB.  If either check fails, an error occurs and
     *     SF remains unaltered.
     *
     * So BOTH are program errors that leave SF ALONE -- which is why the TOS
     * decrement is computed into `base` rather than written to SF: "SF remains
     * unaltered" means the value SF had on entry, not the decremented one.
     *
     * CHECK 1, AND WHY THE CLAUSE DOES NOT REJECT `ASF 5`.  4.6 states it as "bits
     * 0-15 of the operand must be all the same and must equal the carry out of the
     * most significant bit of SF when performing the sum".  The PSD numbers bits
     * from the MOST significant end -- bit 0 is the sign and bit 15 is the least
     * significant, exactly as LXN's "ignore bits 30, 31" means the two low bits and
     * PRCL's "SF is even (bit 15 = 0)" makes bit 15 the low one.  So "bits 0-15 of
     * the operand" are its HIGH half, not its low half, and the clause reads:
     *
     *   - the operand must be the sign-extension of a 16-bit quantity, i.e. the word
     *     count has to FIT in the segment's 16-bit SF field; and
     *   - that extension must equal the carry out of the 16-bit sum, i.e. SF plus the
     *     count must not leave the segment.
     *
     * SF IS 16 BITS -- PRCL's even test is bit 15 and STSF packs it into bits 14-29
     * -- so the segment is 2^16 words and the result must stay in [0, 0xFFFF].  This
     * is pg-010's program error 3, "Segment overflow".  `ASF 5` has high half 0x0000
     * and adds 5 without a carry, so it is untouched as it must be; `ASF 0x1FFFF` has
     * high half 0x0001, a count no 16-bit frame can hold, and is rejected.  A
     * truncating reader would let it through with the low half (here no carry), so
     * the rejection is also a witness that all 18 bits of N were read. */
    uint32_t op_hi    = (uint32_t)amount >> 16;
    bool     hi_ok    = (op_hi == 0u) || (op_hi == 0xFFFFu);
    bool     carry    = ((((base >> 2) & 0xFFFFu) + ((uint32_t)amount & 0xFFFFu)) >> 16) != 0u;
    bool     carry_ok = (op_hi == 0u) ? !carry : carry;
    if (!hi_ok || !carry_ok) {
        fprintf(stderr, "[CPU] ASF 6E: the count 0x%08X would take SF 0x%08X out of "
                "the segment (4.6 check 1, \"segment overflow\") -- SF unaltered\n",
                (uint32_t)amount, sys->cpu->SF);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    if (new_sf <= sys->cpu->LNB) {
        fprintf(stderr, "[CPU] ASF 6E: the new SF 0x%08X would not be greater than "
                "LNB 0x%08X, and 4.6's check 2 makes that a program error -- SF "
                "unaltered\n", new_sf, sys->cpu->LNB);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    sys->cpu->SF = new_sf;
    sys->master_beats += 2;
}

/* LXN (7E) -- Order Code Fig 20, "LOAD XNB (LXN)" (ocp.pdf PDF page 46):
 *
 *      Operand : 0 ───────────────────────── 29 | 30  31
 *                                          Ignore bits 30, 31
 *      XNB     : 0 ───────────────────────── 29
 *
 * So the operand is THIRTY bits and bits 30-31 are discarded, and there is NO
 * shift: this is a straight copy into a 30-bit register.  That agrees with
 * Fig 16, which lists "XNB = Extra Name Base (30 bits)".
 *
 * The handler was `XNB = operand` on the uint16_t parameter, so it kept SIXTEEN
 * bits -- bits 16-29 of every operand were dropped.  The literal case is the
 * 18-bit N truncated to 16; the address case is worse, losing two bits off a
 * word it had just read.
 *
 * NO SHIFT HERE, deliberately, and the asymmetry with the STXN fixed alongside is
 * not an oversight.  Section 4.5 says of STXN that XNB is "expanded to a 32-bit
 * byte address by concatenating two zero bits on the right" -- that expansion is
 * a property of the byte address STXN WRITES OUT.  Fig 20 shows LXN copying its
 * operand into XNB with no arithmetic at all, so the round trip through memory
 * is not the identity and is not meant to be.  Doing what STXN does here would
 * have been the "one helper, two layouts" error again.
 *
 * bits 30-31 are dropped on load, matching "Ignore bits 30, 31". */
static void op_lxn(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t v;
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        v = insn_lit_load(sys);       /* the 18-bit N, zero-extended to 30 */
    else if (sys->cpu->insn_form == ADDR_B)
        v = sys->cpu->B;                 /* `LXN %B`: the operand is the B register itself */
    else {
        uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) { sys->master_beats += 2; return; }
        v = mem_read32_phys(sys, phys);
    }
    /* fig 20: the operand's two least significant bits (30-31) are ignored.  XNB is held as a byte
     * address -- every (XNB+N) operand is XNB + 4N and ACT / the PSD 9.3 load put a full address in
     * it -- so the value is kept whole with those two bits clear.  Masking to 30 bits instead
     * dropped the segment number (X'80180000' became X'00180000'). */
    sys->cpu->XNB = v & ~3u;
    sys->master_beats += 2;
}
/* PRCL (18, primary) is the PRE-CALL instruction: SFL.md 11.4 gives
 *
 *     PRCL | 18 | P | 4.8 | Pre-call | stack SSN + LNB and ASF
 *
 * and section 4 of the Order Code is "Instruction types", so "4.8" is a
 * primary-format instruction reference and NOT a privilege marker.  It used to
 * call require_kernel(), which meant no user program could ever call a routine:
 * every procedure call on this machine begins with a pre-call, so a
 * privileged pre-call is a machine on which no procedure can be called at all.
 * The oracle agrees -- all twelve of its PSF1(PRCL,0,4) sites are ordinary call
 * sequences, in the compiler's own library code as much as anywhere.
 *
 * All three of the things the description lists are modelled here.  The
 * descriptor PRCL stacks is the frame base the callee's RALN raises LNB to, and
 * TOS is left pointing at it -- see the function below. */
/* PRCL (18) is the PRE-CALL, and Order Code sheet 4.8 specifies it in full.
 * All four steps are implemented:
 *
 *   a) The operand is fetched; it must be a 7-bit literal.
 *   b) If SF is even (bit 15 = 0), SF is incremented by 1.
 *   c) LNB is expanded to a 32-bit byte address (SSN on the left, two zero bits
 *      on the right) and, with bit 31 set to 1 when b) fired, STACKED; SF is
 *      then incremented by 1.
 *   d) ASF follows: the 7-bit operand, a number of words, is added to SF (4.6).
 *
 * Where the descriptor lands is fixed by the frame, not guessed.  c) writes it
 * at SF after b), i.e. at OLD_SF + (b ? 1 : 0), and then RALN r puts LNB at
 * SF - r.  With the calling convention r = operand + 1, and SF after d) equal
 * to OLD_SF + (b ? 1 : 0) + 1 + operand, SF - r = OLD_SF + (b ? 1 : 0) --
 * exactly the word c) wrote.  So the descriptor sits at the callee's LNB (word 0
 * of the new frame), the "SSN + OLD LNB" cell of Fig 23.  It also reproduces
 * the PRECALL page's claim that "LNB+5 will always be on a long-word boundary":
 * after d), SF is even in both parities (+1+1+4 when old SF was even, +0+1+4
 * when it was odd) and LNB + 5 = SF.
 *
 * b) is not cosmetic either: the "even SF" test is bit 15, so SF is a 16-bit
 * word address, and the increment makes the byte address formed in c) a
 * multiple of four -- the "efficiency of stack access to larger 2900 OCP's"
 * the PRECALL note gives.
 *
 * TOS is set to the descriptor's address, the frame base, which is the target
 * procedure's LNB.  That is the literal reading of the CALL page's precall step
 * 1, "store the current LNB at TOS (which will be the target procedure's LNB)";
 * a caller advancing a per-argument cursor from there is code the generated
 * program writes and is not modelled here.  Bit 31 of the stacked descriptor is
 * the flag EXIT reads to decide whether to collapse the stack; op_exit does not
 * model collapse yet, so the flag is stored and not consumed. */
static void op_prcl(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    /* a) The operand is a 7-bit literal, carried in N. */
    uint32_t lit = insn_n_unsigned(sys) & 0x7Fu;
    /* b) SF even -> increment by 1. */
    bool aligned = ((sys->cpu->SF & 4u) == 0u);   /* SF even as a word number */
    /* SF is not moved until the store can be made: a page fault restarts the instruction from the registers saved
     * at the fault, and a PRCL that had already aligned SF pushed the link one word too high (the IMP80 compiler's
     * "Address error" on a second compile: its stack crossed into a page not in store). */
    const uint32_t slot = sys->cpu->SF + (aligned ? 4u : 0u);
    /* c) Stack the (SSN << 18) | (OLD LNB << 2) descriptor at SF, bit 31 set
     * when b) fired, then SF++.  The same layout STLN/STSF write (4.7). */
    uint32_t desc = cpu_stack_descriptor(sys, sys->cpu->LNB);
    if (aligned) desc |= 1u;           /* "bit 31" counts from the left: it is the LOW bit */
    uint32_t phys = mmu_translate_write(sys, slot);
    if (phys == ~0u) { sys->master_beats += 2; return; }
    mem_write32_phys(sys, phys, desc);
    sys->cpu->TOS = slot;
    sys->cpu->SF = slot + 4u;
    /* d) ASF: the operand is a signed number of words (4.6). */
    sys->cpu->SF += lit * 4u;
    sys->master_beats += 2;
}
/* MPSR 32 - "Modify PSR".  Order Code 5.10, fig 25.  The manual's operand
 * layout, as transcribed at SFL.md 11.4 and in the comment this replaces:
 *
 *   16-23  the program-mask pattern, one bit per mask bit
 *   24     if 1, PM bits whose pattern bit is 1 are made 1
 *   25     if 1, PM bits whose pattern bit is 0 are made 0
 *   26     if 1, bits 28-29 overwrite CC
 *   27     if 1, bits 30-31 overwrite ACS
 *   28-29  the CC value
 *   30-31  the ACS value
 *
 * THAT LAYOUT DOES NOT FIT THE INSTRUCTION, and that is the whole problem.
 * A primary 32-bit 2900 word is `function 7 | k 2 | k' 2 | k" 3 | N 18`
 * (cpu.c:2396, PSD 2.5.1 6.1), so N is EIGHTEEN bits wide and the handler
 * signature can only ever deliver bits 0-15.  The fields above need bits
 * 16-31: sixteen bits that do not exist in a primary operand.
 *
 * The implementation this replaces read the low 16 bits and then tested bits
 * 16-31 of that 16-bit value, which can never be set.  So:
 *
 *     (o >> 16) & 0xFF  == 0   always, for all 65536 reachable values
 *     o & (1u << 24)     == 0   always -- the pattern is never read
 *     o & (1u << 27)     == 0   always -- ACS is never written
 *     (o >> 30) & 3      == 0   always -- so the ACS = 0 program-error-13.7
 *                                  branch below was UNREACHABLE dead code
 *
 * MPSR was therefore a complete no-op wearing a full implementation, and its
 * own comment ("with 24-27 clear MPSR writes nothing at all") described a
 * behaviour it could never reach rather than the defect it had.  Enumerating
 * all 65536 values of the uint16_t operand was done to confirm this.
 *
 * So it is NOT implemented here, and it now says so every time it executes
 * instead of quietly changing nothing.  The previous silence was the defect:
 * a guest program that masked, cleared or resized its program mask through
 * MPSR computed silently wrong results with no diagnostic of any kind.  A
 * visible refusal is strictly better than a silent no-op, and better still
 * than encoding a guessed bit layout.
 *
 * To implement it, one of these has to be established from the Order Code
 * first, and the answer changes the code:
 *
 *   a) that fig 25's bit numbers are relative to the whole 32-bit WORD rather
 *      than to the operand -- in which case the fields sit in N (bits 16-17
 *      plus the k/k'/k" fields), the layout is a reinterpretation of the
 *      addressing bits, and MPSR is a primary instruction with an unusually
 *      dense operand;
 *   b) that MPSR is a SECONDARY instruction taking a 32-bit operand, in which
 *      case the handler needs insn_n and a wider parameter, not `operand`;
 *   c) that the transcription at SFL.md 11.4 is wrong.
 *
 * Until one of those is read out of the manual, encoding anything here would
 * be a guess.  The oracle uses MPSR ten times, so this is worth settling --
 * but it is a manual question, not a coding one. */
/* MPSR 32 -- 5.10, "Modify PSR": set/clear PSR bits selected by OP,..,..;
 * CC' = OP,. 2-4; OP 5 5_4) = ACS.
 *
 * WAS REFUSED, AND THE STATED REASON WAS WRONG.  It said the operand layout "needs
 * bits 16-31 and a primary operand's N is 18 bits wide, so the documented fields
 * cannot be encoded".  That is true of the LITERAL form only, and the oracle does not
 * use it:
 *
 *     imp8004.imp:2771  PSF1(ST,1,N)        ! STORE EVENT, SUBEVENT & LINE
 *     imp8004.imp:2772  PSF1(MPSR,1,N+8)
 *
 * k = 1 is fig 5's `.L n` -- "the operand is the CONTENTS of the item at LNB + n" --
 * so MPSR's operand is a full 32-bit word, and it is the word ST has just stored.
 * Which is precisely the fig-25 layout.  `.L n` only became readable this session,
 * so the refusal outlived its own justification.
 *
 * THE FOUR CONTROL BITS ARE ENABLES, and with all four clear the instruction writes
 * nothing at all:
 *
 *     bit 24   PM bits whose pattern bit is 1 are made 1
 *     bit 25   PM bits whose pattern bit is 0 are made 0
 *     bit 26   bits 28-29 overwrite CC
 *     bit 27   bits 30-31 overwrite ACS
 *
 * That `1110` at bits 24-27 leaves bit 27 clear, which is why 5.10's note can say the
 * operand makes MPSR overwrite PM and CC "but not ACS, unless bit 27 is made 1" --
 * the one place the Order Code states a CONSEQUENCE of the lowest-bit-first digit
 * convention, and the same reading op_sig's descriptor depends on.  See that comment
 * for the proof.
 *
 * 13.7: "MPSR or EXIT attempts to set ACS = 0" is a program error, and ACS = 0 is the
 * invalid width (10.4). */
static void op_mpsr(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    uint32_t op;
    if (!arith_operand(sys, operand, &op)) return;

    /* PSD bit N = C bit (31-N).  Enable bits at PSD 24-27 = C bits 7-4. */
    uint32_t en_pm_set  = (op >> 7) & 1u;           /* PSD 24 = C bit 7 */
    uint32_t en_pm_clr  = (op >> 6) & 1u;           /* PSD 25 = C bit 6 */
    uint32_t en_cc      = (op >> 5) & 1u;           /* PSD 26 = C bit 5 */
    uint32_t en_acs     = (op >> 4) & 1u;           /* PSD 27 = C bit 4 */
    if ((en_pm_set | en_pm_clr | en_cc | en_acs) == 0u) {
        sys->master_beats += 2;
        return;
    }
    uint32_t pattern = (op >> 8) & 0xFFu;           /* PSD 16-23 = C bits 15-8 */
    uint32_t pm = (sys->cpu->PSR >> PSR_PM_SHIFT) & PSR_PM_MASK;
    if (en_pm_set) pm |= pattern;
    if (en_pm_clr) pm &= ~((~pattern) & 0xFFu);
    sys->cpu->PSR = (sys->cpu->PSR & ~((uint32_t)PSR_PM_MASK << PSR_PM_SHIFT))
                 | (pm << PSR_PM_SHIFT);
    if (en_cc) cpu_set_cc(sys, (uint8_t)((op >> 2) & 3u));  /* PSD 28-29 = C bits 3-2 */
    if (en_acs) {
        uint32_t acs = op & 3u;                      /* PSD 30-31 = C bits 1-0 */
        if (acs == 0u) {                           /* 13.7, and 10.4's invalid width */
            fprintf(stderr, "[CPU] MPSR 32: the operand sets ACS = 0, which 13.7 "
                    "makes a program error -- PSR left unaltered\n");
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            sys->master_beats += 2;
            return;
        }
        /* Shortening a 64-bit accumulator to 32 bits keeps the LEAST significant half: "a change
         * of size ... truncates on the left" (cpu_acc_size_bytes).  A 64-bit item is held with its
         * first memory word in ACC and its second in ACC_HI (op_lsd), and the second is the least
         * significant, so it becomes the 32-bit accumulator.  stboot1s depends on it:
         * `LSD CONFIGK; MPSR X'11'; OR FIXA; ST CONAD` takes the ADDRESS word of the descriptor. */
        if (acs == 1u && cpu_get_acs(sys) == 2u) { sys->cpu->ACC = sys->cpu->ACC_HI; sys->cpu->ACC_HI = 0; }
        cpu_set_acs(sys, (uint8_t)acs);
    }
    sys->master_beats += 2;
}
/* CPSR (34) -- Order Code 5.11, ocp.pdf p60 sheet 5.9.
 *
 *   Operand Length: 32 bits
 *   Description: The contents of the PM, CC and ACS fields of PSR are stored in
 *                 the operand location, in the following 32-bit format:
 *
 *                     Bits 0-15    0's
 *                     Bits 16-23   PM
 *                     Bits 24-27   1110  (see note below)
 *                     Bits 28, 29  CC
 *                     Bits 30, 31  ACS
 *
 *   Note: Subsequent use of this operand by 'Modify PSR' (5.10) causes PM and CC
 *         to be overwritten, but not ACS, unless bit 27 is made 1.
 *   CC : Unaltered.
 *   Program errors: Operand addressing errors; Literal operand (see 12.8/12.1);
 *                   Significant part of operand truncated (see 12.3/6.0).
 *
 * The field POSITIONS are the point: this is not "store PSR", it is a re-encoding
 * of three PSR fields into the format 5.10 reads back, and two of the five fields
 * are generated: bits 0-15 are written as 0 and bits 24-27 as 1110.  Storing PSR
 * itself would put whatever is in bits 0-15 and 24-27 into the operand, and those
 * are not zero by construction -- 5.11's layout zeroes the low half on purpose.
 *
 * `1110` AT BITS 24-27 IS 0x07000000, NOT 0x0E000000, because a digit string in
 * this document is written LOWEST BIT FIRST -- the leftmost character is the
 * lowest-numbered bit.  The document puts bit 0 on the left everywhere (fig 67's
 * accumulator runs "0 ... 7 8 ... 31", fig 15's field labels do the same, and
 * §11.4's "two zero bits on the right" means bits 30-31), and §8.10's SIG has the
 * same rule with a longer worked proof in its comment.
 *
 * THIS SHEET'S OWN NOTE PROVES IT, because it is the one place the Order Code
 * states a CONSEQUENCE of one of these patterns: "Subsequent use of this operand by
 * 'Modify PSR' (5.10) causes PM and CC to be overwritten, but not ACS, unless bit
 * 27 is made 1".  Read lowest-bit-first, `1110` sets bits 24, 25 and 26 and
 * clears bit 27, and 5.10 acts on precisely those -- bit 24 makes PM bits 1, bit 25
 * makes PM bits 0, bit 26 overwrites CC, bit 27 overwrites ACS.  All three effects
 * the note names come out right and the fourth is the stated exception.  Read the
 * other way round, bit 27 would be 1 (ACS always overwritten, exception
 * unreachable) and bit 24 would be 0 (PM NOT overwritten) -- the note would be
 * wrong about two of the three effects it names.
 *
 * The fields are assembled from PSR rather than OR-ed out of it.  Bits 24-27 of
 * PSR are "reserved" (vme.h) so they are probably zero, but OR-ing the `1110` in
 * would only overwrite them if they were, and a reserved field that some future
 * code uses is exactly how this sheet's own `1110` stops being `1110`.
 *
 * The listed "Significant part of operand truncated" error cannot arise: the
 * operand is 32 bits and the value is built entirely inside 32 bits.  It is not
 * faked. */
static void op_cpsr(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    if (cpu_store_to_literal(sys, 0x34)) { sys->master_beats += 2; return; }
    /* PM, CC and ACS sit where they sit in the PSR, which is what makes the
     * CPSR/MPSR round trip work -- so they are placed with the PSR's own macros
     * rather than with literal shifts.  The literal ones (<<16, <<28, <<30) were
     * the same mirror error the PSR masks had. */
    uint32_t v = ((sys->cpu->PSR >> PSR_PM_SHIFT) & PSR_PM_MASK) << PSR_PM_SHIFT  /* PM */
               | (((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK) << PSR_CC_SHIFT) /* CC */
               | ((uint32_t)cpu_get_acs(sys) << PSR_ACS_SHIFT)              /* ACS  */
               | CPSR_CONTROL_ENABLE_BITS;
    if (sys->cpu->insn_form == ADDR_B) {          /* `CPSR %B`: the operand IS the B register (CHOPSUPE's WAIT) */
        sys->cpu->B = v;
        sys->master_beats += 2;
        return;
    }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u) mem_write32_xlated(sys, phys, v);
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 2;
}
/* ACT (Activate), function code 3E -- PSD 9.1/9.2 (sheets 136-137).
 *
 *     9.1  The only privileged instruction is Activate (Function Code 3E) and
 *          PRIV must be set for its execution.
 *
 *     9.2  Operand length: 128 bits
 *          The first two words of the operand are loaded to LSTB (see section
 *          3.2.3).  Bits 14-30 of the first word, and 0-3 and 29-31 of the
 *          second word are ignored (spare).  The third word is ignored (spare).
 *          Bits 0-13 of the fourth word contain the new value of SSN; bits
 *          14-31 are ignored (spare).  After loading LSTB the action of the
 *          instruction is to generate the base address of segment (SSN+1) ...
 *          and unload the contents of words 0-15 of that segment (the 'process
 *          state') to the appropriate CPU registers, the reverse of the
 *          stack-switching interrupt process portrayed in Figure 4 of section
 *          5.3.  ... Virtual addressing mode is assumed throughout.
 *
 * This REPLACES an invented instruction.  op_act used to read the instruction's
 * `reg` field as a target ring and switch ACR and ACS -- which is not what ACT
 * is, touches neither LSTB nor the process state, and had no witness: the
 * corpus contains DACT, SACT and EXACT, and no ACT.  So nothing depended on the
 * old behaviour and PSD's own description was the only reading of it left.
 *
 * PSTB is not altered (sheet 137), and nothing here writes it.
 *
 * Sheet 137, on the EP request and on IC:
 *
 *     "If bit 31 of the first word of the operand is a 1, and if the EP
 *      interrupt mask bit is not set in the new SSR, an Event Pending
 *      interrupt occurs on resumption of the process.  ... PSTB is not
 *      altered.  Execution of Activate may cause the new value of IC
 *      (section 3.2.6) to be decremented."
 *
 * The IC decrement is permissive ("may"), and this tree does not maintain IC,
 * so it is left.  CC is "as specified in new PSR", which the PSR load
 * installs. */
static void op_act(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.1: PRIV must be set.  7.4.2.9.6 makes its absence a privilege program
     * error ("Diagnose or Activate executed without privilege permission"). */
    if (!(sys->cpu->PSR & PSR_PRIV)) {
        fprintf(stderr, "[CPU] ACT 3E without PRIV: 9.1 requires PRIV = 1 for "
                "Activate, and 7.4.2.9.6 is a program error -- nothing "
                "changed\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    /* The operand is 128 bits, so it cannot be a literal (18 at most) and it
     * cannot be the unassigned k"=1 form, which 7.4.2.12.4 is a program
     * error for. */
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        fprintf(stderr, "[CPU] ACT 3E with a literal operand: 9.2's operand is "
                "128 bits and a literal cannot carry it -- an operand "
                "addressing error, nothing changed\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    /* "Virtual addressing mode is assumed throughout."  An operand that will
     * not translate is 9.2's "Operand addressing errors". */
    uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) return;                 /* the trap is taken; PC is claimed */

    uint32_t w[4];
    for (uint32_t i = 0; i < 4; i++) {
        uint32_t p = i ? pword(sys, phys, i, MEM_ACCESS_READ) : phys;
        if (p == ~0u) return;
        w[i] = mem_read32_phys(sys, p);
    }

    /* "The first two words of the operand are loaded to LSTB."  Both halves at
     * once, through the same decoder the image-store "Load PSTB" command uses,
     * so the field layout has one definition. */
    int vmid = (int)sys->current_vm_index;
    mem_stbr_load_one(sys, vmid, w[0], w[1], false);

    /* "Bits 0-13 of the fourth word contain the new value of SSN."  Bits 0-13 are the TOP fourteen
     * bits, as in LSTB0 (X'00040000' is a limit of 1) and in what CHOPFIX writes
     * (`INF_ACTSSN=STACKSEG<<18`), so the segment number is the word shifted down by 18. */
    uint32_t new_ssn = (w[3] >> 18) & 0x3FFF;
    sys->cpu->SSN = new_ssn;        /* the stack segment the activated process runs on */
    /* "generate the base address of segment (SSN+1) ... if the segment number
     * is in the range 0-8191, the new LSTB is used to translate it".  The base
     * is the segment's imaginary address, and the translation is the ordinary
     * one -- through the NEW LSTB, because it was loaded first. */
    uint32_t base = ((new_ssn + 1u) & 0x3FFF) << 18;

    uint32_t p[16];
    for (uint32_t i = 0; i < 16; i++) {
        uint32_t ph = mmu_translate_check(sys, base + 4u * i);
        if (ph == ~0u) return;
        p[i] = mem_read32_phys(sys, ph);
    }

    /* "unload the contents of words 0-15 of that segment ... to the appropriate
     * CPU registers" -- Figure 4 in register order, which is image store lines
     * 0-15's order. */
    sys->cpu->LNB    = p[0] & ~3u;     /* LNB and SF are word addresses: bits 30-31 are not held */
    sys->cpu->PSR    = p[1];
    sys->cpu->cc = (uint8_t)((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK);   /* the PSR was loaded whole: refresh the cached CC */
    sys->cpu->PC     = p[2];
    sys->cpu->SSR    = cpu_ssr_keep_pi_for(sys, p[3]);
    sys->cpu->SF     = p[4] & ~3u;
    sys->cpu->IT     = p[5];
    sys->cpu->IC     = p[6];
    sys->cpu->CTB    = p[7];
    sys->cpu->XNB    = p[8];
    sys->cpu->B      = p[9];
    sys->cpu->DR     = p[10];
    sys->cpu->DR_HI  = p[11];
    /* PSD 3.1.6 right-justifies ACC: its HIGH word is A2, its LOW word A3.  ACC
     * (our field) is the MORE significant word, so A2 -> ACC and A3 -> ACC_HI. */
    cpu_load_accumulator(sys, &p[12]);
    /* PC came out of the process state, not from the instruction's own length:
     * the retired PC is the activated process's, so the ordinary "PC += insn_len"
     * must not be applied on top of it. */
    sys->cpu->pc_written = true;
    (void)scu1_state;

    /* "If bit 31 of the first word of the operand is a 1, and if the EP
     * interrupt mask bit is not set in the new SSR, an Event Pending interrupt
     * occurs on resumption of the process."  The EP bit in SSR is "ignored and
     * is not cleared", so only the MASK is consulted. */
    /* PSD numbers bits from the most significant: "bit 31" is the LEAST significant bit (EMAS sets it with OR X'0000000100000000'). */
    if ((w[0] & 1u) && !(sys->cpu->SSR & SSR_IM_EP))
        cpu_raise_interrupt(sys, INT_PRIO_EVENT);

    sys->master_beats += 2;
}
/* IDLE 4E - Order Code Appendix 2: "suspend instruction sequencing until an
 * interrupt occurs".  The machine is not halted: it stops fetching
 * instructions, resumes as soon as anything is pending, and the next
 * instruction is the one after the IDLE.  That is different from HALT, which
 * stops the processor until something restarts it. */
static uint8_t cpu_priority_int_class(uint8_t priority);


/* IDLE resumes only when an interrupt that would be TAKEN is pending.  A pending
 * interrupt whose class is masked in SSR stays pending (see cpu_arbitrate_interrupts)
 * and does not end the wait: waking on it re-entered IDLE at once and spun. */
static bool cpu_has_unmasked_pending(const system_t *sys) {
    for (int p = 0; p < INT_PRIO_COUNT; p++) {
        if (!(sys->cpu->pending_interrupts & (1U << p))) continue;
        uint8_t cls = cpu_priority_int_class((uint8_t)p);
        if (cls == 0 || !(sys->cpu->SSR & SSR_IM_FOR_CLASS(cls))) return true;
    }
    return false;
}

static void op_idle(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    if (cpu_has_unmasked_pending(sys)) { sys->master_beats += 2; return; }
    sys->cpu->idle = true;
    sys->master_beats += 1;
}
/* OUT (3C) -- SFL.md 11.4: "Out | cause class 9 interrupt with OP,..,.. as
 * parameter".
 *
 * THE CLASS 9 INTERRUPT IS NOT RAISED.  cpu_raise_trap takes only a code, and a
 * class 9 interrupt carrying OP,.. as its parameter is a different mechanism
 * from a trap; inventing one would be the kind of guess this file has been
 * trying to remove.
 *
 * WHAT IT DOES INSTEAD.  The operand is emitted on stdout as
 * `[EMULATOR 0,0,0] <operand>`, the host-visible trace channel the CPU-confidence
 * harness reads (tests/cpu_confidence_runner.c).  This is an emulator reporting
 * convenience, NOT the architectural effect: no interrupt is raised and no
 * register changes.  Previously the handler only printed a diagnostic to stderr,
 * so the harness saw no results at all and could not run.
 *
 * The part that IS specified and enforced is the ring check: OUT is a kernel
 * instruction, so a user-ring OUT traps.  Both halves are pinned by
 * test_kernel_only_instructions_respect_the_ring() in tests/mmu_tlb_test.c. */
static void op_out(system_t *sys, uint8_t reg, uint32_t operand) {
    if (!require_kernel(sys, "OUT")) return;
    (void)reg;
    /* "Out: cause class 9 interrupt with OP,.. as parameter" (SFL.md 11.4).  The Director's system calls (`*OUT_n`: PON,
     * wait for the next message, ...) are served by the supervisor's OUTI handler through the IST entry for class 9; the
     * interrupted context's PC is the NEXT instruction, which is where the supervisor's ACT resumes it.  With no class-9
     * IST entry (the bare-metal confidence harness) the old behaviour is kept: report the operand on stdout. */
    if (cpu_ist_entry_present(sys, INT_CLASS_OUT)) {
        const uint32_t out_pc = sys->cpu->PC;
        sys->cpu->PC += cpu_current_insn_len(sys);
        if (cpu_take_interrupt_psd_53(sys, INT_CLASS_OUT, operand, out_pc)) {
            if (g_ist_flat_taken) g_ist_flat_taken = false; else sys->cpu->PSR |= PSR_PLI;
            sys->cpu->pc_written = true;
            g_trap_sf = sys->cpu->SF; g_trap_pc = sys->cpu->PC; g_trap_sf_valid = true;
            g_steered_depth_credit = true;
            sys->master_beats += 2;
            return;
        }
        sys->cpu->PC = out_pc;
    }
    printf("[EMULATOR 0,0,0] %u\n", operand);
    sys->master_beats += 2;
}
static void op_lct(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t v;
    if (!arith_operand(sys, operand, &v)) return;
    sys->cpu->CTB = v & ~3u;   /* bits 30-31 -- the two LEAST significant -- are ignored; CTB is a byte address */
    sys->master_beats += 2;
}
/* TEST (08) -- Order Code 11.5, ocp.pdf p186 sheet 11.5:
 *
 *     Description: The operand is fetched and used to set CC.  The ACC and OV
 *                   are unaltered.
 *     CC settings: 0 Operand = 0
 *                  1 Operand > 0
 *                  2 Operand < -1
 *                  3 Operand = -1
 *     Program errors: Operand addressing error.
 *     Note: If the operand is accessed indirectly via a vector descriptor size 6
 *           or 7 (64 or 128 bits) only the l.s. 32 bits are used.
 *
 * The four-way CC is what distinguishes it from a zero test: three of the four
 * codes are about the operand's SIGN and magnitude relative to -1, not about
 * equality with zero.  "Operand < -1" and "Operand = -1" are separate cases, so
 * -1 is not folded into "negative" -- a two-way sign test would set CC = 2 for
 * every negative operand and be wrong on exactly one value.
 *
 * The compare is SIGNED, which the notation "Operand < -1" settles: 0xFFFFFFFF
 * read as unsigned is large and read as signed is -1.  inct_tdec_set_cc() holds
 * the coding, because 11.2's INCT/TDEC use the identical four codes.
 *
 * The sheet's "illegal in AMLO" is an emulating-machine restriction with no
 * effect on a real 2900, and the size-6/7 note needs no code here because
 * arith_operand() already reads exactly 32 bits from the addressed word. */
static void op_test(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint32_t v;
    if (!arith_operand(sys, operand, &v)) return;
    inct_tdec_set_cc(sys, (int32_t)v);
    /* ACC and OV unaltered -- so no cpu_clear_ov here. */
    sys->master_beats += 2;
}
/* CLR (0C) and SET (0E) -- Order Code 11.6, ocp.pdf p186 sheet 11.6:
 *
 *     Description: ... clearing or setting store locations without affecting the
 *                   contents of the accumulator.  In effect, a pseudo 32 bit
 *                   accumulator is created, containing all-zeros if CLR or
 *                   all-ones if SET.  The contents of this ACC are stored in the
 *                   operand location ...
 *     CC : Unaltered.
 *     Program errors: Operand addressing errors; Literal operand; Size error.
 *
 * Both were missing the second of those: a store to the literal form wrote to
 * whatever the decode produced and reported nothing, which is the same defect
 * op_st, op_stuh, op_stb, op_stxn and op_stln had. */
static void op_clr(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; if (cpu_store_to_literal(sys, 0x0C)) { sys->master_beats += 4; return; }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u) mem_write32_xlated(sys, phys, 0);
    /* k" = 6 pushes the frame for every STORE, not just ST -- see the rule above
     * store_advance_frame_if_top_of_stack().  11.6's sheets do not repeat it. */
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 4;
}
static void op_set(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; if (cpu_store_to_literal(sys, 0x0E)) { sys->master_beats += 4; return; }
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys != ~0u) mem_write32_xlated(sys, phys, 0xFFFFFFFF);
    store_advance_frame_if_top_of_stack(sys, 1);
    sys->master_beats += 4;
}
static void op_diag(system_t *sys, uint8_t reg, uint32_t operand) {
    if (!require_kernel(sys, "DIAG")) return;
    (void)reg; (void)operand; sys->master_beats += 2;
}
/* ESEX (3A) -- Order Code 6.10, ocp.pdf p74 sheet 6.15, fig 31.
 *
 *   Operand length: Not applicable.  Literal must be specified.
 *   Description: The operand field is ignored.  Bits 0-30 of the word at the top of
 *     the stack overwrite PC; bit 31 is ignored.  SF is decremented by 1 word.
 *     The 'D' bit is set in PSR, and a jump is made to the instruction pointed at by
 *     PC.
 *
 * Three details, each of which a plausible implementation gets wrong:
 *
 *   - BIT 31 IS IGNORED, not sign-extended and not used.  PC takes bits 0-30 of the
 *     popped word and nothing else.
 *   - SF COUNTS WORDS, so "decremented by 1" is `SF -= 1`.  This bullet used to say
 *     SF was a byte address and that "1 word" meant `SF -= 4`, citing
 *     `store_advance_frame_if_top_of_stack()` -- which adds `words`, not `words * 4`,
 *     so it said the opposite.  Every other SF movement in the tree is a word count.
 *   - TOS IS NOT TOUCHED.  pg-040's effect list ends "All other registers are
 *     unchanged", and TOS is a register (REG_TOS 10).
 *   - `D` IS PSR BIT 12, not a separate flag.  vme.h has carried PSR_D since before
 *     this handler existed, and MPSR and ACT copy the whole PSR, so a second source
 *     of truth would be lost by a process switch.
 */
static void op_esex(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    /* A checked read: mem_read32_acr returned all-ones for a missing page without raising the interrupt. */
    uint32_t phys = mmu_translate_check(sys, sys->cpu->TOS);
    if (phys == ~0u) return;             /* no escape-exit flag, no jump */
    uint32_t w = mem_read32_phys(sys, phys);
    /* TOS was advanced by 4 here, with the note "the word is popped".  That is both
     * the wrong direction and the wrong unit, and the sheet says not to move it at
     * all: pg-040's effect list is "PC overwritten by value at TOS; PSR the D bit is
     * set; SF decremented by 1; ALL OTHER REGISTERS ARE UNCHANGED", and TOS is a
     * register (REG_TOS 10), not part of SF.  The pop is expressed by SF, which the
     * next line decrements by one WORD. */
    /* 6.10: "SF is decremented by 1 WORD".  SF COUNTS WORDS in this machine, and
     * this was the only place that assumed otherwise -- it subtracted 4.  Every other
     * SF movement in the tree is a word count: `+= 1` (7.2's "SF to be incremented by
     * 1 word"), `+= 2` for a 64-bit item, `+= acs` (5.8), `+= old_acs` (5.9),
     * `+= words` in store_advance_frame_if_top_of_stack, and 9.5's "decremented by
     * ceil(operand length / 32) WORDS" for the .T form.  SFL.md 10.6 says the same of
     * the whole register: it "expands and contracts in 32-bit steps".
     *
     * ORDER-CODE.md's write-up of this instruction said "SF is a byte address in this
     * tree, so 'decremented by 1 word' is SF -= 4 -- consistent with
     * store_advance_frame_if_top_of_stack(), which adds words * 4".  The helper adds
     * `words`; it was the only evidence offered, and it says the opposite. */
    sys->cpu->SF      = sys->cpu->SF - 4;                /* 6.10: "by 1 word" */
    sys->cpu->PSR    |= PSR_D;                          /* escape-exit flag, bit 12 */
    sys->cpu->PC      = w & 0x7FFFFFFFu;                /* bits 0-30; bit 31 ignored */
    sys->cpu->pc_written = true;
    (void)scu1_state;
    sys->master_beats += 2;
}
/* CALL (1E, primary) is the procedure call, and it is a JUMP for the purposes
 * of the operand form: RT JUMP plants it through the same path as JUNC, with
 *
 *     DP = LINK>>16<<2-CA        ! byte difference, imp8004.imp:9158
 *     DP = DP//2  %IF CODE=CALL  ! "CALL WORKS IN HALFWORDS!", imp8004.imp:9160
 *
 * so the operand is a signed count of HALF-WORDS from the word carrying it,
 * exactly as for JUNC -- not a byte address.  This handler used to assign
 * `PC = operand` unconditionally, so any CALL planted by a compiler jumped to
 * the raw displacement: a call to +6 half-words landed at address 6 and trapped
 * on an unaligned fetch. This was the same relative-form defect fixed for
 * op_j; CALL is a jump too and needed the same treatment.
 *
 * The link is pushed on the stack, below SP, and EXIT pops it.  That is the
 * pairing the handler has always used; the manual's CALL/EXIT row (SFL.md
 * 6.8/6.9) describes the same "descriptor of PC" then "jump to link". */
/* Defined beside cpu_insn_is32, below; declared here because the handlers that
 * need their own length come first. */
static uint32_t cpu_current_insn_len(const system_t *sys);

/* ---- CALL and EXIT build and consume the frame in store ---------------------------------------
 * CALL (Order Code 6.8) creates the LINK DESCRIPTOR in (LNB+1) and (LNB+2) of the frame the callee
 * has just made with RALN, not on a separate stack:
 *
 *     (LNB+2)  the byte address of the next instruction
 *     (LNB+1)  X'E1' (unbounded code, type 3 subtype 33) in bits 0-7, then the PSR fields it will
 *              restore: ACR (8-11), D (12), PRIV (13), OV (14), E (15), PM (16-23), bit 27 = 1,
 *              CC (28-29), ACS (30-31)
 *
 * and "if SF <= LNB + 2 the link descriptor is not stored and the instruction terminates with a
 * program error".  The PSR keeps those fields in the same bit positions, so the word is the PSR
 * with the type byte on top.  The operand then increments or overwrites PC as for a jump.
 *
 * EXIT (6.9) takes them back: the link must be of Code type; ACR may only rise, PRIV only fall;
 * the literal operand's bits choose which of PM, CC, ACS, D and OV come back too; E always does.
 * The stack is returned to its status quo -- LNB is transferred to SF, and the word now at SF (the
 * descriptor PRCL stacked) supplies the caller's LNB when its SSN is this stack's and its
 * displacement is below SF -- the PC is overwritten with the link address, and bit 31 of the
 * stacked descriptor (the PRCL alignment flag, the LOW bit) collapses the stack by the word PRCL
 * added. */
static void cpu_call_program_error(system_t *sys, const char *what) {
    fprintf(stderr, "[CPU] %s -- program error\n", what);
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
}

/* System Call (PSD 2.5.1 5.3.15 and figure 5).  CALL through a type 3 subtype 35 descriptor (X'E3'<<24 | i, j) enters
 * entry j of System Call Table i: IST class 8 words 6,7 describe the SCT index, whose entry i describes table i; each
 * 4-word table entry holds (hardware flag, access key K, count), (minimum stacked words P, new PSR) and a descriptor
 * of the procedure.  The link has the same form as for an ordinary call, so EXIT returns.  Returns false when the
 * instruction ended without calling (a fault taken, to be restarted). */
static uint32_t cpu_ist_entry_phys(const system_t *sys, uint8_t int_class);
static bool cpu_system_call(system_t *sys, uint32_t desc0, uint32_t j, uint32_t p1, uint32_t p2,
                            uint32_t link_w1, uint32_t link)
{
    const uint32_t i = desc0 & 0x00FFFFFFu;
    const uint32_t ist = cpu_ist_entry_phys(sys, INT_CLASS_SYSTEM_CALL);
    if (ist == ~0u) { cpu_call_program_error(sys, "system call with no IST entry for class 8"); return false; }
    const uint32_t s0 = mem_read32_phys(sys, ist + 24u), a = mem_read32_phys(sys, ist + 28u);
    const char *why = NULL;
    uint32_t t0 = 0, b = 0, e[4] = {0, 0, 0, 0}, e0_phys = ~0u;
    if ((s0 >> 24) != 0x30u || i >= DESC_BOUND(s0)) why = "bad SCT index";
    if (!why) {                              /* the tables are read by the hardware, whatever the caller's ACR */
        uint32_t q0 = mmu_translate_access(sys, a + 8u * i, 0, MEM_ACCESS_READ);
        if (q0 == ~0u) return false;
        uint32_t q1 = mmu_translate_access(sys, a + 8u * i + 4u, 0, MEM_ACCESS_READ);
        if (q1 == ~0u) return false;
        t0 = mem_read32_phys(sys, q0); b = mem_read32_phys(sys, q1);
        if ((t0 >> 24) != 0x38u || j >= DESC_BOUND(t0)) why = "bad table or entry number";
    }
    if (!why) {
        for (uint32_t k = 0; k < 4; k++) {
            uint32_t q = mmu_translate_access(sys, b + 16u * j + 4u * k, 0, k ? MEM_ACCESS_READ : MEM_ACCESS_WRITE);
            if (q == ~0u) return false;
            if (k == 0) e0_phys = q;
            e[k] = mem_read32_phys(sys, q);
        }
        /* K is the MAXIMUM ACR of a permitted caller (5.3.15).  Figure 5 step 8 reads "current ACR is not less than
         * K", which contradicts it and would refuse every user ring; 5.3.15 is followed. */
        if (!(e[0] & 0x80000000u) || (uint32_t)cpu_get_acr(sys) > ((e[0] >> 20) & 0xFu)) why = "access key";
        else if (((sys->cpu->SF - sys->cpu->LNB) >> 2) < (e[1] >> 24)) why = "too few stacked parameters";
    }
    uint32_t target = 0;
    if (!why) {
        const uint32_t type = e[2] >> 30, c = e[3];
        const uint32_t at = (type == 2u || (type == 0u && ((e[2] >> 27) & 7u) == 6u)) ? c + 4u : c;
        if (type == 3u) target = c;
        else {
            uint32_t q = mmu_translate_access(sys, at, 0, MEM_ACCESS_READ);
            if (q == ~0u) return false;
            target = mem_read32_phys(sys, q);
        }
    }
    mem_write32_xlated(sys, p1, link_w1);
    mem_write32_xlated(sys, p2, link);
    uint32_t newpsr;
    if (why) {                               /* step 16: the exception routine named by the IST entry */
        fprintf(stderr, "[CPU] system call %u,%u refused: %s\n", i, j, why);
        sys->cpu->DR = desc0; sys->cpu->DR_HI = j;
        newpsr = mem_read32_phys(sys, ist + 4u);
        target = mem_read32_phys(sys, ist + 8u);
    } else {
        mem_write32_xlated(sys, e0_phys, (e[0] & 0xFFF00000u) | ((e[0] + 1u) & 0x000FFFFFu));
        newpsr = e[1];
        sys->cpu->DR = e[2]; sys->cpu->DR_HI = e[3];
    }
    sys->cpu->PSR = (sys->cpu->PSR & ~0x00FFFFFCu) | (newpsr & 0x00FFFFFCu);
    sys->cpu->cc = (uint8_t)((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK);
    sys->cpu->PC = target;
    sys->cpu->pc_written = true;
    sys->master_beats += 4;
    return true;
}

/* The hardware half of a CALL through a Unit Table entry.  RALN_8 has put LNB at the frame PRCL started, so:
 *     LNB+0   PRCL's stack descriptor (old LNB; bit 0 set if PRCL aligned SF first)
 *     LNB+4..LNB+16   the link words and the reserve PRCL_4 made (a real CALL would write the link at +4/+8)
 *     LNB+20  activate word          LNB+24 the TCB descriptor (X'2800000E') LNB+28 the TCB's virtual address
 * Nothing is entered: the frame is popped, as EXIT would, ACC gets 0 (accepted) or an error code, and execution goes on
 * at the next instruction. */
static void cpu_unit_call(system_t *sys, uint32_t ut_va)
{
    const uint32_t f = sys->cpu->LNB;
    uint32_t w[8];
    for (int i = 0; i < 8; i++) {
        uint32_t p = mmu_translate_check(sys, f + 4u * (uint32_t)i);
        if (p == ~0u) return;                                  /* the interrupt is taken and the CALL restarted */
        w[i] = mem_read32_phys(sys, p);
    }
    uint32_t result = 0;
    if ((w[6] >> 24) != 0x28u) {                               /* not the TCB descriptor EMAS pushes */
        fprintf(stderr, "[DCU2] unit call: no TCB descriptor at LNB+24 (%08X %08X)\n", w[6], w[7]);
        result = 1;
    } else if (!scu1_unit_call(sys, ut_va, w[5], w[7], &result)) {
        return;
    }
    sys->cpu->SF = f - ((w[0] & 1u) ? 4u : 0u);                /* pop the frame ... */
    sys->cpu->LNB = (f & 0xFFFC0000u) | (w[0] & 0x3FFFCu);     /* ... and the caller's LNB */
    sys->cpu->TOS = sys->cpu->SF - 4u;
    sys->cpu->ACC = result;
    sys->cpu->ACC_HI = 0;                                      /* a 32-bit result: the TCB descriptor's halves must not linger */
    sys->cpu->PSR = (sys->cpu->PSR & ~(PSR_ACS_MASK << PSR_ACS_SHIFT)) | (1u << PSR_ACS_SHIFT);
    sys->master_beats += 8;
}

static void op_call(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* PC + insn_len, not a constant +4: 6.8 stacks the UPDATED PC, and a 16-bit CALL is two bytes. */
    uint32_t link = sys->cpu->PC + cpu_current_insn_len(sys);
    if ((sys->cpu->SF & 0x3FFFFu) <= (sys->cpu->LNB & 0x3FFFFu) + 8u) {
        cpu_call_program_error(sys, "CALL with SF <= LNB + 2: the link descriptor has nowhere to go (6.8)");
        return;
    }
    uint32_t w1 = 0xE1000000u | (sys->cpu->PSR & 0x00FFFF0Fu) | 0x10u;
    uint32_t p1 = mmu_translate_write(sys, sys->cpu->LNB + 4u);
    if (p1 == ~0u) return;
    uint32_t p2 = mmu_translate_write(sys, sys->cpu->LNB + 8u);
    if (p2 == ~0u) return;
    uint32_t target;
    /* The operand names the target procedure's DESCRIPTOR (Order Code CALL: "a copy of the access
     * descriptor to the target procedure is placed in DR", and "PC is set to the first instruction
     * in the code of the target procedure").  Where the descriptor is a code descriptor (type 3,
     * e.g. X'E1000000'), DR takes it and PC takes its code address.  Before this, PC was the
     * DESCRIPTOR's own address, so a CALL through a routine-reference slot -- whose descriptor
     * resolves to the definer's GLA entry -- entered data. */
    bool call_code_desc = false, call_indirect = false;
    uint32_t callee_w0 = 0, callee_w1 = 0, callee_addr = 0;
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED)
        target = sys->cpu->PC + jump_rel_bytes(sys);
    else {
        uint32_t desc_at = insn_operand_addr(sys, operand);
        /* Indirect form: the decoder has left the descriptor from store in DR and would now follow its address.  A
         * System Call descriptor is the target itself (its second word is the entry number j, not an address). */
        const bool via_desc = sys->cpu->insn_form == ADDR_B_INDIRECT ||        /* `CALL (DR)` */
                              sys->cpu->insn_form == ADDR_CTB_INDIRECT || sys->cpu->insn_form == ADDR_CTB_INDIRECT_B ||
                              sys->cpu->insn_form == ADDR_LNB_INDIRECT || sys->cpu->insn_form == ADDR_LNB_INDIRECT_B ||
                              sys->cpu->insn_form == ADDR_XNB_INDIRECT || sys->cpu->insn_form == ADDR_XNB_INDIRECT_B ||
                              sys->cpu->insn_form == ADDR_ILN;
        if (via_desc && (sys->cpu->DR >> 24) == 0xE3u) {
            cpu_system_call(sys, sys->cpu->DR, sys->cpu->DR_HI, p1, p2, w1, link);
            return;
        }
        uint32_t q0 = mmu_translate_check(sys, desc_at);
        uint32_t q1 = (q0 == ~0u) ? ~0u : mmu_translate_check(sys, desc_at + 4u);
        if (q0 == ~0u || q1 == ~0u) return;      /* the descriptor is not in store: the interrupt is taken, and the CALL is restarted */
        if (q0 != ~0u && q1 != ~0u) {
            callee_w0 = mem_read32_phys(sys, q0);
            callee_w1 = mem_read32_phys(sys, q1);
            call_code_desc = (callee_w0 >> 30) == 3u;     /* type 3: code (E0/E1 ...) */
        }
        /* S series: a CALL through a Unit Table entry (descriptor X'E7000000') is the DCU2 stream activation, done by the
         * hardware: EMAS's FIRE IO / FIRE DCU2 do PRCL_4, push the activate word and the TCB descriptor, LD the entry's
         * descriptor, RALN_8, CALL (DR), then ST the result. */
        if (via_desc && (callee_w0 >> 24) == 0xE7u && cpu_is_scu1(sys)) {
            cpu_unit_call(sys, desc_at);
            return;
        }
        callee_addr = desc_at;
        /* `CALL (DR)` is indirect too: the subsystem's ENTER does LD of a command's descriptor-descriptor and
         * CALL (DR), and the command's entry sequence finds its GLA from the address left in DR. */
        call_indirect = (sys->cpu->insn_form == ADDR_B_INDIRECT ||
                         sys->cpu->insn_form == ADDR_CTB_INDIRECT || sys->cpu->insn_form == ADDR_CTB_INDIRECT_B ||
                         sys->cpu->insn_form == ADDR_LNB_INDIRECT || sys->cpu->insn_form == ADDR_LNB_INDIRECT_B ||
                         sys->cpu->insn_form == ADDR_XNB_INDIRECT || sys->cpu->insn_form == ADDR_XNB_INDIRECT_B ||
                         sys->cpu->insn_form == ADDR_ILN);
        target = call_code_desc ? callee_w1 : desc_at;
    }
    if ((callee_w0 >> 24) == 0xE3u) {            /* type 3 subtype 35: callee_w0 is 0 for a PC-relative CALL */
        cpu_system_call(sys, callee_w0, callee_w1, p1, p2, w1, link);
        return;
    }
    mem_write32_xlated(sys, p1, w1);
    mem_write32_xlated(sys, p2, link);
    /* Order Code CALL (pg-013): "A copy of the access descriptor to the target procedure is placed
     * in DR".  A PC-relative CALL names no descriptor, so the target is in the current
     * environment and its access descriptor addresses the current PLT, whose base CTB holds.
     * imp8004 relies on this: it plants no DR reload before an internal call, yet the callee's
     * RDISPLAY saves DR at LNB+12 and LCTs its CTB from it (and the MV before the call has used
     * DR as the destination descriptor). */
    if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED)
        sys->cpu->DR_HI = sys->cpu->CTB;
    else if (call_code_desc) {
        /* DR gets the target's ACCESS descriptor.  For an indirect operand that is the descriptor
         * held in store (type 2, X'B1000000', whose address names the definer's GLA block -- the
         * PLT the callee's CTB is taken from, RDISPLAY/LCT); its address is `callee_addr`.  The
         * code entry is the code descriptor found at that address, so PC took its address word. */
        if (call_indirect) {
            sys->cpu->DR    = 0xB1000000u;
            sys->cpu->DR_HI = callee_addr;
        } else {
            sys->cpu->DR    = callee_w0;
            sys->cpu->DR_HI = callee_w1;
        }
    }
    sys->cpu->PC = target;
    sys->master_beats += 4;
    sys->cpu->pc_written = true;
    (void)scu1_state;
}
static void op_exit(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    if ((sys->cpu->SF & 0x3FFFFu) <= (sys->cpu->LNB & 0x3FFFFu) + 8u) {
        cpu_call_program_error(sys, "EXIT with SF <= LNB + 2: there is no link descriptor (6.9)");
        return;
    }
    /* Word 0 is read last but can lie on a different page from words 1 and 2: check it before changing anything,
     * so a fault leaves the EXIT restartable. */
    if (mmu_translate_check(sys, sys->cpu->LNB) == ~0u) return;
    uint32_t p1 = mmu_translate_check(sys, sys->cpu->LNB + 4u);
    if (p1 == ~0u) return;
    uint32_t p2 = mmu_translate_check(sys, sys->cpu->LNB + 8u);
    if (p2 == ~0u) return;
    uint32_t w1 = mem_read32_phys(sys, p1);
    uint32_t w2 = mem_read32_phys(sys, p2);
    uint32_t type = w1 >> 24;
    /* A system call link (PSD 2.5.1 figure 2 step 4): the link goes to DR and the software system call routine takes
     * over (figure 5 step 16).  This is the inward return from an outward call -- com40s SYSTEMCALL builds the link and
     * undoes the call itself, so LNB and SF are left as they are. */
    if (type == 0xE3u) {
        const uint32_t ist = cpu_ist_entry_phys(sys, INT_CLASS_SYSTEM_CALL);
        if (ist == ~0u) { cpu_call_program_error(sys, "EXIT through a system call link with no IST entry for class 8"); return; }
        sys->cpu->DR = w1;
        sys->cpu->DR_HI = w2;
        sys->cpu->PSR = (sys->cpu->PSR & ~0x00FFFFFCu) | (mem_read32_phys(sys, ist + 4u) & 0x00FFFFFCu);
        sys->cpu->cc = (uint8_t)((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK);
        sys->cpu->PC = mem_read32_phys(sys, ist + 8u);
        sys->cpu->pc_written = true;
        sys->master_beats += 4;
        return;
    }
    if (type != 0xE1u && type != 0xE0u) {
        fprintf(stderr, "[CPU] EXIT link at LNB=%08X: w1=%08X w2=%08X PC=%08X\n", sys->cpu->LNB, w1, w2, sys->cpu->PC);
        cpu_call_program_error(sys, "EXIT: the link descriptor is not of Code type (system call and escape "
                                    "links are not modelled)");
        return;
    }
    uint32_t new_acr = (w1 >> PSR_ACR_SHIFT) & PSR_ACR_MASK;
    if (new_acr < cpu_get_acr(sys)) {
        cpu_call_program_error(sys, "EXIT: the link's ACR is below the current ACR (6.9)");
        return;
    }
    uint32_t new_priv = (w1 >> PSR_PRIV_SHIFT) & 1u;
    if (new_priv > ((sys->cpu->PSR >> PSR_PRIV_SHIFT) & 1u)) {
        cpu_call_program_error(sys, "EXIT: the link would raise PRIV (6.9)");
        return;
    }
    /* The operand is a 7-bit literal: bit 25 = 1<<6 selects PM, 26 CC, 27 ACS, 28 D, 29 OV. */
    uint32_t opn = sys->cpu->insn_n;
    uint32_t psr = sys->cpu->PSR;
    psr = (psr & ~(PSR_ACR_MASK << PSR_ACR_SHIFT)) | (new_acr << PSR_ACR_SHIFT);
    psr = (psr & ~PSR_PRIV) | (new_priv << PSR_PRIV_SHIFT);
    psr = (psr & ~PSR_EMULATE) | (w1 & PSR_EMULATE);                       /* E always */
    if (opn & 0x40u) psr = (psr & ~(PSR_PM_MASK << PSR_PM_SHIFT)) | (w1 & (PSR_PM_MASK << PSR_PM_SHIFT));
    if (opn & 0x20u) psr = (psr & ~(PSR_CC_MASK << PSR_CC_SHIFT)) | (w1 & (PSR_CC_MASK << PSR_CC_SHIFT));
    if (opn & 0x10u) {
        uint32_t acs = w1 & PSR_ACS_MASK;
        if (acs == 1u) { cpu_call_program_error(sys, "EXIT: the link would set ACS = 1 (6.9)"); return; }
        psr = (psr & ~PSR_ACS_MASK) | acs;
    }
    if (opn & 0x08u) psr = (psr & ~PSR_D)  | (w1 & PSR_D);
    if (opn & 0x04u) psr = (psr & ~PSR_OV) | (w1 & PSR_OV);
    sys->cpu->PSR = psr;
    sys->cpu->cc = (uint8_t)((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK);   /* the PSR was loaded whole: refresh the cached CC */
    /* The stack back to its status quo. */
    uint32_t newsf = sys->cpu->LNB;
    sys->cpu->SF = newsf;
    uint32_t dphys = mmu_translate_check(sys, newsf);
    if (dphys != ~0u) {
        uint32_t d = mem_read32_phys(sys, dphys);
        if (((d >> 18) & 0x3FFFu) == (sys->cpu->SSN & CPU_SSN_FIELD_MASK) &&
            (d & 0x3FFFCu) < (newsf & 0x3FFFFu)) {
            sys->cpu->LNB = (sys->cpu->LNB >= 0x40000u) ? (d & ~3u) : (d & 0x3FFFCu);
        }
        if (d & 1u) sys->cpu->SF -= 4;                                      /* collapse */
    }
    sys->cpu->PC = w2;
    sys->cpu->pc_written = true;
    sys->master_beats += 2;
    (void)scu1_state;
}
/* A jump's operand is a byte address which overwrites PC -- EXCEPT when the
 * operand is a literal, in which case it is a signed number of half-words
 * ADDED to PC (PSD 2.5.1 6.3.2 note (vi); Order Code 1.14 note (vi) says the
 * same).  Literal-form jumps use the relative displacement, and the
 * displacement it plants is relative to the word that carries it, so this
 * can make the difference between a working program and a jump into the
 * weeds: setting PC = N executes the displacement itself as an instruction.
 * The other operand forms genuinely do carry an absolute code address (a
 * descriptor in store, (PC+N) as a byte address), so they overwrite PC. */
static void op_j(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    if (sys->cpu->insn_form == ADDR_TOS) {
        uint32_t phys = mmu_translate_check(sys, sys->cpu->TOS);
        if (phys != ~0u)
            sys->cpu->PC = mem_read32_phys(sys, phys);
        sys->cpu->SF -= 4;   /* J.T pops the frame */
    } else if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        sys->cpu->PC = sys->cpu->PC + jump_rel_bytes(sys);
    else
        sys->cpu->PC = insn_operand_addr(sys, operand);
    sys->cpu->pc_written = true;
    (void)scu1_state;
}
/* DEBJ (24) -- SFL.md 6.5: "Decrement B & jump if non-zero", effect
 * "B' = B-1, jump if B' != 0".  Three defects lived in this one line.
 *
 *   1. The condition was `(int32_t)B >= 0`.  The manual branches on B' being
 *      NON-ZERO, which is a different predicate: for B' = -1 (0xFFFFFFFF) the
 *      manual jumps and a signed `>= 0` test does not, so the last iteration of
 *      a countdown is skipped.
 *   2. `pc_written` was set UNCONDITIONALLY, including on the not-taken path
 *      where PC was never touched.  The dispatcher's contract is
 *      `if (!pc_written) PC += insn_len` (cpu.c:2465, :2486, :2530), so
 *      suppressing the advance without writing PC re-executes this same DEBJ
 *      forever: measured, a two-word program run for 12 steps left PC at 0x0
 *      with B at 0xFFFFFFF4, i.e. twelve re-executions and no fall-through.
 *      op_jcc/op_jat/op_jaf already return before setting the flag; this one
 *      has to as well.
 *   3. The target was the raw 16-bit `operand` assigned to a 32-bit PC.  The
 *      oracle plants a RELATIVE half-word count from the instruction itself --
 *      PSF1(DEBJ,0,(DEBTO-CA)//2) at imp8004.imp:5618, recorded at SFL.md:6517
 *      -- so a literal is a displacement added to PC in the same units as every
 *      other jump, not an absolute address. */
static void op_debj(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    sys->cpu->B--;
    sys->master_beats += 4;
    /* B' == 0 is the only not-taken case: fall through, and do NOT claim PC. */
    if (sys->cpu->B == 0) return;
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        sys->cpu->PC = sys->cpu->PC + jump_rel_bytes(sys);
    else
        sys->cpu->PC = insn_operand_addr(sys, operand);
    sys->cpu->pc_written = true;
    (void)scu1_state;
}
/* JCC / JAT / JAF.  The 4-bit mask selects which settings of the 2-bit CC cause
 * a jump, and the manual is explicit that the selection is stored reversed:
 * "if the bits of the mask are m3 m2 m1 m0 then transfer of control will occur
 * if mi is set to one and CC = i.  Thus if bit 0 of the mask is set (X'8') the
 * jump will occur if CC = 0" -- so mask bit i is at field bit 3-i, and the test
 * is `mask & (0x8 >> cc)`.  The manual's worked example, "a mask of X'C'
 * (binary 1100) will cause a jump if CC is 0 or 1", is the check on that.
 *
 * imp8004.imp performs the same reversal in REVERSE (XOR X'F' over the 4-bit
 * field) when it wants to branch on the false case.  The three functions differ
 * only in which end of the field they use, so all three share one test. */
static inline bool jcc_selected(uint32_t mask, uint8_t cc) {
    return (mask & (0x8u >> (cc & 3))) != 0;
}

/* JAT / JAF test a *register state*, not CC.  The manual (Chapter 15, "jump on
 * arithmetic true" / "... false") gives one table for both: the 4-bit mask names
 * a test on ACC, B, DR or OV, JAT branches when that test is TRUE and JAF when
 * it is FALSE.  "If the test succeeds (that is, the condition is true) control
 * is transferred"; JAF is the same table, "if the test fails ... control is
 * transferred".  That is what makes the complements expressible -- JAT 4 is
 * "ACC = 0" and JAF 4 is "ACC != 0".
 *
 *   0 ACC=0  1 ACC>0  2 ACC<0   3 --            (floating-point mode)
 *   4 ACC=0  5 ACC>0  6 ACC<0   7 --            (fixed-point mode)
 *   8 ACC=0  9 ACC>0  A ACC<0   B DR length(bits 8-31) = 0
 *   C B=0    D B>0    E B<0     F OV set
 *
 * The three ACC groups are the same three predicates on the same accumulator,
 * differing only in the arithmetic mode, so they share one test here; the
 * distinction is noted in SFL.md 18.1f as not yet modelled. */
static bool jat_test(system_t *sys, uint32_t mask)
{
    int32_t acc = (int32_t)(uint32_t)sys->cpu->ACC;
    /* The test is on the whole accumulator, whatever its size.  `%IF LONGINT#0` is `LSD x; JAT 0`: the
     * 64-bit value is ACC (most significant word) and ACC_HI, and a long that is non-zero only in its
     * low word was seen as zero (LOAD SUP's `%IF PAGIT#0` with PAGIT=4 skipped its page-table fill). */
    const uint8_t acs = cpu_get_acs(sys);
    const bool all_zero = sys->cpu->ACC == 0 && (acs < 2 || sys->cpu->ACC_HI == 0) &&
                          (acs < 3 || (sys->cpu->ACC_Q2 == 0 && sys->cpu->ACC_Q3 == 0));
    switch (mask & 0xF) {
        case 0x0: case 0x4: case 0x8: return all_zero;           /* ACC = 0 */
        case 0x1: case 0x5: case 0x9: return acc >= 0 && !all_zero;  /* ACC > 0 */
        case 0x2: case 0x6: case 0xA: return acc < 0;           /* ACC < 0 */
        case 0x3: case 0x7:          return false;              /* Undefined */
        case 0xB: return DESC_BOUND(sys->cpu->DR) == 0;            /* DR length */
        case 0xC: return sys->cpu->B == 0;                        /* B = 0 */
        case 0xD: return (int32_t)sys->cpu->B > 0;                /* B > 0 */
        case 0xE: return (int32_t)sys->cpu->B < 0;                /* B < 0 */
        case 0xF: return (sys->cpu->PSR & PSR_OV) != 0;           /* OV set */
        default:  return false;
    }
}

static void op_jcc(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    /* The mask sits in bits 21-24, where the addressing fields of a primary
     * live, so cpu_decode_operand has no valid form to read for a tertiary
     * word and insn_form is not usable.  insn_kdouble, latched from the word
     * in cpu_step, tells the two cases apart: k" = 0 is the relative form, N
     * a signed half-word count added to PC (PSD 6.3.2 note (vi)); any other
     * k" carries an absolute code address, which overwrites PC. */
    if (!jcc_selected(sys->cpu->insn_mask, sys->cpu->cc)) return;
    if (sys->cpu->insn_kdouble == 0)
        sys->cpu->PC = sys->cpu->PC + jump_rel_bytes(sys);
    else
        sys->cpu->PC = sys->cpu->insn_n;
    sys->cpu->pc_written = true;
    (void)scu1_state;
}
static void op_jat(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    if (!jat_test(sys, sys->cpu->insn_mask)) return;
    if (sys->cpu->insn_kdouble == 0) sys->cpu->PC = sys->cpu->PC + jump_rel_bytes(sys);
    else sys->cpu->PC = sys->cpu->insn_n;
    sys->cpu->pc_written = true;
    (void)scu1_state;
}
static void op_jaf(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;
    if (jat_test(sys, sys->cpu->insn_mask)) return;
    if (sys->cpu->insn_kdouble == 0) sys->cpu->PC = sys->cpu->PC + jump_rel_bytes(sys);
    else sys->cpu->PC = sys->cpu->insn_n;
    sys->cpu->pc_written = true;
    (void)scu1_state;
}
/* JLK (1C) -- SFL.md 11.4: "JLK | 1C | P | 6.2 | Jump & link | TOS' = PC,
 * PC' = PC + LIT or OP,..".
 *
 * The displacement was computed as `PC = operand`, i.e. the raw N was assigned
 * to PC as though it were an absolute address.  That is wrong under every
 * reading of the field, and badly so:
 *
 *   - N is a DISPLACEMENT, not an address.  SFL.md 548, for the general LIT
 *     form that this instruction's own spec row invokes: "N is a signed
 *     integer, a number of half-words, added to PC".  SFL.md 405, 414 and 739
 *     say the same.  So the target is PC + 2*N and never the bare N.
 *   - N is counted in HALF-WORDS and PC counts bytes, so the multiply by 2 is
 *     a unit conversion, not an encoding choice.  This is what jump_rel_bytes()
 *     is for, and what its own comment says.
 *   - PC must be a valid halfword-aligned code address (SFL.md 777: "This
 *     register points to the start of the current instruction and is halfword
 *     aligned").  Assigning a small literal put PC somewhere meaningless.
 *
 * The oracle plants JLK only in the literal form, and both of its sites are
 * displacements rather than addresses:
 *
 *     PSF1(JLK,0,1)                              imp8004.imp:2236
 *     PSF1(JLK,0,(PLABS(2)+EXTRA-CA)//2)         imp8004.imp:2376
 *
 * the second explicitly relative to the instruction's own address CA and halved,
 * which is precisely jump_rel_bytes().  This is a relative jump, so a JLK
 * reached PC = 1 when its operand was incorrectly treated as an absolute address.
 *
 * The TOS' = PC half is left exactly as the manual writes it.  It is worth
 * recording that the manual and the code's sibling disagree: this writes the
 * JLK's own address, while op_call (one line above, same family, same effect
 * table shape) pushes PC + 4, and SFL.md 7906 describes a return as "a
 * convention between a call and a return" -- `J TOS` returning to TOS.  With
 * TOS = the JLK's own address, `J TOS` returns INTO the JLK.  So one of the two
 * is wrong, and picking between "PC" and "PC + 4" needs the Order Code's §6.2
 * text rather than inference from a one-line spec row. Changing it on a guess
 * would replace a documented value with an undocumented one; leaving it is at
 * least honest. */
static void op_jlk(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* Order Code 6.2, "Jump and Link (JLK) #1C" (ocp.pdf p63, sheet 6.3):
     *
     *     The updated contents of PC are stacked as a 32 bit byte address
     *     (i.e. with a zero bit concatenated); SF IS INCREMENTED BY 1.  The
     *     operand increments or overwrites PC causing a jump to occur.  ...
     *     CC : Unaltered.
     *
     * TWO things were missing, and the first is the question this handler's own
     * comment used to record as undecidable.
     *
     * 1. TOS HELD THE JLK'S OWN ADDRESS, NOT THE LINK.  That comment read: "this
     *    writes the JLK's own address, while op_call (one line above, same
     *    family, same effect table shape) pushes PC + 4, and SFL.md 7906
     *    describes a return as 'a convention between a call and a return' --
     *    `J TOS` returning to TOS.  With TOS = the JLK's own address, `J TOS`
     *    returns INTO the JLK.  So one of the two is wrong, and picking between
     *    'PC' and 'PC + 4' needs the Order Code's §6.2 text rather than
     *    inference from a one-line spec row."
     *
     *    6.2 supplies it.  "The UPDATED contents of PC are stacked" -- updated
     *    meaning after the instruction's own advance, since the next sentence is
     *    the operand's jump.  So the link is the RETURN address, and op_call's
     *    PC + 4 was right all along.  The sheet's own gloss confirms the
     *    reading: "The address of the jump is stored at TOS and provides the
     *    link back to the original program ... the link is removed from TOS and
     *    overwrites PC."  `J TOS` now lands after the JLK instead of inside it.
     *
     * 2. SF NEVER MOVED.  It is a stack instruction and it was building no
     *    frame -- the same defect op_sl, op_slb, op_slsd and op_slss all had.
     *
     * NOT RESOLVED: "as a 32 bit byte address (i.e. with a zero bit
     * concatenated)".  Elsewhere in the manual a word address becomes a byte
     * address with TWO zero bits appended (§4.7 STSF, and op_lln's ssn_field /
     * lnb_field split assume bits 0-1 are zero), so "a zero bit" is either
     *    loose wording or a halfword convention.  op_call pushes raw PC + insn_len
     *    and the return path reads TOS straight back into PC, so appending
     *    anything here would break the pair; TOS is therefore stored as the plain
     *    word address, the same as its sibling.  Flagged rather than guessed at.
     *
     * 3. THE LINK WAS PC + 4, A CONSTANT.  Same defect as op_call, and the
     *    comment above reasoned its way to "op_call's PC + 4 was right all
     *    along" by treating 4 as the length rather than as 32-bit-only.  A JLK is
     *    one of the functions the oracle plants in the 16-bit form when the
     *    displacement fits, and the manual itself lists 16-bit forms, so the
     *    link has to be the instruction's own length. */
    uint32_t link = sys->cpu->PC + cpu_current_insn_len(sys);  /* return address */
    /* 6.2: the link is stacked -- written at SF, which then rises by one word.  If the operand
     * was the top-of-stack item cpu_step has already popped it, so the link takes its place:
     * "the updated PC and the operand are effectively swapped". */
    /* A top-of-stack operand is the CONTENTS of the item (the jump goes where the item says), and
     * it has to be read before the link overwrites its slot. */
    uint32_t tos_target = 0;
    if (sys->cpu->insn_form == ADDR_TOS) {
        uint32_t tphys = mmu_translate_check(sys, sys->cpu->insn_addr);
        if (tphys == ~0u) return;
        tos_target = mem_read32_phys(sys, tphys);
    }
    cpu_stack_put(sys, 0, link);
    /* The push faulted: the handler owns PC and SF now.  Jumping here added JLK's displacement to the handler's
     * entry address (EMAS2's local controller was entered 0x6A2 bytes past VSERRI). */
    if (g_trap_seq != g_insn_trap_seq0) return;
    sys->cpu->SF += 4;
    if (sys->cpu->insn_form == ADDR_TOS)
        sys->cpu->PC = tos_target;
    else if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED)
        sys->cpu->PC = sys->cpu->PC + jump_rel_bytes(sys);
    else
        sys->cpu->PC = insn_operand_addr(sys, operand);
    /* CC unaltered: 6.2 says so, and nothing here writes it. */
    sys->master_beats += 2;
    sys->cpu->pc_written = true;
    (void)scu1_state;
}
/* Leave the nested-trap region: one frame has been popped.
 *
 * trap_depth was monotonic -- cpu_raise_trap incremented it and nothing ever
 * decremented it -- so CPU_MAX_TRAP_DEPTH counted program traps in the entire
 * life of the machine rather than traps NESTED at one time.  Eight sequential,
 * individually handled program errors (eight illegal opcodes, eight stores to a
 * literal, eight failed link reads) halted the processor permanently, because
 * nothing resets `halted` either.
 *
 * The counter exists to bound RECURSION: "taking a trap faults the fetch of the
 * handler, which takes another trap".  That is a claim about depth, so it is
 * decremented where a frame stops existing, which is the one instruction that
 * returns from a trap.  Guarded so that a return whose frame the kernel stack had
 * no room for cannot UNDER-count a live nesting and let the machine recurse past
 * the bound. */
static void cpu_pop_trap_frame(system_t *sys)
{
    if (sys->cpu->trap_depth > 0) sys->cpu->trap_depth--;
}

static void op_iret(system_t *sys, uint8_t reg, uint32_t operand) {
    if (!require_kernel(sys, "IRET")) return;
    (void)reg; (void)operand;
    /* The frame is the top of the system stack: cpu_push_trap_frame() popped
     * the pointer before writing, so push and pop are exact inverses. */
    uint32_t sp = sys->cpu->system_stack_ptr;
    if (sp + TRAP_FRAME_SIZE > SYSTEM_STACK_TOP) {
        printf("[OCP] IRET with no trap frame on the kernel stack (SP 0x%08X)\n", sp);
        return;
    }
    uint32_t sp_phys = mmu_translate_check(sys, sp);
    if (sp_phys == ~0u) return;

    /* The frame is LEVEL 0 state and is read at level 0.
     *
     * It used to be read at the caller's ring, on the reasoning that "a return must
     * be able to restore the address space the faulting instruction was using".  But
     * the caller's ring is RESTORED INTO the machine afterwards -- it is a value in
     * the frame, not a permission for reading it.  The frame lives in the Level 0
     * stack, whose segment now carries kernel-only keys, so reading it at the
     * caller's ring fails for every trap from a user ring:
     *
     *     [MMU] ACR violation: read at ring 9, read key 0 < ACR (segment 4, ...)
     *
     * and every restored field came back 0xFFFFFFFF.  The old order only worked
     * because the identity map admitted every ring to every segment, so the claimed
     * segregation was not enforced anywhere.
     *
     * `sp_phys` is already a PHYSICAL address, so these use mem_read32_phys rather
     * than the translating accessor -- passing a physical address to a virtual
     * accessor translates it a second time, which is identity-safe today and wrong
     * the moment a segment is not identity-mapped. */
    uint32_t ssr_acr = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_SSR_ACR);
    uint8_t  saved_acr = (uint8_t)(ssr_acr & ACR_RING_MASK);
    uint32_t saved_sp  = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_USER_SP);

    sys->cpu->PC     = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_SAVED_PC);
    /* IRET restores PC, so the dispatcher must not also advance it.  It used to
     * be advanced anyway, so a return landed on the instruction AFTER the one
     * it returned to -- three checks in tests/mmu_tlb_test.c caught that when the
     * pc_written flag was introduced. */
    sys->cpu->pc_written = true;
    (void)scu1_state;
    /* All 32 bits, from the frame's own PSR word.
     *
     * This used to be `(uint16_t)(ssr_acr >> 16)`, reading the high half out of
     * the word that packed `(PSR << 16) | acr`.  Both halves were wrong: the
     * cast dropped bits 16-31 of the PSR, and the shift that had produced them
     * had already dropped them at save time.  What survived was only PSR bits
     * 0-15 -- the ACR, the D/OV/emulate flags -- so a round trip reset the
     * condition code to 0 (leaving sys->cpu->cc holding the trap-time value, the
     * divergence cpu_set_cc exists to prevent), cleared the program mask, and
     * set the accumulator size to 0, which SFL.md 10.4 defines as INVALID and
     * which op_load/op_luh/op_sl report as a program error.
     *
     * ACC_SIZE is derived from ACS by cpu_set_acs, which nothing else calls on
     * this path, so it is refreshed here rather than left disagreeing with
     * cpu_get_acs(). */
    sys->cpu->PSR      = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_PSR);
    sys->cpu->ACC_SIZE = cpu_acc_size_bytes(sys);
    sys->cpu->ACC    = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_ACC);
    sys->cpu->B      = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_B);
    sys->cpu->DR     = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_DR);
    sys->cpu->LNB    = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_PREV_LNB);
    /* SF comes back from the frame, from its own word.  It used to be set to LNB
     * ("Restore SF to match restored LNB"), on the reasoning that the two unwind
     * together.  They do not: SFL.md 10.6 restriction 1 is that "SF must always be
     * GREATER THAN LNB", so `SF = LNB` left the frame invalid and every following
     * top-of-stack access outside it.  A trap taken with SF above LNB restored a
     * frame whose two pointers were equal, and the pre-trap SF -- a stack pointer
     * into the middle of a frame -- was simply lost. */
    sys->cpu->SF     = mem_read32_phys(sys, sp_phys + TRAP_OFFSET_SF);
    sys->cpu->SP     = saved_sp;

    /* Drop back to the ring that raised the trap, last of all. */
    cpu_set_acr(sys, saved_acr);

    sys->cpu->system_stack_ptr = sp + TRAP_FRAME_SIZE;
    sys->cpu->PSR &= ~PSR_PLI;
    sys->cpu->acr_fault_kind = ACR_FAULT_NONE;
    /* This frame no longer exists, so neither does one level of the nesting the
     * depth counter measures. */
    cpu_pop_trap_frame(sys);
    sys->master_beats += 4;
}
static void op_sio(system_t *sys, uint8_t reg, uint32_t operand) { 
    (void)reg;
    printf("[OCP_SIO @ Beat %lu] Start I/O on CCW chain at 0x%08X (ACR=%d)\n", sys->master_beats, operand, cpu_get_acr(sys));
    /* SIO walks the CCW chain at the operand address. Tape and all other
     * channel I/O goes through the SMAC CCW executor, which already handles
     * the full tape command set (READ/READ_REV/WRITE/FSF/BSF/FSB/BSB/
     * REWIND/WTM/ERASE/UNLOAD/STATUS) via the tape controller backend.
     *
     * Disc READ/WRITE with a non-zero LBA is a synchronous DCU operation and
     * is handled here directly so the step loop can drain the pending queue.
     * Disc WRITE with LBA == 0 is a SMAC chain header and is delegated.
     * All other CCW commands (tape, STUB, BRANCH, etc.) are delegated to the
     * SMAC executor in one shot. */
    uint32_t current_addr = operand;
    bool chaining = true;
    int depth = 0;
    while (chaining && depth < 64) {
        ccw_descriptor_t ccw;
        uint8_t *ccw_bytes = (uint8_t *)&ccw;
        for (size_t i = 0; i < sizeof(ccw_descriptor_t); i++)
            ccw_bytes[i] = mem_read8_acr(sys, current_addr + i, cpu_get_acr(sys));
        printf("[SIO CCW %d @ 0x%08X] cmd=0x%02X len=%u buf=0x%08X lba=0x%08X flags=0x%02X\n",
               depth, current_addr, ccw.cmd, ccw.length, ccw.buffer_addr, ccw.lba, ccw.flags);
        const bool disc_read  = ccw.cmd == CCW_CMD_DISC_READ  || (ccw.cmd == CCW_CMD_READ  && ccw.lba);
        const bool disc_write = ccw.cmd == CCW_CMD_DISC_WRITE || (ccw.cmd == CCW_CMD_WRITE && ccw.lba);
        if (disc_read || disc_write) {
            /* Disc transfer: synchronous DCU operation.  A rejected command (no media, bad address, busy) has already
             * raised the controller's completion interrupt with its error status, so the chain stops here rather than
             * running on as if the sector had been transferred. */
            const uint8_t dcmd = disc_read ? DCU_CMD_READ_SEC : DCU_CMD_WRITE_SEC;
            printf("[SIO] DCU %s LBA 0x%08X %s buf 0x%08X\n", disc_read ? "READ" : "WRITE", ccw.lba,
                   disc_read ? "->" : "<-", ccw.buffer_addr);
            if (dcu2_execute_command(sys, dcmd, ccw.lba, ccw.buffer_addr) != 0) break;
            for (int i = 0; i < 100; i++) { sys->master_beats++; dcu2_process_pending(sys); }
        } else {
            /* Everything else (tape CCWs, disc WRITE with LBA==0 as chain
             * header, STUB, BRANCH) goes through the SMAC CCW executor in one
             * shot. The executor walks the chain, handles tape I/O via the
             * tape controller backend, and raises IRQs as flagged. */
            smac_execute_ccw_chain(sys, current_addr);
            break;
        }
        if (ccw.flags & CCW_FLAG_CHAIN) current_addr += sizeof(ccw_descriptor_t); else chaining = false;
        depth++;
    }
}
/* ICP (E6) -- SFL.md 11.4: "Integer compare | ACC = OP,..; CC': 0 ACC=OP,
 * 1 ACC<OP, 2 ACC>OP" (section 9.14, the codes the jump aliases JE/JL/JG use).
 *
 * It set PSR_ZERO and PSR_NEG -- bit 12 and bit 14 -- and a comment beneath it
 * said "CC (PSR bits 28-29): 0 equal, 1 less than the operand, 2 greater".  The
 * diagnosis was written and the change was not made, so the comment described
 * the fix while the code above it did the opposite.  Now it does what the
 * comment said.
 *
 * A previous session fixed CPB, DCP, UAD, USB and URSB for exactly this and
 * left these three, because they are in the same file and nothing executed
 * them. */
static void op_icp(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* ICP (E6) -- 9.14, "integer compare".  Its sheet (dev/ocr/pg-051.txt) says the
     * terminal operand "is compared ARITHMETICALLY with the contents of ACC", so
     * both sides are SIGNED at the accumulator's own width.  ICP is the algebraic
     * compare of the pair; UCP (C6, pg-187) is the logical one and its comparison is
     * unsigned.
     *
     * TWO DEFECTS, the second a residue of the first:
     *
     *   - It compared ACC's LOW WORD only, so at ACS = 2 two accumulators differing
     *     only in their high halves compared EQUAL.
     *   - IT SIGN-EXTENDED ONLY THE OPERAND.  `(int64_t)acc` does not sign-extend a
     *     32-bit accumulator: ACC holds 0xFFFFFFFF for -1, which widens to
     *     +4294967295, while `arith_operand_sx()` DOES sign-extend the operand.  So at
     *     ACS = 32 a negative ACC compared as the largest positive -- `ICP 5` with
     *     ACC = -1 reported 2 ("greater") where an arithmetic comparison gives 1
     *     ("less").  Both sides now go through the same extension. */
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xE6)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t raw;
    if (!arith_operand_wide(sys, operand, acs, &raw)) return;
    int64_t a = arith_operand_sx(sys, acs, dec_acc_get(sys, acs));
    int64_t b = arith_operand_sx(sys, acs, raw);
    cpu_set_cc(sys, (a == b) ? 0u : ((a < b) ? 1u : 2u));
    sys->master_beats += 2;
}
static void op_sub(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; sys->cpu->ACC -= operand; update_psr_flags(sys, sys->cpu->ACC); sys->master_beats += 2;
}
static void op_add(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; sys->cpu->ACC += operand; update_psr_flags(sys, sys->cpu->ACC); sys->master_beats += 2;
}


/* URSB (C4) is the unsigned REVERSE subtract: the operand minus ACC, with a
 * borrow into CARRY.  The subtrahend is a VALUE, so it comes through
 * arith_operand().  This is not op_rsb_op, which is RSB (F2) and the FLOATING
 * subtract -- separate opcode, different width. */

/* UCP (C6) is the LOGICAL compare, and its operand is read UNSIGNED.
 *
 * This is the one handler where arith_operand() would be wrong: it sign-extends
 * bit 17, and an unsigned compare of ACC against 0x1FFFF is against 131071.  So
 * it uses insn_n_unsigned() for the literal form.  Both readers are needed --
 * the raw 16-bit `operand` gave 65535, and arith_operand would give 0xFFFFFFFF.
 *
 * UCP and ICP are eleven lines apart in this file and now disagree about how
 * the operand is read, which is correct: ICP is the signed compare (SFL.md 11.4
 * gives it as the one whose 9.x neighbours are the arithmetic operations) and
 * UCP is the unsigned one.  An audit of this file recorded them as
 * inconsistent when both were taking the raw 16 bits; they are consistent now,
 * and differently on purpose. */
/* UCP (C6) is the LOGICAL compare, and its operand is read UNSIGNED.
 *
 * This is the one handler where arith_operand() would be WRONG: it sign-extends
 * bit 17, and an unsigned compare of ACC against 0x1FFFF is against 131071, not
 * against -1.  So the literal form reads insn_n_unsigned().  Both defects were
 * live: the raw 16-bit `operand` compared against 65535, and arith_operand would
 * have compared against 0xFFFFFFFF.
 *
 * The address form still reads through insn_operand_addr()/arith_operand(),
 * because there the operand is a descriptor's data and the comparison is
 * against its contents, not against the address.
 *
 * UCP and ICP are close together in this file and now read the operand
 * differently, which is correct: ICP is the signed compare and UCP the unsigned
 * one (SFL.md 11.4 gives 9.20 and 9.21 for the pair).  An audit recorded them as
 * inconsistent when both were taking the raw 16 bits; they are consistent now,
 * and differently on purpose. */
/* UCP (C6) -- SFL.md 11.4: "Logical compare | ACC = OP,..; CC': 0 ACC=OP,
 * 1 ACC<OP, 2 ACC>OP" (section 9.25).
 *
 * Same defect as ICP, and the same half-finished edit: a comment beneath it read
 * "CC: 0 equal, 1 less, 2 greater -- unsigned, as UCP is", while the code set
 * PSR_ZERO and PSR_NEG.  Chapter 9 is the unsigned group, so the comparison is
 * unsigned -- a negative-looking ACC is a large ACC. */
static void op_ucp(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xC6)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t o;
    if (sys->cpu->insn_form == ADDR_LITERAL ||
        sys->cpu->insn_form == ADDR_UNASSIGNED) {
        o = insn_n_unsigned(sys);
    } else if (!logical_operand_wide(sys, operand, acs, &o)) {
        return;
    }
    uint64_t acc = dec_acc_get(sys, acs);
    uint64_t val = arith_operand_zx(acs, o);
    cpu_set_cc(sys, (acc == val) ? 0u : ((acc < val) ? 1u : 2u));
    sys->master_beats += 2;
}

/* THE SHIFT COUNT, SHARED.  9.26 and 9.29 use the same field: "the least
 * significant 7 BITS of the operand are treated as a SIGNED INTEGER specifying the
 * number of places of left (positive) or right (negative) shift".  Seven bits, sign
 * at BIT 6, range -64..+63.
 *
 * Factored out because it was wrong once already: `op_ush` masked the magnitude to
 * five bits and moved only `ACC`, and its witnesses asserted the capped results
 * while their labels explained that the cap was wrong.  Two instructions reading one
 * field is exactly the case where that happens, so there is now one reader.
 *
 * `(int8_t)(raw & 0x7F)` is NOT this: it sign-extends from bit 7 of a byte, so 0x7C
 * -- which is -4 as a 7-bit field -- arrives as +124. */
static inline int32_t shift7_count(uint32_t raw)
{
    int32_t i = (int32_t)(raw & 0x7Fu);
    return (i & 0x40) ? i - 0x80 : i;
}

static void op_ush(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* Order Code 9.26, "Logical Shift (USH) #C8" (ocp.pdf p129, sheet 9.28):
     *
     *     The LEAST SIGNIFICANT 7 BITS of the operand are treated as a signed
     *     integer specifying the number of places of left (positive) or right
     *     (negative) shift applied to the contents of ACC.  Zeros are inserted
     *     in the least or most significant bit of ACC as shifting proceeds.  OV
     *     IS CLEARED.  The remaining operand bits are ignored.
     *     CC : Unaltered.
     *
     * Three separate errors, all from taking the operand raw:
     *   - the sign was read from BIT 15 of the instruction field, but §9.26 says
     *     the count is the low 7 BITS, so its sign is bit 6;
     *   - the magnitude was masked to 5 bits, capping the count at 31 when 7 bits
     *     allow 63;
     *   - and no memory form ever read memory, because arith_operand was not
     *     used -- the displacement was shifted by instead.
     *
     * CC unaltered was already right: this handler never wrote it, and 9.26
     * agrees.  Note that is the opposite of 9.15's ISH, which is the same
     * operation with arithmetic shift and does set CC -- the two are neighbours
     * in the manual and disagree. */
    if (cpu_get_acs(sys) == 3) {
        fprintf(stderr, "[CPU] USH C8 with ACS = 128: 9.26 assumes 32 or 64 bits and "
                "lists 'ACS = 128 bits (see 12.9/13.0)' -- ACC unchanged\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    uint32_t raw;
    if (!arith_operand(sys, operand, &raw)) return;
    int32_t i = shift7_count(raw);
    unsigned n = (unsigned)(i < 0 ? -i : i);    /* the WHOLE field, 0..63 */
    /* "ACS = 32 or 64 bits is assumed", so at ACS = 64 the whole 64-bit register
     * shifts.  This moved only `ACC` and left `ACC_HI` alone at EVERY width, and
     * `& 0x1Fu` capped the count at 31 where the field allows 63. */
    unsigned w = (cpu_get_acs(sys) == 2) ? 64u : 32u;
    uint64_t v = (cpu_get_acs(sys) == 2) ? acc64_ms_get(sys) : (uint64_t)sys->cpu->ACC;
    /* A shift of at least the width shifts everything out; `v << n` is undefined in
     * C for n >= 64, so it is guarded rather than left to wrap. */
    uint64_t r = (n >= w) ? 0u : (i >= 0 ? (v << n) : (v >> n));
    if (cpu_get_acs(sys) == 2) acc64_ms_put(sys, r); else sys->cpu->ACC = (uint32_t)r;
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;          /* "OV is cleared" */
    sys->master_beats += 2;
}

/* ROT (CA) -- Order Code 9.28, ocp.pdf p130 sheet 9.30.
 *
 *   Operand length: 32 bits
 *   Description: The contents of ACC are shifted left by the number of binary
 *     places specified by the operand, interpreted as an unsigned integer, in such
 *     a way that each bit shifted off the left-hand end of ACC is re-inserted at the
 *     right-hand end (bit 31 where ACS = 32 bits; bit 63 where ACS = 64 bits).
 *     When ACS = 32, bits 0-26 of the operand (bits 0-25 when ACS = 64) do not
 *     affect the result, so the count is the low five or six bits of the operand.
 *   OV is cleared.  ACS = 32 or 64 bits is assumed.
 *
 * DIRECTION, AND IT IS SETTLED BY §9.35 -- not by ROT's own parenthetical, which is
 * circular.  ROT says "shifted left ... each bit shifted off the left-hand end of
 * ACC (**bit 0**) is re-inserted at the right-hand end (**bit 31**)".  Read on its own
 * that is consistent with either bit order, because it just asserts which end is
 * named.
 *
 * §9.35 breaks the tie, and it breaks it three ways:
 *
 *   1. §9.31 puts the packed-decimal SIGN at bits 28-31 -- "The 4 least significant
 *      bits of a decimal number contain the sign" -- and fig 50's nibble row draws S
 *      at the right-hand end, which under this document's left-to-right 0-31 numbering
 *      IS bits 28-31.  Two independent statements agreeing on the sign's position.
 *   2. The sign is the high-order FIELD of a packed decimal, so the high-numbered
 *      end is the high-order end, so **bit 0 is the LOW-order bit**.  That is
 *      `manual bit k == emulator bit k`, which is the convention every field decoder
 *      in this file already uses.
 *   3. §9.35's note then reads consistently: "all but the least significant 4 bits of
 *      ACC are shifted 4i binary places **to the left** ... **Zero bits are inserted
 *      in the bit position adjacent to the sign digit as shifting proceeds**."  The
 *      sign at 28-31 does not move, so zeros appearing immediately below it -- in
 *      24-27 -- means the digits are travelling toward **DECREASING** bit numbers.
 *
 * DECISION (user, after the manual was found to contradict itself): ROT follows
 * the wording of 9.28 itself, which is the only sentence that names ROT's wrap
 * explicitly -- the bit off the left-hand end (bit 0) re-enters at bit 31.  With the
 * usual ICL big-endian mapping (manual bit k = emulator bit 31-k) that is a standard
 * rotate-left on the emulator integer: `(v << n) | (v >> (32 - n))`.  The sign
 * argument below (9.35, bit k = emulator bit k) gives the opposite direction and
 * is recorded in ORDER-CODE.md as the open conflict.
 *
 * (Earlier reasoning from 9.35, kept for reference:) This is the opposite of reading "the left-hand end" as the top of the word, and it
 * is what the packed-decimal work in this file has always assumed -- which is why
 * `dec_sign_shift` is 28 and not 0, and why reversing the convention would have
 * moved the sign nibble, inverted the digit order and relocated the descriptor
 * fields all at once for no gain.
 *
 * ACS = 128 is not modelled by this machine; ACS = 0 and 1 fall through to a 32-bit
 * word, which is what "ACS = 32 or 64 bits is assumed" permits.
 */
static void op_rot(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    uint8_t  acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xCA)) return;   /* 13.0: no 128-bit accumulator */
    unsigned n   = (acs == 2) ? 64u : 32u;
    /* Manual bits 27-31 (26-31 at ACS = 64) are the only ones that count, and those
     * are emulator bits 0-4 (0-5) -- the low end, per the mapping above. */
    unsigned count = operand & ((n == 64u) ? 0x3Fu : 0x1Fu);
    count &= (n - 1u);
    uint64_t v = dec_acc_get(sys, acs);
    /* LEFT rotate on an emulator integer (manual bit 0 = emulator bit 31).  See the
     * direction note above: §9.35 puts the packed-decimal sign at bits 28-31, leaves
     * it alone, and has a left shift moving the digits toward LOWER bit numbers with
     * the zeros appearing in 24-27 -- so "left" is toward bit 0, and bit 0 is the
     * low-order end because the sign is the high-order field and sits at 28-31.
     * A count of 0 is a rotation by a full word, which is the identity, and must be
     * special-cased: a shift by `n` on an n-bit type is undefined. */
    uint64_t mask = (n == 64u) ? ~UINT64_C(0) : 0xFFFFFFFFu;
    uint64_t r = count ? (((v << count) | (v >> (n - count))) & mask) : v;
    dec_acc_put(sys, acs, r);
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}
/* SHS (CC) -- Order Code 9.29, "Shift 32 Bits (SHS) #CC" (ocp.pdf p131).
 *
 *     Operand length: 32 bits
 *     Description: The LEAST SIGNIFICANT 32 BITS of the contents of ACC are shifted
 *       logically in EXACTLY THE SAME WAY as for Logical Shift (9.26); in fact if
 *       ACS = 32 bits the instructions are identical. If ACS = 64 bits, the MORE
 *       SIGNIFICANT 32 BITS OF ACC ARE UNALTERED. Zeros are inserted in the least
 *       (leftward shift) or most (rightward shift) significant bit position of the 32
 *       bits shifted, as shifting proceeds. OV is cleared.
 *       ACS = 32 or 64 bits is assumed.
 *     CC : Unaltered.
 *     Program errors: Operand addressing errors; ACS = 128 bits (12.9/13.0)
 *
 * "CC: UNALTERED" is not odd, which is what refused this for a while: 9.26's own USH
 * sheet -- the one SHS delegates to in as many words -- also reads "cc: Unaltered".
 * Neither binary shift sets the condition code.  (The neighbour that does is 9.15
 * ISH, the arithmetic shift; the manual disagrees with itself between the two, which
 * is real and is noted on op_ush.)
 *
 * ONE difference from USH, and it is the whole instruction: at ACS = 64 it shifts
 * the low 32 bits ALONE.  So this is not a call into op_ush -- that would move the
 * high half too -- and the count comes from the same shared reader, because "in
 * exactly the same way as for Logical Shift" is about the count and the direction,
 * not the width.
 */
static void op_shs(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    if (cpu_get_acs(sys) == 3) {
        fprintf(stderr, "[CPU] SHS CC with ACS = 128: 9.29 assumes 32 or 64 bits and "
                "lists 'ACS = 128 bits (see 12.9/13.0)' -- ACC unchanged\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    uint32_t raw;
    if (!arith_operand(sys, operand, &raw)) return;
    int32_t i = shift7_count(raw);
    unsigned n = (unsigned)(i < 0 ? -i : i);
    /* Always 32 bits of shifting, whatever ACS says -- and a shift of at least 32
     * empties those 32 bits, because 9.29 inserts zeros and does not wrap. */
    /* the LEAST significant 32 bits: ACC at ACS 32, ACC_HI (the second word) at ACS 64 */
    uint32_t *lsw = (cpu_get_acs(sys) == 2) ? &sys->cpu->ACC_HI : &sys->cpu->ACC;
    uint32_t v = *lsw;
    *lsw = (n >= 32u) ? 0u
                  : (i >= 0 ? (uint32_t)(v << n) : (uint32_t)(v >> n));
    /* ACC_HI is deliberately untouched: "the more significant 32 bits of ACC are
     * unaltered" -- and that is the entire difference from USH. */
    cpu_clear_ov(sys);
    sys->master_beats += 2;
}

/* ISH E8, "Int. shift (OV, CC set)" — the fixed-point shift, distinct from
 * the logical USH C8 and the bare shifts SHS CC / SHZ CE.  Shifts ACC left by
 * OP places, or right if OP is negative, and sets the sign condition. */
/* ISH (E8) is the ARITHMETIC shift and USH (C8) the LOGICAL one.  The manual
 * gives the count the same way for both -- "shift ACC left OP places, or right
 * if OP negative" for USH (SFL.md 9.26) and "shift ACC,.. by OP places; sets the
 * sign condition" for ISH (:9.15) -- and the ONLY difference is what a right
 * shift does to the vacated bits: arithmetic replicates the sign, logical fills
 * with zero.
 *
 * This handler was a copy of op_ush, and `ACC` is a `uint32_t`, so `>>=` is a
 * LOGICAL shift and the two instructions computed the same value.  Measured on
 * ACC = 0x80000000 with a count of -1:
 *
 *     ISH -1   gave 0x40000000, should be 0xC0000000
 *     USH -1   gave 0x40000000, which is right
 *
 * so ISH was not an arithmetic shift at all, and the only reason it looked right
 * is that a program which only ever shifts left cannot tell them apart.  Found
 * by running a program (tests/e2e_run_test.py): the words decode, and a
 * conformance check on instruction LENGTH is satisfied by both.
 *
 * The right shift goes through int32_t so the C semantics are the sign-extending
 * ones, and the shift count stays masked to 0-31 so the C shift is not undefined
 * -- `ACC <<= 32` is UB and gcc is entitled to do anything at all.
 */
static void op_ish(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* Order Code 9.15, "Arithmetic Shift (ISH) #E8" (ocp.pdf pp121-122, sheets
     * 9.20-9.21).  The CC it reports is NOT a sign, and three things here were
     * wrong -- two of them because the ICL instruction card, which is the text
     * vme.h quotes, says only "ISH Int. shift (OV, CC set)", and a comment in
     * this file then read that as "the sign condition" and made the code match.
     *
     *     A positive value of i represents a leftward shift, in which case zeros
     *     are inserted at the least significant end of ACC and OV IS SET if the
     *     contents of bit 0 of ACC change at any time during shifting -- this
     *     will cause an interrupt if the condition is not masked.  If bit 0 does
     *     not change OV is cleared.
     *
     *     A negative value of i indicates a rightward shift.  In this case the
     *     sign bit is propagated by leaving bit 0 unchanged during the shifting.
     *     Bits shifted off the right of ACC are lost, BUT CC IS USED TO INDICATE
     *     WHAT THEY WERE.  OV is cleared by a rightward shift.
     *
     *     CC : 0  i < 0; all bits shifted off the right of ACC were 0's.
     *         1  i < 0; last bit shifted off the right of ACC = 0 (some 1's)
     *         2  i < 0; last bit shifted off the right of ACC = 1
     *         3  i > 0
     *
     * So the four codes are a SHIFT-LOSS report, not a comparison: code 3 means
     * "leftward", and codes 0-2 say what a rightward shift threw away.  The old
     * code read the sign of the RESULT, which scores 1 whenever the result is
     * negative whether or not anything was lost, and can never score 3 at all --
     * update_psr_flags has no code 3.
     *
     * "Last bit shifted off the right" is the last one to LEAVE, i.e. the
     * highest of the lost bits, which sat at position n-1 before the shift.  The
     * lowest lost bit leaves first, so it cannot be the one meant.
     *
     * The operand also came from the raw instruction field instead of through
     * arith_operand, so a memory form shifted by a DISPLACEMENT and never read
     * memory -- and the sign was taken from bit 15 of that field, which is not
     * where the sign of an 18-bit N lives either.
     *
     * THE COUNT.  The note above used to claim "this file's existing convention" for
     * masking to five bits and that 9.15 "does not give a count range".  IT DOES:
     * "the signed integer specified in the LEAST SIGNIFICANT 7 BITS of the operand.
     * Other bits of the operand are ignored."  A local convention does not override
     * that, so the mask is gone and the shared reader is used -- the same one 9.26
     * and 9.29 use, because all three sheets name the same field.  A local
     * convention is exactly how the USH cap survived a comment saying it was wrong.
     */
    if (cpu_get_acs(sys) == 3) {
        fprintf(stderr, "[CPU] ISH E8 with ACS = 128: 9.15 assumes 32 or 64 bits and "
                "lists 'ACS = 128 bits (see 12.9/13.0)' -- ACC unchanged\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    uint32_t raw;
    if (!arith_operand(sys, operand, &raw)) return;
    int32_t i = shift7_count(raw);
    /* "ACS = 32 or 64 bits is assumed", so at ACS = 64 the whole 64-bit register
     * shifts -- this used to move only ACC, the same defect USH had. */
    unsigned w  = (cpu_get_acs(sys) == 2) ? 64u : 32u;
    uint64_t n64 = (i < 0) ? (uint64_t)(-i) : (uint64_t)i;
    uint64_t before = dec_acc_get(sys, cpu_get_acs(sys));
    if (n64 >= w) {
        /* Everything is shifted out.  A left shift leaves zero; a right shift
         * propagates the sign, so the register fills with it. */
        /* The sign test needs the CURRENT WIDTH too, for the same reason the shift
         * did: at ACS = 32 the container zero-extends, so 0x92345678 is POSITIVE as
         * an int64_t and a negative value would fill with zeros instead of ones.
         * Second occurrence of exactly this trap in one function. */
        bool neg = (w == 32u) ? ((int32_t)(uint32_t)before < 0)
                              : ((int64_t)before < 0);
        uint64_t fill = (i < 0 && neg) ? ~(uint64_t)0 : 0u;
        dec_acc_put(sys, cpu_get_acs(sys), fill);
        sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        cpu_set_cc(sys, (i < 0) ? ((before != 0u) ? 2u : 0u) : 3u);
        sys->master_beats += 4;
        return;
    }
    unsigned n = (unsigned)n64;
    if (i < 0) {
        uint64_t lost = (before & (((uint64_t)1 << n) - 1u));
        /* "The sign bit is propagated by leaving bit 0 unchanged during the
         * shifting" -- so bit 0 is HELD, not merely sign-extended.
         *
         * The sign must be taken from the CURRENT WIDTH, not from the 64-bit
         * container: at ACS = 32 `before` is 0x0000000080000000, whose int64_t
         * value is POSITIVE, so `(int64_t)before >> n` is a LOGICAL shift and
         * 0x80000000 becomes 0x40000000.  Casting to int32_t at ACS = 32 is what
         * makes it arithmetic.  This is the one place the container width and the
         * accumulator width have to be kept apart. */
        uint64_t r = (w == 32u) ? (uint64_t)(uint32_t)((int32_t)(uint32_t)before >> n)
                                : (uint64_t)((int64_t)before >> n);
        dec_acc_put(sys, cpu_get_acs(sys), r);
        sys->cpu->PSR &= ~(uint32_t)PSR_OV;       /* "cleared by a rightward shift" */
        cpu_set_cc(sys, lost == 0u ? 0u
                           : ((((lost >> (n - 1)) & 1u) != 0u) ? 2u : 1u));
    } else {
        dec_acc_put(sys, cpu_get_acs(sys), before << n);   /* zeros at the low end */
        /* Bit 0 changes during a leftward shift exactly when it started set and
         * at least one place is shifted. */
        if ((before & 1u) && n) sys->cpu->PSR |= PSR_OV;
        else                    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        cpu_set_cc(sys, 3u);
    }
    sys->master_beats += 4;
}
/* SHZ (CE) -- Order Code 9.30, "Shift While Zero (SHZ) #CE" (ocp.pdf p131).
 *
 *   Operand length: 32 bits
 *   Description: The contents of ACC, if non-zero, are shifted logically leftward
 *     until bit 0 is a 1. The number of binary places shifted is STORED AS A 32 BIT
 *     POSITIVE INTEGER IN THE OPERAND LOCATION. OV is cleared.
 *     If ACC is zero, a zero is stored. This condition may be detected by testing
 *     ACC for zero after the operation.
 *     ACS = 32 or 64 bits is assumed.
 *   CC : Unaltered.
 *   Program errors: Operand addressing errors
 *
 * DIRECTION, AND THE SHEET SETTLES IT AGAINST ITSELF.  "shifted ... leftward until
 * bit 0 is a 1" cannot terminate under the reading that 9.26 gives its own leftward
 * shift -- there, "Zeros are inserted in the LEAST significant bit position", so a
 * leftward shift vacates bit 0 to zero every time and the loop never ends.  Under
 * 9.35's convention, leftward means toward bit 0, and the loop ends exactly when a
 * 1 arrives there.  The MNONYMIC agrees: "Shift While ZERO" names the loop
 * condition, and that condition is on bit 0.  So this is a shift toward bit 0 --
 * `>>` on an emulator integer -- and it is ordinary normalisation of a fraction.
 * That 9.26 and 9.35 disagree about which way "left" points is recorded in
 * ORDER-CODE.md; this instruction is one place where the instruction's own text
 * picks a side, and it picks 9.35's.
 *
 * THE OPERAND IS A DESTINATION, NOT A SOURCE.  "stored ... in the operand location"
 * makes this the only shift that WRITES memory, so it must not go through
 * arith_operand(): there is nothing to read.  The count is bounded by the width --
 * for a non-zero accumulator some bit reaches bit 0 within `w` shifts -- and a zero
 * accumulator stores zero and shifts nothing, which is the sheet's second sentence
 * and also the loop's termination guarantee.
 */
static void op_shz(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    if (cpu_get_acs(sys) == 3) {
        fprintf(stderr, "[CPU] SHZ CE with ACS = 128: 9.30 assumes 32 or 64 bits -- "
                "nothing written\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    uint8_t  acs = cpu_get_acs(sys);
    unsigned w   = (acs == 2) ? 64u : 32u;
    uint64_t v   = dec_acc_get(sys, acs);
    uint64_t mask = (acs == 2) ? ~(uint64_t)0 : (uint64_t)0xFFFFFFFFu;
    uint32_t places = 0;
    /* Bit 0 is the MOST significant bit (PSD 2.3(d)): shift LEFT until it is 1, so the count is the number of
     * leading zeros.  CHOPSUPE's GPC interrupt handler relies on this: `SHZ STRM; PIW0 = PIW0 !! X'80000000'>>STRM`
     * peels the first completed stream off PIW0, and the mirror-image shift handled stream 1 before stream 0. */
    const uint64_t top = (acs == 2) ? (uint64_t)1 << 63 : (uint64_t)1 << 31;
    if (v != 0u) {
        while ((v & top) == 0u && places < w) { v <<= 1; places++; }
    }
    dec_acc_put(sys, acs, v & mask);
    /* "stored as a 32 bit positive integer in the operand location" -- and `SHZ %B` (the supervisor's DISC/LC mask
     * scans: `*LSS_ASMASK; *SHZ_%B; *USH_1`) names the B REGISTER, not the store at address B (which was -1 after the
     * previous scan, so the fetch of a word at 0xFFFFFFFF took a virtual store fault inside the local controller). */
    if (sys->cpu->insn_form == ADDR_B) {
        sys->cpu->B = places;
    } else {
        uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
        if (phys != ~0u) mem_write32_xlated(sys, phys, places);
        if (phys != ~0u) store_advance_frame_if_top_of_stack(sys, 1);
    }
    cpu_clear_ov(sys);
    /* CC unaltered: 9.30 says so, and like 9.26 and 9.29 this is a shift that does
     * not report through the condition code. */
    sys->master_beats += 2;
}
/* AND (8A, primary) takes a VALUE, not an address, so its operand comes
 * through arith_operand() like IAD's.  With the raw 16-bit `operand` a literal
 * of 0x1FFFF arrived as 0xFFFF, so a mask built from it cleared the top sixteen
 * bits of the result instead of masking with a sign-extended -1.
 *
 * These three are NOT the unsigned or logical operations: SFL.md 11.4 gives
 * 8A/8C/8E as And / Or / Not equivalent, and the unsigned forms are the
 * S-suffixed SECONDARY instructions ANDS/ORS/NEQS, whose operand is a string
 * and not a value at all.
 */
/* AND 8A / OR 8C / NEQ 8E -- 9.27: ACC' = ACC & / v / # OP,..,..; OV' = 0.
 * ACS-wide for the reason UAD gives, and all three clear OV because all three rows
 * say `OV' = 0` -- AND did, OR and NEQ did not, which was the audit's remaining
 * finding in this group. */
/* AND, OR and NEQ take their 18-bit literal SIGNED: imp8004 uses the literal form for any constant in -131072..131071
 * (imp8004.imp:5654, X'FFFE0000'<=VAL<=X'1FFFF'), so `P_SRCE&X'FFFF0000'` is `AND 0x30000`, which must mask with
 * 0xFFFF0000.  Read zero-extended it masked with 0x30000 and the supervisor's INACT(2) rejected every paged transfer.
 * The unsigned group (UAD USB URSB UCP) stays zero-extended: stboot1s's `UAD X'3E000'` is the witness. */
static inline void bitop_literal_signed(system_t *sys, uint64_t *v)
{
    if ((sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED) && !sys->cpu->insn_short)
        *v = (uint64_t)(int64_t)literal_operand_signed(sys);
}
static void op_and(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0x8A)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t v;
    if (!logical_operand_wide(sys, operand, acs, &v)) return;
    bitop_literal_signed(sys, &v);
    dec_acc_put(sys, acs, dec_acc_get(sys, acs) & arith_operand_zx(acs, v));
    cpu_clear_ov(sys); sys->master_beats += 2;
}
/* OR (8C, primary) takes a VALUE, not an address, so its operand comes
 * through arith_operand() like IAD's.  With the raw 16-bit `operand` a literal
 * of 0x1FFFF arrived as 0xFFFF, so a mask built from it cleared the top sixteen
 * bits of the result instead of masking with a sign-extended -1.
 *
 * These three are NOT the unsigned or logical operations: SFL.md 11.4 gives
 * 8A/8C/8E as And / Or / Not equivalent, and the unsigned forms are the
 * S-suffixed SECONDARY instructions ANDS/ORS/NEQS, whose operand is a string
 * and not a value at all.
 */
static void op_or(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0x8C)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t v;
    if (!logical_operand_wide(sys, operand, acs, &v)) return;
    bitop_literal_signed(sys, &v);
    dec_acc_put(sys, acs, dec_acc_get(sys, acs) | arith_operand_zx(acs, v));
    cpu_clear_ov(sys);                            /* 9.27: OV' = 0 */
    sys->master_beats += 2;
}
/* NEQ (8E, primary) takes a VALUE, not an address, so its operand comes
 * through arith_operand() like IAD's.  With the raw 16-bit `operand` a literal
 * of 0x1FFFF arrived as 0xFFFF, so a mask built from it cleared the top sixteen
 * bits of the result instead of masking with a sign-extended -1.
 *
 * These three are NOT the unsigned or logical operations: SFL.md 11.4 gives
 * 8A/8C/8E as And / Or / Not equivalent, and the unsigned forms are the
 * S-suffixed SECONDARY instructions ANDS/ORS/NEQS, whose operand is a string
 * and not a value at all.
 */
static void op_neq(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0x8E)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t v;
    if (!logical_operand_wide(sys, operand, acs, &v)) return;
    bitop_literal_signed(sys, &v);
    dec_acc_put(sys, acs, dec_acc_get(sys, acs) ^ arith_operand_zx(acs, v));
    cpu_clear_ov(sys);                            /* 9.27: OV' = 0 */
    sys->master_beats += 2;
}
static void op_irsb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xE4)) return;
    uint64_t raw;
    if (!arith_operand_wide(sys, operand, acs, &raw)) return;
    if (acs == 2) {
        uint64_t a = dec_acc_get(sys, acs);
        uint64_t b = arith_operand_zx(acs, raw);
        uint64_t r = b - a;
        dec_acc_put(sys, acs, r);
        if (((b ^ a) & (b ^ r)) >> 63)
            sys->cpu->PSR |= PSR_OV;
        else
            sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        int64_t sr = (int64_t)r;
        cpu_set_cc(sys, (sr == 0) ? 0u : ((sr < 0) ? 1u : 2u));
    } else {
        int64_t result = (int64_t)(int32_t)(uint32_t)raw - (int64_t)(int32_t)sys->cpu->ACC;
        sys->cpu->ACC = (uint32_t)result;
        if (result > (int64_t)INT32_MAX || result < (int64_t)INT32_MIN)
            sys->cpu->PSR |= PSR_OV;
        else
            sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        update_psr_flags(sys, sys->cpu->ACC);
    }
    sys->master_beats += 4;
}
/* IMY (EA, primary) is the integer multiply, and the multiplier is a VALUE, so
 * it comes through arith_operand() for the full 18 bits.  With the raw operand
 * a literal of 0x1FFFF multiplied by 65535. */
static void op_imy(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* Order Code 9.16, "Multiply (IMY) #EA" (ocp.pdf pp122-123, sheets
     * 9.21-9.22):
     *
     *     The contents of ACC and the operand, BOTH SIGNED INTEGERS, are
     *     multiplied, and the least significant 32 or 64 bits of their product
     *     left in ACC.  Overflow occurs if the result exceeds capacity (see
     *     9.2).  In this case OV is set and, unless fixed-point overflow is
     *     masked, interrupt ensues.  Otherwise OV is cleared.
     *     CC : Unaltered.
     *
     * The multiply itself was arithmetically right -- the low word of a product
     * is the same whether the operands are read as signed or unsigned -- but
     * two things around it were not.  It called update_psr_flags, and 9.16 says
     * CC is unaltered: it is IMYD (9.17) that sets CC, and the two are adjacent
     * sheets with opposite rules.  And it never set OV, which 9.16 makes the
     * whole point of the instruction's error reporting.
     *
     * The interrupt is not raised, for the reason given at op_idv: this machine
     * has no masked-overflow interrupt model, so OV is reported in the PSR and
     * the value is still produced. */
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xEA)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t raw;
    if (!arith_operand_wide(sys, operand, acs, &raw)) return;
    if (acs == 2) {
        /* "the least significant 32 or 64 bits of their product" -- so at ACS = 2
         * BOTH factors are 64 bits.  It used to take the multiplicand from ACC's low
         * word while producing a 64-bit product, so an ACC holding 2^32 multiplied by
         * 2 gave 0. */
        int64_t p = (int64_t)dec_acc_get(sys, acs) * (int64_t)raw;
        dec_acc_put(sys, acs, (uint64_t)p);
        sys->cpu->PSR &= ~(uint32_t)PSR_OV;              /* 64 bits always fit */
    } else {
        int64_t p = (int64_t)(int32_t)sys->cpu->ACC * (int64_t)(int32_t)(uint32_t)raw;
        sys->cpu->ACC = (uint32_t)((int64_t)(int32_t)p); /* low 32 bits */
        if (p > (int64_t)INT32_MAX || p < (int64_t)INT32_MIN)
            sys->cpu->PSR |= PSR_OV;                     /* "exceeds capacity" */
        else
            sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    }
    sys->master_beats += 4;
}
/* IMYD (EC) is the "Integer multiply double" (SFL.md 9.17) -- a multiply that
 * produces a DOUBLE-WORD result, which is what the 64-bit accumulator is for.
 *
 * It was a timing stub, so `x * y` at 64 bits produced nothing.  The corpus
 * needs it: emas2/enginr/rand03s.imp:63-68 is
 *
 *     *LSS_RCONST
 *     *IMYD_65539
 *     *STUH_%B
 *     *AND_X'7FFFFFFF'
 *
 * a Lehmer generator, I = (RCONST * 65539) & 0x7FFFFFFF, whose product is 64
 * bits wide and whose high half is then stored by STUH.
 *
 * The product is exact in 64 bits for any pair of 32-bit values, so this is the
 * one place the upper half is unambiguous.  The multiplier is a VALUE and comes
 * through arith_operand() like every other arithmetic operand, so an 18-bit
 * literal is not truncated.  The result is left at ACS = 2, since a
 * double-word result IS a 64-bit accumulator.
 */
static void op_imyd(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 13.5 names multiply double at ACS = 128 directly (13.0 exempts it): the
     * double-width product of a 128-bit accumulator is 256 bits. */
    if (!int_acs_ok(sys, cpu_get_acs(sys), 0xEC)) return;
    /* "Operand length: 32 bits" names ACS = 32, but IMYD is also reachable with the
     * accumulator already at 64 (op_lsd/op_slsd leave it there): the 32-bit value is
     * then the LEAST significant word, ACC_HI, as everywhere else a width shortens. */
    uint64_t a = (cpu_get_acs(sys) == 2u) ? sys->cpu->ACC_HI : sys->cpu->ACC;
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    /* INTEGER multiply: both 32-bit operands are signed, so the 64-bit product is too (-1 * 1 = 0xFFFFFFFF_FFFFFFFF).
     * CHOPSUPE widens a constant with `LSS -1; IMYD 1` to fill the stream-queue heads with 0xFF bytes; an unsigned
     * product left the top word 0, so every stream looked busy. */
    int64_t  sp = (int64_t)(int32_t)(uint32_t)a * (int64_t)(int32_t)b_raw;
    uint64_t b = (uint32_t)b_raw;
    uint64_t p = (uint64_t)sp;
    sys->cpu->ACC     = (uint32_t)(p >> 32);
    sys->cpu->ACC_HI  = (uint32_t)(p & 0xFFFFFFFFu);
    cpu_set_acs(sys, 2);
    /* CC from the signs of the ORIGINAL ACC and the operand, not from the low
     * word of the product (9.17, p123 sheet 9.22).  The distinction is not
     * cosmetic: a 32x32 product is non-negative for two negative operands, so
     * update_psr_flags on the low word cannot report the both-negative case at
     * all -- it has no code 3, and this table needs one. */
    cpu_set_cc(sys, cc_sign_pair((int32_t)a, (int32_t)b));
    sys->master_beats += 4;
}
/* IDV (AA, primary) is the integer divide, and its divisor is a VALUE like
 * IAD's addend -- so it has to come through arith_operand(), which sign-extends
 * the 18-bit N.  It used to take the raw `operand`, and `operand` is computed as
 *
 *     uint32_t operand = insn_is32 ? (uint32_t)(insn & 0x3FFFFu)
 *                                   : (uint32_t)(insn & 0x7Fu);
 *
 * in cpu_step, so before the signature was widened to uint32_t the top two bits
 * of an 18-bit literal were dropped on
 * arrival.  Measured, with IAD and ISB as the controls that DO use
 * arith_operand():
 *
 *     ACC = 0x10000, IDV $'1FFFF'   correct 0, got 1
 *     ACC = 1000,   IDV -1 (N=0x3FFFF)   correct -1000, got 0
 *
 * The second is the damaging one and it is silent: a negative literal divisor
 * becomes its positive counterpart, so `x / -1` divides by 65535.  DIV/0 is a
 * program error on this machine, so a zero divisor is a trap rather than a
 * silently unchanged ACC -- see the comment on the zero case below. */
/* A zero divisor: a program error unless masked, when the instruction does nothing. */
static void zero_divide(system_t *sys, const char *name)
{
    if ((((sys->cpu->PSR >> PSR_PM_SHIFT) & PSR_PM_MASK) & PM_ZERO_DIVIDE) == 0u) {
        fprintf(stderr, "[CPU] %s by zero at 0x%08X\n", name, sys->cpu->PC);
        PE_NOTE(PE_ZERO_DIVIDE);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
    }
    sys->master_beats += 4;
}
static void op_idv(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.18's overflow rule names "-2^31/-2^63 divided by -1", so the dividend is
     * ACS wide and the guard has to be too.  It guarded only the 32-bit case, and it
     * divided ACC's low word, so a 64-bit dividend was silently truncated. */
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xAA)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t d_raw;
    if (!arith_operand_wide(sys, operand, acs, &d_raw)) return;
    int64_t n = arith_operand_sx(sys, acs, dec_acc_get(sys, acs));
    int64_t d = arith_operand_sx(sys, acs, d_raw);
    if (d == 0) { zero_divide(sys, "IDV"); return; }
    if (d == -1 && (acs == 2 ? (n == INT64_MIN) : (n == INT32_MIN))) {
        /* The most negative value divided by -1 overflows at the instruction's own
         * width; the hardware sets OV and leaves ACC alone.  Without this the C
         * division is undefined behaviour and gcc is entitled to do anything at all. */
        sys->cpu->PSR |= PSR_OV;
    } else {
        dec_acc_put(sys, acs, (uint64_t)(n / d));
    }
    /* CC unaltered: 9.18 (ocp.pdf p124, sheet 9.23) ends "CC : Unaltered", and
     * Fig 49 lists no "set CC" for DIVIDE.  Note 9.20's CC IS set and 9.18's is
     * not, even though 9.18 borrows 9.20's quotient rule -- so the remainder
     * handler is not a substitute for this one. */
    sys->master_beats += 4;
}
/* IRDV (AC, primary) is the integer REVERSE DIVIDE: the order is
 * operand / ACC, not ACC / operand.  SFL.md 11.4 names it "Integer reverse
 * divide", and it is the one that made the wrong-`operand` defect read as a
 * remainder bug at a glance: `operand / ACC` with a truncated operand looks
 * like a modulus by a large number whenever ACC is small.
 *
 * The divisor is a VALUE, so it comes through arith_operand() for the full
 * sign-extended 18 bits.  Measured before the fix, against ACC = 1000:
 *
 *     IRDV -1 (N=0x3FFFF)   correct -1/1000 = 0, got 65535/1000 = 65
 *
 * The dividend is ACC and it is the ONE that must be zero-checked, not the
 * operand: `x / 0` where the zero is ACC is the program error here, and
 * INT32_MIN / -1 overflows.
 *
 * NOTE: the REMAINDER is IMDV (AE, "Integer remainder divide"), which is a
 * timing stub -- it bumps the beat count and computes nothing.  So a genuine
 * `x % y` does not execute at all, which is a different gap from this one. */
static void op_irdv(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xAC)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t n_raw;
    if (!arith_operand_wide(sys, operand, acs, &n_raw)) return;
    int64_t n = arith_operand_sx(sys, acs, n_raw);    /* the dividend */
    int64_t d = arith_operand_sx(sys, acs, dec_acc_get(sys, acs));  /* the divisor */
    if (d == 0) { zero_divide(sys, "IRDV"); return; }
    if (d == -1 && (acs == 2 ? (n == INT64_MIN) : (n == INT32_MIN))) {
        sys->cpu->PSR |= PSR_OV;            /* the one overflowing case, at ACS width */
    } else {
        dec_acc_put(sys, acs, (uint64_t)(n / d));
    }
    /* CC unaltered: 9.19 (ocp.pdf p125, sheet 9.24) ends "CC : Unaltered".
     * Fig 49 gives REVERSE DIVIDE "ACC' = Op/ACC" with no "set CC" either --
     * only REMAINDER DIVIDE carries that. */
    sys->master_beats += 4;
}
/* IMDV (AE, primary) -- Order Code 9.20, "Integer remainder divide".
 *
 * SFL.md 11.4 gives 9.20 as "Integer remainder divide"; it was a timing stub,
 * bumping the beat count and computing nothing, so a remainder operation
 * silently produced 0.
 *
 * THE EFFECT WAS SETTLED, NOT LEFT OPEN.  A previous session found the handler
 * computing ACC = ACC % Op with nothing in TOS -- the instruction's TITLE's
 * reading -- and, because the Order Code's own section 9.20 had not been read,
 * deliberately backed the effect-column implementation out and recorded the
 * disagreement rather than reversing five tests on the strength of a
 * transcription.  Fig 49 (ocp.pdf p124, sheet 9.23) is a primary source and it
 * agrees with the effect column, so the quotient now goes to ACC and the
 * remainder to TOS, and those five checks were rewritten rather than preserved
 * (tests/mmu_tlb_test.c:test_integer_remainder).  The comment this replaces
 * described the pre-fix handler and went with it.
 *
 * Note what this is NOT: IRDV (AC, 9.19) is the "Integer reverse divide",
 * operand / ACC, and IDV (AA, 9.18) is ACC / operand.  The three sit adjacent
 * in the manual and the opcode matrix and have each been wrong at different
 * times.
 *
 * The divisor is a VALUE and comes through arith_operand_wide(), so an 18-bit
 * -1 really is -1 at every ACS.  A literal -1 gives a remainder of 0 for every
 * ACC, where the raw 16-bit operand gave 65535 % ACC. */
static void op_imdv(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xAE)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t d_raw;
    if (!arith_operand_wide(sys, operand, acs, &d_raw)) return;
    /* 9.20: "the dividend, divisor and remainder are signed integers with length ACS",
     * so all three are ACS wide and the remainder pushed on the stack is too. */
    int64_t d = arith_operand_sx(sys, acs, d_raw);    /* the divisor */
    if (d == 0) { zero_divide(sys, "IMDV"); return; }
    int64_t n = arith_operand_sx(sys, acs, dec_acc_get(sys, acs));  /* the dividend */
    /* Fig 49 (ocp.pdf p124, sheet 9.23) settles what used to be a standing
     * disagreement in this project:
     *
     *     REMAINDER DIVIDE (IMDV) (#AE)   ACC' = ACC/Op;
     *                                      TOS  = Remainder
     *                                      set CC
     *
     * The handler had ACC = ACC % Op -- the REMAINDER in the accumulator, and
     * nothing in TOS.  SFL.md 11.4 gives the same effect as Fig 49 ("ACC' =
     * ACC/OP, TOS' = rem"), and five checks in the test file asserted the
     * opposite, citing the instruction's TITLE, "Integer remainder divide",
     * rather than its effect column.  So the tests were not wrong by accident:
     * they encoded a reading nobody had checked against the source, and a
     * deliberate blank was left at the assertion site because the two halves of
     * the project disagreed.  Fig 49 is the primary source and it agrees with
     * the effect column, so the quotient goes to ACC.
     *
     * §9.20 (ocp.pdf p125, sheet 9.24) adds that the remainder is "stacked",
     * and that this is why SF moves: "as a result of stacking the remainder SF
     * is incremented".  The sheet does not say BY how much, and that gap is
     * filled by the rest of chapter 5 rather than by guesswork -- §5.8 says
     * "by ACS", §7.2 says "by 1 word" for a 32-bit register, and §9.20 says all
     * three quantities are "signed integers with length ACS".  The item being
     * pushed is therefore ACS wide, so SF advances by ACS words.
     */
    int64_t q, rem;
    if (d == -1 && (acs == 2 ? (n == INT64_MIN) : (n == INT32_MIN))) {
        /* The one overflowing division, at the instruction's own width.  §9.18 states
         * the rule for the pair: overflow on -2^31 (or -2^63) / -1 leaves ACC unaltered
         * and sets OV. */
        sys->cpu->PSR |= PSR_OV;
        q = n; rem = 0;
    } else {
        q = n / d;
        rem = n % d;
    }
    dec_acc_put(sys, acs, (uint64_t)q);              /* ACC' = ACC/Op */
    /* A 64-bit item is on the stack MOST significant word first (as for STD/SLSD), so that `LSS %TOS` afterwards
     * pops the LOW word.  CHOPSUPE's TIMEEVAL relies on it: IDV 1000000; IMDV 86400 at ACS 64, then
     * `LSS %TOS; ST DAYSECS`. */
    if (acs == 2) {
        cpu_stack_put(sys, 0, (uint32_t)((uint64_t)rem >> 32));
        cpu_stack_put(sys, 4, (uint32_t)rem);
    } else {
        cpu_stack_put(sys, 0, (uint32_t)rem);         /* the remainder goes on the stack */
    }
    sys->cpu->SF += acs * 4u;                          /* stacking it */
    /* CC from the REMAINDER and the DIVISOR, not from ACC: Fig 49's first value
     * is the remainder.  Remainder = 0 reports 0 whatever the divisor's sign. */
    cpu_set_cc(sys, (rem == 0) ? 0u : cc_sign_pair(rem, d));
    sys->master_beats += 4;
}

static void op_iad(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* Operand length is ACS (9.1), so at ACS = 2 this is a 64-bit add into a 64-bit
     * accumulator and the carry reaches ACC_HI.  It used to add 32 bits into ACC's
     * low word, which discarded the operand's high half and every carry. */
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xE0)) return;   /* 13.0: no 128-bit accumulator */
    uint64_t raw;
    if (!arith_operand_wide(sys, operand, acs, &raw)) return;
    if (acs == 2) {
        uint64_t a = dec_acc_get(sys, acs);
        uint64_t r = a + arith_operand_zx(acs, raw);   /* 9.1: zero-extend on the left */
        dec_acc_put(sys, acs, r);
        /* Unsigned overflow cannot happen at 64 bits from a 64-bit add. */
        sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    } else {
        sys->cpu->ACC += (uint32_t)raw;
    }
    update_psr_flags(sys, sys->cpu->ACC);
    sys->master_beats += 4;
}
static void op_isb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    uint8_t acs = cpu_get_acs(sys);
    if (!int_acs_ok(sys, acs, 0xE2)) return;
    uint64_t raw;
    if (!arith_operand_wide(sys, operand, acs, &raw)) return;
    if (acs == 2) {
        uint64_t a = dec_acc_get(sys, acs);
        uint64_t b = arith_operand_zx(acs, raw);
        uint64_t r = a - b;
        dec_acc_put(sys, acs, r);
        if (((a ^ b) & (a ^ r)) >> 63)
            sys->cpu->PSR |= PSR_OV;
        else
            sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        int64_t sr = (int64_t)r;
        cpu_set_cc(sys, (sr == 0) ? 0u : ((sr < 0) ? 1u : 2u));
    } else {
        int64_t result = (int64_t)(int32_t)sys->cpu->ACC - (int64_t)(int32_t)(uint32_t)raw;
        sys->cpu->ACC = (uint32_t)result;
        if (result > (int64_t)INT32_MAX || result < (int64_t)INT32_MIN)
            sys->cpu->PSR |= PSR_OV;
        else
            sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        update_psr_flags(sys, sys->cpu->ACC);
    }
    sys->master_beats += 4;
}
static void op_inc(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand; sys->cpu->ACC++; update_psr_flags(sys, sys->cpu->ACC); sys->master_beats += 2;
}
    static void op_lctb(system_t *sys, uint8_t reg, uint32_t operand) { (void)reg; (void)operand; sys->master_beats += 2; }
static void op_purge_tlb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand; tlb_flush(sys); sys->master_beats += 8;
}
/* MODD (16) -- Order Code 8.8, ocp.pdf p93 sheet 8.16, Fig 41 on p95.
 *
 *   Operand length : 32 bits
 *   Description: If DR contains a Vector, String or Code descriptor (ie type 0
 *     with valid size code, type 1, type 2 or type 3; subtypes 32 or 33), the
 *     operand is added to the address field of DR and subtracted from the
 *     bound/length field, carry out of the address field is ignored and bits 0-7
 *     of DR are unaltered (see Notes below).
 *     If DR contains an Escape descriptor, the escape mechanism is invoked (so
 *     that the required descriptor may be substituted in DR before being
 *     modified).
 *     If the descriptor in DR is type 0 with an invalid code, or System Call, or
 *     type 3 with an undefined subtype number, a program error interrupt occurs.
 *   Indirect address forms are not permitted.
 *   Notes: a) If the descriptor is type 0 or 2 and USC is not set, or type 3
 *     subtype 32 or 33, the operand is scaled appropriately before addition to the
 *     address field.  If the descriptor is type 0 with size code 0, the least
 *     significant 3 bits of the operand are ignored because of the scaling
 *     operation.
 *     b) If the operand, regarded as unsigned i.e. positive, is not less than the
 *     original contents of the bound/length field, only the least significant 24
 *     bits of the difference are left in that field.
 *
 * "SCALED APPROPRIATELY" IS §2.1's USC RULE, not a guess: p32 sheet 2.2 says
 * "when a modifier is added to the address field it is scaled according to the
 * size field: 1, 2, 3 and 4 places up for 16, 32, 64 and 128 bits, respectively,
 * and 3 places down (logically) for 1 bit".  Size code 3 (8 bits) is absent from
 * that list, and 8-bit items are one byte, so it scales by one place -- no shift
 * at all.  Type 1 does not scale: §2.2 says of a string descriptor "Modifications
 * are not scaled or checked."
 *
 * NOTE (b) IS THE 24-BIT WRAP, stated as a special case.  Bound/Length is bits
 * 8-31, i.e. exactly 24 bits, so subtracting an operand at least as large as the
 * bound leaves the difference mod 2^24 -- which is what the note describes --
 * and the negative-modifier case is covered by the same subtraction.  There is no
 * separate "not less than" test to write.
 *
 * "INVALID CODE" IS CODES 1 AND 2.  §2.1's table numbers 1 bit as 0 and then
 * jumps to 8 bits as 3, so 1 and 2 are the 2-bit and 4-bit sizes; nothing in this
 * machine addresses a 2- or 4-bit item, and every sheet that tests a size code
 * tests for the byte-and-wider ones.  Recorded rather than assumed silently: if
 * codes 1 and 2 turn out to be legal 2-bit/4-bit descriptors, the change is one
 * line in desc_size_is_valid().
 *
 * THE TYPE 3 SUBTYPE FIELD IS THE ONE UNSPECIFIED THING HERE.  §2.4 says "Bits 2-7
 * define a subtype number" and lists 32/33/35/37/40/41/63, but no figure draws
 * the field, so whether bit 2 is its low or high bit is not stated.  It is read
 * here the same way as the TYPE and SIZE fields -- lowest-numbered bit first --
 * which is the ruling §2.3's `10` and §2.2's `011` each force independently, and
 * which makes a subtype's value the number the manual names.  Under the other
 * reading every live subtype would need bit 7 set instead; nothing distinguishes
 * them and the choice is recorded rather than buried.
 *
 * THE ESCAPE PATH IS NOT MODELLED AND SAYS SO.  §2.4's escape descriptor
 * "bypasses normal instruction sequencing rules": using one makes a branch out of
 * sequence occur, with bits 32-63 holding the address of a word whose contents go
 * to PC.  There is no such mechanism in this emulator, and substituting a
 * descriptor is what the sheet says the mechanism DOES -- so MODD cannot do
 * anything correct to an escape descriptor.  It reports and leaves DR alone
 * rather than inventing a substitution or taking a trap the sheet does not list
 * (§8.8's program errors are the three named cases and escape is not one of
 * them). */
#define DESC_SUBTYPE(dr) ((uint8_t)(((dr) >> 24) & 0x3Fu))     /* bits 2-7, ordinary weight */
#define DESC_SUBTYPE_CODE_BOUNDED 32u
#define DESC_SUBTYPE_CODE_UNBOUNDED 33u
#define DESC_SUBTYPE_SYSTEM_CALL   35u
#define DESC_SUBTYPE_ESCAPE        37u

static bool desc_size_is_valid(uint8_t sz) { return sz == 0u || (sz >= 3u && sz <= 7u); }

/* §2.1's USC scaling rule, as a signed displacement. */
/* Scale a modifier by its descriptor's size field, and return it as the UNSIGNED
 * 32-bit quantity op_modd adds into DR_HI.
 *
 * The multiplies are done unsigned and converted back.  `mod * 16` on an int32_t is
 * signed overflow once mod reaches 2^27, which is undefined behaviour -- so gcc was
 * entitled to return anything at all, and the result is added to a register whose
 * whole purpose is the low 32 bits of a wider quantity (the caller notes "carry out
 * ignored"), so the arithmetic is meant to WRAP.  Doing it in uint32_t says so
 * instead of leaving it to the optimiser.
 *
 * Case 0 keeps a SIGNED shift: "3 places down" on a two's-complement modifier must
 * carry the sign down, and a logical shift would not.  Signed right shift of a
 * negative is implementation-defined rather than undefined, and gcc's is arithmetic;
 * it is spelled out here because the distinction matters and the unsigned multiply
 * above does not cover it. */
static uint32_t modd_scaled(int32_t mod, uint8_t sz)
{
    switch (sz) {
        case 0: return (uint32_t)(mod >> 3);   /* 3 places down, arithmetic */
        case 3: return (uint32_t)mod;          /* 8 bits: one byte, no shift */
        case 4: return (uint32_t)mod * 2u;     /* 16 bits: 1 place up   */
        case 5: return (uint32_t)mod * 4u;     /* 32 bits: 2 places up */
        case 6: return (uint32_t)mod * 8u;     /* 64 bits: 3 places up */
        case 7: return (uint32_t)mod * 16u;    /* 128 bits: 4 places up */
        default: return (uint32_t)mod;          /* codes 1-2 are program errors */
    }
}

static void op_modd(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    /* "Indirect address forms are not permitted" -- 12.8/12.2 is the cross
     * reference the 12.2 sub-item uses for this class of error. */
    switch (sys->cpu->insn_form) {
        case ADDR_LNB_INDIRECT: case ADDR_LNB_INDIRECT_B:
        case ADDR_XNB_INDIRECT: case ADDR_XNB_INDIRECT_B:
        case ADDR_PC_INDIRECT:  case ADDR_PC_INDIRECT_B:
        case ADDR_CTB_INDIRECT: case ADDR_CTB_INDIRECT_B:
        case ADDR_TOS_INDIRECT: case ADDR_TOS_INDIRECT_B:
        case ADDR_B_INDIRECT:   case ADDR_B_INDIRECT_B:
        case ADDR_IS:           case ADDR_ISB:
            fprintf(stderr, "[CPU] MODD 16 indirect: 8.8 states 'Indirect address "
                    "forms are not permitted' (12.8/12.2) -- DR unchanged\n");
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return;
        default: break;
    }
    uint32_t mod_raw;
    if (!arith_operand(sys, operand, &mod_raw)) return;
    int32_t mod = (int32_t)mod_raw;
    uint8_t  t   = desc_type(sys);
    uint8_t  sz  = desc_size(sys);
    uint32_t sub = DESC_SUBTYPE(sys->cpu->DR);

    switch (t) {
        case 0:                                   /* vector */
            if (!desc_size_is_valid(sz)) {
                fprintf(stderr, "[CPU] MODD 16: DR is a type 0 descriptor with "
                        "size code %u, which 8.8 calls an invalid code -- DR "
                        "unchanged\n", sz);
                cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
                return;
            }
            break;
        case 1: break;         /* string: not scaled */
        case 2: break;         /* descriptor descriptor */
        case 3:                                   /* miscellaneous, by subtype */
            if (sub == DESC_SUBTYPE_ESCAPE) {
                fprintf(stderr, "[CPU] MODD 16: DR is an ESCAPE descriptor "
                        "(subtype 37).  8.8 invokes the escape mechanism, which "
                        "this machine does not have -- DR unchanged, and the "
                        "instruction has had no effect.\n");
                return;
            }
            if (sub == DESC_SUBTYPE_SYSTEM_CALL) {
                fprintf(stderr, "[CPU] MODD 16: DR is a System Call descriptor "
                        "(subtype 35), which 8.8 makes a program error -- DR "
                        "unchanged\n");
                cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
                return;
            }
            if (sub != DESC_SUBTYPE_CODE_BOUNDED && sub != DESC_SUBTYPE_CODE_UNBOUNDED) {
                fprintf(stderr, "[CPU] MODD 16: DR is a type 3 descriptor with "
                        "undefined subtype %u -- DR unchanged\n", sub);
                cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
                return;
            }
            break;
        default:
            fprintf(stderr, "[CPU] MODD 16: DR type %u is not modifiable\n", t);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return;
    }

    /* Scale only where §2.1 says to: type 0 and 2 with USC clear, and the two
     * code subtypes, whose modifier §2.4 says "is multiplied by 2". */
    /* Unsigned throughout, for the reason modd_scaled() gives: this is the low 32 bits
     * of a wider quantity added into DR_HI with the carry ignored, so the arithmetic
     * wraps BY DESIGN -- and `mod * 2` on an int32_t is signed overflow, and therefore
     * undefined behaviour, from 2^30 upwards. */
    uint32_t scaled;
    if (t == 3)                                   scaled = (uint32_t)mod * 2u;
    else if ((t == 0 || t == 2) && !(sys->cpu->DR & DESC_USC_BIT)) scaled = modd_scaled(mod, sz);
    else                                          scaled = (uint32_t)mod;

    uint32_t bound = DESC_BOUND(sys->cpu->DR);          /* 24 bits: note (b) */
    sys->cpu->DR    = (sys->cpu->DR & 0xFF000000u)       /* bits 0-7 unaltered */
                   | ((bound - (uint32_t)mod) & 0xFFFFFFu);
    sys->cpu->DR_HI = sys->cpu->DR_HI + scaled;            /* carry out ignored */
    /* No tlb_flush() here, and the omission is deliberate.  mmu_translate_impl()
     * translates from the VIRTUAL address through the LST and never consults DR,
     * so moving DR_HI simply produces a different virtual address on the next
     * (DR+N) access, which misses in the TLB on its own.  DR's Bound/Length, USC
     * and Size fields are not enforced by this MMU at all -- see ORDER-CODE.md --
     * so there is nothing cached that MODD could have invalidated. */
    sys->master_beats += 2;
}

/* RSC (F8) -- "real scale" / rescale the exponent.  Order Code 9.6, and the
 * primary source is now readable: the SFL manual chapter 15 sheet is at
 * dev/ocr/pg-155.txt (6413/0).  It reads in full:
 *
 *     F8  RSC (real scale)
 *     Type: Primary, length 16 or 32 bits, see section 6.3.5
 *     Terminal operand length: 32
 *     Permissible ACS: 32, 64 or 128
 *     Effect on registers: OV Cleared unless overflow occurs
 *     Program errors: 1 operand addressing errors, 2 floating-point overflow
 *                     (maskable), 3 floating-point underflow (maskable)
 *
 *     Summary
 *     The least significant 8 BITS of the terminal operand, treated as a signed
 *     integer (i), are added to the characteristic of the floating-point number
 *     in ACC, which is then NORMALISED.  The contents of ACC are thus effectively
 *     multiplied by 16^i.  RSC may be used with a zero terminal operand to
 *     normalise any floating-point number.
 *
 *     Description
 *     If the fractional part of the number in ACC is zero, a true zero result is
 *     generated.  If the fraction is not zero and, after adding i and
 *     normalising, the characteristic exceeds 127, overflow occurs.  Similarly,
 *     if the characteristic becomes negative, underflow occurs and the result is
 *     true zero.
 *
 * THREE THINGS the previous attempt got wrong, all of them now settled by the
 * sheet rather than inferred:
 *
 *   1. IT IS AN EXPONENT ADD, NOT A FRACTION SHIFT.  "i ... added to the
 *      CHARACTERISTIC ... effectively multiplied by 16^i."  The first version of
 *      this handler read the count like a shift and moved the FRACTION by 4*i
 *      bits, which changes the mantissa and not the exponent -- a different
 *      instruction.  The fraction is untouched by i; it is only NORMALISED.
 *   2. i IS 8 BITS, NOT 7.  "The least significant 8 bits ... treated as a signed
 *      integer."  shift7_count() reads 7 and sign-extends from bit 6, which is the
 *      USH/ISH field (9.26/9.15) and a different field width.  i here is a whole
 *      signed byte, so its range is -128..+127 and the count >> 2 at ACS = 64 was
 *      the symptom of reading the wrong field.
 *   3. OPERAND LENGTH IS 32 REGARDLESS OF ACS.  The sheet says "Terminal operand
 *      length: 32" where RDV's is "1/2 ACS" (9.4) and RAD's is "acs" (9.5).  So
 *      the operand is a full 32-bit read through arith_operand(), not the 16-bit
 *      short form, and not 1/2 ACS either -- SFL.md line 690's "RSC has one of 1/2
 *      ACS" is a transcription slip, contradicted by its own line 1220.
 *
 * Overflow wraps rather than clamping: 9.5 RAD's precedent ("the result then has
 * a normalised fraction and a CHARACTERISTIC 128 LESS than it should be") applies
 * to the whole real-arithmetic chapter, and fp_pack() masks the characteristic to
 * 7 bits, so passing the out-of-range c through it produces exactly that.
 */
/* CHAPTER 9'S REAL GROUP, working on ACC at 32, 64 or 128 bits; the arithmetic is in hexfp.h.  ACC holds the most
 * significant word, then ACC_HI, ACC_Q2, ACC_Q3.  ACS codes 1, 2, 3 are those three widths. */
static void fp_acc_read(const system_t *sys, uint32_t w[4])
{
    w[0] = sys->cpu->ACC; w[1] = sys->cpu->ACC_HI; w[2] = sys->cpu->ACC_Q2; w[3] = sys->cpu->ACC_Q3;
}
static void fp_acc_write(system_t *sys, unsigned acs, const uint32_t w[4])
{
    sys->cpu->ACC = w[0];
    if (acs >= 2) sys->cpu->ACC_HI = w[1];
    if (acs == 3) { sys->cpu->ACC_Q2 = w[2]; sys->cpu->ACC_Q3 = w[3]; }
}
static hfp_t fp_acc(const system_t *sys, unsigned acs)
{
    uint32_t w[4];
    fp_acc_read(sys, w);
    return hfp_unpack(w, acs);
}
static bool fp_acs_ok(system_t *sys, uint8_t acs, const char *name)
{
    if (acs >= 1 && acs <= 3) return true;
    fprintf(stderr, "[CPU] %s with ACS = %u -- ACC unchanged\n", name, acs);
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
    return false;
}
/* The terminal operand of length code `len` (1, 2, 3).  False if it is not in store (the interrupt is taken). */
static bool fp_operand(system_t *sys, uint32_t operand, unsigned len, hfp_t *out)
{
    uint32_t w[4] = { 0, 0, 0, 0 };
    if (len < 3) {
        uint64_t v;
        if (!arith_operand_wide(sys, operand, (uint8_t)len, &v)) return false;
        if (len == 2) { w[0] = (uint32_t)(v >> 32); w[1] = (uint32_t)v; } else w[0] = (uint32_t)v;
    } else if (sys->cpu->insn_form == ADDR_LITERAL || sys->cpu->insn_form == ADDR_UNASSIGNED) {
        const uint32_t v = (uint32_t)literal_operand_signed(sys);
        w[0] = w[1] = w[2] = (v & 0x80000000u) ? ~0u : 0u;
        w[3] = v;
    } else {
        const uint32_t phys = mmu_translate_check(sys, insn_operand_addr(sys, operand));
        if (phys == ~0u) return false;
        for (uint32_t i = 0; i < 4; i++) {
            const uint32_t p = i ? pword(sys, phys, i, MEM_ACCESS_READ) : phys;
            if (p == ~0u) return false;
            w[i] = mem_read32_phys(sys, p);
        }
    }
    *out = hfp_unpack(w, len);
    return true;
}
static void fp_result(system_t *sys, unsigned acs, hfp_t r, bool ovf)
{
    uint32_t w[4];
    hfp_pack(r, acs, w);
    cpu_set_acs(sys, (uint8_t)acs);
    fp_acc_write(sys, acs, w);
    if (ovf) sys->cpu->PSR |= PSR_OV; else cpu_clear_ov(sys);
    sys->master_beats += 5;
}

/* RSC F8 (9.6): add the signed least significant byte of the 32-bit operand to the characteristic; normalise. */
static void op_rsc(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    const uint8_t acs = cpu_get_acs(sys);
    if (!fp_acs_ok(sys, acs, "RSC")) return;
    uint32_t raw;
    if (!arith_operand(sys, operand, &raw)) return;
    hfp_t a = fp_acc(sys, acs);
    bool ovf = false;
    a.c += (int8_t)(raw & 0xFFu);
    fp_result(sys, acs, hfp_normalise(a, hfp_digits(acs), &ovf), ovf);
}

/* RAD F0, RSB F2, RRSB F4 (9.3, 9.4). */
static void fp_add_sub(system_t *sys, uint32_t operand, bool negate_op, bool negate_acc, const char *name)
{
    const uint8_t acs = cpu_get_acs(sys);
    if (!fp_acs_ok(sys, acs, name)) return;
    hfp_t o;
    if (!fp_operand(sys, operand, acs, &o)) return;
    hfp_t a = fp_acc(sys, acs);
    if (negate_op) o.neg = !o.neg;
    if (negate_acc) a.neg = !a.neg;
    bool ovf = false;
    fp_result(sys, acs, hfp_add(a, o, hfp_digits(acs), &ovf), ovf);
}
static void op_rad(system_t *sys, uint8_t reg, uint32_t operand)    { (void)reg; fp_add_sub(sys, operand, false, false, "RAD"); }
static void op_rsb_op(system_t *sys, uint8_t reg, uint32_t operand) { (void)reg; fp_add_sub(sys, operand, true, false, "RSB"); }
static void op_rrsb(system_t *sys, uint8_t reg, uint32_t operand)   { (void)reg; fp_add_sub(sys, operand, false, true, "RRSB"); }

/* RMY FA (9.7) and RMYD FC (9.8: the exact product, ACS doubled). */
static void fp_multiply(system_t *sys, uint32_t operand, bool doubled, const char *name)
{
    const uint8_t acs = cpu_get_acs(sys);
    if (!fp_acs_ok(sys, acs, name)) return;
    if (doubled && acs == 3) {
        fprintf(stderr, "[CPU] %s with ACS = 128 is a program error -- ACC unchanged\n", name);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    hfp_t o;
    if (!fp_operand(sys, operand, acs, &o)) return;
    const unsigned out = acs + (doubled ? 1u : 0u);
    bool ovf = false;
    fp_result(sys, out, hfp_multiply(fp_acc(sys, acs), o, hfp_digits(acs), hfp_digits(out), &ovf), ovf);
}
static void op_rmy(system_t *sys, uint8_t reg, uint32_t operand)  { (void)reg; fp_multiply(sys, operand, false, "RMY"); }
static void op_rmyd(system_t *sys, uint8_t reg, uint32_t operand) { (void)reg; fp_multiply(sys, operand, true, "RMYD"); }

/* RDV BA, RRDV BC (reverse) and RDVD BE (half-length divisor and quotient; ACS halved). */
static void fp_divide(system_t *sys, uint32_t operand, bool reverse, bool halve, const char *name)
{
    const uint8_t acs = cpu_get_acs(sys);
    if (!fp_acs_ok(sys, acs, name)) return;
    if (halve && acs == 1) {
        fprintf(stderr, "[CPU] %s with ACS = 32 is a program error -- ACC unchanged\n", name);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    const unsigned len = halve ? acs - 1u : acs;
    hfp_t o;
    if (!fp_operand(sys, operand, len, &o)) return;
    const hfp_t a = fp_acc(sys, acs);
    const hfp_t num = reverse ? o : a, den = reverse ? a : o;
    if (den.f == 0u) {
        cpu_clear_ov(sys);
        zero_divide(sys, name);
        return;
    }
    bool ovf = false;
    const hfp_t q = hfp_divide(num, hfp_digits(reverse ? len : acs), den, hfp_digits(reverse ? acs : len),
                               hfp_digits(len), &ovf);
    fp_result(sys, len, q, ovf);
}
static void op_rdv(system_t *sys, uint8_t reg, uint32_t operand)  { (void)reg; fp_divide(sys, operand, false, false, "RDV"); }
static void op_rrdv(system_t *sys, uint8_t reg, uint32_t operand) { (void)reg; fp_divide(sys, operand, true, false, "RRDV"); }
static void op_rdvd(system_t *sys, uint8_t reg, uint32_t operand) { (void)reg; fp_divide(sys, operand, false, true, "RDVD"); }

/* RCP F6 (9.5): CC 0 equal, 1 ACC less than the operand, 2 ACC greater.  ACC unchanged. */
static void op_rcp(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    const uint8_t acs = cpu_get_acs(sys);
    if (!fp_acs_ok(sys, acs, "RCP")) return;
    hfp_t o;
    if (!fp_operand(sys, operand, acs, &o)) return;
    const int c = hfp_compare(fp_acc(sys, acs), o, hfp_digits(acs));
    cpu_set_cc(sys, c == 0 ? 0u : c < 0 ? 1u : 2u);
    sys->master_beats += 5;
}

/* FLT A8: the signed integer in ACC (32 or 64 bits) becomes a real of twice the width, scaled by 16 to the power of
 * the operand's least significant byte. */
static void op_flt(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    const uint8_t acs = cpu_get_acs(sys);
    if (acs != 1 && acs != 2) {
        fprintf(stderr, "[CPU] FLT with ACS code %u is a program error -- ACC unchanged\n", acs);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    const int64_t n = acs == 1 ? (int64_t)(int32_t)sys->cpu->ACC
                               : (int64_t)(((uint64_t)sys->cpu->ACC << 32) | sys->cpu->ACC_HI);
    const unsigned out = acs + 1u, nd = hfp_digits(out);
    hfp_t r = hfp_zero();
    bool ovf = false;
    if (n != 0) {                         /* for zero the operand is ignored */
        uint32_t raw;
        if (!arith_operand(sys, operand, &raw)) return;
        r.neg = n < 0;
        r.f   = (hfp_u128)(n < 0 ? 0u - (uint64_t)n : (uint64_t)n) << (acs == 1 ? 24 : 48);
        r.c   = (acs == 1 ? 72 : 80) + (int8_t)(raw & 0xFFu);
        r = hfp_normalise(r, nd, &ovf);
    }
    fp_result(sys, out, r, ovf);
}

/* FIX B8 (sheets pg-046/047): split the real in ACC.  The unbiased exponent, counted from the END of the fraction
 * (C - 70 at 32 bits, C - 78 above), is stored in the 32-bit location the operand names; the signed fraction is left
 * in ACC as an integer.  At 128 bits ACS becomes 64, the low 14 digits are lost and CC says what they were. */
static void op_fix(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    const uint8_t acs = cpu_get_acs(sys);
    if (!fp_acs_ok(sys, acs, "FIX")) return;
    const hfp_t a = fp_acc(sys, acs);
    const bool to_b = sys->cpu->insn_form == ADDR_B;     /* `FIX %B`: the number printing of the subsystem */
    const uint32_t phys = to_b ? 0u : mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) return;
    const unsigned out = acs == 3 ? 2u : acs;
    uint64_t f = (uint64_t)(acs == 3 ? a.f >> 56 : a.f);
    const uint64_t lost = acs == 3 ? (uint64_t)a.f & 0x00FFFFFFFFFFFFFFull : 0u;
    int32_t exponent = 0;
    if (a.f == 0u) f = 0u;
    else {
        exponent = a.c - (acs == 1 ? 70 : 78);
        if (a.neg) f = 0u - f;
    }
    if (to_b) sys->cpu->B = (uint32_t)exponent;
    else { mem_write32_xlated(sys, phys, (uint32_t)exponent); store_advance_frame_if_top_of_stack(sys, 1); }
    cpu_set_acs(sys, (uint8_t)out);
    if (out == 2) { sys->cpu->ACC = (uint32_t)(f >> 32); sys->cpu->ACC_HI = (uint32_t)f; }
    else sys->cpu->ACC = (uint32_t)f;
    if (a.f == 0u)    cpu_set_cc(sys, 0u);
    else if (acs == 3) cpu_set_cc(sys, lost == 0u ? 0u : lost < 0x0080000000000000ull ? 1u : 2u);
    else if (acs == 2) cpu_set_cc(sys, 0u);
    sys->master_beats += 5;
}


static void op_inct(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    if (!inct_tdec_operand_ok(sys, 0x56)) return;
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) return;
    uint32_t ov0 = mem_read32_phys(sys, phys), nv = ov0 + 1u;
    mem_write32_xlated(sys, phys, nv);
    inct_tdec_set_cc(sys, (int32_t)nv);        /* the RESULT, per 11.2 */
    /* "The original value of the operand is left in ACC" (Order Code 11.2 summary, pg-059; the Director's DISC USE COUNT
     * does `*INCT/TDEC; *ST_C` and reads it back).  OV unaltered. */
    sys->cpu->ACC = ov0; sys->cpu->ACC_HI = 0; /* ACS unchanged (a 64-bit ACC is zero-extended below) */
    if (cpu_get_acs(sys) == 2) { sys->cpu->ACC = 0; sys->cpu->ACC_HI = ov0; }
    sys->master_beats += 4;
}
static void op_tdec(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    if (!inct_tdec_operand_ok(sys, 0x54)) return;
    uint32_t phys = mmu_translate_write(sys, insn_operand_addr(sys, operand));
    if (phys == ~0u) return;
    uint32_t v  = mem_read32_phys(sys, phys);
    uint32_t nv = v - 1u;
    inct_tdec_set_cc(sys, (int32_t)v);           /* the ORIGINAL value, per 11.2 */
    mem_write32_xlated(sys, phys, nv);
    /* "The original value of the operand is left in ACC" (pg-182); OV unaltered. */
    sys->cpu->ACC = v; sys->cpu->ACC_HI = 0; /* ACS unchanged */
    if (cpu_get_acs(sys) == 2) { sys->cpu->ACC = 0; sys->cpu->ACC_HI = v; }
    sys->master_beats += 4;
}
static void op_expa(system_t *sys, uint8_t reg, uint32_t operand);
static void op_coma(system_t *sys, uint8_t reg, uint32_t operand);

/* EXP 0x96 and COM 0xB6 were the SECONDARY forms of EXPA 0x88 and COMA 0x98 -- the
 * 1900/2900 character bridge, once in the primary format and once in the secondary
 * store-to-store format -- and THEY ARE DELETED.
 *
 * They used to be implemented here, by delegating to `coma_exp_convert()`.  That was
 * justified on the strength of PSD 2.5.1 section 6.1's format census, "16 secondary
 * format instructions (store-to-store)", which matches this file's sixteen
 * registrations exactly -- Appendix 1 lists only fourteen, and the two extras were
 * these.  **That justification was wrong, and the reason is in the same document.**
 * PSD 2.5.1 sheet 15, revision history:
 *
 *     Issue 5/1 introduces the following changes:-
 *     (a) Deletion of COM and EXP
 *
 * So section 6.1's census is STALE -- it was not decremented when the two functions
 * were removed, and the PSD in this repository is issue 6/0, well after 5/1.  A
 * census that contradicts its own document's revision history is not evidence of
 * anything, and building an instruction on one is exactly the failure this project
 * exists to prevent.
 *
 * The Order Code agrees with the deletion, independently and without any revision
 * history: its Appendix 1 index lists fourteen secondary functions and neither
 * appears, and neither mnemonic occurs anywhere in its text -- searching all 202
 * pages for the two three-letter words returns only ordinary English ("come",
 * "Deviation from", "the com-parison").  What the Order Code defines instead is
 * §11.1's COMA/EXPA, and PSD 2.5.1 reproduces that same sheet as its own section
 * 8.4, "Bridgeware Instruction": *"Two instructions are provided for converting 6
 * bit data to or from 8 bit data."*  **Two**, not four.
 *
 * So the correct behaviour is Order Code 12's program error, "Instruction function is
 * illegal or unassigned" -- which is also exactly what a pre-5/1 program gets on a
 * machine at this issue level.  That is a great deal better than the delegation this
 * used to do: the delegation produced a correct-looking character conversion where
 * the hardware faults, so a program would silently believe a 1900 bridge had worked
 * when it had never run.
 *
 * What is NOT the reason: neither is the absence of an instruction sheet.  Both
 * functions' effects were fully determined -- the conversion is the one COMA and
 * EXPA perform -- and the objection is specifically that the function codes are not
 * assigned in the architecture these documents describe.
 *
 * A note on the correction itself, because it is the shape of the mistake worth
 * remembering: the format census was a *count* that matched, which felt like
 * corroboration, and it was checked against nothing.  A number agreeing with a
 * number is not two sources agreeing; it is one number agreeing with another number,
 * and the second one had no reason to be current.  The revision history was four
 * pages away in the same document.
 */
static void op_exp(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    fprintf(stderr, "[CPU] EXP 96 is a DELETED function code.  PSD 2.5.1 sheet 15, "
            "revision history: 'Issue 5/1 introduces the following changes: (a) "
            "Deletion of COM and EXP'.  The Order Code agrees -- its Appendix 1 index "
            "lists 14 secondary functions and neither is among them, and neither "
            "mnemonic appears anywhere in the Order Code's text.  A program that "
            "issues one now takes the program error Order Code 12 lists as "
            "'Instruction function is illegal or unassigned'.\n");
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
    sys->master_beats += 2;
}
static void op_com(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    fprintf(stderr, "[CPU] COM B6 is a DELETED function code -- see the note on "
            "op_exp.  It was the secondary store-to-store spelling of the 1900 "
            "character bridge; COMA 98 replaced it.  Program error.\n");
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
    sys->master_beats += 2;
}
/* ==========================================================================
 * CHAPTER 10, STORE-TO-STORE -- ocp.pdf pp146-176, sheets 10.1-10.31.
 * ==========================================================================
 *
 * All fourteen of these used to be `cpu_report_unimplemented` no-ops, and this
 * block is the shared machinery they all needed rather than fourteen separate
 * gaps.  The four "standard checks" of 10.2 are listed once, here, exactly as
 * p148 states them:
 *
 *   1) DR must contain a type 0 or type 1 descriptor with size code 3, or an
 *      escape descriptor, else see 12.6/10.6.
 *   2) When L = n + 1 (literal), L < (length field of DR) else see 12.7/11.0.
 *   3) When ACC contains a descriptor, it must be of the correct type (type 0 or
 *      1 with size code 3, except for Table check and Table translate), and
 *      ACS = 64 bits ..., else see 12.6/10.7 or 8.
 *   4) When the (ACC) string is processed left to right, and the instruction is
 *      16 bits long, (length field of descriptor in ACC) >= L, else see
 *      12.7/11.2.
 *
 * "SIZE CODE 3" IS THE 8-BIT, ONE-BYTE SIZE, and that was only decidable once
 * the descriptor field weighting was settled (see the ruling above desc_type):
 * section 2.2's canonical type 1 row draws Size as `011` and section 10.2's "size
 * code 3" is that same pattern, while ordinary weighting would make it code 6.
 *
 * THE INSTRUCTION FORMAT IS fig 12, p26 sheet 1.8, not the primary format:
 *
 *      bits 31-25  function
 *          bit 24  h  -- 0: L = n + 1    1: L = the length field of DR
 *      bits 22-16  n  -- unsigned, only when h = 0
 *          bit 23  q  -- 0: 16-bit form  1: 32-bit form
 *      bits 15- 8  MASK       (32-bit form only)
 *      bits  7- 0  LITERAL/FILLER  (32-bit form only)
 *
 * `q` is the same bit cpu_insn_is32() tests for a secondary word, so the two
 * never disagree.  Which of MASK and LITERAL/FILLER a given instruction actually
 * reads is fig 53 on p150, sheet by sheet; each handler below follows it.
 *
 * NOT MODELLED: the escape descriptor of check 1.  Section 2.4's escape
 * "bypasses normal instruction sequencing rules" -- using one makes a branch out
 * of sequence occur -- and there is no such mechanism here.  A store-to-store
 * instruction handed an escape descriptor reports and does nothing rather than
 * pretending to know what the substitution would have produced.
 *
 * NOT MODELLED: "Most store-to-store operations can be interrupted in mid-flight,
 * and resumed after the interruption ... additional facilities are provided
 * enabling the instructions to be thus resumed" (p148).  Those facilities are a
 * register the Order Code never names and no instruction sheet requires an
 * observable effect from, and this machine is single-threaded with no
 * mid-instruction interrupt, so there is nothing to resume.  Recorded rather
 * than implemented, because the specification of what to resume *into* is not in
 * these pages.
 *
 * THE OVERLAP RULE IS ASYMMETRIC and is where a plain byte loop would be wrong.
 * 10.3 and fig 60 (pp151, 159-160) draw three cases:
 *   - OVERLAP ON THE LEFT is acceptable.  The destination starts inside the
 *     source string, so the MOVE corrupts source bytes it has already read.
 *   - OVERLAP ON THE RIGHT is unacceptable.  The destination's FIRST byte
 *     coincides with the source's 2nd..nth byte, so the move overwrites bytes it
 *     has not read yet: "the MOVE itself has been unsuccessful ... This is termed
 *     a corrupting overlap."
 *   - 10.3's exception: in the 32-bit format, if the (ACC) string is shorter than
 *     L the overlap is acceptable (fig 60(c)), because the remaining bytes come
 *     from the filler rather than from ACC.
 * Every copy below therefore runs strictly LEFT TO RIGHT, which is what makes
 * left overlap work, and a corrupting overlap is REPORTED rather than silently
 * producing the half-copied result the manual calls undefined.
 */
typedef struct {
    uint32_t length;   /* L, the number of bytes involved */
    bool     wide;     /* q = 1: the 32-bit form, with MASK and LITERAL/FILLER */
    uint8_t  mask;
    uint8_t  literal;  /* the reference byte, or the filler */
} s2s_t;

static inline uint32_t s2s_n(system_t *sys) { return (sys->cpu->insn >> 16) & 0x7Fu; }

/* Reference byte and mask for the 16-bit form come from B's bits 24-31 and
 * 16-23; 10.5, 10.6 and 10.18 each say so in those words.  Bits are numbered from the MOST significant end, so
 * those are B's low byte and the byte above it (not B>>24 and B>>16: CHOPSUPE's `SWNE` with B = 0x0A scanned for
 * a zero byte and never advanced). */
static inline uint8_t s2s_ref_byte(system_t *sys, const s2s_t *s)
{ return s->wide ? s->literal : (uint8_t)sys->cpu->B; }
static inline uint8_t s2s_mask_byte(system_t *sys, const s2s_t *s)
{ return s->wide ? s->mask : (uint8_t)(sys->cpu->B >> 8); }

/* (DR) string: L bytes at the address field of DR.  (ACC) string: a descriptor
 * whose length is at bits 8-31 of ACC and whose address is ACC's bits 32-63, so
 * the width the sheet demands (ACS = 64) is what lets both be read. */
static inline uint32_t s2s_acc_length(const system_t *sys)
{ return DESC_BOUND(sys->cpu->ACC); }
static inline uint32_t s2s_acc_addr(const system_t *sys) { return sys->cpu->ACC_HI; }

/* Compare only the bits the mask says are significant -- 10.6: "Only those bits
 * in each byte, including the reference byte, which correspond to 0's in the
 * mask byte, are compared."  The reference byte is masked too, so a mask that
 * covers every bit compares nothing and everything compares equal. */
static inline int s2s_cmp_masked(uint8_t a, uint8_t b, uint8_t mask)
{
    uint8_t keep = (uint8_t)~mask;
    uint8_t x = (uint8_t)(a & keep), y = (uint8_t)(b & keep);
    return x == y ? 0 : (x > y ? 1 : -1);
}

/* ---- the four standard checks, 10.2 ---- */

/* Check 1.  Reports and refuses only for an escape descriptor, which is a
 * missing mechanism rather than a failed check; a wrong type or size is a
 * genuine program error and traps. */
static bool s2s_check_dr(system_t *sys, uint8_t op, bool *report_only)
{
    *report_only = false;
    if (desc_type(sys) == 3u && DESC_SUBTYPE(sys->cpu->DR) == DESC_SUBTYPE_ESCAPE) {
        fprintf(stderr, "[CPU] store-to-store %02X: DR is an ESCAPE descriptor.  "
                "10.2 check 1 permits it, and the escape mechanism it would invoke "
                "does not exist here -- the instruction has had no effect.\n", op);
        *report_only = true;
        return false;
    }
    uint8_t t = desc_type(sys), sz = desc_size(sys);
    if ((t != 0u && t != 1u) || sz != DESC_SIZE_8) {
        fprintf(stderr, "[CPU] store-to-store %02X: 10.2 check 1 requires DR to be "
                "a type 0 or type 1 descriptor with size code 3 (8-bit items), and "
                "DR holds type %u size %u -- nothing changed (PC %08X LNB %08X DR %08X/%08X "
                "ACC %08X)\n", op, t, sz, sys->cpu->PC, sys->cpu->LNB,
                (uint32_t)(sys->cpu->DR), (uint32_t)((uint64_t)sys->cpu->DR >> 32), (uint32_t)sys->cpu->ACC);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    return true;
}

/* Check 2: "When L = n + 1 (literal), L < (length field of DR)."  The printed sheet (OCR) shows
 * `<`, but the sign is probably a lost `<=`: imp8004 plants `MV` with L equal to the destination's
 * bound for every record copy (RECORD(I)<-IST moves 32 bytes into a 32-byte record descriptor),
 * code that ran on the real machine.  Only L > bound is refused. */
static bool s2s_check_length(system_t *sys, const s2s_t *s, uint8_t op)
{
    if ((sys->cpu->insn & 0x01000000u) != 0u) return true;      /* h = 1: L is implicit */
    uint32_t dlen = desc_bound(sys);
    if (s->length > dlen) {
        fprintf(stderr, "[CPU] store-to-store %02X: 10.2 check 2 requires L <= the "
                "length field of DR when L = n + 1; L = %u and DR's is %u -- "
                "nothing changed\n", op, s->length, dlen);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    return true;
}

/* Checks 3 and 4.  `uses_acc` is false for the class-2 and class-3 instructions,
 * which never read a descriptor from ACC.  `table` is set for TCH and TTR, whose
 * sheets demand a different type and size and are excluded from check 3's list. */
static bool s2s_check_acc(system_t *sys, const s2s_t *s, uint8_t op,
                          bool uses_acc, bool table)
{
    if (!uses_acc) return true;
    /* OCP 13.6: the 64-bit ACS rule applies when a DESCRIPTOR is in ACC.  A narrower ACS means ACC holds a
     * plain value (e.g. the byte the block-move sequence loads with LDB), so there is no descriptor to check. */
    /* RELAXED (temporary, user request): a 32-bit ACS (1) is treated like a narrow one and not checked. */
    if (cpu_get_acs(sys) != 2u) return true;
    uint8_t t = desc_type_of(sys->cpu->ACC), sz = desc_size_of(sys->cpu->ACC);
    uint8_t want_sz = table ? (op == OP_TCH ? 0u : DESC_SIZE_8) : DESC_SIZE_8;
    bool type_ok = (t == 0u || t == 1u);
    if (!type_ok || sz != want_sz) {
        fprintf(stderr, "[CPU] store-to-store %02X: 10.2 check 3 requires the ACC "
                "descriptor to be type 0 or 1 with size code %u%s, and it is type "
                "%u size %u -- nothing changed (PC=0x%08X ACC=0x%08X/0x%08X DR=0x%08X/0x%08X)\n",
                op, want_sz, table ? " (the table form's own requirement)" : "",
                t, sz, sys->cpu->PC, sys->cpu->ACC, sys->cpu->ACC_HI, sys->cpu->DR, sys->cpu->DR_HI);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    /* Check 4.  10.2 wording: "When the (ACC) string is processed left to right,
     * and the instruction is 16 bits long, (length field of descriptor in ACC) >= L".
     * In the 32-bit form the (ACC) string is extended with the filler, so there is
     * nothing to run out of. */
    if (!s->wide) {
        uint32_t alen = s2s_acc_length(sys);
        if (alen < s->length) {
            fprintf(stderr, "[CPU] store-to-store %02X: 10.2 check 4 requires the "
                    "ACC descriptor's length (%u) to be at least L (%u) in the "
                    "16-bit form -- nothing changed\n", op, alen, s->length);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
    }
    return true;
}

/* Decode h/q/n/mask/literal and run the checks every instruction shares.
 * `checks` is the number of standard checks that instruction lists: 10.5 through
 * 10.7 and 10.13/10.14 list "1 and 2", 10.3 and 10.8 and 10.11 list all four,
 * and 10.17 lists "1-3". */
static bool s2s_begin(system_t *sys, uint8_t op, uint8_t checks,
                      bool uses_acc, bool table, s2s_t *o)
{
    o->wide = (sys->cpu->insn & (1u << 23)) != 0u;
    /* 32-bit form: the mask and literal are bytes 1 and 0 of the instruction.
     * 16-bit form: they are not in the instruction at all -- the mask is bits
     * 16-23 of B and the literal is bits 24-31 of B (10.5 MVL and 10.14 SUPK).
     * Reading the instruction word here gave MV a mask of 0x79 instead of 0,
     * which kept the zone bits of the (DR) string and corrupted every digit
     * the print path copied (see the NDIAG FAULT NO message). */
    if (o->wide) {
        o->mask = (uint8_t)(sys->cpu->insn >> 8);
        o->literal = (uint8_t)sys->cpu->insn;
    } else {
        o->mask = (uint8_t)(sys->cpu->B >> 8);
        o->literal = (uint8_t)sys->cpu->B;
    }
    o->length = ((sys->cpu->insn & 0x01000000u) != 0u) ? desc_bound(sys)
                                                    : s2s_n(sys) + 1u;
    bool report_only;
    if (!s2s_check_dr(sys, op, &report_only)) return false;
    if (checks >= 2 && !s2s_check_length(sys, o, op)) return false;
    if (checks >= 3 && !s2s_check_acc(sys, o, op, uses_acc, table)) return false;
    return true;
}

/* Report a corrupting overlap.  10.3 makes the result undefined, and 10.11's
 * CHOV exists to let a program avoid it deliberately; a byte loop that produced
 * the half-copied result would be a silent wrong answer, so this says so. */
static void s2s_warn_right_overlap(system_t *sys, uint8_t op,
                                   uint32_t src, uint32_t dst, uint32_t n)
{
    /* 10.3 calls this overlap CORRUPTING and leaves the result undefined, but the machine copies a byte at a time from the
     * left, so the first (dst-src) bytes are REPEATED across the destination.  EMAS uses exactly that to fill: OPER's
     * screen picture is initialised by moving one 41-byte line onto itself shifted by 41 (CHOPSUPE 0x80B02F14, the supervisor's
     * 0x8020FADC, both with stride 0x29).  The forward copy below does that, so this is reported once per instruction
     * address, as information. */
    static uint32_t seen[64]; static unsigned nseen;
    bool first = true;
    for (unsigned i = 0; i < nseen; i++) if (seen[i] == sys->cpu->PC) first = false;
    if (!first) return;
    if (nseen < 64u) seen[nseen++] = sys->cpu->PC;
    fprintf(stderr, "[CPU] %02X at PC 0x%08X: overlap on the right (dst 0x%08X = src 0x%08X + %u, %u bytes): a propagating fill "
            "-- the first %u bytes repeat; 10.3 calls the result undefined, EMAS relies on it\n",
            op, sys->cpu->PC, dst, src, dst - src, n, dst - src);
}

/* Does the destination's first byte fall inside the source string but not on its
 * first byte?  That, and only that, is "overlap on the right" (10.3). */
static bool s2s_right_overlap(uint32_t src, uint32_t dst, uint32_t slen)
{
    return slen > 1u && dst > src && (dst - src) < slen;
}
/* And the destination covering the source's start: "overlap on the left", which
 * fig 60(a) calls acceptable because the copy reads left to right. */
static bool s2s_left_overlap(uint32_t src, uint32_t dst, uint32_t dlen)
{
    return src > dst && (src - dst) < dlen;
}

/* ==========================================================================
 * 10.5 Move Literal (MVL) #B0
 *   "The unmasked bits of the source byte overwrite the corresponding bits of
 *    each byte of the (DR) string.  In the 16-bit case, the source byte is the
 *    contents of bits 24-31 of B, and the mask byte the contents of bits 16-23. In
 *    the 32-bit case, the source byte is the literal byte.  Only those bits of
 *    each (DR) string byte which correspond to 0's in the mask byte are altered."
 *   CC: Unaltered.  Program errors: standard checks 1 and 2.
 * ========================================================================== */
/* "For each byte moved the address field in each descriptor is increased by one and the length field is decreased by
 * one" (MV, ocp p.128; SUPK: "DR is updated to point to the next byte").  imp8004's string code reads the final DR
 * (e.g. STRINT's `*STD_D2` to find the end of the digits). */
static inline void s2s_advance_dr(system_t *sys, uint32_t n)
{
    sys->cpu->DR_HI += n;
    uint32_t bound = sys->cpu->DR & 0x00FFFFFFu;
    bound = bound >= n ? bound - n : 0u;
    sys->cpu->DR = (sys->cpu->DR & 0xFF000000u) | bound;
}
static void op_mvl(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0xB0, 2, false, false, &s)) return;
    if (s.length == 0u) { sys->master_beats += 2; return; }   /* null operation */
    uint8_t src = s2s_ref_byte(sys, &s), m = s2s_mask_byte(sys, &s);
    for (uint32_t i = 0; i < s.length; i++) {
        /* As in MV: a virtual store fault part-way through ENDS the instruction, so check each new 1K page before
         * touching it.  When L is the DR bound, DR is advanced past the bytes done and the instruction resumes there;
         * with a literal L (short) it simply starts again, which a fill can do harmlessly. */
        if ((i == 0u || ((sys->cpu->DR_HI + i) & 0x3FFu) == 0u) &&
            mmu_translate_access(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys), MEM_ACCESS_WRITE) == ~0u) {
            if (sys->cpu->insn & 0x01000000u) s2s_advance_dr(sys, i);
            return;
        }
        uint8_t d = mem_read8_acr(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys));
        mem_write8_acr(sys, sys->cpu->DR_HI + i,
                       (uint8_t)((d & m) | (src & (uint8_t)~m)), cpu_get_acr(sys));
    }
    s2s_advance_dr(sys, s.length);
    sys->master_beats += 2;
}

/* ==========================================================================
 * 10.3 Move (MV) #B2
 *   "The (ACC) string overwrites the (DR) string.  In the 16-bit case the (ACC)
 *    string must be at least L bytes long.  In the 32-bit case the (ACC) string,
 *    if shorter than L bytes, is effectively extended with copies of the filler
 *    byte; and only those bits of each (DR) string byte which correspond to 0's in
 *    the mask byte are altered (to the corresponding bits of the appropriate
 *    (ACC) string byte or the filler byte)."
 *   CC: Unaltered.  Program errors: standard checks 1-4.
 * ========================================================================== */
static void op_mv(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0xB2, 4, true, false, &s)) return;
    if (s.length == 0u) { sys->master_beats += 2; return; }
    uint32_t src = s2s_acc_addr(sys), alen = s2s_acc_length(sys);
    /* The mask (and filler) exist only in the 32-bit form: 10.3 'In the 32-bit case ... only those bits of each (DR) byte
     * which correspond to 0's in the mask byte are altered'.  In the 16-bit form every bit moves and B is not read -- PON's
     * record copy runs with a stale B (an index times 36) whose byte 1 is 0x01. */
    uint8_t  fill = s.wide ? s.literal : 0u, m = s.wide ? s.mask : 0u;
    /* Only the bytes actually moved can overlap: a record descriptor with a generous bound
     * (0xFFFF) is the source of a 32-byte MV. */
    uint32_t ovl = alen < s.length ? alen : s.length;
    if (s2s_right_overlap(src, sys->cpu->DR_HI, ovl) && !(s.wide && alen < s.length))
        s2s_warn_right_overlap(sys, 0xB2, src, sys->cpu->DR_HI, s.length);
    /* A SHORT move that is not an overlapped fill reads its whole source before writing anything.  The local
     * controller rewrites an LST entry with an 8-byte MV (`LST(0)=...` through the paged stack segment that the LST
     * itself lives in); a byte at a time the first written byte changes the translation of the very segment the next
     * source byte is read through (the hardware keeps that descriptor in a slave register, so its change is not seen
     * until the slaves are cleared), and the LC faulted on its own stack. */
    if (getenv("VME_MVBIG") && ((s.length >= 1024u && sys->cpu->PC < 0x80200000u) || (sys->cpu->DR_HI >= 0x400000u && sys->cpu->DR_HI < 0x440000u && sys->cpu->PC < 0x80200000u))) { static int nb; if (nb++ < 1500) { fprintf(stderr, "[MVBIG] PC=%08X len=%u alen=%u src=%08X dst=%08X data=", sys->cpu->PC, s.length, alen, src, sys->cpu->DR_HI); for (int q = 0; q < 8 && (uint32_t)q < alen; q++) fprintf(stderr, "%02X", mem_read8_acr(sys, src + q, cpu_get_acr(sys))); fprintf(stderr, "\n"); } }
    uint8_t snap[32]; bool have_snap = false;
    if (s.length <= sizeof snap && alen >= s.length && !s2s_right_overlap(src, sys->cpu->DR_HI, ovl)) {
        have_snap = true;
        for (uint32_t i = 0; i < s.length; i++) snap[i] = mem_read8_acr(sys, src + i, cpu_get_acr(sys));
    }
    for (uint32_t i = 0; i < s.length; i++) {
        /* A virtual store fault part-way through the move must END the instruction: the interrupt has been taken
         * (PC is now the handler's), so carrying on would take a second fault inside the handler -- the Director's
         * DIRLDR MV from a not-yet-paged GLAP page then faulted again on its destination, in the local controller,
         * which cannot take virtual store interrupts.  Check each new 1 KB page of both strings before touching it;
         * on a fault the descriptors are advanced by the bytes already moved, so the instruction restarts where it
         * stopped. */
        if (i == 0u || ((src + i) & 0x3FFu) == 0u || ((sys->cpu->DR_HI + i) & 0x3FFu) == 0u) {
            bool bad = false;
            uint32_t badaddr = 0; int badacc = 0;
            if (i < alen && mmu_translate_quiet(sys, src + i, cpu_get_acr(sys), MEM_ACCESS_READ) == ~0u) { bad = true; badaddr = src + i; badacc = 1; }
            if (!bad && mmu_translate_quiet(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys), MEM_ACCESS_WRITE) == ~0u) { bad = true; badaddr = sys->cpu->DR_HI + i; badacc = 2; }
            if (bad) {
                if (getenv("VME_MVFAULT")) { static int nmv; if (sys->cpu->PC != 0x8020803Cu && nmv++ < 400) fprintf(stderr, "[MVFAULT] PC=%08X i=%u len=%u alen=%u src=%08X dst=%08X lit=%d\n", sys->cpu->PC, i, s.length, alen, src + i, sys->cpu->DR_HI + i, (sys->cpu->insn & 0x01000000u) ? 0 : 1); }
                uint32_t used = alen < i ? alen : i;
                sys->cpu->ACC_HI += used;
                uint32_t ab = sys->cpu->ACC & 0x00FFFFFFu;
                sys->cpu->ACC = (sys->cpu->ACC & 0xFF000000u) | (ab >= used ? ab - used : 0u);
                s2s_advance_dr(sys, i);
                /* Raise the interrupt only now, with the descriptors already advanced: the trap frame snapshots the
                 * registers, so raising it first (inside the translate) made a resumed MV restart from stale ones. */
                (void)mmu_translate_access(sys, badaddr, cpu_get_acr(sys), badacc == 1 ? MEM_ACCESS_READ : MEM_ACCESS_WRITE);
                return;
            }
        }
        /* Past the end of the (ACC) string the byte is the filler -- and only in
         * the 32-bit form, where check 4 has already guaranteed the string is long
         * enough otherwise. */
        uint8_t b = have_snap ? snap[i] : (i < alen) ? mem_read8_acr(sys, src + i, cpu_get_acr(sys)) : fill;
        uint8_t d = mem_read8_acr(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys));
        mem_write8_acr(sys, sys->cpu->DR_HI + i,
                       (uint8_t)((d & m) | (b & (uint8_t)~m)), cpu_get_acr(sys));
    }
    {   /* the (ACC) descriptor advances by the bytes taken from it (word 1 = address, word 0's low 24 bits = length) */
        uint32_t used = alen < s.length ? alen : s.length;
        sys->cpu->ACC_HI += used;
        uint32_t ab = sys->cpu->ACC & 0x00FFFFFFu;
        sys->cpu->ACC = (sys->cpu->ACC & 0xFF000000u) | (ab >= used ? ab - used : 0u);
    }
    s2s_advance_dr(sys, s.length);
    sys->master_beats += 2;
}

/* "The descriptor is updated after each byte is compared": address up and length down by the bytes passed. */
static inline void s2s_dr_pass(system_t *sys, uint32_t n)
{
    sys->cpu->DR_HI += n;
    if ((sys->cpu->DR & 0x00FFFFFFu) >= n) sys->cpu->DR -= n;
}
static inline void s2s_acc_pass(system_t *sys, uint32_t n)
{
    sys->cpu->ACC_HI += n;
    if ((sys->cpu->ACC & 0x00FFFFFFu) >= n) sys->cpu->ACC -= n;
}

/* As in MV: a virtual store fault part-way through a scan must END the instruction.  Checked on each new 1K page.
 * When L is the DR bound, DR is advanced past the bytes done so the instruction resumes there; with a literal L it
 * starts again, which a read-only scan can do harmlessly. */
static inline bool s2s_scan_faulted(system_t *sys, uint32_t i)
{
    if (i != 0u && ((sys->cpu->DR_HI + i) & 0x3FFu) != 0u) return false;
    if (mmu_translate_access(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys), MEM_ACCESS_READ) != ~0u) return false;
    if (sys->cpu->insn & 0x01000000u) s2s_dr_pass(sys, i);
    return true;
}

/* ==========================================================================
 * 10.6 Scan While Equal (SWEQ) #A0 and 10.7 Scan While Not Equal (SWNE) #A2
 *
 *   SWEQ: "Each byte in the (DR) string, working from left to right, is compared
 *   with the reference byte ... The operation stops when the (DR) string is
 *   exhausted, or when inequality is detected, whichever occurs first; in the
 *   latter case (DR) will finish pointing to the first byte in the (DR) string
 *   which is not equal to the reference byte."
 *   cc : 0 Inequality not found / 1 Not Used
 *        2 (DR) string byte > reference byte (unmasked portions)
 *        3 (DR) string byte < reference byte (unmasked portions)
 *
 *   SWNE: "the operation terminates when the unmasked portion of a (DR) byte
 *   EQUALS the unmasked portion of the reference byte, or after L bytes."
 *   cc : 0 Equality not found / 1 (DR) string byte > reference byte
 *        2 Not Used / 3 Not Used
 *
 *   Both leave DR UNALTERED when L = 0, "but leaving CC = 0" -- so the L = 0 case
 *   is not a plain return, it has to set CC.
 * ========================================================================== */
static void s2s_scan(system_t *sys, uint8_t op, bool stop_on_equal)
{
    s2s_t s;
    if (!s2s_begin(sys, op, 2, false, false, &s)) return;
    /* The scan ops (and only these so far) read B with bit 0 = MSB: reference byte = bits 24-31 = B & 0xFF,
     * mask = bits 16-23 = (B>>8)&0xFF.  CHOPSUPE's `SWNE` with B = 0x0A scans for NL. */
    uint8_t ref = s.wide ? s.literal : (uint8_t)sys->cpu->B, m = s.wide ? s.mask : (uint8_t)(sys->cpu->B >> 8);
    /* L = 0: "no error occurs, a null operation is performed leaving DR unaltered and
     * setting CC to 0", and it still SETS CC, so it is not a plain return. */
    if (s.length == 0u) { cpu_set_cc(sys, 0u); sys->master_beats += 2; return; }
    for (uint32_t i = 0; i < s.length; i++) {
        if (s2s_scan_faulted(sys, i)) return;
        uint8_t b = mem_read8_acr(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys));
        int cmp = s2s_cmp_masked(b, ref, m);
        bool equal = (cmp == 0);
        if (stop_on_equal ? equal : !equal) {
            /* "DR IS UPDATED AFTER EACH BYTE IS COMPARED; ... execution terminates
             * leaving DR pointing to [that] byte" -- SWEQ's description page,
             * dev/ocr/pg-177.txt, and SWNE's, pg-179.  The byte the scan stopped on
             * is the one at its own index, so DR moves by `i` whichever way it
             * stopped.
             *
             * The CC codes: SWNE's 1 is the equal byte it stopped on; SWEQ's 2/3 are
             * "> reference" / "< reference".  SWNE's effect row prints
             * "(DR) string byte > reference byte" beside CC = 1, which is a copy of
             * SWEQ's line and cannot be literal -- the byte SWNE stops on is equal to
             * the reference by definition.  Recorded rather than guessed. */
            s2s_dr_pass(sys, i);
            cpu_set_cc(sys, stop_on_equal ? 1u : (cmp > 0 ? 2u : 3u));
            sys->master_beats += 2;
            return;
        }
    }
    /* The string ran out with no terminating byte.  DR was STILL "updated after each
     * byte is compared", so it is left pointing at the LAST BYTE SCANNED rather than
     * where it started -- which is exactly what both effect rows mean by "DR Left
     * pointing to last byte checked".
     *
     * THIS WAS WRONG, and the old tests pinned the wrong behaviour: DR stayed at the
     * first byte whenever the scan succeeded end to end, so a SWEQ/SWNE used as a
     * scan cursor lost its position.  The ambiguity is resolved by the DESCRIPTION
     * pages (pg-177/pg-179), not by the one-line effect row. */
    /* "DR is updated after each byte is compared": a scan that consumed all L bytes without stopping leaves DR
     * just PAST them.  CHOPSUPE's string-resolution runtime (S -> A.(B).C) steps over a matched first character
     * with a one-byte SWEQ and relies on this; pointing at the last byte checked made it spin on the same character. */
    s2s_dr_pass(sys, s.length);
    cpu_set_cc(sys, 0u);
    sys->master_beats += 2;
}
static void op_sweq(system_t *sys, uint8_t reg, uint32_t operand)
{ (void)reg; (void)operand; s2s_scan(sys, 0xA0, false); }
static void op_swne(system_t *sys, uint8_t reg, uint32_t operand)
{ (void)reg; (void)operand; s2s_scan(sys, 0xA2, true); }

/* ==========================================================================
 * 10.9 And Strings (ANDS) #82 / Or Strings (ORS) #84 / NEQ Strings (NEQS) #86
 *   "Each byte of the (DR) string is replaced by the result of performing the
 *    appropriate logical operation between itself and the corresponding byte of
 *    the source string.  In the 16-bit format the source string is defined as the
 *    (ACC) string ... In the 32-bit format ACC is not used and the source string is
 *    L copies of the literal byte.  The mask byte is ignored (reserved)."
 *   CC: Unaltered.  Program errors: standard checks 1 and 2 (and 3 for the 16-bit
 *   form, which is the only one that reads ACC at all).
 *
 *   THE MASK IS IGNORED HERE, unlike every other member of the family.  Fig 53
 *   marks ANDS/ORS/NEQS as "(reserved)" for both mask and literal in the 32-bit
 *   form -- the literal is not ignored, it is the source byte -- so only the mask
 *   is dead, and no byte of the result is masked.
 * ========================================================================== */
typedef enum { S2S_AND, S2S_OR, S2S_NEQ } s2s_logical_t;
static void s2s_logical_strings(system_t *sys, uint8_t op, s2s_logical_t which)
{
    s2s_t s;
    /* Check 3 applies to the 16-bit form only: it is the only form in which ACC
     * is read, and 10.9 says so in as many words. */
    bool wide = (sys->cpu->insn & (1u << 23)) != 0u;
    uint8_t checks = wide ? 2u : 3u;
    if (!s2s_begin(sys, op, checks, true, false, &s)) return;
    if (s.length == 0u) { sys->master_beats += 2; return; }
    uint32_t src = s2s_acc_addr(sys);
    for (uint32_t i = 0; i < s.length; i++) {
        uint8_t d = mem_read8_acr(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys));
        uint8_t x = s.wide ? s.literal
                           : mem_read8_acr(sys, src + i, cpu_get_acr(sys));
        uint8_t r = which == S2S_AND ? (uint8_t)(d & x)
               : which == S2S_OR  ? (uint8_t)(d | x)
                                  : (uint8_t)(d ^ x);   /* 9.27's NEQ is XOR */
        mem_write8_acr(sys, sys->cpu->DR_HI + i, r, cpu_get_acr(sys));
    }
    sys->master_beats += 2;
}
static void op_ands(system_t *sys, uint8_t reg, uint32_t operand)
{ (void)reg; (void)operand; s2s_logical_strings(sys, 0x82, S2S_AND); }
static void op_ors(system_t *sys, uint8_t reg, uint32_t operand)
{ (void)reg; (void)operand; s2s_logical_strings(sys, 0x84, S2S_OR); }
static void op_neqs(system_t *sys, uint8_t reg, uint32_t operand)
{ (void)reg; (void)operand; s2s_logical_strings(sys, 0x86, S2S_NEQ); }

/* ==========================================================================
 * 10.8 Compare Strings (CPS) #A4
 *   "Successive bytes of the (ACC) and (DR) strings are compared ... until an
 *    unequal pair is found, or L bytes have been compared equal.  In the 16-bit
 *    case the (ACC) string must be at least L bytes long.  In the 32-bit case
 *    comparison is only applied to those bits which correspond to 0's in the mask
 *    byte; and if the (ACC) string is less than L bytes long, it is effectively
 *    extended (if necessary) with copies of the filler byte."
 *   cc : 0 Inequality not found / 1 Not Used / 2 (DR) byte > (ACC) byte
 *        3 (DR) byte < (ACC) byte
 *   "Where inequality is found, (DR) will finish pointing to the first (DR) string
 *    byte which compared unequal, and (ACC) likewise unless the (ACC) string has
 *    already expired."
 * ========================================================================== */
static void op_cps_op(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0xA4, 4, true, false, &s)) return;
    if (s.length == 0u) { cpu_set_cc(sys, 0u); sys->master_beats += 2; return; }
    uint32_t src = s2s_acc_addr(sys), alen = s2s_acc_length(sys);
    uint8_t  m = s.wide ? s.mask : 0u;     /* 10.8: the mask applies in the 32-bit case only */
    for (uint32_t i = 0; i < s.length; i++) {
        uint8_t b = (i < alen) ? mem_read8_acr(sys, src + i, cpu_get_acr(sys))
                               : s.literal;
        uint8_t d = mem_read8_acr(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys));
        int cmp = s2s_cmp_masked(d, b, m);
        if (cmp != 0) {
            s2s_dr_pass(sys, i);
            /* "and (ACC) likewise unless the (ACC) string has already expired" --
             * the (ACC) descriptor lives in ACC, so that is ACC_HI moving. */
            if (i < alen) s2s_acc_pass(sys, i);
            cpu_set_cc(sys, cmp > 0 ? 2u : 3u);
            sys->master_beats += 2;
            return;
        }
    }
    /* "left pointing to ... the point reached when the end of the ACC string was encountered if no inequality was
     * found": both descriptors have moved past the L bytes compared (CHOPSUPE's string resolution reads the rest of
     * the line from them). */
    s2s_dr_pass(sys, s.length);
    s2s_acc_pass(sys, s.length < alen ? s.length : alen);
    cpu_set_cc(sys, 0u);
    sys->master_beats += 2;
}

/* ==========================================================================
 * 10.11 Check Overlap (CHOV) #B4
 *   "This instruction tests whether the (ACC) and (DR) strings overlap, and if so
 *    whether or not the starting address of the (DR) string is greater than that
 *    of the (ACC) string.  For the purpose of testing for overlap, the length of
 *    the (DR) string is L, and the length of the (ACC) string is the lesser of L
 *    and the contents of the (ACC) length field.  The latter is only permitted to
 *    be less than L if the 32-bit instruction format is used, in which case the
 *    mask and filler bytes are ignored (reserved); if the length of the (ACC)
 *    string is zero, no overlap is indicated."
 *   cc : 0 No overlap
 *        1 Corruption of source string when overlap on LEFT
 *        2 Corruption of destination string
 *   "If the (ACC) string length < (DR) string length, the mask and filler bytes are
 *    ignored.  Thus CC values 0, 1 indicate permissible overlap, while a value of
 *    2 -- indicating corrupting overlap."
 *
 *   The (ACC) string length is deliberately the LESSER of L and the descriptor's
 *   length, twice over (10.11 and the footnote at the top of p149): with a long
 *   (ACC) string and a short transfer, testing against the ACC length would report
 *   overlap that never happens.  A zero-length (ACC) string is "no overlap",
 *   which falls out of the arithmetic rather than being special-cased.
 *
 *   A right overlap that the 32-bit form tolerates -- the (ACC) string shorter
 *   than L, so the rest of the move comes from the filler and not from ACC, which
 *   is fig 60(c) -- is reported as CC = 1, i.e. in the "permissible overlap" class
 *   the sheet's note says CC 0 and 1 cover.
 * ========================================================================== */
static void op_chov(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0xB4, 4, true, false, &s)) return;
    uint32_t src = s2s_acc_addr(sys), dst = sys->cpu->DR_HI;
    uint32_t alen = s2s_acc_length(sys);
    uint32_t slen = alen < s.length ? alen : s.length;
    unsigned cc;
    if (slen == 0u || s.length == 0u)                    cc = 0;
    else if (s2s_right_overlap(src, dst, slen) &&
             !(s.wide && slen < s.length))              cc = 2;
    else if (s2s_right_overlap(src, dst, slen) ||
             s2s_left_overlap(src, dst, s.length))      cc = 1;
    else                                                cc = 0;
    cpu_set_cc(sys, cc);
    sys->master_beats += 2;
}

/* ==========================================================================
 * 10.16 Table Translate (TTR) #A6 and 10.17 Table Check (TCH) #80
 *
 *   TTR: "The descriptor in ACC points to a translation table.  The descriptor
 *   must be of type 0, with size code 8 bits, and a valid bound; USC and BCI must
 *   not be set.  Each byte in the (DR) string is replaced by a translation byte,
 *   obtained by using the byte as a modifier for the base address in ACC ... An
 *   interrupt occurs if the value of any (DR) string byte is not less than the
 *   bound field of the descriptor in ACC.  (ACC) is unaltered."
 *
 *   TCH: "The descriptor in ACC points to a table of check bits.  This descriptor
 *   must be of type 0, with size code 1 bit, and a valid bound; USC and BCI must
 *   be zero.  Successive bytes in the (DR) string are checked against this table ...
 *   the more significant 5 bits of the byte are used as a 'modifier' of the address
 *   in the (ACC) descriptor to reference a byte in the table, and the least
 *   significant 3 bits to refer to one of the bits (numbered 0-7) in that byte ...
 *   If the value of the byte is not less than the bound field of the descriptor in
 *   ACC, an interrupt occurs.  Processing ... continues for termination, (ACC) is
 *   unaltered.  The (DR) string is unaltered."  (The STRING; the DR descriptor is updated.)
 *   cc : 0 No non-zero check bit found / 1 Non-zero check bit found
 *
 *   "SIZE CODE 8 BITS" IS CODE 3 and "SIZE CODE 1 BIT" IS CODE 0, both by section
 *   2.1's table.  These are the two instructions check 3 excepts, which is why
 *   they pass table = true: their size requirements are their own.
 *
 *   USC AND BCI MUST NOT BE SET is enforced here rather than left, because both
 *   bits change how the modifier is used (section 2.1 scales the modifier when USC
 *   is clear) and these two sheets are about indexing a table by a raw byte value.
 *   A bound of zero is not accepted as "no bound": 10.16/10.17 both say "a valid
 *   bound".
 * ========================================================================== */
/* The bound check is maskable (PM bit X'04', as `MPSR X'0480'` sets it).  The line printer adaptor masks it and then
 * scans with a bit table whose descriptor has a zero bound, to count format effectors. */
#define PM_BOUND_MASK 0x04u
static bool bound_check_masked(const system_t *sys)
{
    return (((sys->cpu->PSR >> PSR_PM_SHIFT) & PSR_PM_MASK) & PM_BOUND_MASK) != 0u;
}
static bool t2s_table_check(system_t *sys, uint8_t op, uint32_t *bound)
{
    uint8_t t = desc_type_of(sys->cpu->ACC);
    if (t != 0u) {
        fprintf(stderr, "[CPU] %02X: the table descriptor in ACC must be type 0 and "
                "it is type %u -- nothing changed\n", op, t);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    if (sys->cpu->ACC & DESC_USC_BIT) {
        fprintf(stderr, "[CPU] %02X: USC is set in the table descriptor; the sheet "
                "requires it clear, because a scaled modifier would not be a byte "
                "index -- nothing changed\n", op);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    if (sys->cpu->ACC & DESC_BCI_BIT) {
        fprintf(stderr, "[CPU] %02X: BCI is set in the table descriptor; the sheet "
                "requires it zero -- nothing changed\n", op);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    uint32_t b = DESC_BOUND(sys->cpu->ACC);
    if (bound_check_masked(sys)) b = 256u;               /* every byte value is in range */
    if (b == 0u) {
        fprintf(stderr, "[CPU] %02X: the table descriptor has no bound -- nothing "
                "changed\n", op);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    *bound = b;
    return true;
}
static void op_ttr(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0xA6, 2, false, false, &s)) return;
    uint32_t bound;
    if (!t2s_table_check(sys, 0xA6, &bound)) return;
    if (s.length == 0u) { sys->master_beats += 2; return; }
    uint32_t table = s2s_acc_addr(sys);
    /* Touch every page of the string (read and write) and of the table before changing anything, so a virtual store
     * fault ends the instruction cleanly and it restarts from the top once the page is in; without this the loop
     * carried on after the interrupt had been taken and faulted again inside the handler. */
    for (uint32_t i = 0; i < s.length; ) {
        uint32_t a = sys->cpu->DR_HI + i;
        if (mmu_translate_access(sys, a, cpu_get_acr(sys), MEM_ACCESS_READ) == ~0u) return;
        if (mmu_translate_access(sys, a, cpu_get_acr(sys), MEM_ACCESS_WRITE) == ~0u) return;
        i += 0x400u - (a & 0x3FFu);
    }
    for (uint32_t a = table & ~0x3FFu; a < table + bound; a += 0x400u)
        if (mmu_translate_access(sys, a < table ? table : a, cpu_get_acr(sys), MEM_ACCESS_READ) == ~0u) return;
    for (uint32_t i = 0; i < s.length; i++) {
        uint8_t v = mem_read8_acr(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys));
        if ((uint32_t)v >= bound) {
            fprintf(stderr, "[CPU] TTR: (DR) string byte 0x%02X is not less than the "
                    "table's bound %u -- interrupt\n", v, bound);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return;
        }
        mem_write8_acr(sys, sys->cpu->DR_HI + i,
                       mem_read8_acr(sys, table + v, cpu_get_acr(sys)),
                       cpu_get_acr(sys));
    }
    sys->master_beats += 2;
}
static void op_tch(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0x80, 3, false, false, &s)) return;
    uint32_t bound;
    if (!t2s_table_check(sys, 0x80, &bound)) return;
    if (s.length == 0u) { cpu_set_cc(sys, 0u); sys->master_beats += 2; return; }
    uint32_t table = s2s_acc_addr(sys);
    for (uint32_t i = 0; i < s.length; i++) {
        if (s2s_scan_faulted(sys, i)) return;
        if (mmu_translate_access(sys, table, cpu_get_acr(sys), MEM_ACCESS_READ) == ~0u) {
            if (sys->cpu->insn & 0x01000000u) s2s_dr_pass(sys, i);
            return;
        }
        uint8_t v = mem_read8_acr(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys));
        if ((uint32_t)v >= bound) {
            fprintf(stderr, "[CPU] TCH: (DR) string byte 0x%02X is not less than the "
                    "table's bound %u -- interrupt\n", v, bound);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return;
        }
        uint8_t byte = mem_read8_acr(sys, table + (uint32_t)(v >> 3), cpu_get_acr(sys));
        /* Bits are "numbered 0-7" with 0 the MOST significant, per section 2.1's
         * wording for a 1-bit item -- so bit number n is the one 7-n places from
         * the right, and n = 7 is the LEAST significant bit. */
        unsigned bitno = v & 7u;
        if (byte & (1u << (7u - bitno))) {
            s2s_dr_pass(sys, i);       /* "DR Updated": left pointing at the byte that stopped it */
            cpu_set_cc(sys, 1u);       /* a non-zero check bit was found */
            sys->master_beats += 2;
            return;
        }
    }
    s2s_dr_pass(sys, s.length);        /* past the bytes checked, as SWEQ/SWNE/CPS */
    cpu_set_cc(sys, 0u);
    sys->master_beats += 2;
}

/* The packed-decimal helpers are defined below with the rest of chapter 9's
 * format work; PK is the one chapter-10 instruction that needs them.  dec_acc_get
 * and dec_acc_put are forward-declared above, beside op_rot. */
static inline unsigned dec_sign_shift(uint8_t acs);
static inline uint64_t dec_digit_mask(uint8_t acs);

/* ==========================================================================
 * 10.13 Pack (PK) #90
 *   "This instruction converts the zone/numeric formats into a packed decimal
 *    format leaving the result in the accumulator ... For each (DR) string byte,
 *    working from left to right, the contents of ACC are shifted decimally left by
 *    1 place and the least significant 4 bits of the byte inserted in the space
 *    thus created next to the sign digit of ACC.  ACS may be 32, 64 or 128 bits.
 *    OV is set if any non-zero bits are shifted off the top of ACC ... If no
 *    non-zero bits are shifted off OV is cleared.  The sign digit is unaltered."
 *   "Either 16 or 32 bit forms may be specified but for 32 bits the mask and
 *    literal bytes are ignored (reserved)."
 *   cc : Unaltered.  Program errors: standard checks 1 and 2; decimal overflow
 *   (unless masked).
 *
 *   A DECIMAL SHIFT LEFT OF ONE PLACE IS A FOUR-BIT SHIFT of the digit field, and
 *   the nibble arrives in the space it opens -- immediately below the sign, which
 *   is why the digit field is `everything below the sign nibble` (dec_digit_mask)
 *   rather than a counted number of digits.  The sign nibble is held, matching
 *   §9.35's DSH treatment of the same field.
 *
 *   "ANY NON-ZERO BITS ARE SHIFTED OFF THE TOP" is a bit test, not a magnitude
 *   test, so it fires on a shift that pushes real digits out of the accumulator and
 *   also on one that pushes nothing but zeros -- which is exactly what makes it
 *   usable: `0000000000001` shifted left is still zero and would be a spurious
 *   overflow by magnitude.
 * ========================================================================== */
static void op_pk(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0x90, 2, false, false, &s)) return;
    uint8_t acs = cpu_get_acs(sys);
    if (s.length == 0u) { cpu_clear_ov(sys); sys->master_beats += 5; return; }
    /* 9.31 fig 50: the SIGN is the least significant nibble and the digit field is everything above it; the new
     * nibble arrives "next to the sign digit" (nibble 1) as the field shifts left. */
    uint64_t digits = dec_digit_mask(acs);
    unsigned W = (acs == 2) ? 64u : 32u;
    uint64_t acc = accm_get(sys, acs);
    uint64_t sign = acc & 0xFULL;
    uint64_t mag  = acc & digits;
    bool ov = false;
    for (uint32_t i = 0; i < s.length; i++) {
        uint8_t b = mem_read8_acr(sys, sys->cpu->DR_HI + i, cpu_get_acr(sys));
        if ((mag >> (W - 4u)) != 0u) ov = true;               /* a non-zero nibble shifted off the top */
        mag = ((mag << 4) & digits) | ((uint64_t)(b & 0x0Fu) << 4);
    }
    accm_put(sys, acs, mag | sign);
    if (ov) sys->cpu->PSR |= PSR_OV; else cpu_clear_ov(sys);
    sys->master_beats += 5;
}

/* ==========================================================================
 * 10.18 Conditional Insert (INS) #92
 *   "This instruction is similar to Move literal (10.5) in that the source byte
 *    overwrites successive bytes of the (DR) string.  However the source byte is
 *    defined differently, as follows:
 *        CC = 0  Literal (bits 24-31 of B, if 16-bit format)
 *        CC # 0  Mask (bits 16-23 of B, if 16-bit format)
 *    Each (DR) string byte is COMPLETELY overwritten."
 *   cc : Unaltered.  Program errors: standard checks 1 and 2.
 *
 *   THE MASK IS NOT A MASK HERE.  MVL uses the mask byte to select bits; INS uses
 *   it as the source byte instead, and "completely overwritten" is the whole of
 *   the difference.  Fig 53 marks the pair "used if CC = 0" and "used if CC != 0",
 *   so exactly one of the two bytes is read and which one depends on the incoming
 *   condition code -- which is why the two cases are run as a pair below, over
 *   identical memory, with CC differing and nothing else.
 *
 *   Its stated purpose, "intended for use with Suppress & Unpack (10.14)", is why
 *   the source byte is chosen by CC: SUPK sets CC to 2 or 3 on the digits it cares
 *   about, and INS then fills a run of bytes with one value.
 * ========================================================================== */
static void op_ins(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0x92, 2, false, false, &s)) return;
    if (s.length == 0u) { sys->master_beats += 2; return; }
    uint8_t src = sys->cpu->cc == 0 ? s2s_ref_byte(sys, &s) : s2s_mask_byte(sys, &s);
    for (uint32_t i = 0; i < s.length; i++)
        mem_write8_acr(sys, sys->cpu->DR_HI + i, src, cpu_get_acr(sys));
    sys->master_beats += 2;
}

/* ==========================================================================
 * 10.14 Suppress and Unpack (SUPK) #94  -- REFUSES, and says exactly why.
 *
 * Fig 63 (p168) and the four-path action table on pp166-167 describe it in full,
 * and the mechanism is worth stating because it is not a size or a format problem:
 *
 *   "The inserted byte is either a copy of the literal byte ... or is formed by
 *    prefixing bits 0-3 of ACC (the unpacked digit) with a numeric zone code.  In
 *    the 'insert digit' case, the zone code is binary 0011 if the ISO mode bit in
 *    SSR is 1, binary 1111 if it is 0."
 *
 * and path 3 stacks a generated type 1 descriptor:
 *
 *   "If CC = 0 and the digit being unpacked is non-zero, a type 1 descriptor is
 *    generated and stacked, which has 1 in its length field and whose address field
 *    contains 1 less than the current address in DR ... This causes SF to be
 *    incremented by two words. (A similar effect is achieved by the Start
 *    significance instruction.)"
 *
 * So three of its four paths depend on the **SSR ISO mode bit**, and this machine
 * has no SSR: the only SSR in the tree is the DCU's shift register
 * (DCU_SSR_BUSY / DCU_SSR_READY / DCU_SSR_DMA_C / DCU_SSR_ERR / DCU_SSR_SEEK_C in
 * vme.h), a peripheral status word with no mode bit in it.  Which zone code to
 * insert is not a guess -- it is the *distinguishing feature* of the instruction,
 * and SUPK's whole purpose is producing EBCDIC (zone #F) or ISO (zone #3) bytes.
 * Choosing one would silently produce the wrong character set, and a half-SUPK
 * that handled only the literal path would leave a program convinced the bridge
 * had worked.
 *
 * It also depends on SIG 8.10's generated descriptor, which IS implemented (it
 * stores exactly the type 1, size-code-3, length-1, address = DR address - 1
 * descriptor this sheet describes), so that half of the dependency is real.  What
 * is missing is the SSR mode bit and nothing else.
 *
 * Recorded rather than faked, in the same spirit as MODD's escape path.
 */
/* SUPK (94) -- Order Code 10.14, ocp.pdf pp166-168 (sheets 10.22-10.23), fig 63.
 *
 *   "Successive digits of the decimal number in ACC are unpacked, each digit generating
 *    a byte which OVERWRITES THE NEXT POSITION IN THE (DR) STRING.  The value of the
 *    inserted byte depends on the value of the leftmost (unpacked) digit of ACC, and
 *    ON THE SETTING OF CC.  After each (DR) string byte has been overwritten, ACC is
 *    DECIMALLY SHIFTED UP ONE PLACE to remove the unpacked digit, and CC is updated.
 *    THE SIGN DIGIT IS NOT SHIFTED OR ALTERED.
 *
 *    The inserted byte is either a copy of the LITERAL BYTE (bits 24-31 of B if the
 *    16-bit instruction format is used), or is formed by PREFIXING BITS 0-3 OF ACC (the
 *    unpacked digit) with a numeric zone code. … these two alternatives are referred
 *    to as 'insert literal' and 'insert digit'.  In the latter case, the zone code is
 *    binary 0011 if the ISO MODE BIT IN SSR IS 1, binary 1111 if it is 0."
 *
 * THE ACTION TABLE, read from the sheet image because OCR garbled it, and it is keyed
 * on TWO conditions -- the unpacked digit, and CC = 0 against CC != 0.  The column
 * heads are the CONDITION, not the path:
 *
 *                |  CC = 0                        |  CC != 0
 *     digit = 0  |  Insert literal, CC unaltered  |  Insert digit, CC unaltered
 *     digit != 0 |  Insert digit, Set CC = 2,
 *                |  STACK DESCRIPTOR, See Overleaf|  Insert digit, Set CC = 2
 *
 * So there are four paths, and 'insert literal' occurs in exactly ONE of them -- digit
 * zero AND CC = 0.  That is why every *supk_ in the EMAS tree is
 * `*supk_%l=15,0,32` (mask 0, literal 32 = a space) emitted straight after
 * `*cpb_%b` ("SET CC=0"): it fills a formatted number's LEADING positions with
 * spaces, and the first non-zero digit switches to 'insert digit' -- which is the
 * first moment SSR[9] is consulted at all.
 *
 * STACKING happens in one cell only (digit != 0 with CC = 0): a type 1 descriptor
 * with 1 in its length field and an address field of "1 less than the current
 * address in DR -- i.e. it points to the byte immediately to the LEFT of the position
 * where the digit is inserted.  This causes SF to be incremented by TWO WORDS.  (A
 * similar effect is achieved by the Start significance instruction.)"  That is exactly
 * the descriptor 8.10 SIG generates, so it is built with the same fields.
 *
 * FINAL CC: 0 if CC was 0 and all digits unpacked were 0s; 1 if CC was 1 and all were
 * 0s; 2 if CC was 2 or 3, OR some non-zero digit was unpacked, and the sign is
 * positive; 3 …, negative.  "If after unpacking the last digit, CC = 2 or 3, the sign
 * digit of ACC is inspected" -- and since the sign is never shifted, it is still
 * readable at the end.
 *
 * Also: "The operation terminates after unpacking L digits"; "If L = 0, and none of
 * the other checks fail, a null operation is performed leaving ACC, CC and DR
 * unaltered"; "OV is cleared"; "With the 32-bit instruction format the mask byte is
 * ignored (reserved)"; "The result of the instruction is undefined if L > 128";
 * program errors are standard checks 1 and 2.
 *
 * L FOLLOWS THE STANDARD RULE, as 10.1 defines it for the whole family: h = 0 gives
 * L = n + 1, h = 1 gives L = the length field of DR.  That is why "undefined if L >
 * 128" is possible at all -- an n-derived L cannot exceed 128, but a DR-derived one
 * can, and 10.1's check 2 is what stops the L = n + 1 case running past the string.
 *
 * NOT MODELLED: the escape descriptor 10.2's check 1 permits, which this reports
 * rather than acts on, as MODD does.  ACS = 3 is reported: 10.14 says ACS may be 32,
 * 64 or 128 bits and this machine has no 128-bit accumulator.
 */
/* The one stacking cell of SUPK's action table (10.14): "If CC = 0 and the digit being
 * unpacked is non-zero, a type 1 descriptor is generated and stacked, which has 1 in
 * its length field and whose address field contains 1 LESS THAN THE CURRENT ADDRESS
 * IN DR -- i.e. it points to the byte immediately to the LEFT of the position in the
 * (DR) string where the digit is inserted.  This causes SF to be incremented by TWO
 * WORDS.  (A similar effect is achieved by the Start significance instruction.)"
 *
 * The descriptor is the one 8.10 SIG generates -- type 1, size code 3 (8-bit items),
 * length 1 -- so the same field layout is built here rather than a second one, and
 * fig 15's map is what puts type 1 at bits 0-1 and the length at bits 8-31.
 *
 * TWO WORDS, not one: a type 1 descriptor is 64 bits, and 10.14 says so explicitly
 * rather than leaving it to be inferred.
 */
static inline bool dec_negative(uint64_t v, uint8_t acs);
/* The 128-bit accumulator, ACC the most significant word: 31 packed digits and the sign nibble.  Modelled for CDEC,
 * DSH and SUPK, which number printing uses; the rest of the decimal group still refuses ACS = 128. */
static inline unsigned __int128 acc128_get(const system_t *sys)
{
    return ((unsigned __int128)sys->cpu->ACC << 96) | ((unsigned __int128)sys->cpu->ACC_HI << 64)
         | ((unsigned __int128)sys->cpu->ACC_Q2 << 32) | sys->cpu->ACC_Q3;
}
static inline void acc128_put(system_t *sys, unsigned __int128 v)
{
    sys->cpu->ACC    = (uint32_t)(v >> 96); sys->cpu->ACC_HI = (uint32_t)(v >> 64);
    sys->cpu->ACC_Q2 = (uint32_t)(v >> 32); sys->cpu->ACC_Q3 = (uint32_t)v;
}
static void supk_stack_significance(system_t *sys, uint32_t inserted_at)
{
    uint32_t v = 0x58000001u;                      /* type 1 (bits 0-1 = 01), size 3 (bits 2-4 = 011), length 1; the same word SIG stacks */
    mem_write32_acr(sys, sys->cpu->SF,     v, cpu_get_acr(sys));
    mem_write32_acr(sys, sys->cpu->SF + 4, inserted_at - 1u, cpu_get_acr(sys));
    sys->cpu->SF += 8;                                /* two words */
}

static void op_supk(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg;
    (void)operand;
    s2s_t s;
    if (!s2s_begin(sys, 0x94, 2, false, false, &s)) return;
    uint8_t  acs   = cpu_get_acs(sys);
    uint32_t addr  = sys->cpu->DR_HI;
    uint8_t  cc    = sys->cpu->cc;
    uint8_t  zone  = (sys->cpu->SSR & SSR_ISO) ? 0x3u : 0xFu;
    /* "a copy of the literal byte (bits 24-31 of B if the 16-bit instruction format is
     * used)".  In the 32-bit form the instruction carries its own literal byte and the
     * mask byte is "ignored (reserved)", so the two are read from different places. */
    uint8_t  lit   = s.wide ? s.literal : (uint8_t)sys->cpu->B;
    uint32_t L     = s.length;
    if (L == 0u) { sys->master_beats += 5; return; }        /* a null operation */
    if (L > 128u) {
        fprintf(stderr, "[CPU] SUPK 94 with L = %u: 10.14 says the result is UNDEFINED "
                "for L > 128 -- nothing written\n", L);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    uint64_t digits = dec_digit_mask(acs);
    unsigned W = (acs == 2) ? 64u : 32u;
    for (uint32_t k = 0; k < L; k++) {
        /* "bits 0-3 of ACC" are numbered from the LEFT: the most significant (leftmost) digit */
        unsigned d = acs == 3 ? (unsigned)(sys->cpu->ACC >> 28)
                              : (unsigned)((accm_get(sys, acs) >> (W - 4u)) & 0xFu);
        uint8_t  byte;
        if (d == 0u && cc == 0u) {
            byte = lit;                          /* the ONLY 'insert literal' cell */
        } else {
            byte = (uint8_t)((zone << 4) | d);   /* 'insert digit': prefix the digit */
        }
        mem_write8_acr(sys, addr + k, byte, cpu_get_acr(sys));
        if (d != 0u) {
            if (cc == 0u) supk_stack_significance(sys, addr + k);
            cc = 2u;
        }
        /* ACC is decimally shifted UP one place, removing the leftmost digit; the sign (nibble 0) is untouched. */
        if (acs == 3) {
            const unsigned __int128 a = acc128_get(sys), field = ~(unsigned __int128)0xF;
            acc128_put(sys, (a & 0xF) | (((a & field) << 4) & field));
        } else {
            uint64_t acc_now = accm_get(sys, acs);
            uint64_t sign    = acc_now & 0xFULL;
            accm_put(sys, acs, sign | ((acc_now & digits) << 4 & digits));
        }
    }
    s2s_advance_dr(sys, L);
    if (cc == 2u || cc == 3u)
        cc = dec_negative(acs == 3 ? (uint64_t)(sys->cpu->ACC_Q3 & 0xFu) : accm_get(sys, acs), acs) ? 3u : 2u;
    cpu_set_cc(sys, cc);   /* in the PSR too: an interrupt before the JCC that tests it reloads CC from there */
    cpu_clear_ov(sys);                            /* "OV is cleared" */
    sys->master_beats += 5;
}

/* THE DECIMAL FORMAT -- Order Code 9.31 and Fig 50 (ocp.pdf pp132-133, sheets
 * 9.31-9.32), read at the source because six handlers were doing BINARY
 * arithmetic in decimal instructions.
 *
 *     Decimal numbers are held in the accumulator or in store in packed decimal
 *     format.  Each digit is represented in a hexadecimal form so that two
 *     digits are held to a byte.  The 4 least significant bits of a decimal
 *     number contain the sign of the whole number.
 *
 *     Thus a decimal number in this form always contains an odd number of
 *     digits, i.e. 7, 15 or 31 bits corresponding to ACC sizes 32, 64 or 128.
 *     Results generated by decimal operations have sign codes as follows:
 *         #C for positive numbers, #D for negative numbers.
 *
 * Fig 50 draws the 32-bit case as seven digit nibbles and a sign nibble:
 *
 *     | d | d | d | d | d | d | d | S |
 *
 * and tabulates where the sign sits by accumulator width:
 *
 *     32 bits ->  7 digits -> sign at bits 28-31
 *     64 bits -> 15 digits -> sign at bits 60-63
 *    128 bits -> 31 digits -> sign at bits 124-127
 *
 * with the sign code itself being wider than one value:
 *
 *     Positive  1010 (#A), 1100 (#C), 1110 (#E), 1111 (#F)
 *     Negative  1011 (#B), 1101 (#D)
 *     All other values are undefined.
 *
 * So a negative test is a membership test on the sign nibble, not an equality
 * test against #D, and #A is positive.  A zero result is positive: "Zero results
 * will have sign code #C".  Results are always written with #C or #D.
 *
 * WHY THE OLD CODE WAS WRONG, AND WHY IT WAS NOT VISIBLE.  op_dad, op_dsb,
 * op_drsb, op_dmy, op_ddv and op_drdv were `ACC += operand`, `ACC -= operand`,
 * `ACC = operand - ACC`, `ACC *= operand`, `ACC /= operand` and
 * `ACC = operand / ACC` -- binary arithmetic on a packed-decimal word.  That is
 * not a rounding difference: a packed decimal number read as binary is a
 * different number entirely, so 12 + 34 in BCD is 0x0046 and the old handler
 * computed 0x12 + 0x34.  Every one of them also called update_psr_flags, and all
 * six sheets end "CC : Unaltered".
 *
 * Not modelled, as everywhere else in this group: the interrupt.  9.32 says "OV
 * is set and interrupt occurs unless a decimal overflow is masked", and 9.38
 * names a zero-divide interrupt.  Masking does not exist here yet (see the
 * deferred note in ORDER-CODE.md), so the flag is set and the fault is reported.
 *
 * Overflow representation follows 9.32 exactly: "the result is correctly
 * represented (including the sign digit) apart from the overflowed digit", so the
 * magnitude is reduced modulo the digit capacity rather than left undefined. */
#define DEC_SIGN_POS 0xCu                  /* #C, what results use */
#define DEC_SIGN_NEG 0xDu                  /* #D */

static inline unsigned dec_digits(uint8_t acs) { return (acs == 2) ? 15u : 7u; }
static inline unsigned dec_sign_shift(uint8_t acs) { (void)acs; return 0u; }   /* the sign is the LEAST significant nibble (9.31 fig 50: bits 60-63 numbered from the left) */
static inline uint64_t dec_digit_mask(uint8_t acs) {
    return (acs == 2) ? 0xFFFFFFFFFFFFFFF0ULL : 0xFFFFFFF0ULL;
}
/* The first magnitude that does NOT fit: 10^7 and 10^15. */
static inline uint64_t dec_limit(uint8_t acs) {
    return (acs == 2) ? 1000000000000000ULL : 10000000ULL;
}
static inline bool dec_negative(uint64_t v, uint8_t acs) {
    unsigned s = (unsigned)((v >> dec_sign_shift(acs)) & 0xFu);
    return (s == 0xBu || s == 0xDu);       /* #B and #D are the negative codes */
}
/* PACKED BCD IS NOT A BINARY INTEGER.  Each nibble is ONE decimal digit, so the
 * digit field of 40 is 0x040 and the magnitude is forty -- while reading that
 * same field as binary gives sixty-four.  These two functions are the whole
 * difference between packed-decimal arithmetic and the placeholder that was here
 * before, and an earlier version of this code got it wrong in a way that
 * produced plausible-looking answers: it used the digit field as a binary
 * magnitude and wrote results back raw, so 40 + 2 came out as 0x42 -- which is
 * ALSO the packed form of 42, and read as a pass. */
static inline uint64_t dec_unpack(uint64_t v, uint8_t acs) {
    unsigned n = dec_digits(acs);
    uint64_t m = 0, p = 1;
    for (unsigned i = 0; i < n; i++) {
        m += (uint64_t)((v >> (4u * (i + 1u))) & 0xFu) * p;
        p *= 10u;
    }
    return m;
}
static inline uint64_t dec_encode(uint64_t m, uint8_t acs) {
    unsigned n = dec_digits(acs);
    uint64_t v = 0;
    for (unsigned i = 0; i < n; i++) {
        v |= (m % 10u) << (4u * (i + 1u));
        m /= 10u;
    }
    return v;
}
static inline uint64_t dec_pack(uint64_t mag, bool neg, uint8_t acs) {
    return dec_encode(mag, acs)
         | ((uint64_t)(neg ? DEC_SIGN_NEG : DEC_SIGN_POS) << dec_sign_shift(acs));
}
static inline uint64_t dec_acc_get(system_t *sys, uint8_t acs) {
    /* ACC is the MOST significant word, as in LSD/ST/LUH/descriptors (it was ACC_HI:ACC) */
    return (acs == 2) ? (((uint64_t)sys->cpu->ACC << 32) | sys->cpu->ACC_HI)
                      : (uint64_t)sys->cpu->ACC;
}
static inline void dec_acc_put(system_t *sys, uint8_t acs, uint64_t v) {
    if (acs == 2) { sys->cpu->ACC = (uint32_t)(v >> 32); sys->cpu->ACC_HI = (uint32_t)v; }
    else sys->cpu->ACC = (uint32_t)v;
}
/* Sign-aware decimal addition, which 9.32 gives as the definition of BOTH
 * instructions: "The subtraction operation is equivalent to changing the sign of
 * the operand and adding."  DSB is therefore add(-operand) and 9.33's DRSB is
 * add with ACC's sign flipped. */
static bool dec_add(uint64_t amag, bool aneg, uint64_t bmag, bool bneg,
                    uint8_t acs, uint64_t *out_mag, bool *out_neg) {
    uint64_t mag; bool neg;
    if (aneg == bneg) { mag = amag + bmag; neg = aneg; }
    else if (amag >= bmag) { mag = amag - bmag; neg = aneg; }
    else                  { mag = bmag - amag; neg = bneg; }
    bool ovf = (mag >= dec_limit(acs));
    if (ovf) mag %= dec_limit(acs);        /* keep the low digits: 9.32 */
    if (mag == 0) neg = false;             /* "Zero results ... sign code #C" */
    *out_mag = mag; *out_neg = neg;
    return ovf;
}
/* Every decimal instruction starts here: reject the two ACS values this machine
 * does not model, and report rather than trap for the rest as the rest of the
 * chapter does.  Returns false when the caller should simply stop. */
static bool dec_acs_ok(system_t *sys, uint8_t acs, uint8_t opcode) {
    if (acs == 1 || acs == 2) return true;
    fprintf(stderr, "[CPU] decimal %02X with ACS = %u: only 32- and 64-bit "
            "accumulators are modelled -- ACC unchanged\n", opcode, acs);
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
    return false;
}

/* COMA 0x98 and EXPA 0x88 are the 1900/2900 character-bridging pair.  Order
 * Code 11.1: "These instructions use the primary format", so despite being
 * listed in the SFL card's secondary-function list (abbreviated to COM and
 * EXP) they are primary functions. */
/* THE 1900/2900 CHARACTER BRIDGE (11.1, ocp.pdf p178 sheet 11.1, Fig 67 p179).
 *
 * The two instructions pack and unpack 6-bit 1900 characters inside the 8-bit
 * bytes of the accumulator, and the sheet defines both forms exactly:
 *
 *   Unpacked: bits 0,1 are 00 and bits 2-7 hold one character; then 00 again
 *              at 8,9 and a character at 10-15; and so on to the top.
 *              ACS = 32 -> fields at 2-7, 10-15, 18-23, 26-31
 *              ACS = 64 -> fields at 2-7 ... 58-63
 *
 *   Packed:   the same characters laid out contiguously, six bits apart, starting
 *             a quarter of the way in so the leading byte(s) are zeroed:
 *              ACS = 32 -> bits 0-7 = 0, fields at 8-13, 14-19, 20-25, 26-31
 *              ACS = 64 -> bits 0-15 = 0, fields at 16-21 ... 58-63
 *
 * Fig 67 draws both, and the "00 / 6 bits / 00 / 6 bits" annotation on the
 * unpacked row is what fixes the two-bit skip: reading the unpacked form as
 * whole bytes would be an off-by-two on every character after the first.
 *
 * The offset is therefore a quarter of the accumulator width -- 8 at ACS = 32,
 * 16 at ACS = 64 -- and that is
 * what makes the sheet's "generating zeros in bits 0-7 or 0-15, depending on
 * ACS" come out right: the ACS = 64 case needs two bytes of zero, not one,
 * because it carries twice as many characters into a field twice as wide.
 *
 * Both handlers used to be `cpu_report_unimplemented` no-ops, which is honest
 * but leaves a specified, fully determined, two-instruction group unimplemented
 * on the one subject where the Order Code is unambiguous: the field positions
 * are tabulated and the figure redraws them.  There is no guesswork here.
 *
 * Not modelled: ACS = 128, which 12.9/13.8 names as the program error for
 * exactly these two instructions ("ACS = 128 bits and Compress/Expand ACC") and
 * which this machine does not carry.  ACS = 0 is rejected by the same test.
 *
 * "Operand length: Not applicable, literal must be specified" is noted rather
 * than enforced, for the same reason as CBIN/CDEC (9.43/9.44, whose sheets carry
 * the identical line): the Order Code lists no program error for the other forms,
 * 12.2 covers only INDIRECT forms, and SFL_manual chapter 15 gives COMA a
 * 16-bit length -- which is the k" = 6 operand form, not the literal.  Inventing
 * a fault the specification does not list would break the one spelling the
 * secondary source says is legal.  The operand has no effect either way.
 *
 * The sheet states neither a CC line nor a comparison, so CC is left alone. */
static uint64_t coma_exp_convert(uint64_t v, uint8_t acs, bool expand)
{
    unsigned width   = (acs == 2) ? 64u : 32u;   /* bits in the accumulator */
    unsigned n       = width / 8u;               /* characters carried */
    unsigned pbase   = width / 4u;               /* where the packed run starts */
    uint64_t r = 0;
    for (unsigned i = 0; i < n; i++) {
        unsigned ushift = 8u * i + 2u;           /* unpacked: low six of byte i */
        unsigned pshift = pbase + 6u * i;         /* packed: contiguous, 6 apart */
        unsigned s = expand ? pshift : ushift;   /* EXPA reads packed, COMA reads unpacked */
        unsigned d = expand ? ushift : pshift;
        r |= ((v >> s) & 0x3Fu) << d;
    }
    return r;
}

/* "These instructions require ACS = 32 or 64 bits."  Returns false when the
 * caller should simply stop. */
static bool coma_exp_acs_ok(system_t *sys, uint8_t acs, uint8_t opcode)
{
    if (acs == 1 || acs == 2) return true;
    fprintf(stderr, "[CPU] %02X with ACS = %u: 11.1 requires a 32- or 64-bit "
            "accumulator and 12.9/13.8 makes 128 bits a program error -- "
            "ACC unchanged\n", opcode, acs);
    cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
    return false;
}

static void op_expa(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;          /* "Operand length: Not applicable" */
    uint8_t acs = cpu_get_acs(sys);
    if (!coma_exp_acs_ok(sys, acs, 0x88)) return;
    uint64_t r = coma_exp_convert(dec_acc_get(sys, acs), acs, true);
    if (acs == 2) { sys->cpu->ACC = (uint32_t)(r >> 32); sys->cpu->ACC_HI = (uint32_t)r; }
    else { sys->cpu->ACC = (uint32_t)r; sys->cpu->ACC_HI = 0u; }
    cpu_clear_ov(sys);                  /* "OV is cleared" */
    sys->master_beats += 2;
}

static void op_coma(system_t *sys, uint8_t reg, uint32_t operand)
{
    (void)reg; (void)operand;          /* "Operand length: Not applicable" */
    uint8_t acs = cpu_get_acs(sys);
    if (!coma_exp_acs_ok(sys, acs, 0x98)) return;
    uint64_t r = coma_exp_convert(dec_acc_get(sys, acs), acs, false);
    if (acs == 2) { sys->cpu->ACC = (uint32_t)(r >> 32); sys->cpu->ACC_HI = (uint32_t)r; }
    else { sys->cpu->ACC = (uint32_t)r; sys->cpu->ACC_HI = 0u; }
    cpu_clear_ov(sys);                  /* "OV is cleared" */
    sys->master_beats += 2;
}

static void op_dad(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.32 Decimal Add (DAD) #D0, ocp.pdf p134 sheet 9.33.  CC: Unaltered. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0xD0)) return;
    uint64_t acc = dec_acc_get(sys, acs);
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    uint64_t b = b_raw;
    uint64_t mag; bool neg;
    bool ovf = dec_add(dec_unpack(acc, acs), dec_negative(acc, acs),
                       dec_unpack(b, acs), dec_negative(b, acs),
                       acs, &mag, &neg);
    dec_acc_put(sys, acs, dec_pack(mag, neg, acs));
    if (ovf) sys->cpu->PSR |= PSR_OV; else sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->master_beats += 4;
}
static void op_dsb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.32 Decimal Subtract (DSB) #D2.  "The subtraction operation is equivalent
     * to changing the sign of the operand and adding."  CC: Unaltered. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0xD2)) return;
    uint64_t acc = dec_acc_get(sys, acs);
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    uint64_t b = b_raw;
    uint64_t mag; bool neg;
    bool ovf = dec_add(dec_unpack(acc, acs), dec_negative(acc, acs),
                       dec_unpack(b, acs), !dec_negative(b, acs),
                       acs, &mag, &neg);
    dec_acc_put(sys, acs, dec_pack(mag, neg, acs));
    if (ovf) sys->cpu->PSR |= PSR_OV; else sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->master_beats += 4;
}
static void op_drsb(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.33 Decimal Reverse Subtract (DRSB) #D4: "As for Decimal subtract (9.32)
     * except that the difference left in ACC is formed by subtracting the
     * original contents from the operand."  So it is 9.32 with ACC's sign
     * flipped, not the operand's.  CC: Unaltered. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0xD4)) return;
    uint64_t acc = dec_acc_get(sys, acs);
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    uint64_t b = b_raw;
    uint64_t mag; bool neg;
    bool ovf = dec_add(dec_unpack(acc, acs), !dec_negative(acc, acs),
                       dec_unpack(b, acs), dec_negative(b, acs),
                       acs, &mag, &neg);
    dec_acc_put(sys, acs, dec_pack(mag, neg, acs));
    if (ovf) sys->cpu->PSR |= PSR_OV; else sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->master_beats += 4;
}
static void op_dmy(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.36 Decimal Multiply (DMY) #DA, ocp.pdf p136 sheet 9.35: "The product of
     * the contents of ACC and the operand is left in ACC.  If the product exceeds
     * ACC capacity the result is undefined, OV is set ... Otherwise OV is
     * cleared."  CC: Unaltered. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0xDA)) return;
    uint64_t acc = dec_acc_get(sys, acs);
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    uint64_t b = b_raw;
    uint64_t amag = dec_unpack(acc, acs), bmag = dec_unpack(b, acs);
    /* 15 x 15 decimal digits needs ~100 bits, so the product is formed at 128
     * and reduced: that is what lets the overflowed case still report the digits
     * that did fit, as 9.32 requires of the rest of the group. */
    unsigned __int128 prod = (unsigned __int128)amag * (unsigned __int128)bmag;
    uint64_t limit = dec_limit(acs);
    bool ovf = (prod >= (unsigned __int128)limit);
    uint64_t mag = (uint64_t)(prod % (unsigned __int128)limit);
    bool neg = dec_negative(acc, acs) ^ dec_negative(b, acs);
    if (mag == 0) neg = false;
    dec_acc_put(sys, acs, dec_pack(mag, neg, acs));
    if (ovf) sys->cpu->PSR |= PSR_OV; else sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    sys->master_beats += 4;
}
static void op_dmyd(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.37 Decimal Multiply Double (DMYD) #DC, ocp.pdf pp136-137 sheets
     * 9.35-9.36: "The double-length product of the contents of ACC and the
     * operand is left in ACC, ACS BEING DOUBLED in the course of the operation.
     * OV IS CLEARED.  ACS = 128 bits is not permitted."  CC: Unaltered.
     *
     * Doubling the width is what makes this different from DMY rather than a
     * wider version of it: at ACS = 32 the operands are 7 digits each, so the
     * product is up to 14 digits, and the result lives in a 64-bit accumulator
     * whose 15 digits hold it with room to spare.  The capacity therefore
     * genuinely grows with ACS, which is the point of the instruction, so this
     * is NOT the overflow path -- unlike DMY, OV is simply cleared.
     *
     * ACS = 64 would double to 128, which the sheet forbids and this machine does
     * not model, so that is refused rather than approximated: 15 x 15 digits
     * needs a 30-digit result and there is nowhere to put it. */
    uint8_t acs = cpu_get_acs(sys);
    if (acs != 1) {
        fprintf(stderr, "[CPU] DMYD with ACS = %u: this operation DOUBLES the "
                "width, so it requires ACS = 32 and 32 -> 128 is not permitted "
                "(9.37) -- ACC unchanged\n", acs);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    uint64_t acc = accm_get(sys, 1);
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    uint64_t b = b_raw;
    unsigned __int128 prod = (unsigned __int128)dec_unpack(acc, 1)
                           * (unsigned __int128)dec_unpack(b, 1);
    uint64_t mag = (uint64_t)(prod % (unsigned __int128)dec_limit(2));
    bool neg = dec_negative(acc, 1) ^ dec_negative(b, 1);
    if (mag == 0) neg = false;
    cpu_set_acs(sys, 2);                          /* ACS' = 2ACS = 64 bits */
    accm_put(sys, 2, dec_pack(mag, neg, 2));
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;            /* cleared, per 9.37 */
    /* CC unaltered. */
    sys->master_beats += 4;
}

static void op_ddv(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.38 Decimal Divide (DDV) #9A, ocp.pdf p137 sheet 9.36: ACC divided by the
     * operand, unrounded quotient left in ACC, "OV is cleared".  A zero divisor
     * -- "all its numeric digits are zeros", so the sign nibble does not count --
     * leaves the result undefined, still clears OV, and raises the zero-divide
     * interrupt unless masked.  CC: Unaltered. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0x9A)) return;
    uint64_t acc = dec_acc_get(sys, acs);
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    uint64_t b = b_raw;
    uint64_t bmag = dec_unpack(b, acs);
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;      /* cleared on every path */
    if (bmag == 0) {
        fprintf(stderr, "[CPU] DDV by zero at 0x%08X: result undefined, "
                "OV cleared\n", sys->cpu->PC);
        sys->master_beats += 4;
        return;
    }
    uint64_t mag = (dec_unpack(acc, acs)) / bmag;
    bool neg = dec_negative(acc, acs) ^ dec_negative(b, acs);
    if (mag == 0) neg = false;
    dec_acc_put(sys, acs, dec_pack(mag, neg, acs));
    sys->master_beats += 4;
}
static void op_dmdv(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.40 Decimal Remainder Divide (DMDV) #9E, ocp.pdf p138 sheet 9.37 -- the
     * packed-decimal counterpart of IMDV, and with the same shape:
     *
     *     The contents of ACC are divided by the operand; the quotient is left
     *     in ACC, and the remainder is stacked, CAUSING SF TO BE INCREMENTED.
     *     All these quantities are of length ACS.  OV IS CLEARED.
     *     The quotient value is such as to produce a remainder which is either
     *     zero, or of the same sign as the dividend and numerically less than
     *     the divisor.
     *     CC is set ... 0 Remainder zero, or remainder > 0, divisor > 0
     *                   1 Remainder > 0, divisor < 0
     *                   2 Remainder < 0, divisor > 0
     *                   3 Remainder < 0, divisor < 0
     *
     * That CC is the same sign-pair encoding Fig 49 gives for the integer
     * remainder divide, over the REMAINDER and the DIVISOR, so cc_sign_pair
     * serves both -- which is the second instruction pair in this tree to share
     * it after 9.17.  A zero divisor leaves quotient, remainder and CC all
     * undefined while still clearing OV, and raises the zero-divide interrupt
     * unless masked, which is the reporting shape the rest of this group uses.
     *
     * TOS is one word, so at ACS = 2 the 15-digit remainder does not fit and its
     * upper half is discarded; SF still advances by the full ACS, which is the
     * observable part. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0x9E)) return;
    uint64_t acc = dec_acc_get(sys, acs);
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    uint64_t b = b_raw;
    uint64_t amag = dec_unpack(acc, acs), bmag = dec_unpack(b, acs);
    bool aneg = dec_negative(acc, acs), bneg = dec_negative(b, acs);
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;          /* cleared on every path */
    if (bmag == 0) {
        fprintf(stderr, "[CPU] DMDV by zero at 0x%08X: quotient, remainder and "
                "CC undefined, OV cleared\n", sys->cpu->PC);
        sys->master_beats += 4;
        return;
    }
    uint64_t q   = amag / bmag;
    uint64_t rem = amag % bmag;
    bool qneg = aneg ^ bneg;
    bool rneg = aneg && (rem != 0);             /* the remainder takes the
                                                 * dividend's sign, per 9.40 */
    dec_acc_put(sys, acs, dec_pack(q, qneg, acs));
    cpu_stack_put(sys, 0, (uint32_t)dec_pack(rem, rneg, acs));
    sys->cpu->SF += acs * 4u;                    /* stacking the remainder */
    cpu_set_cc(sys, (rem == 0) ? 0u
                     : cc_sign_pair(rneg ? -1 : 1, bneg ? -1 : 1));
    sys->master_beats += 4;
}

static void op_drdv(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.39 Decimal Reverse Divide (DRDV) #9C: "exactly as for Divide (9.38)
     * except that the operand is the dividend and the contents of ACC the
     * divisor."  The old handler had this backwards as well as binary -- it
     * divided by ACC while skipping the case ACC == 0 silently.  CC: Unaltered. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0x9C)) return;
    uint64_t acc = dec_acc_get(sys, acs);
    uint32_t b_raw;
    if (!arith_operand(sys, operand, &b_raw)) return;
    uint64_t b = b_raw;
    uint64_t amag = dec_unpack(acc, acs);
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    if (amag == 0) {
        fprintf(stderr, "[CPU] DRDV with a zero divisor (ACC) at 0x%08X: result "
                "undefined, OV cleared\n", sys->cpu->PC);
        sys->master_beats += 4;
        return;
    }
    uint64_t mag = (dec_unpack(b, acs)) / amag;
    bool neg = dec_negative(acc, acs) ^ dec_negative(b, acs);
    if (mag == 0) neg = false;
    dec_acc_put(sys, acs, dec_pack(mag, neg, acs));
    sys->master_beats += 4;
}
/* DCP (D6) -- SFL.md 11.4: "Decimal compare | ACC = OP,..; CC': 0 ACC=OP,
 * 1 ACC<OP, 2 ACC>OP".
 *
 * It set PSR_ZERO and PSR_NEG, which alias bit 12 (the escape-exit flag) and
 * bit 14 (OVERFLOW) -- so "ACC < OP" set the overflow bit and the condition code
 * was never written.  Now routed through cpu_set_cc like every other compare.
 *
 * A previous inventory note claimed DCP "already sets cc correctly".  That was
 * wrong: it confused this handler with a different one further down the file
 * that does assign cc.  The same note is the reason CPB was missed for a round
 * as well.  Reading the handler rather than trusting a grep across a 3,500-line
 * file is the lesson, and it is the same one as the six silent no-ops. */
static void op_dcp(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.34 Decimal Compare (DCP) #D6, ocp.pdf p134 sheet 9.33: "The operand is
     * compared with the contents of ACC.  ACC and OV are unaltered, CC is set to
     * indicate the result of the comparison."
     *
     * A SIGNED comparison of packed decimal values, which the old
     * `(a == v) ? 0 : (a < v) ? 1 : 2` on the raw words could not be: the sign
     * nibble is the most significant field, so as unsigned words every negative
     * number sorts above every positive one -- -5 read as 0xD0000005 came out
     * GREATER than +9 at 0xC0000009.  Sign first, then magnitude, and the
     * magnitude comparison inverts when both are negative. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0xD6)) return;
    uint32_t v;
    if (!arith_operand(sys, operand, &v)) return;
    uint32_t a = sys->cpu->ACC;
    bool aneg = dec_negative(a, acs), vneg = dec_negative(v, acs);
    uint64_t amag = dec_unpack(a, acs), vmag = dec_unpack(v, acs);
    uint8_t cc;
    /* 9.34 spells out the equality case, and it is not "same sign": equality also
     * holds "if the sign digits are opposite but all the numeric digits of both
     * are zeros".  So +0 and -0 compare equal, which a sign-first test gets wrong
     * in the same way it got -5 < 9 wrong before. */
    if (amag == 0 && vmag == 0) cc = 0u;
    else if (aneg != vneg)      cc = aneg ? 1u : 2u;   /* negative sorts lower */
    else if (amag == vmag)     cc = 0u;
    else if (amag < vmag)      cc = aneg ? 2u : 1u;   /* -2 < -1, so inverted */
    else                       cc = aneg ? 1u : 2u;
    cpu_set_cc(sys, cc);
    /* ACC and OV unaltered -- so no cpu_clear_ov here. */
    sys->master_beats += 2;
}
static void op_dsh(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg;
    /* 9.35 Decimal Shift (DSH) #D8, ocp.pdf pp135-136 sheets 9.34-9.35:
     *
     *     The LEAST SIGNIFICANT 7 BITS of the operand specify the amount by
     *     which the contents of ACC are to be shifted.  This amount is
     *     interpreted as a signed integer (i) in the range -64 to +63.  Other
     *     bits of the operand are ignored.
     *     If the integer is positive (=i) all but the LEAST SIGNIFICANT 4 BITS
     *     of ACC are shifted 4i binary places to the left.  The sign digit is
     *     unaltered.  If any of the bits shifted off the leftmost end of ACC are
     *     1's, OV IS SET ... OV is cleared if all the bits shifted off are
     *     zeros.  Zero bits are inserted in the bit position adjacent to the sign
     *     digit as shifting proceeds.
     *     If the amount of shift is negative (= -i) all except the least
     *     significant 4 bits of ACC are shifted 4i binary places to the right.
     *     OV IS CLEARED.  The sign digit is unaltered.  Bits shifted out of the
     *     position to the left of the sign are lost.  Zeros are inserted at the
     *     most significant end of ACC.
     *     CC : Unaltered.
     *
     * THREE THINGS ARE EASY TO GET WRONG, and all three are stated above.
     *
     *   - THE COUNT IS THE LOW 7 BITS, range -64..+63 -- the same convention as
     *     9.26 USH, and the opposite of 9.15 ISH's plain 5-bit mask.
     *   - THE LOWEST DIGIT DOES NOT MOVE.  "All but the least significant 4 bits"
     *     for a left shift and "all except the least significant 4 bits" for a
     *     right one: in BOTH directions the low nibble is held.  It is a guard
     *     digit, and a shift that carried it would quietly scale the value twice.
     *   - THE SIGN NIBBLE IS NOT PART OF THE SHIFTED FIELD either, so a left
     *     shift cannot turn a positive number negative by running into it.
     *
     * The shift is in BINARY PLACES within a packed-decimal word -- "4i binary
     * places" -- so it moves whole nibbles, and no BCD conversion happens: a
     * decimal shift is a scaling of the digit string, not arithmetic on a
     * magnitude.  That is why this is not routed through dec_unpack/dec_encode.
     *
     * OV distinguishes the directions, as it does for 9.15 ISH: a left shift
     * reports the bits it lost, a right shift cannot lose any and clears OV. */
    uint8_t acs = cpu_get_acs(sys);
    if (acs != 3 && !dec_acs_ok(sys, acs, 0xD8)) return;
    uint32_t raw;
    if (!arith_operand(sys, operand, &raw)) return;
    /* Low 7 bits, sign-extended -- same reading as 9.26 USH. */
    int32_t i = (int32_t)(raw & 0x7Fu);
    if (i & 0x40) i -= 0x80;
    unsigned shift = (unsigned)(i < 0 ? -i : i) * 4u;   /* 4i binary places */
    if (acs == 3) {                                      /* a 124-bit digit field above the sign */
        const unsigned __int128 v = acc128_get(sys), body = v >> 4,
                                field = ((unsigned __int128)1 << 124) - 1u;
        unsigned __int128 out = 0, lost = 0;
        if (i > 0) {
            lost = shift >= 124u ? body : body >> (124u - shift);
            if (shift < 124u) out = (body << shift) & field;
        } else if (shift < 124u) out = body >> shift;
        if (lost) sys->cpu->PSR |= PSR_OV;
        else      sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        acc128_put(sys, (out << 4) | (v & 0xF));
        sys->master_beats += 4;
        return;
    }
    /* The SIGN is the least significant nibble (held); the digit field above it shifts. */
    uint64_t v = dec_acc_get(sys, acs);
    uint64_t sign = v & 0xFULL;
    uint64_t body = (v & dec_digit_mask(acs)) >> 4;
    unsigned w = 4u * dec_digits(acs);                   /* width of the digit field */
    uint64_t body_mask = (w >= 64u) ? ~0ULL : ((1ULL << w) - 1u);
    uint64_t out;
    if (i >= 0) {
        uint64_t lost = (shift == 0u) ? 0
                      : (shift >= w)  ? body
                                       : ((body >> (w - shift)) & body_mask);
        out = (shift >= w) ? 0 : ((body << shift) & body_mask);
        if (lost) sys->cpu->PSR |= PSR_OV;
        else      sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    } else {
        out = (shift >= w) ? 0 : ((body >> shift) & body_mask);
        sys->cpu->PSR &= ~(uint32_t)PSR_OV;
    }
    uint64_t nv = ((out << 4) & dec_digit_mask(acs)) | sign;
    dec_acc_put(sys, acs, nv);
    /* CC unaltered. */
    sys->master_beats += 4;
}

static void op_cbin(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;              /* "The operand is ignored" */
    /* 9.43 Convert To Binary (CBIN) #DE, ocp.pdf p144 sheet 9.43:
     *
     *     The signed integer in ACC is converted from the packed decimal
     *     representation to fixed-point binary representation, with 2's
     *     complement sign convention.  If ACS = 128 bits it is halved; in this
     *     case overflow may occur if the number lies outside the range -2^63 to
     *     +(2^63-1) ... Otherwise OV IS CLEARED.
     *     CC : Unaltered.
     *
     * "Operand length: Not applicable.  Literal must be specified" -- so the
     * operand is not merely unused, it is required to be the literal form, which
     * is how the sheet says an instruction with no operand is spelled.
     *
     * The conversion is exactly dec_unpack plus a sign, because packed decimal
     * and fixed-point binary hold the same magnitude once the nibbles are read
     * as digits.  That is the whole reason the digit field must NOT be treated
     * as a binary integer: 0x000040 is forty as packed decimal and sixty-four as
     * binary, and CBIN is the instruction that tells you which.
     *
     * Neither modelled width can overflow: 7 digits top out at 9,999,999 and 15
     * at 999,999,999,999,999, both far inside their fixed-point ranges.  The
     * overflow clause in the sheet belongs to the ACS = 128 case, where 31 digits
     * are halved into 64 bits -- and that width is not modelled, so it is refused
     * rather than approximated. */
    uint8_t acs = cpu_get_acs(sys);
    if (!dec_acs_ok(sys, acs, 0xDE)) return;
    uint64_t acc = accm_get(sys, acs);
    uint64_t mag = dec_unpack(acc, acs);
    int64_t v = dec_negative(acc, acs) ? -(int64_t)mag : (int64_t)mag;
    /* Written as a fixed-point integer, NOT re-packed: the result is binary. */
    if (acs == 2) {
        acc64_ms_put(sys, (uint64_t)v);
    } else {
        sys->cpu->ACC    = (uint32_t)(int32_t)v;
        sys->cpu->ACC_HI = 0;
    }
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;            /* cleared: cannot overflow */
    /* CC unaltered. */
    sys->master_beats += 4;
}

static void op_cdec(system_t *sys, uint8_t reg, uint32_t operand) {
    (void)reg; (void)operand;              /* "The operand is ignored" */
    /* 9.44 Convert to Decimal (CDEC) #EE, ocp.pdf p145 sheet 9.44:
     *
     *     The contents of ACC, a signed fixed-point integer, are converted to
     *     standard decimal form in ACC (see 9.31).  ACS IS DOUBLED.  OV IS
     *     CLEARED.  ACS = 128 bits is not permitted.
     *     CC : Unaltered.
     *     Program errors: ACS = 128 bits.
     *
     * The doubling is not a formality and gives the instruction away: a signed
     * 32-bit integer reaches 2,147,483,648, which needs TEN decimal digits, and
     * 9.31 gives an ACS = 32 accumulator exactly SEVEN.  So the destination
     * cannot be the source width, which is why the sheet says ACS' = 2 x ACS
     * rather than leaving it alone as 9.31's own conversions do.
     *
     * The doubling therefore only has to be honoured in the direction that
     * works: 32 -> 64.  At ACS = 64 it would produce 128, which the sheet forbids
     * and this machine does not model, so that is a program error rather than a
     * silent truncation of a 64-bit range into 15 digits. */
    uint8_t acs = cpu_get_acs(sys);
    if (acs == 2) {                               /* 64 -> 128 bits: up to 20 of the 31 digits */
        const int64_t w = (int64_t)(((uint64_t)sys->cpu->ACC << 32) | sys->cpu->ACC_HI);
        uint64_t m = w < 0 ? 0u - (uint64_t)w : (uint64_t)w;
        unsigned __int128 d = w < 0 ? DEC_SIGN_NEG : DEC_SIGN_POS;
        for (unsigned k = 4; m != 0u; k += 4, m /= 10u) d |= (unsigned __int128)(m % 10u) << k;
        cpu_set_acs(sys, 3);
        acc128_put(sys, d);
        sys->cpu->PSR &= ~(uint32_t)PSR_OV;
        sys->master_beats += 4;
        return;
    }
    if (acs != 1) {
        fprintf(stderr, "[CPU] CDEC with ACS = 128 is a program error (9.44) -- ACC unchanged\n");
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return;
    }
    int32_t v = (int32_t)sys->cpu->ACC;
    uint64_t mag = (v < 0) ? (uint64_t)(-(int64_t)v) : (uint64_t)v;
    bool neg = (v < 0);
    if (mag == 0) neg = false;                    /* zero is #C, per 9.31 */
    cpu_set_acs(sys, 2);                          /* ACS' = 2ACS = 64 bits */
    accm_put(sys, 2, dec_pack(mag, neg, 2));
    sys->cpu->PSR &= ~(uint32_t)PSR_OV;            /* cleared, per 9.44 */
    /* CC unaltered. */
    sys->master_beats += 4;
}

/* CHAPTER 9'S REAL GROUP, which is now ONE family on ONE register.
 *
 * This block used to record a defect: every handler in RAD/RSB/RRSB/RCP/RMY/RMYD/
 * RDV/RRDV/RDVD computed in C `double` and stored into `FP_ACC`, so the register the
 * manual's effect rows name (ACC, always) was never written, a register the rows do
 * not name was, and the result was truncated to 32 bits on every operation.  That is
 * fixed: the group works on ACC in fig 44's format (ORDER-CODE.md:2041, the value
 * `SF x 16^(C-64)` with the fraction a raw field of 24/56 bits at ACS = 32/64), and
 * the C `double` is gone from all of it.
 *
 * FP_ACC IS GONE.  This block used to say it was "the REGISTER the conversions FLT
 * (A8, 9.42) and FIX (B8, 9.41) exist for".  It is not: FLT's own sheet (pg-048) lists
 * "Effect on registers: ACC See Description ... All other registers are unchanged",
 * and the conversions now use ACC like every other member of the group.  The field has
 * been removed from cpu_state_t rather than left as a register no instruction sets.
 *
 * WHAT REMAINS IS DELIBERATE AND NOT ANOTHER DEFECT:
 *   - RRTC (68) is "Read real-time clock", 5.7, and not a floating-point instruction
 *     at all: its effect is "ACC',..,.. = clock output".  It is filed by adjacency
 *     rather than by subject.
 *
 * The helpers below -- fp_unpack/fp_pack/fp_frac_bits, fp_acc_addsub for add and
 * subtract, fp_real_store and fp_real_div for the multiply and divide group -- are the
 * single model, so a field-layout change cannot reach one instruction and miss
 * another. */

/* REAL ADDITION AND SUBTRACTION ON ACC, in fig 44's format.
 *
 * fig 44 gives `Number = SF x 16^(C-64)`, with the fraction a HEX FRACTION of
 * `b/4` digits, so F is held as a raw b-bit field and its numeric value is F / 2^b.
 * Addition is then: align the two characteristics by shifting the smaller fraction,
 * add or subtract the fields, and renormalise -- which is exactly what p104
 * describes ("shift F left by the appropriate number of hexadecimal places and
 * subtract this number from the characteristic").
 *
 * Alignment can need more than 64 bits of intermediate, so the shift is bounded and
 * the operand reduced to significance first.  A shift that would lose the whole
 * operand is reported as floating overflow rather than silently returning the other
 * addend. */


















static void op_svc(system_t *sys, uint8_t reg, uint32_t operand) {
    /* SVC (Supervisor Call) — gate through VECT_SVC_GATE (0x50)
     * Captures active context into VM Control Block, switches to
     * kernel privilege mode (ACR=0), and routes to the kernel dispatcher. */
    (void)reg; (void)operand;
    uint32_t vm_idx = sys->current_vm_index;

    /* Step 1: Capture active context into current VM slot */
    sys->vm_table[vm_idx].saved_pc  = sys->cpu->PC;
    sys->vm_table[vm_idx].saved_acc = sys->cpu->ACC;
    sys->vm_table[vm_idx].saved_b   = sys->cpu->B;
    sys->vm_table[vm_idx].saved_dr  = sys->cpu->DR;
    sys->vm_table[vm_idx].saved_sp  = sys->cpu->SP;
    sys->vm_table[vm_idx].saved_sf  = sys->cpu->SF;
    sys->vm_table[vm_idx].active_acr = cpu_get_acr(sys);

    /* Step 2: Enforce absolute Kernel Privilege Mode */
    cpu_set_acr(sys, 0);

    /* Step 3: Switch stack to privileged system stack */
    sys->cpu->SP = 0x00000C00;

    /* Step 4: Route based on SVC opcode in ACC */
    uint32_t svc_opcode = sys->cpu->ACC;

    switch (svc_opcode) {
        case 0x30:
            /* Legacy: read char from stdin */
            { int ch = getchar(); if (ch != EOF) { uint32_t phys = mmu_translate_check(sys, sys->cpu->B); if (phys != ~0u) mem_write8_phys(sys, phys, (uint8_t)ch); } }
            break;
        case 0x31:
            /* Legacy: write char to stdout */
            { uint32_t phys = mmu_translate_check(sys, sys->cpu->B); if (phys != ~0u) { uint8_t ch = mem_read8_phys(sys, phys); putchar(ch); fflush(stdout); } }
            break;
        default:
            /* Route to kernel dispatcher at 0x00002200 */
            sys->cpu->PC = 0x00002200;
            /* AND SAY SO.  This wrote PC without setting pc_written, so the
             * dispatcher's `if (!pc_written) PC += insn_len` added the
             * instruction length on top of the address just stored -- the SVC
             * landed at 0x2204 and never reached the kernel dispatcher.  This
             * is the defect op_debj had, in the one handler where it would send
             * a supervisor call somewhere harmless instead of hanging: the wrong
             * address is not a fault, so it runs whatever is there.
             *
             * Only the default branch needs it.  The two legacy branches
             * (0x30 read a character, 0x31 write one) leave PC alone and should
             * fall through, which is what an unset pc_written gives. */
            sys->cpu->pc_written = true;
    (void)scu1_state;
            break;
    }
    sys->master_beats += 4;
}

/* ============================================================================
 *  INSTRUCTION WORD DECODE — verified against SFL_card.pdf
 * ============================================================================
 * SFL_card.pdf page 7, "FUNCTION FORMATS":
 *
 *   Functions are 16 or 32 bits, split as
 *       16 bit =  7 | 9
 *       32 bit =  7 | 25
 *
 *   so the function code is SEVEN bits, not eight, and it is the top seven
 *   bits of the leading byte.  Bit 0 of the function code is never used, which
 *   is why every opcode on the card is even.
 *
 *   The operand field begins immediately after the code with k (2 bits):
 *       k = 0  a 7-bit signed literal
 *       k = 1  .L n   direct access to local name space, n unsigned
 *       k = 2  .IL n  indirect access via descriptor, n unsigned
 *       k = 3  further decode
 *   and for k = 3, 16-bit words decode into k'' (2 bits) while 32-bit words
 *   decode into k' (2 bits) followed by k'' (3 bits).  k'' = 6 and 7 are
 *   reserved in both lengths.
 *
 *   For a 32-bit word the layout is therefore
 *       31..25 function code   24..23 k   22..21 k'
 *       20..18 k''            17..0  N
 */
/* The 7-bit function code and the printed card value are both derived from the
 * LEADING BYTE, not from bits 31-25 directly: bit 24 is k's high half, so a function
 * code read as `(insn >> 25) & 0x7F` and one read as `((insn >> 24) & 0xFF) & 0xFE`
 * agree only because the low bit is masked off.  `INSN_FUNCTION` used to sit here as a
 * third spelling of the same field with no caller; the card value is what the OP_*
 * tables are indexed by, so `INSN_CARD_VALUE` is the only reader and the layout is
 * described in prose above. */
#define INSN_K(insn)         (((insn) >> 23) & 0x3)
/* The same field in a 16-bit word, where the operand is only 9 bits and k sits
 * at bits 8-7 (PSD 2.5.1 fig 5, 16-bit primary: Function 7 | k 2 | n 7). */
/* k of a SHORT (16-bit) primary.  IT IS THE SAME FIELD POSITION AS A LONG ONE.
 *
 * A 16-bit instruction is left-justified in the 32-bit word and is
 * `function 7 | k 2 | n 7` (SFL.md 5.1, fig 5), so k lands on word bits 24-23 and n
 * on 22-16 -- exactly where a 32-bit instruction's k and the top of its N sit.  The
 * oracle packs them that way: imp8004.imp:1793-1794 puts K's high half in the leading
 * byte (word bit 24) and its low half at `(K&1)<<7` of the second byte (word bit 23).
 *
 * This read bits 8-9, which for a 16-bit instruction are the LOW halfword -- the next
 * instruction.  So the k of a short form was two bits of its neighbour. */
#define INSN_K16(insn)        INSN_K(insn)
#define INSN_KPRIME(insn)    (((insn) >> 21) & 0x3)
#define INSN_KDOUBLE(insn)   (((insn) >> 18) & 0x7)
#define INSN_N(insn)         ((insn) & 0x3FFFF)

/* The instruction TYPE is a property of the function code, not of k.
 * Order Code 1.5: "The instruction type is recognised from the function bit
 * decode as indicated in fig 2", and fig 3 shows the type branching off the
 * function bits themselves.  k selects the operand FORM within the type: it
 * is the k-decode of fig 5 (literal / .L n / .IL n / further decode), not a
 * format selector.  Routing the dispatch on k was therefore wrong: it sent
 * every primary instruction whose operand form happened to be k = 1 (".L n")
 * to the secondary matrix. */
typedef enum {
    INSN_TYPE_NONE     = 0,
    INSN_TYPE_PRIMARY  = 1,
    INSN_TYPE_SECONDARY = 2,
    INSN_TYPE_TERTIARY = 3
} insn_type_t;

/* k values are the operand forms of the primary format (Order Code fig 5). */
#define K_LITERAL   0   /* n  is a 7-bit signed literal, -64 < n < +63 */
#define K_DIRECT    1   /* .L n  operand is the item at LNB + n, n unsigned */
#define K_INDIRECT  2   /* .IL n operand via a descriptor at LNB + n */
#define K_FURTHER   3   /* decode k' and k" as well (Order Code 1.8) */

/* k" selects the register the operand is reached through, and also the
 * instruction length: 0-5 select a 32-bit function, 6 and 7 a 16-bit one
 * (Order Code 1.8: "It also determines whether the instruction length is 16
 * or 32 bits"). */
#define K2_16BIT_MIN 6

/* k" = 1 is the one 32-bit operand-address form that is unassigned: Order Code
 * error 12.4, SFL_card.pdf p.5 and PSD 2.5.1 6.3.2.  It is what marks an
 * emulator extension word. */
#define K2_UNASSIGNED 1

/* The function code is 7 bits in the top of the word (Order Code 1.3) and the
 * card prints it as two hex digits with the low bit of the second implied
 * zero, so the printed value is always even and is what the OP_* tables are
 * indexed by.  k straddles the byte boundary - its high bit is bit 24, the low
 * bit of the leading byte, and its low bit is bit 23 - so the leading byte is
 * the printed code with k's high bit ORed in, and it has to be masked off
 * before indexing.  A leading byte is therefore odd exactly when k >= 2, i.e.
 * for the k = 2 (.IL n) and k = 3 (further decode) operand forms. */
#define INSN_CARD_VALUE(insn) (((insn) >> 24) & 0xFE)

/* There is deliberately NO 16-bit-function reader here.
 *
 * Two used to be: `INSN16_FUNCTION(w) ((w >> 9) & 0x7F)` and
 * `INSN16_OPERAND(w) (w & 0x1FF)`.  Both are correct for a 16-bit VALUE, and wrong
 * for what this file actually holds -- a 16-bit instruction is LEFT-JUSTIFIED in a
 * 32-bit word, so its code is at bits 31-25 and its 9-bit operand at bits 24-16, the
 * same positions as the long form's leading parts.  On a real word:
 *
 *     INSN16_FUNCTION(0x7C800000) = (0x7C800000 >> 9) & 0x7F = 0x00
 *
 * where the code is 0x3E.  Neither had a caller -- a 16-bit instruction is decoded
 * through `INSN_CARD_VALUE` and `cpu_insn_is32()`, exactly as a long one is -- but a
 * macro with a plausible name and no caller is a trap for whoever wires the next
 * thing up, and the layout it disagreed with is documented twenty lines above.
 *
 * A sweep for function-like macros with no call site found these; it found four
 * here, all of them either duplicate spellings of a field that has one reader or
 * actively wrong for this representation. */


/* ============================================================================
 *  OPERAND-ADDRESS DECODE — Order Code 1.8, PSD 2.5.1 §6.3.2
 * ============================================================================
 * The k/k'/k" fields select the operand address form.  k" also
 * determines the instruction length (0-5 => 32-bit, 6-7 => 16-bit).
 *
 * The full matrix (§5.3) maps (k", k') to an address form:
 *
 *   k"=0  N (literal) | (DR+N) | (IS N) | (IS N)+B
 *   k"=1  Unassigned
 *   k"=2  (LNB+N) | (DR+(LNB+N)) | ((LNB+N)) | ((LNB+N)+B)
 *   k"=3  (XNB+N) | (DR+(XNB+N)) | ((XNB+N)) | ((XNB+N)+B)
 *   k"=4  (PC+N) | (DR+(PC+N)) | ((PC+N)) | ((PC+N)+B)
 *   k"=5  (CTB+N) | (DR+(CTB+N)) | ((CTB+N)) | ((CTB+N)+B)
 *   k"=6  TOS | (DR+TOS) | (TOS) | (TOS+B)   [16-bit]
 *   k"=7  B | (DR+B) | (DR) | (DR+B)        [16-bit]
 *
 * The decoder returns the address form and the computed effective
 * address.  The handler can then use the form to determine the
 * operand size and access mode.
 */
/* Decode the operand address form from the instruction word.
 * Returns the form and, if applicable, the effective address.
 * The caller must provide the base registers and the modifier N. */
/* THE D BIT'S CONSUMER -- Order Code 6.10 (ocp.pdf p74, sheet 6.15).
 *
 * "If that instruction accesses the store indirectly, via a descriptor located in
 *  the store, the effect of the D bit will be to prevent that descriptor from being
 *  used; instead the descriptor already in DR (assumed to have been placed there by
 *  the escape routine) will be used.  If the instruction specifies modification it
 *  will take place."
 *
 * Every store-indirect form is `descriptor = <word at base + N>` -- optionally `+ N`
 * again for the k' = 3 "modification" form.  So substituting the DESCRIPTOR and not
 * the ADDRESS is a substitution of that one memory read, and "if the instruction
 * specifies modification it will take place" means the k' = 3 `+ N` is untouched:
 * the caller's `+ n` below is deliberately outside this helper.
 *
 * SCOPE, from the same sheet: "If indirect access via DR, or direct access, is
 * specified, the D bit of PSR is ignored."  Only the k' = 2 and k' = 3 cases below
 * reach this helper; `(DR N)` and the direct forms never call it.
 *
 * `D` is PSR bit 12 and nothing else -- see PSR_D in vme.h.  There is deliberately no
 * second flag, so MPSR and ACT carry it with the rest of the PSR.
 *
 * NOTE ON THE EXAMPLE, because the two readings differ.  The sheet's note adds "e.g.
 * if the operand format is ISB, it will be interpreted as IS", which read literally
 * drops the modifier; the Description says the opposite, that modification "will
 * take place".  The Description is normative and the note is illustrative, so the
 * `+ N` is kept here, and the discrepancy is recorded in ORDER-CODE.md rather than
 * resolved by picking the note.
 */
static inline uint32_t cpu_desc_from_store_or_dr(system_t *sys, uint32_t desc_at)
{
    if (sys->cpu->PSR & PSR_D)
        return sys->cpu->DR_HI;          /* "the descriptor already in DR" */
    /* +4 IS THE FIX, and it is the whole fix.  fig 7's k" = 2/3 columns are headed
     * "Desc. in store" and note ii says these forms indicate "items pointed to by
     * DESCRIPTORS held in XNB+N"; fig 37's `LD, IL 5` diagram then puts the "type"
     * word at LNB+5 and the "40" byte-address word at LNB+6.  So the word at
     * `desc_at` is Type / Size / Signed / USC / BCI / Bound, and the ADDRESS is the
     * next word up.
     *
     * Reading `desc_at` itself returned the type word as an address -- for a
     * descriptor with Bound 3 that is the number 3, so every indirect access went to
     * the bottom of store and returned whatever was there.  SILENT: no fault, no
     * diagnostic, and a plausible-looking result whenever low store was non-zero. */
    return mem_read32_acr(sys, desc_at + 4, cpu_get_acr(sys));
}

/* An operand reached through a descriptor held in store (k' = 2), or through one with the address
 * modified by B (k' = 3, `((LNB+N)+B)`).  Returns the item's byte address and records its width.
 *
 * Order Code 8.1 / §2.1: a modifier added to a descriptor's address is scaled by the size field --
 * 1, 2, 3, 4 places up for 16, 32, 64, 128 bits, none for 8 bits, 3 places down for 1 bit.  The
 * k' = 3 rows added the instruction's own N field instead of B (and unscaled), so
 * `LSS ((CTB+22)+B)` read ISASP's bytes at +22 and as a whole word. */
/* PSD 8.1's BCI paragraph (bit 7), with SFL 5.5: UNLESS BCI IS SET, any modifier
 * added to a descriptor's address is checked BEFORE scaling -- the top 8 bits of
 * the 32-bit modifier must be zero and the modifier must be less than the Bound
 * field, which "should be one greater than the largest permitted modifier".
 * Failure is a bound-check interrupt, program error 5.0 (SFL 12.5).
 *
 * This is what turns an out-of-range index from a silent wrong address into a
 * fault: `((X)+B)` with B = X'02000001' against a descriptor whose Bound is 8
 * scaled B by 4, carried bit 25 into bit 27 -- address bit 27 is SSN bit 9, so
 * the access moved from segment SSN to SSN+0x200 instead of trapping.
 *
 * A type 1 (string) descriptor is exempt: 8.2 reserves its USC field by saying
 * "modifications are not scaled or checked".  A zero Bound with a zero modifier
 * is allowed as well -- the descriptor's own address is used unchanged, and
 * Bound only bounds the modifier that is added.
 *
 * The `(DR+B)` row (k" = 7, k' = 1) is NOT checked: that row still adds B RAW
 * rather than scaled (a separate divergence recorded in its decode), so a bound
 * comparison there would be in the wrong units and would reject legal accesses.
 * The fault is reported by setting sys->cpu->bound_fault, which cpu_step tests
 * after the decode and before dispatching, so the instruction is suppressed and
 * the trap is taken exactly once -- raising it here would leave the handler to
 * run on an address it must not use. */
static bool cpu_modifier_in_bound(system_t *sys, uint32_t w0, uint32_t mod, const char *what)
{
    if ((w0 >> 30) == 1u) return true;                 /* type 1: not scaled or checked */
    if (w0 & DESC_BCI_BIT) return true;                /* BCI = 1: check inhibited */
    uint32_t bound = DESC_BOUND(w0);
    if (mod == 0u && bound == 0u) return true;         /* nothing added, nothing to bound */
    if ((mod >> 24) == 0u && mod < bound) return true;
    printf("[CPU] Bound check (5.0): %s modifier %08X is not less than Bound %u of "
           "descriptor %08X (PC %08X) -- instruction suppressed\n",
           what, mod, bound, w0, sys->cpu->PC);
    return false;
}

static inline uint32_t cpu_indirect_desc(system_t *sys, uint32_t w0, uint32_t addr, bool use_b);
static inline uint32_t cpu_indirect_item(system_t *sys, uint32_t desc_at, bool use_b)
{
    const uint64_t seq0 = g_trap_seq;
    uint32_t w0 = (sys->cpu->PSR & PSR_D) ? sys->cpu->DR : mem_read32_acr(sys, desc_at, cpu_get_acr(sys));
    if (g_trap_seq != seq0) return desc_at;      /* the descriptor is not in store: the interrupt is taken, read no further */
    uint32_t addr = cpu_desc_from_store_or_dr(sys, desc_at);
    if (g_trap_seq != seq0) return desc_at;
    /* "...in which case [the less significant 32 bits of DR] will be replaced by the address
     * (unmodified) from the descriptor used to access the operand" (8.6 LDTB, and the same for
     * every indirect access): the descriptor is left in DR.  imp8004 relies on it -- the second
     * of two `INTEGER(addr) = x` statements stores through `(DR+B)` and plants no LD.
     *
     * LB (CTB+N)+B is the exception: its sheet (7.1) says nothing about DR, and the supervisor plants
     * a size-3 descriptor with LDTB and then does an LB (CTB+N)+B that clobbered it, so the following TCH
     * saw a size-5 DR and trapped.  LSD ((CTB+N)) is NOT an exception: imp8004 compiles
     * `LST(DIRCSEG)=LST(0)&...` as `LSD ((CTB+N))` ... `ST (DR+10)`, which needs the LST array
     * descriptor in DR; with DR left stale the store went to a byte array at 0x198D and the Director
     * comms segment (local 10) was never made available. */
    uint8_t opc = (uint8_t)INSN_CARD_VALUE(sys->cpu->insn);
    uint8_t kp = (uint8_t)INSN_KPRIME(sys->cpu->insn);
    /* The LB exception is for the CTB form only (k" = 5).  imp8004 needs DR loaded by the others: LB ((PC+N)+B) for
     * the inner INTEGER() of `INTEGER(base+INTEGER(base+28)+16)` before an outer (DR+B), and LB ((XNB+N)+B) in the
     * comment skipper of its line reader (without it a comment on a line of its own gave "Address error"). */
    uint8_t kd = (uint8_t)INSN_KDOUBLE(sys->cpu->insn);
    if (!(sys->cpu->PSR & PSR_D) && !(opc == 0x7A && kp == 3 && kd == 5)) { sys->cpu->DR = w0; sys->cpu->DR_HI = addr; }
    return cpu_indirect_desc(sys, w0, addr, use_b);
}

/* `(DR)` and `(DR+B)` (k" = 7, k' = 2/3): the descriptor is the one already in DR. */
static inline uint32_t cpu_indirect_dr(system_t *sys, bool use_b)
{
    return cpu_indirect_desc(sys, sys->cpu->DR, sys->cpu->DR_HI, use_b);
}

static inline uint32_t cpu_indirect_desc(system_t *sys, uint32_t w0, uint32_t addr, bool use_b)
{
    uint8_t size = desc_size_of(w0);
    static const uint8_t bytes[8] = { 4, 4, 4, 1, 2, 4, 4, 4 };   /* only 8- and 16-bit items are narrower than the word the handlers read */
    sys->cpu->insn_item = bytes[size & 7];
    /* A 2-byte STRING descriptor (type 1, bound 2: X'58000002', the 16-bit access idiom) reads its two bytes right-justified. */
    if ((w0 >> 30) == 1u && (w0 & 0x00FFFFFFu) == 2u) sys->cpu->insn_item = 2u;
    if ((w0 >> 30) == 1u && (w0 & 0x00FFFFFFu) == 4u) sys->cpu->insn_item = ITEM_STR4;    /* imp8004's FROMAR4 */
    /* A vector of 1-bit items (8.1): insn_item = ITEM_BIT + bit number, 0 the most significant of the byte. */
    if (size == 0u && (w0 >> 30) == 0u && (w0 & 0x00FFFFFFu) != 0u && !(w0 & DESC_USC_BIT))
        sys->cpu->insn_item = (uint8_t)(ITEM_BIT + (use_b ? (sys->cpu->B & 7u) : 0u));
    if (use_b) {
        uint32_t b = sys->cpu->B;
        if (!cpu_modifier_in_bound(sys, w0, b, "((X)+B)")) { sys->cpu->bound_fault = true; return addr; }
        /* USC (descriptor bit 6) = unscaled: imp8004's MAPDES (INTEGER(addr) maps) sets it so B is a byte offset. */
        if (w0 & DESC_USC_BIT) size = 3;
        switch (size) {
            case 4: b <<= 1; break;
            case 5: b <<= 2; break;
            case 6: b <<= 3; break;
            case 7: b <<= 4; break;
            case 0: b >>= 3; break;
            default: break;
        }
        addr += b;
    }
    return addr;
}

/* THE IMAGE STORE -- Order Code fig 7 sheet 1.9 (p14) with PSD 2.5.1 3.3.3,
 * 3.4, 3.5.1 (sheets 23, 26, 27).
 *
 * fig 7's k" = 0 row: `*mn.G N` is "IS LOCATION N" and `*mn.GB N` is "IS LOCATION
 * B", both starred "Classed as direct address form" -- so an IS operand is a
 * DIRECT address into the image store, not a descriptor and not the word at DR+N.
 * That last point is what this tree had wrong: `ADDR_IS`/`ADDR_ISB` were decoded as
 * `mem_read32_acr(sys, DR + n)`, and nothing caught it because both sheets that name
 * `IS` as an operand form (8.10 SIG, 11.2 INCT/TDEC) list it as FORBIDDEN, so no
 * reachable instruction ever exercised it.
 *
 * PSD 3.3.3: "Bits 0-2 of a 32 bit image store address indicate block number... Block
 * 0: CPU registers. bits 3-15 Reserved (must be zero); bits 16-23 Sub-block number;
 * bits 24-31 Register or line number."  Blocks 1-3 are reserved / external /
 * 64-bit external, and this machine implements only block 0 sub-block 0.
 *
 * PSD 3.3.3 NUMBERS ITS BITS FROM THE MOST SIGNIFICANT END, and that is not a
 * detail -- these three macros had it backwards, which put the whole register
 * file at the wrong addresses:
 *
 *     PSD bit n  ==  C bit (31 - n)
 *
 * so block (PSD 0-2) is C bits 29-31, sub-block (PSD 16-23) is C bits 8-15, and
 * the line number (PSD 24-31) is C bits 0-7.  The macros read them as C bits 0-2,
 * 16-23 and 24-31 -- the exact mirror.  The guard below then rejected every
 * correct address: PSR is line 1 of block 0 sub-block 0, which is 0x00000001,
 * and IMG_BLOCK(1) was 1, so "*ST_(1)" took a program error.  Only line 0
 * happened to be reachable, at its mirrored address.
 *
 * Two independent checks fix the sense, because both are first-hand EMAS source
 * and neither depends on this project's transcriptions:
 *
 *   - `*LSS_(1)`, `*ST_(3)`, `*LSS_(5)`, `*LSS_(6)` -- EMAS reaching PSR, SSR, IT
 *     and IC by BARE LITERAL 1, 3, 5, 6 (chop22bs.imp:2282, sup29gs.imp:1384,
 *     stboot1s.asm:23).  A block-0 line-N register is the value N.
 *   - `X'6000'` = LSTL, `X'6001'` = LSTB, `X'6006'` = hand keys
 *     (stboot1s.asm:312-317, chop22bs.imp:119-126).  Sub-block 0x60 in C bits
 *     8-15 and line 0 in C bits 0-7 is 0x00006000, which is what EMAS writes.
 *     Under the mirrored parse the same three numbers land in block 0 / sub-block
 *     0 / line 0x60 -- a CPU register that does not exist.
 *
 * ORDER-CODE.md:2796 made the same misparse and propagated it: it derives SSR at
 * 0x03000003 and reasons from that that "a primary N cannot express a block-0
 * register address at all", which is why the B form is the only route to the
 * register file in this tree.  With SSR at 0x00000003 the N form reaches it
 * directly.  ORDER-CODE.md needs the same correction.
 *
 * PSD 3.5.1 gives the lines, and they "correspond to the interrupt dumping order",
 * which is why `photo4cs.imp`'s REGISTER(0..7) agrees with it exactly.
 *
 * PSD 3.4 for the access rules: "Lines 0-16 can be read without access permission";
 * the privilege bits are PRIV (PSR 13), DGW and ISR (SSR 7-8); and "Incorrect
 * access to an image store location (wrong privilege, NON EXISTENT LOCATION, read to
 * write only or write to read only) is detected at this time and leads to a program
 * error interrupt."  So an unknown line is a FAULT, not a silent zero -- which is the
 * one thing that made this unsafe to write before.
 */
/* PSD 3.3.3, with the sheet's MSB-first bit numbering -- PSD bit n is C bit
 * 31-n.  See the block comment above: the mirror of these three is what this tree
 * had, and it is what made every correct register address a program error. */
#ifndef IMG_BLOCK
#define IMG_BLOCK(n)         (((uint32_t)(n) >> 29) & 0x7u)
#define IMG_RESERVED(n)      (((uint32_t)(n) >> 16) & 0x1FFFu)  /* PSD bits 3-15 */
#define IMG_SUBBLOCK(n)      (((uint32_t)(n) >> 8)  & 0xFFu)    /* PSD bits 16-23 */
#define IMG_LINE(n)          ((uint32_t)(n) & 0xFFu)           /* PSD bits 24-31 */
#endif

/* An image store location's access class.  The four values are IMG_RDONLY, IMG_WONLY,
 * IMG_RW, IMG_RESV and IMG_UNDEF, defined in vme.h beside ocp_block_t because sheet
 * 28 needs all of them: it has read-only rows (the hand switches), WRITE-ONLY rows
 * (RTC Z, the display registers, the cause registers -- strobes, not state), and
 * "Reserved" and "Not defined" rows that must both fault but say different things. */
typedef int img_access_t;

/* Block 0 sub-block 0 -- the CPU register file, sheet 27's access column.
 * IMG_RW here means "write permitted", and the gate on it is img_access_permitted()
 * (PSD 9.1: PRIV *and* ISR *and* DGW), which is stronger than sheet 27's own "write
 * privilege as for PSR" -- 9.1 is about access THROUGH an image-store operand, and
 * the two must not be conflated.  Sheet 27: "Lines 0-16 can be read without access
 * permission", and line 1's column says so explicitly: "write privilege if
 * PRIV (PSR 13) = 1". */
static img_access_t img_line_access(uint32_t line)
{
    switch (line) {
        case 1: case 3: case 5: case 6: return IMG_RW;   /* PSR, SSR, IT, IC */
        /* Read only: SSN/LNB, PC, SSN/SF, CTB, XNB, B, DR0, DR1, A0-A3, and
         * line 16 the processor characteristics. */
        case 0: case 2: case 4: case 7: case 8: case 9:
        case 10: case 11: case 12: case 13: case 14: case 15: case 16:
            return IMG_RDONLY;
        default: return IMG_RESV;     /* sheet 27 lists 0-16 only */
    }
}

/* --- Block 0, sub-block 0x60: the OCP control block, sheet 28 ----------------
 *
 * Transcribed from sheet 28 ("Block 0, Sub-block 60 ... The following addresses are
 * the preferred values which should be used on new designs of OCP, where applicable.
 * They are intended to correspond to the values used on 2950, 2960 and 2970"),
 * OCR'd from PSD_2_5_1.pdf p28:
 *
 *     6000 LSTB0                      R/W        6012 Load Microprogram        W
 *     6001 LSTB1                      R/W        6013 Cause System Error       W
 *     6002 PSTB0                      R/W        6014 Register Load            W
 *     6003 PSTB1                      R/W        6015 Reserved
 *     6004 Reserved                             6016 Display Register 1       W
 *     6005 Reserved                             6017 Display Register 2       W
 *     6006 Hand keys                  R         6018 Stop OCP                 W
 *     6007 OCP Properties             R         6019 Request Hamming Log  R/W
 *     6008 Hooter Control                       601A Enable Microcode Int.buf R/W
 *     6009 Broad cast System error    W         601B Clear specific CPR       W
 *     600A System Interrupt           R/W        601C Cause SSN+1 Dump         W
 *     600B Reserved                             601D Report OCP Failure       W
 *     600C RTC - Register X           R/W        601E Set Interrupt Destn Addr R/W
 *     600D RTC - Register Y           R/W        601F Set Coupler Function     W
 *     600E RTC - Register Z           W          6020 OCP Function Module No.  R
 *     600F Clock module No            R/W        6021 Property Code of Module  R
 *     6010 Reserved                             6022 Store Blocks on Line     R
 *     6011 OCP Module Control         R/W        6023 Reserved
 *                                           0x24 SCU Property              R
 *                                           0x25-0xFF "Not defined"
 *
 * Notes: 1. "These locations are for SMAC/SAC systems."
 *        2. "Use of these locations varies between 2970 and 2960 based systems."
 *        3. "These locations are for use by SCU based systems."
 *
 * THREE THINGS THIS CORRECTS, all from taking the map from EMAS's ISAS table
 * instead of from the sheet:
 *
 *  1. FIFTEEN registers faulted that the sheet defines: 0x6009, 0x600F, 0x6012-14,
 *     0x6017-1F, 0x6020-22 and 0x6024.  0x600F is the clock module number, which
 *     EMAS writes to "open route for RRTC" (sup29gs.imp:951).
 *  2. FOUR had the wrong class.  0x600E (RTC Z), 0x6016 (display 1) and 0x601D (report
 *     OCP failure) are WRITE ONLY, and were being read as well.  They are strobes,
 *     not state, so a read of one is a program error under 3.4.
 *  3. 0x602A was implemented as "EMAS-only selective inhibit".  The sheet says
 *     "6025-60FF Not defined", so it must fault -- and EMAS writes it
 *     (supervisor/com40s.imp:809 `*LSS_MASK; *ST_(X'602A') ! selective inh SSR`).
 *     That is a genuine conflict between the sheet and working code; the sheet
 *     wins, and the conflict is recorded at 0x602A below.
 *
 *  4. 0x6010 is listed above as Reserved, but dboot22s uses it as &OLAYS, the P3
 *     overlay descriptor: `LSS.G &OLAYS` / `ST.G &OLAYS` (dboot22s.asm:174,
 *     :380-:398) inside the routine that only runs when the machine selector
 *     says X'30' (2970).  That routine is on the IPL path, so the location is
 *     modelled as plain store instead of faulting.
 *
 * Sheet 27 says of this block's siblings: "Lines 0-16 can be read without access
 * permission."  The register-file reads are ungated for the same reason. */
static img_access_t img_ocp_access(uint32_t reg)
{
    switch (reg) {
        case 0x00: case 0x01: case 0x02: case 0x03:   /* LSTB0/1, PSTB0/1 */
        case 0x08:                                     /* Hooter Control        */
        case 0x0A:                                     /* System Interrupt      */
        case 0x0C: case 0x0D:                          /* RTC X, Y              */
        case 0x0F:                                     /* Clock module No       */
        case 0x10:                                     /* OLAYS -- Reserved on the
                                                          sheet, but dboot's P3
                                                          OVERLAYS uses it       */
        case 0x11:                                     /* OCP Module Control    */
        case 0x19: case 0x1A: case 0x1E:              /* Hamming log, int buf,
                                                           interrupt destn addr */
            return IMG_RW;
        case 0x06: case 0x07:                          /* Hand keys, properties */
        case 0x20: case 0x21: case 0x22: case 0x24:   /* module no, property
                                                           code, store blocks,
                                                           SCU property         */
            return IMG_RDONLY;
        case 0x09:                                     /* Broadcast system error */
        case 0x0E:                                     /* RTC Z                 */
        case 0x12: case 0x13: case 0x14:               /* Load microprogram, cause
                                                           system error, reg load */
        case 0x16: case 0x17: case 0x18:               /* Display 1/2, stop OCP  */
        case 0x1B: case 0x1C: case 0x1D: case 0x1F:   /* clear CPR, dump, report
                                                           failure, coupler fn  */
            return IMG_WONLY;
        /* "Reserved" on the sheet: the locations that must not be touched.  0x10
         * is Reserved there too, but ICL's own P3 bootstrap uses it as OLAYS
         * (dboot22s.asm:174, `LSS.G &OLAYS` at :380/:386/:398 and `ST.G &OLAYS`
         * at :389), so it is modelled as store rather than faulting. */
        case 0x04: case 0x05: case 0x0B: case 0x15: case 0x23:
            return IMG_RESV;
        default:
            /* "6025-60FF Not defined."  X'602A' is the interesting one: EMAS writes
             * it (com40s.imp:809, "selective inh SSR") but the sheet does not define
             * it, so it faults here and the disagreement stands rather than being
             * papered over by accepting the address. */
            return IMG_UNDEF;
    }
}

/* PSD 9.1 gates an image-store ACCESS on three bits, not one:
 *
 *     "These operations are privileged in the sense that they require appropriate
 *      settings of PRIV, ISR and DGW (see section 3.3.2) to access the image store
 *      locations concerned."
 *
 * ISR and DGW are SSR bits 8 and 7 -- "Image store read" and "Diagnostic write".
 * So writing SSR needs PRIV ("write privilege as for PSR", which is about the SSR
 * word itself), while an access THROUGH an image-store operand needs PRIV *and* ISR
 * *and* DGW.  The check below was PRIV alone, which admits any program with the
 * privilege bit set -- a strictly weaker rule than the sheet's.
 *
 * Both must be TRUE: they are described as settings that permit access, so an SSR
 * with either clear refuses.  This is a tightening, so it is observable, and the
 * kernel path sets both (cpu_init does).
 *
 * BIT POSITIONS.  PSD 3.2.1 sheet 19 gives "7 DGW, 8 ISR" in PSD bit numbering, which
 * numbers from the most significant end (PSD 2.3(d)), so DGW is C bit 24 and ISR is
 * C bit 23 -- what SSR_DGW/SSR_ISR now encode.  EMAS's own director agrees:
 * b02direct.imp:1914-1916 ORs X'01800000' ("DGW AND ISR"), C bits 23 and 24.  An
 * earlier caveat here misread that constant as bits 27-28 and treated the two sources
 * as irreconcilable; they were never in conflict.  See the SSR block comment in
 * vme.h for the c05diag.imp witness as well. */
static bool img_access_permitted(const system_t *sys)
{
    bool priv = (sys->cpu->PSR & (PSR_PRIV_MASK << PSR_PRIV_SHIFT)) != 0u;
    bool isr  = (sys->cpu->SSR & SSR_ISR) != 0u;
    bool dgw  = (sys->cpu->SSR & SSR_DGW) != 0u;
    return priv && isr && dgw;
}

/* Read one image-store word.  Returns false and takes the program error if the
 * location does not exist; a READ never needs permission (3.5.1's note). */
/* Block 0, sub-block 0x60 -- the OCP control block.  Returns false (no trap) if
 * `reg` is not a location the block has, so the caller reports it. */
/* Defined with the OCP block's writer, below; declared here because sub-block 0x40
 * comes first in the file. */
static void cpu_image_store_write_stbr_half(system_t *sys, bool is_public,
                                            bool is_limit, uint32_t val);

/* --- Block 0, sub-block 0x40: the P4/SCU control block ----------------------
 *
 * Where a P2/P3 machine keeps these registers in sub-block 0x60, a P4 keeps the
 * SAME registers here at different line numbers.  See ocp_block_t in vme.h for the
 * map and for its sources: every entry is EMAS's, and nothing in the vendored
 * sheets covers it.
 *
 * The four segment table base registers matter most.  "Load PSTB" (9.1) is X'4029'
 * on a P4 and X'6003' on a P2/P3 -- one operation, two locations -- so both are
 * implemented. */
#define IMGP40_LOCAL_LIMIT  0x2Cu
#define IMGP40_LOCAL_BASE   0x2Au
#define IMGP40_PUBLIC_LIMIT 0x2Bu
#define IMGP40_PUBLIC_BASE  0x29u
#define IMGP40_SAC_INT      0x12u
#define IMGP40_HOOTER       0x13u
#define IMGP40_SIR          0x14u

static bool cpu_sub40_read(system_t *sys, uint32_t reg, uint32_t *out)
{
    const vm_control_block_t *v = &sys->vm_table[sys->current_vm_index];
    switch (reg) {
        case IMGP40_LOCAL_LIMIT:  *out = (uint32_t)v->stbr_local.seg_limit
                                       << STBR_LIMIT_SHIFT;   return true;
        case IMGP40_LOCAL_BASE:   *out = (v->stbr_local.table_base >> STBR_BASE_SHIFT)
                                       & STBR_BASE_MASK;      return true;
        case IMGP40_PUBLIC_LIMIT: *out = (uint32_t)v->stbr_public.seg_limit
                                       << STBR_LIMIT_SHIFT;   return true;
        case IMGP40_PUBLIC_BASE:  *out = (v->stbr_public.table_base >> STBR_BASE_SHIFT)
                                       & STBR_BASE_MASK;      return true;
        case IMGP40_SAC_INT:      *out = sys->ocp.reg[IMGP40_SAC_INT]; return true;
        case IMGP40_HOOTER:       *out = sys->ocp.reg[IMGP40_HOOTER];  return true;
        case IMGP40_SIR:          *out = sys->ocp.reg[IMGP40_SIR];     return true;
        default: return false;
    }
}

static bool cpu_sub40_write(system_t *sys, uint32_t reg, uint32_t val)
{
    switch (reg) {
        case IMGP40_LOCAL_LIMIT:  cpu_image_store_write_stbr_half(sys, false, true,  val);
                                   return true;
        case IMGP40_LOCAL_BASE:   cpu_image_store_write_stbr_half(sys, false, false, val);
                                   return true;
        case IMGP40_PUBLIC_LIMIT: cpu_image_store_write_stbr_half(sys, true,  true,  val);
                                   return true;
        case IMGP40_PUBLIC_BASE:  cpu_image_store_write_stbr_half(sys, true,  false, val);
                                   return true;
        case IMGP40_SAC_INT:      sys->ocp.reg[IMGP40_SAC_INT] = val; return true;
        case IMGP40_HOOTER:       sys->ocp.reg[IMGP40_HOOTER]  = val; return true;
        case IMGP40_SIR:          sys->ocp.reg[IMGP40_SIR]     = val; return true;
        default: return false;
    }
}

/* --- Block 0, sub-block 0x63 (sheet 29) -------------------------------------
 *
 * Four read-only locations for multiprocessor communication.  6303 is read and
 * clear because EMAS acknowledges an interrupt by reading it -- sup29gs.imp:1384
 * `*LSS_(X'6303')  ! CLEAR & DISCARD` -- which the access column "R" does not
 * express. */
static bool cpu_sub63_read(system_t *sys, uint32_t reg, uint32_t *out)
{
    switch (reg) {
        case 0x00: *out = sys->img63.null;          return true;
        case 0x01: *out = sys->img63.sys_err_param; return true;
        case 0x02: *out = sys->img63.sys_err_int;   return true;
        case 0x03: *out = sys->img63.mp_interrupt;  sys->img63.mp_interrupt = 0u;
                   return true;
        default: return false;
    }
}

/* --- Block 2 (sheet 30, section 3.5.2) -------------------------------------
 *
 * 3.3.3's "the remaining bits are interpreted according to the block number" means
 * block 0's reserved-bits test does NOT apply here: bits 16-28 carry the port and
 * the trunk.  So block 2 is decoded by its own layout and validated against the
 * register numbers sheet 30 lists, rather than by rejecting non-zero bits.
 *
 * Returns false when `reg` is not a location the sheet defines. */
static img_b2_trunk_t *img_b2_trunk(system_t *sys, uint32_t n)
{
    uint32_t port  = (n >> IMGB2_PORT_SHIFT)  & 0xFu;
    uint32_t trunk = (n >> IMGB2_TRUNK_SHIFT) & 0xFu;
    uint32_t reg   = (n >> IMGB2_REG_SHIFT)   & 0xFFu;
    /* bits 12 and 28 are reserved in the 40PT RR XX form. */
    if (n & 0x10001000u) return NULL;
    switch (reg) {
        case 0x00: case 0x08: case 0x09: case 0x0C: case 0x0D: case 0x0E:
            return &sys->img_b2[port][trunk];
        default:
            return NULL;
    }
}

/* Guest-visible trunk presence (CHOPSUPE's SAC GROPE).  When a machine configuration with controllers has
 * been loaded, only the trunks it lists answer on the SAC; on any other trunk nothing responds (writes go
 * nowhere, reads return 0), so the program's polling for ready times out and it treats the trunk as empty.
 * Port 0 trunk 0 is the console and always answers.  With no controllers configured every trunk answers as before,
 * so existing behaviour is unchanged. */
static const controller_info_t *img_b2_controller_at(const system_t *sys, uint32_t n)
{
    uint32_t port  = (n >> IMGB2_PORT_SHIFT)  & 0xFu;
    uint32_t trunk = (n >> IMGB2_TRUNK_SHIFT) & 0xFu;
    for (int i = 0; i < sys->device_layout.num_controllers && i < MAX_CONTROLLERS; i++) {
        const controller_info_t *c = &sys->device_layout.controllers[i];
        if (c->port == port && c->trunk == trunk) return c;
    }
    return NULL;
}

static bool img_b2_trunk_present(const system_t *sys, uint32_t n)
{
    if (sys->device_layout.num_controllers <= 0) return true;        /* no machine layout: all answer */
    uint32_t port  = (n >> IMGB2_PORT_SHIFT)  & 0xFu;
    uint32_t trunk = (n >> IMGB2_TRUNK_SHIFT) & 0xFu;
    if (port == 0u && trunk == 0u) return true;                       /* console */
    return img_b2_controller_at(sys, n) != NULL;
}

/* The controller-type code a trunk reports in the top byte of its control register after a "request
 * controller properties" (CHOPSUPE SAC GROPE: GPC1=1, CPC1=2, CPC2=3, FPC1=4, FPC2=5, SFC1=6). */
static uint32_t img_b2_trunk_ctype(const system_t *sys, uint32_t n)
{
    const controller_info_t *c = img_b2_controller_at(sys, n);
    if (!c) return 0u;
    if (strcmp(c->type, "gpc") == 0)  return 1u;
    /* CHOPSUPE's trunk-type codes (chop22bs.imp:2274): GPC1 = 1, FPC2 = 5 (a disc controller), SFC1 = 6 (the drum).
     * A disc reported as 6 was counted as a drum, so the early disc pass was skipped and the communications segment was
     * sized without its disc entries. */
    if (strcmp(c->type, "disc") == 0) return 5u;
    return 0u;
}

static img_b2_sac_t *img_b2_sac_of(system_t *sys, uint32_t n)
{
    uint32_t port = (n >> IMGB2_PORT_SHIFT) & 0xFu;
    uint32_t reg  = (n >> IMGB2_REG_SHIFT)  & 0xFFu;
    if (n & 0x10001000u) return NULL;
    switch (reg) {
        case 0x00: case 0x01: case 0x02: case 0x04: return &sys->img_b2_sac[port];
        default: return NULL;
    }
}

/* --- P4 SMAC internal registers (image store block 2, 4C00 rrrr with the SMAC number in bits 8-11 of the
 * top halfword, i.e. `4C006A20 | smac << 20`) ----------------------------------------------------------
 *
 * Not in PSD 2.5.1 (its sheet 30 defines only the SAC and trunk registers); the addresses are the ones
 * CHOPSUPE's ISASP table gives the 2976 (chop22bs.imp, SMACF record: CONFREG 4C006A20, SMACPOS 20,
 * BLOCK0 X'100', BLKSHIFT 1, BLKSPERSEG 2, BLKSIZE X'20000', SMACMAX 15, SDR1 4C006004, SDR2 4C006100,
 * SDR3 4C006A00, SESR 4C006A10, HOFFBIT X'20000000').  What CHOPSUPE does with them (CONFIG, line ~1995):
 *   - reads CONFREG of SMAC 0..SMACMAX; an SMAC that is not there must TIME OUT (it plants a handler for
 *     that);  bit (BLOCK0 << (k*BLKSHIFT)) set = 128K block k present, (CONFREG>>2)&15 = ports it serves;
 *   - ORs HOFFBIT into SESR to stop error reporting.
 * The emulator's store is the flat 16MB legacy RAM, so SMACs 0..IMG_SMAC_PRESENT-1 are reported as fully
 * populated (16 blocks of 128K each) at real addresses `smac << 22 | block << 17`, as CHOPSUPE maps them. */
#define IMG_SMAC_PRESENT 16u   /* register slots that answer; only the first IMG_SMAC_POPULATED have store */
#define IMG_SMAC_POPULATED 4u
/* Where the SMAC number sits in the register address is a MACHINE property, not a
 * constant: SMACF's second field is SMACPOS (`the no of places that the Smac no must
 * be left`, chop22bs.imp:340), and ISASP(1:4,0:1) at :194 gives the per-type entries --
 * SMACPOS 16 for the 2950/2960/2970 entries (type 2 and 3), SMACPOS 20 only for the
 * P4/P5 entries (type 4: 2980 at :183, 2976 at :189).  Decoding always from bits 20-23
 * meant a 2970's `CONFREG!(SMAC<<16)` reads all landed on SMAC 0, so every slot looked
 * identically populated: CHOPSUPE then filled its 128-word store array with 256 block
 * entries and ran into GPCCONF (ORDER-CODE.md). */
static uint32_t img_smac_shift(const system_t *sys)
{
    uint32_t type = (sys->ocp_characteristics >> IMGLINE_PROCESSOR_SHIFT) & 0xFFu;
    return (type >= 0x40u) ? 20u : 16u;
}

static bool img_smac_decode(const system_t *sys, uint32_t n, uint32_t *smac, uint32_t *reg)
{
    if ((n >> 24) != 0x4Cu) return false;
    *smac = (n >> img_smac_shift(sys)) & 0xFu;
    *reg  = n & 0xFFFFu;
    return true;
}

static bool cpu_smac_read(system_t *sys, uint32_t n, uint32_t *out)
{
    uint32_t k, reg;
    if (!img_smac_decode(sys, n, &k, &reg)) return false;
    if (k >= IMG_SMAC_PRESENT) {
        /* an absent SMAC does not answer: the access times out */
        cpu_raise_trap(sys, VECT_MACHINE_CHECK, sys->cpu->PC);
        *out = 0;
        return true;
    }
    switch (reg) {
        /* 16 blocks present in a populated SMAC, none in an empty one; port 0 either way.  An SMAC that did not
         * answer at all would TIME OUT (a system-error interrupt through the IST, with a stack switch) - not modelled,
         * so every slot answers. */
        /* The block mask must describe the store this machine actually has.  It used to
         * hand 0x00FFFF00 (16 blocks) to a fixed number of slots whatever
         * `legacy_ram_size` was; for the 16 MB store that reports 256 blocks where only
         * 128 exist.  CHOPSUPE sizes its store array from these bits (`BA SIZE`=128 words,
         * chop22bs.imp:458), so an over-report runs the fill past the end -- BLOCK ADDR(128)
         * is GPCCONF(0), and the class-5 fault follows (ORDER-CODE.md).  Report the blocks
         * the store backs: one 128K bit per block, 16 per SMAC, SMACs from 0 upwards. */
        case 0x6A20:
        { uint32_t blocks = (uint32_t)(sys->legacy_ram_size >> 17);
          uint32_t mask = 0;
          for (uint32_t b = 0; b < 16u; b++)
              if (k * 16u + b < blocks) mask |= 0x100u << b;
          /* dboot22s tests `CONFREG & OPMASK` (0xC): non-zero = "not dual", zero = "OCP present" (dboot22s.asm:306).  The
           * single-OCP value has bit 2 set; with [machine] ocps = 2 SMAC 0 reports those bits clear. */
          *out = (k == 0u && sys->ocps_configured >= 2u) ? mask : (mask | 0x4u);
          return true; }
        case 0x6004: *out = sys->smac_reg[k][1]; return true;    /* SDR1 */
        case 0x6100: *out = sys->smac_reg[k][2]; return true;    /* SDR2 */
        case 0x6A00: *out = sys->smac_reg[k][3]; return true;    /* SDR3 */
        case 0x6A10: *out = sys->smac_reg[k][4]; return true;    /* SESR */
        default: return false;
    }
}

static bool cpu_smac_write(system_t *sys, uint32_t n, uint32_t val)
{
    uint32_t k, reg;
    if (!img_smac_decode(sys, n, &k, &reg)) return false;
    if (k >= IMG_SMAC_PRESENT) { cpu_raise_trap(sys, VECT_MACHINE_CHECK, sys->cpu->PC); return true; }
    switch (reg) {
        case 0x6A20: return true;                                /* configuration: read only */
        case 0x6004: sys->smac_reg[k][1] = val; return true;
        case 0x6100: sys->smac_reg[k][2] = val; return true;
        case 0x6A00: sys->smac_reg[k][3] = val; return true;
        case 0x6A10: sys->smac_reg[k][4] = val; return true;
        default: return false;
    }
}

static uint32_t *ocp_reg_by_port(system_t *sys, uint32_t port, uint32_t line);
/* S series: another OCP's registers are reached through the SCU, 40000000 | port << 22 | 60rr (the supervisor adds 000C0000 for
 * some accesses, sup29gs.imp:966, chop22bs.imp:2445).  They are that OCP's own register file. */
static bool cpu_remote_ocp_reg(const system_t *sys, uint32_t n)
{
    return (n >> 24) == 0x40u && (n & 0xFF00u) == 0x6000u && (n & 0xFFu) < 0x25u && sys->ocps_configured >= 2u;
}
static bool cpu_block2_read(system_t *sys, uint32_t n, uint32_t *out)
{
    if (cpu_remote_ocp_reg(sys, n)) {
        uint32_t *r = ocp_reg_by_port(sys, (n >> 22) & 3u, n & 0xFFu);
        *out = r ? *r : 0u;
        return true;
    }
    { uint32_t k_, r_; if (img_smac_decode(sys, n, &k_, &r_)) return cpu_smac_read(sys, n, out); }
    uint32_t reg = (n >> IMGB2_REG_SHIFT) & 0xFFu;
    if (n & IMGB2_SAC_MASK) {
        img_b2_sac_t *sa = img_b2_sac_of(sys, n);
        if (!sa) return false;
        switch (reg) {
            case 0x00: *out = sa->periph_int; sa->periph_int = 0u; return true;   /* read clears the flags */
            case 0x01: *out = sa->ext_int;    return true;
            case 0x02: *out = sa->sys_int;    return true;
            default:   *out = sa->status;     return true;
        }
    }
    img_b2_trunk_t *t = img_b2_trunk(sys, n);
    if (!t) return false;
    if (!img_b2_trunk_present(sys, n)) {          /* nothing on this trunk: it does not answer, so a read returns 0 */
        *out = 0;
        return true;
    }
    switch (reg) {
        case 0x00: *out = t->address;      return true;
        case 0x08:
            *out = t->control;
                   /* "Bits 30-31 are not actually reset on a Read" -- so a read
                    * clears everything EXCEPT the CFA field.  The mask keeps
                    * bits 30-31; it used to clear them, which is the opposite. */
                   t->control &= 0xC0000000u;
                   return true;
        case 0x09: *out = t->function;     return true;   /* read only */
        case 0x0C: *out = t->sys_status;   t->sys_status = 0u; return true;
        case 0x0D: *out = t->diag_status;  return true;
        default:
            /* "Request controller properties": CHOPSUPE's SAC GROPE puts the trunk in direct control mode (diag
             * status bit 0x400), writes 0xC0000E80 to the diag data register (40PT0E00) and polls that same
             * register (its ISA variable is 40PT0E00 by then) for ready-for-bus, 0x400.  The controller
             * answers with 0x400 and its type code in the top byte (GPC1 = 1). */
            if ((t->diag_status & 0x400u) && t->diag_data == 0xC0000E80u) {
                uint32_t ct = img_b2_trunk_ctype(sys, n);
                *out = ct ? (0x400u | (ct << 24)) : 0u;     /* no controller of a known type: no reply */
                return true;
            }
            *out = t->diag_data;    return true;   /* 0x0E */
    }
}

/* --- GPC controller model, phase 1: the communications-area handshake ---------------------------------------
 *
 * The GPC (general peripheral controller) is a bus master that works from a COMMUNICATIONS AREA (CA) in store:
 *     word 0 MARK   -1 = the controller owns it (the host sets it last, to start a request)
 *     word 1 PAW    peripheral activate word: X'08000000' load microprogram, X'04000000' controller request,
 *                   X'01000000' stream request
 *     word 2,3 PIW  peripheral interrupt words (written by the controller)
 *     word 4,5 CSAW0/1  controller request words
 *     word 6,7 CRESP0/1 controller responses (X'00800000' = normal termination)
 *     then 15 stream entries SAW0, SAW1, RESP0, RESP1.
 * The host writes 1 to the trunk's control register (40PT0800) -- "send channel flag" -- to start it.  Until an
 * INIT CONTROLLER request has named a new CA the controller looks at the fixed CA0 at REAL address 0 and takes
 * real addresses; afterwards the CA and the request words are virtual (translated like the host's own).
 * What the guest checks (gpc40s GPC INIT / grope22s GPC REINIT): CRESP0 != 0 with MARK still -1, and
 * CRESP0 & X'00800000'.  This models exactly that and nothing about the microprogram itself. */
#define GPC_PAW_LOAD_MICROPROGRAM   0x08000000u
#define GPC_PAW_CONTROLLER_REQUEST  0x04000000u
#define GPC_CSAW0_INIT_CONTROLLER   0x32000010u
#define GPC_NORMAL_TERMINATION      0x00800000u
static struct { bool init; uint32_t caa; } g_gpc_state[16][16];

static uint32_t gpc_dma_phys(system_t *sys, bool virt, uint32_t a, bool write)
{
    if (!virt) return a;
    return mmu_translate_quiet(sys, a, 0, write ? MEM_ACCESS_WRITE : MEM_ACCESS_READ);
}
static uint32_t gpc_dma_rd(system_t *sys, bool virt, uint32_t a)
{
    uint32_t p = gpc_dma_phys(sys, virt, a, false);
    return p == ~0u ? 0u : mem_read32_phys(sys, p);
}
static void gpc_dma_wr(system_t *sys, bool virt, uint32_t a, uint32_t v)
{
    uint32_t p = gpc_dma_phys(sys, virt, a, true);
    if (p != ~0u) mem_write32_xlated(sys, p, v);
}

/* --- GPC controller model, phase 2: stream requests -------------------------------------------------------------
 *
 * PAW = X'01000000' | stream.  The stream entry SENTRY(n) = { SAW0, SAW1, RESP0, RESP1 } at CA + 32 + 16n; SAW1 is
 * the virtual address of a request control block RCB = { LIMFLAGS, LSTBA, LB bytes, LBA, AL bytes, ALA,
 * INITWORD, slot }.  The list-block (LB) is a chain of 4-byte entries
 *     byte 0  bit 7 (0x80) data outwards (host to device), 0x02 literal, 0x04 chain to the next entry
 *     byte 1  X'F1' controller-level command, X'F0' device command
 *     byte 2  command code     (F1: 08 connect stream, 09 disconnect stream;
 *                               F0: 0E send property codes, 04 sense, 25 load repertoire, 01 initialise, 05 write control)
 *     byte 3  word index into the address list AL = { bytes, address } pairs (so 2 per entry)
 * The controller runs the chain and stores RESP0/RESP1 in the stream entry; the host polls RESP0 for non-zero.
 * RESP0 here: X'00801000' = normal termination + device present; X'00400000' = abnormal termination.
 * Property codes (8 bytes) start with the device type: MT 5, LP 6, OP 8, CR 4, CP 3, PT 1 (grope22s). */
#define GPC_PAW_STREAM_REQUEST      0x01000000u
#define GPC_RESP_NORMAL             0x10801000u   /* + TERMINATED (0x10000000): GROPE FORM TABLES ignores streams without it */
#define GPC_RESP_ABNORMAL           0x00400000u

/* The device configured on this GPC stream, as its property words; false if none. */
static bool gpc_stream_props(const system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm,
                             uint32_t *p0, uint32_t *p1);
bool cpu_stream_properties(const system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm, uint32_t *p0, uint32_t *p1)
{
    return gpc_stream_props(sys, port, trunk, strm, p0, p1);
}
static bool gpc_stream_props(const system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm,
                             uint32_t *p0, uint32_t *p1)
{
    for (int i = 0; i < sys->device_layout.num_devices && i < MAX_DEVICES; i++) {
        const device_info_t *d = &sys->device_layout.devices[i];
        if (d->port != port || d->trunk != trunk) continue;
        if ((uint32_t)strtoul(d->stream, NULL, 0) != strm) continue;
        *p1 = 0;
        if (strcmp(d->type, "terminal") == 0)          { *p0 = 0x08000001u; return true; }       /* OP; the last property byte is the screens mask (grope22s PROPS0, gdc03s DEVICE ENTRY_SCREEN DESC): one screen */
        if (strcmp(d->type, "line_printer") == 0)      { *p0 = 0x06000066u; *p1 = 5u << 16; return true; } /* LP, 66 lines, 96-char rep */
        if (strcmp(d->type, "front_end") == 0)         { *p0 = 0x0E000000u; return true; }       /* FE0: type 14, number in byte 1 (grope22s NEW ENTRY) */
        if (strcmp(d->type, "tape") == 0)              { *p0 = 0x05000000u; return true; }       /* MT */
        if (strcmp(d->type, "card_reader") == 0)       { *p0 = 0x04000000u; return true; }       /* CR */
        if (strcmp(d->type, "card_punch") == 0)        { *p0 = 0x03000000u; return true; }       /* CP */
        if (strcmp(d->type, "paper_tape") == 0)        { *p0 = 0x01000000u; return true; }       /* PT */
        {   /* A disc: GROPE sees device class DISC PCM (9) and reads the EMAS class from byte 2 of the properties
             * (grope22s.imp:306-327): EDS100 0x33, EDS200 0x35 directly; single-channel EDS80 0x48, FDS160 0x43,
             * FDS640 0x42 (the nibble 8/3/2 under the single-channel 4). */
            dcu2_drive_type_t dt;
            if (dcu2_drive_type_from_name(d->type, &dt) && dt != DCU2_DRIVE_2812) {
                /* On an FPC trunk the disc driver's DISCGROPE (grope22s.imp:1832-1960) reads the class from the TOP
                 * byte of the property word the stream returns from its sense: K = J>>24, with 0x33 (EDS100) and
                 * 0x35 (EDS200) recognised and any other class forced to EDS100 for now. */
                static const uint8_t cls[] = { 0, 0x33, 0x35, 0x48, 0x43, 0x42 };
                *p0 = (uint32_t)cls[dt] << 24;
                return true;
            }
        }
    }
    return false;
}

/* Store `n` bytes of zero or the given words at the address-list entry the LBE names. */
static void gpc_ale_store(system_t *sys, uint32_t ala, uint32_t word_index, const uint32_t *w, uint32_t nwords)
{
    const uint32_t entry = ala + (word_index & ~1u) * 4u;           /* pairs of words */
    const uint32_t bytes = gpc_dma_rd(sys, true, entry) & 0x00FFFFFFu;
    const uint32_t addr  = gpc_dma_rd(sys, true, entry + 4u);
    for (uint32_t i = 0; i < nwords && i * 4u < bytes; i++)
        gpc_dma_wr(sys, true, addr + 4u * i, w ? w[i] : 0u);
}

/* EBCDIC (cp037) to a printable host character; NL (0x15, 0x25) becomes a newline. */
static char gpc_ebcdic_to_host(uint8_t c)
{
    static const char *map =
        "................................................................"   /* 00-3F */
        " ...........<(+|&.........!$*);^-/.........,%_>?.........`:#@'=\"";  /* 40-7F */
    if (c == 0x15u || c == 0x25u) return '\n';
    if (c >= 0x40u && c <= 0x7Fu) return map[c];
    if (c >= 0x81u && c <= 0x89u) return (char)('a' + (c - 0x81u));
    if (c >= 0x91u && c <= 0x99u) return (char)('j' + (c - 0x91u));
    if (c >= 0xA2u && c <= 0xA9u) return (char)('s' + (c - 0xA2u));
    if (c >= 0xC1u && c <= 0xC9u) return (char)('A' + (c - 0xC1u));
    if (c >= 0xD1u && c <= 0xD9u) return (char)('J' + (c - 0xD1u));
    if (c >= 0xE2u && c <= 0xE9u) return (char)('S' + (c - 0xE2u));
    if (c >= 0xF0u && c <= 0xF9u) return (char)('0' + (c - 0xF0u));
    return ' ';
}

/* Host-visible output of an outwards data transfer to a console or printer stream. */
static void gpc_stream_output(system_t *sys, uint32_t ala, uint32_t word_index, uint32_t props0, uint32_t strm)
{
    const uint32_t entry = ala + (word_index & ~1u) * 4u;
    uint32_t bytes = gpc_dma_rd(sys, true, entry) & 0x00FFFFFFu;   /* the guest may leave a descriptor's type bits in the top byte */
    const uint32_t addr = gpc_dma_rd(sys, true, entry + 4u);
    if (bytes > 4096u) bytes = 4096u;
    const char *dev = (props0 >> 24) == 8u ? "OP" : (props0 >> 24) == 6u ? "LP" : "DV";
    if ((props0 >> 24) == 8u && bytes > 41u && bytes % 41u == 0u) {
        /* An OPER screen page: rows of 40 characters each followed by the EBCDIC NL (0x15).  Show it as the operator would
         * see it, framed, with trailing blanks trimmed; identical consecutive pages are not repeated. */
        static char last[4096]; char page[4096]; uint32_t n = bytes < sizeof page ? bytes : (uint32_t)sizeof page;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t w = gpc_dma_rd(sys, true, (addr + i) & ~3u);
            page[i] = gpc_ebcdic_to_host((uint8_t)(w >> (8u * (3u - ((addr + i) & 3u)))));
        }
        if (memcmp(page, last, n) == 0 && last[n]) return;
        memcpy(last, page, n); last[n] = 1;
        printf("[%s%u] +----------------------------------------+\n", dev, strm);
        for (uint32_t r = 0; r * 41u < n; r++) {
            char row[41]; memcpy(row, page + r * 41u, 40); row[40] = 0;
            for (int k = 0; k < 40; k++) if ((unsigned char)row[k] < 32 || (unsigned char)row[k] > 126) row[k] = ' ';
            int e = 40; while (e > 0 && row[e - 1] == ' ') e--;
            printf("[%s%u] |%-40.*s|\n", dev, strm, e, row);
        }
        printf("[%s%u] +----------------------------------------+\n", dev, strm);
        fflush(stdout);
        return;
    }
    printf("[%s%u] ", dev, strm);
    for (uint32_t i = 0; i < bytes; i++) {
        uint32_t w = gpc_dma_rd(sys, true, (addr + i) & ~3u);
        putchar(gpc_ebcdic_to_host((uint8_t)(w >> (8u * (3u - ((addr + i) & 3u))))));
    }
    putchar('\n');
    fflush(stdout);
}

static uint32_t g_gpc_periph_param;   /* the parameter of the class-4 interrupt a stream completion raises */

/* Raise a class-4 (peripheral) interrupt naming one SAC trunk.
 *
 * The hardware's P-series form, which IST4I decodes (chop22bs.imp:1344): the
 * interrupt's parameter is the SAC PORT in bits 20-23, because the stub reads
 * the flags at 44P00000 + parameter (`*LB_X'44000000'; *ADB_I`), and the bit
 * to look at is 0x80000000>>trunk.  P_P1 then comes out as port<<4 | trunk
 * (`P_P1=I>>16+K`).  A stream completion and the GDC interval timer both
 * deliver this same shape, so it has one definition here. */
void cpu_raise_peripheral_irq(system_t *sys, uint32_t port, uint32_t trunk)
{
    sys->img_b2_sac[port & 15u].periph_int |= 0x80000000u >> (trunk & 15u);
    g_gpc_periph_param = (port & 15u) << 20;
    cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);
}

/* The tape image configured for stream `strm` of a port (the S-series deck: mechanism n of a cluster on stream s is the deck on
 * stream s+n, as for the GPC).  Returns false when none is configured. */
bool cpu_tape_device_file(const system_t *sys, uint32_t port, uint32_t strm, char *path, size_t size, bool *writable);
bool cpu_tape_device_file(const system_t *sys, uint32_t port, uint32_t strm, char *path, size_t size, bool *writable)
{
    for (int i = 0; i < sys->device_layout.num_devices && i < MAX_DEVICES; i++) {
        const device_info_t *d = &sys->device_layout.devices[i];
        if (d->port == port && (uint32_t)strtoul(d->stream, NULL, 0) == strm && strcmp(d->type, "tape") == 0 && d->file[0]) {
            snprintf(path, size, "%s", d->file); *writable = d->writable; return true;
        }
    }
    return false;
}

/* ---- Helpers for the S-series terminal stream in scu1.c ---------------------------------------------------- */
uint8_t cpu_ascii_to_ebcdic(uint8_t c);
uint8_t cpu_ascii_to_ebcdic(uint8_t c) { return gpc_ascii_to_ebcdic(c); }

/* Show a console write as the P-series path does: an OPER screen page (rows of 40 characters each followed by NL) as a
 * frame, anything else as one line.  `dev` is the stream's device type byte (8 = OP, 6 = LP). */
void cpu_console_text(const uint8_t *e, uint32_t bytes, uint32_t strm, uint32_t dev_type);
void cpu_console_text(const uint8_t *e, uint32_t bytes, uint32_t strm, uint32_t dev_type)
{
    const char *dev = dev_type == 8u ? "OP" : dev_type == 6u ? "LP" : "DV";
    if (bytes > 4096u) bytes = 4096u;
    if (dev_type == 8u && bytes > 41u && bytes % 41u == 0u) {
        static char last[4096]; char page[4096];
        for (uint32_t i = 0; i < bytes; i++) page[i] = gpc_ebcdic_to_host(e[i]);
        if (memcmp(page, last, bytes) == 0 && last[bytes]) return;
        memcpy(last, page, bytes); last[bytes] = 1;
        printf("[%s%u] +----------------------------------------+\n", dev, strm);
        for (uint32_t r = 0; r * 41u < bytes; r++) {
            char row[41]; memcpy(row, page + r * 41u, 40); row[40] = 0;
            for (int k = 0; k < 40; k++) if ((unsigned char)row[k] < 32 || (unsigned char)row[k] > 126) row[k] = ' ';
            int en = 40; while (en > 0 && row[en - 1] == ' ') en--;
            printf("[%s%u] |%-40.*s|\n", dev, strm, en, row);
        }
        printf("[%s%u] +----------------------------------------+\n", dev, strm);
        fflush(stdout);
        return;
    }
    printf("[%s%u] ", dev, strm);
    for (uint32_t i = 0; i < bytes; i++) putchar(gpc_ebcdic_to_host(e[i]));
    putchar('\n');
    fflush(stdout);
    if (dev_type == 6u) {                  /* S series printer: keep the output as the P path does (LP_<port><trunk><strm>.txt there) */
        static FILE *lp[16];
        FILE **f = &lp[strm & 15u];
        if (!*f) { char name[32]; snprintf(name, sizeof name, "LP_S%u.txt", strm); *f = fopen(name, "a"); }
        if (*f) {
            char last = 0;
            for (uint32_t i = 0; i < bytes; i++) {
                if (e[i] == 0x0Cu) { fputc('\f', *f); last = '\f'; }
                else if (e[i] != 0x0Du) { last = gpc_ebcdic_to_host(e[i]); fputc(last, *f); }
            }
            if (last != '\n') fputc('\n', *f);     /* the S supervisor ends a record with its own NL */
            fflush(*f);
        }
    }
}

/* ---- Operator console input from the host --------------------------------------------------------------
 * A real console delivers a typed command in three steps (OPER, choper36s.imp): the COMMAND key is an
 * ATTENTION interrupt (RESP0 = 1<<20 | 0x2000); OPER answers by writing the "COMMAND:" prompt; the ENTER key is a
 * second attention (0x8000); OPER then fires its input chain [read 40 bytes, initialise, write control, write],
 * and the read completes with the typed line ended by EBCDIC NL (0x1D).  The host feeds lines from a file
 * (VME_OPER_INPUT=path) or from stdin (VME_OPER_STDIN=1) and walks the same steps. */
#include <poll.h>
#include <unistd.h>
static struct { bool known; uint32_t port, trunk, strm; } g_oper;      /* the OP stream, learned from its properties */
static struct { bool active; uint32_t port, trunk, ca, strm, k; } g_gpc_pend;   /* a read waiting for the operator */
static int  g_oper_writes;                   /* outward writes OPER has completed (clear screen, first picture ...) */
static int  g_oper_state;                    /* 0 idle, 1 COMMAND sent, 2 prompt written, 3 ENTER sent */
static char g_oper_line[128];
static bool g_oper_have;
/* A line beginning '<' answers a prompt a process has put on the screen: the operator just types it and presses
 * ENTER, with no COMMAND key (choper/oper38s: COMMAND would start a console command instead). */
static bool     g_oper_reply;
static uint64_t g_oper_reply_at;             /* beats when ENTER was last pressed for a reply */

/* The disc's head position, set by a seek in a request block (W7 bit 0x10, W8 = CYL<<16 | HEAD, sector 0).  The
 * encoding of the sector field is not yet known; only sector 0 is modelled (docs/18, section 3.1). */
static uint32_t g_disc_cyl, g_disc_head, g_disc_sect = 1;   /* head position: sector is 1-based */

/* The LBA of the current head position on the mounted drive: (cyl * heads + head) * pages-per-track + (sector - 1). */
static uint32_t disc_position_lba(const system_t *sys)
{
    const dcu2_drive_spec_t *sp = dcu2_get_drive_spec(sys->dcu2.drive_type);
    if (!sp) return ~0u;
    return (g_disc_cyl * sp->heads_per_cyl + g_disc_head) * sp->sectors_per_track + (g_disc_sect - 1u);
}

/* Write the page the ALE pair `ix` names ({TRANSIZE, COREADDR}, the source) to the head position. */
static bool disc_write_from_ale(system_t *sys, uint32_t strm, uint32_t ala, uint32_t ix)
{
    const uint32_t e = ala + (ix & ~1u) * 4u;
    const uint32_t room = gpc_dma_rd(sys, true, e) & 0x00FFFFFFu, addr = gpc_dma_rd(sys, true, e + 4u);
    uint8_t buf[4096];
    const uint32_t lba = disc_position_lba(sys);
    if (room > sizeof buf) return false;
    for (uint32_t i = 0; i < room; i++) {
        const uint32_t pa = gpc_dma_phys(sys, true, addr + i, false);
        if (pa == ~0u) return false;
        buf[i] = mem_read8_phys(sys, pa);
    }
    if (dcu2_write_bytes(sys, lba, 0, buf, room) != (int)room) {
        fprintf(stderr, "[DISC] stream %u: write of %u bytes at LBA %u failed\n", strm, room, lba);
        return false;
    }
    return true;
}

/* Read the page at the head position into the ALE pair `ix` names ({TRANSIZE, COREADDR}).  Returns false if the
 * transfer cannot be made (no media, sector outside the drive, unaddressable buffer). */
static bool disc_read_into_ale(system_t *sys, uint32_t strm, uint32_t ala, uint32_t ix)
{
    const uint32_t e = ala + (ix & ~1u) * 4u;
    const uint32_t room = gpc_dma_rd(sys, true, e) & 0x00FFFFFFu, addr = gpc_dma_rd(sys, true, e + 4u);
    uint8_t buf[4096];
    const uint32_t lba = disc_position_lba(sys);
    if (room > sizeof buf || dcu2_read_bytes(sys, lba, 0, buf, room) != (int)room) {
        fprintf(stderr, "[DISC] stream %u: read of %u bytes at LBA %u failed\n", strm, room, lba);
        return false;
    }
    for (uint32_t i = 0; i < room; i++) {
        const uint32_t pa = gpc_dma_phys(sys, true, addr + i, true);
        if (pa == ~0u) { fprintf(stderr, "[DISC] stream %u: DMA address %08x (byte %u of %u) does not translate\n", strm, addr + i, i, room); return false; }
        mem_write8_phys(sys, pa, buf[i]);
    }
    return true;
}

/* A channel program ends at the first command word without the chain bit.  The disc driver batches several page
 * transfers into one program, well past 8 words; this is only a guard against running off into a bad list.  Stopping
 * short dropped the later transfers yet reported the whole program complete. */
#define GPC_MAX_LBE 128u
/* A line printer's transfer (comms61s LP ADAPTOR).  The request block carries its own one-entry segment table (RCB word
 * 0 flags X'F', word 1 the table's real address) and the address list holds {length, OFFSET in that segment}.  The
 * logic block entries are literal controls (X'8A7003cc' a control character, X'8A7000nn' its count -- as in "move
 * spaces") ending in the entry that writes the data (X'80700300') or does nothing (X'80700000').  Text goes to the
 * printer's own file.  Returns the index of the last entry used, which the adaptor reads from RESP0. */
static uint32_t gpc_printer_chain(system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm, uint32_t rcb,
                                  uint32_t lba, uint32_t ala)
{
    static FILE *out[16];
    FILE **f = &out[strm & 15u];
    if (!*f) {
        char name[32];
        snprintf(name, sizeof name, "LP_%u%u%u.txt", port, trunk, strm);
        *f = fopen(name, "a");
        if (!*f) return 0u;
    }
    const bool own_table = (gpc_dma_rd(sys, true, rcb) & 0xFu) == 0xFu;
    const uint32_t table = gpc_dma_rd(sys, true, rcb + 4u);
    uint32_t control = 0u, k;
    for (k = 0u; k < 3u; k++) {
        const uint32_t lbe = gpc_dma_rd(sys, true, lba + 4u * k), cmd = (lbe >> 8) & 0xFFu, v = lbe & 0xFFu;
        if (lbe & 0x08000000u) {                                         /* a literal control */
            if (cmd == 0x03u) {
                control = v;
                if (v == 0x15u || v == 0x25u) fputc('\n', *f);
                else if (v == 0x0Cu) fputc('\f', *f);
            } else if (control == 0x20u) {
                for (uint32_t i = 0; i < v; i++) fputc(' ', *f);
            }
            continue;
        }
        if (cmd == 0x03u) {                                              /* write the data */
            const uint32_t e = ala + (v & ~1u) * 4u;
            uint32_t bytes = gpc_dma_rd(sys, true, e) & 0x00FFFFFFu;
            const uint32_t at = gpc_dma_rd(sys, true, e + 4u);
            const uint32_t base = own_table ? mem_read32_phys(sys, table + 4u) & 0x7FFFFFF8u : 0u;
            if (bytes > 4096u) bytes = 4096u;
            printf("[LP%u] ", strm);                                     /* echoed to the console log too */
            for (uint32_t i = 0; i < bytes; i++) {
                const uint32_t a = at + i;
                const uint32_t w = own_table ? mem_read32_phys(sys, base + (a & ~3u)) : gpc_dma_rd(sys, true, a & ~3u);
                const uint8_t c = (uint8_t)(w >> (8u * (3u - (a & 3u))));
                if (c == 0x0Cu) fputc('\f', *f);
                else if (c != 0x0Du) fputc(gpc_ebcdic_to_host(c), *f);
                putchar(gpc_ebcdic_to_host(c));
            }
            putchar('\n');
            fflush(stdout);
        }
        break;
    }
    fflush(*f);
    return k < 3u ? k : 2u;
}

/* The front end stream.  A transfer is a chain of two: write control (4 bytes: line << 16 | length), then the read
 * or write of the data.  A data line (0 up) is addressed like a printer's data, through the request block's own
 * segment table (word 1: its real address) with an offset in the address list; the control lines use virtual
 * addresses.  Returns the residue, which goes in RESP1: the host takes the length from it. */
static struct { bool known; uint32_t port, trunk, strm; } g_fep;

static uint32_t gpc_fep_chain(system_t *sys, uint32_t rcb, uint32_t lba, uint32_t ala, uint32_t *flags)
{
    static uint8_t buf[FEP_MAX_TRANSFER];
    const uint32_t name = gpc_dma_rd(sys, true, gpc_dma_rd(sys, true, ala + 4u));
    const int line = (int16_t)(name >> 16);
    const uint32_t lbe = gpc_dma_rd(sys, true, lba + 4u);
    const uint32_t e = ala + ((lbe & 0xFFu) & ~1u) * 4u;
    const uint32_t room = gpc_dma_rd(sys, true, e) & 0x00FFFFFFu, addr = gpc_dma_rd(sys, true, e + 4u);
    const uint32_t take = room < sizeof buf ? room : (uint32_t)sizeof buf;
    const bool out = (lbe & 0x80000000u) != 0u;
    bool end = false;
    uint32_t n = out ? take : fep_to_host(line, buf, take, &end);
    *flags = end ? 0x0100u : 0u;                       /* comms61s "y": end of message */
    const uint32_t base = line >= 0 ? mem_read32_phys(sys, gpc_dma_rd(sys, true, rcb + 4u) + 4u) & 0x7FFFFFF8u : 0u;
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t wa = (addr + i) & ~3u, sh = 8u * (3u - ((addr + i) & 3u));
        const uint32_t w = line >= 0 ? mem_read32_phys(sys, base + wa) : gpc_dma_rd(sys, true, wa);
        if (out) { buf[i] = (uint8_t)(w >> sh); continue; }
        const uint32_t nw = (w & ~(0xFFu << sh)) | ((uint32_t)buf[i] << sh);
        if (line >= 0) mem_write32_phys(sys, base + wa, nw); else gpc_dma_wr(sys, true, wa, nw);
    }
    if (out) { bool done = false; n = fep_from_host(line, buf, n, &done); if (done) *flags = 0x0100u; }
    return room - n;
}

/* The front end asks for attention (the mainframe then reads line -2), once the stream's last response is taken. */
static void gpc_fep_poll(system_t *sys)
{
    if (g_fep.known) fep_net_poll();
    if (!g_fep.known || !fep_wants_attention() || !g_gpc_state[g_fep.port & 15u][g_fep.trunk & 15u].init) return;
    const uint32_t ca = g_gpc_state[g_fep.port & 15u][g_fep.trunk & 15u].caa;
    const uint32_t sentry = ca + 32u + 16u * g_fep.strm;
    if (gpc_dma_rd(sys, true, sentry + 8u) != 0u) return;
    gpc_dma_wr(sys, true, sentry + 12u, 0u);
    gpc_dma_wr(sys, true, sentry + 8u, (1u << 20) | 0x8000u);
    gpc_dma_wr(sys, true, ca + 8u, gpc_dma_rd(sys, true, ca + 8u) | (0x80000000u >> g_fep.strm));
    cpu_raise_peripheral_irq(sys, g_fep.port, g_fep.trunk);
    fep_attention_sent();
}

/* Magnetic tape on a GPC stream (EMAS tape80s, P series).  One deck cluster per stream, the mechanism number in the top
 * byte of the request block's initialisation word (rcb word 6); the deck configured on stream s+n is mechanism n of the
 * cluster on stream s, its `file` in the
 * common .tap format: each record is a 4-byte little-endian length, the data, and the length again; length 0 is a tape
 * mark.  `write = yes` lets the tape be written.
 *
 * How a chain ends (tape80s ACTSW(2), TERMINATE): normally; or abnormally with a status byte in RESP0 bits 8-15,
 * X'02' a tape mark, X'04' a long block, X'08' a short one and X'80' unsuccessful, the reason then in the sense bytes (byte 1: X'40' not available).  A rewind
 * and a skip to tape mark end normally and later raise an attention: X'40' beginning of tape, X'10' tape mark. */
#define TAPE_ATTN_BOT   0x40u              /* only this: to a GTS deck X'20' means it has gone off line */
#define TAPE_ATTN_TM    0x10u
#define TAPE_ATTN_AUTO  0x80u              /* the deck is ready again, with a tape on it */
#define TAPE_REMOUNT_DELAY 20000000u       /* beats between an unload and the same tape being put back */
#define TAPE_STAT_TM    0x02u
#define TAPE_STAT_LONG  0x04u
#define TAPE_STAT_SHORT 0x08u
#define TAPE_STAT_FAIL  0x80u
#define TAPE_QUIET      0x80000000u          /* with a status: the chain ends normally all the same */
#define TAPE_SENSE_NOT_AVAILABLE 0x40u
#define TAPE_SENSE4_BLANK         0x08u            /* sense byte 5: read or skipped into blank tape */
#define TAPE_ATTN_DELAY 400000u            /* beats: after the driver has taken the normal end */
static struct { FILE *f; bool tried, writable, blank; uint8_t sense; } g_tape[16][8];   /* stream, mechanism */
static struct { bool due; uint32_t port, trunk, strm, mech, bits; uint64_t at; } g_tape_attn[8];

static FILE *tape_image(system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm, uint32_t mech)
{
    typeof(g_tape[0][0]) *t = &g_tape[strm & 15u][mech & 7u];
    if (!t->tried) {
        t->tried = true;
        /* GROPE gives a tape stream the next 3 (or 7) streams as its further mechanisms: mechanism n of the cluster on
         * stream s is the deck configured on stream s+n. */
        for (int i = 0; i < sys->device_layout.num_devices && i < MAX_DEVICES; i++) {
            const device_info_t *d = &sys->device_layout.devices[i];
            if (d->port == port && d->trunk == trunk && (uint32_t)strtoul(d->stream, NULL, 0) == strm + mech &&
                strcmp(d->type, "tape") == 0 && d->file[0]) {
                t->writable = d->writable;
                t->f = fopen(d->file, d->writable ? "r+b" : "rb");
                if (!t->f) fprintf(stderr, "[MT] cannot open %s\n", d->file);
            }
        }
    }
    return t->f;
}

static uint32_t tape_word(const uint8_t b[4])
{
    return (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

/* The length of the next record, 0 for a tape mark; *eof when there is nothing more (blank tape). */
static uint32_t tape_next(FILE *f, bool *eof)
{
    uint8_t b[4];
    *eof = fread(b, 1, 4, f) != 4;
    return *eof ? 0u : tape_word(b);
}

/* Back over one item; false at the beginning of the tape.  *mark when it was a tape mark. */
static bool tape_back(FILE *f, bool *mark)
{
    uint8_t b[4];
    const long at = ftell(f);
    *mark = false;
    if (at < 4 || fseek(f, at - 4, SEEK_SET) || fread(b, 1, 4, f) != 4) return false;
    const long n = (long)tape_word(b);
    *mark = n == 0;
    return fseek(f, at - (n ? n + 8 : 4), SEEK_SET) == 0;
}

/* Writing ends the tape there. */
static bool tape_append(FILE *f, const uint8_t *data, uint32_t n)
{
    const uint8_t len[4] = { (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24) };
    const long at = ftell(f);
    if (fseek(f, at, SEEK_SET) || fwrite(len, 1, 4, f) != 4) return false;
    if (n && (fwrite(data, 1, n, f) != n || fwrite(len, 1, 4, f) != 4)) return false;
    fflush(f);
    return ftruncate(fileno(f), ftell(f)) == 0 && fseek(f, 0, SEEK_CUR) == 0;
}

/* One byte of the transfer buffer: public addresses go as the channel's other transfers do, local ones through the
 * request block's segment table (word 1), paged or not. */
static bool tape_byte(system_t *sys, uint32_t rcb, uint32_t va, uint8_t *c, bool store)
{
    const uint32_t sh = 8u * (3u - (va & 3u));
    uint32_t w, at = 0u;
    const bool local = !(va & 0x80000000u);
    if (local) {
        const uint32_t entry = gpc_dma_rd(sys, true, rcb + 4u) + 8u * ((va >> 18) & 0x3FFFu);
        const uint32_t w0 = mem_read32_phys(sys, entry & 0x0FFFFFFFu), w1 = mem_read32_phys(sys, (entry & 0x0FFFFFFFu) + 4u);
        if (!(w1 & 0x80000000u)) return false;
        at = w1 & 0x0FFFFFFCu;
        if (w0 & 0x40000000u) {
            const uint32_t pte = mem_read32_phys(sys, at + 4u * ((va & 0x3FFFFu) >> 10));
            if (!(pte & 0x80000000u)) return false;
            at = (pte & 0x0FFFFC00u) + (va & 0x3FCu);
        } else {
            at += va & 0x3FFFCu;
        }
        w = mem_read32_phys(sys, at);
    } else {
        w = gpc_dma_rd(sys, true, va & ~3u);
    }
    if (!store) { *c = (uint8_t)(w >> sh); return true; }
    w = (w & ~(0xFFu << sh)) | ((uint32_t)*c << sh);
    if (local) mem_write32_phys(sys, at, w); else gpc_dma_wr(sys, true, va & ~3u, w);
    return true;
}

static void tape_attention_later(system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm, uint32_t mech, uint32_t bits)
{
    const uint64_t delay = bits == TAPE_ATTN_AUTO ? TAPE_REMOUNT_DELAY : TAPE_ATTN_DELAY;
    for (unsigned i = 0; i < 8u; i++) {
        if (g_tape_attn[i].due) continue;
        g_tape_attn[i].due = true; g_tape_attn[i].port = port; g_tape_attn[i].trunk = trunk; g_tape_attn[i].strm = strm;
        g_tape_attn[i].mech = mech; g_tape_attn[i].bits = bits; g_tape_attn[i].at = sys->master_beats + delay;
        return;
    }
}

static bool tape_command(uint32_t cmd)
{
    return cmd == 0x02u || cmd == 0x62u || cmd == 0x03u || cmd == 0x23u || cmd == 0x43u || cmd == 0x42u || cmd == 0x52u ||
           cmd == 0x22u || cmd == 0x32u || cmd == 0x38u || cmd == 0x58u || cmd == 0x12u || cmd == 0x72u;
}

/* True when this chain is a tape movement, transfer or sense, which is then done: *status is 0 for a normal end, else
 * the status byte of an abnormal one. */
static bool gpc_tape_op(system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm, uint32_t rcb, uint32_t lba,
                           uint32_t ala, uint32_t *status, uint32_t *residue)
{
    const uint32_t lbe = gpc_dma_rd(sys, true, lba), cmd = (lbe >> 8) & 0xFFu;
    const uint32_t e = ala + ((lbe & 0xFFu) & ~1u) * 4u;
    *status = 0u;
    if (!tape_command(cmd))
        return false;                                      /* connect, properties, ...: the general loop */
    const uint32_t mech = (gpc_dma_rd(sys, true, rcb + 24u) >> 24) & 7u;
    { static FILE *tr; static int init; if (!init) { const char *e = getenv("VME_TAPE_TRACE"); init = 1; if (e) tr = fopen(e, "w"); }
      if (tr) { fprintf(tr, "%llu strm %u mech %u cmd %02X\n", (unsigned long long)sys->master_beats, strm, mech, cmd); fflush(tr); } }
    FILE *f = tape_image(sys, port, trunk, strm, mech);
    *residue = (cmd == 0x02u || cmd == 0x03u) ? gpc_dma_rd(sys, true, e) & 0x00FFFFFFu : 0u;
    typeof(g_tape[0][0]) *t = &g_tape[strm & 15u][mech];
    t->sense = 0u;
    t->blank = false;
    if (!f) {                                              /* an empty deck: a rewind is accepted and never finishes */
        if (cmd != 0x38u) { t->sense = TAPE_SENSE_NOT_AVAILABLE; *status = TAPE_STAT_FAIL; }
        return true;
    }
    bool eof = false, mark = false;
    bool *blank = &t->blank;
    switch (cmd) {
    case 0x38u: case 0x58u:                                /* rewind; unload */
        rewind(f);
        /* There is no operator to hang the tape again, so an unloaded one comes back by itself: the system unloads a
         * tape when a program releases it, and the next to ask for it would otherwise wait for ever. */
        tape_attention_later(sys, port, trunk, strm, mech, cmd == 0x38u ? TAPE_ATTN_BOT : TAPE_ATTN_AUTO);
        break;
    case 0x42u: {                                          /* skip one block */
        const uint32_t n = tape_next(f, &eof);
        if (eof) { *status = TAPE_STAT_FAIL; *blank = true; }
        else if (n == 0u) *status = TAPE_STAT_TM;
        else fseek(f, (long)n + 4, SEEK_CUR);
        break;
    }
    case 0x52u:
        if (!tape_back(f, &mark)) *status = TAPE_STAT_FAIL;
        else if (mark) *status = TAPE_STAT_TM;
        break;
    case 0x22u:                                            /* forward past the next tape mark */
        for (;;) {
            const uint32_t n = tape_next(f, &eof);
            if (eof) { *status = TAPE_STAT_FAIL; *blank = true; return true; }
            if (n == 0u) break;
            fseek(f, (long)n + 4, SEEK_CUR);
        }
        tape_attention_later(sys, port, trunk, strm, mech, TAPE_ATTN_TM);
        break;
    case 0x32u:
        do if (!tape_back(f, &mark)) { *status = TAPE_STAT_FAIL; return true; } while (!mark);
        tape_attention_later(sys, port, trunk, strm, mech, TAPE_ATTN_TM);
        break;
    case 0x02u: case 0x62u: {                              /* read, read check */
        const uint32_t room = *residue, addr = gpc_dma_rd(sys, true, e + 4u);
        const uint32_t n = tape_next(f, &eof);
        if (eof) { *status = TAPE_STAT_FAIL; *blank = true; break; }
        if (n == 0u) { *status = TAPE_STAT_TM; break; }
        for (uint32_t i = 0; i < n; i++) {
            const int got = fgetc(f);
            uint8_t c = (uint8_t)got;
            if (got != EOF && cmd == 0x02u && i < room && !tape_byte(sys, rcb, addr + i, &c, true)) *status = TAPE_STAT_FAIL;
        }
        fseek(f, 4, SEEK_CUR);
        *residue = n < room ? room - n : 0u;
        /* A record of another length than asked for is always reported (the driver takes the true length from it); the
         * command's mask only says whether that fails the chain. */
        if (!*status && n != room) *status = n < room ? TAPE_STAT_SHORT : TAPE_STAT_LONG;
        break;
    }
    case 0x03u: {                                          /* write a block */
        const uint32_t n = *residue, addr = gpc_dma_rd(sys, true, e + 4u);
        static uint8_t buf[0x40000];
        if (!t->writable || n == 0u || n > sizeof buf) { *status = TAPE_STAT_FAIL; break; }
        for (uint32_t i = 0; i < n; i++)
            if (!tape_byte(sys, rcb, addr + i, &buf[i], false)) { *status = TAPE_STAT_FAIL; return true; }
        if (!tape_append(f, buf, n)) *status = TAPE_STAT_FAIL;
        else *residue = 0u;
        break;
    }
    case 0x23u:                                            /* write a tape mark */
        if (!t->writable || !tape_append(f, NULL, 0u)) *status = TAPE_STAT_FAIL;
        break;
    case 0x43u:                                            /* erase: a gap; nothing to record */
        if (!t->writable) *status = TAPE_STAT_FAIL;
        break;
    default:                                               /* reading backwards is not done */
        *status = TAPE_STAT_FAIL;
        break;
    }
    return true;
}

/* A chain of tape commands, X'04000000' chaining them, ending at the first that fails.  X'00200000' says a tape mark
 * passed over is no failure.  *status is the status byte with the failing command's index in the low byte. */
static bool gpc_tape_chain(system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm, uint32_t rcb, uint32_t lba,
                           uint32_t ala, uint32_t *status, uint32_t *residue)
{
    *status = 0u;
    for (uint32_t k = 0; k < 8u; k++) {
        const uint32_t lbe = gpc_dma_rd(sys, true, lba + 4u * k);
        uint32_t st = 0u;
        if (!gpc_tape_op(sys, port, trunk, strm, rcb, lba + 4u * k, ala, &st, residue) && k == 0u) return false;
        if (st == TAPE_STAT_TM && (lbe & 0x00200000u)) st = 0u;
        if ((st == TAPE_STAT_SHORT && (lbe & 0x00800000u)) || (st == TAPE_STAT_LONG && (lbe & 0x00400000u))) {
            *status = TAPE_QUIET | st << 8 | k;          /* noted, in a normal end */
            st = 0u;
        }
        if (st) { *status = st << 8 | k; break; }
        if (!(lbe & 0x04000000u)) break;
    }
    return true;
}

/* Card reader (EMAS comms61s CR ADAPTOR): the device's `file` is a text file, one card a line, the deck in the hopper.
 * Each command of the chain reads one card as 80 EBCDIC columns.  With no card left the chain fails at that command,
 * the low byte of RESP0 saying how many were read; when the file has more, an attention says so (the same bit as a
 * tape's "ready again"), and reading goes on. */
#define CARD_COLUMNS 80u
#define CARD_ATTN_READY 0x84u            /* the driver wants both bits (comms61s auto = X'8400') */
static struct { long at; bool empty; char file[VME_DEVICE_CONFIG_PATH_MAX]; uint32_t port, trunk; } g_cards[16];

/* The next card, padded with blanks, in host characters; false when the hopper is empty. */
static bool card_next(uint32_t strm, char card[CARD_COLUMNS])
{
    FILE *f = fopen(g_cards[strm].file, "r");
    int c = EOF;
    unsigned n = 0;
    if (!f) return false;
    if (fseek(f, g_cards[strm].at, SEEK_SET) == 0) {
        while ((c = fgetc(f)) != EOF && c != '\n')
            if (c != '\r' && n < CARD_COLUMNS) card[n++] = (char)c;
        if (c == '\n') g_cards[strm].at = ftell(f);           /* a line still being written is not a card yet */
    }
    fclose(f);
    if (c != '\n') return false;
    while (n < CARD_COLUMNS) card[n++] = ' ';
    return true;
}

static uint8_t host_to_ebcdic(char h)
{
    if (h == '.') return 0x4Bu;             /* the reverse table also uses '.' for "no character" */
    for (unsigned c = 0x40u; c < 0x100u; c++)
        if (gpc_ebcdic_to_host((uint8_t)c) == h) return (uint8_t)c;
    return 0x40u;
}

static bool gpc_card_chain(system_t *sys, uint32_t port, uint32_t trunk, uint32_t strm, uint32_t rcb, uint32_t lba,
                           uint32_t ala, uint32_t *status)
{
    if (((gpc_dma_rd(sys, true, lba) >> 8) & 0xFFu) != 0x02u) return false;      /* connect, properties, ... */
    strm &= 15u;
    for (int i = 0; i < sys->device_layout.num_devices && i < MAX_DEVICES; i++) {
        const device_info_t *d = &sys->device_layout.devices[i];
        if (d->port == port && d->trunk == trunk && (uint32_t)strtoul(d->stream, NULL, 0) == strm)
            snprintf(g_cards[strm].file, sizeof g_cards[strm].file, "%s", d->file);
    }
    g_cards[strm].port = port; g_cards[strm].trunk = trunk;
    *status = 0u;
    for (uint32_t k = 0; k < 64u; k++) {
        const uint32_t lbe = gpc_dma_rd(sys, true, lba + 4u * k);
        const uint32_t e = ala + ((lbe & 0xFFu) & ~1u) * 4u;
        const uint32_t room = gpc_dma_rd(sys, true, e) & 0x00FFFFFFu, addr = gpc_dma_rd(sys, true, e + 4u);
        char card[CARD_COLUMNS];
        if (!card_next(strm, card)) {
            g_cards[strm].empty = true;
            *status = TAPE_STAT_FAIL << 8 | k;
            break;
        }
        for (uint32_t i = 0; i < CARD_COLUMNS && i < room; i++) {
            uint8_t c = host_to_ebcdic(card[i]);
            if (!tape_byte(sys, rcb, addr + i, &c, true)) *status = TAPE_STAT_FAIL << 8 | k;
        }
        if (!(lbe & 0x04000000u)) break;
    }
    return true;
}

/* An empty reader that has been given more cards raises an attention. */
static void gpc_card_poll(system_t *sys)
{
    static uint64_t next;
    if (sys->master_beats < next) return;
    next = sys->master_beats + 2000000u;
    for (uint32_t strm = 0; strm < 16u; strm++) {
        char card[CARD_COLUMNS];
        const long at = g_cards[strm].at;
        if (!g_cards[strm].empty || !card_next(strm, card)) continue;
        g_cards[strm].at = at;
        g_cards[strm].empty = false;
        tape_attention_later(sys, g_cards[strm].port, g_cards[strm].trunk, strm, 0u, CARD_ATTN_READY);
    }
}

static void gpc_tape_poll(system_t *sys)
{
    for (unsigned i = 0; i < 8u; i++) {
        if (!g_tape_attn[i].due || sys->master_beats < g_tape_attn[i].at) continue;
        const uint32_t port = g_tape_attn[i].port, trunk = g_tape_attn[i].trunk, strm = g_tape_attn[i].strm;
        const uint32_t ca = g_gpc_state[port & 15u][trunk & 15u].caa, sentry = ca + 32u + 16u * strm;
        if (gpc_dma_rd(sys, true, sentry + 8u) != 0u) continue;          /* the last response is not yet taken */
        gpc_dma_wr(sys, true, sentry + 12u, 0u);
        gpc_dma_wr(sys, true, sentry + 8u, (g_tape_attn[i].mech << 24) | (1u << 20) | (g_tape_attn[i].bits << 8));
        gpc_dma_wr(sys, true, ca + 8u, gpc_dma_rd(sys, true, ca + 8u) | (0x80000000u >> strm));
        cpu_raise_peripheral_irq(sys, port, trunk);
        g_tape_attn[i].due = false;
        return;
    }
}

static void gpc_stream_chain(system_t *sys, uint32_t port, uint32_t trunk, uint32_t ca, uint32_t strm, uint32_t k0)
{
    const uint32_t sentry = ca + 32u + 16u * strm;
    const uint32_t rcb    = gpc_dma_rd(sys, true, sentry + 4u);       /* SAW1 */
    const uint32_t lba    = gpc_dma_rd(sys, true, rcb + 12u);
    const uint32_t ala    = gpc_dma_rd(sys, true, rcb + 20u);
    if (k0 == 0u) gpc_dma_wr(sys, true, sentry, 0u);                  /* SAW0 consumed (the host checks 'SAW not cleared') */
    uint32_t p0 = 0, p1 = 0;
    const bool present = gpc_stream_props(sys, port, trunk, strm, &p0, &p1);
    const bool is_oper = present && (p0 >> 24) == 8u;
    const bool is_disc = present && (p0 >> 24) >= 0x33u && (p0 >> 24) <= 0x42u;   /* an EMAS disc class, not an OP/LP/MT */
    if (is_oper && !g_oper.known) { g_oper.known = true; g_oper.port = port; g_oper.trunk = trunk; g_oper.strm = strm; }
    bool failed = false, pending = false, prompt_written = false;
    uint32_t residue = 0u, fep_flags = 0u;
    const bool fep = present && (p0 >> 24) == 0x0Eu && (gpc_dma_rd(sys, true, lba) >> 24) == 0x84u;
    if (fep) {
        g_fep.known = true; g_fep.port = port; g_fep.trunk = trunk; g_fep.strm = strm;
        residue = gpc_fep_chain(sys, rcb, lba, ala, &fep_flags);
    }
    const uint32_t w7 = gpc_dma_rd(sys, true, rcb + 28u), w8 = gpc_dma_rd(sys, true, rcb + 32u);
    /* W7's command is its top byte: 0x02 do chain, 0x12 seek cylinder, 0x1E seek cylinder, sector and head (bit 0x10). */
    if (is_disc && ((w7 >> 24) & 0x10u)) {
        /* Seek: W8 = CYL<<16 | (80*(SECT-1))<<8 | HEAD (disc23s.imp:1443-1444, RQB_W8).  EPAGESIZE is 4, so the sector
         * field is 20*4 = 80 per sector. */
        g_disc_cyl = w8 >> 16;
        g_disc_head = w8 & 0xFFu;
        g_disc_sect = ((w8 >> 8) & 0xFFu) / 80u + 1u;
    }
    uint32_t tape_status = 0u;
    const bool tape = present && (p0 >> 24) == 0x05u && gpc_tape_chain(sys, port, trunk, strm, rcb, lba, ala, &tape_status, &residue);
    if (tape_status) { failed = !(tape_status & TAPE_QUIET); fep_flags = tape_status & 0xFFFFu; }
    uint32_t card_status = 0u;
    const bool cards = present && (p0 >> 24) == 0x04u && gpc_card_chain(sys, port, trunk, strm, rcb, lba, ala, &card_status);
    if (card_status) { failed = true; fep_flags = card_status; }
    uint32_t kend = k0;      /* index of the last word the chain consumed (for the completion's index) */
    uint32_t printer_index = 0u;
    /* A printer's data chain; the connect, properties and sense chains go through the general loop. */
    const uint32_t first = gpc_dma_rd(sys, true, lba);
    const bool printing = present && (p0 >> 24) == 6u && (first & 0x80000000u) != 0u && ((first >> 16) & 0xFFu) == 0x70u;
    if (printing) printer_index = gpc_printer_chain(sys, port, trunk, strm, gpc_dma_rd(sys, true, sentry + 4u), lba, ala);
    for (uint32_t k = k0; k < GPC_MAX_LBE && !failed && !pending && !printing && !fep && !tape && !cards; k++) {
        const uint32_t lbe = gpc_dma_rd(sys, true, lba + 4u * k);
        const uint32_t cmd = (lbe >> 8) & 0xFFu, ix = lbe & 0xFFu;
        kend = k;
        /* A TIC (X'01000000'+J, command 0) after a search ID jumps back to the search if the ID did not match.  The search
         * is accepted (its ID record is not modelled), so the chain falls through to the read that follows the TIC. */
        if (is_disc && (lbe & 0xFFFFFF00u) == 0x01000000u) continue;   /* command 0 only: a status read (cmd 1) is not a TIC */
        if (is_disc && (lbe & 0x02000000u)) {
            /* A literal LBE carries its operand in the low byte: with the 0x1000 flag it is a sector select (offset
             * 80*(SECT-1), disc23s.imp:1412-1420), otherwise a head select (`X'86000000'+HEAD`).  A command word may follow
             * it: 0x0A is the read (`X'86000000'` then `X'00000A00'`, the label read, disc23s.imp:854-895). */
            const uint32_t v = lbe & 0xFFu;
            if (lbe & 0x1000u) g_disc_sect = v / 80u + 1u;
            else               g_disc_head = v;
            const uint32_t next = gpc_dma_rd(sys, true, lba + 4u * (k + 1u));
            bool chains = (lbe & 0x04000000u) != 0u;
            if (!(next & 0xFF000000u) && ((next >> 8) & 0xFFu) == 0x0Au) {
                k++;                                    /* the command word is consumed: its own chain bit decides */
                kend = k;
                chains = (next & 0x04000000u) != 0u;
                if (!disc_read_into_ale(sys, strm, ala, ix)) failed = true;
            }
            if (!chains) break;
            continue;
        }
        /* The disc image holds page data only: no home addresses, ID records or bad-track flags.  So connect,
         * disconnect, properties, status, sense, search ID and page read/write are all a disc can do here.  Anything
         * else (the formatter's and labeller's writes, the diagnostic track read) fails rather than "succeed" with
         * nothing done. */
        if (is_disc && cmd != 0x01u && cmd != 0x04u && cmd != 0x08u && cmd != 0x09u && cmd != 0x0Eu &&
            cmd != 0x22u && cmd != 0x23u && cmd != 0x69u) {
            fprintf(stderr, "[DISC] stream %u: command %02X (LBE %08X) is not modelled -- refused\n", strm, cmd, lbe);
            failed = true;
            break;
        }
        switch (cmd) {
        case 0x08u: if (!present) failed = true; break;                  /* connect a stream with nothing on it */
        case 0x0Eu: if (present) { const uint32_t w[2] = { p0, p1 }; gpc_ale_store(sys, ala, ix, w, 2); } break;
        case 0x04u:                                                     /* sense */
            if (present && is_disc) {
                /* A disc's sense buffer is 44 bytes and its first word is the property word (DISCGROPE/PROPCODES reads
                 * it from CA+0x240 after a 44-byte sense, grope22s.imp:1846-1900). */
                /* Word 10 is DDT_SENSE4 (disc23s.imp:528, I+40).  Its top bit gates the label read for an EDS100/200
                 * (`DDT_SENSE4 & I<<28`, I = 8): set when a medium is mounted.  INFERRED from that test. */
                uint32_t w[11] = { p0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
                if (sys->dcu2.image_fp) w[10] = 0x80000000u;
                gpc_ale_store(sys, ala, ix, w, 11);
            } else if (present && (p0 >> 24) == 0x05u) {               /* a tape's, after an abnormal end */
                const uint32_t entry = ala + (ix & ~1u) * 4u;
                const uint32_t room = gpc_dma_rd(sys, true, entry) & 0x00FFFFFFu, addr = gpc_dma_rd(sys, true, entry + 4u);
                for (uint32_t i = 0; i < room && i < 16u; i++) {
                    const uint32_t mech = (gpc_dma_rd(sys, true, rcb + 24u) >> 24) & 7u;
                    uint8_t c = i == 1u ? g_tape[strm & 15u][mech].sense
                              : i == 5u && g_tape[strm & 15u][mech].blank ? TAPE_SENSE4_BLANK : 0u;
                    tape_byte(sys, rcb, addr + i, &c, true);
                }
            } else if (present) {
                gpc_ale_store(sys, ala, ix, NULL, 3);                  /* 12 clear bytes */
            }
            break;
        case 0x02u:                                                     /* read */
            if (!present) break;
            if (is_oper && g_oper_have && g_oper_state == 3) {          /* the operator's line is ready */
                const uint32_t entry = ala + (ix & ~1u) * 4u;
                const uint32_t room = gpc_dma_rd(sys, true, entry) & 0x00FFFFFFu, addr = gpc_dma_rd(sys, true, entry + 4u);
                const char *line = g_oper_line + (g_oper_reply ? 1 : 0);
                const size_t n = strlen(line);
                for (uint32_t i = 0; i < room; i++) {
                    uint8_t c = i < n ? gpc_ascii_to_ebcdic((uint8_t)line[i]) : (i == n ? 0x1Du : 0x40u);
                    uint32_t wa = (addr + i) & ~3u, sh = 8u * (3u - ((addr + i) & 3u));
                    uint32_t w = gpc_dma_rd(sys, true, wa);
                    gpc_dma_wr(sys, true, wa, (w & ~(0xFFu << sh)) | ((uint32_t)c << sh));
                }
                g_oper_have = false; g_oper_state = 0;
                g_gpc_pend.active = false;
            } else {
                pending = true;                                         /* waits for the operator */
                if (is_oper) { g_gpc_pend.active = true; g_gpc_pend.port = port; g_gpc_pend.trunk = trunk;
                               g_gpc_pend.ca = ca; g_gpc_pend.strm = strm; g_gpc_pend.k = k; }
            }
            break;
        case 0x03u:
            if (present && (lbe & 0x80000000u)) {
                gpc_stream_output(sys, ala, ix, p0, strm);              /* write */
                if (is_oper) g_oper_writes++;
                if (is_oper && g_oper_state == 1) {                     /* is this OPER's "COMMAND:" prompt? */
                    const uint32_t e = ala + (ix & ~1u) * 4u;
                    const uint32_t nb = gpc_dma_rd(sys, true, e) & 0x00FFFFFFu, ad = gpc_dma_rd(sys, true, e + 4u);
                    const uint32_t w0 = gpc_dma_rd(sys, true, ad & ~3u);
                    const uint8_t b0 = (uint8_t)(w0 >> (8u * (3u - (ad & 3u))));
                    if (nb == 8u && b0 == 0xC3u) prompt_written = true;   /* EBCDIC 'C' of COMMAND: */
                }
            }
            break;
        case 0x01u:
            if (is_disc && present) {
                /* The disc's status read (48 bytes, IGNORELB; disc23s/grope22s).  Answered in the sense layout: word 0 the
                 * property word, word 10 (DDT_SENSE4) with its top bit set while a medium is mounted.  That answer is what
                 * makes the driver read the volume label (READ DLABEL, disc23s.imp:854-895).  The layout is INFERRED from
                 * that behaviour; the test that pins it is test_disc_status_read_starts_the_label_read. */
                const uint32_t e = ala + (ix & ~1u) * 4u;
                const uint32_t room = gpc_dma_rd(sys, true, e) & 0x00FFFFFFu, addr = gpc_dma_rd(sys, true, e + 4u);
                uint32_t w[12] = { p0, 0, 0, 0, 0, 0, 0, 0, 0, 0, sys->dcu2.image_fp ? 0x80000000u : 0u, 0 };
                for (uint32_t i = 0; i < room / 4u && i < 12u; i++) gpc_dma_wr(sys, true, addr + 4u * i, w[i]);
            } else if (is_disc) {
                fprintf(stderr, "[DISC] stream %u: status read on a stream with no device -- refused\n", strm);
                failed = true;
            }
            break;
        case 0x22u:                                                     /* disc read of a page (DISC/FPC) */
            if (is_disc && !disc_read_into_ale(sys, strm, ala, ix)) failed = true;
            break;
        case 0x69u:                                                     /* search ID: the head is already positioned by the
                                                                         * seek and sector literals, which are modelled exactly;
                                                                         * the ID record itself is not (INFERRED) */
            break;
        case 0x23u:                                                     /* disc write of a page (DISC/FPC) */
            if (is_disc && !disc_write_from_ale(sys, strm, ala, ix)) failed = true;
            break;
        default: break;       /* disconnect, initialise, write control, load repertoire ...: accepted */
        }
        if (!(lbe & 0x04000000u)) break;                                /* not chained: end of list */
    }
    if (pending) return;
    if (prompt_written) g_oper_state = 2;                               /* the COMMAND: prompt is on the screen */
    /* Completion: interrupt flags first (the host clears the PIW bit itself after it has seen RESP0), then the
     * responses, then the peripheral interrupt.  PIW0 bit = stream (MSB first); SAC flag bit = trunk. */
    gpc_dma_wr(sys, true, ca + 8u, gpc_dma_rd(sys, true, ca + 8u) | (0x80000000u >> strm));
    gpc_dma_wr(sys, true, sentry + 12u, residue);                                         /* RESP1 */
    /* RESP0's low byte is the index of the LBE the chain reached, which the disc driver takes as ERRLBE
     * (disc23s.imp:1478-1500): a complete chain reports its word count, so the transfer is not read as failed. */
    /* A failed chain reports the index of the LBE that failed (ERRLBE), a complete one the count of words. */
    const uint32_t resp_index = is_disc ? ((failed ? kend : kend + 1u) & 0xFFu) : printer_index;
    gpc_dma_wr(sys, true, sentry + 8u,  (failed ? GPC_RESP_ABNORMAL : GPC_RESP_NORMAL) | resp_index | fep_flags);   /* RESP0 */
    cpu_raise_peripheral_irq(sys, port, trunk);
}

static void gpc_stream_request(system_t *sys, uint32_t port, uint32_t trunk, uint32_t ca, uint32_t strm)
{
    gpc_stream_chain(sys, port, trunk, ca, strm, 0u);
}

/* An attention interrupt on the operator stream (a key press): RESP0 = 1<<20 | key.  Not sent while the guest
 * has not yet consumed the previous response of that stream. */
static bool gpc_oper_attention(system_t *sys, uint32_t key)
{
    if (!g_oper.known || !g_gpc_state[g_oper.port & 15u][g_oper.trunk & 15u].init) return false;
    const uint32_t ca = g_gpc_state[g_oper.port & 15u][g_oper.trunk & 15u].caa;
    const uint32_t sentry = ca + 32u + 16u * g_oper.strm;
    if (gpc_dma_rd(sys, true, sentry + 8u) != 0u) { return false; }
    
    gpc_dma_wr(sys, true, sentry + 12u, 0u);
    gpc_dma_wr(sys, true, sentry + 8u, (1u << 20) | key);
    gpc_dma_wr(sys, true, ca + 8u, gpc_dma_rd(sys, true, ca + 8u) | (0x80000000u >> g_oper.strm));
    cpu_raise_peripheral_irq(sys, g_oper.port, g_oper.trunk);
    return true;
}

/* One line from standard input, without blocking.  Not stdio: lines it had read ahead would be invisible to poll()
 * and would wait there until more input arrived. */
static bool oper_stdin_line(char *out, size_t size, bool *eof)
{
    static char buf[1024];
    static size_t n;
    char *nl = memchr(buf, '\n', n);
    if (!nl && n < sizeof buf) {
        struct pollfd pf = { 0, POLLIN, 0 };
        if (poll(&pf, 1, 0) <= 0) return false;
        const ssize_t r = read(0, buf + n, sizeof buf - n);
        if (r < 0) return false;
        if (r == 0 && n == 0) { *eof = true; return false; }
        n += (size_t)r;
        nl = memchr(buf, '\n', n);
        if (!nl && r > 0 && n < sizeof buf) return false;          /* part of a line */
    }
    const size_t len = nl ? (size_t)(nl - buf) : n;
    const size_t used = nl ? len + 1u : n;
    const size_t copy = len < size - 1u ? len : size - 1u;
    memcpy(out, buf, copy);
    out[copy] = 0;
    out[strcspn(out, "\r")] = 0;
    memmove(buf, buf + used, n - used);
    n -= used;
    return true;
}

bool cpu_oper_stdin_line(char *out, size_t size, bool *eof);
bool cpu_oper_stdin_line(char *out, size_t size, bool *eof) { return oper_stdin_line(out, size, eof); }

/* Called every few thousand beats: fetch the next host line, and advance the COMMAND / prompt / ENTER / read
 * sequence by one step when the guest is ready for it. */
static void gpc_host_poll(system_t *sys)
{
    static FILE *fin; static bool opened, stdin_mode, eof;
    if (!opened) {
        opened = true;
        const char *path = sys->config.oper_input;
        if (strcmp(path, "stdin") == 0) stdin_mode = true;
        else if (path[0] && !(fin = fopen(path, "r"))) fprintf(stderr, "[OPER] cannot open %s\n", path);
    }
    if (!g_oper.known || g_oper_writes < 2) return;       /* OPER is not up until it has cleared and drawn its screen */
    if (sys->master_beats < sys->config.oper_after) return;      /* hold the operator's input back until then */
    if (!g_oper_have && !eof && g_oper_state == 0) {
        if (fin) {
            if (fgets(g_oper_line, sizeof g_oper_line, fin)) {
                g_oper_line[strcspn(g_oper_line, "\r\n")] = 0; g_oper_have = true;
            } else eof = true;
        } else if (stdin_mode) {
            if (oper_stdin_line(g_oper_line, sizeof g_oper_line, &eof)) g_oper_have = true;
        }
    }
    if (!g_oper_have) return;
    if (g_oper_state == 0) g_oper_reply = g_oper_line[0] == '<';
    /* A reply: press ENTER, and press it again later if the prompt was not yet up (OPER ignores it until then). */
    if (g_oper_reply && (g_oper_state == 0 || (g_oper_state == 3 && !g_gpc_pend.active
                                                && sys->master_beats - g_oper_reply_at >= 2000000u))) {
        if (gpc_oper_attention(sys, 0x8000u)) { g_oper_state = 3; g_oper_reply_at = sys->master_beats; }
        return;
    }
    if (g_oper_state == 0) { if (gpc_oper_attention(sys, 0x2000u)) g_oper_state = 1; }      /* COMMAND key */
    else if (g_oper_state == 2) { if (gpc_oper_attention(sys, 0x8000u)) g_oper_state = 3; } /* ENTER key */
    else if (g_oper_state == 3 && g_gpc_pend.active) {                                       /* the read is waiting */
        g_gpc_pend.active = false;
        gpc_stream_chain(sys, g_gpc_pend.port, g_gpc_pend.trunk, g_gpc_pend.ca, g_gpc_pend.strm, g_gpc_pend.k);
    }
}

/* The host sent the channel flag: let the controller look at its communications area. */
static bool gpc_channel_flag(system_t *sys, uint32_t port, uint32_t trunk)
{
    __typeof__(g_gpc_state[0][0]) *g = &g_gpc_state[port & 15u][trunk & 15u];
    const bool virt = g->init;
    const uint32_t ca = virt ? g->caa : 0u;
    if (gpc_dma_rd(sys, virt, ca + 0u) != 0xFFFFFFFFu) return false;   /* not handed over */
    const uint32_t paw = gpc_dma_rd(sys, virt, ca + 4u);
    /* Nothing pending in the CA means this write was not a request, so let the
     * host-defined console shortcut have it (they share 40PT0800 on port 0 trunk 0). */
    if (paw == 0u) return false;
    /* The controller zeroes PAW once it has taken the request; GPC40S waits for that and, if it never happens,
     * re-fires the flag and reports 'GPC PAW not cleared'. */
    gpc_dma_wr(sys, virt, ca + 4u, 0u);
    if (paw & GPC_PAW_LOAD_MICROPROGRAM) {
        gpc_dma_wr(sys, virt, ca + 24u, GPC_NORMAL_TERMINATION);       /* CRESP0 */
        return true;
    }
    if ((paw & 0xFF000000u) == GPC_PAW_STREAM_REQUEST) {
        gpc_stream_request(sys, port, trunk, ca, paw & 0xFu);
        return true;
    }
    if ((paw & 0xFF000000u) == 0x02000000u) {
        /* READ STREAM LOG (fast46s STREAM LOG): a request on one stream, the same chain format. */
        gpc_stream_request(sys, port, trunk, ca, paw & 0xFu);
        return true;
    }
    if ((paw & 0xFF000000u) == 0x07000000u) {
        /* A batch request (EMAS SET PAW, disc23s.imp): one bit per stream, bit (0x8000 >> stream) in the low 16 bits. */
        for (uint32_t st = 0; st < 16u; st++)
            if (paw & (0x8000u >> st)) gpc_stream_request(sys, port, trunk, ca, st);
        return true;
    }
    if (paw & GPC_PAW_CONTROLLER_REQUEST) {
        const uint32_t csaw0 = gpc_dma_rd(sys, virt, ca + 16u);
        const uint32_t csaw1 = gpc_dma_rd(sys, virt, ca + 20u);
        /* The low nibble holds the termination-interrupt flags: 0x0 normal, 0x4 "no termination interrupt"
         * (grope22s.imp:2026, the disc trunk's controller request).  Both are the initialise request. */
        if ((csaw0 & 0xFFFFFFF0u) == GPC_CSAW0_INIT_CONTROLLER) {
            /* INI = { PSTS, PSTA, CAA, SOE }: the host's segment table, and the new CA (virtual). */
            const uint32_t new_caa = gpc_dma_rd(sys, virt, csaw1 + 8u);
            g->init = true;
            g->caa  = new_caa;
            gpc_dma_wr(sys, true, new_caa + 24u, GPC_NORMAL_TERMINATION);   /* CRESP0 of the NEW CA */
            return true;
        }
    }
    return true;   /* a pending request was taken, even if its PAW form is unknown */
}

static bool cpu_remote_ipl_write(system_t *sys, uint32_t n, uint32_t val);
static bool cpu_block2_write(system_t *sys, uint32_t n, uint32_t val)
{
    if (cpu_remote_ocp_reg(sys, n) && (n & 0xFFFFu) != 0x6014u) {
        uint32_t *r = ocp_reg_by_port(sys, (n >> 22) & 3u, n & 0xFFu);
        if (r) *r = val;
        return true;
    }
    if ((n >> 24) == 0x42u) return cpu_remote_ipl_write(sys, n, val);
    /* S series: the supervisor's REMOTE ACTIVATE (sup29gs.imp:4115) writes 0x80 to register 0x6014 of the other OCP's SCU port,
     * 40000000 | port << 22 | 6014 (P2/P3 write 0x80 to 42P06014, P4 0x40000000 to 42P06016): start it from the restart state
     * the caller has just copied to real 0x80. */
    if ((n >> 24) == 0x40u && (n & 0xFFFFu) == 0x6014u) return cpu_remote_ipl_write(sys, n, val == 0x80u ? 0x100u : val);
    { uint32_t k_, r_; if (img_smac_decode(sys, n, &k_, &r_)) return cpu_smac_write(sys, n, val); }
    uint32_t reg = (n >> IMGB2_REG_SHIFT) & 0xFFu;
    /* The SAC registers in sheet 30's list carry no access annotation, and the
     * trunk "Function" register is marked "Read only". Neither is writable. */
    if (n & IMGB2_SAC_MASK) return false;
    if (reg == 0x09) return false;
    img_b2_trunk_t *t = img_b2_trunk(sys, n);
    if (!t) return false;
    if (!img_b2_trunk_present(sys, n)) return true;   /* nothing on this trunk: the write goes nowhere */
    switch (reg) {
        case 0x00: t->address      = val & 0xFFFFFFC0u; return true;  /* 0-3 reserved */
        case 0x08:
            t->control = val;
            bool flag_taken = false;
            {   /* a configured GPC: master clear (2) resets its state; the channel flag (1) starts it.
                 * Port 0 trunk 0 is included: grope22s SEND CHFLAG writes GPC DEST = X'40000800',
                 * the same register the host-defined console shortcut below uses, so a request
                 * waiting in the CA takes precedence over printing a character. */
                const controller_info_t *gc = img_b2_controller_at(sys, n);
                if (gc && (strcmp(gc->type, "gpc") == 0 || strcmp(gc->type, "disc") == 0)) {
                    const uint32_t gp = (n >> IMGB2_PORT_SHIFT) & 0xFu, gt = (n >> IMGB2_TRUNK_SHIFT) & 0xFu;
                    /* 2 = master clear, 1 = send channel flag; 3 is the "suspend" SAC GROPE sends twice. */
                    if (val == 2u) g_gpc_state[gp][gt].init = false;
                    if (val == 1u) flag_taken = gpc_channel_flag(sys, gp, gt);
                }
            }
            /* Host-defined console output (port 0, trunk 0 only): the guest stores
             * an EBCDIC byte in diag_data (0x40000E00), then writes control bit 0
             * at 0x40000800 to send it to the terminal.  Skipped when the write was
             * consumed as a channel flag for a request pending in the CA. */
            if (!flag_taken && ((n >> IMGB2_PORT_SHIFT) & 0xFu) == 0u &&
                ((n >> IMGB2_TRUNK_SHIFT) & 0xFu) == 0u && (val & 0x1u)) {
                uint8_t byte = (uint8_t)(t->diag_data & 0xFFu);
                gpc_write_register(sys, GPC_REG_DATA, byte);
                gpc_write_register(sys, GPC_REG_CCR, GPC_CMD_WRITE_CHAR);
            }
            return true;
        case 0x0C: t->sys_status   = val;               return true;
        case 0x0D: t->diag_status  = val;               return true;
        default:   t->diag_data    = val;               return true;  /* 0x0E */
    }
}

static bool cpu_ocp_block_read(system_t *sys, uint32_t reg, uint32_t *out)
{
    /* 0x6000-0x6003 ARE the segment table base registers, so a read returns the
     * current STB pair rather than anything stored here.  STB0 holds
     * `segment << 18` and STB1 the base in bits 4-28; both are read back in the
     * encoding they were written in, which is what "load PSTB" round-trips. */
    const vm_control_block_t *v = &sys->vm_table[sys->current_vm_index];
    switch (reg) {
        case 0x00: *out = (uint32_t)v->stbr_local.seg_limit << STBR_LIMIT_SHIFT;
                    return true;
        case 0x01: *out = (v->stbr_local.table_base >> STBR_BASE_SHIFT) & STBR_BASE_MASK;
                    return true;
        case 0x02: *out = (uint32_t)v->stbr_public.seg_limit << STBR_LIMIT_SHIFT;
                    return true;
        case 0x03: *out = (v->stbr_public.table_base >> STBR_BASE_SHIFT) & STBR_BASE_MASK;
                    return true;
        case 0x06: *out = sys->ocp.reg[6];   /* the hand keys ([machine] switches); EMAS halts at IPL end if the top half is 0 */
                   return true;
        default:
            /* Everything else is plain storage.  The sheet's "R" rows are read here
             * and refused on write by img_ocp_access(); the "W" rows are refused on
             * read by the guard in cpu_image_store_read(). */
            if (reg >= 0x25u) return false;
            *out = sys->ocp.reg[reg];
            return true;
    }
}

bool cpu_image_store_read(system_t *sys, uint32_t n, uint32_t *out)
{
    /* BLOCK 2 IS DECODED BY ITS OWN LAYOUT.  3.3.3 says of the non-block-0 case
     * that "the remaining bits are interpreted according to the block number", so
     * block 0's "bits 3-15 reserved, must be zero" test does not apply to it:
     * bits 16-28 of a 40PT RR XX address are the port and the trunk.  Testing them
     * for zero would reject every block-2 location there is. */
    if (IMG_BLOCK(n) == 2u) {
        if (getenv("VME_IMG_TRACE") && ((n >> 24) == 0x42u || ((n >> 24) == 0x4Cu && (n & 0xFFFFu) == 0x6A20u)))
            fprintf(stderr, "[IMG] read  %08X  PC=%08X beat=%llu\n", n, sys->cpu->PC, (unsigned long long)sys->master_beats);
        if (!cpu_block2_read(sys, n, out)) {
            fprintf(stderr, "[CPU] image store read of 0x%08X: block 2 register "
                    "0x%02X is not one of sheet 30's 40PT/44P locations\n",
                    n, (n >> IMGB2_REG_SHIFT) & 0xFFu);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        return true;
    }
    /*Block 3 is the 64-bit external block. EMAS 2900 source assumes block-3
     * semantics for channel control/flag operands (stboot1s.asm FIREIO,
     * CFLAGA/PCFLAGA construction, connect/start polling), but the available sources
     * do not define the external-block register protocol; block 3 is also SCU1-only
     * per hardware clarification. Do not turn those software operands into inferred
     * read side effects here; see Documentation/13-emulator-current-state.md.
     */
    if (IMG_BLOCK(n) == 3u) {
        if (cpu_is_scu1(sys)) {
            uint64_t v = scu1_block3_read64(sys, n);
            if (out) *out = (uint32_t)(v >> 32);
            return true;
        }
        fprintf(stderr, "[CPU] image store read of 0x%08X: block 3 is the 64-bit "
                "external block, whose register access protocol is not implemented\n", n);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    if (IMG_BLOCK(n) != 0u || IMG_RESERVED(n) != 0u) {
        fprintf(stderr, "[CPU] image store read of 0x%08X: block 1 is reserved or "
                "the address has non-zero reserved bits; a non-existent location "
                "is a program error (3.4)\n", n);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    if (IMG_SUBBLOCK(n) == 0x40u) {
        if (!cpu_sub40_read(sys, IMG_LINE(n), out)) {
            fprintf(stderr, "[CPU] image store read of 0x%08X: sub-block 0x40 line "
                    "0x%02X is not one of the P4 registers EMAS names\n",
                    n, IMG_LINE(n));
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        return true;
    }
    if (IMG_SUBBLOCK(n) == 0x63u) {
        if (!cpu_sub63_read(sys, IMG_LINE(n), out)) {
            fprintf(stderr, "[CPU] image store read of 0x%08X: sheet 29 lists only "
                    "0x6300-0x6303 in sub-block 0x63\n", n);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        return true;
    }
    if (IMG_SUBBLOCK(n) == 0x60u) {
        /* Reject only what CANNOT be read.  IMG_RDONLY must read: sheet 28's "R"
         * rows are the hand keys and the module property registers, and sheet 27
         * says "Lines 0-16 can be read without access permission".  The check used
         * to be `!= IMG_RW`, which refused the read-only rows too. */
        img_access_t ra = img_ocp_access(IMG_LINE(n));
        /* S series: lines 4 and 5 are the UTBR pair (the supervisor copies them from the other OCP, sup29gs.imp:955); plain storage. */
        if ((IMG_LINE(n) == 0x04u || IMG_LINE(n) == 0x05u) && cpu_is_scu1(sys)) ra = IMG_RW;
        /* Register 0x09 (broadcast system error) is write-only on the sheet, but EMAS reads it (com40s.imp ISWORD2=(X'6009'),
         * then writes 0 "so the SE is not broadcast"): it reads as 0 here, which says no system error is pending. */
        if (IMG_LINE(n) == 0x09u) { *out = 0u; return true; }
        /* Register 0x1D (report failure / retry reporting) is write-only on sheet 28, but the S-series CHOPSUPE's ITIMER reads it,
         * ANDs a mask in and writes it back for a dual OCP (chop22bs.imp:2438-2446, `*LSS_(0+%B); *AND_I; *ST_(0+%B)`):
         * it reads back what was last written. */
        if (IMG_LINE(n) == 0x1Du && sys->ocps_configured >= 2u) { *out = sys->ocp.reg[0x1D]; return true; }
        if (ra == IMG_WONLY || ra == IMG_RESV || ra == IMG_UNDEF) {
            fprintf(stderr, "[CPU] image store read of OCP register 0x%02X "
                    "(0x%08X): no such register -- sheet 28 lists 0x00-0x24 as "
                    "defined\n", IMG_LINE(n), n);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        /* PSD 3.5.1: "Lines 0-16 can be read without access permission", and
         * PSD 9.1's PRIV/ISR/DGW gate is on access to the LOCATIONS concerned --
         * so it applies to the write side, which is where a privileged image store
         * command lives.  A read is not gated. */
        return cpu_ocp_block_read(sys, IMG_LINE(n), out);
    }
    if (IMG_SUBBLOCK(n) != 0u) {
        fprintf(stderr, "[CPU] image store read of 0x%08X: sub-block 0x%02X is not "
                "this machine's layout (block 0 sub-blocks 0 and 0x60 are "
                "implemented)\n", n, IMG_SUBBLOCK(n));
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    if (img_line_access(IMG_LINE(n)) == IMG_RESV) {
        fprintf(stderr, "[CPU] image store read of line %u: no such line in block 0 "
                "sub-block 0 (3.5.1 lists 0-16) -- program error\n", IMG_LINE(n));
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    switch (IMG_LINE(n)) {
        case 0:  *out = sys->cpu->LNB;  return true;   /* SSN/LNB */
        case 1:  *out = sys->cpu->PSR;  return true;
        case 2:  *out = sys->cpu->PC;   return true;
        case 3:  *out = sys->cpu->SSR;  return true;
        case 4:  *out = sys->cpu->SF;   return true;   /* SSN/SF */
        case 5:  *out = sys->cpu->IT;   return true;
        case 6:  *out = sys->cpu->IC;   return true;
        case 7:  *out = sys->cpu->CTB;  return true;
        case 8:  *out = sys->cpu->XNB;  return true;
        case 9:  *out = sys->cpu->B;    return true;
        case 10: *out = sys->cpu->DR;   return true;   /* DR0 = DR(0-31) */
        case 11: *out = sys->cpu->DR_HI; return true;  /* DR1 = DR(32-63) */
        /* 12-15 are A0-A3, the four 32-bit portions of the 128-bit accumulator
         * REGISTER (PSD 3.1.6/3.5.1, "A0 = leftmost 32 bits ... A3 = rightmost 32
         * bits of accumulator register (NOT ACC)").  PSD 3.1.6: "ACC is right
         * aligned in the accumulator register so that ACC (0-31) occupies A3, A2 or
         * A0 depending on whether ACS = 32, 64 or 128 bits."  So the accumulator's
         * LOW word is A3 (line 15) and its HIGH word is A2 (line 14) -- NOT A0/A1.
         * An earlier mapping put ACC at A0 and ACC_HI at A1, the mirror of the
         * sheet, which would hand a dump reader the two most significant quarters
         * as if they were the visible accumulator.  A0 and A1 are above any width
         * this machine models, so they read as zero. */
        case 12: *out = 0u; return true;               /* A0, bits 0-31 */
        case 13: *out = 0u; return true;               /* A1, bits 32-63 */
        /* ACC (our field) is the MORE significant word, so A2 (the HIGH word) is ACC
         * and A3 (the LOW word) is ACC_HI -- the reverse of when ACC was the LOW word. */
        case 14: *out = sys->cpu->ACC;    return true;  /* A2 = ACC bits 0-31 */
        case 15: *out = sys->cpu->ACC_HI; return true;  /* A3 = ACC bits 32-63 */
        /* Line 16, processor characteristics.  PSD sheet 27 splits it into four
         * bytes and EMAS branches on two of them within a few instructions of
         * IPL, so it is a real location and not a spare. */
        default: *out = sys->ocp_characteristics; return true;
    }
}

/* Write one image-store word.  3.5.1's access column and 3.4's rule together:
 * a read-only line is a program error, and a read/write line needs PRIV = 1 --
 * which for PSR is stated as "write privilege if PRIV (PSR 13) = 1" and for SSR, IT
 * and IC as "write privilege as for PSR", i.e. the same thing. */
/* A write to OCP registers 0x00-0x03 IS the "Load PSTB" image-store command.
 *
 * PSD 9.1 lists what the mechanism is for -- "... **load PSTB**, ..." -- and
 * mem_stbr_load_one() is what performs it, so no new machinery is needed.  What IS
 * new is that the operation is now REACHABLE, which is the whole point: before
 * this, 0x6000 faulted, so a kernel could not install a segment table the way
 * every real EMAS bootstrap does (stboot1s.asm:312-315 writes LSTL, LSTB, PSTL and
 * PSTB to exactly these four addresses). */
/* STB0 and STB1 are two LOCATIONS that together hold one register pair (3.2.3:
 * "it occupies two image store locations. LSTB0 bits 0-13 segment number limit,
 * LSTB1 bits 4-28 double word aligned real address of the table"), so each half
 * applies on its own write and reads back what was written.
 *
 * They used to be STAGED -- LSTB0 cached and only combined with LSTB1 when the
 * second half arrived -- which meant a read-back of LSTB0 after writing it
 * returned the old limit.  Applying each half separately also removes any
 * dependence on the order the two are written in, which is the wrong thing for a
 * register pair to have.  The other half is read from the register, put back
 * through the same decoder, and so keeps ONE copy of the field layout. */
static void cpu_image_store_write_stbr_half(system_t *sys, bool is_public, bool is_limit,
                                            uint32_t val)
{
    int vmid = (int)sys->current_vm_index;
    if (vmid < 0 || vmid >= MAX_VM_TABLE) return;
    const stbr_t cur = is_public ? sys->vm_table[vmid].stbr_public
                                 : sys->vm_table[vmid].stbr_local;
    uint32_t stb0 = (uint32_t)cur.seg_limit << STBR_LIMIT_SHIFT;
    uint32_t stb1 = (cur.table_base >> STBR_BASE_SHIFT) & STBR_BASE_MASK;
    if (is_limit) stb0 = val; else stb1 = val;
    mem_stbr_load_one(sys, vmid, stb0, stb1, is_public);
}

static bool cpu_ocp_block_write(system_t *sys, uint32_t reg, uint32_t val)
{
    switch (reg) {
        case 0x00: cpu_image_store_write_stbr_half(sys, false, true,  val); return true;
        case 0x01: cpu_image_store_write_stbr_half(sys, false, false, val); return true;
        case 0x02: cpu_image_store_write_stbr_half(sys, true,  true,  val); return true;
        case 0x03: cpu_image_store_write_stbr_half(sys, true,  false, val); return true;
        default:
            if (reg >= 0x25u) return false;
            sys->ocp.reg[reg] = val;
            return true;
    }
}

bool cpu_image_store_write(system_t *sys, uint32_t n, uint64_t val)
{
    /* Block 2 first, for the same reason as on the read side: its bits 16-28 are
     * the port and trunk, not reserved. */
    if (IMG_BLOCK(n) == 2u) {
        /* ISR and DGW are the DIAGNOSTIC read/write enables.  The ordinary trunk registers -- address (0x00) and
         * control (0x08, the channel flag) -- are the I/O path itself: CHOPSUPE's GDC sets the flag from its
         * service loop after `LSS X'382E'; ST (3)` has left ISR/DGW clear, and does not touch SSR first. */
        const uint32_t b2reg = (n >> IMGB2_REG_SHIFT) & 0xFFu;
        const bool ordinary = (b2reg == 0x00u || b2reg == 0x08u) &&
                              (sys->cpu->PSR & (PSR_PRIV_MASK << PSR_PRIV_SHIFT)) != 0u;
        if (!ordinary && !img_access_permitted(sys)) {
            fprintf(stderr, "[CPU] image store write to block 2 location 0x%08X "
                    "without PRIV (PSR 13) and ISR (SSR 8) and DGW (SSR 7)\n", n);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        if (getenv("VME_IMG_TRACE") && ((n >> 24) == 0x42u || (n >> 24) == 0x4Cu))
            fprintf(stderr, "[IMG] write %08X = %08X  PC=%08X beat=%llu\n", n, (uint32_t)val, sys->cpu->PC, (unsigned long long)sys->master_beats);
        if (!cpu_block2_write(sys, n, (uint32_t)val)) {
            fprintf(stderr, "[CPU] image store write to block 2 location 0x%08X: "
                    "read only per sheet 30, or not a location it defines\n", n);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        return true;
    }/* As on read, do not infer the external block's write/handshake semantics
     * from the SCU1 stboot bootstrap constants alone; block 3 is also SCU1-only
     * per hardware clarification. See Documentation/13-emulator-current-state.md.
     */
    if (IMG_BLOCK(n) == 3u) {
        if (cpu_is_scu1(sys)) {
            scu1_block3_write64(sys, n, val);
            return true;
        }
        fprintf(stderr, "[CPU] image store write to 0x%08X: block 3 is the 64-bit "
                "external block, whose register access protocol is not implemented\n", n);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    /* Block 1 on an S series (SCU1): EMAS initialises a DCU2 by writing X'00180000' to X'20000010' | port << 22
     * (chop22bs.imp:1893-1895).  PSD 2.5.1 5/5 calls block 1 "Reserved"; the location is known only from EMAS. */
    if (IMG_BLOCK(n) == 1u && cpu_is_scu1(sys)) {
        if (!img_access_permitted(sys) && !(sys->cpu->PSR & (PSR_PRIV_MASK << PSR_PRIV_SHIFT))) {
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        if (scu1_block1_write(sys, n, (uint32_t)val)) return true;
        fprintf(stderr, "[CPU] image store write to 0x%08X: block 1 (DCU2) defines only line 0x10, the initialise "
                "write\n", n);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    if (IMG_BLOCK(n) != 0u || IMG_RESERVED(n) != 0u) {
        fprintf(stderr, "[CPU] image store write to 0x%08X: block 1 is reserved or "
                "the address has non-zero reserved bits; a non-existent location "
                "is a program error (3.4)\n", n);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    if (IMG_SUBBLOCK(n) == 0x40u) {
        if (!img_access_permitted(sys)) {
            fprintf(stderr, "[CPU] image store write to sub-block 0x40 line 0x%02X "
                    "without PRIV (PSR 13) and ISR (SSR 8) and DGW (SSR 7)\n",
                    IMG_LINE(n));
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        if (!cpu_sub40_write(sys, IMG_LINE(n), (uint32_t)val)) {
            fprintf(stderr, "[CPU] image store write to sub-block 0x40 line 0x%02X: "
                    "not a register EMAS names\n", IMG_LINE(n));
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        return true;
    }
    /* Sub-block 0x63 is four read-only locations (sheet 29's access column is "R"
     * on all four), so a write to it is 'write to read only' under 3.4. */
    if (IMG_SUBBLOCK(n) == 0x63u) {
        fprintf(stderr, "[CPU] image store write to 0x%08X: sub-block 0x63 is read "
                "only (sheet 29)\n", n);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    if (IMG_SUBBLOCK(n) == 0x60u) {
        /* An S series (SCU1) OCP: CHOPSUPE's S start-up writes 0x602B ("unset selective masks", chop22bs.imp) and com40s
         * writes 0x602A (selective inhibit SSR).  Sheet 28 does not define them, so a P-series OCP faults on them, as
         * before; on SCU1 they are accepted and ignored (the masks they set are not modelled). */
        if (cpu_is_scu1(sys) && (IMG_LINE(n) == 0x2Au || IMG_LINE(n) == 0x2Bu)) return true;
        img_access_t oa = img_ocp_access(IMG_LINE(n));
        /* S series: lines 4 and 5 are the UTBR pair (the supervisor copies them from the other OCP, sup29gs.imp:955); plain storage. */
        if ((IMG_LINE(n) == 0x04u || IMG_LINE(n) == 0x05u) && cpu_is_scu1(sys)) oa = IMG_RW;
        if (oa == IMG_RESV || oa == IMG_UNDEF) {
            fprintf(stderr, "[CPU] image store write to OCP register 0x%02X "
                    "(0x%08X): no such register -- sheet 28 defines 0x00-0x24\n",
                    IMG_LINE(n), n);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        if (oa == IMG_RDONLY) {
            fprintf(stderr, "[CPU] image store write to OCP register 0x%02X, which "
                    "is read only (3.4: 'write to read only ... leads to a program "
                    "error interrupt')\n", IMG_LINE(n));
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        /* The ordinary control registers -- hooter, system interrupt, RTC X/Y/Z, clock module -- are written by
         * CHOPSUPE with a bare SSR interrupt mask (DT sets the clock this way), so PRIV alone admits them; the
         * diagnostic ones keep the three-bit rule. */
        const uint32_t ol = IMG_LINE(n);
        /* Registers 0x00-0x03 are LSTL, LSTB, PSTL and PSTB.  CHOPSUPE installs the segment tables of the supervisor it
         * loads with `LSS ((0)+B); ST ((0)+B)` under the bare SSR mask X'382E' (ISR/DGW clear) and PRIV set, as
         * stboot1s does, so PRIV alone admits them. */
        /* 0x10/0x11 are dboot's OLAYS descriptor: `LSS.G &OLAYS` / `ST.G &OLAYS`
         * (dboot22s.asm:380-398) move BOTH words as one 64-bit pair, under the bare
         * SSL mask, exactly like the registers above -- so PRIV alone admits them. */
        /* An S series (SCU1) CHOPSUPE also drives the display lights (0x6016, `LIGHTS`) from code that runs with a bare SSR
         * mask, so there PRIV alone admits 0x16/0x17 too. */
        const bool ocp_ordinary = (ol <= 0x03u || ol == 0x08u || ol == 0x0Au || (ol >= 0x0Cu && ol <= 0x11u) ||
                                   (cpu_is_scu1(sys) && (ol == 0x16u || ol == 0x17u))) &&
                                  (sys->cpu->PSR & (PSR_PRIV_MASK << PSR_PRIV_SHIFT)) != 0u;
        if (!ocp_ordinary && !img_access_permitted(sys)) {
            fprintf(stderr, "[CPU] image store write to OCP register 0x%02X "
                    "without PRIV (PSR 13) and ISR (SSR 8) and DGW (SSR 7) -- "
                    "9.1 requires all three\n", IMG_LINE(n));
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        if (IMG_LINE(n) == 0x0Cu || IMG_LINE(n) == 0x0Du || IMG_LINE(n) == 0x0Eu) rtc_register_write(sys, IMG_LINE(n), (uint32_t)val);
        if (!cpu_ocp_block_write(sys, IMG_LINE(n), (uint32_t)val)) {
            fprintf(stderr, "[CPU] image store write to OCP register 0x%02X did "
                    "not complete\n", IMG_LINE(n));
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
            return false;
        }
        return true;
    }
    if (IMG_SUBBLOCK(n) != 0u) {
        fprintf(stderr, "[CPU] image store write to 0x%08X: sub-block 0x%02X is not "
                "this machine's layout (block 0 sub-blocks 0 and 0x60 are "
                "implemented)\n", n, IMG_SUBBLOCK(n));
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    img_access_t a = img_line_access(IMG_LINE(n));
    if (a == IMG_RESV) {
        fprintf(stderr, "[CPU] image store write to line %u: no such line (3.5.1 "
                "lists 0-16) -- program error\n", IMG_LINE(n));
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    /* ONOFF (chop22bs.imp:3895) reads an ISAS table word and read-modify-writes the image store address in its low half.
     * The S2 table (2956) has 0 for "inhibit retry reports", so CHOPSUPE reads and writes back image store address 0.
     * The value written is the value read, so on an S series (SCU1) that write is accepted as a no-op. */
    if (a == IMG_RDONLY && IMG_LINE(n) == 0u && IMG_SUBBLOCK(n) == 0u && cpu_is_scu1(sys)) return true;
    if (a == IMG_RDONLY) {
        fprintf(stderr, "[CPU] image store write to line %u, which 3.5.1 marks READ "
                "ONLY -- program error\n", IMG_LINE(n));
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    /* 9.1's three-bit gate, not PRIV alone.  See img_access_permitted().
     *
     * One exception: the SSR itself (line 3).  3.4 says the privilege is checked against an access lock held
     * with each image-store LOCATION, and CHOPSUPE's idle and exit paths write the SSR as X'0826' and X'382E'
     * (`*LSS_X'382E'; *ST_(3)`), values with neither ISR nor DGW set, then write it again.  With the blanket
     * three-bit rule the second write is refused and the program-error interrupt it takes never lets the
     * loop run.  So the SSR's lock needs PRIV only; the director sets DGW and ISR (`*OR_X'01800000'`) before
     * writing the OTHER locations, which keep the three-bit gate. */
    bool ssr_priv_only = (IMG_LINE(n) <= 16u) &&
                         (sys->cpu->PSR & (PSR_PRIV_MASK << PSR_PRIV_SHIFT)) != 0u;
    if (!ssr_priv_only && !img_access_permitted(sys)) {
        fprintf(stderr, "[CPU] image store write to line %u without PRIV (PSR bit "
                "13) and ISR (SSR 8) and DGW (SSR 7) -- 9.1 requires all three, and "
                "3.4 makes a wrong privilege a program error\n", IMG_LINE(n));
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, sys->cpu->PC);
        return false;
    }
    switch (IMG_LINE(n)) {
        case 1: sys->cpu->PSR  = val; return true;
        case 3: return cpu_set_ssr(sys, val);
        case 5: sys->cpu->IT   = val; return true;
        case 6: sys->cpu->IC   = val; return true;
        default: return false;
    }
}

/* `(DR+(LNB+N))` and its XNB/CTB/PC cousins: DR's address field modified by the VALUE of the named variable, as `(DR+B)`
 * modifies it by B (the supervisor's `LD LINKDR; LSS (DR+SCELL+4)` reads SCELL_LINK at pointer + 0x20).  The item is as
 * wide as DR says. */
static uint32_t cpu_dr_plus_var(system_t *sys, uint32_t var_addr)
{
    uint32_t v = mem_read32_acr(sys, var_addr, cpu_get_acr(sys));
    uint8_t sz = desc_size_of(sys->cpu->DR);
    sys->cpu->insn_item = (sz == 3u) ? 1u : (sz == 4u) ? 2u : 4u;
    /* A vector of 1-bit items, as in cpu_indirect_desc: the value is a bit number (IOCP's `LSS (DR+EP)`). */
    if (sz == 0u && (sys->cpu->DR >> 30) == 0u && (sys->cpu->DR & 0x00FFFFFFu) != 0u && !(sys->cpu->DR & DESC_USC_BIT)) {
        if (!cpu_modifier_in_bound(sys, sys->cpu->DR, v, "(DR+var)")) sys->cpu->bound_fault = true;
        sys->cpu->insn_item = (uint8_t)(ITEM_BIT + (v & 7u));
        v >>= 3;
    }
    /* Scaled by the item size, as `(DR+TOS)` below is (PSD 2.5.1 6.2).  Byte vectors, which every earlier witness used, are unaffected;
     * stboot1s's `LSS.D CFGTX` indexes a table of WORDS (CFGTX = DCUPORT*2+3) and needs the scaling to find its entry. */
    const unsigned shift = (sys->cpu->DR & DESC_USC_BIT) || sz < 4u || sz > 7u ? 0u : (unsigned)sz - 3u;
    return sys->cpu->DR_HI + (v << shift);
}


/* `(DR+TOS)`: DR's address field modified by the item on top of the stack, scaled by the item size unless the
 * descriptor says unscaled (PSD 2.5.1 6.2).  The maths library's ISQRT indexes a constant table so (`RMYD (DR+TOS)`);
 * this used to add DR's type word to the stack ADDRESS. */
static uint32_t cpu_dr_plus_tos(system_t *sys)
{
    const uint32_t v = mem_read32_acr(sys, sys->cpu->TOS, cpu_get_acr(sys));
    const uint8_t sz = desc_size_of(sys->cpu->DR);
    sys->cpu->insn_item = (sz == 3u) ? 1u : (sz == 4u) ? 2u : 4u;
    const unsigned shift = (sys->cpu->DR & DESC_USC_BIT) || sz < 4u || sz > 7u ? 0u : (unsigned)sz - 3u;
    return sys->cpu->DR_HI + (v << shift);
}



static addr_form_t cpu_decode_operand_short(system_t *sys, uint32_t insn,
                                            uint32_t *out_addr)
{
    uint32_t n = (insn >> 16) & 0x7Fu;        /* operand bits 2-8 = word 22-16 */
    switch ((uint8_t)((insn >> 23) & 0x3u)) {
        case 0: *out_addr = n; return ADDR_LITERAL;
        /* `.L n` names the CONTENTS of the item at LNB+n, not the address.  The
         * address is still put in insn_addr so a handler can read it; what tells
         * the handler to read rather than to name is the returned FORM. */
        case 1: *out_addr = sys->cpu->LNB + (n << 2); return ADDR_LN;
        /* `.IL n`: "INDIRECT access to the final operand via a descriptor stored at
         * LNB + n" (PSD 2.5.1 6.3.2 / SFL.md 5.1).  The descriptor is RESOLVED here,
         * through the same helper the k"=2/k'=2 row of the fig-6 matrix uses, so
         * `.IL n` and `(LNB+n)`-indirect cannot drift apart: both go through
         * cpu_desc_from_store_or_dr(), including its D-bit substitution of DR's own
         * address for the descriptor already in hand.
         *
         * The returned FORM is what tells a handler to read rather than to name; the
         * address is the item the descriptor points at, which is what
         * insn_operand_addr() hands back. */
        case 2: *out_addr = cpu_indirect_item(sys, sys->cpu->LNB + (n << 2), false);
                return ADDR_ILN;
        default: *out_addr = n; return ADDR_UNASSIGNED;   /* k = 3: not short */
    }
}

/* The address a descriptor-resolved form reaches, WITH ITS MODIFIER APPLIED.
 *
 * PSD 2.5.1 8.1, on the Unscaled bit (bit 6 of the descriptor's low word):
 *
 *     "If clear, a modifier added to the address is **scaled** by the size field --
 *     1, 2, 3, 4 places up for 16, 32, 64, 128 bits, and 3 places down for 1
 *     bit.  For a 1-bit item the low 3 bits of the shifted-down modifier give the
 *     **bit number** (0 = most significant) within the addressed byte.  If the
 *     modifier is unscaled the bit number is undefined."
 *
 * So EVERY form that adds a modifier to a descriptor's address -- the `k' = 3`
 * column of the fig-6 matrix, `((LNB+n))+B` and its five siblings, and `mn.D N`
 * ("desc. in DR modified") -- must scale it by the DESCRIPTOR'S OWN size field, and
 * must not when USC is set.  §2.2 adds that USC "is ignored" for type 1.
 *
 * The scale table is `modd_scaled()`'s -- the same one MODD (8.8) uses.  The
 * `mn.D N` decode path (k"=0, k'=1) applies it directly: the descriptor is DR
 * itself, so its size field is `desc_size_of(DR)` and the modifier is N.  The
 * `+B` rows and the store-indirect forms apply it to a descriptor fetched from
 * store, where `cpu_desc_from_store_or_dr()` reads the descriptor and
 * `desc_size_of()` extracts its size.  `DESC_SIZE_BITS`, a duplicate of the
 * table in BITS, used to sit at the top of this file with no caller and has
 * been removed.
 *
 * Every one of those rows previously added the modifier RAW, so a 32-bit item with a
 * modifier of 1 reached the NEXT WORDALIGNED PLACE rather than the next BYTE -- silent
 * in the same way as everything else in this class: a plausible wrong address and no
 * fault.
 *
 * The Bound check that goes with the modifier -- 8.1's BCI paragraph, "any modifier
 * added to the address is checked (before scaling) to be less than the Bound field" --
 * is STILL not enforced, and is deliberately not added here: it introduces a new way
 * for a legal access to fault, which is a different risk from computing a wrong
 * address.  It is what `op_val` is also blocked on, and ORDER-CODE.md records the
 * deferral with its arithmetic. */

static uint32_t cpu_dr_plus_tos(system_t *sys);
addr_form_t cpu_decode_operand(system_t *sys, uint32_t insn,
                                 uint8_t kprime, uint8_t kdouble,
                                 uint32_t *out_addr)
{
    sys->cpu->insn_item = 0;
    /* TERTIARY HAS NO FORM.  Its condition mask sits in bits 21-24, which is exactly
     * where k/k'/k" live, so decoding a jump's k' and k" reads the mask.  That has
     * been harmless only because nothing acted on the result -- the moment a form
     * gains a meaning, every jump in the machine takes that path with a garbage k'.
     * A jump takes its destination from the 18-bit N (PSD 6.3.2 note vi) and never
     * from insn_addr, so refusing to decode costs nothing observable and removes the
     * whole hazard.
     *
     * SECONDARY IS DELIBERATELY LEFT ALONE.  Fig 12 also has no k'/k", so its decode
     * is equally meaningless -- but `op_std` 58 and `op_tdec` 54 take their operand
     * address from it and have passing witnesses.  Gating that would change them,
     * and what a secondary operand address *should* be is not stated in fig 12, so
     * this stays an explicit accident rather than becoming a silent behaviour change.
     * See ORDER-CODE.md. */
    if (sys->cpu->insn_type == INSN_TYPE_TERTIARY) {
        *out_addr = 0u;
        return ADDR_UNASSIGNED;
    }
    uint32_t n;
    bool is32 = kdouble < K2_16BIT_MIN;
    if (is32)
        n = INSN_N(insn);
    else
        n = (insn >> 16) & 0x7Fu;

    /* fig 5's k-DECODE, for a SHORT (16-bit) PRIMARY.  k = 3 means "further decode
     * into k' and k"", so k' and k" EXIST ONLY WHEN k = 3, and a word with k < 3 is the
     * short form: k = 0 is a literal, k = 1 is `.L n` (the operand is the CONTENTS of
     * the item at LNB+n) and k = 2 is `.IL n` (indirect, via a descriptor at LNB+n).
     *
     * The oracle packs these exactly here -- imp8004.imp:1793-1794 puts K's high half
     * in the leading byte (word bit 24) and its low half at `(K&1)<<7` of the second
     * byte (word bit 23), with `N&127` at word bits 22-16 -- and `op_lln` is the
     * instruction that needs it: imp8004.imp:2371 plants `PSF1(LLN,1,0)`, k = 1, and
     * the handler was reading bits 0-13 and 14-29 of a 7-bit displacement.
     *
     * `n` used to be read from bits 6-0 of the WORD, which for a short instruction is
     * the next instruction rather than the operand field (word bits 22-16). */
    if (sys->cpu->insn_type == INSN_TYPE_PRIMARY && INSN_K(insn) != K_FURTHER)
        return cpu_decode_operand_short(sys, insn, out_addr);

    switch (kdouble) {
        case 0:
            switch (kprime) {
                case 0: *out_addr = (int32_t)n; return ADDR_LITERAL;
                /* k" = 0, k' = 1 is `mn.D N`, which fig 7 heads "Desc. in DR
                 * modified" -- the descriptor IN DR has ITS ADDRESS FIELD modified
                 * by N.  The address field is DR_HI: op_ld puts it there
                 * (`DR = mem[phys]; DR_HI = mem[phys + 4]`), fig 37 draws the byte
                 * address in the second, higher word, and the whole
                 * cpu_desc_from_store_or_dr() fix rests on that.
                 *
                 * This used DR -- the LOW word, Type / Size / Signed / USC / BCI /
                 * Bound -- as an address, the mirror image of the bug in the
                 * indirect forms, which read the type word where the address word
                 * belonged.  A Store to `(DR N)` went to low store at DR + N. */
                /* `mn.D N` -- fig 7 heads the k"=0/k'=1 column "Desc. in DR
                 * MODIFIED", so N is a MODIFIER added to the descriptor's address
                 * field, and 8.1's USC rule scales it by DR's own size field.
                 * Unambiguous here in a way the `+B` rows are not: the descriptor is
                 * DR itself and the modifier is N.  The scaling uses modd_scaled()
                 * (the same table MODD uses) directly -- there is no separate
                 * cpu_desc_addr_scaled() helper; the decode path applies the scaling
                 * inline because DR is the descriptor and N is the modifier. */
                case 1: {
                    uint32_t dr_lo = sys->cpu->DR;
                    /* `mn.D N` adds the literal N as a modifier, so 8.1's bound
                     * check applies here too (BCI clear, type 0/2). */
                    if (!cpu_modifier_in_bound(sys, dr_lo, n, "(DR+N)")) sys->cpu->bound_fault = true;
                    *out_addr = (dr_lo & DESC_USC_BIT)
                              ? (sys->cpu->DR_HI + n)
                              : (sys->cpu->DR_HI + modd_scaled((int32_t)n, desc_size_of(dr_lo)));
                    /* The item is as wide as DR says: a byte descriptor (size 3) names a BYTE, a size-4 one a
                     * halfword.  The indirect forms already set this; without it `LB (DR+1)` read a whole word
                     * (CHOPSUPE's G_DEVTYPE came out as 0x0B00000B). */
                    { uint8_t sz = desc_size_of(dr_lo);
                      sys->cpu->insn_item = (sz == 3u) ? 1u : (sz == 4u) ? 2u : 4u;
                      /* A STRING descriptor (type 1) of one or two bytes, as `LDTB X'58000002'; LDA field` builds for a
                       * halfword record field, names an item as long as its bound: `LB (DR+6)` on it reads the two bytes
                       * as one right-justified number (the supervisor's STORE(i)_FLINK), not the byte at +6. */
                      if ((dr_lo >> 30) == 1u) {
                          uint32_t bd = dr_lo & 0x00FFFFFFu;
                          if (bd == 1u) sys->cpu->insn_item = 1u; else if (bd == 2u) sys->cpu->insn_item = 2u;
                          else if (bd == 4u) sys->cpu->insn_item = ITEM_STR4;
                      } }
                    return ADDR_DR;
                }
                /* STILL WRONG, and left visible rather than quietly patched: fig 7
                 * gives k" = 0, k' = 2 as `*mn.G N` = "IS location N" and k' = 3 as
                 * `*mn.GB N` = "IS location B", both "classed as direct address
                 * form" -- so an IS operand names an IMAGE STORE LOCATION.  This
                 * reads the word at DR+N, which is neither an image store location
                 * nor a direct address.  The reader and writer above now implement
                 * the real thing (PSD 3.3.3 / 3.4 / 3.5.1); wiring them into the
                 * decode needs a decision recorded in ORDER-CODE.md, because a
                 * decode returns an ADDRESS and an image store location is not one.
                 * See "the image store needs a new operand delivery" there. */
                case 2:
                    if (sys->cpu->insn_type == INSN_TYPE_PRIMARY) {
                        sys->cpu->is_operand_loc   = n;
                        sys->cpu->is_operand_valid = true;
                        *out_addr = CPU_VA_INVALID;
                        return ADDR_IS;
                    }
                    *out_addr = mem_read32_acr(sys, sys->cpu->DR + n, cpu_get_acr(sys)); return ADDR_IS;
                /* k" = 0, k' = 3 is `*mn.GB N` = "IS location B" (fig 7 sheet 1.9),
                 * and 1.11 (p21 sheet 1.16) names the pair "I.S. location N" and
                 * "I.S. location B" as the IMAGE STORE formats, adding that the B
                 * form "allows addressing up to 2^32 - 1, since the contents of the B
                 * register are used".
                 *
                 * It was thought to be the ONLY form that reaches the register
                 * file, because 3.3.3 was read as putting a block-0 CPU register
                 * at bits 24-31 -- SSR at 0x03000003, above 2^18 and so out of the
                 * N form's reach.  3.3.3 numbers its bits from the MSB, so the line
                 * number is C bits 0-7 and SSR is 0x00000003, well inside 2^18-1.
                 * Both forms reach the register file: `k' = 2` is what EMAS uses
                 * for it (`*LSS_(1)`, `*ST_(3)`), `k' = 3` for the OCP block
                 * (`*ST_(0+%B)`, 235 sites).
                 *
                 * PRIMARY ONLY: for a SECONDARY word bits 20-18 and 22-21 are n's low
                 * three bits and its bits 6-5 (fig 12), so this case is reachable
                 * there by accident and `op_std` 58 depends on that address.
                 *
                 * The ADDRESS is latched rather than returned, because a decode
                 * returns an address and a hardware register number is not one.  The
                 * handler resolves it.  *out_addr is CPU_VA_INVALID -- unreachable --
                 * so anything that ignores the latch fails instead of touching cell 0. */
                case 3:
                    if (sys->cpu->insn_type == INSN_TYPE_PRIMARY) {
                        sys->cpu->is_operand_loc   = sys->cpu->B;
                        sys->cpu->is_operand_valid = true;
                        *out_addr = CPU_VA_INVALID;
                        return ADDR_ISB;
                    }
                    *out_addr = mem_read32_acr(sys, sys->cpu->DR + n, cpu_get_acr(sys)) + n; return ADDR_ISB;
            }
            break;
        case 2:
            switch (kprime) {
                case 0: *out_addr = sys->cpu->LNB + (n << 2); return ADDR_LNB;
                case 1: *out_addr = cpu_dr_plus_var(sys, sys->cpu->LNB + (n << 2)); return ADDR_DR_LNB;
                case 2: *out_addr = cpu_indirect_item(sys, sys->cpu->LNB + (n << 2), false); return ADDR_LNB_INDIRECT;
                case 3: *out_addr = cpu_indirect_item(sys, sys->cpu->LNB + (n << 2), true); return ADDR_LNB_INDIRECT_B;
            }
            break;
        case 3:
            switch (kprime) {
                case 0: *out_addr = sys->cpu->XNB + (n << 2); return ADDR_XNB;
                case 1: *out_addr = cpu_dr_plus_var(sys, sys->cpu->XNB + (n << 2)); return ADDR_DR_XNB;
                case 2: *out_addr = cpu_indirect_item(sys, sys->cpu->XNB + (n << 2), false); return ADDR_XNB_INDIRECT;
                case 3: *out_addr = cpu_indirect_item(sys, sys->cpu->XNB + (n << 2), true); return ADDR_XNB_INDIRECT_B;
            }
            break;
        case 4:
            /* k" = 4 is `P N` = `PC + N`, and N is a SIGNED HALF-WORD count, not a
             * byte count (SFL.md 9.3: "PC + N: N is in the same unit as the contents
             * of PC, i.e. halfwords, and signed"; §6.3.2's `P N` note says the same
             * and forbids segment overflow).  Reading N as bytes put every (PC+N)
             * operand at the wrong item -- but only for a label too far from the
             * instruction to be encoded as an absolute `(LNB+N)` word, which is why
             * every program under 256 KB was addressed correctly and the difference
             * only showed on a multi-megabyte image: `LB.L CELL` three half-words
             * ahead read from PC+3 instead of PC+6 and loaded the instruction word.
             *
             * N is also 18 bits, so `(int16_t)n` dropped bits 17-16 of a backward
             * displacement and turned the far end of the +-128 KB reach into a
             * forward jump.  jump_rel_bytes() already reads N this way for the J and
             * JCC forms; this is the same conversion for the address forms.  The
             * `+B` rows add B to the resolved item afterwards, as their `((PC+N)+B)`
             * definition says, so B is still added raw. */
            {
                int32_t pn = (int32_t)(n & 0x3FFFFu);
                if (pn & 0x20000) pn -= 0x40000;
                uint32_t pc_rel = (uint32_t)((int32_t)sys->cpu->PC + 2 * pn);
                switch (kprime) {
                    case 0: *out_addr = pc_rel; return ADDR_PC;
                    case 1: *out_addr = cpu_dr_plus_var(sys, pc_rel); return ADDR_DR_PC;
                    case 2: *out_addr = cpu_indirect_item(sys, pc_rel, false); return ADDR_PC_INDIRECT;
                    case 3: *out_addr = cpu_indirect_item(sys, pc_rel, true); return ADDR_PC_INDIRECT_B;
                }
            }
            break;
        case 5:
            switch (kprime) {
                case 0: *out_addr = sys->cpu->CTB + (n << 2); return ADDR_CTB;
                case 1: *out_addr = cpu_dr_plus_var(sys, sys->cpu->CTB + (n << 2)); return ADDR_DR_CTB;
                case 2: *out_addr = cpu_indirect_item(sys, sys->cpu->CTB + (n << 2), false); return ADDR_CTB_INDIRECT;
                case 3: *out_addr = cpu_indirect_item(sys, sys->cpu->CTB + (n << 2), true); return ADDR_CTB_INDIRECT_B;
            }
            break;
        case 6:
            switch (kprime) {
                case 0: *out_addr = sys->cpu->TOS; return ADDR_TOS;
                case 1: *out_addr = cpu_dr_plus_tos(sys); return ADDR_DR_TOS;
                case 2: *out_addr = cpu_indirect_item(sys, sys->cpu->TOS, false); return ADDR_TOS_INDIRECT;
                case 3: *out_addr = cpu_indirect_item(sys, sys->cpu->TOS, true); return ADDR_TOS_INDIRECT_B;
            }
            break;
        case 7:
            switch (kprime) {
                case 0: *out_addr = sys->cpu->B; return ADDR_B;
                case 1: {   /* (DR+B): the item is as wide as DR says, as for the other DR forms */
                    *out_addr = sys->cpu->DR_HI + sys->cpu->B;
                    { uint32_t bnd = sys->cpu->DR & 0x00FFFFFFu;
                      if ((sys->cpu->DR >> 30) == 1u && bnd == 2u) sys->cpu->insn_item = 2u;   /* a 2-byte string (X'58000002'): right-justified halfword */
                      else if ((sys->cpu->DR >> 30) == 1u && bnd == 4u) sys->cpu->insn_item = ITEM_STR4;
                      else { uint8_t sz = desc_size_of(sys->cpu->DR);
                             sys->cpu->insn_item = (sz == 3u) ? 1u : (sz == 4u) ? 2u : 4u; } }
                    return ADDR_DR_B;
                }
                case 2: *out_addr = cpu_indirect_dr(sys, false); return ADDR_B_INDIRECT;
                case 3:
                    /* `(0+%B)`: fig 7's B row (k" = 7) in the `+B` column, with
                     * the base 0 -- no descriptor and no register, so what B
                     * holds IS the address of the location.  It is a STORE
                     * address, and the same bits serve as an image-store code
                     * where the guest means a hardware register.
                     *
                     * The witness is CHOPSUPE's page-table fill
                     * (chop22bs.imp:1659, 1678): `J=X'81000000'+PT REALAD`,
                     * `INTEGER(J+I)=...`, then `*LSS_(0+%B); *ST_(0+%B)` moves
                     * the filled entry.  J is an ordinary virtual address in
                     * segment 0x2040 -- the array the same routine writes with
                     * `INTEGER(X'81000000'-16+J+4*I)=...` -- so the store must
                     * reach store, and B = 0x810000CC (the first such site the
                     * boot reaches) is entry 0x33 of that table.  The DCU init
                     * (`*LB_J`, J = X'20000010'!K<<22) is a real bus address
                     * for the same reason.
                     *
                     * So this form is the k" = 7 row's plain B address: no
                     * latch and no image-store space.  The `*LB_X'6016'` sites
                     * that looked like image-store codes are real addresses in
                     * the 0x6000 register block, which is what CHOPSUPE's own
                     * `&SPSTBA EQU X'6003'` says they are.
                     *
                     * PRIMARY ONLY, for the same reason as the k" = 0 cases: a
                     * secondary's bits 20-18 and 22-21 are n's low bits, not
                     * k'/k", and op_std 58 depends on that address. */
                    /* The same bits are `(DR)+B`, which imp8004 emits for every array element and
                     * for BYTEINTEGER/INTEGER(address) (imp8004.imp POP(5)/TOP(3): AREA=7).  The
                     * sites that are reached all load a descriptor first, and the descriptor decides
                     * the item: `FPCCONF(J)=x` has DR=X'29000008' at the array (B scaled, a word),
                     * OPMESS2's `BYTEINTEGER(ADDR(P_P1)+I)=` has DR=(0, X'1B000000') (USC, a byte
                     * store at address B), the page-table fill has DR=(0, X'2B000000') (USC, a word
                     * at address B).  Only a DR that holds no descriptor at all (all zero: reset
                     * state, nothing loaded) leaves B as a plain word address, which is what the
                     * `(0+%B)` spelling means. */
                    if (sys->cpu->insn_type == INSN_TYPE_PRIMARY &&
                        ((sys->cpu->DR == 0u && sys->cpu->DR_HI == 0u) ||
                         (sys->cpu->B >= 0x40000000u && sys->cpu->B < 0x80000000u))) {
                        *out_addr = sys->cpu->B;
                        return ADDR_B_ITEM;
                    }
                    *out_addr = cpu_indirect_dr(sys, true);
                    return ADDR_B_INDIRECT_B;
            }
            break;
        case 1:
            return ADDR_UNASSIGNED;
        default:
            return ADDR_UNASSIGNED;
    }
    return ADDR_UNASSIGNED;
}

/* ============================================================================
 *  SHARED OPCODES — two-stage decode
 * ============================================================================
 * Two function codes carry more than one instruction, and the card is
 * explicit about both:
 *
 *   by ring    p.3 lists "DIAG Diagnose (privileged) 18" and "PRCL ... 18"
 *              in different groups; DIAG is the ring-0 form, PRCL the rest.
 *   by format  p.4 lists "FIX Fix (OV set 0) B8" and p.3 lists
 *              "MV Move B8" in the secondary-function list.  Primary vs
 *              secondary is the k field, so B8 resolves on INSN_K().
 *
 * There is no third mechanism.  SFL.md claims 0x5A is shared (STO/STB) and
 * that 0xB0, 0xB4 and 0xBC are shared, but those all fall out once the
 * decimal block is read off the card correctly: the card has DSB D2, DRSB
 * D4, DMY DA, DMYD DC and DAD D0, so 0xB0 is MVL alone, 0xB4 is CHOV alone,
 * 0xBC is RRDV alone, and there is no STO at all - "ST Store 48" stores the
 * accumulator and "STB Store (OV set 0) 5A" is a different instruction.
 *
 * Flat 1:1 dispatch cannot express the two cases that remain, so those matrix
 * slots hold no terminal handler: cpu_step consults this table first and only
 * falls through to the flat matrix for unambiguous opcodes.
 */
typedef enum {
    SUBOP_BY_RING = 0   /* index 0 -> the ACR 0 form, index 1 -> the rest */
} shared_field_t;

typedef struct {
    uint8_t       opcode;
    shared_field_t field;
    uint8_t       count;
    const char   *names[2];
    void        (*handler[2])(system_t *, uint8_t, uint32_t);
} shared_opcode_t;

static const shared_opcode_t g_shared_opcodes[] = {
    { OP_PRCL, SUBOP_BY_RING, 2, { "PRCL", "DIAG" }, { op_prcl, op_diag } },
};

/* Opcode -> entry in g_shared_opcodes, so the common case is one indexed
 * load rather than a scan. */
static const shared_opcode_t *g_shared_by_opcode[256];

/* Emulator instructions that are not SFL functions, keyed by the exact
 * leading byte.  OP_* in vme.h marks these with [EXT]; they must be listed
 * here as well or they will never be reached, because cpu_step masks bit 0
 * off before it indexes the card tables. */
static void (*g_opcode_extensions[256])(system_t *, uint8_t, uint32_t);
static const char *g_opcode_extension_names[256];

/* Instruction type per function code.  Order Code 1.5: the type is recognised
 * from the function bit decode, so this is a property of the code and is
 * filled in from the same list that populates the matrices below, not
 * derived from k.  Index is the printed card value (always even). */
static insn_type_t g_insn_type[256];

static uint8_t shared_subop_index(system_t *sys, const shared_opcode_t *sh,
                                  uint32_t insn) {
    (void)insn;
    return (sh->field == SUBOP_BY_RING && cpu_get_acr(sys) == ACR_RING_KERNEL) ? 1 : 0;
}


void cpu_build_opcode_matrix(system_t *sys) {
    (void)sys;
    if (g_matrix_built) return;

    for (size_t i = 0; i < sizeof(g_shared_opcodes) / sizeof(g_shared_opcodes[0]); i++) {
        g_shared_by_opcode[g_shared_opcodes[i].opcode] = &g_shared_opcodes[i];
    }

    g_opcode_extensions[OP_ADD]   = op_add;         g_opcode_extension_names[OP_ADD]   = "ADD";
    g_opcode_extensions[OP_NOP]   = op_nop;         g_opcode_extension_names[OP_NOP]   = "NOP";
    g_opcode_extensions[OP_PURGE] = op_purge_tlb;   g_opcode_extension_names[OP_PURGE] = "PURGE";
    g_opcode_extensions[OP_SCMP]  = op_scmp;        g_opcode_extension_names[OP_SCMP]  = "SCMP";
    g_opcode_extensions[OP_SUB]   = op_sub;         g_opcode_extension_names[OP_SUB]   = "SUB";
    g_opcode_extensions[OP_SIO]   = op_sio;         g_opcode_extension_names[OP_SIO]   = "SIO";
    g_opcode_extensions[OP_INC]   = op_inc;         g_opcode_extension_names[OP_INC]   = "INC";
    g_opcode_extensions[OP_SVC]   = op_svc;         g_opcode_extension_names[OP_SVC]   = "SVC";
    g_opcode_extensions[OP_LSL]   = op_lsl;         g_opcode_extension_names[OP_LSL]   = "LSL";
    g_opcode_extensions[OP_LDD]   = op_ldd;         g_opcode_extension_names[OP_LDD]   = "LDD";
    g_opcode_extensions[OP_LST]   = op_lst;         g_opcode_extension_names[OP_LST]   = "LST";
    g_opcode_extensions[OP_LCTB]  = op_lctb;        g_opcode_extension_names[OP_LCTB]  = "LCTB";
    g_opcode_extensions[OP_IRET]  = op_iret;        g_opcode_extension_names[OP_IRET]  = "IRET";
    g_opcode_extensions[OP_HALT]  = op_halt;        g_opcode_extension_names[OP_HALT]  = "HALT";

    
    g_opcode_matrix_primary[OP_L]     = op_load;
    g_opcode_matrix_primary[OP_LSS]   = op_lss;
    g_opcode_matrix_primary[OP_LSD]   = op_lsd;
    g_opcode_matrix_primary[OP_LSQ]   = op_lsq;
    g_opcode_matrix_primary[OP_LUH]   = op_luh;
    g_opcode_matrix_primary[OP_CYD]   = op_cyd;
    g_opcode_matrix_primary[OP_RRTC]  = op_rrtc;
    g_opcode_matrix_primary[OP_SL]    = op_sl;
    g_opcode_matrix_primary[OP_SLB]   = op_slb;
    g_opcode_matrix_primary[OP_SLD]   = op_sld;
    g_opcode_matrix_primary[OP_SLSS]  = op_slss;
    g_opcode_matrix_primary[OP_SLSD]  = op_slsd;
    g_opcode_matrix_primary[OP_SLSQ]  = op_slsq;
    g_opcode_matrix_primary[OP_LD]    = op_ld;
    g_opcode_matrix_primary[OP_LDRL]  = op_ldrl;
    g_opcode_matrix_primary[OP_LDA]   = op_lda;
    g_opcode_matrix_primary[OP_LDTB]  = op_ldtb;
    g_opcode_matrix_primary[OP_LDB]   = op_ldb;
    g_opcode_matrix_primary[OP_STD]   = op_std;
    g_opcode_matrix_primary[OP_STB]   = op_stb;
    g_opcode_matrix_primary[OP_STCT]  = op_stct;
    g_opcode_matrix_primary[OP_STLN]  = op_stln;
    g_opcode_matrix_primary[OP_STSF]  = op_stsf;
    g_opcode_matrix_primary[OP_STXN]  = op_stxn;
    /* PRCL is NOT registered here, and must not be.  Card code 0x18 is TWO
     * instructions: SFL.md 125 says "0x18 is PRCL from a user ring and DIAG at
     * ring 0 ... DIAG is presumably a system-level instruction", and the
     * SUBOP_BY_RING table above already says exactly that --
     *
     *     { OP_PRCL, SUBOP_BY_RING, 2, { "PRCL", "DIAG" }, { op_prcl, op_diag } }
     *
     * A single INSN_TYPE cannot express a ring-dependent function, so this
     * opcode is resolved by ring and by nothing else.  Registering it in the
     * plain primary matrix as well would make g_opcode_matrix_primary[0x18]
     * non-null, the type-derivation loop would type it PRIMARY, and the ring
     * discrimination would be lost -- so that a kernel-ring DIAG would start
     * executing the pre-call.
     *
     * The consequence, which cost some time to see: at ring 0, which is where
     * cpu_init leaves the machine and where every test in this tree runs, the
     * word a calling sequence plants before a CALL is DIAG and does nothing. PRCL is
     * a USER-ring instruction and only executes as one.
     */
    g_opcode_matrix_primary[OP_STUH]  = op_stuh;
    g_opcode_matrix_primary[OP_ST]    = op_st;
    g_opcode_matrix_primary[OP_INCA]  = op_inca;
    g_opcode_matrix_primary[OP_VAL]   = op_val;
    g_opcode_matrix_primary[OP_SIG]   = op_sig;
    g_opcode_matrix_primary[OP_LB]    = op_lb;
    g_opcode_matrix_primary[OP_ADB]   = op_adb;
    g_opcode_matrix_primary[OP_SBB]   = op_sbb;
    g_opcode_matrix_primary[OP_MYB]   = op_myb;
    g_opcode_matrix_primary[OP_CPB]   = op_cpb;
    g_opcode_matrix_primary[OP_CPIB]  = op_cpi_b;
    g_opcode_matrix_primary[OP_VMY]   = op_vmy;
    g_opcode_matrix_primary[OP_LLN]   = op_lln;
    g_opcode_matrix_primary[OP_RALN]  = op_raln;
    g_opcode_matrix_primary[OP_ASF]   = op_asf;
    g_opcode_matrix_primary[OP_LXN]   = op_lxn;
    g_opcode_matrix_primary[OP_MPSR]  = op_mpsr;
    g_opcode_matrix_primary[OP_CPSR]  = op_cpsr;
    g_opcode_matrix_primary[OP_ACT]   = op_act;
    g_opcode_matrix_primary[OP_IDLE]  = op_idle;
    g_opcode_matrix_primary[OP_OUT]   = op_out;
    g_opcode_matrix_primary[OP_LCT]   = op_lct;
    g_opcode_matrix_primary[OP_TEST]  = op_test;
    g_opcode_matrix_primary[OP_CLR]   = op_clr;
    g_opcode_matrix_primary[OP_SET]   = op_set;
    g_opcode_matrix_primary[OP_ESEX]  = op_esex;
    g_opcode_matrix_primary[OP_CALL]  = op_call;
    g_opcode_matrix_primary[OP_EXIT]  = op_exit;
    g_opcode_matrix_primary[OP_J]     = op_j;
    g_opcode_matrix_primary[OP_DEBJ]  = op_debj;
    g_opcode_matrix_primary[OP_JLK]   = op_jlk;
    g_opcode_matrix_primary[OP_ICP]   = op_icp;
    g_opcode_matrix_primary[OP_ISH]   = op_ish;
    g_opcode_matrix_primary[OP_UAD]   = op_uad;
    g_opcode_matrix_primary[OP_USB]   = op_usb;
    g_opcode_matrix_primary[OP_URSB]  = op_ursb;
    g_opcode_matrix_primary[OP_UCP]   = op_ucp;
    g_opcode_matrix_primary[OP_USH]   = op_ush;
    g_opcode_matrix_primary[OP_ROT]   = op_rot;
    g_opcode_matrix_primary[OP_SHS]   = op_shs;
    g_opcode_matrix_primary[OP_SHZ]   = op_shz;
    g_opcode_matrix_primary[OP_AND]   = op_and;
    g_opcode_matrix_primary[OP_OR]    = op_or;
    g_opcode_matrix_primary[OP_NEQ]   = op_neq;
    g_opcode_matrix_primary[OP_IRSB]  = op_irsb;
    g_opcode_matrix_primary[OP_IMY]   = op_imy;
    g_opcode_matrix_primary[OP_IMYD]  = op_imyd;
    g_opcode_matrix_primary[OP_IDV]   = op_idv;
    g_opcode_matrix_primary[OP_IRDV]  = op_irdv;
    g_opcode_matrix_primary[OP_IMDV]  = op_imdv;
    g_opcode_matrix_primary[OP_IAD]   = op_iad;
    g_opcode_matrix_primary[OP_ISB]   = op_isb;
    g_opcode_matrix_primary[OP_RSB]   = op_rsb_op;
    g_opcode_matrix_primary[OP_DAD]   = op_dad;
    g_opcode_matrix_primary[OP_DSB]   = op_dsb;
    g_opcode_matrix_primary[OP_DRSB]  = op_drsb;
    g_opcode_matrix_primary[OP_DMY]   = op_dmy;
    g_opcode_matrix_primary[OP_DMYD]  = op_dmyd;
    g_opcode_matrix_primary[OP_DDV]   = op_ddv;
    g_opcode_matrix_primary[OP_DMDV]  = op_dmdv;
    g_opcode_matrix_primary[OP_DRDV]  = op_drdv;
    g_opcode_matrix_primary[OP_DCP]   = op_dcp;
    g_opcode_matrix_primary[OP_DSH]   = op_dsh;
    g_opcode_matrix_primary[OP_CBIN]  = op_cbin;
    g_opcode_matrix_primary[OP_CDEC]  = op_cdec;
    g_opcode_matrix_primary[OP_RAD]   = op_rad;
    g_opcode_matrix_primary[OP_RRSB]  = op_rrsb;
    g_opcode_matrix_primary[OP_RMY]   = op_rmy;
    g_opcode_matrix_primary[OP_RMYD]  = op_rmyd;
    g_opcode_matrix_primary[OP_RDV]   = op_rdv;
    g_opcode_matrix_primary[OP_RRDV]  = op_rrdv;
    g_opcode_matrix_primary[OP_RDVD]  = op_rdvd;
    g_opcode_matrix_primary[OP_RCP]   = op_rcp;
    g_opcode_matrix_primary[OP_RSC]   = op_rsc;
    g_opcode_matrix_primary[OP_FIX]   = op_fix;
    g_opcode_matrix_primary[OP_FLT]   = op_flt;
    g_opcode_matrix_primary[OP_MODD]  = op_modd;
    g_opcode_matrix_primary[OP_INCT]  = op_inct;
    g_opcode_matrix_primary[OP_TDEC]  = op_tdec;
    /* --- Secondary functions (Order Code Appendix 2, "STRING INSTRUCTIONS") ---
     * Sixteen, all of them character-string or character-bridge operations.
     * The card's p.5 list is right and Order Code Appendix 1 is not: Appendix 1
     * has EXPA 0x88 and COMA 0x98 (primary, per 11.1) and omits EXP 0x96 and
     * COM 0xB6 entirely, though the EMAS IMP compiler's order-code table lists
     * all four and the card's grid fills every slot of the 8x, 9x and B rows.
     * They are registered in the secondary matrix only, because that is the
     * type they are.  Registering them in the primary matrix as well would
     * make a primary instruction at the same code execute a store-to-store
     * one. */
    g_opcode_matrix_secondary[OP_TCH]   = op_tch;
    g_opcode_matrix_secondary[OP_ANDS]  = op_ands;
    g_opcode_matrix_secondary[OP_ORS]   = op_ors;
    g_opcode_matrix_secondary[OP_NEQS]  = op_neqs;
    g_opcode_matrix_secondary[OP_PK]    = op_pk;
    g_opcode_matrix_secondary[OP_INS]   = op_ins;
    g_opcode_matrix_secondary[OP_SUPK]  = op_supk;
    g_opcode_matrix_secondary[OP_EXP]   = op_exp;
    g_opcode_matrix_secondary[OP_COM]   = op_com;
    g_opcode_matrix_secondary[OP_SWEQ]  = op_sweq;
    g_opcode_matrix_secondary[OP_SWNE]  = op_swne;
    g_opcode_matrix_secondary[OP_CPS]   = op_cps_op;
    g_opcode_matrix_secondary[OP_TTR]   = op_ttr;
    g_opcode_matrix_secondary[OP_MVL]   = op_mvl;
    g_opcode_matrix_secondary[OP_MV]    = op_mv;
    g_opcode_matrix_secondary[OP_CHOV]  = op_chov;

    /* --- Tertiary functions (card p.6) ---
     * "The 2900 series tertiary functions are listed below: JAF JAT Jcc" -
     * three instructions, and the only three.  Their operands are a code
     * label and a mask, not an address. */
    g_opcode_matrix_tertiary[OP_JCC]    = op_jcc;
    g_opcode_matrix_tertiary[OP_JAT]    = op_jat;
    g_opcode_matrix_tertiary[OP_JAF]    = op_jaf;

    /* Order Code 11.1: COMA and EXPA convert between the 1900 series 6-bit
     * and the 2900 8-bit character forms.  "These instructions use the
     * primary format described in Chapter 1", so they are primary, not
     * secondary, even though the SFL card's secondary-function list names
     * them (abbreviated to COM and EXP). */
    g_opcode_matrix_primary[OP_COMA]    = op_coma;
    g_opcode_matrix_primary[OP_EXPA]    = op_expa;

    /* Derive the instruction type per function code from the registrations
     * above, so the type table can never drift from the matrices.  Order Code
     * 1.5 makes the type part of the function code, so a single table keyed by
     * code is the only representation the decoder needs. */
    for (int o = 0; o < 256; o++) {
        if (g_shared_by_opcode[o])                    g_insn_type[o] = INSN_TYPE_PRIMARY;
        else if (g_opcode_matrix_secondary[o])        g_insn_type[o] = INSN_TYPE_SECONDARY;
        else if (g_opcode_matrix_tertiary[o])         g_insn_type[o] = INSN_TYPE_TERTIARY;
        else if (g_opcode_matrix_primary[o])          g_insn_type[o] = INSN_TYPE_PRIMARY;
        else                                          g_insn_type[o] = INSN_TYPE_NONE;
    }

    g_matrix_built = 1;
    printf("[CPU] Opcode matrices built from ICL 2900 Order Code Issue 1 (7-bit function code, type from the code)\n");
}

void cpu_init(system_t *sys) {
    memset(sys->cpus, 0, sizeof sys->cpus); sys->cpu = &sys->cpus[0]; sys->cur_ocp = 0; sys->num_ocps = 1;
    sys->cpu->PC = 0;
    sys->cpu->SP = 0x00003000;
    sys->cpu->LNB = 0x00003000;
    sys->cpu->SF = 0x00003000;
    /* The running stack segment number.  Power-on runs on the supervisor's
     * system stack, CPU_SSN, which is EMAS's value 4 -- the same constant
     * SYSTEM_STACK_BASE is built from.  PSD 5.3.4's stack-switching interrupt
     * moves this to the IST entry's new SSN; nothing else does. */
    sys->cpu->SSN = CPU_SSN;
    /* ACS = 1, a 32-bit accumulator, and ACC_HI correspondingly clear.
     *
     * memset leaves PSR zero, and PSR's ACS field is bits 30-31 (Order Code
     * sheet 3.11, "Copy PSR": "Bits 30, 31  ACS"), so the machine came out of
     * reset with ACS = 0 -- which is the INVALID encoding (SFL.md 10.4: 0 is
     * invalid, 1 is 32 bits, 2 is 64, 3 is 128).  Nothing noticed while no
     * instruction read ACS; now that L's operand length IS ACS (Order Code 5.1)
     * and ST refuses to truncate, the first `L` of any program traps.
     *
     * 32 bits is the right power-on width: the field is not zero, and SFL.md
     * 10.4 records that the two bootstrap systems differ here -- "dboot runs
     * ACS = 1 with 32-bit arithmetic" -- so 1 is a value this architecture uses.
     */
    cpu_set_acs(sys, 1);
    sys->cpu->ACC_HI = 0;
    cpu_set_acr(sys, ACR_RING_KERNEL);
    /* Image store block 0 line 16 -- processor characteristics (PSD 2.5.1 sheet 27,
     * OCR'd from PSD_2_5_1.pdf p27):
     *
     *     Bits 0-7   Processor Functional Module Number (SCU1 or SCU2 systems)
     *     Bits 8-15  Infrastructure Type:  00 SMAC/SAC  01 SCU1  02 SCU2
     *     Bits 16-23 Architectural Mod Level
     *     Bits 24-31 Processor Type:  10 2950  20 2960  21 2956  30 2970
     *                                40 2980  41 2976  43 2982  28 (S2+)
     *                                31 (S3S)  32 (S3M)
     *
     * Zero is NOT a neutral answer here: it would read as processor type 0, which
     * is not in the sheet's list, with infrastructure 00 (SMAC/SAC) and module 0.
     * What this emulator implements is a 2950-class OCP with SMAC/SAC -- it has
     * SMAC, a SAC and a GPC, and EMAS's own OCP list starts X'2950'
     * (chop22bs.imp:139).  So the default is 0x10 in the processor-type field and
     * 00 in the infrastructure field, which is a claim the sheet supports.
     *
     * This matters because the field is a MACHINE SELECTOR, not decoration.
     * dboot22s.asm:200-241 branches on it twice within a few instructions of IPL --
     * bits 16-23 for "SCU based system?", bits 4-7 for "P4?" -- and sheet 28's note 3
     * marks eleven of the 0x60 registers "for use by SCU based systems", which is the
     * same choice seen from the other side.
     *
     * Overridable from devices.conf's [machine] section; see grope_load_config(). */
    /* The power-on processor type: sheet 27's list makes 0x41 a 2976 (a P4, type 4
     * variant 1), and the unit tests pin that.  The machine actually booted is chosen
     * by [machine] processor_type in the config, which grope_load_config() applies
     * after this (emas.conf selects a 2970, type 0x30), so this default only describes
     * a run with no config.  Do not try to fix a boot problem here: SMACPOS and the
     * P4 interleave rule both follow the configured type, not this value, and the
     * class-5 wall was in the SMAC decode (ORDER-CODE.md). */
    sys->ocp_characteristics = (0x41u << IMGLINE_PROCESSOR_SHIFT);
    memset(sys->vm_table, 0, sizeof(sys->vm_table));
    sys->current_vm_index = 0;
    /* Give every VM slot its pair of segment table base registers, pointing at
     * the tables mem_init() writes.  PSD 2.5.1 4.1.2: the tables are hardware
     * registers the process owns, holding a segment-number limit and a
     * double-word-aligned real table base. */
    for (int i = 0; i < MAX_VM_TABLE; i++)
        mem_stbr_init(sys, i, LST_ENTRY(i, 0));
    cpu_build_opcode_matrix(sys);
    cpu_init_privilege_matrix(sys);
    printf("[CPU] OCP initialized with SFL instruction set\n");
}

/* PSD 9.3 "Bootstrap" (PSD 2.5.1 sheets 137-138).
 *
 *     When the initial load button is pressed on the operator's console a
 *     transfer into store is initiated from the device nominated on the load
 *     device address switch ...
 *
 *         The transfer is into real addresses starting at 0 (all store
 *         addresses quoted below are real word addresses).
 *
 *     2  At the end of the transfer, the following sequence occurs, instead of
 *        the interrupt procedure described in section 5 (no IST is required).
 *        ... The image store locations in Block 0, lines 0-15 (section 3.5.1.),
 *        are loaded with the contents of real words 32-47, and LSTB and PSTB are
 *        loaded from implementation-defined locations in words 48-63 (the
 *        initial CPU status is thus completely defined).
 *
 *     3  Instruction execution commences at the instruction indicated by PC.
 *
 * This function is the post-transfer half -- the transfer itself belongs to the
 * loader in main.c.  It lives in cpu.c rather than there because it is a
 * statement about the machine's registers, and so `mmu_tlb_test` can drive it
 * directly instead of going through a disc image.
 *
 * WHY WORDS 32-47 LINE UP WITH LINES 0-15.  They are not an arbitrary run: they
 * are laid out by every real bootstrap in this corpus.  `stboot1s.asm` labels
 * real word 32 `*INITIAL REGISTER VALUES`, and the sixteen words under it are
 * LNB, PSR, PC, SSR, SF, IT, IC, CTB, XNB, B, DR0+DR1 (an LWORD), and A0-A3 --
 * exactly `cpu_image_store_read()`'s block 0 switch, in its order.  The 24-word
 * "visage" (X'FACEFACE') and the four-word hole sit between the module's first
 * words and this block, which is what puts it at 32.
 *
 * THE IMPLEMENTATION-DEFINED LOCATIONS.  PSD 3.2.3 makes "LSTB" and "PSTB" a
 * PAIR of image store locations each -- "it occupies two image store locations.
 * LSTB0 bits 0-13 segment number limit, LSTB1 bits 4-28 double word aligned
 * segment table base" -- so PSD 9.3's "LSTB and PSTB" is four words, and 48-51
 * is the obvious fit: `stboot1s.asm`'s words 48-51 are labelled LSTL, LSTB,
 * PSTL, PSTB, the limit/base half of each register in order.  They are decoded
 * by `mem_stbr_load_one()`, the same routine behind the image-store "Load PSTB"
 * command, so there is one decoder for the field layout and not two. */
/* Real words 32-47 -> the registers, image store block 0 lines 0-15 (also the format of a process state, Figure 4).  Used
 * on its own by a remote OCP start, which keeps the segment table registers it already has. */
static void cpu_load_registers_from_real_32(system_t *sys)
{
    uint32_t w[16];
    for (uint32_t i = 0; i < 16; i++)
        w[i] = mem_read32_phys(sys, (32u + i) * 4u);

    sys->cpu->LNB    = w[0];     /* line 0  SSN/LNB */
    sys->cpu->PSR    = w[1];     /* line 1  PSR - ACR, PRIV, OV, E, PM, CC, ACS */
    sys->cpu->PC     = w[2];     /* line 2  PC */
    sys->cpu->SSR    = cpu_ssr_keep_pi_for(sys, w[3]);     /* line 3  SSR */
    sys->cpu->SF     = w[4];     /* line 4  SSN/SF */
    sys->cpu->IT     = w[5];     /* line 5  IT */
    sys->cpu->IC     = w[6];     /* line 6  IC */
    sys->cpu->CTB    = w[7];     /* line 7  CTB */
    sys->cpu->XNB    = w[8];     /* line 8  XNB */
    sys->cpu->B      = w[9];     /* line 9  B */
    sys->cpu->DR     = w[10];    /* line 10 DR, the classification half (fig 15 m.s) */
    sys->cpu->DR_HI  = w[11];    /* line 11 DR, the byte-address half (fig 15 l.s) */
    /* Lines 12-15 are A0-A3, the four quarters of the 128-bit accumulator
     * REGISTER.  PSD 3.1.6 right-justifies ACC, so its low word is A3 and its
     * high word A2; A0/A1 are above any width this machine models and are not
     * represented.  (The transfer has already put them at lines 12-13, where
     * they read as zero -- see cpu_image_store_read().) */
    cpu_load_accumulator(sys, &w[12]);
}

void cpu_bootstrap_psd_93(system_t *sys)
{
    cpu_load_registers_from_real_32(sys);

    /* Implementation-defined table-register locations: words 48-49 are LSTB0
     * and LSTB1, words 50-51 are PSTB0 and PSTB1. */
    uint32_t lstb0 = mem_read32_phys(sys, 48u * 4u);
    uint32_t lstb1 = mem_read32_phys(sys, 49u * 4u);
    uint32_t pstb0 = mem_read32_phys(sys, 50u * 4u);
    uint32_t pstb1 = mem_read32_phys(sys, 51u * 4u);
    int vmid = (int)sys->current_vm_index;
    mem_stbr_load_one(sys, vmid, lstb0, lstb1, false);
    mem_stbr_load_one(sys, vmid, pstb0, pstb1, true);
    /* The kernel (ring 0) stack lives in segment 4 (SSN=4, 0x00100000) but the
     * IPL image leaves that segment absent, and CHOPSUPE does not install it
     * before the first trap.  Map it here so the trap path has a usable stack. */
    lst_install(sys, vmid, 4u, 0x00100000u, 2u, 0u, 0u, 0u);

    printf("[BOOT] PSD 9.3: image store lines 0-15 from real words 32-47; "
           "LSTB 0x%08X/0x%08X, PSTB 0x%08X/0x%08X; PC=0x%08X\n",
           lstb0, lstb1, pstb0, pstb1, sys->cpu->PC);
}

/* PSD 5.3.6 and FIGURE 4 (PSD 2.5.1 sheets 51 and 54): the hardware
 * process-state dump.
 *
 *     5.3.6 When the stack is switched then a new procedure is begun on a
 *     different stack and the present stack must be preserved for restart.
 *     This is achieved by dumping the registers in the bottom locations of
 *     segment (SSN+1) (format Fig. 4).  ... It is therefore a requirement that
 *     these locations be in core when a procedure is active.
 *
 * Figure 4's format, words 0-17 of segment (SSN+1):
 *
 *      0  SSN | LNB       8  XNB
 *      1  PSR             9  B
 *      2  PC             10  DR0
 *      3  SSR            11  DR1
 *      4  SSN | SF       12  A0
 *      5  IT             13  A1
 *      6  IC             14  A2
 *      7  CTB            15  A3
 *                        16  address of the erring instruction (program error
 *                            interrupt only; otherwise undefined)
 *                        17  implementation-dependent information
 *
 * WORDS 0-15 ARE THE SAME SIXTEEN VALUES, IN THE SAME ORDER, AS IMAGE STORE
 * BLOCK 0 LINES 0-15 (cpu_image_store_read).  The "hardware dump area" and the
 * register file are one list of registers -- which is exactly what lets PSD
 * 9.2's Activate say it is "the reverse of the stack-switching interrupt
 * process portrayed in Figure 4".
 *
 * WHAT THIS IS NOT: the interrupt path itself (5.3.4's Interrupt Steering
 * table, the forced-procedure-call form of 5.3.5, and the stack switch) is not
 * modelled -- cpu_push_trap_frame builds its own frame -- so nothing calls this
 * yet except Activate's counterpart and the tests.  It is written now because
 * Activate has to have the format defined to be implemented against, and
 * because a format with two definitions would drift.
 *
 * A location that will not translate is SKIPPED.  The dump runs inside an
 * interrupt, so taking a second fault from it is the one thing it must not do;
 * 5.3.6's "if the requirement is not met a System error interrupt is
 * attempted" belongs with the un-modelled interrupt path. */
void cpu_dump_process_state(system_t *sys, uint32_t erring_pc, bool have_erring)
{
    uint32_t words[16];
    words[0]  = sys->cpu->LNB;
    words[1]  = sys->cpu->PSR;
    words[2]  = sys->cpu->PC;
    words[3]  = sys->cpu->SSR;
    words[4]  = sys->cpu->SF;
    words[5]  = sys->cpu->IT;
    words[6]  = sys->cpu->IC;
    words[7]  = sys->cpu->CTB;
    words[8]  = sys->cpu->XNB;
    words[9]  = sys->cpu->B;
    words[10] = sys->cpu->DR;
    words[11] = sys->cpu->DR_HI;
    cpu_save_accumulator(sys, &words[12]);

    /* Segment (SSN+1) of the stack being dumped -- the RUNNING stack's number,
     * which is why this reads sys->cpu->SSN rather than the IPL constant. */
    const uint32_t base = (uint32_t)((sys->cpu->SSN + 1u) & 0x3FFF) << 18;
    /* The HARDWARE writes the dump, whatever ring was interrupted: at the outgoing ACR a user process (ACR 9) was
     * refused write access to its SSN+1 segment, nothing was saved, and it resumed from an older dump.  (This is the
     * access ring of the store only; the PSR value saved in word 1 is unaffected.) */
    const uint32_t acr = 0;
    for (uint32_t i = 0; i < 16; i++) {
        uint32_t ph = mmu_translate_quiet(sys, base + 4u * i, acr, MEM_ACCESS_WRITE);
        if (ph != ~0u) mem_write32_phys(sys, ph, words[i]);
    }
    if (have_erring) {
        uint32_t ph = mmu_translate_quiet(sys, base + 4u * 16u, acr, MEM_ACCESS_WRITE);
        if (ph != ~0u) mem_write32_phys(sys, ph, erring_pc);
    }
}

/* ============================================================================
 *  PSD 5.3.4-5.3.6 INTERRUPT STEERING
 * ============================================================================
 * PSD 2.5.1 5.3.4 (sheet 51) defines the interrupt as a hardware mechanism that
 * terminates the current state so it can be restarted "at the same point and
 * under the same conditions", and starts a new state whose environment comes
 * from an entry in the Interrupt Steering table.  Figure 3 (sheets 52-53) is the
 * algorithm, and it has two arms:
 *
 *   NON STACK SWITCHING (classes 8, 10, 12 -- System call, Extracodes,
 *   Instruction counter).  5.3.5: "the interrupt is a forced procedure call to a
 *   more trustworthy procedure ... The new environment for the interrupt decoder
 *   is provided by loading PC and PSR."
 *
 *   STACK SWITCHING (classes 1-7, 9, 11).  5.3.6: "a new procedure is begun on a
 *   different stack and the present stack must be preserved for restart.  This is
 *   achieved by dumping the registers in the bottom locations of segment (SSN+1)
 *   (format Fig. 4)."  The new stack's SSN/LNB and SF come from entry words 0 and
 *   4, and the interrupt's own parameters are stacked on it.
 *
 * WHAT IS AND IS NOT MODELLED.  The entry is read from the fixed table (see
 * IST_BASE_PHYS in vme.h for why it is read at its real address rather than
 * through the 128-entry segment table), and every register Figure 3 loads is
 * loaded from the word the sheet names.  The "7 words available in front of SF"
 * check and the terminator forms of step 3-7 are NOT reproduced as a second frame
 * layout: this tree already has a forced-procedure-call frame (`cpu_push_trap_frame`,
 * whose comment says the same thing), and inventing a rival layout from an OCR
 * of Figure 4's figure would be two definitions of one thing.  The stack-switched
 * dump, by contrast, IS exactly specified (Figure 4) and is shared with Activate.
 * The masked-interrupt rule ("interrupt is masked if the bit = 1", sheet 50) is
 * applied by the caller, because the SSR mask belongs to the state the interrupt
 * is arriving IN, not to the entry it is going to.
 *
 * The class numbering and the SSR mask bits are one fact -- class n is masked by
 * C bit (n-1) -- which both the tests and cpu_arbitrate_interrupts rely on.
 */

const char *cpu_int_class_name(uint8_t int_class) {
    switch (int_class) {
        case INT_CLASS_SYSTEM_ERROR:   return "System error";
        case INT_CLASS_EXTERNAL:       return "External";
        case INT_CLASS_MULTIPROC:      return "Multiprocessor";
        case INT_CLASS_PERIPHERAL:     return "Peripheral";
        case INT_CLASS_VIRTUAL_STORE:  return "Virtual store";
        case INT_CLASS_INTERVAL_TIMER: return "Interval timer";
        case INT_CLASS_PROGRAM_ERROR:  return "Program error";
        case INT_CLASS_SYSTEM_CALL:    return "System call";
        case INT_CLASS_OUT:            return "Out";
        case INT_CLASS_EXTRACODE:      return "Extracode";
        case INT_CLASS_EVENT_PENDING:  return "Event pending";
        case INT_CLASS_INSTR_COUNTER:  return "Instruction counter";
        case INT_CLASS_PRIMITIVE:      return "Primitive";
        case INT_CLASS_UNIT:           return "Unit";
        default:                       return "?";
    }
}

/* Sheet 53's two columns.  These nine switch the stack; System call (8),
 * Extracodes (10) and Instruction counter (12) are the forced-procedure-call
 * classes.  The split is stated twice on the sheet (the table itself, and 5.3.6's
 * opening line), so it is transcribed rather than inferred. */
static bool cpu_int_class_is_stack_switched(uint8_t c) {
    return c == INT_CLASS_SYSTEM_ERROR   || c == INT_CLASS_EXTERNAL   ||
           c == INT_CLASS_MULTIPROC      || c == INT_CLASS_PERIPHERAL ||
           c == INT_CLASS_VIRTUAL_STORE  || c == INT_CLASS_INTERVAL_TIMER ||
           c == INT_CLASS_PROGRAM_ERROR  || c == INT_CLASS_OUT      ||
           c == INT_CLASS_EVENT_PENDING  || c == INT_CLASS_UNIT;
}

/* This tree's async priorities mapped onto PSD 5.3.4's classes.  Return 0 when
 * there is no class for a priority, which is treated as "no IST steering" so
 * the existing trap-frame path remains the fallback. */
static uint8_t cpu_priority_int_class(uint8_t priority) {
    switch (priority) {
        case INT_PRIO_POWERFAIL:  return INT_CLASS_SYSTEM_ERROR;
        case INT_PRIO_MMU_FAULT:  return INT_CLASS_VIRTUAL_STORE;
        case INT_PRIO_DISC_DMA:   return INT_CLASS_PERIPHERAL;
        case INT_PRIO_CONSOLE_IO: return INT_CLASS_EXTERNAL;
        case INT_PRIO_TIMER:      return INT_CLASS_INTERVAL_TIMER;
        case INT_PRIO_EVENT:      return INT_CLASS_EVENT_PENDING;
        case INT_PRIO_UNIT:       return INT_CLASS_UNIT;
        default:                  return 0;
    }
}

/* The synchronous vectors cpu_raise_trap() takes, mapped onto the classes.
 * VECT_ACR_VIOLATION is deliberately absent: sheet 53 names no class for it, so
 * it keeps the trap-frame path.  (A data access violation in a guest with a
 * virtual store steering entry is raised as VECT_PAGE_FAULT instead: mem.c.) */
static uint8_t cpu_vector_int_class(uint8_t vector_offset) {
    switch (vector_offset) {
        case VECT_POWER_ON:        return INT_CLASS_SYSTEM_ERROR;
        case VECT_MACHINE_CHECK:   return INT_CLASS_SYSTEM_ERROR;   /* e.g. an access to a trunk or SMAC that does not answer */
        case VECT_PAGE_FAULT:      return INT_CLASS_VIRTUAL_STORE;
        case VECT_PROGRAM_TRAP:    return INT_CLASS_PROGRAM_ERROR;
        case VECT_TIMER_IRQ:       return INT_CLASS_INTERVAL_TIMER;
        case VECT_IO_COMPLETION:   return INT_CLASS_PERIPHERAL;
        case VECT_EXTERNAL_SIGNAL: return INT_CLASS_EXTERNAL;
        default:                   return 0;
    }
}

/* Real address of the IST entry for a class, or ~0u when there is none.  The fixed table at IST_BASE_PHYS is
 * tried first (the original simplification, which existing tests rely on).  Otherwise the IST is found the
 * way a program sets it up: CHOPSUPE's `IST VA = X'80000000' ! (SSR>>26 & 3)<<18` -- public segment
 * 8192 + OCP port -- translated through the MMU, so an IST that lives in ordinary store is steered too. */
static uint32_t cpu_ist_entry_phys(const system_t *sys, uint8_t int_class) {
    if (int_class < 1 || int_class > INT_CLASS_COUNT) return ~0u;
    uint32_t fixed = IST_ENTRY_PHYS(int_class);
    if (mem_read32_phys((system_t *)sys, fixed + 2u * 4u) != 0) return fixed;
    for (uint32_t port = 0; port < 4; port++) {
        uint32_t va = 0x80000000u | (port << 18);
        /* Entry 1 (system error) starts at the base; class n is at (n-1)*32.
         * Using n*32 reads the NEXT class's entry: CHOPSUPE's table is
         * 20-byte stubs IST1I..IST14I in source order, so class 6 (interval
         * timer, stub IST6I at 0x80B01414) was being steered to entry 7
         * (IST7I, 0x80B0142A) -- the program-error stub, which ends in
         * `IDLE X'F6'` after UNDUMP and stops the machine for good. */
        va += ((uint32_t)int_class - 1u) * IST_ENTRY_BYTES;
        uint32_t phys = mmu_translate_quiet((system_t *)sys, va, 0, MEM_ACCESS_READ);
        if (phys == ~0u) continue;
        if (mem_read32_phys((system_t *)sys, phys + 2u * 4u) != 0) return phys;
    }
    /* Per-class entries are unpopulated (PC=0); fall back to the template
     * (entry 0) which holds the system-error handler PC. */
    for (uint32_t port = 0; port < 4; port++) {
        uint32_t va = 0x80000000u | (port << 18);
        uint32_t phys = mmu_translate_quiet((system_t *)sys, va, 0, MEM_ACCESS_READ);
        if (phys == ~0u) continue;
        if (mem_read32_phys((system_t *)sys, phys + 2u * 4u) != 0) return phys;
    }
    return ~0u;
}

bool cpu_ist_entry_present(const system_t *sys, uint8_t int_class) {
    if (int_class < 1 || int_class > INT_CLASS_COUNT) return false;
    /* Word 2 of the entry is the PC the interrupt starts at.  A zero there is
     * "no entry" -- the same absence rule cpu_dispatch_vector() uses for a zero
     * vector, and the reason an IST-less machine keeps working unchanged: no
     * entry is ever written, so nothing is ever steered. */
    return cpu_ist_entry_phys(sys, int_class) != ~0u;
}

/* Stack one 32-bit word on the procedure stack: the new SF is the item's
 * address, and it moves by FOUR per word because LNB/SF in this tree are BYTE
 * addresses -- `.L n` is LNB + n (cpu_decode_operand_short), the frame dump
 * reads LNB + 4*i, and op_supk writes SF and SF+4 before advancing SF by 8.
 * (PRCL's `SF += 1` counts words instead, which is the standing §4.1 conflict
 * between the two conventions; a fresh interrupt frame is written the way the
 * addressing actually resolves.)  It translates QUIETLY: steering an interrupt
 * must not itself raise a second interrupt if the new stack is not mapped, which
 * is the rule cpu_dump_process_state() follows.  Returns false and leaves SF
 * alone when the write could not be made. */
#define INT_STACK_WORD_BYTES 4u
static bool cpu_int_stack_word(system_t *sys, uint32_t value) {
    uint32_t phys = mmu_translate_quiet(sys, sys->cpu->SF - INT_STACK_WORD_BYTES,
                                        cpu_get_acr(sys), MEM_ACCESS_WRITE);
    if (phys == ~0u) return false;
    sys->cpu->SF -= INT_STACK_WORD_BYTES;
    mem_write32_phys(sys, phys, value);
    return true;
}

bool cpu_take_interrupt_psd_53(system_t *sys, uint8_t int_class,
                               uint32_t parameter, uint32_t erring_pc)
{
    if (int_class < 1 || int_class > INT_CLASS_COUNT) return false;
    /* A virtual store interrupt restarts the instruction, so the saved SF must be the one it started with: it would
     * otherwise pop its `.T` operand a second time. */
    if (int_class == INT_CLASS_VIRTUAL_STORE && g_insn_active && g_insn_tos_pop) sys->cpu->SF = g_insn_sf_before;
    if (int_class == INT_CLASS_PROGRAM_ERROR && g_pe_noted) parameter = g_pe_param;
    g_pe_noted = false;
    g_trap_seq++;
    if (!cpu_ist_entry_present(sys, int_class)) return false;
    /* Do not start a steering sequence on a machine already past its trap
     * bound: the dump and the stack writes below are deliberately quiet, so
     * the only recursive path is cpu_raise_trap's own, and this keeps that
     * bounded in the same way. */
    if (sys->cpu->trap_depth >= CPU_MAX_TRAP_DEPTH) return false;

    uint32_t e[IST_ENTRY_WORDS];
    uint32_t base = cpu_ist_entry_phys(sys, int_class);
    if (base == ~0u) return false;
    for (uint32_t i = 0; i < IST_ENTRY_WORDS; i++)
        e[i] = mem_read32_phys(sys, base + 4u * i);

    const uint32_t old_ssn = sys->cpu->SSN & CPU_SSN_FIELD_MASK;

    /* An entry a PROGRAM wrote (CHOPSUPE's `IST_LNB=LNB; IST_SF=SF ...` after `*STLN`/`*STSF`) holds FLAT virtual
     * addresses -- STLN/STSF store the byte address `segment<<18 + offset`, which for a public stack has bit 31
     * set -- not the 16-bit-offset-plus-SSN hardware words the code below decodes.  The stack grows upward
     * (a push writes at SF and adds 4), so the previous-SSN and parameter words go on at SF and SF rises; the
     * handler pops them with `*LSS_%TOS`: the previous SSN first (top), then the parameter.  Word 7 is
     * CHOPSUPE's spare `IST_SP`, not a CTB, so CTB is left alone unless the entry names one. */
    /* A LOCAL stack's LNB (the local controller's, `STLN` gives segment 0 + offset, e.g. 0x13DC) has no bit 31 either; the packed
     * words (Fig 18) carry the SSN in bits 0-13 of BOTH the LNB and the SF word, so words whose bits 0-13 differ are flat addresses. */
    if (((e[0] & 0x80000000u) || (e[0] & 0x3FFFu) != (e[4] & 0x3FFFu)) && cpu_int_class_is_stack_switched(int_class)) {
        cpu_dump_process_state(sys, erring_pc, int_class == INT_CLASS_PROGRAM_ERROR);
        sys->cpu->SSN = (e[0] >> 18) & CPU_SSN_FIELD_MASK;
        sys->cpu->LNB = e[0];
        sys->cpu->PSR = e[1];
        sys->cpu->cc = (uint8_t)((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK);   /* the PSR was loaded whole: refresh the cached CC */
        sys->cpu->SSR = cpu_ssr_keep_pi_for(sys, e[3]);
        sys->cpu->SF  = e[4];
        sys->cpu->IT  = e[5];
        sys->cpu->IC  = e[6];
        if (e[7]) sys->cpu->CTB = e[7];
        sys->cpu->PC  = e[2];
        /* Bits 0-13 of the word, as a segment number sits in a virtual address (sheet 53 step 21): sup29gs's OUT
         * handler forms `INTEGER(J!X'40004')` from it.  A stack in a public segment keeps the form it had. */
        const uint32_t words[2] = { parameter, old_ssn << 18 };
        for (int w = 0; w < 2; w++) {
            uint32_t phys = mmu_translate_quiet(sys, sys->cpu->SF, cpu_get_acr(sys), MEM_ACCESS_WRITE);
            if (phys == ~0u) {
                printf("[INT] PSD 5.3.6: flat IST stack word %d would not stack at SF 0x%08X\n", w, sys->cpu->SF);
                break;
            }
            mem_write32_phys(sys, phys, words[w]);
            sys->cpu->SF += 4u;
        }
        g_ist_flat_taken = true;
        return true;
    }

    if (!cpu_int_class_is_stack_switched(int_class)) {
        /* 5.3.5 forced procedure call.  cpu_push_trap_frame() drops privilege
         * and builds the frame on the current stack; word +2 then gives PC and
         * word +1 gives PSR bits 0-29 -- "ACS not altered but PM is overwritten"
         * (sheet 53 step 8), so the accumulator width survives. */
        cpu_push_trap_frame(sys, 0, parameter);
        sys->cpu->PSR = (sys->cpu->PSR & PSR_ACS_MASK) | (e[1] & ~PSR_ACS_MASK);
        sys->cpu->PC  = e[2];
        printf("[INT] PSD 5.3.5: class %u (%s) forced procedure call, PC=0x%08X"
               " (SSR mask 0x%03X)\n", int_class, cpu_int_class_name(int_class),
               e[2], sys->cpu->SSR & 0xFFFu);
        return true;
    }

    /* --- STACK SWITCHING (sheet 53 steps 11-22) ---------------------------- */
    const uint32_t new_ssn = e[0] & CPU_SSN_FIELD_MASK;
    const uint32_t new_lnb = (e[0] >> 14) & 0xFFFFu;
    const uint32_t new_sf  = (e[4] >> 14) & 0xFFFFu;

    /* 5.3.6: "It is therefore a requirement that this stack has sufficient space
     * in front of SF for these parameters, and that the locations they will
     * occupy are present in main store.  If the requirement is not met a System
     * error interrupt is attempted."  Two words go on (the parameter and the
     * previous SSN), so a frame with less than that is too small. */
    if (new_sf < new_lnb + 2u * INT_STACK_WORD_BYTES) {
        printf("[INT] PSD 5.3.6: new stack SSN %u has no room in front of SF "
               "(SF %u, LNB %u) -- seeking a System error interrupt\n",
               new_ssn, new_sf, new_lnb);
        if (int_class != INT_CLASS_SYSTEM_ERROR)
            return cpu_take_interrupt_psd_53(sys, INT_CLASS_SYSTEM_ERROR,
                                             parameter, erring_pc);
        printf("[INT] PSD 5.3.6: System error steering itself failed -- "
               "implementation-defined error action (interrupt dropped)\n");
        return false;
    }

    /* Step 11: dump the outgoing process state into words 0-15 of segment (SSN+1), and for a program error the erring
     * instruction's address into word 16 (step 20).  Word 1 is the outgoing PSR, so the CPU's ACR is not changed
     * before the dump; the store itself is made with ring 0 access (see cpu_dump_process_state).  A location that will
     * not translate is skipped rather than trapping; the new PSR is loaded from the entry a few lines below. */
    cpu_dump_process_state(sys, erring_pc, int_class == INT_CLASS_PROGRAM_ERROR);

    /* Steps 8/9 and 13-18A: load the registers the sheet names, in its order.
     * The stack-switched form loads the WHOLE PSR -- "Do actions at 8, 9, (but
     * alter ACS when overwriting PSR)" (step 14) -- so the new ACR, PRIV, PM,
     * CC and ACS all come from entry word +1. */
    sys->cpu->SSN = new_ssn;
    sys->cpu->LNB = new_lnb;
    sys->cpu->PSR = e[1];
    sys->cpu->cc = (uint8_t)((sys->cpu->PSR >> PSR_CC_SHIFT) & PSR_CC_MASK);   /* the PSR was loaded whole: refresh the cached CC */
    sys->cpu->SSR = cpu_ssr_keep_pi_for(sys, e[3]);
    sys->cpu->SF  = new_sf;
    sys->cpu->IT  = e[5];
    sys->cpu->IC  = e[6];
    sys->cpu->CTB = e[7];
    sys->cpu->PC  = e[2];

    /* Steps 19 and 21: the interrupt parameter, then the previous SSN (bits
     * 0-13, "bits 14-31 = 0"). */
    if (!cpu_int_stack_word(sys, parameter))
        printf("[INT] PSD 5.3.6: the interrupt parameter would not stack on "
               "segment %u at SF %u\n", new_ssn, sys->cpu->SF);
    if (!cpu_int_stack_word(sys, old_ssn))
        printf("[INT] PSD 5.3.6: the previous SSN would not stack on segment %u "
               "at SF %u\n", new_ssn, sys->cpu->SF);

    printf("[INT] PSD 5.3.6: class %u (%s) stack switch SSN %u -> %u, "
           "LNB=0x%X SF=0x%X PC=0x%08X, dump in segment %u\n",
           int_class, cpu_int_class_name(int_class), old_ssn, new_ssn,
           new_lnb, sys->cpu->SF, e[2], (old_ssn + 1u) & 0x3FFF);
    return true;
}

/* Interrupt priority to hardware trap vector offset mapping.
 * Priority 0 (highest) -> VECT_POWER_ON (0x00)
 * Priority 1 -> VECT_ACR_VIOLATION (0x20)
 * Priority 2 -> VECT_IO_COMPLETION (0x60)
 * Priority 3 -> VECT_EXTERNAL_SIGNAL (0x70)
 * Priority 4 -> VECT_TIMER_IRQ (0x80)
 *
 * VME software service calls use VECT_SW_BASE (0x200). */
static const uint8_t prio_to_hw_vector[] = {
    [INT_PRIO_POWERFAIL]  = VECT_POWER_ON,
    [INT_PRIO_MMU_FAULT]  = VECT_ACR_VIOLATION,
    [INT_PRIO_DISC_DMA]   = VECT_IO_COMPLETION,
    [INT_PRIO_CONSOLE_IO] = VECT_EXTERNAL_SIGNAL,
    [INT_PRIO_TIMER]      = VECT_TIMER_IRQ,
    [INT_PRIO_EVENT]      = VECT_EXTERNAL_SIGNAL,   /* see the note in vme.h */
    [INT_PRIO_UNIT]       = VECT_IO_COMPLETION,     /* S series class 14; only ever steered through an IST entry */
};

void cpu_push_trap_frame(system_t *sys, uint8_t vector_offset, uint32_t fault_addr) {
    (void)vector_offset;
    /* Snapshot the ring and the user stack pointer *before* dropping
     * privilege — the handler needs both to put the machine back as it was. */
    uint8_t  saved_acr = cpu_get_acr(sys);
    uint32_t saved_sp = sys->cpu->SP;

    /* DROP PRIVILEGE BEFORE TOUCHING THE STACK, and that is the hardware's order,
     * not a convenience.
     *
     * Documentation/00-research-log.md:116, on the interrupt and contingency
     * mechanism: "hardware immediately switches ACR to Handler TAL (0/1 for
     * interrupts, 0-3 for contingencies); creates contingency frame on active stack
     * preserving PC/ACR/LNB/accumulators/status flags; vector table lookup transfers to
     * handler; dismissal restores all state from contingency header."
     *
     * ACR switches FIRST, then the frame is built.  The previous order built the
     * frame at the faulting ring and dropped afterwards, which only worked because
     * every segment in the identity map admitted every ring -- so the "segregation"
     * the comment above claimed was not enforced anywhere.  With the Level 0 stack
     * segment now carrying kernel-only keys, the old order drops the frame on the
     * floor for any trap from a user ring.
     *
     * saved_acr and saved_sp are snapshotted above, before this, so nothing is lost
     * by switching early: the frame still records the ring it came from. */
    cpu_set_acr(sys, ACR_RING_KERNEL);

    if (sys->cpu->system_stack_ptr < SYSTEM_STACK_BASE + TRAP_FRAME_SIZE) {
        sys->cpu->acr_fault_kind = ACR_FAULT_STACK;
        printf("[OCP] Kernel stack exhausted at 0x%08X — trap frame dropped\n",
               sys->cpu->system_stack_ptr);
        return;
    }
    uint32_t sp = sys->cpu->system_stack_ptr - TRAP_FRAME_SIZE;
    /* `sp` is the Level 0 stack's VIRTUAL address, so it is translated once here;
     * the frame words below are then written with mem_write32_phys, because sp_phys
     * is already physical.  They used to go through mem_write32_acr, which translates
     * its argument again -- identity-safe today and wrong as soon as a segment is not
     * identity-mapped. */
    uint32_t sp_phys = mmu_translate_check(sys, sp);
    if (sp_phys == ~0u) {
        sys->cpu->acr_fault_kind = ACR_FAULT_STACK;
        printf("[OCP] Kernel stack 0x%08X is not addressable — trap frame dropped\n", sp);
        return;
    }
    sys->cpu->system_stack_ptr = sp;

    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_PREV_LNB,   sys->cpu->LNB);
    /* SF is saved in its OWN word, before the frame below overwrites LNB with it.
     * It used to be dropped and IRET reconstructed it as `SF = LNB`, which SFL.md 10.6
     * restriction 1 forbids: "SF must always be greater than LNB". */
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_SF,         sys->cpu->SF);
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_SAVED_PC,   sys->cpu->PC);
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_SSR_ACR,    saved_acr);
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_FAULT_ADDR, fault_addr);
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_ACC,       sys->cpu->ACC);
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_B,         sys->cpu->B);
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_DR,        sys->cpu->DR);
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_USER_SP,   saved_sp);
    /* The WHOLE PSR, in a word of its own.  This used to be packed with the ring
     * as `(PSR << 16) | acr` in the SSR/ACR slot, and a 32-bit PSR does not
     * survive that shift: bits 16-31 -- the program mask, the condition code and
     * the accumulator size -- were gone before the frame was ever written, so
     * widening the restore could not have recovered them.  ACS in particular came
     * back as 0, the invalid accumulator width, which is the same state
     * cpu_init has to correct at power-on. */
    mem_write32_phys(sys, sp_phys + TRAP_OFFSET_PSR,       sys->cpu->PSR);

    /* Allocate new procedure frame for the trap handler */
    sys->cpu->LNB = sys->cpu->SF;
    /* In WORDS, like every other SF movement.  TRAP_FRAME_SIZE is 36 bytes = 9 words,
     * so this used to push SF nine times too far. */
    sys->cpu->SF += TRAP_FRAME_SIZE;
}

void cpu_dispatch_vector(system_t *sys, uint8_t vector_offset) {
    uint32_t vector_addr = VECT_HW_BASE + vector_offset;
    uint32_t vector_phys = mmu_translate_check(sys, vector_addr);
    uint32_t isr_pc = (vector_phys != ~0u) ? mem_read32_phys(sys, vector_phys) : 0;
    if (isr_pc != 0) sys->cpu->PC = isr_pc;
}

void cpu_arbitrate_interrupts(system_t *sys) {
    if (!sys->cpu->pending_interrupts) return;
    if (sys->cpu->PSR & PSR_PLI) return;
    for (int p = 0; p < INT_PRIO_COUNT; p++) {
        if (!(sys->cpu->pending_interrupts & (1U << p))) continue;

        /* PSD 5.3.4 steering, when this class has an IST entry.  The class is
         * taken through the Interrupt Steering table and the interrupt is
         * cleared only once it has been delivered; an entry that is absent
         * leaves the tree's trap-frame path below in charge.
         *
         * MASKING IS CHECKED FIRST.  PSD 3.2.1 sheet 19: the interrupt mask has
         * one bit per class and "Interrupt is masked if the bit = 1".  A masked
         * interrupt is left PENDING and the next priority is tried, which is
         * what makes removing the mask bit later deliver it. */
        uint8_t cls = cpu_priority_int_class((uint8_t)p);
        /* Mask check applies on BOTH delivery paths (IST and fallback). */
        if (cls != 0 && (sys->cpu->SSR & SSR_IM_FOR_CLASS(cls))) {
            continue;
        }
        if (cls != 0 && cpu_ist_entry_present(sys, cls)) {
            uint32_t periph_param = g_gpc_periph_param;
            bool dcu_param_used = false;
            if (cls == INT_CLASS_PERIPHERAL) {
                /* The parameter names the SAC port whose flags the handler reads (IST4I: `*LB_X'44000000'; *ADB_I;
                 * *LSS_(0+%B)`).  A single latched value was overwritten by whichever device raised last -- the GDC
                 * interval timer ticks on port 0 every few thousand beats -- so a disc completion on port 1 was never
                 * looked at and the driver sat in CONNIS.  Name a port that still has flags set. */
                for (uint32_t pt = 0; pt < 16u; pt++)
                    if (sys->img_b2_sac[pt].periph_int) { periph_param = pt << 20; break; }
                /* An S-series DCU1 interrupt carries its own word (INTWD) as the parameter. */
                uint32_t dcu_word;
                if (scu1_peek_interrupt_word(&dcu_word)) { periph_param = dcu_word; dcu_param_used = true; }
            }
            uint32_t unit_word = 0;
            const bool unit_param_used = (cls == INT_CLASS_UNIT) && scu1_unit_peek(&unit_word);
            if (cpu_take_interrupt_psd_53(sys, cls, cls == INT_CLASS_PERIPHERAL ? periph_param : (cls == INT_CLASS_UNIT ? unit_word : 0u), 0)) {
                sys->cpu->pending_interrupts &= ~(1U << p);
                if (unit_param_used) {
                    if (getenv("VME_DCU_TRACE")) fprintf(stderr, "[DCU2] @%llu class 14 interrupt taken, parameter %08X\n", (unsigned long long)sys->master_beats, unit_word);
                    scu1_unit_pop();
                    if (scu1_unit_pending()) sys->cpu->pending_interrupts |= (1U << p);
                }
                if (dcu_param_used) {
                    scu1_pop_interrupt_word();
                    if (scu1_interrupt_words_pending()) sys->cpu->pending_interrupts |= (1U << p);
                }
                if (cls == INT_CLASS_PERIPHERAL) {            /* flags left on another port: another interrupt */
                    for (uint32_t pt = 0; pt < 16u; pt++)
                        if ((pt << 20) != periph_param && sys->img_b2_sac[pt].periph_int) { sys->cpu->pending_interrupts |= (1U << p); break; }
                }
                if (g_ist_flat_taken) g_ist_flat_taken = false; else sys->cpu->PSR |= PSR_PLI;
                break;
            }
        }

        sys->cpu->pending_interrupts &= ~(1U << p);
        /* cpu_push_trap_frame() records the ring and stack we came from
         * and then drops to ring 0 itself. Resetting the stack pointer
         * here would discard any frame still in use by a nested trap, so
         * it is deliberately not done. */
        cpu_push_trap_frame(sys, prio_to_hw_vector[p], 0);
        sys->cpu->PSR |= PSR_PLI;
        cpu_dispatch_vector(sys, prio_to_hw_vector[p]);
        break;
    }
}

static bool g_steered_depth_credit;   /* tentative definition; see the comment above cpu_step */

void cpu_raise_trap(system_t *sys, uint8_t vector_offset, uint32_t fault_addr) {
    /* One interrupt per instruction: once a steered handler has been entered, whatever else the half-finished
     * instruction goes on to fault on (it cannot know it was abandoned) is not a second event. */
    if (g_insn_active && g_trap_sf_valid && g_trap_seq != g_insn_trap_seq0) return;
    g_trap_seq++;
    { static int tt = -1; if (tt < 0) tt = getenv("VME_TRAP_TRACE") != NULL; static int tt2 = -1; if (tt2 < 0) { const char *e = getenv("VME_TRAP_TRACE"); tt2 = e && e[0] == '2'; } if (tt && (vector_offset != 0x30 || sys->cpu->PC != 0x0080110Au || tt2)) fprintf(stderr, "[TRAP] vector %02X PC %08X addr %08X step %llu\n", vector_offset, sys->cpu->PC, fault_addr, (unsigned long long)sys->master_beats); }
    /* A machine that is not bootstrapped has no readable vector, so taking a
     * trap faults the fetch of the handler, which takes another trap, and so
     * on.  Bound the recursion: after a few nested program traps the machine
     * is declared dead rather than spinning or overflowing the C stack.  A
     * bootstrapped machine never reaches this, because its vectors are
     * readable at ring 0 and the frame drops privilege before the handler is
     * fetched. */
    if (sys->cpu->trap_depth >= CPU_MAX_TRAP_DEPTH) {
        /* Monotonic: once the machine is declared dead it stays dead, so a
         * caller looping on a faulting address cannot re-enter here. */
        printf("[OCP] Trap recursion depth %u reached at PC 0x%08X — processor halted (OCP %u)\n",
               sys->cpu->trap_depth, sys->cpu->PC, sys->cur_ocp);
        sys->cpu->halted = true;
        return;
    }
    sys->cpu->trap_depth++;
    /* A trap taken before the handler completes an instruction cancels the steered credit armed
     * for it: the handler is still nested in the fault, so its depth must stay counted. */
    g_credit_armed = false;
    /* cpu_push_trap_frame() snapshots the offending ring and the user stack
     * pointer before forcing ACR to 0, so the handler can drop back to it. */
    /* A synchronous trap does not discard pending asynchronous interrupts (PSD 3.2.1: a pending interrupt
     * stays pending until it is taken or masked), so they are left for the next arbitration. */

    /* PSD 5.3.4 steering, when this fault's class has an IST entry: the erring
     * instruction's address goes to word 16 for a program error (5.3.4 step 20),
     * so it is the FAULT ADDRESS that is the erring PC, not the current PC.  No
     * mask check here: a synchronous fault is taken in the state that produced
     * it, and the mask is a property of the SSR the interrupt is arriving in. */
    uint8_t cls = cpu_vector_int_class(vector_offset);
    if (cls != 0 && cpu_take_interrupt_psd_53(sys, cls, fault_addr, fault_addr)) {
        if (g_ist_flat_taken) g_ist_flat_taken = false; else sys->cpu->PSR |= PSR_PLI;
        sys->cpu->pc_written = true;
        g_trap_sf = sys->cpu->SF; g_trap_pc = sys->cpu->PC; g_trap_sf_valid = true;
        g_steered_depth_credit = true;
    (void)scu1_state;
        return;
    }

    cpu_push_trap_frame(sys, vector_offset, fault_addr);
    sys->cpu->PSR |= PSR_PLI;
    cpu_dispatch_vector(sys, vector_offset);
    /* CLAIM PC, so the dispatcher's `if (!pc_written) PC += insn_len` does not
     * run on top of the vector.
     *
     * cpu_dispatch_vector() writes PC without setting the flag, and this
     * function is called from inside instruction handlers -- an invalid
     * accumulator width (op_sl), a store to a literal, any MMU fault on any
     * operand -- which then RETURN to cpu_step.  The epilogue there cannot tell
     * a handler that deliberately redirected PC from one that never touched
     * it, so it added the instruction length to the trap vector's target and
     * the handler resumed at its SECOND word.  Measured with a vector at
     * 0x200: SL 40 with ACS=0 landed at 0x204, LSS (LNB+0) faulting at
     * 0x204, and an unassigned opcode -- which traps in cpu_step's own frame
     * and so returns early -- correctly at 0x200.
     *
     * Set it whether or not the vector was readable, because the two cases
     * want the same thing: the faulting instruction must NOT retire.  With a
     * readable vector PC is the handler's; with an unreadable one PC is still
     * the faulting instruction, and adding insn_len to that would re-execute
     * it from its middle and walk into the weeds before the depth bound above
     * could stop it.  The rule is the one cpu_step already states for a fetch
     * fault: "the trap has already been taken ... the faulting instruction
     * must not retire" (see the mem_fetch32 call). */
    sys->cpu->pc_written = true;
    (void)scu1_state;
}

/* ============================================================================
 *  PRIVILEGE THRESHOLDS
 * ============================================================================
 * The 2900 enforces privilege in the decode matrix, before an opcode's
 * micro-ops run, so a rejected instruction cannot mutate state. Each opcode
 * carries a hardware threshold: the highest ring permitted to execute it.
 * Anything not listed is available to every ring.
 *
 * Privileged here: processor control (DIAG, PRCL), direct I/O (OUT), channel control (SIO), context switch (ACT),
 * MMU/LST programming (LST, PURGE) and trap return (IRET).
 *
 * SVC is deliberately absent: it is the gate *into* a higher ring, so a user
 * process must be able to invoke it.
 */
static uint8_t g_opcode_required_ring[3][256];

static void op_privileged(uint8_t opcode) {
    g_opcode_required_ring[0][opcode] = ACR_RING_KERNEL;
}

/* Emulator extensions borrow a real function code, so they cannot be marked in
 * g_opcode_required_ring: that table is keyed by code, and marking a borrowed
 * code would also privilege the real instruction that owns it (OP_SIO borrows
 * SET's 0x0E, OP_LST borrows LDB's 0x76).  Extensions get their own table,
 * consulted only for words carrying the k"=1 marker. */
static uint8_t g_extension_required_ring[256];

static void ext_privileged(uint8_t ext_code) {
    g_extension_required_ring[ext_code] = ACR_RING_KERNEL;
}

uint8_t cpu_opcode_required_ring(uint8_t opcode, uint8_t format_q) {
    uint8_t idx = (format_q < 3) ? format_q : 0;
    return g_opcode_required_ring[idx][opcode];
}

bool cpu_opcode_is_privileged(uint8_t opcode, uint8_t format_q) {
    return cpu_opcode_required_ring(opcode, format_q) < ACR_RING_ANY;
}


static void cpu_init_privilege_matrix(system_t *sys) {
    (void)sys;
    for (int i = 0; i < 3; i++)
        for (int o = 0; o < 256; o++)
            g_opcode_required_ring[i][o] = ACR_RING_ANY;

    /* Real PLI functions this emulator treats as supervisor-class.  The Order
     * Code marks only ACT privileged, and PSD 2.5.1 section 9 covers the
     * privileged operations; the wider set is this emulator's policy. */
    /* LCT (#30) is Load CTB, an ordinary primary instruction (Order Code 6413 ch.15): every user-ring program uses it. */
    op_privileged(OP_OUT);    /* direct device transfer */
    op_privileged(OP_ACT);    /* activate another context */
    op_privileged(OP_IDLE);   /* halt the processor until an interrupt */

    for (int o = 0; o < 256; o++) g_extension_required_ring[o] = ACR_RING_ANY;
    ext_privileged(OP_IRET);   /* return from a trap, restores the ring */
    ext_privileged(OP_PURGE);  /* TLB / segment table invalidate */
    ext_privileged(OP_LST);    /* segment table programming */
    ext_privileged(OP_LCTB);   /* load the cross-reference table base */
    ext_privileged(OP_SIO);    /* channel / GPC control registers */
    (void)cpu_init_privilege_matrix;
    /* DIAG is not listed: it is the ring-0 form of 0x18, reached only when
     * the shared-opcode resolver selects it, so 0x18 as a whole must stay
     * unprivileged for PRCL to be callable from a user ring. */
}

/* ACR is a 4-bit field of PSR, not a register of its own (PSD 2.5.1 3.2.2:
 * "bits 8-11 ACR").  Everything in the emulator that needs the ring goes
 * through these two, so there is exactly one source of truth. */
uint8_t cpu_get_acr(system_t *sys) {
    return (uint8_t)((sys->cpu->PSR >> PSR_ACR_SHIFT) & PSR_ACR_MASK);
}

void cpu_set_acr(system_t *sys, uint8_t ring) {
    sys->cpu->PSR = (sys->cpu->PSR & ~(uint32_t)(PSR_ACR_MASK << PSR_ACR_SHIFT)) |
                   ((uint32_t)(ring & PSR_ACR_MASK) << PSR_ACR_SHIFT);
}

/* ACS is also a PSR field: 0 invalid, 1 = 32 bits, 2 = 64, 3 = 128
 * (PSD 2.5.1 3.1.9), and it shares bits 30-31 with nothing else. */
uint8_t cpu_get_acs(system_t *sys) {
    return (uint8_t)((sys->cpu->PSR >> PSR_ACS_SHIFT) & PSR_ACS_MASK);
}

void cpu_set_acs(system_t *sys, uint8_t acs) {
    sys->cpu->PSR = (sys->cpu->PSR & ~(uint32_t)(PSR_ACS_MASK << PSR_ACS_SHIFT)) |
                   ((uint32_t)(acs & PSR_ACS_MASK) << PSR_ACS_SHIFT);
    sys->cpu->ACC_SIZE = cpu_acc_size_bytes(sys);
}

/* PSD 2.5.1 3.1.9: "ACS = 0 Invalid, 1 32 bits, 2 64 bits, 3 128 bits".  The
 * accumulator register itself is 128 bits wide and the value is right
 * justified in it, so a change of size extends on the left with zeroes or
 * truncates on the left. */
uint32_t cpu_acc_size_bytes(system_t *sys) {
    static const uint32_t bytes[4] = { 0, 4, 8, 16 };
    return bytes[cpu_get_acs(sys) & 0x3];
}

/* Is this a 32-bit function?  PSD 2.5.1 6.1: "the instruction length [is
 * determined] from the operand part of the instruction".  For the primary and
 * tertiary formats that is k": Order Code 1.8, "It also determines whether the
 * instruction length is 16 or 32 bits ... k" = 0-5 select a 32-bit function,
 * k" = 6 or 7 a 16-bit one".  The secondary format has its own length field q
 * (PSD 6.3.3: q = 0 sixteen-bit, q = 1 thirty-two-bit).
 *
 * ONE definition, used by cpu_step AND by cpu_decode_word.  It was inlined in
 * cpu_step, which meant the decoder conformance test had to re-derive the rule
 * itself -- and it did, in tests/decode_conformance.c:
 *
 *     if (strcmp(want_type, "secondary") == 0) got_len = (word & (1<<23)) ? 4 : 2;
 *     else                                        got_len = (((word >> 18) & 7) < 6) ? 4 : 2;
 *
 * A copy of the rule, with the branch chosen by the EXPECTED type, so the test
 * was asserting the rule against itself and reporting whatever it liked. */
/* LENGTH, and for a PRIMARY THE k-DECODE COMES FIRST.
 *
 * fig 5's 2-bit k selects the OPERAND FORM, and k = 3 means "further decode required
 * (into k' and k")" -- so k' and k" EXIST ONLY WHEN k = 3, and a word with k < 3 is
 * the SHORT form whose operand is a 7-bit n.
 *
 * The oracle settles it without inference.  imp8004.imp:1817 PF1 plants the 32-bit
 * form and builds it
 *
 *     *LSS_OPCODE / *USH_1 / *OR_3 / *USH_2 / *OR_KP / *USH_3 / *OR_KPP / ...
 *
 * i.e. k = 3 UNCONDITIONALLY, with k'/k" carrying the operand form.  PSF1, which
 * plants the short form, packs K's two halves into the leading byte and word bit 23
 * (`:1793-1794`) and has no k'/k" at all, and falls back to PF1 -- switching to
 * k = 3 -- whenever the displacement does not fit the 7-bit field (`:1807-1808`).
 *
 * So `k" = 0-5 => 32 bits` is only meaningful once k is known to be 3.  Reading k"
 * alone let a SHORT word -- whose k" bits are really the low halfword, the NEXT
 * instruction -- decide its own length from them. */
static inline bool cpu_insn_is32(insn_type_t type, uint32_t insn) {
    if (type == INSN_TYPE_SECONDARY)
        return (insn & (1u << 23)) != 0;              /* secondary: q */
    if (type != INSN_TYPE_PRIMARY)
        return true;                                  /* tertiary: 32 bits */
    if (INSN_K(insn) != K_FURTHER)
        return false;            /* k < 3: the short 16-bit form, no k'/k" */
    return INSN_KDOUBLE(insn) < K2_16BIT_MIN;         /* k" = 0-5 => 32 */
}


/* The length of the instruction now in flight, from the rule above.
 *
 * A handler that needs its OWN length cannot be told it -- the dispatch signature
 * is (system_t *, reg, operand) -- and op_call and op_jlk both need it, because
 * the link they stack is the UPDATED PC: "The updated contents of PC are stacked"
 * (Order Code 6.2, ORDER-CODE.md:120).  Both used a constant +4, which is only
 * the length of the 32-bit form.
 *
 * The word is still in sys->cpu->insn, set at decode, and the type in
 * sys->cpu->insn_type, so this recomputes exactly what cpu_step computed rather
 * than duplicating the rule.  Reading PC's neighbours instead would be worse: a
 * handler that has already redirected PC must not be told the length of whatever
 * is at the new address. */
static uint32_t cpu_current_insn_len(const system_t *sys)
{
    return cpu_insn_is32(sys->cpu->insn_type, sys->cpu->insn) ? 4u : 2u;
}

/* What the emulator's OWN decoder derives from an instruction word, through the
 * same code path cpu_step uses.  `format` is 0 for an unassigned code, 1
 * primary, 2 secondary, 3 tertiary.  `card_code` is the printed function code
 * (PSD 2.5.1 6.1: "the first 7 bits specify the function code"), whose low bit
 * is always zero.
 *
 * This exists so a conformance test can ASK the decoder rather than recompute
 * its answers.  The test used to do
 *
 *     unsigned card = ((word >> 25) & 0x7F) << 1;      <- its own arithmetic
 *     got_len  = ... ;                                 <- its own arithmetic
 *
 * both on the instruction word, so nothing in the check consulted the emulator
 * at all beyond "did a handler exist".  Swapping op_load and op_st in the
 * matrix was invisible to it. */
void cpu_decode_word(system_t *sys, uint32_t insn, cpu_decode_t *out) {
    memset(out, 0, sizeof *out);
    uint8_t opcode = (uint8_t)INSN_CARD_VALUE(insn);
    out->card_code = opcode;

    /* An extension is a borrowed function code carrying k = 3, k" = 1. */
    if (INSN_K(insn) == K_FURTHER && INSN_KDOUBLE(insn) == K2_UNASSIGNED &&
        g_opcode_extensions[opcode]) {
        out->is_extension = true;
        out->ext_index    = opcode;
        out->format       = INSN_TYPE_PRIMARY;
        out->length       = 4;
        out->resolved     = true;
        return;
    }

    const shared_opcode_t *sh = g_shared_by_opcode[opcode];
    if (sh) {
        uint8_t idx = shared_subop_index(sys, sh, insn);
        out->format   = INSN_TYPE_PRIMARY;
        out->length   = 4;
        out->resolved = (idx < sh->count) && sh->handler[idx] != NULL;
        return;
    }

    insn_type_t type = g_insn_type[opcode];
    void (*handler)(system_t *, uint8_t, uint32_t) = NULL;
    switch (type) {
        case INSN_TYPE_SECONDARY: handler = g_opcode_matrix_secondary[opcode]; break;
        case INSN_TYPE_TERTIARY:  handler = g_opcode_matrix_tertiary[opcode];  break;
        case INSN_TYPE_PRIMARY:   handler = g_opcode_matrix_primary[opcode];   break;
        default: break;
    }
    out->format   = (uint8_t)type;
    out->resolved = handler != NULL;
    out->length   = cpu_insn_is32(type, insn) ? 4 : 2;
}

/* Resolve an instruction word to a handler without executing it. The
 * illegal-instruction trap and the opcode audit both need to know whether a
 * word resolves at all, which is what a NULL matrix entry no longer says.
 * This mirrors the dispatch order in cpu_step exactly. */
bool cpu_probe_instruction(system_t *sys, uint32_t insn, const char **name) {    /* Mirrors cpu_step.  An extension is a borrowed function code carrying the
     * unassigned operand form k = 3, k" = 1, at every ring. */
    uint8_t opcode = (uint8_t)INSN_CARD_VALUE(insn);
    if (INSN_K(insn) == K_FURTHER && INSN_KDOUBLE(insn) == K2_UNASSIGNED &&
        g_opcode_extensions[opcode]) {
        if (name) *name = g_opcode_extension_names[opcode];
        return true;
    }
    const shared_opcode_t *sh = g_shared_by_opcode[opcode];
    if (sh) {
        uint8_t idx = shared_subop_index(sys, sh, insn);
        if (idx >= sh->count || !sh->handler[idx]) {
            if (name) *name = NULL;
            return false;
        }
        if (name) *name = sh->names[idx];
        return true;
    }
    const char *fmt_name;
    void (*handler)(system_t *, uint8_t, uint32_t);
    switch (g_insn_type[opcode]) {
        case INSN_TYPE_SECONDARY:
            fmt_name = "secondary"; handler = g_opcode_matrix_secondary[opcode]; break;
        case INSN_TYPE_TERTIARY:
            fmt_name = "tertiary";  handler = g_opcode_matrix_tertiary[opcode];  break;
        case INSN_TYPE_PRIMARY:
            fmt_name = "primary";   handler = g_opcode_matrix_primary[opcode];   break;
        default:
            if (name) *name = NULL;
            return false;
    }
    if (!handler) {
        if (name) *name = NULL;
        return false;
    }
    if (name) *name = fmt_name;
    return true;
}

/* SFL_card.pdf p.7: the function code is 7 bits, and the card prints it as
 * two hex digits with a trailing zero - so the printed value is always even
 * and the low bit of the leading byte of an instruction word belongs to k,
 * not to the code.  Given a 7-bit function code, report whether the card
 * actually defines it: a code with no OP_* entry is either spare or one of
 * the emulator's own extensions, which is exactly the distinction a
 * disassembler needs. */
/* True if the opcode owns a slot in g_shared_opcodes, i.e. it carries more
 * than one instruction and cpu_step must resolve it before the flat matrix. */
/* Counts the Order Code function codes that resolve to a handler and returns
 * that total.  Both out-params are ASSIGNED, not accumulated: the old version
 * only ever incremented *out_unresolved, so a clean run left the caller's
 * initialiser in place and a caller that pre-set it to zero reported every
 * unassigned code as unresolved.  The audit covers the type table, the three
 * matrices and the extension table, because cpu_step consults all of them. */
/* SFL_card.pdf p.7: the function code is 7 bits, and the card prints it as
 * two hex digits with a trailing zero - so the printed value is always even
 * and the low bit of the leading byte of an instruction word belongs to k,
 * not to the code.  Given a 7-bit function code, report whether the card
 * actually defines it: a code with no OP_* entry is either spare or one of
 * the emulator's own extensions, which is exactly the distinction a
 * disassembler needs. */
/* Build the word for an emulator extension.  The extension borrows a real
 * function code and is marked by the UNASSIGNED operand form k = 3, k" = 1, so
 *
 *      (code >> 1) << 25 | 3 << 23 | k' << 21 | 1 << 18 | N
 *
 * with the code shifted back because the OP_* value is the PRINTED card value
 * (the 7-bit code with the low bit of the second character implied zero).
 * Exported so the assembler, the demo and the tests all emit the same word. */
uint32_t cpu_extension_word(uint8_t ext_code, uint16_t n, uint8_t kprime) {
    return ((uint32_t)(ext_code >> 1) << 25) | (3u << 23) |
           ((uint32_t)(kprime & 0x3) << 21) | ((uint32_t)K2_UNASSIGNED << 18) | n;
}

bool cpu_opcode_is_sfl(uint8_t function_code) {
    uint8_t code = (uint8_t)((function_code & 0x7F) << 1);
    return g_shared_by_opcode[code] != NULL || g_insn_type[code] != INSN_TYPE_NONE;
}

/* True if the opcode owns a slot in g_shared_opcodes, i.e. it carries more
 * than one instruction and cpu_step must resolve it before the flat matrix. */
bool cpu_opcode_is_shared(uint8_t opcode) {
    return g_shared_by_opcode[opcode] != NULL;
}

/* Counts the card function codes that resolve to a handler and returns that
 * total.  Both out-params are ASSIGNED, not accumulated: the old version only
 * ever incremented *out_unresolved, so a clean run left the caller's
 * initialiser in place and a caller that pre-set it to zero reported every
 * unassigned code as unresolved.  The audit now covers all three matrices and
 * the extension table, because cpu_step consults all of them. */
uint32_t cpu_opcode_audit(uint32_t *out_unresolved, uint32_t *out_shared) {
    uint32_t resolved = 0, shared = 0, unresolved = 0;
    for (int o = 0; o < 256; o++) {
        if (g_shared_by_opcode[o]) {
            shared++;
            for (uint8_t i = 0; i < g_shared_by_opcode[o]->count; i++) {
                if (g_shared_by_opcode[o]->handler[i]) resolved++; else unresolved++;
            }
        } else if (g_opcode_matrix_primary[o]) {
            resolved++;
        } else if (g_opcode_matrix_secondary[o]) {
            resolved++;
        } else if (g_opcode_matrix_tertiary[o]) {
            resolved++;
        } else if (o & 0x01) {
            /* an odd card value cannot exist: the code is 7 bits, so only even
             * values are real.  Odd slots are the k = 1 / k = 3 forms of the
             * card value below and need no entry of their own. */
        } else {
            unresolved++;
        }
    }
    *out_unresolved = unresolved;
    *out_shared = shared;
    return resolved;
}

/* Retire one instruction: clear a D bit that was armed BEFORE it and that it did
 * not consume, then advance PC unless the instruction claimed it.
 *
 * All three dispatch paths go through here.  The extension path and the
 * shared-opcode path used to return early with their own copies of the advance
 * and skip this, so the D bit survived an instruction too long whenever the
 * instruction after ESEX was one of the fourteen emulator extensions or a
 * PRCL/DIAG.  That is observable: 6.10 makes the bit one-shot, and the
 * instruction after that takes its store-indirect descriptor from DR instead of
 * from store (cpu_desc_from_store_or_dr), writing to the wrong cell with no
 * fault.  One copy of the epilogue is also the only way this cannot regress the
 * next time a path is added.
 *
 * `d_armed_before` is latched before the instruction ran, so an instruction that
 * ARMS the bit (ESEX) is not undone here. */
static inline void cpu_retire(system_t *sys, bool d_armed_before, uint32_t insn_len)
{
    if (d_armed_before && (sys->cpu->PSR & PSR_D))
        sys->cpu->PSR &= ~PSR_D;
    /* The instruction faulted and a steered handler was entered: whatever the instruction's own epilogue did to SF
     * (ASF, a push through .T, ...) was meant for the stack it was running on, not the handler's. */
    if (g_trap_sf_valid) {
        /* Likewise PC: a jump whose own access faulted must not move the handler's entry point. */
        if (g_trap_seq != g_insn_trap_seq0) { sys->cpu->SF = g_trap_sf; sys->cpu->PC = g_trap_pc; }
        g_trap_sf_valid = false;
    }
    g_insn_active = false;
    if (!sys->cpu->pc_written) sys->cpu->PC += insn_len;
    sys->master_beats += 1;
    sys->perf.total_instructions += 1;
}

/* A steered interrupt (IST) is a forced procedure call, not a nested fault.  Its handler may leave by an
 * ordinary jump (CHOPSUPE's NOTRUNK does `->NEXT`), so no IRET ever gives back the trap_depth that
 * cpu_raise_trap took, and after CPU_MAX_TRAP_DEPTH of them the machine was declared dead.  The count is
 * returned here, at the start of the next step, rather than inside cpu_raise_trap, because the instruction
 * handlers test trap_depth to learn that a trap was taken while they ran. */
/* The interval timer.  IT is a countdown in units of COM_ITINT (8) microseconds, per process (ACT loads it from the context).
 * A microsecond is taken as two beats, so one IT tick is 16 beats.  The interrupt (class 6) is raised when IT runs out. */
static uint64_t g_it_beats_last;
static void cpu_it_poll(system_t *sys)
{
    const uint64_t b = sys->master_beats;
    if (b < g_it_beats_last + 16u) { if (b < g_it_beats_last) g_it_beats_last = b; return; }
    const uint64_t ticks = (b - g_it_beats_last) / 16u;
    g_it_beats_last += ticks * 16u;
    uint32_t it = sys->cpu->IT;
    if (it == 0u) return;
    if (it > ticks) { sys->cpu->IT = it - (uint32_t)ticks; return; }
    sys->cpu->IT = 0u;
    cpu_raise_interrupt(sys, INT_PRIO_TIMER);
}
void cpu_step(system_t *sys) {
    cpu_it_poll(sys);
    { static uint64_t gpc_poll_at; if (sys->master_beats >= gpc_poll_at) { gpc_poll_at = sys->master_beats + 20000u; gpc_host_poll(sys); scu1_poll(sys); gpc_fep_poll(sys); gpc_tape_poll(sys); gpc_card_poll(sys); } }
    if (sys->cpu->halted) return;
    if (g_credit_armed) {
        /* the instruction after the steered entry completed without a trap: the handler is entered */
        g_credit_armed = false;
        if (sys->cpu->trap_depth > 0) sys->cpu->trap_depth--;
    }
    if (g_steered_depth_credit) {
        g_steered_depth_credit = false;
        g_credit_armed = true;
    }
    /* IDLE 4E suspends sequencing until an interrupt: the fetch is skipped
     * but the machine is otherwise running. */
    if (sys->cpu->idle && !cpu_has_unmasked_pending(sys)) { sys->master_beats += 64u;   /* idle time passes: the IT register counts it */
        clock_tick(sys); { static unsigned zi; if ((++zi & 0x3FFu) == 0u) rtc_z_poll(sys); } return; }
    sys->cpu->idle = false;
    clock_tick(sys);
    { static unsigned zc; if ((++zc & 0x3FFu) == 0u) rtc_z_poll(sys); }
    /* gpc_net_poll makes host system calls (accept, read): once per instruction they dominated the run time */
    { static unsigned nc; if ((nc++ & 0x3FFu) == 0u) gpc_net_poll(sys); }
    scheduler_process(sys);
    dcu2_process_pending(sys);
    gpc_process_pending(sys);
    cpu_arbitrate_interrupts(sys);
    uint32_t pc = sys->cpu->PC;
    sys->cpu->pc_written = false;

    /* One translation for the whole instruction word, with EXEC permission.
     * If the fetch faults the trap has already been taken and the PC may have
     * moved to a handler — the faulting instruction must not retire. */
    uint32_t insn;
    if (!mem_fetch32(sys, pc, &insn)) return;
    sys->cpu->insn = insn;   /* visible during decode so cpu_indirect_item can gate DR on the opcode */

    /* The function code is the first 7 bits and the operand the other 9 or 25
     * (PSD 2.5.1 6.1: "In all formats the first 7 bits specify the function
     * code, the remaining 9 or 25 bits the operand").  The card prints the code
     * as two hex digits with the low bit of the second implied zero, so the
     * leading byte is the printed code with k's high bit ORed in; masking bit 0
     * off always recovers the code. */
    uint8_t opcode   = (uint8_t)INSN_CARD_VALUE(insn);
    uint8_t k        = (uint8_t)INSN_K(insn);
    /* The type comes from the function code, not from k (Order Code 1.5, and
     * PSD 2.5.1 6.1: "The format is determined from the function code"). */
    insn_type_t type = g_insn_type[opcode];

    /* INSTRUCTION LENGTH.  PSD 2.5.1 6.1: "the instruction length [is
     * determined] from the operand part of the instruction".  For the primary
     * and tertiary formats that is k": Order Code 1.8, "It also determines
     * whether the instruction length is 16 or 32 bits ... k" = 0-5 select a
     * 32-bit function, k" = 6 or 7 a 16-bit one".  The secondary format has its
     * own length field q (PSD 6.3.3: q = 0 sixteen-bit, q = 1 thirty-two-bit).
     *
     * The fetch reads 32 bits unconditionally, which is safe because PC is
     * halfword aligned and PSD 5.1 guarantees no instruction straddles a code
     * segment boundary; a 16-bit function simply has its second halfword
     * ignored.  SFL_manual (TR 6413) chapter 15 records "length 16 or 32 bits"
     * for most functions and 16 bits only for EXIT 38, ESEX 3A, COMA 98,
     * CHOV B4 and CDEC EE.
     */
    bool insn_is32 = cpu_insn_is32(type, insn);
    uint32_t insn_len = insn_is32 ? 4u : 2u;

    /* There is NO register field in the instruction word, and this line used to
     * invent one.  A 32-bit function is
     *     function 7 | k 2 | k' 2 | k" 3 | N 18   (bits 31..0)
     * (PSD 2.5.1 6.1: "the first 7 bits specify the function code, the
     * remaining 9 or 25 bits the operand"; 7+2+2+3+18 is 32 exactly, and
     * tools/emas_asm.py enc32 builds precisely this).  So there is no spare
     * byte at bits 23-16: those bits are k" (20-18), k' (22-21), k (23) and
     * the top of N (17-16).  The old `(insn >> 16) & 0xFF` therefore handed
     * every handler a value assembled out of the instruction's own
     * operand-address fields -- `LSS (LNB+4)` has k"=2, so bit 19 is set and
     * reg came out 8, and the load stored the accumulator into SF.
     *
     * Nothing needed it: the destination of a load or store is fixed by its
     * OPCODE, not encoded -- SFL.md 5.1 `L` "ACC' = OP", 5.2 `LSS`/`LSD`/`LSQ`
     * "ACC' = OP", 5.3 `ST` "OP = ACC", 7.1 `LB` "B' = OP", 8.1 `LD`
     * "DR' = OP", 9.14 `ICP` "ACC = OP".  op_lb, op_adb, op_iad, op_isb,
     * op_uad and op_inc already ignored reg and named the register, and the
     * seven handlers that did use it have been changed to match.  reg is
     * therefore 0 throughout, which is the ACC. */
    uint8_t  reg     = 0;
    /* The operand handed to a handler is the N field.  It was cut to 16 bits
     * here, which is where the truncation actually happened -- every handler
     * inherited a value that could never carry bits 16-17.  Keep all 18. */
    /* A LONG instruction's N is word bits 17-0; a SHORT one's is word bits 22-16.
     *
     * The short case read bits 6-0 of the WORD, which for a 16-bit instruction is the
     * LOW halfword -- the next instruction.  So every short-form operand was the low
     * 7 bits of whatever followed it.  fig 5's layout is `function 7 | k 2 | n 7` with
     * the instruction left-justified, so n is the operand field's bits 2-8, and
     * imp8004.imp:1794 packs it as `(K&1)<<7 ! N&127` into the SECOND byte -- word
     * bits 23-16 -- which is the same place. */
    uint32_t operand = insn_is32 ? (uint32_t)(insn & 0x3FFFFu)
                                  : ((insn >> 16) & 0x7Fu);
     if (!insn_is32) k = (uint8_t)INSN_K16(insn);
      /* Latch the format before the decode: only PRIMARY carries k/k'/k", so a
      * form-specific path must be able to tell which format it is looking at. */
     sys->cpu->insn_type = (uint8_t)type;
     /* Per-INSTRUCTION state, cleared HERE rather than in the decoder, where a second
      * decode of the same word would wipe it. */
     sys->cpu->is_operand_valid = false;
     sys->cpu->bound_fault = false;
     /* The `.T` (k" = 6) operand forms name the top of the stack, which is derived from SF
      * rather than held in a register: a load reads the item(s) below SF and SF falls first,
      * a store takes the free slot at SF (its handler raises SF afterwards), and an indirect
      * form finds its descriptor in the two words below SF.  cpu.TOS is set to that address
      * here for the decoder; the handlers that manage the form themselves (ASF, J, ESEX, RALN)
      * are given the top item's address and move SF themselves. */
     g_insn_trap_seq0 = g_trap_seq; g_trap_sf_valid = false; g_insn_active = true;
     const uint32_t sf_before = sys->cpu->SF;
     uint32_t tos_pop = 0;
     {
         uint32_t tos_addr = sf_before - 4u;
         if (type == INSN_TYPE_PRIMARY && INSN_K(insn) == K_FURTHER && INSN_KDOUBLE(insn) == 6 &&
             !cpu_op_tos_self_managed(opcode)) {
             if (INSN_KPRIME(insn) >= 2)       { tos_addr = sf_before - 8u; tos_pop = 8u; }
             else if (INSN_KPRIME(insn) == 1)  { tos_addr = sf_before - 4u; tos_pop = 4u; }    /* (DR+TOS): a modifier */
             else if (cpu_op_is_store(opcode)) { tos_addr = sf_before; }
             else { tos_pop = 4u * cpu_op_operand_words(sys, opcode); tos_addr = sf_before - tos_pop; }
         }
         sys->cpu->TOS = tos_addr;
     }
     /* Decode the operand address form (Order Code 1.8). */
     uint32_t eff_addr = 0;
     /* Store-to-store (secondary) instructions name no operand: their k'/k" bits are not an
      * address form, and decoding them as one fetched an indirect descriptor into DR. */
     addr_form_t addr_form = (type == INSN_TYPE_SECONDARY) ? ADDR_UNASSIGNED
         : cpu_decode_operand(sys, insn,
                              (uint8_t)INSN_KPRIME(insn),
                              (uint8_t)INSN_KDOUBLE(insn),
                              &eff_addr);
     if (tos_pop) sys->cpu->SF = sf_before - tos_pop;
     g_insn_sf_before = sf_before; g_insn_tos_pop = tos_pop;
     /* A bound-check fault raised inside the decode (PSD 8.1) suppresses the
      * instruction: dispatching it would perform the access the check just
      * refused, and raising the trap from the decode would leave the handler
      * using the address.  The stack move a `.T` operand made is undone too. */
     /* An interrupt taken WHILE decoding (an indirect descriptor or `((X)+B)` item that is not in store) has already
      * switched stacks and claimed PC: the instruction must not run on, or it faults again inside the handler. */
     if (g_trap_seq != g_insn_trap_seq0) return;
     if (sys->cpu->bound_fault) {
         sys->cpu->SF = sf_before;
         PE_NOTE(PE_BOUND);
         cpu_raise_trap(sys, VECT_PROGRAM_TRAP, pc);
         return;
     }
     /* Published for the handler: this is the address the operand form names,
      * and until it was, every (LNB+N), (PC+N) and ((XNB+N)) operand was being
      * used as a literal.  See insn_operand_addr(). */
     sys->cpu->insn_addr  = eff_addr;
     sys->cpu->insn_form  = addr_form;
    /* The conditional-jump mask lives at bits 21-24 of a 32-bit tertiary word
     * (imp8004.imp: INSTRN=JCODE<<24!(MASK&15)<<21).  op_jcc/op_jat/op_jaf read
     * it from here; their `operand` argument is only the low 16 bits of the
     * word, so the 18-bit destination has to come from insn_addr as well. */
     sys->cpu->insn_mask  = (insn >> 21) & 0xF;
     /* The raw N, and the raw k" alongside it.  A conditional jump needs both
      * rather than insn_addr: its mask sits in bits 21-24, exactly where the
      * k/k'/k" addressing fields live, so cpu_decode_operand has no valid form
      * to read and the jump's destination is simply the 18-bit N.  The k"
      * matters too: k" = 0 is the RELATIVE form, a signed half-word count
      * added to PC (PSD 6.3.2 note (vi)), and any other k" is an absolute
      * code address.  Which of the two a taken jump does is not decidable
      * from N alone -- 0x30 read as a displacement is +48 half-words, read as
      * an address is byte 48. */
     /* The N FIELD, which sits in a different halfword for a short instruction --
      * word bits 17-0 for a long one, 22-16 for a short one, the same places
      * `operand` is taken from above.  This read bits 17-0 either way, so a short
      * form's N was the low halfword again. */
     sys->cpu->insn_n     = insn_is32 ? (insn & 0x3FFFFu)
                                      : ((insn >> 16) & 0x7Fu);
     sys->cpu->insn_short = !insn_is32;
     sys->cpu->insn       = insn;          /* the secondary functions need all of it */
    /* The D bit is transient: Order Code 6.10 calls it "set by escape exit, reset by
     * the NEXT instruction".  Latched here, before the instruction runs, so that the
     * clear below can distinguish "armed before, still set after" -- i.e. armed by
     * this very instruction, as ESEX does -- from "armed before and not consumed".
     * Clearing unconditionally at the end would erase ESEX's own set. */
    bool d_armed_before = (sys->cpu->PSR & PSR_D) != 0;
     sys->cpu->insn_kdouble = (uint8_t)INSN_KDOUBLE(insn);
     /* Two privilege tiers, not three: the three instruction types all index
      * the same threshold table. */
     uint8_t format_q = (type == INSN_TYPE_SECONDARY) ? 1 : 0;

    /* The extension is resolved first and given its OWN privilege threshold:
     * it borrows a real function code, so cpu_opcode_required_ring() would
     * answer for the real instruction instead. */
    void (*ext)(system_t *, uint8_t, uint32_t) = NULL;
    if (k == K_FURTHER && INSN_KDOUBLE(insn) == K2_UNASSIGNED)
        ext = g_opcode_extensions[opcode];
    if (ext || cpu_opcode_required_ring(opcode, format_q) < ACR_RING_ANY) {
        uint8_t required_ring = ext ? g_extension_required_ring[opcode]
                                    : cpu_opcode_required_ring(opcode, format_q);
        /* Privilege is the PRIV bit of the PSR (Order Code 9.1: "PRIV must be set"), which a process
         * state loads from word 1 -- CHOPFIX starts CHOPSUPE with X'00140001', ACR 1 and PRIV 1.  A
         * process at ring 0 is privileged as before; the ring alone was the whole test. */
        if (cpu_get_acr(sys) > required_ring && !(sys->cpu->PSR & PSR_PRIV)) {
            sys->cpu->acr_fault_kind = ACR_FAULT_PRIVILEGED;
            printf("[OCP] Privileged opcode 0x%02X requires ring %d, executed at ring %d (PC 0x%08X)\n",
                   opcode, required_ring, cpu_get_acr(sys), pc);
            cpu_raise_trap(sys, VECT_ACR_VIOLATION, pc);
            return;
        }
    }
    if (ext) {
        ext(sys, (uint8_t)((reg & 0x3F) | (k << 6)), operand);
        cpu_retire(sys, d_armed_before, insn_len);
        return;
    }

    /* Two-stage decode: a shared opcode owns its own ring decision, so it is
     * resolved before the flat matrix and before the generic format routing
     * below. */
    const shared_opcode_t *sh = g_shared_by_opcode[opcode];
    if (sh) {
        uint8_t idx = shared_subop_index(sys, sh, insn);
        void (*handler)(system_t *, uint8_t, uint32_t) =
            (idx < sh->count) ? sh->handler[idx] : NULL;
        if (!handler) {
            printf("[OCP] Opcode 0x%02X sub-op %u is not a defined instruction (PC 0x%08X)\n",
                   opcode, idx, pc);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, pc);
            return;
        }
        handler(sys, (uint8_t)((reg & 0x3F) | (k << 6)), operand);
        cpu_retire(sys, d_armed_before, insn_len);
        return;
    }

    void (*handler)(system_t *, uint8_t, uint32_t) = NULL;
    const char *fmt_name = "unassigned";
    switch (type) {
        case INSN_TYPE_PRIMARY:
            handler = g_opcode_matrix_primary[opcode];
            fmt_name = "primary";
            break;
        case INSN_TYPE_SECONDARY:
            handler = g_opcode_matrix_secondary[opcode];
            fmt_name = "secondary";
            break;
        case INSN_TYPE_TERTIARY:
            handler = g_opcode_matrix_tertiary[opcode];
            fmt_name = "tertiary";
            break;
        default:
            /* Unassigned function code.  Order Code 1.4 leaves 126 of the 128
             * codes assigned, so this is reachable, and it is a program error
             * (12.0 "Instruction function is illegal or unassigned") rather
             * than something to guess at. */
            printf("[CPU] Illegal opcode 0x%02X at 0x%08X — unassigned function code, trapping to VECT_PROGRAM_TRAP\n",
                   opcode, pc);
            cpu_raise_trap(sys, VECT_PROGRAM_TRAP, pc);
            return;
    }
    if (!handler) {
        /* The code is assigned and typed, but this emulator has no handler
         * for it yet.  Trapping is still better than calling through NULL. */
        printf("[CPU] Opcode 0x%02X (%s) at 0x%08X is not implemented — trapping to VECT_PROGRAM_TRAP\n",
               opcode, fmt_name, pc);
        cpu_raise_trap(sys, VECT_PROGRAM_TRAP, pc);
        return;
    }
    /* k occupies the top 2 bits of byte 1, so passing the operand form down
     * with the rest of that byte keeps the information the old format-based
     * decode used to carry. */
    handler(sys, (uint8_t)((reg & 0x3F) | (k << 6)), operand);

    /* The D bit's unconditional reset, at the end of the cycle so that it covers an
     * instruction which did NOT consume an indirect operand -- 6.10 calls it "reset
     * by the next instruction", and a direct instruction after ESEX must still clear
     * it rather than let it latch on to the instruction after that.  The latch was
     * taken BEFORE the instruction ran, so an instruction that ARMS the bit (ESEX)
     * is not undone here. */
    cpu_retire(sys, d_armed_before, insn_len);
}

uint32_t cpu_get_pc(system_t *sys) { return sys->cpu->PC; }
void cpu_set_pc(system_t *sys, uint32_t pc) { sys->cpu->PC = pc; }
/* Peripheral and clock interrupts are taken by OCP 0 (the OCP the SAC routes them to), whichever OCP is running now. */
void cpu_raise_interrupt(system_t *sys, uint8_t priority) { sys->cpus[0].pending_interrupts |= (1U << priority); }


/* ---- Second OCP -------------------------------------------------------------------------------------------------
 * OCPs are run one after the other on one host thread, a slice of beats each, so a run is reproducible (with
 * VME_RTC_BEAT_NS).  A context switch happens between instructions and swaps everything that belongs to one OCP:
 * its cpu_state_t (a pointer change), the TLB, the VM table and current VM index, the image-store block 0 lines, the
 * slave descriptor cache (mem.c) and the per-OCP step state kept in file statics above. */
typedef struct {
    bool credit_armed, steered_depth_credit, insn_active, is_read_trapped, pe_noted, ist_flat_taken;
    uint32_t pe_param, opva, current_vm_index, ocp_characteristics;
    uint64_t it_beats_last;
    tlb_entry_t tlb[TLB_ENTRIES];
    vm_control_block_t vm_table[MAX_VM_TABLE];
    ocp_block_t ocp;
    img_sub63_t img63;
    bool valid;
} ocp_ctx_t;
static ocp_ctx_t g_ocp_ctx[MAX_OCPS];
static uint64_t g_slice_end;
static uint64_t ocp_slice_beats(void)      /* VME_OCP_SLICE=n beats per OCP turn (default 4000) */
{
    static uint64_t v;
    if (!v) { const char *e = getenv("VME_OCP_SLICE"); v = (e && *e) ? strtoull(e, NULL, 10) : 4000u; if (!v) v = 4000u; }
    return v;
}

static void ocp_ctx_save(system_t *sys, ocp_ctx_t *c)
{
    c->credit_armed = g_credit_armed; c->steered_depth_credit = g_steered_depth_credit; c->insn_active = g_insn_active;
    c->is_read_trapped = g_is_read_trapped; c->pe_noted = g_pe_noted; c->ist_flat_taken = g_ist_flat_taken;
    c->pe_param = g_pe_param; c->opva = g_opva; c->it_beats_last = g_it_beats_last;
    c->current_vm_index = sys->current_vm_index; c->ocp_characteristics = sys->ocp_characteristics;
    memcpy(c->tlb, sys->tlb, sizeof c->tlb); memcpy(c->vm_table, sys->vm_table, sizeof c->vm_table);
    c->ocp = sys->ocp; c->img63 = sys->img63; c->valid = true;
}
static void ocp_ctx_load(system_t *sys, const ocp_ctx_t *c)
{
    g_credit_armed = c->credit_armed; g_steered_depth_credit = c->steered_depth_credit; g_insn_active = c->insn_active;
    g_is_read_trapped = c->is_read_trapped; g_pe_noted = c->pe_noted; g_ist_flat_taken = c->ist_flat_taken;
    g_pe_param = c->pe_param; g_opva = c->opva; g_it_beats_last = c->it_beats_last;
    sys->current_vm_index = c->current_vm_index; sys->ocp_characteristics = c->ocp_characteristics;
    memcpy(sys->tlb, c->tlb, sizeof sys->tlb); memcpy(sys->vm_table, c->vm_table, sizeof sys->vm_table);
    sys->ocp = c->ocp; sys->img63 = c->img63;
}

void system_select_ocp(system_t *sys, unsigned n)
{
    if (n >= MAX_OCPS) n = 0;
    if (n == sys->cur_ocp) { sys->cpu = &sys->cpus[n]; return; }
    ocp_ctx_save(sys, &g_ocp_ctx[sys->cur_ocp]);
    ocp_ctx_load(sys, &g_ocp_ctx[n]);
    sys->cur_ocp = n;
    sys->cpu = &sys->cpus[n];
    mem_select_ocp(n);
}

/* The remote IPL command: dboot22s (dual path) writes it to 42P0nnnn (P2/P3: 42006012 = X'100'; P4: 42000000/1 =
 * X'20000000') after storing OOENTRY as the PC of its own IPL state block (real words 32-51).  The other OCP starts
 * from that state block exactly as OCP 0 did (cpu_bootstrap_psd_93). */
static bool cpu_remote_ipl_write(system_t *sys, uint32_t n, uint32_t val)
{
    if ((val != 0x100u && val != 0x20000000u) || sys->ocps_configured < 2u || sys->ocps_running >= 2u) return true;
    const unsigned me = sys->cur_ocp;
    /* Start from a copy of the starting OCP's CPU state: fields cpu_init and the supervisor's earlier image-store writes set up
     * (trap stack, tables) are not zero.  The registers are then loaded from the restart state, and the transient state cleared. */
    sys->cpus[1] = sys->cpus[me];
    sys->cpus[1].ocp_port = sys->cpus[me].ocp_port ^ 1u;       /* the paired SCU/SAC port: SSR's processor identity and the IST segment (8192 + port) */
    sys->cpus[1].pending_interrupts = 0; sys->cpus[1].trap_depth = 0; sys->cpus[1].idle = false; sys->cpus[1].halted = false;
    ocp_ctx_save(sys, &g_ocp_ctx[me]);
    g_ocp_ctx[1] = g_ocp_ctx[me];                 /* the same image-store block 0 and a clean TLB/VM state to start */
    memset(g_ocp_ctx[1].tlb, 0, sizeof g_ocp_ctx[1].tlb);
    g_ocp_ctx[1].credit_armed = g_ocp_ctx[1].steered_depth_credit = g_ocp_ctx[1].insn_active = false;
    g_ocp_ctx[1].is_read_trapped = false; g_ocp_ctx[1].it_beats_last = sys->master_beats;
    ocp_ctx_load(sys, &g_ocp_ctx[1]);
    sys->cur_ocp = 1; sys->cpu = &sys->cpus[1]; mem_select_ocp(1);
    if ((n >> 24) == 0x40u) {
        cpu_load_registers_from_real_32(sys);   /* S series: the restart registers only; the OCP keeps its tables */
        sys->cpu->SSN = (sys->cpu->LNB >> 18) & CPU_SSN_FIELD_MASK;   /* as Activate: the SSN is the stack segment LNB names */
    }
    else cpu_bootstrap_psd_93(sys);                                    /* P series: the IPL state block, tables included */
    sys->cpu->halted = false;
    fprintf(stderr, "[OCP1] remote IPL (write %08X = %08X): started at PC=%08X beat=%llu\n", n, val, sys->cpu->PC,
            (unsigned long long)sys->master_beats);
    ocp_ctx_save(sys, &g_ocp_ctx[1]);
    ocp_ctx_load(sys, &g_ocp_ctx[me]);
    sys->cur_ocp = me; sys->cpu = &sys->cpus[me]; mem_select_ocp(me);
    sys->ocps_running = 2u;
    g_slice_end = sys->master_beats + ocp_slice_beats();
    return true;
}

void system_step(system_t *sys)
{
    /* A halted OCP uses no beats, so its slice would never end: hand over at once. */
    if (sys->ocps_running > 1u && (sys->master_beats >= g_slice_end || sys->cpu->halted)) {
        system_select_ocp(sys, (sys->cur_ocp + 1u) % sys->ocps_running);
        g_slice_end = sys->master_beats + ocp_slice_beats();
    }
    if (sys->cur_ocp == 1u && getenv("VME_OCP1_TRACE")) {
        static unsigned n1;
        const uint32_t pc0 = sys->cpu->PC, lnb0 = sys->cpu->LNB, b0 = sys->cpu->B, acc0 = sys->cpu->ACC;
        cpu_step(sys);
        if (n1++ < (unsigned)strtoul(getenv("VME_OCP1_TRACE"), NULL, 10))
            fprintf(stderr, "[OCP1] %2u PC=%08X insn=%08X LNB=%08X ACC=%08X B=%08X -> PC=%08X\n", n1, pc0, sys->cpu->insn, lnb0, acc0, b0, sys->cpu->PC);
        return;
    }
    cpu_step(sys);
}


/* The register file of the OCP on SCU port `port` (the running OCP's is sys->ocp, a stopped one's is in its saved context). */
static uint32_t *ocp_reg_by_port(system_t *sys, uint32_t port, uint32_t line)
{
    if (line >= 0x25u) return NULL;
    for (unsigned i = 0; i < sys->ocps_running && i < MAX_OCPS; i++) {
        if ((sys->cpus[i].ocp_port & 3u) != (port & 3u)) continue;
        return (i == sys->cur_ocp) ? &sys->ocp.reg[line] : &g_ocp_ctx[i].ocp.reg[line];
    }
    return NULL;
}
