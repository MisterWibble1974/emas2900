/*
 * THIS FILE DOES NOT COMPILE AND IS NOT BUILT.  Read it as a specification of
 * what someone wanted checked, not as tests that run.
 *
 * It is not in the Makefile -- `grep -n cpu_instruction_test Makefile` returns
 * nothing -- so it has never been executed.  It cannot be compiled either: it
 * includes "cpu.h" and "memory.h", and src/include/ contains only vme.h,
 * the active emulator headers.
 *
 * The API it is written against does not exist.  It calls
 *
 *     cpu_dispatch(&g_ocp, instruction)
 *
 * with a flat 16-bit `instruction` word and reads results out of
 * `g_ocp.regs.pc`, `.acc` and friends.  The real machine has neither: dispatch
 * is `cpu_step(system_t *)` on a 32-bit word fetched from memory, the
 * registers are `sys->cpu->PC` / `.ACC` / ..., and the primary format is 32 bits
 * with k" = 0..5 (`L 0x60` is 0x61800000, not 0x6005).  So this is not a
 * mechanical port -- every check has to plant a word in memory, set the
 * machine up, step, and compare, and the 16-bit word each check passes in
 * encodes the wrong instruction.
 *
 * Two of its expectations encode a machine this one does not have.  `check_l`
 * treats "PC changed" as a FAILURE, which is a statement about a model where
 * the PC is not advanced by the instruction; on this machine PC is advanced by
 * the dispatcher (`if (sys->cpu->PC == pc) sys->cpu->PC += insn_len`), so a check
 * written that way would fail on a correct implementation.
 *
 * WHAT IS WORTH KEEPING: this is the only file in the tree that names
 * `check_iad`, `check_isb`, `check_irdv` and `check_imdv` for the arithmetic
 * group, and those handlers are the ones the audit found to bypass
 * `arith_operand()` -- `IAD`, `ISB` and `ICP` resolve their operand through the
 * address form and the other thirteen compare against a raw 18-bit field
 * truncated to 16 bits (`src/cpu.c`, and B6 in AUDIT_2026-09-30.md).  The
 * coverage that would catch that does not exist yet, and this file is the
 * closest thing to a specification of it.
 *
 * What has been fixed here, so that a future port does not inherit them:
 *
 *   * Seven `check_smoke` name/word pairings were wrong -- the name and the
 *     word disagreed, so each was asserting a different opcode from the one it
 *     named.  DAD 0xB005 was MVL, DSB 0xB205 was MV, DMY 0xBA05 was RDV, RDV
 *     0xB805 was FIX, FIX 0xF005 was RAD, and two named mnemonics that do not
 *     exist at all: DROV is DRDV (0x9C, SFL.md 11.4) and LUB is LB (0x7A).
 *     All fourteen are now right; every `check_smoke` name agrees with the
 *     OP_ constant in src/include/vme.h.
 *   * The twenty-six unconditional `printf("...: PASS")` lines are gone.  They
 *     ran after the failure count, printed on failing runs, and named things
 *     the file does not test.
 *
 * It is kept rather than deleted because the arithmetic checks are worth
 * rewriting, and a rewrite is easier with the intent in front of you.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static unsigned failures;

static void check_l(uint16_t instruction, uint64_t expected)
{
    uint32_t pc = 0x1234;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = 0;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "L 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "L 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "L 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_iad(uint16_t instruction, uint64_t initial,
                      uint64_t expected)
{
    uint32_t pc = 0x2345;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "IAD 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "IAD 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "IAD 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_isb(uint16_t instruction, uint64_t initial,
                      uint64_t expected)
{
    uint32_t pc = 0x3456;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "ISB 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "ISB 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "ISB 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_irsb(uint16_t instruction, uint64_t initial,
                       uint64_t expected)
{
    uint32_t pc = 0x4567;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "IRSB 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "IRSB 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "IRSB 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_imy(uint16_t instruction, uint64_t initial,
                      uint64_t expected)
{
    uint32_t pc = 0x5678;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "IMY 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "IMY 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "IMY 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_imyd(uint16_t instruction, uint64_t initial,
                       uint64_t expected)
{
    uint32_t pc = 0x6789;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "IMYD 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "IMYD 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "IMYD 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_idv(uint16_t instruction, uint64_t initial,
                      uint64_t expected)
{
    uint32_t pc = 0x789a;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "IDV 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "IDV 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "IDV 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_irdv(uint16_t instruction, uint64_t initial,
                       uint64_t expected)
{
    uint32_t pc = 0x89ab;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "IRDV 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "IRDV 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "IRDV 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_imdv(uint16_t instruction, uint64_t initial,
                       uint64_t expected)
{
    uint32_t pc = 0x9abc;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "IMDV 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "IMDV 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "IMDV 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_logical(const char *name, uint16_t instruction,
                          uint64_t initial, uint32_t initial_psr,
                          uint64_t expected, uint32_t expected_psr)
{
    uint32_t pc = 0xabcd;

    g_ocp.regs.pc = pc;
    g_ocp.regs.acc = initial;
    g_ocp.regs.psr = initial_psr;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "%s 0x%04x: dispatch failed\n", name, instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.acc != expected) {
        fprintf(stderr, "%s 0x%04x: expected ACC=%llu, got %llu\n",
                name, instruction, (unsigned long long)expected,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.psr != expected_psr) {
        fprintf(stderr, "%s 0x%04x: expected PSR=0x%x, got 0x%x\n",
                name, instruction, expected_psr, g_ocp.regs.psr);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "%s 0x%04x: PC changed from 0x%x to 0x%x\n",
                name, instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_b(uint16_t instruction, uint32_t initial_b,
                    uint64_t initial_acc, uint32_t initial_psr,
                    uint32_t expected_b, uint64_t expected_acc,
                    uint32_t expected_psr)
{
    uint32_t pc = 0xbcde;

    g_ocp.regs.pc = pc;
    g_ocp.regs.b = initial_b;
    g_ocp.regs.acc = initial_acc;
    g_ocp.regs.psr = initial_psr;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "B 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.b != expected_b) {
        fprintf(stderr, "B 0x%04x: expected B=%u, got %u\n",
                instruction, expected_b, g_ocp.regs.b);
        ++failures;
    }

    if (g_ocp.regs.acc != expected_acc) {
        fprintf(stderr, "B 0x%04x: expected ACC=%llu, got %llu\n",
                instruction, (unsigned long long)expected_acc,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.psr != expected_psr) {
        fprintf(stderr, "B 0x%04x: expected PSR=0x%x, got 0x%x\n",
                instruction, expected_psr, g_ocp.regs.psr);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "B 0x%04x: PC changed from 0x%x to 0x%x\n",
                instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_address(const char *name, uint16_t instruction,
                          uint64_t initial_dr, uint64_t initial_acc,
                          uint32_t initial_psr, uint64_t expected_dr,
                          uint64_t expected_acc, uint32_t expected_psr)
{
    uint32_t pc = 0xcdef;

    g_ocp.regs.pc = pc;
    g_ocp.regs.dr = initial_dr;
    g_ocp.regs.acc = initial_acc;
    g_ocp.regs.psr = initial_psr;

    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "%s 0x%04x: dispatch failed\n", name, instruction);
        ++failures;
        return;
    }

    if (g_ocp.regs.dr != expected_dr) {
        fprintf(stderr, "%s 0x%04x: expected DR=%llu, got %llu\n",
                name, instruction, (unsigned long long)expected_dr,
                (unsigned long long)g_ocp.regs.dr);
        ++failures;
    }

    if (g_ocp.regs.acc != expected_acc) {
        fprintf(stderr, "%s 0x%04x: expected ACC=%llu, got %llu\n",
                name, instruction, (unsigned long long)expected_acc,
                (unsigned long long)g_ocp.regs.acc);
        ++failures;
    }

    if (g_ocp.regs.psr != expected_psr) {
        fprintf(stderr, "%s 0x%04x: expected PSR=0x%x, got 0x%x\n",
                name, instruction, expected_psr, g_ocp.regs.psr);
        ++failures;
    }

    if (g_ocp.regs.pc != pc) {
        fprintf(stderr, "%s 0x%04x: PC changed from 0x%x to 0x%x\n",
                name, instruction, pc, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_ctb(uint16_t instruction, uint32_t initial_ctb, uint32_t expected_ctb)
{
    uint32_t pc = 0xdead;
    g_ocp.regs.pc = pc;
    g_ocp.regs.ctb = initial_ctb;
    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "LCT 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }
    if (g_ocp.regs.ctb != expected_ctb) {
        fprintf(stderr, "LCT 0x%04x: expected CTB=%u, got %u\n", instruction, expected_ctb, g_ocp.regs.ctb);
        ++failures;
    }
}

static void check_ttr(uint16_t instruction, uint32_t src, uint32_t dst, uint32_t tbl, uint32_t len, uint8_t expected_byte)
{
    uint32_t pc = 0xdead;
    g_ocp.regs.pc = pc;
    g_ocp.regs.dr = src;
    g_ocp.regs.acc = dst;
    g_ocp.regs.xnb = tbl;
    g_ocp.regs.b = len;
    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "TTR 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }
    uint8_t out = 0;
    uint8_t* p = mem_translate(dst, 0, false);
    if (p) out = p[0];
    if (out != expected_byte) {
        fprintf(stderr, "TTR 0x%04x: expected byte 0x%02x, got 0x%02x\n", instruction, expected_byte, out);
        ++failures;
    }
}

static void check_chov(uint16_t instruction, uint32_t src, uint32_t dst, uint32_t len, uint8_t expected_byte)
{
    uint32_t pc = 0xdead;
    g_ocp.regs.pc = pc;
    g_ocp.regs.dr = src;
    g_ocp.regs.acc = dst;
    g_ocp.regs.b = len;
    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "CHOV 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }
    uint8_t out = 0;
    uint8_t* p = mem_translate(dst, 0, false);
    if (p) out = p[0];
    if (out != expected_byte) {
        fprintf(stderr, "CHOV 0x%04x: expected byte 0x%02x, got 0x%02x\n", instruction, expected_byte, out);
        ++failures;
    }
}

static void check_dr(uint16_t instruction, uint64_t expected_dr)
{
    uint32_t pc = 0xdead;
    g_ocp.regs.pc = pc;
    g_ocp.regs.dr = 0;
    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "DR 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }
    if (g_ocp.regs.dr != expected_dr) {
        fprintf(stderr, "DR 0x%04x: expected DR=0x%llx, got 0x%llx\n", instruction, (unsigned long long)expected_dr, (unsigned long long)g_ocp.regs.dr);
        ++failures;
    }
}

static void check_stct(uint32_t addr, uint32_t value)
{
    uint32_t pc = 0xdead;
    g_ocp.regs.pc = pc;
    g_ocp.regs.dr = addr;
    g_ocp.regs.ctb = value;
    if (cpu_dispatch(&g_ocp, 0x3600) != 0) {
        fprintf(stderr, "STCT dispatch failed\n");
        ++failures;
        return;
    }
    uint32_t out = 0;
    uint8_t* p = mem_translate(addr, 0, false);
    if (p) memcpy(&out, p, 4);
    if (out != value) {
        fprintf(stderr, "STCT: expected 0x%x, got 0x%x\n", value, out);
        ++failures;
    }
}

static void check_stb(uint32_t addr, uint32_t bval)
{
    uint32_t pc = 0xdead;
    g_ocp.regs.pc = pc;
    g_ocp.regs.dr = addr;
    g_ocp.regs.b = bval;
    if (cpu_dispatch(&g_ocp, 0x5A00) != 0) {
        fprintf(stderr, "STB dispatch failed\n");
        ++failures;
        return;
    }
    uint32_t out = 0;
    uint8_t* p = mem_translate(addr, 0, false);
    if (p) memcpy(&out, p, 4);
    if (out != bval) {
        fprintf(stderr, "STB: expected 0x%x, got 0x%x\n", bval, out);
        ++failures;
    }
}

static void check_psr(uint16_t instruction, uint32_t initial_psr, uint32_t expected_psr)
{
    uint32_t pc = 0xdead;
    g_ocp.regs.pc = pc;
    g_ocp.regs.psr = initial_psr;
    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "PSR 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }
    if (g_ocp.regs.psr != expected_psr) {
        fprintf(stderr, "PSR 0x%04x: expected PSR=0x%x, got 0x%x\n", instruction, expected_psr, g_ocp.regs.psr);
        ++failures;
    }
}

static void check_stuh(uint32_t addr, uint64_t acc_val, uint32_t expected)
{
    uint32_t pc = 0xdead;
    g_ocp.regs.pc = pc;
    g_ocp.regs.dr = addr;
    g_ocp.regs.acc = acc_val;
    if (cpu_dispatch(&g_ocp, 0x4A00) != 0) {
        fprintf(stderr, "STUH dispatch failed\n");
        ++failures;
        return;
    }
    uint32_t out = 0;
    uint8_t* p = mem_translate(addr, 0, false);
    if (p) memcpy(&out, p, 4);
    if (out != expected) {
        fprintf(stderr, "STUH: expected 0x%x, got 0x%x\n", expected, out);
        ++failures;
    }
}

static void check_jump(uint16_t instruction, uint32_t initial_psr, uint32_t initial_pc, int32_t delta)
{
    g_ocp.regs.pc = initial_pc;
    g_ocp.regs.psr = initial_psr;
    uint32_t before = g_ocp.regs.pc;
    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "JUMP 0x%04x: dispatch failed\n", instruction);
        ++failures;
        return;
    }
    uint32_t expected = (uint32_t)(before + delta);
    if (g_ocp.regs.pc != expected) {
        fprintf(stderr, "JUMP 0x%04x: expected PC 0x%x, got 0x%x\n", instruction, expected, g_ocp.regs.pc);
        ++failures;
    }
}

static void check_smoke(const char *name, uint16_t instruction)
{
    g_ocp.regs.pc = 0x1234;
    g_ocp.regs.acc = 0;
    g_ocp.regs.dr = 0x7000;
    g_ocp.regs.b = 0;
    g_ocp.regs.psr = 0;
    g_ocp.regs.sf = 0x8000;
    g_ocp.regs.acr = 0;
    if (cpu_dispatch(&g_ocp, instruction) != 0) {
        fprintf(stderr, "%s 0x%04x: dispatch failed\n", name, instruction);
        ++failures;
    }
}

int main(void)
{
    if (cpu_init() != 0) {
        fprintf(stderr, "cpu_init failed\n");
        return 1;
    }

    if (mem_init() != 0) {
        fprintf(stderr, "mem_init failed\n");
        cpu_shutdown();
        return 1;
    }

    uint32_t vector[4] = {2, 3, 4, 5};
    uint32_t significance = 0x12345678;
    if (mem_write(0x1000, 0, vector, sizeof(vector)) != 0 ||
        mem_write(0x1010, 0, &significance, sizeof(significance)) != 0) {
        fprintf(stderr, "test memory setup failed\n");
        mem_shutdown();
        cpu_shutdown();
        return 1;
    }

    uint8_t ttr_src[4] = {0x01, 0x02, 0x03, 0x04};
    uint8_t ttr_tbl[256];
    for (int i = 0; i < 256; i++) ttr_tbl[i] = (uint8_t)(i + 0x10);
    uint8_t ttr_dst[4] = {0};
    if (mem_write(0x2000, 0, ttr_src, sizeof(ttr_src)) != 0 ||
        mem_write(0x3000, 0, ttr_dst, sizeof(ttr_dst)) != 0 ||
        mem_write(0x4000, 0, ttr_tbl, sizeof(ttr_tbl)) != 0) {
        fprintf(stderr, "TTR test memory setup failed\n");
        mem_shutdown();
        cpu_shutdown();
        return 1;
    }

    uint8_t chov_src[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    uint8_t chov_dst[4] = {0};
    if (mem_write(0x5000, 0, chov_src, sizeof(chov_src)) != 0 ||
        mem_write(0x6000, 0, chov_dst, sizeof(chov_dst)) != 0) {
        fprintf(stderr, "CHOV test memory setup failed\n");
        mem_shutdown();
        cpu_shutdown();
        return 1;
    }

    check_l(0x6000, 0);
    check_l(0x6001, 1);
    check_l(0x60ff, 255);

    check_iad(0xe000, 10, 10);
    check_iad(0xe001, 10, 11);
    check_iad(0xe0ff, 10, 9);
    check_iad(0xe080, 10, UINT64_C(18446744073709551498));

    check_isb(0xe200, 10, 10);
    check_isb(0xe201, 10, 9);
    check_isb(0xe2ff, 10, 11);
    check_isb(0xe280, 10, 138);

    check_irsb(0xe400, 10, UINT64_C(18446744073709551606));
    check_irsb(0xe401, 10, UINT64_C(18446744073709551607));
    check_irsb(0xe4ff, 10, UINT64_C(18446744073709551605));
    check_irsb(0xe480, 10, UINT64_C(18446744073709551478));

    check_imy(0xea00, 10, 0);
    check_imy(0xea01, 10, 10);
    check_imy(0xea02, 10, 20);
    check_imy(0xeaff, 10, UINT64_C(18446744073709551606));
    check_imy(0xea80, 10, UINT64_C(18446744073709550336));

    check_imyd(0xec00, 10, 0);
    check_imyd(0xec01, 10, 10);
    check_imyd(0xec02, 10, 20);
    check_imyd(0xecff, 10, 2550);
    check_imyd(0xec80, 10, 1280);

    check_idv(0xaa01, 20, 20);
    check_idv(0xaa02, 20, 10);
    check_idv(0xaaff, 20, UINT64_C(18446744073709551596));
    check_idv(0xaa80, 20, 0);
    check_idv(0xaa00, 20, 20);

    check_irdv(0xac01, 20, 0);
    check_irdv(0xac02, 20, 0);
    check_irdv(0xacff, 20, 0);
    check_irdv(0xac80, 20, UINT64_C(18446744073709551610));
    check_irdv(0xac04, 2, 2);
    check_irdv(0xac00, 20, 0);

    check_imdv(0xae03, 20, 2);
    check_imdv(0xae04, 20, 0);
    check_imdv(0xaeff, 20, 0);
    check_imdv(0xae80, 20, 20);
    check_imdv(0xae00, 20, 20);

    check_logical("ICP", 0xe60a, 10, 0x12340000, 10, 0x52340000);
    check_logical("ICP", 0xe60b, 10, 0x12340000, 10, 0x12340000);
    check_logical("ICP", 0xe6ff, UINT64_MAX, 0x12340000, UINT64_MAX,
                  0x52340000);

    check_logical("AND", 0x8a0f, 0xab, 0x12340000, 0x0b, 0x12340000);
    check_logical("AND", 0x8aff, 0x1234, 0x12340000, 0x0034, 0x12340000);

    check_logical("OR", 0x8c0f, 0x10, 0x12340000, 0x1f, 0x12340000);
    check_logical("OR", 0x8cff, 0x1000, 0x12340000, 0x10ff, 0x12340000);

    check_logical("NEQ", 0x8e55, 0xaa, 0x12340000, 0xff, 0x12340000);
    check_logical("NEQ", 0x8e00, 0x1234, 0x12340000, 0x1234, 0x12340000);

    check_logical("UAD", 0xc005, 10, 0x12340000, 15, 0x12340000);
    check_logical("UAD", 0xc0ff, UINT64_MAX, 0x12340000, 254, 0x12340000);

    check_logical("USB", 0xc205, 10, 0x12340000, 5, 0x12340000);
    check_logical("USB", 0xc2ff, 0, 0x12340000,
                  UINT64_C(18446744073709551361), 0x12340000);

    check_logical("URSB", 0xc405, 10, 0x12340000,
                  UINT64_C(18446744073709551611), 0x12340000);
    check_logical("URSB", 0xc4ff, 10, 0x12340000, 245, 0x12340000);

    check_logical("UCP", 0xc60a, 10, 0x12340000, 10, 0x52340000);
    check_logical("UCP", 0xc60b, 10, 0x52340000, 10, 0x12340000);

    check_logical("USH", 0xc801, 1, 0x12340000, 2, 0x12340000);
    check_logical("USH", 0xc804, 1, 0x12340000, 16, 0x12340000);
    check_logical("USH", 0xc81f, 1, 0x12340000, 0x80000000, 0x12340000);
    check_logical("USH", 0xc820, 0x1234, 0x12340000, 0x1234, 0x12340000);

    check_logical("ROT", 0xca01, UINT64_C(0x8000000000000000),
                  0x12340000, 1, 0x12340000);
    check_logical("ROT", 0xca20, UINT64_C(0x123456789abcdef0),
                  0x12340000, UINT64_C(0x9abcdef012345678), 0x12340000);
    check_logical("ROT", 0xca3f, 2, 0x12340000, 1, 0x12340000);
    check_logical("ROT", 0xca00, 0x1234, 0x12340000,
                  0x1234, 0x12340000);

    check_logical("SHS", 0xcc01, 1, 0x12340000, 2, 0x12340000);
    check_logical("SHS", 0xcc04, 1, 0x12340000, 16, 0x12340000);
    check_logical("SHS", 0xcc1f, 1, 0x12340000, 0x80000000, 0x12340000);
    check_logical("SHS", 0xcc20, 0x1234, 0x12340000, 0x1234, 0x12340000);

    check_logical("SHZ", 0xce03, UINT64_C(0x100000000),
                  0x12340000, UINT64_C(0x800000000), 0x12340000);
    check_logical("SHZ", 0xce03, 1, 0x12340000, 1, 0x12340000);
    check_logical("SHZ", 0xce00, UINT64_C(0x100000000),
                  0x12340000, UINT64_C(0x100000000), 0x12340000);

    check_b(0x7a00, 0x1234, 0x55, 0x12340000, 0, 0x55, 0x12340000);
    check_b(0x7aff, 0x1234, 0x55, 0x12340000, 255, 0x55, 0x12340000);

    check_b(0x2005, 10, 0x55, 0x12340000, 15, 0x55, 0x12340000);
    check_b(0x20ff, UINT32_MAX, 0x55, 0x12340000, 254, 0x55, 0x12340000);

    check_b(0x2205, 10, 0x55, 0x12340000, 5, 0x55, 0x12340000);
    check_b(0x22ff, 0, 0x55, 0x12340000, 4294967041, 0x55, 0x12340000);

    check_b(0x2506, 7, 0x55, 0x12340000, 42, 0x55, 0x12340000);
    check_b(0x25ff, 0x0101, 0x55, 0x12340000, 65535, 0x55, 0x12340000);

    check_b(0x2607, 7, 7, 0x12340000, 7, 7, 0x52340000);
    check_b(0x2608, 7, 8, 0x52340000, 7, 7, 0x12340000);

    check_b(0x2e07, 7, 7, 0x12340000, 8, 7, 0x52340000);
    check_b(0x2e08, 7, 8, 0x52340000, 8, 8, 0x12340000);

    g_ocp.regs.dr = 0x1000;
    check_b(0x2c04, 3, 0x55, 0x12340000, 3, 42, 0x12340000);
    g_ocp.regs.dr = 0x1000;
    check_b(0x2c00, 3, 0x55, 0x12340000, 3, 0, 0x12340000);

    check_address("INCA", 0x1410, 0x1000, 0x55, 0x12340000,
                  0x1010, 0x55, 0x12340000);

    check_address("VAL", 0x1000, 0x1000, 0x55, 0x12340000,
                  0x1000, 1, 0x12340000);
    check_address("VAL", 0x1000, 0xffffffff, 0x55, 0x12340000,
                  0xffffffff, 1, 0x12340000);

    check_address("SIG", 0x2810, 0x1000, 0x55, 0x12340000,
                  0x1000, 0x12345678, 0x92340000);
    check_address("SIG", 0x2800, 0xffffffff, 0x55, 0x12340000,
                  0xffffffff, 0, 0x92340000);

    check_ctb(0x3005, 0, 5);
    check_ctb(0x3000, 0xFF, 0);

    check_ttr(0xA604, 0x2000, 0x3000, 0x4000, 4, 0x00);

    check_chov(0xB404, 0x5000, 0x6000, 4, 0x00);

    check_dr(0x7805, 5);
    check_dr(0x7201, 1);

    check_stct(0x7000, 0xA5A5A5A5);
    check_stb(0x7100, 0xDEADBEEF);

    check_psr(0x3205, 0xFFFF0000, 0xFFFF0005);
    check_psr(0x3405, 0x0000FFFF, 0x0005FFFF);
    check_stuh(0x7200, UINT64_C(0x1122334455667788), 0x11223344);

    check_jump(0x0205, 0x40000000, 0x1000, 3);
    check_jump(0x0205, 0x00000000, 0x1000, 0);
    check_jump(0x0405, 0x00000000, 0x2000, 3);
    check_jump(0x0405, 0x80000000, 0x2000, 0);
    check_jump(0x0605, 0x80000000, 0x3000, 3);
    check_jump(0x0605, 0x00000000, 0x3000, 0);

    check_smoke("LSS", 0x6205);
    check_smoke("LSD", 0x6405);
    check_smoke("LSQ", 0x6605);
    check_smoke("LUH", 0x6A05);
    check_smoke("CYD", 0x1205);
    check_smoke("RRTC", 0x6800);

    check_smoke("LD", 0x7805);
    check_smoke("LDRL", 0x7005);
    check_smoke("LDA", 0x7205);
    check_smoke("LDTB", 0x7405);
    check_smoke("LDB", 0x7605);
    check_smoke("STD", 0x5800);
    check_smoke("STLN", 0x5C00);
    check_smoke("STSF", 0x5E00);
    check_smoke("STXN", 0x4C00);

    check_smoke("LLN", 0x7C05);
    check_smoke("LXN", 0x7E05);
    check_smoke("PRCL", 0x1800);
    check_smoke("ACT", 0x3E00);
    check_smoke("IDLE", 0x4E00);
    check_smoke("OUT", 0x3C01);

    check_smoke("TEST", 0x0805);
    check_smoke("CLR", 0x0C05);
    check_smoke("SET", 0x0E05);
    check_smoke("CALL", 0x1E05);
    check_smoke("EXIT", 0x3800);
    check_smoke("J", 0x1A05);
    check_smoke("JLK", 0x1C05);

    check_smoke("DAD", 0xD005);
    check_smoke("DSB", 0xD205);
    check_smoke("DMY", 0xDA05);
    check_smoke("DDV", 0x9A05);
    check_smoke("DMDV", 0x9E05);
    check_smoke("DRDV", 0x9C05);
    check_smoke("DCP", 0xD605);
    check_smoke("DSH", 0xD805);
    check_smoke("CBIN", 0xDE05);
    check_smoke("CDEC", 0xEE05);

    check_smoke("RDV", 0xBA05);

    check_smoke("SWEQ", 0xA005);
    check_smoke("SWNE", 0xA205);
    check_smoke("CPS", 0xA405);
    check_smoke("TCH", 0x8005);
    check_smoke("PK", 0x9005);

    check_smoke("LB",  0x7A05);
    check_smoke("VMY", 0x2C05);
    check_smoke("ESEX", 0x3A00);
    check_smoke("FIX", 0xB805);
    check_smoke("TTR", 0xA605);
    check_smoke("CHOV", 0xB405);
    check_smoke("INCT", 0x5605);
    check_smoke("TDEC", 0x5405);
    check_smoke("MODD", 0x1605);
    check_smoke("SUPK", 0x9405);
    check_smoke("INS", 0x9205);
    check_smoke("ANDS", 0x8205);
    check_smoke("ORS", 0x8405);
    check_smoke("NEQS", 0x8605);

    cpu_shutdown();
    mem_shutdown();


    if (failures != 0) {
        fprintf(stderr, "%u instruction test(s) failed\n", failures);
        return 1;
    }

    /* These twenty-six lines used to be here, and they were the most
     * misleading thing in the file.
     *
     * They were unconditional `printf("...: PASS")` calls sitting after the
     * failure count had already been reported, so they printed on a run that
     * had just FAILED, they named twenty-six things the file does not check --
     * L, IAD, ISB, IRSB, IMY, IMYD, IDV, IRDV, IMDV, LCT, TTR, CHOV, DR
     * LD/LDA, STCT, STB, MPSR/CPSR, STUH, JCC/JAT/JAF, the stack load
     * variants, the extended load/store forms, the stack frame, "MISC",
     * "DECIMAL", "FLOATING RDV", "STRING" and the stack control extras -- and
     * two of them name STCT and STB with the WRONG words, 0x7000 and 0x7100,
     * which are LDRL and LDRL again.
     *
     * A reader skimming the output saw PASS fourteen times over for opcodes
     * that had never been executed.  That is worse than no file at all, because
     * it is indistinguishable from coverage at a glance.  The real check
     * functions are above; if they pass they pass silently, which is what
     * `make check` prints anyway. */
    return 0;
}    return 0;
}
