/* Conformance run: assemble the EMAS CHOP bootstrap with an independent
 * encoder (tools/emas_asm.py) and check that the emulator's DECODER resolves
 * every word to the same function code, type and instruction length.
 *
 * This is the check that matters.  Everything up to now has compared the
 * decoder against documents and against itself; this compares it against real
 * 2900 code, encoded from the source by a different route.
 *
 * The words come from a Python tool, so the C side reads them from stdin as
 * "<address> <word> <expect-code> <expect-type> <expect-bits>" lines, with the
 * type letter P/S/T and a length of 32 or 16.
 *
 * EVERY "got" VALUE BELOW IS ASKED OF THE DECODER, NOT RECOMPUTED HERE.
 * The three that were recomputed are the reason this file could not see
 * anything:
 *
 *   got_code  was  ((word >> 25) & 0x7F) << 1   -- the test's own arithmetic
 *   got_len   was  ... k" / q rules ...        -- the test's own arithmetic,
 *                                                  with the BRANCH CHOSEN BY
 *                                                  THE EXPECTED TYPE, so the
 *                                                  rule was being checked
 *                                                  against itself
 *
 * So with `op_load` and `op_st` swapped in the emulator's opcode matrix -- the
 * two most-used instructions in the set -- this file still reported
 *
 *     598 words checked, 0 mismatches
 *     212 words checked, 0 mismatches
 *
 * and exited 0.  cpu_decode_word() now answers all three from the same code
 * path cpu_step uses, and the expected code/type come from the ORACLE's opcode
 * table rather than from the encoder's (see tools/emas_conformance.py).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vme.h"

static system_t *g_sys;

static int check_line(const char *line)
{
    unsigned long addr, word;
    char code[8], type;
    int len;
    if (sscanf(line, "%lx %lx %7s %c %d", &addr, &word, code, &type, &len) != 5)
        return -1;

    system_t *sys = g_sys;
    (void)addr;

    /* What the decoder makes of this word.  Nothing below re-derives it. */
    cpu_decode_t d;
    cpu_decode_word(sys, (uint32_t)word, &d);

    char got_code[8];
    snprintf(got_code, sizeof got_code, "%02X", d.card_code);

    uint8_t want_format = (type == 'S') ? 2 : (type == 'T') ? 3 : 1;
    int bad = 0;

    if (!d.resolved) {
        printf("FAIL %s: word 0x%08lX does not resolve\n", code, word);
        return 1;
    }
    if (strcmp(got_code, code) != 0) {
        printf("FAIL %s: word 0x%08lX decodes to code %s\n", code, word, got_code);
        bad = 1;
    }
    if (d.format != want_format) {
        static const char *const fmt[4] = { "unassigned", "primary",
                                            "secondary", "tertiary" };
        printf("FAIL %s: word 0x%08lX decodes as format %u (%s), expected %c\n",
               code, word, d.format, fmt[d.format & 3u], type);
        bad = 1;
    }
    if ((int)d.length * 8 != len) {
        printf("FAIL %s: word 0x%08lX is %u-bit, expected %d-bit\n",
               code, word, (unsigned)d.length * 8u, len);
        bad = 1;
    }
    return bad;
}

int main(void)
{
    char line[256];
    int n = 0, bad = 0;
    g_sys = calloc(1, sizeof(system_t));
    cpu_init(g_sys); mem_init(g_sys);   /* mem_init writes through sys->cpu, which cpu_init sets */
    while (fgets(line, sizeof line, stdin)) {
        if (line[0] == '#' || line[0] == '\n') continue;
        int r = check_line(line);
        if (r < 0) { printf("SKIP malformed: %s", line); continue; }
        n++; bad += r;
    }
    printf("%d words checked, %d mismatches\n", n, bad);
    return bad ? 1 : 0;
}
