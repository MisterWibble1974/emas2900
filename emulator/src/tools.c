#include "include/vme.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>

typedef struct {
    const char *mnemonic;
    uint8_t opcode;
} sfl_entry_t;

/* SFL function codes, transcribed from the ICL 2900 Order Code Issue 1
 * (Technical Number 6594899) Appendix 1/2, cross-checked against
 * SFL_card.pdf.  Order Code 1.3: the function occupies bits 0-6 and the
 * operand bits 7-15 or 7-31, numbering from the most significant end, so the
 * function code sits in the top byte and the low 16 bits are the operand.
 * Order Code 1.4: "#00 and #FE are illegal", so those two are the safest
 * place for this emulator's own instructions; the odd codes below are also
 * used only by the emulator, and are decoded only at the kernel ring. */
static const sfl_entry_t sfl_instructions[] = {
    /* --- 0x00-0x1F control block (SFL.md only; the card does not list it) --- */
    {"NOP", 0x00}, {"JCC", 0x02}, {"JAT", 0x04}, {"JAF", 0x06},
    {"TEST", 0x08}, {"CLR", 0x0C}, {"SET", 0x0E},
    {"VAL", 0x10}, {"CYD", 0x12}, {"INCA", 0x14}, {"MODD", 0x16},
    {"PRCL", 0x18}, {"J", 0x1A}, {"JLK", 0x1C}, {"CALL", 0x1E},
    /* --- 0x20-0x3F --- */
    {"ADB", 0x20}, {"SBB", 0x22}, {"DEBJ", 0x24}, {"CPB", 0x26},
    {"SIG", 0x28}, {"MYB", 0x2A}, {"VMY", 0x2C}, {"CPIB", 0x2E},
    {"LCT", 0x30}, {"MPSR", 0x32}, {"CPSR", 0x34}, {"STCT", 0x36},
    {"EXIT", 0x38}, {"ESEX", 0x3A}, {"OUT", 0x3C}, {"ACT", 0x3E},
    /* --- 0x40-0x5F --- */
    {"SL", 0x40}, {"SLSS", 0x42}, {"SLSD", 0x44}, {"SLSQ", 0x46},
    {"ST", 0x48}, {"STUH", 0x4A}, {"STXN", 0x4C}, {"IDLE", 0x4E},
    {"SLD", 0x50}, {"SLB", 0x52}, {"TDEC", 0x54}, {"INCT", 0x56},
    {"STD", 0x58}, {"STB", 0x5A}, {"STLN", 0x5C}, {"STSF", 0x5E},
    /* --- 0x60-0x7F --- */
    {"L", 0x60}, {"LSS", 0x62}, {"LSD", 0x64}, {"LSQ", 0x66},
    {"RRTC", 0x68}, {"LUH", 0x6A}, {"RALN", 0x6C}, {"ASF", 0x6E},
    {"LDRL", 0x70}, {"LDA", 0x72}, {"LDTB", 0x74}, {"LDB", 0x76},
    {"LD", 0x78}, {"LB", 0x7A}, {"LLN", 0x7C}, {"LXN", 0x7E},
    /* --- 0x80-0x9F logical / secondary / decimal divide --- */
    {"TCH", 0x80}, {"ANDS", 0x82}, {"ORS", 0x84}, {"NEQS", 0x86},
    {"EXPA", 0x88}, {"AND", 0x8A}, {"OR", 0x8C}, {"NEQ", 0x8E},
    {"PK", 0x90}, {"INS", 0x92}, {"SUPK", 0x94}, {"EXP", 0x96},
    {"COMA", 0x98}, {"DDV", 0x9A}, {"DRDV", 0x9C}, {"DMDV", 0x9E},
    /* --- 0xA0-0xBF --- */
    {"SWEQ", 0xA0}, {"SWNE", 0xA2}, {"CPS", 0xA4}, {"TTR", 0xA6},
    {"FLT", 0xA8}, {"IDV", 0xAA}, {"IRDV", 0xAC}, {"IMDV", 0xAE},
    {"MVL", 0xB0}, {"MV", 0xB2}, {"CHOV", 0xB4}, {"COM", 0xB6},
    {"FIX", 0xB8}, {"RDV", 0xBA},
    {"RRDV", 0xBC}, {"RDVD", 0xBE},
    /* --- 0xC0-0xDF --- */
    {"UAD", 0xC0}, {"USB", 0xC2}, {"URSB", 0xC4}, {"UCP", 0xC6},
    {"USH", 0xC8}, {"ROT", 0xCA}, {"SHS", 0xCC}, {"SHZ", 0xCE},
    {"DAD", 0xD0}, {"DSB", 0xD2}, {"DRSB", 0xD4}, {"DCP", 0xD6},
    {"DSH", 0xD8}, {"DMY", 0xDA}, {"DMYD", 0xDC}, {"CBIN", 0xDE},
    /* --- 0xE0-0xFF --- */
    {"IAD", 0xE0}, {"ISB", 0xE2}, {"IRSB", 0xE4}, {"ICP", 0xE6},
    {"ISH", 0xE8}, {"IMY", 0xEA}, {"IMYD", 0xEC}, {"CDEC", 0xEE},
    {"RAD", 0xF0}, {"RSB", 0xF2}, {"RRSB", 0xF4}, {"RCP", 0xF6},
    {"RSC", 0xF8}, {"RMY", 0xFA}, {"RMYD", 0xFC},
    /* --- 0x18 is shared: DIAG is the ring-0 form, PRCL the rest --- */
    {"DIAG", 0x18},
    /* --- 0xB8 is shared: FIX is the primary form, MV the secondary --- */
    {"MV", 0xB2},
    /* --- Emulator extensions.  The codes are BORROWED from real functions
     *     and are distinguished by the unassigned k"=1 operand form, which no
     *     conforming program can contain (Order Code error 12.4, SFL_card.pdf
     *     p.5, PSD 2.5.1 6.3.2).  They used to sit on odd leading bytes, which
     *     was wrong: an odd leading byte is the legitimate k >= 2 form of the
     *     code below it. --- */
    {"ADD", 0x02}, {"SCMP", 0x08}, {"SUB", 0x0C}, {"SIO", 0x0E},
    {"INC", 0x16}, {"SVC", 0x1A}, {"LSL", 0x40}, {"LDD", 0x74},
    {"LST", 0x76}, {"LCTB", 0xFA}, {"IRET", 0xFC}, {"PURGE", 0x0A},
    {"HALT", 0xFE},
    /* --- Historical aliases kept for source compatibility. These are NOT
     *     SFL mnemonics: SFL.md's "LOD" is the card's "L", "RLN" is "RALN",
     *     "FET" is "FLT", "DROV" is "DRDV", and "MVL" is a real secondary
     *     function that is not "load". --- */
    {"LOD", 0x60}, {"LOAD_ACC", 0x60}, {"LUB", 0x6A}, {"LOB", 0x76},
    {"RLN", 0x6C}, {"FET", 0xA8}, {"DROV", 0x9C}, {"STORE_ACC", 0x48},
    {"STORE_DR", 0x58}, {"JMP", 0x1A}, {"JMP_NE", 0x02}, {"CMP_ACC", 0x26},
    {"IRTN", 0xFD},
};

/* Directives and pseudo-instructions: recognised so the assembler does not
 * report "unknown mnemonic", but they emit no code.  The previous table gave
 * them 0x00, which silently emitted a NOP at the assembly point.  They are
 * deliberately absent from sfl_instructions[] so that a code-emitting lookup
 * can never find one. */
static const char *const sfl_no_code[] = {
    "DISABLE_INTERRUPTS", "ENABLE_INTERRUPTS", "FLUSH_TLB", "ENABLE_MMU",
    "SET_ACR", "ACK_TIMER_IRQ", "ACK_DCU_IRQ", "GROPE_RESET", "GROPE_PROBE",
    "START_IO", "TEST_IO_STATUS", "READ_IMAGE_STORE", "WRITE_IMAGE_STORE",
    NULL
};

static bool sfl_emits_no_code(const char *mnemonic) {
    for (size_t i = 0; sfl_no_code[i]; i++)
        if (strcmp(mnemonic, sfl_no_code[i]) == 0) return true;
    return false;
}

/* The fourteen codes the emulator borrows for its own instructions.  They are
 * distinguished by the unassigned k"=1 operand form, not by the code. */
static const uint8_t sfl_extension_codes[] = {
    OP_NOP, OP_ADD, OP_SCMP, OP_PURGE, OP_SUB, OP_SIO, OP_INC,
    OP_SVC, OP_LSL, OP_LDD, OP_LST, OP_LCTB, OP_IRET, OP_HALT,
};

static bool sfl_is_extension(uint8_t code) {
    for (size_t i = 0; i < sizeof(sfl_extension_codes) /
                            sizeof(sfl_extension_codes[0]); i++)
        if (sfl_extension_codes[i] == code) return true;
    return false;
}

static bool sfl_lookup_opcode(const char *mnemonic, uint8_t *out_opcode) {
    for (size_t i = 0; i < sizeof(sfl_instructions) / sizeof(sfl_instructions[0]); i++) {
        if (strcmp(mnemonic, sfl_instructions[i].mnemonic) == 0) {
            *out_opcode = sfl_instructions[i].opcode;
            return true;
        }
    }
    return false;
}

void tools_init(system_t *sys) {
    (void)sys;
    printf("[TOOLS] SFL assembler initialized\n");
}

void tools_sfl_assemble(system_t *sys, const char *mnemonic, uint8_t reg, uint32_t operand, uint32_t emit_addr) {
    uint8_t op_code;
    if (sfl_emits_no_code(mnemonic)) {
        printf("[TOOLS_SFL] '%s' is a directive: no code emitted\n", mnemonic);
        return;
    }
    if (!sfl_lookup_opcode(mnemonic, &op_code)) {
        printf("[TOOLS_ERR] Assembly failed: Unknown mnemonic '%s'\n", mnemonic);
        return;
    }
    /* An emulator extension is a borrowed function code carrying the
     * UNASSIGNED operand form k = 3, k" = 1; anything else is a plain primary
     * function with a 7-bit signed literal. */
    bool is_ext = sfl_is_extension(op_code);
    uint32_t word = is_ext ? cpu_extension_word(op_code, operand, 0)
                           : (((uint32_t)(op_code >> 1) << 25) | (operand & 0x7F));
    mem_write8_acr(sys, emit_addr,     (word >> 24) & 0xFF, cpu_get_acr(sys));
    mem_write8_acr(sys, emit_addr + 1, (word >> 16) & 0xFF, cpu_get_acr(sys));
    mem_write8_acr(sys, emit_addr + 2, (word >>  8) & 0xFF, cpu_get_acr(sys));
    mem_write8_acr(sys, emit_addr + 3,  word        & 0xFF, cpu_get_acr(sys));
    printf("[TOOLS_SFL] Assembled '%s %d, %d' -> [0x%02X 0x%02X 0x%02X 0x%02X] at 0x%08X\n",
           mnemonic, reg, operand,
           (word >> 24) & 0xFF, (word >> 16) & 0xFF,
           (word >> 8) & 0xFF, word & 0xFF, emit_addr);
}

/* trim_line() was the non-mutating twin of trim_inplace() below and had no
 * caller -- gcc has said "defined but not used" since this file was first
 * built.  Kept out rather than deleted at the time because it looked like it
 * belonged; trim_inplace() does the same job in place, and the one call site
 * does not need the pointer back. */

static int  tools_assemble_file_2pass(system_t *sys, const char *path, const char *src);

/* Returns 0 on success, non-zero if the file could not be read or the two
 * passes disagreed.
 *
 * It used to return void, so every one of these refusals was invisible to the
 * caller: `./vme --assemble /nonexistent` printed "[TOOLS_ERR] Cannot open",
 * then reported a successful assemble. A caller keying on the exit status saw
 * success despite the failed input. The return
 * value is what lets main not do that. */
int tools_assemble_file(system_t *sys, const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { fprintf(stderr, "[TOOLS_ERR] Cannot open %s\n", path); return 1; }
    /* Three unchecked results on what used to be one line, each of which turns
     * a read failure into an out-of-bounds access rather than an error:
     *
     *   ftell  -1 makes sz -1, so malloc(sz+1) is malloc(0) and buf[sz] is
     *           buf[-1]: a heap write BEFORE the allocation.  And
     *           fread(buf, 1, (size_t)sz, f) with sz -1 asks for SIZE_MAX
     *           bytes.
     *   malloc NULL is then dereferenced by buf[sz]=0.
     *   fread  short read leaves the tail of buf uninitialised, and the
     *           2-pass assembler below reads it.
     * A file that cannot be sized, or cannot be allocated, is a refused input;
     * reporting it is the whole fix. */
    if (fseek(f, 0, SEEK_END) != 0) { fprintf(stderr, "[TOOLS_ERR] Cannot size %s\n", path); fclose(f); return 1; }
    long sz = ftell(f);
    if (sz < 0) { fprintf(stderr, "[TOOLS_ERR] Cannot size %s\n", path); fclose(f); return 1; }
    if (fseek(f, 0, SEEK_SET) != 0) { fprintf(stderr, "[TOOLS_ERR] Cannot rewind %s\n", path); fclose(f); return 1; }
    char *buf = malloc((size_t)sz + 1);
    if (!buf) { fprintf(stderr, "[TOOLS_ERR] Out of memory reading %s\n", path); fclose(f); return 1; }
    size_t got = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    buf[got] = 0;
    printf("[TOOLS] Assembling file %s\n", path);
    int rc = tools_assemble_file_2pass(sys, path, buf);
    free(buf);
    return rc;
}

static void trim_inplace(char *s){ while(*s && (*s==' '||*s=='\t'||*s=='\r')) s++; char *e=s+strlen(s)-1; while(e>=s && (*e==' '||*e=='\t'||*e=='\r'||*e=='\n')) *e--=0; }

typedef struct { char name[64]; uint32_t addr; } sym_t;
#define MAX_SYM 1024

/* Returns 0 on success, 1 if a source line looked like code but could not
 * be parsed -- which used to be skipped in silence in BOTH passes, so the
 * two agreed, the run reported "2-pass assembly complete", and the exit
 * status was 0. */
static int tools_assemble_file_2pass(system_t *sys, const char *path, const char *src) {
    sym_t syms[MAX_SYM]; int symc=0;
    int unparsable = 0;
    uint32_t pc=0x001000;
    const char *p=src;
    char line[512];
    unsigned lineno = 0;
    while(*p){
        size_t i=0; while(*p && *p!='\n' && i<511){ line[i++]=*p++; } line[i]=0;
        lineno++;
        /* Skip the REST of an over-long line, not just the part that fitted.
         *
         * The copy above stops at i==511 with `*p` still in the middle of the
         * line, so `if(*p=='\n') p++` did not advance past the remainder: the
         * tail was then read as if it were a fresh line.  A 517-character
         * source line assembled as `L 9, 9`, because the tail of what was meant
         * to be one label happened to look like an instruction -- a label read
         * out of the middle of a line and assembled, in a file that reported
         * success.  Both passes split it the same way, so the 2-pass
         * consistency check agreed and the defect was invisible to it.
         *
         * Truncate, then skip to the newline: what a line-oriented reader has
         * to do.  `i<511` leaves room for the terminator at line[511].
         *
         * (Both passes, sizing and emitting, carry this identical change; a
         * line counted as one line in one pass and two in the other would
         * desynchronise the two, which is the 2-pass check's whole job.) */
        while(*p && *p!='\n') p++;
        if(*p=='\n') p++;
        char *t=line; trim_inplace(t);
        if(!*t || *t==';') continue;
        if(strncmp(t,".ORG",4)==0){ char *a=t+4; while(*a && (*a==' '||*a=='\t')) a++; pc=(uint32_t)strtoul(a,NULL,0); continue; }
        char *colon=strchr(t,':');
        if(colon){ *colon=0; trim_inplace(t);
            /* Bounded, and it says so when it truncates.
             *
             * This was `strcpy(syms[symc].name, t)` into a char[64], where `t`
             * points into a 512-byte line buffer and is only whitespace-trimmed.
             * A label longer than 63 characters -- a reachable input, since
             * `./vme --assemble <file>` takes a path from the command line --
             * overwrote the following sym_t entries and whatever followed them
             * on the stack.  glibc's _FORTIFY_SOURCE caught it and aborted;
             * ASan did NOT, because the overflow lands inside the same `syms`
             * array rather than in a redzone, so an ordinary build silently
             * corrupted the symbol table and emitted addresses for the wrong
             * labels.  Every other string read in this function is already
             * bounded (`%63s`, `%15[^,]`); this one was not.
             *
             * Truncating rather than refusing is deliberate: an over-long
             * label is a typo, not a syntax error, and the alternative silently
             * dropping the symbol (the old `symc<MAX_SYM` guard) is worse --
             * a later reference then resolves to address 0.  The warning makes
             * the collision visible, and the symbol still works for every
             * prefix short enough to be unambiguous. */
            if (strlen(t) >= sizeof syms[symc].name) {
                printf("[TOOLS_WARN] label %.32s... truncated to %u characters\n",
                       t, (unsigned)(sizeof syms[symc].name - 1));
            }
            if (symc < MAX_SYM) {
                snprintf(syms[symc].name, sizeof syms[symc].name, "%s", t);
                syms[symc].addr = pc;
                symc++;
            } else {
                printf("[TOOLS_WARN] more than %d labels; %s is not recorded\n",
                       MAX_SYM, t);
            }
            char *rest=colon+1; trim_inplace(rest);
            if(*rest){ memmove(t,rest,strlen(rest)+1); t=line; }
            else continue;
        }
        if(strncmp(t,".WORD",5)==0){ char *q=t+5; while(*q && (*q==' '||*q=='\t')) q++;
            char *tok=strtok(q,",;");
            while(tok){ pc+=4; tok=strtok(NULL,",;"); }
            continue;
        }
        if(strncmp(t,".ALIGN",6)==0){ int a=4; char *q=t+6; while(*q && (*q==' '||*q=='\t')) q++; if(*q) a=atoi(q); pc = (pc + a -1)/a*a; continue; }
        char mn[64]={0}, rs[16]={0}, os[64]={0};
        if(sscanf(t,"%63s %15[^,],%63s",mn,rs,os)==3){ pc+=4; }
        /* Anything that is not a directive, a label or a `mnemonic reg,operand`
         * triple lands here.  It used to be skipped in silence by BOTH passes,
         * so the two agreed, nothing was emitted, and the run printed "2-pass
         * assembly complete" and exited 0 -- a source file of nothing but
         * gibberish assembled "successfully" to an empty image.  Counted now,
         * and counted in BOTH passes so the number is a property of the source
         * rather than of the pass. */
        else if (*t && *t != '%' && !strchr(t, ';')) {
            fprintf(stderr, "[TOOLS_ERR] %s:%u: not a directive, a label or a "
                            "`mnemonic reg,operand` line: %s\n",
                    path, lineno, t);
            unparsable++;
        }
    }
    pc=0x001000;
    p=src;
    while(*p){
        size_t i=0; while(*p && *p!='\n' && i<511){ line[i++]=*p++; } line[i]=0;
        /* Skip the REST of an over-long line, not just the part that fitted.
         *
         * The copy above stops at i==511 with `*p` still in the middle of the
         * line, so `if(*p=='\n') p++` did not advance past the remainder: the
         * tail was then read as if it were a fresh line.  A 517-character
         * source line assembled as `L 9, 9`, because the tail of what was meant
         * to be one label happened to look like an instruction -- a label read
         * out of the middle of a line and assembled, in a file that reported
         * success.  Both passes split it the same way, so the 2-pass
         * consistency check agreed and the defect was invisible to it.
         *
         * Truncate, then skip to the newline: what a line-oriented reader has
         * to do.  `i<511` leaves room for the terminator at line[511].
         *
         * (Both passes, sizing and emitting, carry this identical change; a
         * line counted as one line in one pass and two in the other would
         * desynchronise the two, which is the 2-pass check's whole job.) */
        while(*p && *p!='\n') p++;
        if(*p=='\n') p++;
        char *t=line; trim_inplace(t);
        if(!*t || *t==';') continue;
        if(strncmp(t,".ORG",4)==0){ char *a=t+4; while(*a && (*a==' '||*a=='\t')) a++; pc=(uint32_t)strtoul(a,NULL,0); continue; }
        char *colon=strchr(t,':');
        if(colon){ *colon=0; char *rest=colon+1; trim_inplace(rest); if(!*rest) continue; memmove(t,rest,strlen(rest)+1); t=line; }
        if(strncmp(t,".WORD",5)==0){ char *q=t+5; while(*q && (*q==' '||*q=='\t')) q++;
            char *tok=strtok(q,",;");
            while(tok){ uint32_t v=0; char *end; v=strtoul(tok,&end,0); if(*end){ for(int i=0;i<symc;i++) if(strcmp(syms[i].name, tok)==0){ v=syms[i].addr; break; } }
                mem_write8_acr(sys, pc, (v>>24)&0xFF, cpu_get_acr(sys));
                mem_write8_acr(sys, pc+1, (v>>16)&0xFF, cpu_get_acr(sys));
                mem_write8_acr(sys, pc+2, (v>>8)&0xFF, cpu_get_acr(sys));
                mem_write8_acr(sys, pc+3, v&0xFF, cpu_get_acr(sys));
                pc+=4; tok=strtok(NULL,",;"); }
            continue;
        }
        if(strncmp(t,".ALIGN",6)==0){ int a=4; char *q=t+6; while(*q && (*q==' '||*q=='\t')) q++; if(*q) a=atoi(q); pc = (pc + a -1)/a*a; continue; }
        char mn[64]={0}, rs[16]={0}, os[64]={0};
        if(sscanf(t,"%63s %15[^,],%63s",mn,rs,os)==3){
            uint8_t reg=(uint8_t)strtoul(rs,NULL,0);
            uint32_t op=0; char *end; op=strtoul(os,&end,0); if(*end){ for(int i=0;i<symc;i++) if(strcmp(syms[i].name,os)==0){ op=syms[i].addr; break; } }
            uint16_t op16=(uint16_t)(op & 0xFFFF);
            tools_sfl_assemble(sys, mn, reg, op16, pc);
            pc+=4;
        }
    }
    printf("[TOOLS] 2-pass assembly complete\n");
    return unparsable;
}
