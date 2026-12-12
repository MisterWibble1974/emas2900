#include "include/vme.h"
#include "include/scu1.h"
#include "include/raw_tape.h"
#include "include/fep.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>

/* EMAS2 SCU1 Block 3 Register Map Structure */
typedef struct {
    uint64_t cflaga;            /* Channel flag address register */
    uint64_t pcflaga;           /* Poll channel flag address register */
    uint64_t ccflaga;           /* Connect channel flag address register */
    uint64_t dcu_status;        /* DCU status register */
    uint64_t cresp0;            /* Command response 0 register */
    uint64_t cresp1;            /* Command response 1 register */
    bool interrupt_pending;     /* Interrupt pending flag */
    uint32_t tcb_base;          /* TCB base address (valid only when tcb_base_set) */
    bool tcb_base_set;          /* TCB base has been latched via CCFLAGA */
    uint32_t tcb_response;      /* TCB response word */
    uint32_t infrastructure;    /* Detected infrastructure type */
    uint32_t stream_connected[8]; /* One bit per stream 0-255: set by a connect activate, cleared by disconnect */
} scu1_port_state_t;

/* Global SCU1 state management */
static scu1_port_state_t g_scu1_ports[8];

static int scu1_trace(void)
{
    static int t = -1;
    if (t < 0) t = getenv("VME_SCU1_TRACE") != NULL;
    return t;
}

/* DCU1 interrupt words (INTWD) waiting to be delivered as class-4 interrupt parameters. */
#define SCU1_INTQ_SIZE 32
static uint32_t g_intq[SCU1_INTQ_SIZE];
static unsigned g_intq_head, g_intq_count;

bool scu1_peek_interrupt_word(uint32_t *word)
{
    if (g_intq_count == 0) return false;
    *word = g_intq[g_intq_head];
    return true;
}
void scu1_pop_interrupt_word(void)
{
    if (g_intq_count == 0) return;
    g_intq_head = (g_intq_head + 1) % SCU1_INTQ_SIZE;
    g_intq_count--;
}
bool scu1_interrupt_words_pending(void) { return g_intq_count != 0; }

static void scu1_queue_interrupt(system_t *sys, uint32_t word)
{
    if (g_intq_count < SCU1_INTQ_SIZE) {
        g_intq[(g_intq_head + g_intq_count) % SCU1_INTQ_SIZE] = word;
        g_intq_count++;
    }
    cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);   /* class 4, peripheral */
}

/* Helper functions for SCU1 memory access */
static uint32_t scu1_ram_read32(system_t *sys, uint32_t addr)
{
    return mem_read32_phys(sys, addr);
}

static void scu1_ram_write32(system_t *sys, uint32_t addr, uint32_t val)
{
    mem_write32_phys(sys, addr, val);
}

/* EMAS2 SCU1 Infrastructure Detection */
bool scu1_is_scu1_infrastructure(system_t *sys)
{
    if (!sys) return false;
    
    uint32_t infrastructure = (sys->ocp_characteristics >> IMGLINE_INFRA_SHIFT) & 0xFFu;
    return infrastructure == SCU1_INFRA_CODE;
}

/* Block 1 (S series, DCU2).  Address = 0010 | DMN (bits 4-9, the SCU port) | line.  The only location EMAS uses is line
 * 0x10, written with X'00180000' by chop22bs.imp:1893-1895 for each DCU2 before it sets up the Unit Table.  What the value
 * means is not documented (PSD 2.5.1 5/5 calls block 1 reserved); it is recorded so a DCU2 can be told it has been
 * initialised.  Any other line is refused, as a non-existent location. */
static uint32_t g_dcu2_init_word[64];
static bool g_dcu2_init_seen[64];

bool scu1_block1_write(system_t *sys, uint32_t n, uint32_t val)
{
    (void)sys;
    const unsigned port = (n >> 22) & 0x3Fu;
    if ((n & 0x3FFFFFu) != 0x10u) return false;
    g_dcu2_init_word[port] = val;
    g_dcu2_init_seen[port] = true;
    if (getenv("VME_DCU_TRACE"))
        fprintf(stderr, "[DCU2] port %u initialise write 0x%08X\n", port, val);
    return true;
}

bool scu1_dcu2_initialised(unsigned port) { return port < 64u && g_dcu2_init_seen[port]; }

void scu1_init(void)
{
    g_intq_head = g_intq_count = 0;
    for (int i = 0; i < 8; i++) {
        /* Initialize all SCU1 port state */
        g_scu1_ports[i].cflaga = 0ULL;
        g_scu1_ports[i].pcflaga = 0ULL;
        g_scu1_ports[i].ccflaga = 0ULL;
        g_scu1_ports[i].dcu_status = 0;
        g_scu1_ports[i].cresp0 = 0;
        g_scu1_ports[i].cresp1 = 0;
        g_scu1_ports[i].interrupt_pending = false;
        g_scu1_ports[i].tcb_base = 0;
        g_scu1_ports[i].tcb_base_set = false;
        g_scu1_ports[i].tcb_response = 0;
        g_scu1_ports[i].infrastructure = SCU1_INFRA_CODE;
        memset(g_scu1_ports[i].stream_connected, 0, sizeof g_scu1_ports[i].stream_connected);
    }
}

/* Translate a guest virtual range for a channel write. As in smac.c and
 * dcu2.c, check the first and last byte and require a contiguous range.
 * Returns false, without a trap, if the range is not addressable. */
static bool scu1_translate_range(system_t *sys, uint32_t vaddr, uint32_t len, uint32_t *phys_out)
{
    if (len == 0) return false;
    uint8_t acr = cpu_get_acr(sys);
    uint32_t first = mmu_translate_quiet(sys, vaddr, acr, MEM_ACCESS_WRITE);
    if (first == ~0u) return false;
    uint32_t last = mmu_translate_quiet(sys, vaddr + len - 1, acr, MEM_ACCESS_WRITE);
    if (last == ~0u || last - first != len - 1) return false;
    *phys_out = first;
    return true;
}

static bool scu1_translate_read(system_t *sys, uint32_t vaddr, uint32_t *phys_out);

/* A byte of a TCB, by byte offset: TCBs are big-endian words (disc23s TCBF preamble layout, offsets 24..39). */
static uint8_t scu1_tcb_byte(system_t *sys, uint32_t tcb_base, uint32_t off)
{
    return (uint8_t)(scu1_ram_read32(sys, tcb_base + (off & ~3u)) >> (24 - 8 * (off & 3u)));
}

/* Where a TCB's data buffer is, for a transfer of `len` bytes.  TCB1 (STE) with bit 0 set is a real segment base
 * (GROPE: REALISE(DATAD & X'FFFC0000') ! 1; disc23s: the page table entry's second word) and TCB3 is the buffer's
 * virtual address, whose low 18 bits are the offset in that 256K segment.  Without that bit, TCB3 is translated as a
 * guest virtual address (the form the tape path and the existing tests use).  `write` is true when the device
 * stores into the buffer.  Returns false if the range cannot be addressed. */
static bool scu1_data_phys(system_t *sys, uint32_t ste, uint32_t data, uint32_t len, bool write, uint32_t *phys)
{
    if (len == 0) { *phys = 0; return true; }
    if (ste & 1u) {
        /* The STE is the REAL address of the segment's base (chop22bs REALISE, tape80s.imp:1848: INTEGER(STEAD+4) & X'0FFFFFF8')
         * with the fixed bit 1; bit 2 says the segment is paged, in which case that address is of its page table (4-byte
         * entries, as tape_byte in the GPC path reads them) and a transfer must lie within one 1K page.  TCB3 is the
         * buffer's virtual address, whose low 18 bits are the offset in the 256K segment. */
        uint32_t off = data & 0x3FFFFu;
        if (off + len > 0x40000u) return false;
        const uint32_t base = ste & 0x0FFFFFF8u;
        if (ste & 2u) {
            /* A transfer may span several 1K pages (the disc driver moves a whole 4K epage) provided their real
             * addresses run on; otherwise it cannot be done as one block. */
            const uint32_t first = (scu1_ram_read32(sys, base + (off >> 10) * 4u) & 0x0FFFFC00u) + (off & 0x3FFu);
            for (uint32_t pg = (off >> 10) + 1u; pg <= (off + len - 1u) >> 10; pg++)
                if ((scu1_ram_read32(sys, base + pg * 4u) & 0x0FFFFC00u) != (first & ~0x3FFu) + (pg - (off >> 10)) * 0x400u) return false;
            *phys = first;
        } else {
            *phys = base + off;
        }
        return true;
    }
    if (write) return scu1_translate_range(sys, data, len, phys);
    uint32_t first, last;
    if (!scu1_translate_read(sys, data, &first) || !scu1_translate_read(sys, data + len - 1, &last)) return false;
    if (last - first != len - 1) return false;
    *phys = first;
    return true;
}

/* The head position a disc has been told to go to.  One drive is modelled (dcu2.c), as in the GPC path. */
static uint32_t g_dcu_cyl, g_dcu_head, g_dcu_sect = 1;

static bool scu1_is_disc_class(uint32_t p0) { return (p0 >> 24) >= 0x33u && (p0 >> 24) <= 0x42u; }

/* The disc commands.  The preamble carries the seek (disc23s.imp:1340-1384): INIT FN, INIT CYL, INIT HEAD, INIT SECT
 * (1-based, as the sector number J), and FN 0x20 is "restore" (cylinder 0).  Commands: 0x22 read, 0x23 write, 0x12
 * restore-and-read (the label read, `TCB_CMD = X'2000C012'` with DATA LEN 80), 0x04 sense.  The preamble is applied
 * for every one; whether a TCB without the 0x4000 flag carries a valid preamble is not established, but disc23s fills
 * it in for every transfer TCB.  Returns the TCBR value. */
static uint32_t scu1_disc_command(system_t *sys, uint32_t tcb_base, uint32_t op, uint32_t cmd, uint32_t p0)
{
    const uint32_t ste = scu1_ram_read32(sys, tcb_base + TCB1_OFFSET);
    const uint32_t len = scu1_ram_read32(sys, tcb_base + TCB2_OFFSET);
    const uint32_t data = scu1_ram_read32(sys, tcb_base + TCB3_OFFSET);

    if (op == TCB_CMD_SENSE) {
        /* The property word first; word 10 of the P-series sense (medium mounted) has no S-series place that is known. */
        uint32_t n = len > 32u ? 32u : len, phys;
        if (n && !scu1_data_phys(sys, ste, data, n, true, &phys)) return TCBR_ERROR_MASK;
        /* disc23s (S series) reads the 32 sense bytes from the TCB's postamble: POST0..2 are sense bytes 1-3 (zero = no
         * fault) and POST6 (word 6) is SENSE4, whose top bit (EDS100/200; bit 28 for the later drives) says a medium is
         * mounted, which is what makes the driver read the volume label. */
        const uint32_t media = sys->dcu2.image_fp ? 0x80000000u : 0u;
        (void)p0;
        for (uint32_t i = 0; i < n; i++)
            mem_write8_phys(sys, phys + i, (i >> 2) == 6u ? (uint8_t)(media >> (24 - 8 * (i & 3u))) : 0u);
        return TCBR_OK_MASK;
    }
    if (op != 0x22u && op != 0x23u && op != 0x12u) return TCBR_ERROR_MASK;

    const uint8_t fn = scu1_tcb_byte(sys, tcb_base, 28);
    if (fn == 0x20u || op == 0x12u) { g_dcu_cyl = 0; g_dcu_head = 0; g_dcu_sect = 1; }
    else {
        g_dcu_cyl  = (uint32_t)scu1_tcb_byte(sys, tcb_base, 30) << 8 | scu1_tcb_byte(sys, tcb_base, 31);
        g_dcu_head = scu1_tcb_byte(sys, tcb_base, 32);
        g_dcu_sect = scu1_tcb_byte(sys, tcb_base, 38);
        if (g_dcu_sect == 0) g_dcu_sect = 1;
    }
    if (cmd & TCB_CMD_SKIPD) return TCBR_OK_MASK;          /* position only */

    const dcu2_drive_spec_t *sp = dcu2_get_drive_spec(sys->dcu2.drive_type);
    if (!sp || !sys->dcu2.image_fp || len > 4096u) return TCBR_ERROR_MASK;
    if (g_dcu_cyl >= sp->cylinders || g_dcu_head >= sp->heads_per_cyl || g_dcu_sect > sp->sectors_per_track)
        return TCBR_ERROR_MASK;
    const uint32_t lba = (g_dcu_cyl * sp->heads_per_cyl + g_dcu_head) * sp->sectors_per_track + (g_dcu_sect - 1u);
    uint8_t buf[4096];
    uint32_t phys;
    /* A buffer in a PAGED segment (ste bits 0 and 1) is a run of 1 KB pages whose real addresses need not follow one another
     * (the page allocator hands out whatever is free): gather or scatter it a page at a time.  Insisting on contiguous pages
     * made the write fail, and the supervisor lost the epage (an object's later pages never reached the disc). */
    if ((ste & 3u) == 3u && len != 0u && (data & 0x3FFFFu) + len <= 0x40000u) {
        const uint32_t pbase = ste & 0x0FFFFFF8u, off0 = data & 0x3FFFFu;
        const uint32_t kb = off0 >> 10;
        bool contig = true;
        for (uint32_t pg = kb + 1u; pg <= (off0 + len - 1u) >> 10; pg++)
            if ((scu1_ram_read32(sys, pbase + pg * 4u) & 0x0FFFFC00u) != (scu1_ram_read32(sys, pbase + kb * 4u) & 0x0FFFFC00u) + (pg - kb) * 0x400u) contig = false;
        if (!contig) {
            if (getenv("VME_DISCLOG")) fprintf(stderr, "[DISC] %s lba=%u len=%u scattered\n", op == 0x23u ? "WRITE" : "READ", lba, len);
            for (uint32_t i = 0; i < len; ) {
                uint32_t o = off0 + i, pg = o >> 10, n = 0x400u - (o & 0x3FFu);
                if (n > len - i) n = len - i;
                uint32_t pa = (scu1_ram_read32(sys, pbase + pg * 4u) & 0x0FFFFC00u) + (o & 0x3FFu);
                if (op == 0x23u) for (uint32_t j = 0; j < n; j++) buf[i + j] = mem_read8_phys(sys, pa + j);
                else { /* filled below */ }
                i += n;
            }
            if (op == 0x23u) {
                if (dcu2_write_bytes(sys, lba, 0, buf, len) != (int)len) return TCBR_ERROR_MASK;
            } else {
                if (dcu2_read_bytes(sys, lba, op == 0x12u ? 8u : 0u, buf, len) != (int)len) return TCBR_ERROR_MASK;
                for (uint32_t i = 0; i < len; ) {
                    uint32_t o = off0 + i, pg = o >> 10, n = 0x400u - (o & 0x3FFu);
                    if (n > len - i) n = len - i;
                    uint32_t pa = (scu1_ram_read32(sys, pbase + pg * 4u) & 0x0FFFFC00u) + (o & 0x3FFu);
                    for (uint32_t j = 0; j < n; j++) mem_write8_phys(sys, pa + j, buf[i + j]);
                    i += n;
                }
            }
            return TCBR_OK_MASK;
        }
    }
    if (!scu1_data_phys(sys, ste, data, len, op != 0x23u, &phys)) {
        if (getenv("VME_DISCLOG")) fprintf(stderr, "[DISC] %s lba=%u len=%u ste=%08X data=%08X FAILED to map\n", op == 0x23u ? "WRITE" : "READ", lba, len, ste, data);
        return TCBR_ERROR_MASK;
    }
    if (getenv("VME_DISCLOG")) fprintf(stderr, "[DISC] %s lba=%u len=%u\n", op == 0x23u ? "WRITE" : "READ", lba, len);
    if (op == 0x23u) {
        for (uint32_t i = 0; i < len; i++) buf[i] = mem_read8_phys(sys, phys + i);
        if (dcu2_write_bytes(sys, lba, 0, buf, len) != (int)len) return TCBR_ERROR_MASK;
    } else {
        /* The label read (0x12) asks for the 80 data bytes; the P-series path reads 88 bytes of key + data from the sector
         * start and takes the label 8 bytes in (disc23s.imp ALA+72), so the data of the volume label starts at byte 8. */
        if (dcu2_read_bytes(sys, lba, op == 0x12u ? 8u : 0u, buf, len) != (int)len) return TCBR_ERROR_MASK;
        for (uint32_t i = 0; i < len; i++) mem_write8_phys(sys, phys + i, buf[i]);
    }
    return TCBR_OK_MASK;
}

/* ---- The operator terminal (device type 8) and printer (6) streams ---------------------------------------------
 * OPER's chains (choper36s.imp): input = [read 0x02, init 0x81, write control 0x85, write 0x83], output = the last
 * three.  A read completes only when the host has a line, so it stays pending and the interrupt for the chain is
 * deferred (the activate word is 64-bit store; the CPU carries on).  A key press is an ATTENTION interrupt whose
 * key code the identify command (0x0A) then returns in byte 1 of its two data bytes: COMMAND key 0x20, ENTER 0x80
 * (OPER tests P1&0x2000 / 0x8000, P1 = ATTENTION | key<<8). */
void cpu_console_text(const uint8_t *e, uint32_t bytes, uint32_t strm, uint32_t dev_type);
uint8_t cpu_ascii_to_ebcdic(uint8_t c);
bool cpu_oper_stdin_line(char *out, size_t size, bool *eof);
#define DCU_INT_ATTENTION (0x00004000U | 0x00200000U)   /* STREAM ATTENTION | STREAM INT: gdc03s tests INTWD&STREAM ITA = STREAM IA */
static struct { bool known; uint32_t port, strm; } g_term;
static struct { bool active; uint32_t tcb_phys, port, strm; } g_term_pend;
/* The front end stream (device type 14, comms61s `mk1 fe adaptor`): a transfer is a chain of two TCBs, write control (op 85, 4 bytes:
 * line << 16 | length) then the data (02 read, 83 write); the engine is fep.c's, as on the GPC path (cpu.c gpc_fep_chain). */
static struct { bool known; uint32_t port, strm; int line; } g_fe;
#define FE_TERMINATED 0x10000000U
#define FE_END_OF_MESSAGE 0x01000000U      /* comms61s `y mask` on the S series */
static bool g_term_blocked;             /* set by scu1_process_tcb when a read must wait */
static int  g_term_writes;              /* screen writes completed */
static int  g_term_state;               /* 0 idle, 1 COMMAND key sent, 2 prompt written, 3 ENTER sent */
static bool g_term_have, g_term_reply;
static char g_term_line[128];
static uint8_t g_term_key;              /* the key the next identify reports */
static bool g_term_prompt;              /* the last write was the 8-byte "COMMAND:" prompt */

/* ---- Magnetic tape (device type 5) ----------------------------------------------------------------------------
 * tape80s's S-series chains (its CW table): 02 read forward, 12 read reverse, 62/72 read check, 83 write, A3 write tape
 * mark, 42/52 space block, 22/32 space to tape mark, 38 rewind, 58 unload, C3 erase, 0E/1E send property codes (plain
 * and qualified), 8D "assume sense".  The mechanism is byte 0 of the TCB's preamble (gdc03s: CCB_INIT=MECH<<24!I); mechanism
 * n of a cluster on stream s is the deck configured on stream s+n.  Images are .tap files as the GPC path uses (a 4-byte
 * little-endian length, the data, the length again; a zero length is a tape mark).  The primary status is byte 3 of TCBR
 * (gdc03s RESP0=CCB_RESP>>24<<8): 0x10 terminated, 0x02 tape mark, 0x04 long, 0x08 short, 0x80 failed; the low 16 bits are
 * the remaining byte count.  A rewind later raises an attention (identify returns [mech, 0x40]). */
bool cpu_tape_device_file(const system_t *sys, uint32_t port, uint32_t strm, char *path, size_t size, bool *writable);
#define TS_TERM  0x10000000u
#define TS_TM    0x02000000u
#define TS_LONG  0x04000000u
#define TS_SHORT 0x08000000u
#define TS_FAIL  0x80000000u
static struct { FILE *f; bool tried, writable; } g_mt[8][256];
static struct { bool due; uint32_t port, strm, mech, bits; uint64_t at; } g_mt_attn[8];
static uint32_t g_mt_last_mech, g_mt_last_bits;     /* what the next identify on a tape stream reports */

static FILE *scu1_mt_image(system_t *sys, uint32_t port, uint32_t strm, uint32_t mech, bool *writable)
{
    typeof(g_mt[0][0]) *t = &g_mt[port & 7u][(strm + mech) & 255u];
    if (!t->tried) {
        char path[256];
        t->tried = true;
        /* VME_MT_SWAP=<stream>=<file>: the IPL tape on that stream is only read by the bootstrap; once the supervisor drives the
         * deck (this function) it holds that labelled user tape instead (the operator's mount after the IPL). */
        const char *sw = getenv("VME_MT_SWAP"), *ent = NULL;     /* "<stream>=<file>[,<stream>=<file>...]" */
        for (const char *q = sw; q && *q; ) {
            if (strtoul(q, NULL, 0) == strm + mech && strchr(q, '=')) { ent = strchr(q, '=') + 1; break; }
            q = strchr(q, ','); if (q) q++;
        }
        if (ent) {
            snprintf(path, sizeof path, "%.*s", (int)strcspn(ent, ","), ent);
            t->writable = true;
            t->f = fopen(path, "r+b");
            if (!t->f) fprintf(stderr, "[MT] cannot open %s\n", path);
        } else if (cpu_tape_device_file(sys, port, strm + mech, path, sizeof path, &t->writable)) {
            t->f = fopen(path, t->writable ? "r+b" : "rb");
            if (!t->f) fprintf(stderr, "[MT] cannot open %s\n", path);
        }
    }
    *writable = t->writable;
    return t->f;
}
static uint32_t mt_len(FILE *f, bool *eof)
{
    uint8_t b[4];
    *eof = fread(b, 1, 4, f) != 4;
    return *eof ? 0u : (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}
static bool mt_back(FILE *f, bool *mark)
{
    uint8_t b[4];
    const long at = ftell(f);
    *mark = false;
    if (at < 4 || fseek(f, at - 4, SEEK_SET) || fread(b, 1, 4, f) != 4) return false;
    const long n = (long)((uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24);
    *mark = n == 0;
    return fseek(f, at - (n ? n + 8 : 4), SEEK_SET) == 0;
}
static bool mt_append(FILE *f, const uint8_t *data, uint32_t n)
{
    const uint8_t len[4] = { (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24) };
    if (fseek(f, ftell(f), SEEK_SET) || fwrite(len, 1, 4, f) != 4) return false;
    if (n && (fwrite(data, 1, n, f) != n || fwrite(len, 1, 4, f) != 4)) return false;
    fflush(f);
    return ftruncate(fileno(f), ftell(f)) == 0 && fseek(f, 0, SEEK_CUR) == 0;
}
static void mt_attention_later(system_t *sys, uint32_t port, uint32_t strm, uint32_t mech, uint32_t bits)
{
    if (scu1_trace()) fprintf(stderr, "[SCU1] queue tape attention strm %u mech %u bits %02X at %llu\n", strm, mech, bits, (unsigned long long)sys->master_beats);
    for (unsigned i = 0; i < 8u; i++) {
        if (g_mt_attn[i].due) continue;
        g_mt_attn[i].due = true; g_mt_attn[i].port = port; g_mt_attn[i].strm = strm; g_mt_attn[i].mech = mech;
        g_mt_attn[i].bits = bits; g_mt_attn[i].at = sys->master_beats + 400000u;
        return;
    }
}

static bool g_mt_abterm;   /* the last tape TCB ended abnormally (tape mark, long, short, failed): the stream interrupt carries STREAM ABTERM */
#define DCU_INT_ABTERM 0x00000400U
/* One tape TCB; returns the TCBR value. */
static uint32_t scu1_tape_command(system_t *sys, uint32_t tcb_base, uint32_t port, uint32_t strm, uint32_t op, uint32_t cmd)
{
    const uint32_t ste = scu1_ram_read32(sys, tcb_base + TCB1_OFFSET);
    const uint32_t len = scu1_ram_read32(sys, tcb_base + TCB2_OFFSET) & 0x3FFFFu;
    const uint32_t data = scu1_ram_read32(sys, tcb_base + TCB3_OFFSET);
    const uint32_t mech = scu1_tcb_byte(sys, tcb_base, 24) & 7u;
    bool writable = false, eof = false, mark = false;
    uint32_t phys = 0;
    if (op == 0x0Eu || op == 0x1Eu || op == 0x8Du) {            /* property codes / assume sense: no data worth sending */
        /* tape80s reads the three bytes into T_PROP1..3 (PROP2 = the mechanism's address, PROP3 bit 0x40 = no write ring) */
        bool w = false;
        (void)scu1_mt_image(sys, port, strm, mech, &w);
        if ((ste & 1u) && len && scu1_data_phys(sys, ste, data, len, true, &phys)) {
            const uint8_t pr[3] = { 0u, (uint8_t)mech, (uint8_t)(w ? 0u : 0x40u) };
            for (uint32_t i = 0; i < len; i++) mem_write8_phys(sys, phys + i, op == 0x8Du ? 0u : (i < 3u ? pr[i] : 0u));
        }
        return TS_TERM | 1u;
    }
    FILE *f = scu1_mt_image(sys, port, strm, mech, &writable);
    if (!f) return op == 0x38u ? (TS_TERM | 1u) : (TS_FAIL | TS_TERM | 1u);   /* an empty deck takes a rewind and never answers */
    const bool xfer = (ste & 1u) != 0;
    uint32_t st = TS_TERM, rbc = len;
    switch (op) {
    case 0x38u: case 0x58u:
        rewind(f);
        mt_attention_later(sys, port, strm, mech, op == 0x38u ? 0x40u : 0x80u);
        rbc = 0;
        break;
    case 0x42u: {
        const uint32_t n = mt_len(f, &eof);
        if (eof) st |= TS_FAIL; else if (n == 0u) st |= TS_TM; else fseek(f, (long)n + 4, SEEK_CUR);
        break;
    }
    case 0x52u:
        if (!mt_back(f, &mark)) st |= TS_FAIL; else if (mark) st |= TS_TM;
        break;
    case 0x22u:
        for (;;) {
            const uint32_t n = mt_len(f, &eof);
            if (eof) { st |= TS_FAIL; break; }
            if (n == 0u) { mt_attention_later(sys, port, strm, mech, 0x10u); break; }   /* skip to TM: the TCB ends normally, the mark is an attention */
            fseek(f, (long)n + 4, SEEK_CUR);
        }
        break;
    case 0x32u:
        do if (!mt_back(f, &mark)) { st |= TS_FAIL; break; } while (!mark);
        if (!(st & TS_FAIL)) mt_attention_later(sys, port, strm, mech, 0x10u);
        break;
    case 0x02u: case 0x62u: {
        const uint32_t n = mt_len(f, &eof);
        if (eof) { st |= TS_FAIL; break; }
        if (n == 0u) { st |= TS_TM; break; }
        const bool store = op == 0x02u && xfer && scu1_data_phys(sys, ste, data, len < n ? len : n, true, &phys);
        if (scu1_trace()) fprintf(stderr, "[SCU1] tape read n=%u len=%u xfer=%d store=%d phys=%08X\n", n, len, xfer, store, phys);
        for (uint32_t i = 0; i < n; i++) {
            const int c = fgetc(f);
            if (store && i < len) mem_write8_phys(sys, phys + i, (uint8_t)c);
        }
        fseek(f, 4, SEEK_CUR);
        rbc = n < len ? len - n : 0u;
        if (n < len) st |= TS_SHORT;      /* masked or not, the primary status says so (tape80s reads the length from it);  */
        if (n > len) st |= TS_LONG;       /* only an unmasked one ends the TCB abnormally */
        break;
    }
    case 0x83u: {
        static uint8_t buf[0x40000];
        if (!writable || len == 0u || len > sizeof buf || !xfer || !scu1_data_phys(sys, ste, data, len, false, &phys)) { st |= TS_FAIL; break; }
        for (uint32_t i = 0; i < len; i++) buf[i] = mem_read8_phys(sys, phys + i);
        if (!mt_append(f, buf, len)) st |= TS_FAIL; else rbc = 0;
        break;
    }
    case 0xA3u:
        if (!writable || !mt_append(f, NULL, 0u)) st |= TS_FAIL;
        break;
    case 0xC3u:
        if (!writable) st |= TS_FAIL;
        break;
    default:
        st |= TS_FAIL;
        break;
    }
    if (cmd & 0x02000000u) st &= ~TS_TM;                 /* IGN TM (tape80s CW bit): a tape mark counts as the block skipped, not as a stop */
    g_mt_abterm = (st & (TS_FAIL | TS_TM)) != 0 || ((st & TS_SHORT) && !(cmd & 0x8000u)) || ((st & TS_LONG) && !(cmd & 0x4000u));
    return st | (rbc & 0xFFFFu);
}

/* EMAS2 TCB Processing with full channel I/O support */
static void scu1_process_tcb(system_t *sys, uint32_t tcb_base, uint32_t port, uint32_t strm)
{
    /* Read TCB command word */
    uint32_t tcb_cmd = scu1_ram_read32(sys, tcb_base + TCB0_OFFSET);
    uint32_t tcb_ste = scu1_ram_read32(sys, tcb_base + TCB1_OFFSET);
    uint32_t tcb_desc = scu1_ram_read32(sys, tcb_base + TCB2_OFFSET);
    uint32_t tcb_dest = scu1_ram_read32(sys, tcb_base + TCB3_OFFSET);
    
    /* EMAS ORs command bits into TCB0 (stboot1s.asm): READF 0x02, REWIND 0x38,
     * SKIPD 0x200.  Decode by bit, not by comparing the whole word. */
    uint32_t cmd = tcb_cmd;
    
    const uint32_t op = cmd & 0xFFU;     /* stboot1s ORs its command into the low byte (READF 02, REWIND 38) */

    uint32_t dp0 = 0, dp1 = 0;
    uint32_t phys_tmp;
    const bool dev_present = cpu_stream_properties(sys, port, 0, strm, &dp0, &dp1);
    const uint32_t dtype = dp0 >> 24;
    if (dev_present && dtype == 5u && op != TCB_CMD_SENDPROP && op != TCB_CMD_SENSE && op != TCB_CMD_IDENTIFY) {
        const uint32_t resp = scu1_tape_command(sys, tcb_base, port, strm, op, cmd);
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, resp);
        g_scu1_ports[0].tcb_response = resp;
        return;
    }
    if (dev_present && dtype == 5u && op == TCB_CMD_IDENTIFY) {
        if (tcb_desc >= 2 && scu1_data_phys(sys, tcb_ste, tcb_dest, 2, true, &phys_tmp)) {
            mem_write8_phys(sys, phys_tmp, (uint8_t)g_mt_last_mech);
            mem_write8_phys(sys, phys_tmp + 1, (uint8_t)g_mt_last_bits);
        }
        g_mt_last_bits = 0;
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, TCBR_OK_MASK);
        g_scu1_ports[0].tcb_response = TCBR_OK_MASK;
        return;
    }
    if (dev_present && dtype == 14u && op != TCB_CMD_SENDPROP && op != TCB_CMD_SENSE) {
        uint32_t resp = FE_TERMINATED, phys;
        if (!g_fe.known) { g_fe.known = true; g_fe.port = port; g_fe.strm = strm; }
        if (op == TCB_CMD_IDENTIFY) {
            if (tcb_desc >= 2 && scu1_data_phys(sys, tcb_ste, tcb_dest, 2, true, &phys)) { mem_write8_phys(sys, phys, 0); mem_write8_phys(sys, phys + 1, 0x80u); }   /* gdc03s: RESP0 = ATTENTION or ATTN << 8, which comms61s expects as X8000 */
        } else if (op == 0x85u) {                                    /* write control: the line the next transfer is for */
            if (tcb_desc >= 4 && scu1_data_phys(sys, tcb_ste, tcb_dest, 4, false, &phys)) {
                uint32_t name = 0;
                for (uint32_t i = 0; i < 4; i++) name = name << 8 | mem_read8_phys(sys, phys + i);
                g_fe.line = (int16_t)(name >> 16);
            } else resp = TCBR_ERROR_MASK;
        } else if (op == TCB_CMD_READ || op == 0x83u) {
            static uint8_t fbuf[FEP_MAX_TRANSFER];
            const uint32_t room = tcb_desc, take = room < sizeof fbuf ? room : (uint32_t)sizeof fbuf;
            bool end = false;
            uint32_t n = 0;
            if (take && !scu1_data_phys(sys, tcb_ste, tcb_dest, take, op == TCB_CMD_READ, &phys)) resp = TCBR_ERROR_MASK;
            else {
                if (op == TCB_CMD_READ) {
                    n = fep_to_host(g_fe.line, fbuf, take, &end);
                    for (uint32_t i = 0; i < n; i++) mem_write8_phys(sys, phys + i, fbuf[i]);
                } else {
                    for (uint32_t i = 0; i < take; i++) fbuf[i] = mem_read8_phys(sys, phys + i);
                    n = fep_from_host(g_fe.line, fbuf, take, &end);
                }
                resp = FE_TERMINATED | (end ? FE_END_OF_MESSAGE : 0u) | ((room - n) & 0xFFFFu);
            }
        }
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, resp);
        g_scu1_ports[0].tcb_response = resp;
    } else if (dev_present && (dtype == 8u || dtype == 6u) && op != TCB_CMD_SENDPROP && op != TCB_CMD_SENSE) {
        uint32_t resp = TCBR_OK_MASK, phys;
        if (getenv("VME_LP_TRACE")) fprintf(stderr, "[SCU1] type %u stream %u tcb op %02X cmd %08X ste %08X desc %u dest %08X\n", dtype, strm, op, tcb_cmd, tcb_ste, tcb_desc, tcb_dest);
        if (dtype == 8u && !g_term.known) { g_term.known = true; g_term.port = port; g_term.strm = strm; }
        if (op == TCB_CMD_IDENTIFY) {
            if (tcb_desc >= 2 && scu1_data_phys(sys, tcb_ste, tcb_dest, 2, true, &phys)) {
                mem_write8_phys(sys, phys, 0);
                mem_write8_phys(sys, phys + 1, dtype == 8u ? g_term_key : 0u);
            }
            g_term_key = 0;
        } else if (op == TCB_CMD_READ) {
            if (dtype == 8u && !(g_term_have && g_term_state == 3)) {
                g_term_blocked = true;                       /* waits for the operator */
                return;
            }
            if (dtype == 8u && tcb_desc <= 4096u && scu1_data_phys(sys, tcb_ste, tcb_dest, tcb_desc, true, &phys)) {
                const char *line = g_term_line + (g_term_reply ? 1 : 0);
                const size_t n = strlen(line);
                for (uint32_t i = 0; i < tcb_desc; i++)
                    mem_write8_phys(sys, phys + i, i < n ? cpu_ascii_to_ebcdic((uint8_t)line[i]) : (i == n ? 0x1Du : 0x40u));
                g_term_have = false; g_term_state = 0;
            } else resp = TCBR_ERROR_MASK;
        } else if (op == 0x83u) {                            /* write */
            uint8_t buf[4096];
            if (tcb_desc <= sizeof buf && scu1_data_phys(sys, tcb_ste, tcb_dest, tcb_desc, false, &phys)) {
                for (uint32_t i = 0; i < tcb_desc; i++) buf[i] = mem_read8_phys(sys, phys + i);
                cpu_console_text(buf, tcb_desc, strm, dtype);
                if (dtype == 6u) resp &= ~0xFFFFu;      /* the low half of TCBR is the residual count: lp adaptor (comms61s) works out what it sent from it */
                if (dtype == 8u) {
                    g_term_writes++;
                    if (g_term_state == 1 && tcb_desc == 8u && buf[0] == 0xC3u) g_term_prompt = true;   /* "COMMAND:" */
                }
            } else {
                fprintf(stderr, "[SCU1] type %u stream %u write of %u bytes failed to map: ste=%08X addr=%08X\n", dtype, strm, tcb_desc, tcb_ste, tcb_dest);
                resp = TCBR_ERROR_MASK;
            }
        }                                                    /* init, write control, others: accepted */
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, resp);
        g_scu1_ports[0].tcb_response = resp;
    } else if (dev_present && scu1_is_disc_class(dp0) && op != TCB_CMD_SENDPROP && op != TCB_CMD_IDENTIFY) {
        FILE *save_fp = NULL; dcu2_drive_type_t save_type = sys->dcu2.drive_type;
        const bool own = dcu2_unit_select(sys, port, strm, &save_fp, &save_type);
        if (getenv("VME_DISCLOG")) fprintf(stderr, "[DISC] port %u stream %u %s\n", port, strm, own ? "own image" : "shared image");
        uint32_t resp = scu1_disc_command(sys, tcb_base, op, cmd, dp0);
        if (own) { sys->dcu2.image_fp = save_fp; sys->dcu2.drive_type = save_type; }
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, resp);
        g_scu1_ports[0].tcb_response = resp;
    } else if (op == TCB_CMD_SENDPROP || op == TCB_CMD_SENSE || op == TCB_CMD_IDENTIFY) {
        /* DCU-level stream commands.  Send-properties returns the device's eight property bytes (the words
         * cpu.c builds for the GPC path); sense returns zeroed sense bytes; identify returns no data.  An
         * unconfigured stream returns zero properties.  TCB2 is the byte count, TCB3 the buffer's virtual address. */
        uint32_t resp = TCBR_OK_MASK | (dev_present && dtype == 5u && op == TCB_CMD_SENSE ? 0x0C000000u : 0u);   /* GROPE keeps an MT whose sense carries CR80 */
        uint32_t n = op == TCB_CMD_SENDPROP ? 8u : op == TCB_CMD_SENSE ? 12u : 0u;
        if (n > tcb_desc) n = tcb_desc;
        if (n) {
            uint32_t w[3] = {0, 0, 0}, phys;
            if (op == TCB_CMD_SENDPROP && (cmd & 0x00010000u) && scu1_dcu2_initialised(port)) {
                /* A DCU2's STREAM properties (command X'2C41400E', as against X'2C40400E' for the device's): grope22s's first
                 * read of each stream (DEV = byte 0: high nibble 0 = no such stream, 1 = no more streams, else it exists)
                 * and chop22bs's init read of stream 1, whose byte 5 is the DCU hardware number (DCU2HWN; sup29gs IST14I
                 * reports "Unit int.??" if that is 0).  The hardware number is the SCU port.  Only the fields EMAS reads
                 * are modelled; the rest of the word is zero. */
                uint32_t p0, p1, last = 0;
                for (int i = 0; i < sys->device_layout.num_devices && i < MAX_DEVICES; i++) {
                    const device_info_t *d = &sys->device_layout.devices[i];
                    const uint32_t ds = (uint32_t)strtoul(d->stream, NULL, 0);
                    if (d->port == port && d->trunk == 0 && ds > last) last = ds;
                }
                const bool exists = cpu_stream_properties(sys, port, 0, strm, &p0, &p1);
                w[0] = exists ? 0x20000000u : (strm > last ? 0x10000000u : 0u);
                w[1] = (port & 0xFFu) << 16;
            } else if (op == TCB_CMD_SENDPROP) {
                uint32_t p0 = 0, p1 = 0;
                if (cpu_stream_properties(sys, port, 0, strm, &p0, &p1)) { w[0] = p0; w[1] = p1; }
            }
            if (scu1_data_phys(sys, tcb_ste, tcb_dest, n, true, &phys)) {
                for (uint32_t i = 0; i < n; i++) mem_write8_phys(sys, phys + i, (uint8_t)(w[i >> 2] >> (24 - 8 * (i & 3))));
            } else {
                resp = TCBR_ERROR_MASK;
            }
        }
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, resp);
        g_scu1_ports[0].tcb_response = resp;
    } else if (op == TCB_CMD_REWIND) {
        raw_tape_rewind(0);
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, TCBR_OK_MASK);
        g_scu1_ports[0].tcb_response = TCBR_OK_MASK;
    } else if (op == TCB_CMD_READ) {
        /* TCB READ command - read stream data */
        uint32_t actual = 0;
        uint8_t tmp[4096];
        uint32_t toread = tcb_desc;
        uint32_t dest_phys = 0;
        
        if (toread > sizeof(tmp)) toread = sizeof(tmp);
        int skip_data = (cmd & TCB_CMD_SKIPD) != 0;

        /* SKIPD ("skip data", stboot1s.asm SKIPD X'200') still reads the next record -- so a
         * tape mark is noticed and the tape moves on one record -- but nothing is transferred.
         * stboot1s uses it to run forward to the double tape mark in front of CHOPSUPE. */
        if (skip_data) toread = sizeof(tmp);

        /* TCB3 is a guest virtual address. Check the whole destination range
         * before consuming a record, so a bad buffer leaves the tape in place. */
        if (!skip_data && toread > 0 && !scu1_translate_range(sys, tcb_dest, toread, &dest_phys)) {
            scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, TCBR_ERROR_MASK);
            g_scu1_ports[0].tcb_response = TCBR_ERROR_MASK;
            return;
        }
        
        /* EMAS2 tape I/O operation */
        int ret = raw_tape_read_forward(0, tmp, toread, &actual);
        
        if (actual > 0 && !skip_data) {
            /* Write data to destination, through the translated range */
            for (uint32_t i = 0; i < actual; i++) {
                mem_write8_phys(sys, dest_phys + i, tmp[i]);
            }
        }
        
        /* Check for filemark or error conditions */
        uint32_t status = raw_tape_status(0);
        if ((status & RAW_TAPE_STAT_FILEMARK) || actual == 0 || ret != 0) {
            /* Transfer marked - filemark or end of stream */
            scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, TCBR_OK_MASK | TMMASK);
        } else {
            /* Normal termination */
            scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, TCBR_OK_MASK);
        }
        
        /* Update TCB response word */
        g_scu1_ports[0].tcb_response = scu1_ram_read32(sys, tcb_base + TCBR_OFFSET);
    } else {
        /* Unsupported command - error response */
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, TCBR_ERROR_MASK);
        g_scu1_ports[0].tcb_response = TCBR_ERROR_MASK;
    }
}

/* Translate a guest virtual address for a read of one word. */
static bool scu1_translate_read(system_t *sys, uint32_t vaddr, uint32_t *phys_out)
{
    uint32_t p = mmu_translate_quiet(sys, vaddr, cpu_get_acr(sys), MEM_ACCESS_READ);
    if (p == ~0u) return false;
    *phys_out = p;
    return true;
}

/* TCBs the DCU1 and stboot1s hand us are chained through NTCB (word 4, a guest virtual address).
 * disc23s.imp:1437 clears 0x00400000 in the last TCB of a request, so that bit is taken to be the
 * chain flag (inferred from usage, not documented).  A chain is followed only while the flag is set,
 * NTCB is non-zero and the TCB just run ended normally (TCBR non-zero, bits 31/30 clear, no tape
 * mark).  The hop limit stops a looped chain. */
#define SCU1_TCB_CHAIN_FLAG  0x00400000U
#define SCU1_MAX_CHAIN       64

static bool scu1_run_chain(system_t *sys, uint32_t tcb_base, uint32_t port, uint32_t strm)
{
    for (int hops = 0; hops < SCU1_MAX_CHAIN; hops++) {
        uint32_t cmd  = scu1_ram_read32(sys, tcb_base + TCB0_OFFSET);
        uint32_t next = scu1_ram_read32(sys, tcb_base + TCB4_OFFSET);
        g_term_blocked = false; g_mt_abterm = false;
        scu1_process_tcb(sys, tcb_base, port, strm);
        if (g_term_blocked) {
            g_term_blocked = false;
            g_term_pend.active = true; g_term_pend.tcb_phys = tcb_base; g_term_pend.port = port; g_term_pend.strm = strm;
            return false;
        }
        uint32_t resp = scu1_ram_read32(sys, tcb_base + TCBR_OFFSET);
        if (scu1_trace()) fprintf(stderr, "[SCU1] @%llu port %u stream %u TCB %08X cmd %08X ste %08X len %u data %08X -> resp %08X pre %08X\n", (unsigned long long)sys->master_beats, port, strm, tcb_base, cmd,
                                  scu1_ram_read32(sys, tcb_base + TCB1_OFFSET), scu1_ram_read32(sys, tcb_base + TCB2_OFFSET),
                                  scu1_ram_read32(sys, tcb_base + TCB3_OFFSET), resp, scu1_ram_read32(sys, tcb_base + 24));
        if (!(cmd & SCU1_TCB_CHAIN_FLAG) || next == 0) return true;
        if (resp == 0 || (resp & OKMASK) != 0 || (resp & TMMASK) != 0) return true;
        if (!scu1_translate_read(sys, next, &tcb_base)) return true;
    }
    return true;
}


/* ---- S series DCU2 ------------------------------------------------------------------------------------------------
 * EMAS starts a DCU2 stream with a hardware CALL through its Unit Table entry (grope22s.imp FIRE IO, gdc03s.imp FIRE DCU2).
 * The entry's first two words are the descriptor X'E7000000', PP; FMN, SP, STRM and FLAGS follow at +8.  The call returns
 * 0 in ACC if the stream accepted the request; the TCB chain then runs and completion is a class-14 (Unit) interrupt whose
 * parameter is (sub-class << 16) | the entry's index in the Unit Table (sup29gs.imp IST14I: entry = UT VA + (param & X'FFFF') * 64;
 * sub-class 0 normal termination, 1 abnormal termination, 4 attention).  UTBA (OCP line 5) holds the table's address. */
#define SCU1_UNITQ_SIZE 64
static uint32_t g_unitq[SCU1_UNITQ_SIZE];
static unsigned g_unitq_head, g_unitq_count;

bool scu1_unit_peek(uint32_t *word)
{
    if (g_unitq_count == 0) return false;
    *word = g_unitq[g_unitq_head];
    return true;
}
void scu1_unit_pop(void)
{
    if (g_unitq_count == 0) return;
    g_unitq_head = (g_unitq_head + 1) % SCU1_UNITQ_SIZE;
    g_unitq_count--;
}
bool scu1_unit_pending(void) { return g_unitq_count != 0; }

static void scu1_queue_unit(system_t *sys, uint32_t word)
{
    if (g_unitq_count < SCU1_UNITQ_SIZE) {
        g_unitq[(g_unitq_head + g_unitq_count) % SCU1_UNITQ_SIZE] = word;
        g_unitq_count++;
    }
    cpu_raise_interrupt(sys, INT_PRIO_UNIT);
}

bool scu1_unit_call(system_t *sys, uint32_t ut_va, uint32_t act, uint32_t tcb_va, uint32_t *result)
{
    uint32_t ph, w8;
    *result = 0;
    if (!scu1_translate_read(sys, ut_va + 8u, &ph)) return false;
    w8 = mem_read32_phys(sys, ph);
    const uint32_t port = w8 >> 24, strm = (w8 >> 8) & 0xFFu;
    const uint32_t utba = sys->ocp.reg[5];
    const uint32_t index = (ut_va - utba) / 64u;
    if (scu1_trace() || getenv("VME_DCU_TRACE"))
        fprintf(stderr, "[DCU2] @%llu unit call UT %08X (index %u) fmn %u stream %u act %u TCB %08X\n",
                (unsigned long long)sys->master_beats, ut_va, index, port, strm, act, tcb_va);
    switch (act) {
        case 2u: {                                   /* START STREAM: run the TCB chain, then interrupt */
            uint32_t tcb;
            if (!scu1_translate_read(sys, tcb_va, &tcb)) { *result = 1; return true; }
            g_mt_abterm = false;
            const bool done = scu1_run_chain(sys, tcb, port, strm);
            if (done) scu1_queue_unit(sys, (g_mt_abterm ? 1u : 0u) << 16 | (index & 0xFFFFu));
            return true;
        }
        case 1u: case 5u: case 6u:                   /* reserve, release, reset: accepted; completion is a "control term" unit
                                                      * interrupt (any sub-class but 0, 1 and 4: IST14I gives it the DCU1 connect-term
                                                      * word X'201000', which is what GROPE's PINT wait after FIRE IO(0,1) is for) */
            scu1_queue_unit(sys, 2u << 16 | (index & 0xFFFFu));
            return true;
        default:
            *result = 1;
            return true;
    }
}

/* Host console input for the S-series terminal: the same COMMAND / prompt / ENTER / read sequence the GPC path uses
 * (cpu.c gpc_host_poll), fed from VME_OPER_INPUT=<file> or VME_OPER_STDIN=1. */
void scu1_poll(system_t *sys)
{
    for (unsigned i = 0; i < 8u; i++) {                       /* tape attentions that have come due */
        if (!g_mt_attn[i].due || sys->master_beats < g_mt_attn[i].at || scu1_interrupt_words_pending()) continue;
        g_mt_last_mech = g_mt_attn[i].mech; g_mt_last_bits = g_mt_attn[i].bits;
        scu1_queue_interrupt(sys, g_mt_attn[i].port << 24 | DCU_INT_ATTENTION | g_mt_attn[i].strm);
        if (scu1_trace()) fprintf(stderr, "[SCU1] tape attention mech %u bits %02X at %llu\n", g_mt_last_mech, g_mt_last_bits, (unsigned long long)sys->master_beats);
        g_mt_attn[i].due = false;
        break;
    }
    if (g_fe.known) {                                         /* the front end: its TCP line, and asking for attention */
        fep_net_poll();
        if (fep_wants_attention() && !scu1_interrupt_words_pending()) {
            scu1_queue_interrupt(sys, g_fe.port << 24 | DCU_INT_ATTENTION | g_fe.strm);
            fep_attention_sent();
        }
    }
    static FILE *fin; static bool opened, stdin_mode, eof;
    if (!opened) {
        opened = true;
        const char *path = sys->config.oper_input;       /* [device] input = a file, or stdin */
        if (strcmp(path, "stdin") == 0) stdin_mode = true;
        else if (*path) fin = fopen(path, "r");
    }
    if (scu1_trace()) { static uint64_t nx; if (sys->master_beats >= nx) { nx = sys->master_beats + 2000000000ull; fprintf(stderr, "[SCU1] poll@%llu known %d writes %d intq %d state %d have %d\n", (unsigned long long)sys->master_beats, g_term.known, g_term_writes, scu1_interrupt_words_pending(), g_term_state, g_term_have); } }
    if (!g_term.known || g_term_writes < 2 || scu1_interrupt_words_pending()) return;
    if (sys->master_beats < sys->config.oper_after) return;   /* input_after = <beats>: hold the operator's input back until then */
    if (!g_term_have && !eof && g_term_state == 0 && !g_term_pend.active) {
        if (fin) {
            if (fgets(g_term_line, sizeof g_term_line, fin)) { g_term_line[strcspn(g_term_line, "\r\n")] = 0; g_term_have = true; }
            else eof = true;
        } else if (stdin_mode) {
            if (cpu_oper_stdin_line(g_term_line, sizeof g_term_line, &eof)) g_term_have = true;
        }
        if (g_term_have) g_term_reply = g_term_line[0] == '<';
    }
    if (!g_term_have) return;
    const uint32_t word = g_term.port << 24 | DCU_INT_ATTENTION | g_term.strm;
    if (scu1_trace()) { static int n; if (n++ < 20) fprintf(stderr, "[SCU1] poll: state %d have %d pend %d prompt %d\n", g_term_state, g_term_have, g_term_pend.active, g_term_prompt); }
    if (g_term_state == 0 && !g_term_pend.active) {
        g_term_key = g_term_reply ? 0x80u : 0x20u;           /* a reply needs only ENTER */
        g_term_state = g_term_reply ? 3 : 1;
        scu1_queue_interrupt(sys, word);
    } else if (g_term_state == 1 && g_term_prompt) {
        g_term_prompt = false; g_term_state = 3; g_term_key = 0x80u;
        scu1_queue_interrupt(sys, word);
    } else if (g_term_state == 3 && g_term_pend.active) {    /* the read is waiting */
        g_term_pend.active = false;
        if (scu1_run_chain(sys, g_term_pend.tcb_phys, g_term_pend.port, g_term_pend.strm))
            scu1_queue_interrupt(sys, g_term_pend.port << 24 | DCU_INT_STREAM_INT | DCU_INT_TTERM | g_term_pend.strm);
    }
}

void scu1_block3_write64(system_t *sys, uint32_t addr, uint64_t data)
{
    uint32_t port = (addr >> 22) & 0x07U;
    uint32_t reg = addr & 0x7FU;
    
    if (port > 7) port = 0;
    
    switch (reg) {
        case SCU1_REG_CFLAGA:
            /* Channel flag address - used by EMAS2 for connect/start */
            g_scu1_ports[port].cflaga = data;
            
            {
                const uint32_t hi = (uint32_t)(data >> 32), lo = (uint32_t)data;
                const uint32_t op = lo >> 24;            /* gdc03s ACTIVATE: 1 start, 2 disconnect, 3 connect */
                const uint32_t strm = lo & 0xFFU;
                if (scu1_trace()) fprintf(stderr, "[SCU1] port %u activate hi %08X lo %08X\n", port, hi, lo);
                bool fired = false;
                if (hi == 0x80000000U) {
                    /* stboot1s's channel flag (CFLAG1): run the TCB base latched through CCFLAGA. */
                    g_scu1_ports[port].cflaga = 0ULL;
                    if (g_scu1_ports[port].tcb_base_set)
                        scu1_run_chain(sys, g_scu1_ports[port].tcb_base, port, strm);
                    fired = true;
                } else if (op >= 1 && op <= 3) {
                    /* DCU1 activate word, as CHOPSUPE and gdc03s write it: high word = TCB virtual address,
                     * low word = op<<24 | stream.  Connect and disconnect only set the stream's state. */
                    g_scu1_ports[port].cflaga = 0ULL;
                    uint32_t p0, p1;
                    const bool present = cpu_stream_properties(sys, port, 0, strm, &p0, &p1);
                    if (op == 3) {
                        g_scu1_ports[port].stream_connected[strm >> 5] |= 1u << (strm & 31);
                        /* GROPE accepts a stream only after a connect-term interrupt naming it (grope22s DO). */
                        if (present) scu1_queue_interrupt(sys, port << 24 | DCU_INT_CONNECT_TERM | strm);
                    } else if (op == 2) {
                        g_scu1_ports[port].stream_connected[strm >> 5] &= ~(1u << (strm & 31));
                        if (present) scu1_queue_interrupt(sys, port << 24 | DCU_INT_DISCONNECT_TERM | strm);
                    } else {
                        uint32_t phys;
                        if (scu1_translate_read(sys, hi, &phys)) {
                            if (scu1_run_chain(sys, phys, port, strm))
                                scu1_queue_interrupt(sys, port << 24 | DCU_INT_STREAM_INT | DCU_INT_TTERM | (g_mt_abterm ? DCU_INT_ABTERM : 0u) | strm);
                        }
                    }
                    fired = true;
                }
                if (fired) {
                    /* A completed channel operation clears the poll flag so a guest
                     * polling PCFLAGA (FIREIO's CST poll) sees zero and completes. */
                    g_scu1_ports[port].pcflaga = 0ULL;
                    g_scu1_ports[port].interrupt_pending = true;
                    /* stboot1s's form IDLEs on the console I/O class; the DCU1 form queued its own class-4
                     * interrupt above. */
                    if (hi == 0x80000000U) cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
                }
            }
            break;
            
        case SCU1_REG_PCFLAGA:
            /* Poll channel flag - used by EMAS2 for polling */
            g_scu1_ports[port].pcflaga = data;
            break;
            
        case SCU1_REG_CCFLAGA:
            /* Connect channel flag - EMAS2 connect operation / stream area base */
            g_scu1_ports[port].ccflaga = data;
            
            /* If a dynamic stream area / TCB base address was provided (e.g. EMAS CCARA2) */
            if ((uint32_t)(data & 0xFFFFFFFFULL) != 0) {
                /* The word stboot1s stores here is the real address of the TCB area with the
                 * "fixed & available" bits of its page-table entry or'd in (FIXA = X'80000001'
                 * in stboot1s.asm: OR FIXA; ST STEAD; ST CCARA2).  The address is what is left
                 * once those two bits are removed and the word aligned. */
                g_scu1_ports[port].tcb_base = (uint32_t)(data & 0x7FFFFFFCULL);
                g_scu1_ports[port].tcb_base_set = true;
            }
            
            /* Latch only: the stream base does not start an operation.  The
             * channel operation starts on the CFLAGA trigger. */
            break;
            
        case SCU1_REG_CRESP0:
            /* Command response 0 register */
            g_scu1_ports[port].cresp0 = data;
            break;
            
        case SCU1_REG_CRESP1:
            /* Command response 1 register */
            g_scu1_ports[port].cresp1 = data;
            break;
            
        default:
            /* Other registers - update DCU status */
            g_scu1_ports[port].dcu_status = data;
            break;
    }
}

uint64_t scu1_block3_read64(system_t *sys, uint32_t addr)
{
    (void)sys;
    uint32_t port = (addr >> 22) & 0x07U;
    uint32_t reg = addr & 0x7FU;
    
    if (port > 7) port = 0;
    
    switch (reg) {
        case SCU1_REG_CFLAGA:
            return g_scu1_ports[port].cflaga;
            
        case SCU1_REG_PCFLAGA:
            /* Clear interrupt pending on read */
            g_scu1_ports[port].interrupt_pending = false;
            return g_scu1_ports[port].pcflaga;
            
        case SCU1_REG_CCFLAGA:
            return g_scu1_ports[port].ccflaga;
            
        case SCU1_REG_CRESP0:
            return g_scu1_ports[port].cresp0;
            
        case SCU1_REG_CRESP1:
            /* Clear interrupt pending on read */
            g_scu1_ports[port].interrupt_pending = false;
            return g_scu1_ports[port].cresp1;
            
        case SCU1_REG_DCU:
            return g_scu1_ports[port].dcu_status;
            
        case SCU1_REG_TCBR:
            /* Read TCBR response word; only valid after a TCB base was latched */
            if (g_scu1_ports[port].tcb_base_set)
                g_scu1_ports[port].tcb_response = scu1_ram_read32(sys, g_scu1_ports[port].tcb_base + TCBR_OFFSET);
            return g_scu1_ports[port].tcb_response;
            
        default:
            return 0ULL;
    }
}

void scu1_configure_devices(system_t *sys)
{
    /* Configure SCU1 infrastructure for EMAS2 */
    printf("[SCU1] Configuring EMAS2 SCU1 block-3 channel I/O support\n");
    
    /* Set up SCU1 infrastructure based on detected type */
    bool is_scu1 = scu1_is_scu1_infrastructure(sys);
    
    if (is_scu1) {
        printf("[SCU1] SCU1 infrastructure detected - enabling full EMAS2 support\n");
        
        /* Initialize SCU1 ports */
        scu1_init();
        
        /* Configure TCB base address for EMAS2 */
        g_scu1_ports[0].infrastructure = SCU1_INFRA_CODE;
        
        printf("[SCU1] EMAS2 SCU1 block-3 support enabled successfully\n");
    } else {
        printf("[SCU1] WARNING: EMAS2 requires SCU1 infrastructure (code 0x01)\n");
    }
}
