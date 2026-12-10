#include "include/vme.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#define NUM_MEMORY_BANKS 4
#define LATENCY_BANK_HIT 1
#define LATENCY_BANK_MISS 3

typedef struct mem_page_node {
    uint32_t page;
    uint8_t *data;
    struct mem_page_node *next;
} mem_page_node_t;

static mem_page_node_t *page_map[PAGE_MAP_HASH_SIZE];

static uint32_t page_hash(uint32_t page) {
    return (page * 2654435761u) & (PAGE_MAP_HASH_SIZE - 1);
}

static mem_page_node_t *page_lookup(uint32_t page) {
    uint32_t idx = page_hash(page);
    mem_page_node_t *node = page_map[idx];
    while (node) {
        if (node->page == page) return node;
        node = node->next;
    }
    return NULL;
}

static mem_page_node_t *page_ensure(uint32_t page) {
    uint32_t idx = page_hash(page);
    mem_page_node_t *node = page_map[idx];
    while (node) {
        if (node->page == page) {
            if (!node->data) {
                node->data = (uint8_t *)calloc(1, MEMORY_PAGE_SIZE);
                if (!node->data) {
                    printf("[MEM_ERR] Failed to allocate page %u\n", page);
                }
            }
            return node;
        }
        node = node->next;
    }
    node = (mem_page_node_t *)malloc(sizeof(mem_page_node_t));
    if (!node) return NULL;
    node->page = page;
    node->data = (uint8_t *)calloc(1, MEMORY_PAGE_SIZE);
    if (!node->data) {
        /* Do not link the node before the payload is known good, or a failed
         * allocation leaves a freed node at the head of the bucket. */
        printf("[MEM_ERR] Failed to allocate page %u\n", page);
        free(node);
        return NULL;
    }
    node->next = page_map[idx];
    page_map[idx] = node;
    return node;
}

/* ============================================================================
 *  LOCAL SEGMENT TABLE CODEC
 * ============================================================================
 * The LST lives in the main store as 8-byte big-endian descriptors. The host
 * bitfield struct is never cast over store bytes; the codec below is the
 * single definition of the on-media format, so guest tools and the MMU
 * cannot disagree about where the limit, the ring or the base live.
 */

/* The entry is a big-endian 64-bit double word, written here as two 32-bit words.  The layout is
 * the one the real software uses -- CHOPFIX's `ST ENTRY` (cfix7as.imp), the supervisor's own
 * table builders (`LST(1)=X'00F0000080000001'!LCACR<<56!addr`, `E_LIM&X'0003FF80'` in com40s)
 * and the device areas in comms61s (`lst0=x'02201000'` read 2, write 2, one epage, `lst1=
 * x'80000001'!realaddr`):
 *
 *   word 0  bit 2   NS non-slaved          0x20000000
 *           bit 3   X  execute             0x10000000   (APF: "exec 1 bit, write 4, read 4")
 *           bits 4-7   write key t2        0x0F000000
 *           bits 8-11  read key t1         0x00F00000
 *           bit 1   P  paged               0x40000000   } EMAS: LST(0)=X'41500380..' is the paged stack segment,
 *           bit 13  I  shared              0x00040000   } spare bits after the keys
 *           bits 14-24 segment limit       0x0003FF80   (128-byte units)
 *           bits 25-31 use field           0x0000007F   (spare; software-defined)
 *   word 1  bit 32  A  available           0x80000000   (NOT in word 0: every table builder ORs
 *                                                         X'80000001' into the second word)
 *           bit 34  referenced             0x20000000   } hardware-set usage bits, as PSD 4.1.3
 *           bit 35  written                0x10000000   }
 *           bits 36-62 real address        0x0FFFFFFE   (the PST base register keeps 0x0FFFFFC0)
 *           bit 63  F  fixed               0x00000001
 *
 * Earlier this codec followed a reading of PSD 2.5.1 4.1.3 that put A at bit 2, the keys at bits
 * 26-33 and F at bit 25.  That reading could not boot CHOPSUPE, whose image carries entries
 * built by CHOPFIX in the layout above; the keys' placement there was already noted as a
 * compromise.  The protection rule itself is unchanged: access is permitted when the key is not
 * less than the ACR.  The execute bit is stored and returned but never checked ("no execute
 * key": executing needs only read access). */
static void lst_encode(uint8_t be[8], const segment_descriptor_t *d) {
    uint32_t w0 = 0, w1 = 0;
    w0 |= d->not_slaveable ? 0x20000000u : 0;
    w0 |= d->exec          ? 0x10000000u : 0;
    w0 |= (uint32_t)(SEG_APF_WRITE_KEY(d) & 0xF) << 24;
    w0 |= (uint32_t)(SEG_APF_READ_KEY(d)  & 0xF) << 20;
    w0 |= d->paged         ? 0x40000000u : 0;
    w0 |= d->shared        ? 0x00040000u : 0;
    w0 |= (uint32_t)(d->limit & 0x7FFu) << 7;
    w0 |= (uint32_t)(d->use & 0x7Fu);
    w1 |= d->available     ? 0x80000000u : 0;
    w1 |= d->referenced    ? 0x20000000u : 0;
    w1 |= d->written       ? 0x10000000u : 0;
    w1 |= d->real_addr & 0x0FFFFFFEu;
    w1 |= d->fixed         ? 1u : 0;
    for (int i = 0; i < 4; i++) {
        be[i]     = (uint8_t)(w0 >> (24 - 8 * i));
        be[4 + i] = (uint8_t)(w1 >> (24 - 8 * i));
    }
}

/* Exposed for the codec round-trip in the test suite. */
void lst_encode_for_test(uint8_t be[8], const segment_descriptor_t *d) {
    lst_encode(be, d);
}

static void lst_decode(segment_descriptor_t *d, const uint8_t be[8]) {
    uint32_t w0 = 0, w1 = 0;
    for (int i = 0; i < 4; i++) { w0 = (w0 << 8) | be[i]; w1 = (w1 << 8) | be[4 + i]; }
    d->not_slaveable = (w0 & 0x20000000u) != 0;
    d->exec          = (w0 & 0x10000000u) != 0;
    /* read key t1 in the low nibble, write key t2 in the high nibble, to
     * match SEG_APF_READ_KEY/SEG_APF_WRITE_KEY. */
    d->apf           = (uint8_t)(((w0 >> 20) & 0xF) | (((w0 >> 24) & 0xF) << 4));
    d->paged         = (w0 & 0x40000000u) != 0;
    d->shared        = (w0 & 0x00040000u) != 0;
    d->limit         = (uint16_t)((w0 >> 7) & 0x7FF);
    d->use           = (uint8_t)(w0 & 0x7F);
    d->available     = (w1 & 0x80000000u) != 0;
    d->referenced    = (w1 & 0x20000000u) != 0;
    d->written       = (w1 & 0x10000000u) != 0;
    d->real_addr     = w1 & 0x0FFFFFFEu;
    d->fixed         = (w1 & 1u) != 0;
}

/* The segment limit is compared against bits 14-24 of the VIRTUAL ADDRESS,
 * which is a 128-byte-granular field for an unpaged segment (PSD 2.5.1 4.1.3:
 * "bits 14-24 contain the maximum value which is permitted in the
 * corresponding field ... of any virtual address referencing this segment.
 * This allows for 128-byte boundaries, which is the case with unpaged
 * segments").  So the limit counts 128-byte units and a limit of 0x7FF admits
 * a whole 256 KB segment.  For a paged segment bits 22-24 must be 111, i.e.
 * 1024-byte granularity, which this emulator does not yet install. */
static inline uint32_t seg_limit_units(uint32_t byte_displacement) {
    return byte_displacement >> 7;
}

/* PSD 2.5.1 4.2.2.  Access is permitted when the relevant key is NOT LESS THAN
 * the process ACR, so a high key restricts a segment and a key of 0 admits
 * every ring.  There is no execute key: an instruction fetch needs only that
 * the code segment be readable, and read access to the current code segment for
 * items addressed as (PC + N) is not checked at all. */
static uint8_t descriptor_key(const segment_descriptor_t *d, mem_access_t access) {
    return (access == MEM_ACCESS_WRITE) ? SEG_APF_WRITE_KEY(d)
                                        : SEG_APF_READ_KEY(d);
}

/* PSD 2.5.1 4.1.2: the segment table is reached through one of TWO segment
 * table base registers, chosen by the segment number — 0-8191 are local to the
 * process, 8192 and up are public.  A segment number above the selected
 * register's limit is a virtual store interrupt, and the table is a list of
 * 64-bit entries indexed by bits 1-13 of the segment number.  The two
 * registers are hardware registers a process owns, not store; they live in the
 * VM control block here. */
void lst_decode_for_test(segment_descriptor_t *d, const uint8_t be[8]) {
    lst_decode(d, be);
}

static uint32_t lst_slot(int vmid) {
    if (vmid < 0 || vmid >= MAX_VM_TABLE) return UINT32_MAX;
    return LST_ENTRY(vmid, 0);
}

/* Resolve a segment number to the physical address of its table entry through
 * the architectural STBR path.  Returns UINT32_MAX for a segment number the
 * process has no register for, which the caller reports as a virtual store
 * fault. */
static uint32_t stbr_entry_addr(const system_t *sys, int vmid, uint32_t segment)
{
    if (vmid < 0 || vmid >= MAX_VM_TABLE) return UINT32_MAX;
    /* The VM control block is packed, so copy the register out rather than
     * taking its address. */
    stbr_t r = (segment <= SEG_LOCAL_MAX) ? sys->vm_table[vmid].stbr_local
                                         : sys->vm_table[vmid].stbr_public;
    /* "Indexed from the base by bits 1-13 of the segment number" (PSD 4.1.2).  The number is 14
     * bits and bit 0 is its MOST significant, which is what chooses the local or the public
     * register, so bits 1-13 are the low thirteen: a public segment (8192 and up) indexes its
     * table from 0 -- CHOPFIX writes the public entries at (SEGNO-0x2000)<<1, and the public
     * limit it loads is `TOPPSEG` with the top bit stripped.  An earlier reading took this for a
     * slip for bits 0-13, which indexed public segments past the end of their own table. */
    uint32_t index = segment & 0x1FFF;
    /* `seg_limit` is stored as a plain segment INDEX, so it is compared directly.
     * It used to be masked with STBR_LIMIT_MASK, which is now the raw register
     * field (`index << 18`) and has nothing to do with the stored form. */
    if (index > r.seg_limit) return UINT32_MAX;
    return r.table_base + (index << SEG_ENTRY_SHIFT);
}

/* Read the architectural STBR pair out of the image-store LSTB pair, which is
 * how a process is given its tables (PSD 3.2.3: "The local segment table base
 * may be set by privileged image store command ... it occupies two image store
 * locations.  LSTB0 bits 0-13 segment number limit, LSTB1 bits 4-28 double
 * word aligned segment table base").  The public register has no image-store
 * form this emulator implements, so it is left mirroring the local one. */
/* Point a VM slot's STBR pair at a table, admitting every segment number up to
 * the local maximum.  This is what mem_init() uses; stbr_load() is the
 * image-store form a privileged image store command would use. */
void mem_stbr_init(system_t *sys, int vmid, uint32_t table_base) {
    if (vmid < 0 || vmid >= MAX_VM_TABLE) return;
    sys->vm_table[vmid].stbr_local.seg_limit  = SEG_LOCAL_MAX;
    sys->vm_table[vmid].stbr_local.table_base = table_base;
    sys->vm_table[vmid].stbr_public.seg_limit  = SEG_LOCAL_MAX;
    sys->vm_table[vmid].stbr_public.table_base = table_base;
}

void mem_stbr_load_one(system_t *sys, int vmid, uint32_t stb0, uint32_t stb1,
                       bool is_public) {
    if (vmid < 0 || vmid >= MAX_VM_TABLE) return;
    vm_control_block_t *v = &sys->vm_table[vmid];
    /* STB0 holds `segment << 18`, so the limit is recovered by shifting DOWN.
     * Masking with 0x3FFF instead -- the literal reading of SFL.md:944 -- turns
     * EMAS's X'00040000' ("seg limit = 1") into a limit of 0 and makes the
     * table unreachable; see STBR_LIMIT_SHIFT. */
    stbr_t r;
    r.seg_limit  = (uint16_t)((stb0 & STBR_LIMIT_MASK) >> STBR_LIMIT_SHIFT);
    /* STB1 bits 4-28 hold the real table base as a byte address, so the
     * field is the address itself -- no shift needed.  EMAS's stboot1s.asm
     * stores LSTB = X'000000D0' and PSTB = X'000000E8' for tables at those
     * exact byte addresses, which the old mask+shift decoded to 0xD00/0xE80
     * and made the table unreachable. */
    r.table_base = (stb1 & STBR_BASE_MASK) << STBR_BASE_SHIFT;
    /* ONE register, not both.  PSD 4.1.2 gives a process two, "one for local
     * segments and one for public ones", and EMAS loads DIFFERENT values into
     * them -- stboot1s.asm sets LSTB to X'000000D0' and PSTB to X'000000E8'.
     * Writing the local pair and then copying it over the public one (which is
     * what this used to do) makes the second load silently destroy the first, and
     * the symptom is that every segment the pair covers becomes unavailable --
     * which takes the kernel's own trap stack with it. */
    if (is_public) v->stbr_public = r;
    else           v->stbr_local  = r;
    /* The base just changed, so every translation cached against the old table
     * is stale.  lst_install does the same. */
    tlb_flush(sys);
}

void mem_stbr_load(system_t *sys, int vmid, uint32_t lstb0, uint32_t lstb1) {
    mem_stbr_load_one(sys, vmid, lstb0, lstb1, false);
}

bool lst_read(system_t *sys, int vmid, uint32_t segment, segment_descriptor_t *out) {
    if (!out || segment > SEG_LOCAL_MAX * 2 + 1) return false;
    /* Through the STBR pair, as the hardware does: the segment number selects
     * the local or public register and is an index into that table.  Fall back
     * to the emulator's own table layout when no register covers the number,
     * so an image built before the STBRs were modelled still resolves. */
    uint32_t addr = stbr_entry_addr(sys, vmid, segment);
    if (addr == UINT32_MAX) {
        uint32_t slot = lst_slot(vmid);
        if (segment >= LST_ENTRIES || slot == UINT32_MAX) return false;
        addr = slot + segment * LST_ENTRY_SIZE;
    }
    return mem_read_descriptor(sys, addr, out);
}

bool mem_read_descriptor(system_t *sys, uint32_t paddr, segment_descriptor_t *out) {
    if (!out) return false;
    uint8_t be[8];
    for (int i = 0; i < 8; i++) be[i] = mem_read8_phys(sys, paddr + (uint32_t)i);
    lst_decode(out, be);
    return true;
}

void mem_write_descriptor(system_t *sys, uint32_t paddr, const segment_descriptor_t *d) {
    uint8_t be[8];
    lst_encode(be, d);
    for (int i = 0; i < 8; i++) mem_write8_phys(sys, paddr + (uint32_t)i, be[i]);
}

/* Install a segment table entry.  The two access keys replace the old triple
 * of per-ring ceilings: PSD 2.5.1 4.2.2 compares a single read key and a
 * single write key against the process ACR with >=, and there is no execute
 * key at all.  read_acr is t1 and write_acr is t2. */
bool lst_install(system_t *sys, int vmid, uint32_t segment, uint32_t real_addr,
                 uint32_t limit, uint8_t read_acr, uint8_t write_acr,
                 uint8_t exec_acr) {
    uint32_t slot = lst_slot(vmid);
    (void)exec_acr;                 /* no execute key exists in the architecture */
    if (segment >= LST_ENTRIES || slot == UINT32_MAX) return false;
    if (limit > 0x7FF) return false;   /* bits 14-24, in 128-byte units */
    if (real_addr > 0x0FFFFFFF) return false;             /* bits 36-63 */
    if (read_acr > 0xF || write_acr > 0xF) return false;  /* 4-bit keys */
    /* A page-granular TLB can only cache page-aligned segments. */
    if ((real_addr & (MEMORY_PAGE_SIZE - 1)) != 0) return false;

    segment_descriptor_t d = {
        .real_addr = real_addr,
        .limit     = (uint16_t)limit,
        .apf       = SEG_APF_MAKE(read_acr, write_acr),
        .available = true,
        .paged = false, .shared = false, .not_slaveable = false,
        .fixed = false, .referenced = false, .use = 0
    };
    uint32_t addr = stbr_entry_addr(sys, vmid, segment);
    if (addr == UINT32_MAX) addr = slot + segment * LST_ENTRY_SIZE;
    mem_write_descriptor(sys, addr, &d);
    tlb_flush(sys);
    return true;
}

/* Identity-map the first LST_IDENTITY_SEGMENTS segments of every VM slot, so
 * the 16 MB legacy boot store is described at IPL. Every ring may reach the
 * boot store because nothing else is described yet; the operating system
 * narrows the levels as it installs its own segments.
 *
 * Segments above that are left absent and fault until a descriptor is
 * installed for them. */
static void lst_init_identity(system_t *sys) {
    for (int vmid = 0; vmid < MAX_VM_TABLE; vmid++) {
        mem_stbr_init(sys, vmid, LST_ENTRY(vmid, 0));
        for (uint32_t seg = 0; seg < LST_IDENTITY_SEGMENTS; seg++) {
            /* The limit is 11 bits (PSD 4.1.3 bits 14-24) compared in
             * 128-byte units, so 0x7FF admits a whole 256 KB segment, and the
             * real address is 28-bit (bits 36-63), which a 256 KB-aligned
             * segment base already is.
             *
             * Both access keys are ACR_RING_ANY (0xF).  PSD 4.2.2 permits an
             * access when the key is NOT LESS THAN the process ACR, so a key
             * of 0xF admits every ring and a key of 0 admits only the kernel
             * — the sense is the opposite of the per-ring ceiling this
             * emulator used to model, and getting it backwards would lock the
             * whole boot store to ring 0. */
            /* Segment CPU_SSN holds the Level 0 stack the trap frames go on, so
             * its keys are KERNEL ONLY.  Without this the move out of the
             * microprogram would have been a regression: 0xF00 was unreachable
             * because the microprogram is not store, whereas SSN's segment at
             * SSN << 18 is ordinary store that the identity map admits to every
             * ring, and a user program could scribble on live trap frames.
             *
             * EMAS restricts it too -- chop22bs.imp:1698 builds the stack
             * descriptor with `WSUPRPRIV = SUPACR<<56 ! PRIVACR<<52`, a WRITE key of
             * SUPACR, and PSD sheet 32 says the OCP "may assume without checking
             * that the Stack segment has NS=0".  EMAS's write key is SUPACR = 1
             * because EMAS's supervisor runs at ACR 1; this emulator's kernel is
             * ring 0 and has no ring-1 supervisor, so 0 is the faithful equivalent
             * rather than 1.
             */
            uint8_t key = (seg == CPU_SSN) ? ACR_RING_KERNEL : ACR_RING_ANY;
            segment_descriptor_t d = {
                .real_addr = seg << 18,
                .limit     = 0x7FF,
                .apf       = SEG_APF_MAKE(key, key),
                .available = true,
                .paged = false, .shared = false, .not_slaveable = false,
                .fixed = false, .referenced = false, .use = 0
            };
            uint32_t addr = stbr_entry_addr(sys, vmid, seg);
            if (addr == UINT32_MAX) addr = LST_ENTRY(vmid, seg);
            mem_write_descriptor(sys, addr, &d);
        }
    }
}

void mem_init(system_t *sys) {
    memset(page_map, 0, sizeof(page_map));
    sys->legacy_ram_size = LEGACY_RAM_SIZE;
    sys->max_memory_size = SYSTEM_RAM_SIZE;
    sys->main_store = (uint8_t *)calloc(1, sys->legacy_ram_size);
    sys->main_store_64 = (uint64_t *)sys->main_store;
    /* Initialize privileged system stack pointer */
    sys->cpu->system_stack_ptr = SYSTEM_STACK_TOP;
    sys->current_vm_index = 0;
    for (int i = 0; i < MAX_VM_TABLE; i++) {
        sys->vm_table[i].vm_id = 0;
        sys->vm_table[i].task_state = 0;
        sys->vm_table[i].execution_priority = 0;
    }
    tlb_flush(sys);
    lst_init_identity(sys);
    printf("[MEM] Sparse memory model initialized (16MB legacy RAM, 3.5GB max)\n");
    printf("[MEM] LST at 0x%08X: %d identity segments, TLB %d entries\n",
           LST_REGION_BASE, LST_IDENTITY_SEGMENTS, TLB_ENTRIES);
}

void mem_reinit(system_t *sys) {
    if (sys->main_store) {
        free(sys->main_store);
        sys->main_store = NULL;
        sys->main_store_64 = NULL;
    }
    for (int i = 0; i < PAGE_MAP_HASH_SIZE; i++) {
        mem_page_node_t *node = page_map[i];
        while (node) {
            mem_page_node_t *next = node->next;
            if (node->data) free(node->data);
            free(node);
            node = next;
        }
    }
    memset(page_map, 0, sizeof(page_map));
    sys->main_store = (uint8_t *)calloc(1, sys->legacy_ram_size);
    sys->main_store_64 = (uint64_t *)sys->main_store;
    sys->cpu->system_stack_ptr = SYSTEM_STACK_TOP;
    sys->current_vm_index = 0;
    for (int i = 0; i < MAX_VM_TABLE; i++) {
        sys->vm_table[i].vm_id = 0;
        sys->vm_table[i].task_state = 0;
        sys->vm_table[i].execution_priority = 0;
    }
    tlb_flush(sys);
    lst_init_identity(sys);
    printf("[MEM] Reinitialized: %zu bytes legacy RAM, %zu bytes max\n",
           sys->legacy_ram_size, sys->max_memory_size);
}

void mem_shutdown(system_t *sys) {
    for (int i = 0; i < PAGE_MAP_HASH_SIZE; i++) {
        mem_page_node_t *node = page_map[i];
        while (node) {
            mem_page_node_t *next = node->next;
            if (node->data) free(node->data);
            free(node);
            node = next;
        }
    }
    memset(page_map, 0, sizeof(page_map));
    if (sys->main_store) {
        free(sys->main_store);
        sys->main_store = NULL;
        sys->main_store_64 = NULL;
    }
}

/* ============================================================================
 *  PHYSICAL STORE ACCESSORS
 * ============================================================================
 * No MMU, no permission check, no trap. Backing store is the flat legacy RAM
 * array below LEGACY_RAM_SIZE and the sparse page map above it. Addresses
 * beyond max_memory_size are not backed by anything and are dropped, which
 * is what keeps a wild DMA address from corrupting the host heap.
 */

uint8_t mem_read8_phys(system_t *sys, uint32_t paddr) {
    if (paddr >= sys->max_memory_size) return 0xFF;
    if (paddr < sys->legacy_ram_size && sys->main_store) {
        return sys->main_store[paddr];
    }
    mem_page_node_t *node = page_lookup(paddr >> 12);
    if (!node || !node->data) return 0x00;
    return node->data[paddr & 0xFFF];
}

void mem_write8_phys(system_t *sys, uint32_t paddr, uint8_t val) {
    if (paddr >= sys->max_memory_size) return;
    if (paddr < sys->legacy_ram_size && sys->main_store) {
        sys->main_store[paddr] = val;
        return;
    }
    mem_page_node_t *node = page_ensure(paddr >> 12);
    if (!node || !node->data) return;
    node->data[paddr & 0xFFF] = val;
}

/* True when the four bytes at paddr are all inside the flat legacy RAM array.
 *
 * The test must NOT be written as `paddr + 3 < legacy_ram_size`.  paddr is a
 * uint32_t and 3 is an int, so the sum is evaluated in uint32_t and WRAPS: at
 * paddr = 0xFFFFFFFF it yields 2, which is comfortably below the 16MB limit, so
 * the unchecked fast path was taken and it indexed main_store[0xFFFFFFFF] --
 * 4GB past a 16MB buffer, reached from guest code by installing a segment
 * descriptor whose real_addr sits near the top of the address space
 * (mmu_translate_impl returns real_addr + displacement with no upper bound).
 * Subtracting from the limit cannot overflow, so the whole 32-bit range is
 * rejected correctly. */
static inline bool phys_in_flat_ram(const system_t *sys, uint32_t paddr) {
    return sys->main_store != NULL &&
           sys->legacy_ram_size >= 4 &&
           paddr <= sys->legacy_ram_size - 4;
}


uint32_t mem_read32_phys(system_t *sys, uint32_t paddr) {
    if (phys_in_flat_ram(sys, paddr)) {
        return ((uint32_t)sys->main_store[paddr] << 24) |
               ((uint32_t)sys->main_store[paddr + 1] << 16) |
               ((uint32_t)sys->main_store[paddr + 2] << 8) |
               (uint32_t)sys->main_store[paddr + 3];
    }
    /* Each byte is range-checked, so a word straddling the top of store (or
     * wrapping the address space) is assembled without indexing past it. */
    return ((uint32_t)mem_read8_phys(sys, paddr) << 24) |
           ((uint32_t)mem_read8_phys(sys, paddr + 1) << 16) |
           ((uint32_t)mem_read8_phys(sys, paddr + 2) << 8) |
           (uint32_t)mem_read8_phys(sys, paddr + 3);
}

void mem_write32_phys(system_t *sys, uint32_t paddr, uint32_t val) {
    if (phys_in_flat_ram(sys, paddr)) {
        sys->main_store[paddr]     = (uint8_t)(val >> 24);
        sys->main_store[paddr + 1] = (uint8_t)(val >> 16);
        sys->main_store[paddr + 2] = (uint8_t)(val >> 8);
        sys->main_store[paddr + 3] = (uint8_t)val;
        return;
    }
    mem_write8_phys(sys, paddr, (uint8_t)(val >> 24));
    mem_write8_phys(sys, paddr + 1, (uint8_t)(val >> 16));
    mem_write8_phys(sys, paddr + 2, (uint8_t)(val >> 8));
    mem_write8_phys(sys, paddr + 3, (uint8_t)val);
}

static bool addr_is_rom(uint32_t vaddr) {
    return vaddr >= SYSTEM_ROM_BASE && vaddr < SYSTEM_ROM_BASE + SYSTEM_ROM_SIZE;
}

uint8_t mem_read8(system_t *sys, uint32_t addr) {
    return mem_read8_acr(sys, addr, cpu_get_acr(sys));
}

uint8_t mem_read8_acr(system_t *sys, uint32_t addr, uint8_t acr) {
    if (addr_is_rom(addr)) {
        mem_page_node_t *node = page_lookup(addr >> 12);
        if (!node || !node->data) return 0x00;
        return node->data[addr & 0xFFF];
    }
    uint32_t phys = mmu_translate_access(sys, addr, acr, MEM_ACCESS_READ);
    if (phys == ~0u) return 0xFF;
    return mem_read8_phys(sys, phys);
}

void mem_write8(system_t *sys, uint32_t addr, uint8_t val) {
    mem_write8_acr(sys, addr, val, cpu_get_acr(sys));
}

void mem_write8_acr(system_t *sys, uint32_t addr, uint8_t val, uint8_t acr) {
    if (addr_is_rom(addr)) {
        printf("[STORE_ERR] Write to ROM at 0x%08X!\n", addr);
        return;
    }
    uint32_t phys = mmu_translate_access(sys, addr, acr, MEM_ACCESS_WRITE);
    if (phys == ~0u) return;
    mem_write8_phys(sys, phys, val);
}



uint32_t mem_read32(system_t *sys, uint32_t addr) {
    return mem_read32_acr(sys, addr, cpu_get_acr(sys));
}

uint32_t mem_read32_acr(system_t *sys, uint32_t addr, uint8_t acr) {
    if (addr_is_rom(addr)) return mem_read32_phys(sys, addr);
    uint32_t phys = mmu_translate_access(sys, addr, acr, MEM_ACCESS_READ);
    if (phys == ~0u) return 0xFFFFFFFF;
    uint32_t v = mem_read32_phys(sys, phys);
    return v;
}

void mem_write32(system_t *sys, uint32_t addr, uint32_t val) {
    mem_write32_acr(sys, addr, val, cpu_get_acr(sys));
}

/* Store to a PHYSICAL address already produced by mmu_translate_check().
 * mem_write32_acr() translates its argument again, so a caller that passes it a
 * physical address translates the physical address as if it were virtual: in
 * virtual mode that segment is usually absent and the store faults on a
 * location the program never named (ST (DR+B) at 0x81100000 faulted at 0x00100000,
 * the kernel stack).  The access check was already done by the caller. */
void mem_write32_xlated(system_t *sys, uint32_t phys, uint32_t val) {
    if (addr_is_rom(phys)) {
        printf("[STORE_ERR] Write to ROM at 0x%08X!\n", phys);
        return;
    }
    mem_write32_phys(sys, phys, val);
}

void mem_write32_acr(system_t *sys, uint32_t addr, uint32_t val, uint8_t acr) {
    if (addr_is_rom(addr)) {
        printf("[STORE_ERR] Write to ROM at 0x%08X!\n", addr);
        return;
    }
    uint32_t phys = mmu_translate_access(sys, addr, acr, MEM_ACCESS_WRITE);
    if (phys == ~0u) return;
    mem_write32_phys(sys, phys, val);
}

bool mem_fetch32(system_t *sys, uint32_t vaddr, uint32_t *out_word) {
    /* PC is HALFWORD aligned and instructions are 16 or 32 bits, so the fetch
     * must not demand four-byte alignment.
     *
     * It used to: `if (vaddr & 3) trap`.  PC + 2 is a legal place for a 16-bit
     * instruction (Order Code 1.8; "Instructions are either 16 or 32 bits in
     * length", PSD 2.5.1 6.1), and EXIT 38, ESEX 3A, COMA 98, CHOV B4 and
     * CDEC EE are all 16-bit -- so any of them at an odd halfword took a
     * program trap and could not run.  Reproduced: a 16-bit instruction at
     * PC = 0x2 trapped with "Unaligned instruction fetch".
     *
     * cpu_step always reads a whole word, so the read is aligned DOWN to the
     * containing halfword.  For a 16-bit instruction that puts the next
     * instruction's first bytes in the low half of the fetch, which is exactly
     * where Order Code 1.8 puts them ("k" = 6,7; bits 14-15 are zero") and what
     * cpu_insn_is32 and the k"-decodes already expect. */
    uint32_t aligned = vaddr & ~(uint32_t)1;
    uint32_t phys = mmu_translate_access(sys, aligned, cpu_get_acr(sys), MEM_ACCESS_EXEC);
    if (phys == ~0u) return false;
    *out_word = mem_read32_phys(sys, phys);
    /* A 32-bit instruction at the last halfword of a 1 KB page straddles two pages.  In a PAGED segment (the supervisor's
     * code segment on a P3: one 1 KB page-table entry per page, real pages not contiguous) the second halfword is NOT the
     * next bytes in store, so it has to be translated on its own.  Reading four bytes at the first address returned the
     * start of whatever physical page followed: `LD (XNB+N)` at 0x80202FFE got N=0x6C07 instead of 0x0215. */
    if ((aligned & 0x3FFu) == 0x3FEu) {
        uint32_t phys2 = mmu_translate_access(sys, aligned + 2u, cpu_get_acr(sys), MEM_ACCESS_EXEC);
        if (phys2 == ~0u) return false;
        *out_word = (*out_word & 0xFFFF0000u) | (mem_read32_phys(sys, phys2) >> 16);
    }
    return true;
}

/* ============================================================================
 *  MMU — segmented translation with a 256-entry TLB
 * ============================================================================
 *   vaddr  = segment(14) : displacement(18)
 *   phys   = descriptor.base_addr + displacement, bounded by descriptor.limit
 *
 * The TLB is direct mapped and tagged by virtual page, so a tag mismatch is a
 * miss rather than a wrong translation. Entries are only cached for
 * page-aligned segments; anything else is translated every time. Permission,
 * limit and ring checks happen on the fill, which means a stale entry can
 * only outlive a descriptor change if software forgets to PURGE — so any
 * LST edit goes through lst_install(), which flushes.
 */

/* SLAVE REGISTERS.  The hardware keeps a SLAVEABLE (not-NS) segment's descriptor in a slave register once it has been
 * used, and a later change to the table entry in store is not seen until the slaves are cleared (LSTB/PSTB load, ACT,
 * the clear-slaves/purge operations).  The supervisor relies on it: the local controller rewrites the entry of its own
 * paged stack segment (LST(0)) while the next word of the same store is still addressed through that segment.  Only
 * AVAILABLE entries are held, so a not-available segment still faults and gets paged in. */
#define SLAVE_SEGS 16384u
/* One cache per OCP: an OCP's slave registers are its own. */
static segment_descriptor_t *g_slave_o[MAX_OCPS];
static uint8_t *g_slave_valid_o[MAX_OCPS];
static unsigned g_mem_ocp;
#define g_slave g_slave_o[g_mem_ocp]
#define g_slave_valid g_slave_valid_o[g_mem_ocp]
void mem_select_ocp(unsigned n) { g_mem_ocp = (n < MAX_OCPS) ? n : 0u; }
static void slave_clear(void) { if (g_slave_valid) memset(g_slave_valid, 0, MAX_VM_TABLE * SLAVE_SEGS); }

void tlb_flush(system_t *sys) {
    slave_clear();
    for (int i = 0; i < TLB_ENTRIES; i++) sys->tlb[i].valid = false;
    sys->tlb_hits = 0;
    sys->tlb_misses = 0;
}

void tlb_stats(system_t *sys, uint64_t *hits, uint64_t *misses) {
    if (hits) *hits = sys->tlb_hits;
    if (misses) *misses = sys->tlb_misses;
}

static const char *mmu_access_name(mem_access_t access) {
    switch (access) {
        case MEM_ACCESS_WRITE: return "write";
        case MEM_ACCESS_EXEC:  return "execute";
        default:               return "read";
    }
}

/* The highest ring a descriptor permits for the given class of access, and
 * whether the requesting ring is covered. Ring 0 is the most privileged, so a
 * request is granted when ACR_current <= the descriptor's level for that
 * class; a level of ACR_RING_ANY admits every ring. */

static bool mmu_permitted(const segment_descriptor_t *d, uint32_t displacement,
                          uint8_t acr, mem_access_t access) {
    /* Presence is part of the test: an absent descriptor is all zeroes, so a
     * displacement of 0 at ring 0 would otherwise look like a legal mapping
     * onto physical address 0. */
    return d->available && seg_limit_units(displacement) <= d->limit &&
           acr <= descriptor_key(d, access);
}

static uint32_t mmu_report_fault(system_t *sys, uint32_t vaddr, uint8_t acr,
                                 mem_access_t access, const segment_descriptor_t *d) {
    uint32_t segment     = (vaddr >> 18) & 0x3FFF;
    uint32_t displacement = vaddr & 0x3FFFF;


    if (!d->available) {
        /* PSD 2.5.1 4.1.4: the hardware checks the access protection field,
         * that the displacement does not exceed the segment limit, and that
         * A = 1; failing the last is a virtual store interrupt. */
        cpu_raise_trap(sys, VECT_PAGE_FAULT, (vaddr & ~7u) | 1u);   /* cause 1: segment not available (sup29gs VSCAUSE) */
        sys->cpu->acr_fault_kind = ACR_FAULT_NONE;
    } else if (seg_limit_units(displacement) > d->limit) {
        printf("[MMU] Bounds fault: displacement 0x%05X is past the 128-byte unit "
               "limit 0x%03X in segment %u (vaddr 0x%08X, access %d, PC 0x%08X, "
               "insn 0x%08X)\n", displacement, d->limit, segment, vaddr, (int)access,
               sys->cpu->PC, sys->cpu->insn_addr);
        cpu_raise_trap(sys, VECT_PAGE_FAULT, (vaddr & ~7u) | 3u);   /* cause 3: beyond the segment limit */
        sys->cpu->acr_fault_kind = ACR_FAULT_NONE;
    } else {
        /* PSD 4.2.2: permitted when the key is NOT LESS THAN the process ACR.
         * An instruction fetch has no key of its own; it needs only that the
         * code segment be readable, so it is reported as a read violation. */
        uint8_t key = descriptor_key(d, access);
        sys->cpu->acr_fault_kind = (access == MEM_ACCESS_WRITE) ? ACR_FAULT_WRITE
                                                              : ACR_FAULT_READ;
        printf("[MMU] ACR violation: %s at ring %d, %s key %d < ACR "
               "(segment %u, vaddr 0x%08X)\n",
               mmu_access_name(access), acr,
               (access == MEM_ACCESS_WRITE) ? "write" : "read", key, segment, vaddr);
        /* To a guest that has set up interrupt steering this is a virtual store error like any other: its own
         * handler must get it, with the registers as they were.  The private trap frame moves LNB and SF first, and
         * there is nothing behind its vector.  Cause 2 in the low bits: EMAS (sup29gs VSCAUSE) treats 0, 2 and 3
         * alike, as errors; the manual's code for an access violation has not been checked. */
        if (cpu_ist_entry_present(sys, INT_CLASS_VIRTUAL_STORE))
            cpu_raise_trap(sys, VECT_PAGE_FAULT, (vaddr & ~7u) | 2u);
        else
            cpu_raise_trap(sys, VECT_ACR_VIOLATION, vaddr);
    }
    return ~0u;
}

static uint32_t mmu_translate_impl(system_t *sys, uint32_t vaddr, uint8_t acr,
                                   mem_access_t access, bool trap_on_fault) {
    /* REAL ADDRESSING MODE.  PSD 3.2.1 (sheet 19) gives SSR "RAM  Bit 1  Real
     * addressing mode if 1 bypassing segment tables".  In real mode the value
     * IS the real address: there is no segment to select, no descriptor to
     * find, and therefore no access key to compare against the ACR -- which is
     * what "bypassing segment tables" means, and why nothing here can fault.
     *
     * PSD 9.3 (sheet 138) makes this the switch the bootstrap is defined
     * against: "Whether the address of PC and addresses subsequently generated
     * are treated as virtual or real depends on the setting of the RAM bit in
     * SSR".  The initial load sets SSR from real word 35, so a bootstrap picks
     * which machine it gets.
     *
     * A consequence worth stating: `~0u` (CPU_VA_INVALID) is the refusal
     * return, so a real address of 0xFFFFFFFF is indistinguishable from one.
     * It is also above the top of the modelled store (max_memory_size is
     * 3.5 GB), where a read yields 0xFF and a write is dropped, so nothing
     * turns on the difference. */
    if (sys->cpu->SSR & SSR_RAM) return vaddr;


    uint32_t segment     = (vaddr >> 18) & 0x3FFF;
    uint32_t displacement = vaddr & 0x3FFFF;
    uint32_t vpage  = vaddr >> 12;
    uint32_t offset = vaddr & 0xFFF;
    uint32_t slot   = LST_ENTRY((int)sys->current_vm_index, segment);

    /* The supervisor addresses the real store through the public alias
     * X'81000000' + real.  sup29gs.imp:2180 builds LSTVAD that way
     * (LSTVAD=(SEG64+LSTAD)!PUBSEG) and chop22bs.imp:2094 documents the
     * rule as "(REAL ADDRESS)+X'81000000' = VIRTUAL ADDRESS".  The alias
     * is public segment 0x2040 onwards: segment 0x2040 covers real 0, 0x2041
     * real 0x40000, and so on, so an address in that range is the real
     * address itself.  Without this the LC stack paged in at 0x44000 is
     * written through LSTVAD at segment 0x2041 but the PST's 64-entry
     * identity table (or the boot PSTB limit of 63) cannot describe it,
     * leaving LST(10) unwritten and making the first SST store fault.  The
     * P2's SST is at public segment 0x2ACC (the alias of real 0x2A300000),
     * which is outside the 64-entry alias but is still real-store addressed. */
    if ((vaddr & 0x80000000u) != 0 &&
        ((segment >= 0x2040u && segment <= 0x207Fu) || segment == 0x2ACCu))
        return ((segment - 0x2040u) << 18) | displacement;

    /* `segment >= LST_ENTRIES` is what makes ~0u (CPU_VA_INVALID) a sound refusal:
     * segment 0x3FFF cannot be admitted, so 0xFFFFFFFF is not a legal address. */
    /* The segment table base registers decide which segments exist; the legacy table's 64
     * entries only bound the numbers when no register covers the segment (an image built before
     * the registers were modelled).  Checking the legacy bound first refused every segment from
     * 64 up -- all of CHOPSUPE's public segments -- before the registers were consulted. */
    if (stbr_entry_addr(sys, (int)sys->current_vm_index, segment) == UINT32_MAX &&
        (segment >= LST_ENTRIES || slot == UINT32_MAX)) {
        if (trap_on_fault) cpu_raise_trap(sys, VECT_PAGE_FAULT, vaddr);
        return ~0u;
    }

    tlb_entry_t *e = &sys->tlb[vpage & TLB_INDEX_MASK];
    if (e->valid && e->virt_page == vpage) {
        /* A hit is only valid for an access the cached descriptor would also
         * have permitted: the page may extend past the segment limit, and a
         * lower ring must not inherit a higher ring's admission. */
        /* An instruction fetch is checked against the read key: there is no
         * execute key in the architecture (PSD 4.2.2). */
        uint8_t cached_ring = (access == MEM_ACCESS_WRITE) ? e->write_acr
                                                          : e->read_acr;
        if (seg_limit_units(displacement) <= e->limit && acr <= cached_ring) {
            e->accessed = true;
            if (access == MEM_ACCESS_WRITE && !e->dirty) {
                /* PSD 4.1.3 bit 34 "referenced", bit 35 "written": hardware
                 * sets referenced on any access and written on a store.
                 * Publish both the first time this page is written through
                 * the TLB so software sees them without waiting for eviction. */
                e->dirty = true;
                segment_descriptor_t d;
                if (lst_read(sys, (int)sys->current_vm_index, segment, &d)) {
                    d.referenced = true;
                    d.written = true;
                    uint32_t desc_addr = stbr_entry_addr(sys, (int)sys->current_vm_index, segment);
                    if (desc_addr == UINT32_MAX) desc_addr = slot;
                    mem_write_descriptor(sys, desc_addr, &d);
                }
            }
            sys->tlb_hits++;
            return (e->phys_page << 12) | offset;
        }
        /* The cached entry does not cover this access: drop it and take the
         * slow path, which produces the correct trap if the LST agrees. */
        e->valid = false;
    }
    sys->tlb_misses++;

    segment_descriptor_t d; bool from_slave = false;
    {
        const unsigned vi = sys->current_vm_index % MAX_VM_TABLE;
        if (!g_slave) { g_slave = calloc((size_t)MAX_VM_TABLE * SLAVE_SEGS, sizeof *g_slave); g_slave_valid = calloc((size_t)MAX_VM_TABLE * SLAVE_SEGS, 1); }
        const size_t k = (size_t)vi * SLAVE_SEGS + (segment & (SLAVE_SEGS - 1u));
        if (g_slave_valid[k]) {
            d = g_slave[k]; from_slave = true;
        }
        else {
            lst_read(sys, (int)sys->current_vm_index, segment, &d);
            if (d.available && !d.not_slaveable) { g_slave[k] = d; g_slave_valid[k] = 1; }
        }
    }

    /* Some kernel segments the IPL image leaves absent (segment 4 is the
     * ring-0 stack at SSN=4; segment 510 holds the initial control block the
     * system-error handler touches).  Keep them available as identity mappings
     * so the early trap path has a usable stack and control store. */
    /* Only a segment that is truly absent (an all-zero entry) gets the identity mapping.  The supervisor builds a real
     * entry for segment 4 (the Director/user stack, LST(4)=X'4FF1FFFF00000000', A=0 until paged in) and relies on
     * the virtual store fault to page it in: faking it here gave the stack key 0 and a ring-2 ACR violation. */
    if (!d.available && (segment == 4u || segment == 510u) &&
        d.limit == 0 && !d.paged && d.apf == 0 && d.use == 0 && !d.shared && !d.exec && d.real_addr == 0) {
        d.available = true;
        d.real_addr = (segment << 18);
        d.limit = 0x7FFu;
        d.apf = SEG_APF_MAKE(0u, 0u);
        d.paged = false; d.shared = false;
    }

    if (!mmu_permitted(&d, displacement, acr, access)) {
        if (!trap_on_fault) return ~0u;
        return mmu_report_fault(sys, vaddr, acr, access, &d);
    }

    d.referenced = true;
    if (access == MEM_ACCESS_WRITE) d.written = true;
    {
        uint32_t desc_addr = stbr_entry_addr(sys, (int)sys->current_vm_index, segment);
        if (desc_addr == UINT32_MAX) desc_addr = slot;
        /* The hardware sets only the referenced / written bits in store.  A slave copy can be older than the table entry
         * (the supervisor clears 'written' after a page-out, or remaps the segment), and writing the whole stale copy back
         * undid that: a store was then never seen as a modification and the page was dropped. */
        static int slave_old = -1; if (slave_old < 0) slave_old = getenv("VME_SLAVE_OLD") != NULL;
        if (from_slave && !slave_old) {
            uint32_t need = 0x20000000u | (access == MEM_ACCESS_WRITE ? 0x10000000u : 0u);
            uint32_t w1 = mem_read32_phys(sys, desc_addr + 4u);
            if ((w1 & need) != need) mem_write32_phys(sys, desc_addr + 4u, w1 | need);
        } else
            mem_write_descriptor(sys, desc_addr, &d);
    }

    /* A PAGED segment (EMAS: the local controller's stack, whose LST sits in its first page): the real address is a
     * page table of 32-bit entries, one per 1 KB page; an entry is X'80000001' | real address (sup29gs ACTIVITY(9)).
     * Entry bit 31 is "available", 0x20000000/0x10000000 the hardware-set referenced/written marks.  Pages of 1 KB
     * are finer than the TLB's 4 KB, so a paged segment is never cached there. */
    if (d.paged) {
        uint32_t pte_addr = d.real_addr + 4u * (displacement >> 10);
        uint32_t pte = mem_read32_phys(sys, pte_addr);
        if (!(pte & 0x80000000u)) {
            if (!trap_on_fault) return ~0u;
            cpu_raise_trap(sys, VECT_PAGE_FAULT, (vaddr & ~7u) | 4u);   /* cause 4: page not available */
            sys->cpu->acr_fault_kind = ACR_FAULT_NONE;
            return ~0u;
        }
        static int force_w = -1; if (force_w < 0) force_w = getenv("VME_FORCE_WRITTEN") != NULL;
        if (access == MEM_ACCESS_WRITE && vaddr >= 0x400000u && vaddr < 0x420000u && getenv("VME_WATCH")) {
            static unsigned cnt[32];
            unsigned pg = (vaddr - 0x400000u) >> 12;
            if (cnt[pg]++ < 2u) fprintf(stderr, "[WATCH] write va=%08X PC=%08X pte=%08X\n", vaddr, sys->cpu->PC, pte);
        }
        uint32_t npte = pte | 0x20000000u | ((access == MEM_ACCESS_WRITE || force_w) ? 0x10000000u : 0u);
        if (npte != pte) mem_write32_phys(sys, pte_addr, npte);
        return (pte & 0x0FFFFC00u) + (displacement & 0x3FFu);
    }

    /* Cache only page-aligned segments: otherwise one virtual page spans two
     * physical pages and a page-granular entry would be wrong.  Paging is not
     * implemented: the P bit is decoded and honoured by the codec, but this
     * emulator installs only non-paged entries, so a paged segment's real
     * address is treated as a page table base that does not exist yet. */
    if ((d.real_addr & (MEMORY_PAGE_SIZE - 1)) == 0) {
        e->virt_page = vpage;
        e->phys_page = (d.real_addr + (displacement & ~0xFFF)) >> 12;
        e->limit     = d.limit;
        e->read_acr  = SEG_APF_READ_KEY(&d);   /* t1 */
        e->write_acr = SEG_APF_WRITE_KEY(&d);  /* t2 */
        e->exec_acr  = SEG_APF_READ_KEY(&d);   /* no execute key: a fetch is a read */
        e->dirty     = d.referenced;
        e->accessed  = true;
        e->valid     = true;
    }
    return d.real_addr + displacement;
}

uint32_t mmu_translate(system_t *sys, uint32_t vaddr) {
    return mmu_translate_acr(sys, vaddr, cpu_get_acr(sys));
}

uint32_t mmu_translate_acr(system_t *sys, uint32_t vaddr, uint8_t acr) {
    return mmu_translate_access(sys, vaddr, acr, MEM_ACCESS_READ);
}

uint32_t mmu_translate_access(system_t *sys, uint32_t vaddr, uint8_t acr, mem_access_t access) {
    return mmu_translate_impl(sys, vaddr, acr, access, true);
}

uint32_t mmu_translate_check(system_t *sys, uint32_t vaddr) {
    return mmu_translate_acr(sys, vaddr, cpu_get_acr(sys));
}

/* Does the segment table allow this access?  For VAL, which asks only about protection and limit: "the second word of
 * the segment table entry is ignored" (Order Code 8.11), so a segment or page that is not in store is still valid -- the
 * access itself would take a virtual store interrupt.  A number outside the tables is invalid. */
bool mmu_segment_permits(system_t *sys, uint32_t vaddr, uint8_t acr, mem_access_t access) {
    segment_descriptor_t d;
    if (!lst_read(sys, (int)sys->current_vm_index, (vaddr >> 18) & 0x3FFF, &d)) return false;
    return d.limit != 0u && seg_limit_units(vaddr & 0x3FFFFu) <= d.limit && acr <= descriptor_key(&d, access);
}

uint32_t mmu_translate_quiet(system_t *sys, uint32_t vaddr, uint8_t acr, mem_access_t access) {
    return mmu_translate_impl(sys, vaddr, acr, access, false);
}

void error_sim_inject(system_t *sys, fault_type_t type, uint32_t target) {
    sys->fault_sim.fault_injection_enabled = true;
    sys->fault_sim.active_fault = type;
    sys->fault_sim.fault_address_target = target;
    printf("[FAULT_SIM] Injected fault type 0x%02X at target address 0x%08X\n", type, target);
}

void error_sim_clear(system_t *sys) {
    sys->fault_sim.fault_injection_enabled = false;
    sys->fault_sim.active_fault = FAULT_NONE;
    printf("[FAULT_SIM] All active fault injections cleared.\n");
}

void dma_transfer_64bit(system_t *sys, uint32_t src_addr, uint32_t dst_addr, size_t bytes) {
    size_t words = bytes / 8;
    for (size_t i = 0; i < words; i++) {
        uint32_t src = src_addr + (uint32_t)(i * 8);
        uint32_t dst = dst_addr + (uint32_t)(i * 8);
        /* The channel addresses the store physically, but it still has to
         * resolve the virtual addresses in the CCW. A channel cannot take a
         * trap, so an unresolvable address aborts the transfer silently. */
        uint32_t phys_src = mmu_translate_quiet(sys, src, cpu_get_acr(sys), MEM_ACCESS_READ);
        uint32_t phys_dst = mmu_translate_quiet(sys, dst, cpu_get_acr(sys), MEM_ACCESS_WRITE);
        if (phys_src == ~0u || phys_dst == ~0u) {
            printf("[SMAC_DMA] Address translation failed (src 0x%08X dst 0x%08X) — transfer aborted\n",
                   src, dst);
            return;
        }
        uint64_t word = 0;
        for (int b = 0; b < 8; b++) word = (word << 8) | mem_read8_phys(sys, phys_src + (uint32_t)b);
        for (int b = 0; b < 8; b++)
            mem_write8_phys(sys, phys_dst + (uint32_t)b, (uint8_t)(word >> (56 - 8 * b)));
    }
    sys->master_beats += 2;
    cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);
    printf("[SMAC_DMA @ Beat %lu] Transferred %zu bytes (64-bit burst), IRQ raised.\n", sys->master_beats, bytes);
}

/* MMIO register space 0x300-0x4FF.
 * Routes to controller registers per plan.md §3C. */
uint32_t mmio_read32(system_t *sys, uint32_t offset) {
    if (offset >= MMIO_GPC_BASE && offset < MMIO_SMAC_BASE) {
        uint32_t gpc_off = offset - MMIO_GPC_BASE;
        if (gpc_off == GPC_REG_SR) return sys->gpc.sr;
        if (gpc_off == GPC_REG_DATA) return sys->gpc.data;
        return sys->gpc.ccr;
    }
    if (offset >= MMIO_SMAC_BASE && offset < MMIO_SMLCC_BASE) {
        if (offset == 0x00) return sys->smac.sscr;
        if (offset == 0x04) return sys->smac.stisr;
        return 0;
    }
    if (offset >= MMIO_SMLCC_BASE && offset < MMIO_NPS_BASE)
        return smlcc_mmio_read(sys, offset - MMIO_SMLCC_BASE);
    if (offset >= MMIO_NPS_BASE && offset < MMIO_PRT_BASE)
        return nps_mmio_read(sys, offset - MMIO_NPS_BASE);
    if (offset >= MMIO_PRT_BASE && offset < MMIO_CRD_BASE)
        return sys->gpc_dev[1].status;
    if (offset >= MMIO_CRD_BASE && offset < MMIO_MTU_BASE)
        return sys->gpc_dev[2].status;
    if (offset >= MMIO_MTU_BASE && offset < MMIO_MTU_BASE + MMIO_REGS_SIZE)
        return mtu_mmio_read(sys, offset - MMIO_MTU_BASE);
    return 0;
}

void mmio_write32(system_t *sys, uint32_t offset, uint32_t val) {
    if (offset >= MMIO_GPC_BASE && offset < MMIO_SMAC_BASE) {
        uint32_t gpc_off = offset - MMIO_GPC_BASE;
        if (gpc_off == GPC_REG_CCR) {
            sys->gpc.ccr = (uint16_t)val;
            gpc_write_register(sys, GPC_REG_CCR, val);
        } else if (gpc_off == GPC_REG_DATA) {
            sys->gpc.data = val;
            gpc_write_register(sys, GPC_REG_DATA, val);
        }
        return;
    }
    if (offset >= MMIO_SMAC_BASE && offset < MMIO_SMLCC_BASE) {
        if (offset == 0x00) sys->smac.sscr = val;
        if (offset == 0x04) sys->smac.stisr = val;
        return;
    }
    if (offset >= MMIO_SMLCC_BASE && offset < MMIO_NPS_BASE) {
        smlcc_mmio_write(sys, offset - MMIO_SMLCC_BASE, val);
        return;
    }
    if (offset >= MMIO_NPS_BASE && offset < MMIO_PRT_BASE) {
        nps_mmio_write(sys, offset - MMIO_NPS_BASE, val);
        return;
    }
    if (offset >= MMIO_PRT_BASE && offset < MMIO_CRD_BASE) {
        sys->gpc_dev[1].status = (uint16_t)val;
        return;
    }
    if (offset >= MMIO_CRD_BASE && offset < MMIO_MTU_BASE) {
        sys->gpc_dev[2].status = (uint16_t)val;
        return;
    }
    if (offset >= MMIO_MTU_BASE && offset < MMIO_MTU_BASE + MMIO_REGS_SIZE) {
        mtu_mmio_write(sys, offset - MMIO_MTU_BASE, val);
        return;
    }
}