#include "include/vme.h"
#include "include/scu1.h"
#include "include/raw_tape.h"
#include <stdio.h>
#include <string.h>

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
} scu1_port_state_t;

/* Global SCU1 state management */
static scu1_port_state_t g_scu1_ports[8];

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

void scu1_init(void)
{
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

/* EMAS2 TCB Processing with full channel I/O support */
static void scu1_process_tcb(system_t *sys, uint32_t tcb_base)
{
    /* Read TCB command word */
    uint32_t tcb_cmd = scu1_ram_read32(sys, tcb_base + TCB0_OFFSET);
    uint32_t tcb_ste = scu1_ram_read32(sys, tcb_base + TCB1_OFFSET);
    uint32_t tcb_desc = scu1_ram_read32(sys, tcb_base + TCB2_OFFSET);
    uint32_t tcb_dest = scu1_ram_read32(sys, tcb_base + TCB3_OFFSET);
    (void)tcb_ste;
    
    /* EMAS ORs command bits into TCB0 (stboot1s.asm): READF 0x02, REWIND 0x38,
     * SKIPD 0x200.  Decode by bit, not by comparing the whole word. */
    uint32_t cmd = tcb_cmd;
    
    if ((cmd & TCB_CMD_REWIND) == TCB_CMD_REWIND) {
        raw_tape_rewind(0);
        scu1_ram_write32(sys, tcb_base + TCBR_OFFSET, TCBR_OK_MASK);
        g_scu1_ports[0].tcb_response = TCBR_OK_MASK;
    } else if (cmd & TCB_CMD_READ) {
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

void scu1_block3_write64(system_t *sys, uint32_t addr, uint64_t data)
{
    uint32_t port = (addr >> 22) & 0x07U;
    uint32_t reg = addr & 0x7FU;
    
    if (port > 7) port = 0;
    
    switch (reg) {
        case SCU1_REG_CFLAGA:
            /* Channel flag address - used by EMAS2 for connect/start */
            g_scu1_ports[port].cflaga = data;
            
            /* Check for connect operation trigger bit */
            if (data & 0x8000000000000000ULL) {
                /* Channel connect operation */
                g_scu1_ports[port].cflaga = 0ULL;
                
                /* Process TCB for channel I/O, only once a base has been latched */
                if (g_scu1_ports[port].tcb_base_set)
                    scu1_process_tcb(sys, g_scu1_ports[port].tcb_base);

                /* A completed channel operation clears the poll flag so a guest
                 * polling PCFLAGA (FIREIO's CST poll) sees zero and completes. */
                g_scu1_ports[port].pcflaga = 0ULL;

                /* Set interrupt pending and wake the CPU so a guest that IDLEd
                 * waiting for this channel completion is resumed.  Use the console
                 * I/O priority, the same class the other I/O devices use. */
                g_scu1_ports[port].interrupt_pending = true;
                cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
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
