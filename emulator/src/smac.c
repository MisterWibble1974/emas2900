#include "include/vme.h"
#include "include/raw_tape.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void smac_init(system_t *sys) {
    sys->smac.sscr = 0xC0040000;
    sys->smac.stisr = 0x00000000;
    raw_tape_init();
    printf("[SMAC] Behavioral Model Initialized (raw-tape backend).\n");
}

static bool channel_resolve_buf(system_t *sys, uint32_t vaddr, uint32_t len, mem_access_t acc,
                                uint32_t *first_out) {
    if (len == 0) return false;
    uint32_t first = mmu_translate_quiet(sys, vaddr, cpu_get_acr(sys), acc);
    if (first == ~0u) return false;
    uint32_t last = mmu_translate_quiet(sys, vaddr + len - 1, cpu_get_acr(sys), acc);
    if (last == ~0u || last - first != len - 1) return false;
    if (first_out) *first_out = first;
    return true;
}
void smac_execute_ccw_chain(system_t *sys, uint32_t ccw_head_addr) {
    uint32_t current_addr = ccw_head_addr;
    bool chaining = true;
    uint32_t depth = 0;
    printf("[TIMED_CCW] Chain Execution Started at Beat: %lu\n", sys->master_beats);
    while (chaining && depth++ < 64) {
        ccw_descriptor_t ccw;
        uint8_t *ccw_bytes = (uint8_t *)&ccw;
        uint32_t ccw_phys = mmu_translate_quiet(sys, current_addr, cpu_get_acr(sys), MEM_ACCESS_READ);
        if (ccw_phys == ~0u) {
            printf("[SMAC] CCW at 0x%08X is not addressable — chain aborted\n", current_addr);
            return;
        }
        for (size_t i = 0; i < sizeof(ccw_descriptor_t); i++)
            ccw_bytes[i] = mem_read8_phys(sys, ccw_phys + (uint32_t)i);
        sys->master_beats += 2;
        printf("  [Beat %06lu | CCW 0x%08X] CMD: 0x%02X, Len: %d, Buf: 0x%08X\n",
               sys->master_beats, current_addr, ccw.cmd, ccw.length, ccw.buffer_addr);

        /* Tape CCW handling via SMAC channel to the raw-tape backend.
         * The raw-tape backend is mounted read-only by default; writes are
         * gated (return -1, raise WRITE_PROT | ERROR). The drive is taken
         * from mtu_current_drive, which is the drive selected via the MMIO
         * DRIVE register or the config path (mtu_set_drive). */
        if (ccw.cmd == CCW_CMD_TAPE_READ || ccw.cmd == CCW_CMD_TAPE_READ_REV ||
            ccw.cmd == CCW_CMD_TAPE_WRITE || ccw.cmd == CCW_CMD_TAPE_FSF ||
            ccw.cmd == CCW_CMD_TAPE_BSF || ccw.cmd == CCW_CMD_TAPE_FSB ||
            ccw.cmd == CCW_CMD_TAPE_BSB || ccw.cmd == CCW_CMD_TAPE_REWIND ||
            ccw.cmd == CCW_CMD_TAPE_WTM || ccw.cmd == CCW_CMD_TAPE_ERASE ||
            ccw.cmd == CCW_CMD_TAPE_UNLOAD || ccw.cmd == CCW_CMD_TAPE_STATUS) {
            int drive = mtu_get_drive();
            if (drive < 0 || drive >= RAW_TAPE_DRIVE_COUNT) drive = 0;
            if (ccw.cmd == CCW_CMD_TAPE_READ) {
                uint8_t *buf = (uint8_t*)malloc(ccw.length > 0 ? ccw.length : 1);
                uint32_t actual = 0;
                if (buf) {
                    int ret = raw_tape_read_forward(drive, buf, ccw.length, &actual);
                    if (ret == 0 && actual > 0 && actual <= ccw.length) {
                        uint32_t bphys;
                        if (channel_resolve_buf(sys, ccw.buffer_addr, actual, MEM_ACCESS_WRITE, &bphys)) {
                            for (uint32_t i = 0; i < actual; i++) mem_write8_phys(sys, bphys + i, buf[i]);
                        }
                    }
                    free(buf);
                }
                sys->master_beats += 10 + (ccw.length / 16);
            } else if (ccw.cmd == CCW_CMD_TAPE_READ_REV) {
                uint8_t *buf = (uint8_t*)malloc(ccw.length > 0 ? ccw.length : 1);
                uint32_t actual = 0;
                if (buf) {
                    int ret = raw_tape_read_backward(drive, buf, ccw.length, &actual);
                    if (ret == 0 && actual > 0 && actual <= ccw.length) {
                        uint32_t bphys;
                        if (channel_resolve_buf(sys, ccw.buffer_addr, actual, MEM_ACCESS_WRITE, &bphys)) {
                            for (uint32_t i = 0; i < actual; i++) mem_write8_phys(sys, bphys + i, buf[i]);
                        }
                    }
                    free(buf);
                }
                sys->master_beats += 10 + (ccw.length / 16);
            } else if (ccw.cmd == CCW_CMD_TAPE_WRITE) {
                uint8_t *buf = (uint8_t*)malloc(ccw.length > 0 ? ccw.length : 1);
                if (buf) {
                    uint32_t bphys;
                    if (channel_resolve_buf(sys, ccw.buffer_addr, ccw.length, MEM_ACCESS_READ, &bphys)) {
                        for (uint32_t i = 0; i < ccw.length; i++) buf[i] = mem_read8_phys(sys, bphys + i);
                        raw_tape_write_forward(drive, buf, ccw.length);
                    }
                    free(buf);
                }
                sys->master_beats += 10 + (ccw.length / 16);
            } else if (ccw.cmd == CCW_CMD_TAPE_REWIND) {
                raw_tape_rewind(drive);
                sys->master_beats += 5;
            } else if (ccw.cmd == CCW_CMD_TAPE_FSF) {
                raw_tape_space_file(drive, true);
                sys->master_beats += 10;
            } else if (ccw.cmd == CCW_CMD_TAPE_BSF) {
                raw_tape_space_file(drive, false);
                sys->master_beats += 10;
            } else if (ccw.cmd == CCW_CMD_TAPE_FSB) {
                raw_tape_space_block(drive, true);
                sys->master_beats += 5;
            } else if (ccw.cmd == CCW_CMD_TAPE_BSB) {
                raw_tape_space_block(drive, false);
                sys->master_beats += 5;
            } else if (ccw.cmd == CCW_CMD_TAPE_WTM) {
                raw_tape_write_mark(drive);
                sys->master_beats += 5;
            } else if (ccw.cmd == CCW_CMD_TAPE_ERASE) {
                /* Erase gap is not supported by the raw-tape backend; map to
                 * a no-op that accounts for time. */
                sys->master_beats += 5;
            } else if (ccw.cmd == CCW_CMD_TAPE_UNLOAD) {
                raw_tape_rewind(drive);
                sys->master_beats += 5;
            } else if (ccw.cmd == CCW_CMD_TAPE_STATUS) {
                sys->master_beats += 2;
            }
            /* The drive's status (BOT/EOT/file mark/write-protect/error) is what the guest reads back through the
             * MTU sense register, so every tape command leaves it current, including the failed ones. */
            sys->gpc_dev[GPC_DEV_MTU].status = (uint16_t)(raw_tape_status(drive) | RAW_TAPE_STAT_READY);
            if (ccw.flags & CCW_FLAG_IRQ) {
                cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
            }
            if (ccw.flags & CCW_FLAG_CHAIN) {
                current_addr += sizeof(ccw_descriptor_t);
            } else {
                chaining = false;
            }
            continue;
        }

        if (ccw.cmd == CCW_CMD_WRITE) {
            uint32_t buf_phys = mmu_translate_quiet(sys, ccw.buffer_addr, cpu_get_acr(sys), MEM_ACCESS_WRITE);
            if (buf_phys == ~0u) {
                printf("[SMAC] Buffer 0x%08X is not addressable — CCW skipped\n", ccw.buffer_addr);
            } else {
                for (uint16_t i = 0; i < ccw.length; i++) {
                    uint8_t byte = mem_read8_phys(sys, buf_phys + i);
                    if (byte == 0) {
                        printf("  [SMAC] Zero terminator encountered at offset %u, stopping write\n", i);
                        break;
                    }
                    gpc_write_register(sys, GPC_REG_DATA, byte);
                    gpc_write_register(sys, GPC_REG_CCR, GPC_CMD_WRITE_CHAR);
                    gpc_schedule_tx(sys, byte);
                }
            }
        } else if (ccw.cmd == CCW_CMD_STUB) {
            if (ccw.buffer_addr >= 0x300 && ccw.buffer_addr < 0x340) {
                printf("  [MTU_TAPE_2101] Executing Command 0x%02X (%d Bytes requested)\n", ccw.cmd, ccw.length);
                sys->master_beats += (ccw.length * 2);
            }
        } else if (ccw.cmd == CCW_CMD_READ) {
            /* Generic read: read a character from the GPC (likely communications) */
            uint32_t buf_phys = mmu_translate_quiet(sys, ccw.buffer_addr, cpu_get_acr(sys), MEM_ACCESS_WRITE);
            if (buf_phys == ~0u) {
                printf("[SMAC] Buffer 0x%08X is not addressable — CCW skipped\n", ccw.buffer_addr);
            } else {
                /* Issue a read character command */
                gpc_write_register(sys, GPC_REG_CCR, GPC_CMD_READ_CHAR);
                /* Read the data register */
                uint8_t data = gpc_read_register(sys, GPC_REG_DATA);
                mem_write8_phys(sys, buf_phys, data);
            }
            sys->master_beats += 10;
        } else if (ccw.cmd == CCW_CMD_BRANCH) {
            printf("  [CCW_BRANCH] Branch command at 0x%08X\n", current_addr);
        } else if (ccw.cmd == CCW_CMD_PRINT_LINE) {
            /* Print line buffer to printer */
            uint32_t buf_phys = mmu_translate_quiet(sys, ccw.buffer_addr, cpu_get_acr(sys), MEM_ACCESS_READ);
            if (buf_phys == ~0u) {
                printf("[SMAC] Buffer 0x%08X is not addressable — CCW skipped\n", ccw.buffer_addr);
            } else {
                /* Print the buffer as a line */
                printf("[PRINTER] ");
                for (uint32_t i = 0; i < ccw.length; i++) {
                    uint8_t byte = mem_read8_phys(sys, buf_phys + i);
                    putchar(byte);
                }
                printf("\n");
                fflush(stdout);
            }
            sys->master_beats += 10 + ccw.length; /* simple timing */
        } else if (ccw.cmd == CCW_CMD_LOAD_CHARS) {
            /* Load character set into printer */
            uint32_t buf_phys = mmu_translate_quiet(sys, ccw.buffer_addr, cpu_get_acr(sys), MEM_ACCESS_READ);
            if (buf_phys == ~0u) {
                printf("[SMAC] Buffer 0x%08X is not addressable — CCW skipped\n", ccw.buffer_addr);
            } else {
                /* We do not implement character set loading, just acknowledge */
                printf("[PRINTER] Character set loaded (length %u)\n", ccw.length);
                fflush(stdout);
            }
            sys->master_beats += 10;
        } else if (ccw.cmd == CCW_CMD_SPACE_LINES) {
            /* Space N lines immediately */
            uint32_t buf_phys = mmu_translate_quiet(sys, ccw.buffer_addr, cpu_get_acr(sys), MEM_ACCESS_READ);
            if (buf_phys == ~0u) {
                printf("[SMAC] Buffer 0x%08X is not addressable — CCW skipped\n", ccw.buffer_addr);
            } else {
                /* Assume the buffer contains a 16-bit integer (big-endian) for the number of lines */
                if (ccw.length >= 2) {
                    uint16_t lines = (mem_read8_phys(sys, buf_phys) << 8) | mem_read8_phys(sys, buf_phys + 1);
                    for (uint16_t i = 0; i < lines; i++) {
                        printf("\n");
                    }
                    fflush(stdout);
                } else {
                    printf("[PRINTER] Space lines: buffer too short\n");
                    fflush(stdout);
                }
            }
            sys->master_beats += 10;
        } else if (ccw.cmd == CCW_CMD_SKIP_CHANNEL) {
            /* Skip to VFU channel */
            uint32_t buf_phys = mmu_translate_quiet(sys, ccw.buffer_addr, cpu_get_acr(sys), MEM_ACCESS_READ);
            if (buf_phys == ~0u) {
                printf("[SMAC] Buffer 0x%08X is not addressable — CCW skipped\n", ccw.buffer_addr);
            } else {
                /* Assume the buffer contains an 8-bit channel number */
                if (ccw.length >= 1) {
                    uint8_t channel = mem_read8_phys(sys, buf_phys);
                    printf("[PRINTER] Skip to channel %u\n", channel);
                    fflush(stdout);
                } else {
                    printf("[PRINTER] Skip channel: buffer too short\n");
                    fflush(stdout);
                }
            }
            sys->master_beats += 10;
        } else if (ccw.cmd == CCW_CMD_RESET_PRINTER) {
            /* Reset printer */
            printf("[PRINTER] Printer reset\n");
            fflush(stdout);
            sys->master_beats += 10;
        }
        if (ccw.flags & CCW_FLAG_IRQ) {
            printf("  [Beat %06lu] SMAC Generated IRQ Event Code: 0x01\n", sys->master_beats);
            cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
        }
        if (ccw.flags & CCW_FLAG_CHAIN) {
            current_addr += sizeof(ccw_descriptor_t);
        } else {
            chaining = false;
        }
    }
    printf("[TIMED_CCW] Chain Completed at Beat: %lu\n", sys->master_beats);
}
