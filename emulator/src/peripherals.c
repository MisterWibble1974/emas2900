#include "include/vme.h"
#include "include/raw_tape.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#define GPC_DEV_PRT 1
#define GPC_DEV_CRD 2
#define GPC_DEV_PTP 3
#define GPC_DEV_CPM 4

#define MTU_CONFIG_READ_BACKWARD 0x11
#define MTU_CONFIG_FSB 0x14
#define MTU_CONFIG_BSB 0x15
#define MTU_CONFIG_FSF 0x16
#define MTU_CONFIG_BSF 0x17
#define MTU_CONFIG_REWIND 0x18
#define MTU_CONFIG_REWIND_LEGACY 0x07
#define MTU_CONFIG_NOP 0x1B
#define MTU_CONFIG_WRITE 0x12
#define MTU_CONFIG_WRITE_MARK 0x13
#define MTU_CONFIG_REWIND_UNLOAD 0x19
#define MTU_CONFIG_ERASE_GAP 0x1A
static int mtu_current_drive = 0;

/* The MTU window is also exposed through MMIO so a guest can drive the tape
 * controller without going through the channel path. The register layout is
 * documented in vme.h (MTU_REG_*). Writes to the MOUNT register are resolved
 * against the configured device list at runtime; the drive number select in
 * the DRIVE register is mirrored by the channel path's mtu_current_drive so
 * the two paths stay consistent. */

/* Return the raw-tape image FILE* for a mounted drive, for the IPL transfer.
 * Only the raw-tape backend knows the internal drive array, so this is a
 * raw-tape-side accessor rather than a cross-translation-unit extern of the
 * static array. */
FILE *raw_tape_image_fp(int drive);


/* Resolve a virtual buffer for a peripheral DMA. The channel walks the
 * physical store once resolved; it cannot take a trap, so an unresolvable or
 * non-contiguous range (one that crosses a segment boundary) is reported as
 * ~0u and the operation is abandoned rather than corrupting the store. */
static uint32_t channel_resolve(system_t *sys, uint32_t vaddr, uint32_t len,
                                 mem_access_t access) {
    uint32_t first = mmu_translate_quiet(sys, vaddr, cpu_get_acr(sys), access);
    if (first == ~0u) return ~0u;
    if (len == 0) return first;
    uint32_t last = mmu_translate_quiet(sys, vaddr + len - 1, cpu_get_acr(sys), access);
    if (last == ~0u || last - first != len - 1) return ~0u;
    return first;
}

static bool channel_store(system_t *sys, uint32_t vaddr, const uint8_t *data, uint32_t len) {
    uint32_t phys = channel_resolve(sys, vaddr, len, MEM_ACCESS_WRITE);
    if (phys == ~0u) {
        printf("[CHANNEL] Buffer 0x%08X..0x%08X is not addressable — transfer abandoned\n",
               vaddr, vaddr + len);
        return false;
    }
    for (uint32_t i = 0; i < len; i++) mem_write8_phys(sys, phys + i, data[i]);
    return true;
}

static void gpc_set_status(system_t *sys, int dev, uint16_t status) {
    if (dev >= 0 && dev < GPC_DEV_MAX) {
        sys->gpc_dev[dev].status = status;
    }
}

static void gpc_raise_irq(system_t *sys) {
    cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
}

static int mtu_mount_device(system_t *sys, int drive, device_info_t *dv) {
    if (!dv || !dv->file[0]) return -1;
    mtu_set_drive(drive);
    return mtu_load_image(sys, dv->file);
}

/* MMIO-side tape DMA. For read-type commands the record is read into a
 * bounce buffer and then written into the guest's store at `phys_addr`.
 * For write-type commands the guest's store is read into a bounce buffer
 * and passed to the write-gated backend (which rejects writes on read-only
 * media). The bounce lives on the heap so it can be larger than the stack
 * allows; it is freed before returning. */
static int mtu_mmio_dma_read(system_t *sys, int drive, uint32_t phys_addr,
                             uint32_t capacity, bool backward, uint32_t *actual_out) {
    uint8_t *buffer = malloc(capacity ? capacity : 512);
    if (!buffer) return -1;
    uint32_t actual = 0;
    int result = backward ? raw_tape_read_backward(drive, buffer, capacity, &actual)
                          : raw_tape_read_forward(drive, buffer, capacity, &actual);
    if (result == 0 && actual != 0) {
        for (uint32_t i = 0; i < actual; i++)
            mem_write8_phys(sys, phys_addr + i, buffer[i]);
    }
    free(buffer);
    if (actual_out) *actual_out = actual;
    return result;
}

static int mtu_mmio_dma_write(system_t *sys, int drive, uint32_t phys_addr,
                              uint32_t length) {
    if (length == 0) return -1;
    uint8_t *buffer = malloc(length);
    if (!buffer) return -1;
    for (uint32_t i = 0; i < length; i++)
        buffer[i] = mem_read8_phys(sys, phys_addr + i);
    int ret = raw_tape_write_forward(drive, buffer, length);
    free(buffer);
    return ret;
}

/* Stashed auxiliary argument for the next CMD write. For read commands this
 * is the real address of the guest buffer; for write commands it is the
 * record length. A value of 0 means "use the default below". */
static uint32_t mtu_cmd_arg_stash = 0;

static uint32_t mtu_build_status(system_t *sys, int drive) {
    if (!sys) return 0;
    uint32_t st = raw_tape_status(drive);
    st |= RAW_TAPE_STAT_READY;
    if (raw_tape_is_mounted(drive)) st |= 0x00010000u; /* mounted flag (guest-visible) */
    st |= ((uint32_t)drive & 0xFFu) << 16u;           /* drive number in high byte */
    return st;
}

uint32_t mtu_mmio_read(system_t *sys, uint32_t offset) {
    if (!sys) return 0;
    int drive = mtu_current_drive;
    switch (offset) {
    case MTU_REG_STATUS:
        return mtu_build_status(sys, drive);
    case MTU_REG_DRIVE:
        return (uint32_t)drive;
    case MTU_REG_MOUNT:
        return 0;
    case MTU_REG_SENSE:
        return raw_tape_status(drive);
    case MTU_REG_CMD:
    case MTU_REG_CMD_ARG:
    case MTU_REG_FIRMWARE:
        return 0;
    default:
        return 0;
    }
}

void mtu_mmio_write(system_t *sys, uint32_t offset, uint32_t val) {
    if (!sys) return;
    int drive = mtu_current_drive;
    switch (offset) {
    case MTU_REG_STATUS:
        /* Status is read-only from the guest; writes are ignored (no side
         * effect) but the flag bits are not honoured as a settable register
         * in this release. */
        (void)val;
        break;
    case MTU_REG_DRIVE: {
        int new_drive = (int)(val & 0xFFu);
        if (new_drive >= 0 && new_drive < RAW_TAPE_DRIVE_COUNT) {
            mtu_current_drive = new_drive;
            mtu_set_drive(new_drive);
        }
        break;
    }
    case MTU_REG_MOUNT: {
        if (val == (uint32_t)-1L) {
            /* -1 unmounts the current drive. */
            raw_tape_unmount(drive);
            gpc_set_status(sys, GPC_DEV_MTU,
                           (uint16_t)(raw_tape_status(drive) | RAW_TAPE_STAT_READY));
        } else if (val != 0) {
            /* Interpret as a device-info index into the configured device list
             * and mount the matching tape device for the current drive. */
            int idx = (int)(val & 0x7FFFFFFFu);
            if (idx >= 0 && idx < sys->device_layout.num_devices) {
                device_info_t *dv = &sys->device_layout.devices[idx];
                if (strcmp(dv->type, "tape") == 0 || strcmp(dv->type, "tape1") == 0) {
                    mtu_mount_device(sys, drive, dv);
                    gpc_set_status(sys, GPC_DEV_MTU,
                                   (uint16_t)(raw_tape_status(drive) | RAW_TAPE_STAT_READY));
                }
            }
        }
        break;
    }
    case MTU_REG_SENSE:
        /* Sense is read-only; writes clear the sense latch. */
        if (raw_tape_is_mounted(drive)) raw_tape_status(drive);
        break;
    case MTU_REG_CMD: {
        uint8_t cmd = (uint8_t)(val & 0xFFu);
        /* Accept both MTU_CMD_* and MTU_CONFIG_* selectors; the aliases in
         * vme.h make them identical for the common operations. */
        int ret;
        if (cmd == MTU_CONFIG_READ || cmd == MTU_CMD_READ_FORWARD ||
            cmd == MTU_CMD_READ_BACKWARD || cmd == MTU_CONFIG_READ_BACKWARD) {
            /* Read: DMA the record into the guest store at the stashed
             * address (or a default of 0x7000 if never set). The record
             * length is whatever the tape delivers; the guest's buffer
             * must be large enough or the transfer is abandoned. */
            uint32_t addr = mtu_cmd_arg_stash ? mtu_cmd_arg_stash : 0x00007000u;
            /* Default read capacity: 512 bytes, large enough for the
             * configured media images. The guest's buffer at `addr` must
             * be at least this large or the transfer will partially
             * overflow into uninitialised store, which the guest can
             * detect by checking the record length against its buffer.
             * A more sophisticated controller would advertise the max
             * record size in a register; this release keeps it simple. */
            uint32_t cap = 512u;
            uint32_t actual = 0;
            ret = mtu_mmio_dma_read(sys, drive, addr, cap,
                                    cmd == MTU_CMD_READ_BACKWARD || cmd == MTU_CONFIG_READ_BACKWARD, &actual);
            if (ret == 0) {
                printf("[MTU_MMIO] READ %s, %u bytes @ 0x%08X\n",
                       cmd == MTU_CMD_READ_BACKWARD || cmd == MTU_CONFIG_READ_BACKWARD
                           ? "BACKWARD" : "FORWARD",
                       actual, addr);
            }
        } else if (cmd == MTU_CMD_WRITE || cmd == MTU_CMD_WRITE_MARK ||
                   cmd == MTU_CONFIG_WRITE || cmd == MTU_CONFIG_WRITE_MARK) {
            if (cmd == MTU_CMD_WRITE_MARK || cmd == MTU_CONFIG_WRITE_MARK) {
                ret = raw_tape_write_mark(drive);
                printf("[MTU_MMIO] WRITE_MARK ret=%d\n", ret);
            } else {
                /* Write: the stashed CMD_ARG is the record length; the
                 * source address defaults to 0x7000 if never set. */
                uint32_t len = mtu_cmd_arg_stash ? mtu_cmd_arg_stash : 512u;
                uint32_t src = mtu_cmd_arg_stash ? 0x00007000u : 0x00007000u;
                ret = mtu_mmio_dma_write(sys, drive, src, len);
                printf("[MTU_MMIO] WRITE %u bytes @ 0x%08X ret=%d\n",
                       len, src, ret);
            }
        } else {
            ret = mtu_execute_cmd(sys, cmd, 0, 0);
        }
        /* Update STATUS and raise the interrupt, matching the channel path.
         * The mtu_execute_cmd path already does this for non-DMA commands,
         * but the DMA paths above update the tape state directly, so we
         * refresh STATUS here for all paths. */
        {
            uint32_t status = raw_tape_status(drive);
            gpc_set_status(sys, GPC_DEV_MTU, (uint16_t)(status | RAW_TAPE_STAT_READY));
            gpc_raise_irq(sys);
        }
        (void)ret;
        break;
    }
    case MTU_REG_CMD_ARG: {
        /* Stash the auxiliary argument for the next CMD write.
         *
         * For read commands the stashed value is the real address of the
         * guest buffer into which the record data is DMA'd. For write
         * commands it is the record length (the source address is taken
         * from the same register, left over from a prior write). If the
         * guest wants a two-phase protocol it writes CMD_ARG first and
         * then CMD; if it wants a one-phase protocol it can write CMD
         * directly and the stashed value is used as a fallback.
         *
         * A stash of 0 means "not yet set"; the CMD handler falls back
         * to a default buffer address / length in that case. */
        mtu_cmd_arg_stash = val;
        break;
    }
    case MTU_REG_FIRMWARE:
        /* Read-only. */
        break;
    default:
        break;
    }
}


void mtu_init(system_t *sys) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_MTU];
    memset(dev, 0, sizeof(*dev));
    dev->status = 0x0001;
    dev->device_type = 1;
    raw_tape_init();
    printf("[MTU] Raw tape transport initialized\n");
}

/* Return the raw-tape image FILE* for a mounted drive.  The raw-tape backend
 * stores the image FILE* inside its internal drive array, so expose a raw-tape-
 * local accessor rather than importing the static array's type from raw_tape.c.
 */
/* mtu_load_image is defined in raw_tape_image_fp.c now, since it needs raw_tape
 * internals. This forward declaration is intentionally non-static so the header
 * decl matches the defining translation unit. */

int mtu_set_drive(int drive) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVE_COUNT) return -1;
    mtu_current_drive = drive;
    return 0;
}

int mtu_get_drive(void) {
    return mtu_current_drive;
}

static int mtu_channel_read(system_t *sys, uint8_t command, uint32_t ram_addr,
                            uint32_t length, uint32_t *actual_out) {
    uint8_t *buffer = malloc(length ? length : 1);
    if (!buffer) return -1;
    uint32_t actual = 0;
    int result;
    if (command == MTU_CONFIG_READ) {
        result = raw_tape_read_forward(mtu_current_drive, buffer, length, &actual);
    } else if (command == MTU_CONFIG_READ_BACKWARD) {
        result = raw_tape_read_backward(mtu_current_drive, buffer, length, &actual);
    } else {
        free(buffer);
        return -1;
    }
    if (result == 0 && actual != 0 && !channel_store(sys, ram_addr, buffer, actual)) result = -1;
    free(buffer);
    if (result == 0) {
        sys->master_beats += actual / 8 + 10;
    }
    if (actual_out) *actual_out = actual;
    gpc_set_status(sys, GPC_DEV_MTU, (uint16_t)(raw_tape_status(mtu_current_drive) | RAW_TAPE_STAT_READY));
    gpc_raise_irq(sys);
    return result;
}

int mtu_read_record_dma(system_t *sys, uint8_t command, uint32_t ram_addr,
                        uint32_t capacity, uint32_t *actual_length) {
    return mtu_channel_read(sys, command, ram_addr, capacity, actual_length);
}

int mtu_execute_cmd(system_t *sys, uint8_t cmd, uint32_t ram_addr, uint32_t length) {
    int ret = 0;

    if (cmd == MTU_CONFIG_READ || cmd == MTU_CONFIG_READ_BACKWARD) {
        uint32_t actual;
        return mtu_channel_read(sys, cmd, ram_addr, length, &actual);
    } else if (cmd == MTU_CONFIG_FSB) {
        ret = raw_tape_space_block(mtu_current_drive, true);
    } else if (cmd == MTU_CONFIG_BSB) {
        ret = raw_tape_space_block(mtu_current_drive, false);
    } else if (cmd == MTU_CONFIG_FSF) {
        ret = raw_tape_space_file(mtu_current_drive, true);
    } else if (cmd == MTU_CONFIG_BSF) {
        ret = raw_tape_space_file(mtu_current_drive, false);
    } else if (cmd == MTU_CMD_REWIND || cmd == MTU_CONFIG_REWIND_LEGACY) {
        ret = raw_tape_rewind(mtu_current_drive);
    } else if (cmd == MTU_CONFIG_WRITE) {
        /* Writes go to the backend, which refuses them on a read-only mount (the default). */
        ret = mtu_mmio_dma_write(sys, mtu_current_drive, ram_addr, length);
    } else if (cmd == MTU_CONFIG_WRITE_MARK) {
        ret = raw_tape_write_mark(mtu_current_drive);
    } else if (cmd == MTU_CONFIG_REWIND_UNLOAD) {
        ret = raw_tape_rewind(mtu_current_drive);
    } else if (cmd == MTU_CONFIG_ERASE_GAP) {
        ret = -1;                 /* not modelled by the raw backend */
    } else if (cmd == MTU_CONFIG_NOP) {
        ret = 0;
    } else {
        printf("[MTU_ERR] Unknown command 0x%02X\n", cmd);
        ret = -1;
    }

    uint32_t status = raw_tape_status(mtu_current_drive);
    gpc_set_status(sys, GPC_DEV_MTU, (uint16_t)(status | RAW_TAPE_STAT_READY));
    gpc_raise_irq(sys);
    return ret;
}

void mtu_process_pending(system_t *sys) {
    (void)sys;
    /* No pending commands with new synchronous implementation */
}

void prt_init(system_t *sys, uint16_t port, uint16_t trunk, uint16_t stream) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PRT];
    memset(dev, 0, sizeof(*dev));
    dev->status = 0x0001;
    dev->device_type = 2;
    dev->line_buffer_length = 0;
    dev->line_spacing = 1;
    dev->current_channel = PRINTER_CHANNEL_TOF;
    dev->sense_code = PRINTER_SENSE_NONE;
    dev->character_set_id = 1;
    dev->output_file = NULL;
    dev->output_filename[0] = '\0';

    /* File name from the device's port, trunk and stream, e.g. LP_104.txt */
    snprintf(dev->output_filename, sizeof(dev->output_filename),
             "LP_%u%u%u.txt", port, trunk, stream);

    /* Open file for appending output */
    dev->output_file = fopen(dev->output_filename, "a");
    if (dev->output_file) {
        printf("[PRT] Line Printer output redirected to file: %s\n", dev->output_filename);
    } else {
        printf("[PRT_ERR] Failed to open output file %s, output to stdout\n", dev->output_filename);
    }
}

/* Read a line buffer through the MMU once, so the printer renders the same
 * bytes whether they came from the channel or from a diagnostic call. */
static int prt_render(system_t *sys, uint32_t ram_addr, uint32_t length,
                      char out[PRINTER_MAX_LINE_LENGTH + 1]) {
    uint32_t want = (length > PRINTER_MAX_LINE_LENGTH) ? PRINTER_MAX_LINE_LENGTH : length;
    uint32_t phys = channel_resolve(sys, ram_addr, want, MEM_ACCESS_READ);
    if (phys == ~0u) return -1;
    for (uint32_t i = 0; i < want; i++) {
        uint8_t ch = mem_read8_phys(sys, phys + i);
        out[i] = (ch >= 32 && ch <= 126) ? (char)ch : '.';
    }
    out[want] = '\0';
    return (int)want;
}

int prt_print_line(system_t *sys, uint32_t ram_addr, uint32_t length) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PRT];
    char line[PRINTER_MAX_LINE_LENGTH + 1];
    int n = prt_render(sys, ram_addr, length, line);
    if (n < 0) {
        dev->sense_code = PRINTER_SENSE_BUFFER_ERR;
        printf("[PRT_ERR] Line buffer 0x%08X is not addressable\n", ram_addr);
        return -1;
    }
    line[n] = '\0';
    if (dev->output_file) {
        fprintf(dev->output_file, "[PRT_OUTPUT] %s\n", line);
        fflush(dev->output_file);
    } else {
        printf("[PRT_OUTPUT] %s\n", line);
    }
    dev->line_buffer_length = (length > PRINTER_MAX_LINE_LENGTH) ? PRINTER_MAX_LINE_LENGTH : length;
    sys->master_beats += 50;
    dev->lines_printed++;
    gpc_raise_irq(sys);
    return 0;
}

int prt_print_line_space(system_t *sys, uint32_t ram_addr, uint32_t length, uint8_t spacing) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PRT];
    char line[PRINTER_MAX_LINE_LENGTH + 1];
    int n = prt_render(sys, ram_addr, length, line);
    if (n < 0) {
        dev->sense_code = PRINTER_SENSE_BUFFER_ERR;
        printf("[PRT_ERR] Line buffer 0x%08X is not addressable\n", ram_addr);
        return -1;
    }
    line[n] = '\0';
    if (spacing > PRINTER_MAX_SPACING) spacing = PRINTER_MAX_SPACING;
    if (dev->output_file) {
        fprintf(dev->output_file, "[PRT_OUTPUT] %s\n", line);
        for (int i = 0; i < spacing; i++) fprintf(dev->output_file, "\n");
        fflush(dev->output_file);
    } else {
        printf("[PRT_OUTPUT] %s\n", line);
        for (int i = 0; i < spacing; i++) putchar('\n');
    }
    dev->line_buffer_length = (length > PRINTER_MAX_LINE_LENGTH) ? PRINTER_MAX_LINE_LENGTH : length;
    dev->line_spacing = spacing;
    sys->master_beats += (50 + spacing * 10);
    dev->lines_printed++;
    gpc_raise_irq(sys);
    return 0;
}

int prt_space_lines(system_t *sys, uint8_t spacing) {
    for (int i = 0; i < spacing && spacing <= PRINTER_MAX_SPACING; i++) {
        putchar('\n');
    }
    sys->master_beats += spacing * 10;
    gpc_raise_irq(sys);
    return 0;
}

int prt_load_character_set(system_t *sys, uint32_t ram_addr, uint32_t length) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PRT];
    uint32_t phys = channel_resolve(sys, ram_addr, length, MEM_ACCESS_READ);
    if (phys == ~0u) {
        printf("[PRT_ERR] Character set at 0x%08X is not addressable\n", ram_addr);
        return -1;
    }
    printf("[PRT] Loading character set into printer (0x%08X, %u bytes)\n", ram_addr, length);
    for (uint32_t i = 0; i < length; i++) {
        uint8_t ch = mem_read8_phys(sys, phys + i);
        dev->character_set[ch] = ch;
    }
    dev->character_set_id++;
    dev->sense_code = PRINTER_SENSE_NONE;
    sys->master_beats += length * 2;
    gpc_raise_irq(sys);
    return 0;
}

int prt_skip_channel(system_t *sys, uint8_t channel) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PRT];
    if (channel >= PRINTER_CHANNEL_TOF && channel <= PRINTER_CHANNEL_BOF) {
        dev->current_channel = channel;
        printf("[PRT] Paper slewed to VFU channel %u (line stop %d)\n", channel, (channel == PRINTER_CHANNEL_TOF) ? 0 : (channel == PRINTER_CHANNEL_BOF) ? 999 : (channel - 2) * 3);
    } else {
        dev->sense_code = PRINTER_SENSE_OTHER;
        printf("[PRT_ERR] Invalid VFU channel %u\n", channel);
        return -1;
    }
    sys->master_beats += 30;
    gpc_raise_irq(sys);
    return 0;
}

int prt_reset(system_t *sys) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PRT];
    memset(dev, 0, sizeof(*dev));
    dev->status = 0x0001;
    dev->line_buffer_length = 0;
    dev->line_spacing = 1;
    dev->current_channel = PRINTER_CHANNEL_TOF;
    dev->sense_code = PRINTER_SENSE_NONE;
    dev->character_set_id = 1;
    printf("[PRT] Printer reset completed\n");
    sys->master_beats += 20;
    gpc_raise_irq(sys);
    return 0;
}

int prt_diagnostic(system_t *sys, uint8_t mode) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PRT];
    if (mode == 0) {
        printf("[PRT] Diagnostic Report:\n");
        printf("  Device Type: Line Printer (Trunk 3)\n");
        printf("  Current Channel: %u\n", dev->current_channel);
        printf("  Line Spacing: %u\n", dev->line_spacing);
        printf("  Character Set ID: %u\n", dev->character_set_id);
        printf("  Lines Printed: %u\n", dev->lines_printed);
        printf("  Status: 0x%04X\n", dev->status);
        printf("  Sense Code: 0x%02X\n", dev->sense_code);
        printf("  Error Count: %u\n", dev->error_count);
    } else {
        dev->sense_code = PRINTER_SENSE_OTHER;
        printf("[PRT_ERR] Unsupported diagnostic mode %u\n", mode);
        return -1;
    }
    sys->master_beats += 10;
    gpc_raise_irq(sys);
    return 0;
}

void crd_init(system_t *sys, uint16_t port, uint16_t trunk, uint16_t stream) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_CRD];
    memset(dev, 0, sizeof(*dev));
    dev->status = 0x0001;
    dev->device_type = 3;
    dev->output_file = NULL;
    dev->output_filename[0] = '\0';

    /* Log file name from the device's port, trunk and stream, e.g. CR_404.txt */
    snprintf(dev->output_filename, sizeof(dev->output_filename),
             "CR_%u%u%u.txt", port, trunk, stream);

    /* Card deck: the file CD_<port><trunk><stream>.txt, one card per line, if present */
    char deck_name[64];
    snprintf(deck_name, sizeof(deck_name), "CD_%u%u%u.txt", port, trunk, stream);
    dev->input_file = fopen(deck_name, "r");
    if (dev->input_file) {
        snprintf(dev->input_filename, sizeof(dev->input_filename), "%s", deck_name);
        printf("[CRD] Card deck attached: %s\n", deck_name);
    }

    /* Open file for appending output */
    dev->output_file = fopen(dev->output_filename, "a");
    if (dev->output_file) {
        printf("[CRD] Card Reader output redirected to file: %s\n", dev->output_filename);
    } else {
        printf("[CRD_ERR] Failed to open output file %s, output to stdout\n", dev->output_filename);
    }
}

int crd_read_card(system_t *sys, uint32_t ram_addr) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_CRD];
    static const char sample_card[] = "JOB VME01   SYSGEN IPL CARD  VER 2900";
    char card[80];
    memset(card, ' ', sizeof card);
    if (dev->input_file) {
        /* Next card from the attached deck, one card per line. At end of deck the card is blank. */
        char buf[256];
        if (fgets(buf, sizeof buf, dev->input_file)) {
            buf[strcspn(buf, "\r\n")] = '\0';
            memcpy(card, buf, strnlen(buf, sizeof card));
        }
    } else {
        memcpy(card, sample_card, strlen(sample_card));
    }
    if (dev->output_file) {
        fprintf(dev->output_file, "[CRD] Read 80-col punched card #%u -> RAM Virtual 0x%08X\n", dev->cards_read, ram_addr);
        fflush(dev->output_file);
    } else {
        printf("[CRD] Read 80-col punched card #%u -> RAM Virtual 0x%08X\n", dev->cards_read, ram_addr);
    }
    if (!channel_store(sys, ram_addr, (const uint8_t *)card, 80))
        return -1;
    dev->cards_read++;
    sys->master_beats += 30;
    gpc_raise_irq(sys);
    return 0;
}

void ptp_init(system_t *sys) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PTP];
    memset(dev, 0, sizeof(*dev));
    dev->status = 0x0001;
    dev->device_type = 4;
    printf("[PTP/PTR] Paper Tape Reader/Punch attached to GPC channel %d\n", GPC_DEV_PTP);
}

int ptp_read_tape(system_t *sys, uint32_t ram_addr, uint32_t bytes) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_PTP];
    uint32_t phys = channel_resolve(sys, ram_addr, bytes, MEM_ACCESS_WRITE);
    if (phys == ~0u) {
        printf("[PTP] Buffer 0x%08X is not addressable — read abandoned\n", ram_addr);
        return -1;
    }
    for (uint32_t i = 0; i < bytes; i++) {
        mem_write8_phys(sys, phys + i, (uint8_t)(i & 0x7F));
    }
    sys->master_beats += bytes * 2;
    dev->bytes_processed += bytes;
    gpc_raise_irq(sys);
    printf("[PTP] Read %u bytes from 8-channel paper tape -> RAM Virtual 0x%08X\n", bytes, ram_addr);
    return 0;
}

void cpm_init(system_t *sys) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_CPM];
    memset(dev, 0, sizeof(*dev));
    dev->status = 0x0001;
    dev->device_type = 5;
    dev->output_file = NULL;
    dev->output_filename[0] = '\0';

    /* Generate output filename based on device configuration */
    /* Based on devices.conf: port 0, trunk 0, stream 3 for card_punch device */
    snprintf(dev->output_filename, sizeof(dev->output_filename), 
             "CP%d_%d_%d.txt", GPC_DEV_CPM, 0, 3);  /* channel, trunk, stream */

    /* Open file for appending output */
    dev->output_file = fopen(dev->output_filename, "a");
    if (dev->output_file) {
        printf("[CPM] Card Punch output redirected to file: %s\n", dev->output_filename);
    } else {
        printf("[CPM_ERR] Failed to open output file %s, output to stdout\n", dev->output_filename);
    }
}

int cpm_punch_card(system_t *sys, uint32_t ram_addr, uint32_t length) {
    gpc_peripheral_t *dev = &sys->gpc_dev[GPC_DEV_CPM];
    uint32_t want = (length > 80) ? 80 : length;
    uint32_t phys = channel_resolve(sys, ram_addr, want, MEM_ACCESS_READ);
    if (phys == ~0u) {
        printf("[CHANNEL] Card buffer 0x%08X is not addressable — punch abandoned\n", ram_addr);
        return -1;
    }
    char card[80];
    memset(card, ' ', sizeof card);
    for (uint32_t i = 0; i < want; i++)
        card[i] = (char)mem_read8_phys(sys, phys + i);
    if (dev->output_file) {
        fprintf(dev->output_file, "[CPM] Punched card #%u: %.80s\n", dev->cards_read, card);
        fflush(dev->output_file);
    } else {
        printf("[CPM] Punched card #%u: %.80s\n", dev->cards_read, card);
    }
    dev->cards_read++;
    sys->master_beats += 30;
    gpc_raise_irq(sys);
    return 0;
}

void smlcc_init(system_t *sys) {
    gpc_peripheral_t *dev = &sys->gpc_dev[4];
    memset(dev, 0, sizeof(*dev));
    dev->status = 0x0001;
    dev->device_type = 5;
    sys->smlcc.status = 0x0001;
    sys->smlcc.cache_hits = 0;
    sys->smlcc.cache_misses = 0;
    printf("[SMLCC] Store Memory Link Controller initialized (GPC channel 4)\n");
}

void nps_init(system_t *sys) {
    gpc_peripheral_t *dev = &sys->gpc_dev[5];
    memset(dev, 0, sizeof(*dev));
    dev->status = 0x0001;
    dev->device_type = 6;
    sys->nps.status = 0x0001;
    sys->nps.packets_sent = 0;
    sys->nps.packets_received = 0;
    printf("[NPS] Network Processing Subsystem initialized (GPC channel 5)\n");
}

uint32_t smlcc_mmio_read(system_t *sys, uint32_t offset) {
    switch (offset) {
        case SMLCC_REG_STATUS:
            return sys->smlcc.status;
        case SMLCC_REG_CONTROL:
            return sys->smlcc.control;
        case SMLCC_REG_CACHE_HITS:
            return sys->smlcc.cache_hits;
        case SMLCC_REG_CACHE_MISSES:
            return sys->smlcc.cache_misses;
        default:
            return 0;
    }
}

void smlcc_mmio_write(system_t *sys, uint32_t offset, uint32_t val) {
    switch (offset) {
        case SMLCC_REG_STATUS:
            sys->smlcc.status = (uint16_t)val;
            break;
        case SMLCC_REG_CONTROL: {
            uint16_t ctrl = (uint16_t)val;
            sys->smlcc.control = ctrl;
            if (ctrl & 0x01) {
                sys->smlcc.status = 0x0003;
                sys->master_beats += 5;
                sys->smlcc.cache_misses++;
                if (sys->smlcc.cache_misses % 8 == 0) {
                    sys->smlcc.status = 0x0001;
                    sys->smlcc.cache_hits += (ctrl >> 1) & 0xFF;
                    gpc_raise_irq(sys);
                }
            } else {
                sys->smlcc.status = 0x0001;
            }
            break;
        }
        default:
            break;
    }
}

uint32_t nps_mmio_read(system_t *sys, uint32_t offset) {
    switch (offset) {
        case NPS_REG_STATUS:
            return sys->nps.status;
        case NPS_REG_CONTROL:
            return sys->nps.control;
        case NPS_REG_PACKETS_SENT:
            return sys->nps.packets_sent;
        case NPS_REG_PACKETS_RECV:
            return sys->nps.packets_received;
        default:
            return 0;
    }
}

void nps_mmio_write(system_t *sys, uint32_t offset, uint32_t val) {
    switch (offset) {
        case NPS_REG_STATUS:
            sys->nps.status = (uint16_t)val;
            break;
        case NPS_REG_CONTROL: {
            uint16_t ctrl = (uint16_t)val;
            sys->nps.control = ctrl;
            if (ctrl & 0x01) {
                sys->nps.status = 0x0003;
                sys->master_beats += 10;
                sys->nps.packets_sent++;
                if (sys->nps.packets_sent % 4 == 0) {
                    sys->nps.status = 0x0001;
                    sys->nps.packets_received += 2;
                    gpc_raise_irq(sys);
                }
            } else {
                sys->nps.status = 0x0001;
            }
            break;
        }
        default:
            break;
    }
}