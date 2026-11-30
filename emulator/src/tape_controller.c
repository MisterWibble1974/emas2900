#include "include/tape_controller.h"
#include "vme.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <byteswap.h>

static TapeDrive drives[NUM_TAPE_DRIVES];
static TapeControllerState tape_ctrl;

static void swap32(uint32_t* val) {
    *val = __builtin_bswap32(*val);
}

static int read_len_field(FILE* fp, uint32_t* len) {
    if (fread(len, 1, 4, fp) != 4) return -1;
    swap32(len);
    return 0;
}

static int write_len_field(FILE* fp, uint32_t len) {
    uint32_t swapped = __builtin_bswap32(len);
    return fwrite(&swapped, 1, 4, fp) == 4 ? 0 : -1;
}

static void update_bot_eot(int drive) {
    TapeDrive* d = &drives[drive];
    d->at_bot = (d->position == 0);
    fseek(d->fp, 0, SEEK_END);
    uint64_t end = ftell(d->fp);
    d->at_eot = (d->position >= end);
    fseek(d->fp, d->position, SEEK_SET);
}

static int read_record(int drive, void* buffer, uint32_t max_len, uint32_t* actual_len, bool forward) {
    TapeDrive* d = &drives[drive];
    if (!d->mounted || !d->fp) return -1;

    if (forward) {
        uint32_t leading;
        if (read_len_field(d->fp, &leading) != 0) return -1;

        if (leading == 0xFFFFFFFF) {
            d->status |= TAPE_STAT_EOT;
            d->at_eot = true;
            return -1;
        }

        if (leading == 0) {
            uint32_t trailing;
            if (read_len_field(d->fp, &trailing) != 0) return -1;
            if (trailing == 0) {
                d->status |= TAPE_STAT_FILEMARK;
                d->last_was_filemark = true;
                *actual_len = 0;
                update_bot_eot(drive);
                return 0;
            }
            return -1;
        }

        d->last_was_filemark = false;
        if (leading > max_len) {
            fseek(d->fp, leading, SEEK_CUR);
        } else {
            if (fread(buffer, 1, leading, d->fp) != leading) return -1;
        }
        uint32_t trailing;
        if (read_len_field(d->fp, &trailing) != 0) return -1;
        if (trailing != leading) return -1;

        *actual_len = leading;
    } else {
        /* Read backward: seek to trailing length, then read backward */
        long cur = ftell(d->fp);
        if (cur < 8) {
            d->status |= TAPE_STAT_BOT;
            d->at_bot = true;
            return -1;
        }

        fseek(d->fp, -4, SEEK_CUR);
        uint32_t trailing;
        if (read_len_field(d->fp, &trailing) != 0) return -1;

        if (trailing == 0xFFFFFFFF) {
            d->status |= TAPE_STAT_EOT;
            return -1;
        }

        if (trailing == 0) {
            uint32_t leading;
            fseek(d->fp, -8, SEEK_CUR);
            if (read_len_field(d->fp, &leading) != 0) return -1;
            if (leading == 0) {
                d->status |= TAPE_STAT_FILEMARK;
                d->last_was_filemark = true;
                *actual_len = 0;
                update_bot_eot(drive);
                return 0;
            }
            return -1;
        }

        d->last_was_filemark = false;
        if (trailing > max_len) {
            fseek(d->fp, -4 - trailing, SEEK_CUR);
        } else {
            fseek(d->fp, -4 - trailing, SEEK_CUR);
            if (fread(buffer, 1, trailing, d->fp) != trailing) return -1;
        }
        uint32_t leading;
        if (read_len_field(d->fp, &leading) != 0) return -1;
        if (leading != trailing) return -1;
        fseek(d->fp, -4 - leading, SEEK_CUR);

        *actual_len = trailing;
    }

    update_bot_eot(drive);
    return 0;
}

void tape_controller_init(void) {
    memset(drives, 0, sizeof(drives));
    memset(&tape_ctrl, 0, sizeof(TapeControllerState));
    for (int i = 0; i < NUM_TAPE_DRIVES; i++) {
        drives[i].density = TAPE_DENSITY_1600_BPI;
        tape_ctrl.drives[i] = drives[i];
    }
    tape_ctrl.selected_drive = 0;
    tape_ctrl.status = TAPE_STAT_READY;
    printf("[TAPE] Tape controller initialized (%d drives)\n", NUM_TAPE_DRIVES);
}

int tape_mount(int drive, const char* path, bool write_protect) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];

    if (d->mounted) tape_unmount(drive);

    d->fp = fopen(path, write_protect ? "rb" : "r+b");
    if (!d->fp) {
        d->fp = fopen(path, "wb");
        if (!d->fp) return -1;
        fclose(d->fp);
        d->fp = fopen(path, "r+b");
        if (!d->fp) return -1;
    }

    strncpy(d->path, path, sizeof(d->path) - 1);
    d->write_protect = write_protect;
    d->position = 0;
    d->record_index = 0;
    d->status = TAPE_STAT_READY;
    d->mounted = true;
    d->at_bot = true;
    d->at_eot = false;
    d->last_was_filemark = false;

    fseek(d->fp, 0, SEEK_END);
    uint64_t size = ftell(d->fp);
    fseek(d->fp, 0, SEEK_SET);

    if (size == 0) {
        d->at_bot = true;
        d->at_eot = true;
    }

    printf("[TAPE] Drive %d: Mounted '%s' (%lu bytes, %s)\n", drive, path, size,
           write_protect ? "write-protected" : "read-write");
    return 0;
}

int tape_unmount(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];

    if (d->fp) {
        fclose(d->fp);
        d->fp = NULL;
    }
    d->mounted = false;
    d->status = 0;
    printf("[TAPE] Drive %d: Unmounted\n", drive);
    return 0;
}

bool tape_is_mounted(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return false;
    return drives[drive].mounted;
}

int tape_read_forward(int drive, void* buffer, uint32_t max_len, uint32_t* actual_len) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted) return -1;
    d->status |= TAPE_STAT_BUSY;
    int ret = read_record(drive, buffer, max_len, actual_len, true);
    d->status &= ~TAPE_STAT_BUSY;
    return ret;
}

int tape_read_backward(int drive, void* buffer, uint32_t max_len, uint32_t* actual_len) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted) return -1;
    d->status |= TAPE_STAT_BUSY;
    int ret = read_record(drive, buffer, max_len, actual_len, false);
    d->status &= ~TAPE_STAT_BUSY;
    return ret;
}

int tape_write(int drive, const void* buffer, uint32_t len) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted || d->write_protect) {
        d->status |= TAPE_STAT_WRITE_PROT | TAPE_STAT_ERROR;
        return -1;
    }
    d->status |= TAPE_STAT_BUSY;

    if (write_len_field(d->fp, len) != 0) { d->status |= TAPE_STAT_ERROR; d->status &= ~TAPE_STAT_BUSY; return -1; }
    if (fwrite(buffer, 1, len, d->fp) != len) { d->status |= TAPE_STAT_ERROR; d->status &= ~TAPE_STAT_BUSY; return -1; }
    if (write_len_field(d->fp, len) != 0) { d->status |= TAPE_STAT_ERROR; d->status &= ~TAPE_STAT_BUSY; return -1; }

    fflush(d->fp);
    d->position = ftell(d->fp);
    d->record_index++;
    d->last_was_filemark = false;
    update_bot_eot(drive);
    d->status &= ~TAPE_STAT_BUSY;
    return 0;
}

int tape_write_mark(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted || d->write_protect) {
        d->status |= TAPE_STAT_WRITE_PROT | TAPE_STAT_ERROR;
        return -1;
    }
    d->status |= TAPE_STAT_BUSY;

    if (write_len_field(d->fp, 0) != 0) { d->status |= TAPE_STAT_ERROR; d->status &= ~TAPE_STAT_BUSY; return -1; }
    if (write_len_field(d->fp, 0) != 0) { d->status |= TAPE_STAT_ERROR; d->status &= ~TAPE_STAT_BUSY; return -1; }

    fflush(d->fp);
    d->position = ftell(d->fp);
    d->record_index++;
    d->last_was_filemark = true;
    d->status |= TAPE_STAT_FILEMARK;
    update_bot_eot(drive);
    d->status &= ~TAPE_STAT_BUSY;
    return 0;
}

int tape_fsb(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted) return -1;
    d->status |= TAPE_STAT_BUSY;

    uint32_t leading;
    if (read_len_field(d->fp, &leading) != 0) { d->status &= ~TAPE_STAT_BUSY; return -1; }
    if (leading == 0xFFFFFFFF) { d->status |= TAPE_STAT_EOT; d->at_eot = true; d->status &= ~TAPE_STAT_BUSY; return -1; }
    if (leading == 0) {
        uint32_t trailing;
        read_len_field(d->fp, &trailing);
        d->status |= TAPE_STAT_FILEMARK;
        d->last_was_filemark = true;
    } else {
        fseek(d->fp, leading, SEEK_CUR);
        uint32_t trailing;
        read_len_field(d->fp, &trailing);
        d->last_was_filemark = false;
    }
    d->position = ftell(d->fp);
    d->record_index++;
    update_bot_eot(drive);
    d->status &= ~TAPE_STAT_BUSY;
    return 0;
}

int tape_bsb(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted) return -1;
    d->status |= TAPE_STAT_BUSY;

    long cur = ftell(d->fp);
    if (cur < 8) { d->status |= TAPE_STAT_BOT; d->at_bot = true; d->status &= ~TAPE_STAT_BUSY; return -1; }

    fseek(d->fp, -4, SEEK_CUR);
    uint32_t trailing;
    if (read_len_field(d->fp, &trailing) != 0) { d->status &= ~TAPE_STAT_BUSY; return -1; }
    if (trailing == 0xFFFFFFFF) { d->status |= TAPE_STAT_EOT; d->status &= ~TAPE_STAT_BUSY; return -1; }
    if (trailing == 0) {
        uint32_t leading;
        fseek(d->fp, -8, SEEK_CUR);
        read_len_field(d->fp, &leading);
        d->status |= TAPE_STAT_FILEMARK;
        d->last_was_filemark = true;
    } else {
        fseek(d->fp, -4 - trailing, SEEK_CUR);
        uint32_t leading;
        read_len_field(d->fp, &leading);
        fseek(d->fp, -4 - leading, SEEK_CUR);
        d->last_was_filemark = false;
    }
    d->position = ftell(d->fp);
    d->record_index--;
    update_bot_eot(drive);
    d->status &= ~TAPE_STAT_BUSY;
    return 0;
}

int tape_fsf(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted) return -1;
    d->status |= TAPE_STAT_BUSY;

    while (1) {
        uint32_t leading;
        if (read_len_field(d->fp, &leading) != 0) break;
        if (leading == 0xFFFFFFFF) { d->status |= TAPE_STAT_EOT; break; }
        if (leading == 0) {
            uint32_t trailing;
            read_len_field(d->fp, &trailing);
            d->status |= TAPE_STAT_FILEMARK;
            d->last_was_filemark = true;
            break;
        }
        fseek(d->fp, leading + 4, SEEK_CUR);
    }
    d->position = ftell(d->fp);
    update_bot_eot(drive);
    d->status &= ~TAPE_STAT_BUSY;
    return 0;
}

int tape_bsf(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted) return -1;
    d->status |= TAPE_STAT_BUSY;

    while (1) {
        long cur = ftell(d->fp);
        if (cur < 8) { d->status |= TAPE_STAT_BOT; break; }
        fseek(d->fp, -4, SEEK_CUR);
        uint32_t trailing;
        if (read_len_field(d->fp, &trailing) != 0) break;
        if (trailing == 0xFFFFFFFF) { d->status |= TAPE_STAT_EOT; break; }
        if (trailing == 0) {
            uint32_t leading;
            fseek(d->fp, -8, SEEK_CUR);
            read_len_field(d->fp, &leading);
            d->status |= TAPE_STAT_FILEMARK;
            d->last_was_filemark = true;
            break;
        }
        fseek(d->fp, -4 - trailing - 4, SEEK_CUR);
    }
    d->position = ftell(d->fp);
    update_bot_eot(drive);
    d->status &= ~TAPE_STAT_BUSY;
    return 0;
}

int tape_rewind(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted) return -1;
    fseek(d->fp, 0, SEEK_SET);
    d->position = 0;
    d->record_index = 0;
    d->at_bot = true;
    d->at_eot = false;
    d->status |= TAPE_STAT_READY | TAPE_STAT_BOT;
    d->status &= ~(TAPE_STAT_EOT | TAPE_STAT_FILEMARK | TAPE_STAT_ERROR);
    printf("[TAPE] Drive %d: Rewound to BOT\n", drive);
    return 0;
}

int tape_rewind_unload(int drive) {
    tape_rewind(drive);
    return tape_unmount(drive);
}

int tape_erase_gap(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    TapeDrive* d = &drives[drive];
    if (!d->mounted || d->write_protect) {
        d->status |= TAPE_STAT_WRITE_PROT | TAPE_STAT_ERROR;
        return -1;
    }
    /* Write an extended blank record (simplified) */
    const uint32_t gap_len = 256;
    uint8_t blank[256] = {0};
    return tape_write(drive, blank, gap_len);
}

uint32_t tape_get_status(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return 0;
    return drives[drive].status;
}

void tape_set_status(int drive, uint32_t status) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return;
    drives[drive].status |= status;
}

void tape_clear_status(int drive, uint32_t status) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return;
    drives[drive].status &= ~status;
}

void tape_print_status(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return;
    TapeDrive* d = &drives[drive];
    printf("[TAPE] Drive %d: mounted=%d ready=%d bot=%d eot=%d fm=%d wp=%d busy=%d err=%d pos=%lu rec=%u\n",
           drive, d->mounted,
           (d->status & TAPE_STAT_READY) != 0,
           (d->status & TAPE_STAT_BOT) != 0,
           (d->status & TAPE_STAT_EOT) != 0,
           (d->status & TAPE_STAT_FILEMARK) != 0,
           (d->status & TAPE_STAT_WRITE_PROT) != 0,
           (d->status & TAPE_STAT_BUSY) != 0,
           (d->status & TAPE_STAT_ERROR) != 0,
           d->position, d->record_index);
}
TapeControllerState* tape_controller_get_state(void) {
    return &tape_ctrl;
}

TapeDrive* tape_controller_get_drive(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return NULL;
    /* Keep in sync */
    tape_ctrl.drives[drive] = drives[drive];
    return &drives[drive];
}

int tape_controller_select_drive(int drive) {
    if (drive < 0 || drive >= NUM_TAPE_DRIVES) return -1;
    tape_ctrl.selected_drive = drive;
    return 0;
}
