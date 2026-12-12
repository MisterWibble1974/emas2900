#include "include/vme.h"
#include <limits.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint8_t cmd;
    uint32_t lba;
    uint32_t ram_addr;
    uint64_t target_beat;
    bool active;
} dcu2_pending_cmd_t;

static dcu2_pending_cmd_t pending_cmd;

/* Geometry from EMAS's PROPERTIES table (chop22bs.imp): tracks per cylinder, cylinders, pages per track.  Totals are
 * checked against EMAS's TOTPAGES by the tests.  EDS: 19/404/3, 19/808/3, 5/808/4 pages.  FDS: 10/816/9 and 40/830/9
 * per track pair, so heads = 5 and 20 pairs and 9 pages per pair. */
static const dcu2_drive_spec_t dcu2_drive_specs[] = {
    { DCU2_DRIVE_2812,  "ICL 2812", "disc_2812", DCU2_CYLINDERS, DCU2_HEADS, DCU2_SECTORS, DCU2_SECTOR_SIZE, true },
    { DCU2_DRIVE_EDS100, "EMAS EDS100 exchangeable disc", "EDS100", 404, 19, 3, 4096, true },
    { DCU2_DRIVE_EDS200, "EMAS EDS200 exchangeable disc", "EDS200", 808, 19, 3, 4096, true },
    { DCU2_DRIVE_EDS80,  "EMAS EDS80 exchangeable disc",  "EDS80",  808,  5, 4, 4096, true },
    { DCU2_DRIVE_FDS160, "EMAS FDS160 fixed disc",        "FDS160", 816,  5, 9, 4096, false },
    { DCU2_DRIVE_FDS640, "EMAS FDS640 fixed disc",        "FDS640", 830, 20, 9, 4096, false },
};

const dcu2_drive_spec_t *dcu2_get_drive_spec(dcu2_drive_type_t drive_type) {
    for (size_t i = 0; i < sizeof(dcu2_drive_specs) / sizeof(dcu2_drive_specs[0]); i++) {
        if (dcu2_drive_specs[i].type == drive_type) {
            return &dcu2_drive_specs[i];
        }
    }
    return NULL;
}

bool dcu2_drive_type_from_name(const char *name, dcu2_drive_type_t *drive_type) {
    if (!name || !drive_type) {
        return false;
    }
    if (strcmp(name, "disc") == 0) {
        *drive_type = DCU2_DRIVE_2812;
        return true;
    }
    for (size_t i = 0; i < sizeof(dcu2_drive_specs) / sizeof(dcu2_drive_specs[0]); i++) {
        if (strcmp(dcu2_drive_specs[i].config_name, name) == 0) {
            *drive_type = dcu2_drive_specs[i].type;
            return true;
        }
    }
    return false;
}

static uint64_t dcu2_spec_total_sectors(const dcu2_drive_spec_t *spec) {
    return (uint64_t)spec->cylinders * spec->heads_per_cyl * spec->sectors_per_track;
}

int dcu2_init_with_drive(system_t *sys, dcu2_drive_type_t drive_type) {
    const dcu2_drive_spec_t *spec = dcu2_get_drive_spec(drive_type);
    if (!sys) {
        return -1;
    }

    memset(&sys->dcu2, 0, sizeof(sys->dcu2));
    pending_cmd.active = false;
    if (!spec || dcu2_spec_total_sectors(spec) > UINT32_MAX) {
        sys->dcu2.status = DCU_SSR_ERR;
        printf("[DCU/2_ERR] Invalid drive type.\n");
        return -1;
    }

    sys->dcu2.status = DCU_SSR_READY;
    sys->dcu2.drive_type = spec->type;
    sys->dcu2.heads_per_cyl = spec->heads_per_cyl;
    sys->dcu2.sectors_per_track = spec->sectors_per_track;
    sys->dcu2.sector_size = spec->sector_size;
    sys->dcu2.total_cylinders = spec->cylinders;
    sys->dcu2.total_sectors = (uint32_t)dcu2_spec_total_sectors(spec);
    printf("[DCU/2] Initialized %s Disc Subsystem.\n", spec->name);
    return 0;
}

void dcu2_init(system_t *sys) {
    (void)dcu2_init_with_drive(sys, DCU2_DRIVE_2812);
}

void dcu2_shutdown(system_t *sys) {
    if (sys->dcu2.image_fp) {
        fclose(sys->dcu2.image_fp);
        sys->dcu2.image_fp = NULL;
    }
    pending_cmd.active = false;
}

int dcu2_load_image(system_t *sys, const char *path) {
    FILE *f;

    if (!sys || !path) {
        return -1;
    }
    f = fopen(path, "rb+");
    if (!f) {
        printf("[DCU/2_ERR] Cannot open disc image '%s'\n", path);
        return -1;
    }
    const dcu2_drive_spec_t *spec = dcu2_get_drive_spec(sys->dcu2.drive_type);
    if (sys->dcu2.image_fp && spec && !spec->removable) {
        /* A fixed drive's medium is the drive: a second image cannot be put in its place. */
        fclose(f);
        printf("[DCU/2_ERR] %s is a fixed drive; its medium cannot be exchanged for '%s'\n", spec->name, path);
        return -1;
    }
    if (sys->dcu2.image_fp) {
        fclose(sys->dcu2.image_fp);
    }
    sys->dcu2.image_fp = f;
    sys->dcu2.status &= ~DCU_SSR_ERR;
    sys->dcu2.status |= DCU_SSR_READY;
    rewind(f);
    printf("[DCU/2] Mounted disc image '%s'\n", path);
    return 0;
}

static bool dcu2_valid_lba(const dcu2_state_t *state, uint32_t lba) {
    return state->total_sectors != 0 && lba < state->total_sectors;
}

static bool dcu2_valid_chs(const dcu2_state_t *state, uint16_t cyl, uint8_t head, uint8_t sec) {
    return cyl < state->total_cylinders && head < state->heads_per_cyl &&
           sec < state->sectors_per_track;
}

static uint32_t dcu2_chs_to_lba(const dcu2_state_t *state, uint16_t cyl, uint8_t head, uint8_t sec) {
    return (uint32_t)(((uint64_t)cyl * state->heads_per_cyl + head) * state->sectors_per_track + sec);
}

/* A command failed.  The controller reports it the way it reports a completion -- status word and the disc interrupt --
 * so the guest is never left waiting for a sector that will not come. */
static void dcu2_command_error(system_t *sys, const char *message) {
    sys->dcu2.status |= DCU_SSR_ERR;
    sys->dcu2.status &= ~(DCU_SSR_BUSY | DCU_SSR_DMA_C | DCU_SSR_SEEK_C);
    sys->dcu2.status |= DCU_SSR_READY;
    pending_cmd.active = false;
    printf("[DCU/2_ERR] %s\n", message);
    cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);
}

/* A host-side address error that is not a command (dcu2_set_address): recorded, not signalled. */
static void dcu2_address_error(system_t *sys, const char *message) {
    sys->dcu2.status |= DCU_SSR_ERR;
    printf("[DCU/2_ERR] %s\n", message);
}

static bool dcu2_seek_sector(FILE *image, uint32_t lba, uint16_t sector_size) {
    uint64_t offset = (uint64_t)lba * sector_size;
    if (offset > LONG_MAX) {
        return false;
    }
    return fseek(image, (long)offset, SEEK_SET) == 0;
}

/* Move `length` bytes between the sector buffer and the guest's virtual buffer at `vaddr`.  A buffer may cross
 * page boundaries, and two adjacent virtual pages need not be adjacent in real store, so each page is translated
 * separately and the bytes within one page are moved together.  Returns false if any page is not addressable. */
static bool dcu2_dma(system_t *sys, uint32_t vaddr, uint8_t *data, size_t length, bool to_store) {
    const uint8_t acr = cpu_get_acr(sys);
    const mem_access_t acc = to_store ? MEM_ACCESS_WRITE : MEM_ACCESS_READ;
    size_t done = 0;
    while (done < length) {
        const uint32_t va = vaddr + (uint32_t)done;
        const uint32_t pa = mmu_translate_quiet(sys, va, acr, acc);
        if (pa == ~0u) return false;
        const size_t in_page = MEMORY_PAGE_SIZE - (va & (MEMORY_PAGE_SIZE - 1u));
        const size_t run = (length - done < in_page) ? length - done : in_page;
        for (size_t i = 0; i < run; i++) {
            if (to_store) mem_write8_phys(sys, pa + (uint32_t)i, data[done + i]);
            else          data[done + i] = mem_read8_phys(sys, pa + (uint32_t)i);
        }
        done += run;
    }
    return true;
}

static bool dcu2_transfer_sector(system_t *sys) {
    size_t length = sys->dcu2.sector_size;

    if (length == 0) {
        dcu2_command_error(sys, "Invalid sector size");
        return false;
    }
    uint8_t sector[length];
    if (!dcu2_seek_sector(sys->dcu2.image_fp, pending_cmd.lba, sys->dcu2.sector_size)) {
        dcu2_command_error(sys, "Disc image seek failed");
        return false;
    }

    if (pending_cmd.cmd == DCU_CMD_READ_SEC) {
        if (fread(sector, 1, length, sys->dcu2.image_fp) != length) {
            dcu2_command_error(sys, "Disc image read failed");
            return false;
        }
        if (!dcu2_dma(sys, pending_cmd.ram_addr, sector, length, true)) {
            dcu2_command_error(sys, "DMA target buffer not addressable");
            return false;
        }
    } else if (pending_cmd.cmd == DCU_CMD_WRITE_SEC) {
        if (!dcu2_dma(sys, pending_cmd.ram_addr, sector, length, false)) {
            dcu2_command_error(sys, "DMA source buffer not addressable");
            return false;
        }
        if (fwrite(sector, 1, length, sys->dcu2.image_fp) != length || fflush(sys->dcu2.image_fp) != 0) {
            dcu2_command_error(sys, "Disc image write failed");
            return false;
        }
    }
    return true;
}

static void dcu2_complete_command(system_t *sys) {
    uint8_t cmd = pending_cmd.cmd;
    uint32_t lba = pending_cmd.lba;

    pending_cmd.active = false;
    sys->dcu2.status &= ~DCU_SSR_BUSY;
    sys->dcu2.status &= ~(DCU_SSR_DMA_C | DCU_SSR_SEEK_C);
    if (cmd == DCU_CMD_SEEK) {
        sys->dcu2.current_lba = lba;
        sys->dcu2.status |= DCU_SSR_SEEK_C;
    } else if (cmd == DCU_CMD_RECAL) {
        sys->dcu2.current_lba = 0;
        sys->dcu2.status |= DCU_SSR_SEEK_C;
    } else {
        sys->dcu2.status |= DCU_SSR_DMA_C;
    }
    sys->dcu2.status |= DCU_SSR_READY;
    cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);
    printf("[DCU/2] Command complete at beat %lu (IRQ raised)\n", sys->master_beats);
}

static void dcu2_schedule_command(system_t *sys, uint64_t beats) {
    if (beats < 2) beats = 2;
    pending_cmd.target_beat = sys->master_beats + beats;
    pending_cmd.active = true;
}

static bool dcu2_is_ready(void) {
    return !pending_cmd.active;
}

int dcu2_execute_command(system_t *sys, uint8_t cmd, uint32_t lba, uint32_t ram_addr) {
    if (!sys || !dcu2_is_ready()) {
        printf("[DCU/2_ERR] Busy or pending command\n");
        return -1;
    }
    if (!sys->dcu2.image_fp) {
        dcu2_command_error(sys, "No disc media mounted");
        return -1;
    }
    if (cmd != DCU_CMD_SEEK && cmd != DCU_CMD_READ_SEC &&
        cmd != DCU_CMD_WRITE_SEC && cmd != DCU_CMD_RECAL) {
        dcu2_command_error(sys, "Unsupported command");
        return -1;
    }
    if ((cmd == DCU_CMD_SEEK || cmd == DCU_CMD_READ_SEC || cmd == DCU_CMD_WRITE_SEC) &&
        !dcu2_valid_lba(&sys->dcu2, lba)) {
        dcu2_command_error(sys, "Sector address outside drive geometry");
        return -1;
    }
    /* The buffer is a VIRTUAL address (EMAS runs above 0x80000000), so it cannot be bounded against physical store
     * here; each page is translated when the sector moves, and an unmapped one is reported then. */

    pending_cmd.cmd = cmd;
    pending_cmd.lba = cmd == DCU_CMD_RECAL ? 0 : lba;
    pending_cmd.ram_addr = ram_addr;
    sys->dcu2.status &= ~DCU_SSR_ERR;
    sys->dcu2.status |= DCU_SSR_BUSY;
    dcu2_schedule_command(sys, 10);
    return 0;
}

void dcu2_process_pending(system_t *sys) {
    if (!pending_cmd.active) {
        return;
    }
    if (sys->master_beats >= pending_cmd.target_beat) {
        if (!dcu2_transfer_sector(sys)) {
            pending_cmd.active = false;
            return;
        }
        dcu2_complete_command(sys);
    }
}

void dcu2_set_address(system_t *sys, uint16_t cyl, uint8_t head, uint8_t sec, uint8_t rec) {
    uint32_t lba;

    (void)rec;
    if (!sys) {
        return;
    }
    if (!dcu2_valid_chs(&sys->dcu2, cyl, head, sec)) {
        dcu2_address_error(sys, "CHS address outside drive geometry");
        return;
    }
    lba = dcu2_chs_to_lba(&sys->dcu2, cyl, head, sec);
    sys->dcu2.dar = lba;
    sys->dcu2.current_lba = lba;
    sys->dcu2.status &= ~DCU_SSR_ERR;
}

/* Read `n` bytes starting `offset` bytes into sector `lba` of the mounted disc (for the stream model's transfers).
 * Returns the number of bytes read, or -1 if no media is mounted or the sector is outside the drive. */
int dcu2_read_bytes(system_t *sys, uint32_t lba, uint32_t offset, uint8_t *buf, uint32_t n) {
    if (!sys || !sys->dcu2.image_fp || !buf) return -1;
    if (!dcu2_valid_lba(&sys->dcu2, lba)) return -1;
    if (offset + n > sys->dcu2.sector_size) return -1;
    uint64_t at = (uint64_t)lba * sys->dcu2.sector_size + offset;
    if (at > LONG_MAX || fseek(sys->dcu2.image_fp, (long)at, SEEK_SET) != 0) return -1;
    size_t got = fread(buf, 1, n, sys->dcu2.image_fp);
    return got == n ? (int)n : -1;
}

/* Write `n` bytes at `offset` into sector `lba` of the mounted disc.  Returns the number of bytes written, or -1. */
int dcu2_write_bytes(system_t *sys, uint32_t lba, uint32_t offset, const uint8_t *buf, uint32_t n) {
    if (!sys || !sys->dcu2.image_fp || !buf) return -1;
    if (!dcu2_valid_lba(&sys->dcu2, lba)) return -1;
    if (offset + n > sys->dcu2.sector_size) return -1;
    uint64_t at = (uint64_t)lba * sys->dcu2.sector_size + offset;
    if (at > LONG_MAX || fseek(sys->dcu2.image_fp, (long)at, SEEK_SET) != 0) return -1;
    if (fwrite(buf, 1, n, sys->dcu2.image_fp) != n || fflush(sys->dcu2.image_fp) != 0) return -1;
    return (int)n;
}

/* ---- Further disc units (S series) ---------------------------------------------------------------------------------
 * sys->dcu2 models ONE drive, which the boot disc uses and which every disc command reaches whatever its port and stream.
 * A second disc that has its own image in the config is a unit here, found by (SCU port, stream); a (port, stream) with no
 * unit falls back to the one drive, so existing configurations behave as before. */
#define DCU2_MAX_UNITS 8
typedef struct { bool used; uint32_t port, strm; dcu2_drive_type_t type; FILE *fp; } dcu2_unit_t;
static dcu2_unit_t g_units[DCU2_MAX_UNITS];

static dcu2_unit_t *dcu2_unit_find(uint32_t port, uint32_t strm) {
    for (int i = 0; i < DCU2_MAX_UNITS; i++)
        if (g_units[i].used && g_units[i].port == port && g_units[i].strm == strm) return &g_units[i];
    return NULL;
}

int dcu2_unit_attach(uint32_t port, uint32_t strm, dcu2_drive_type_t type, const char *path) {
    const dcu2_drive_spec_t *spec = dcu2_get_drive_spec(type);
    if (!spec || !path || dcu2_unit_find(port, strm)) return -1;
    for (int i = 0; i < DCU2_MAX_UNITS; i++) {
        if (g_units[i].used) continue;
        FILE *f = fopen(path, "rb+");
        if (!f) { printf("[DCU/2_ERR] Cannot open disc image '%s'\n", path); return -1; }
        g_units[i].used = true; g_units[i].port = port; g_units[i].strm = strm; g_units[i].type = type; g_units[i].fp = f;
        printf("[DCU/2] Unit port %u stream %u: %s, image '%s'\n", port, strm, spec->name, path);
        return 0;
    }
    printf("[DCU/2_ERR] no free disc unit for '%s'\n", path);
    return -1;
}

/* Run fn with sys->dcu2 pointing at the unit's drive: dcu2_read_bytes/dcu2_write_bytes work on sys->dcu2 only.  Returns the
 * unit's (fp, type) swapped in, or false if (port, strm) has no unit of its own (the one drive is used). */
bool dcu2_unit_select(system_t *sys, uint32_t port, uint32_t strm, FILE **save_fp, dcu2_drive_type_t *save_type) {
    dcu2_unit_t *u = dcu2_unit_find(port, strm);
    if (!u) return false;
    *save_fp = sys->dcu2.image_fp; *save_type = sys->dcu2.drive_type;
    sys->dcu2.image_fp = u->fp; sys->dcu2.drive_type = u->type;
    return true;
}
