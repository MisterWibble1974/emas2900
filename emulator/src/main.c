#include "include/vme.h"
#include "include/scu1.h"
#include "include/raw_tape.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>

/* How long a program may run before it is declared stuck.
 *
 * There was no limit at all: `while (!halted) cpu_step()` runs until the
 * processor stops, so a program that never reaches HALT never returns and
 * there is no way out but the terminal.  On this machine that is reachable --
 * a J is a relative jump, and a displacement that points backward is a loop,
 * and nothing else in the run loop can tell a long computation from a mistake.
 *
 * 100 million steps is not a tight budget.  The emulator counts `master_beats`
 * as it goes, and a 2900 instruction is tens of beats, so this is billions of
 * beats -- ample for boot code and for a compiler's test program, and short
 * enough to fail in seconds rather than hours.  It is a backstop against "never
 * terminates", not a model of how long anything should take. */
#define VME_STEP_LIMIT 100000000u

/* Forward declarations for peripheral init functions */
void cpm_init(system_t *sys);
void prt_init(system_t *sys, uint16_t port, uint16_t trunk, uint16_t stream);
void crd_init(system_t *sys, uint16_t port, uint16_t trunk, uint16_t stream);
void ptp_init(system_t *sys);
void smlcc_init(system_t *sys);
void nps_init(system_t *sys);

system_t *g_system = NULL;

static bool g_no_config = false;
static bool g_demo = false;
static const char *g_config_path = NULL;
static const char *g_assemble_path = NULL;
static const char *g_objfile_path = NULL;  /* --objfile: where OBJFLUSH appends the module */
static const char *g_run_path = NULL;
static uint64_t g_run_steps = 0;   /* 0 = to halt */
static uint32_t g_run_ring = 5;     /* user ring: 0 would make PRCL a DIAG */
static bool g_trace = false;        /* --trace: one debug line per step on stderr */
static bool g_run_psd93 = false;      /* --psd93: start from the image's PSD 9.3 state block */
static bool g_debug_ocp_module = false; /* --debug-ocp-module: force image-store module byte (bits 0-7) to 0x11, for exercising the P-series SAC GROPE loop bound */
static bool g_run_lnb_set = false;   /* --run-lnb <addr>: LNB for the --run image */
static uint32_t g_run_lnb = 0;
static uint32_t g_run_start = 0;    /* --run start PC, relative to the loaded image */
/* --host services (see host_call below). */
typedef struct { uint32_t entry; char kind; uint32_t a0, a1, a2, a3; } host_svc_t;
#define MAX_HOST_SVC 8
static host_svc_t g_host[MAX_HOST_SVC];
static int g_nhost = 0;
/* Set by parse_args for an unrecognised option or argument.  main consults it
 * so the exit status agrees with the complaint: printing "unrecognised option"
 * and returning 0 is the reading the message exists to prevent. */
static int g_arg_error = 0;

/* --init state is defined in main.c (non-static) so the ftx TUI can mirror
 * the command-line init path through the same helpers. */
bool g_init_device = false;
uint16_t g_init_port = 0;
uint16_t g_init_trunk = 0;
uint16_t g_init_stream = 0;
uint32_t g_init_pc = 0;

static void cpu_step_matrix(system_t *sys) {
    system_step(sys);
}

static void parse_args(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--no-config") == 0) {
            g_no_config = true;
            continue;
        } else if (strcmp(argv[i], "--demo") == 0) {
            g_demo = true;
            continue;
        } else if (strcmp(argv[i], "--config") == 0 && i + 1 < argc) {
            g_config_path = argv[++i];
            continue;
        } else if (strcmp(argv[i], "--assemble") == 0 && i + 1 < argc) {
            g_assemble_path = argv[++i];
            continue;
        } else if (strcmp(argv[i], "--trace") == 0) {
            g_trace = true;
            continue;
        } else if (strcmp(argv[i], "--psd93") == 0) {
            g_run_psd93 = true;
            continue;
        } else if (strcmp(argv[i], "--debug-ocp-module") == 0) {
            g_debug_ocp_module = true;
            continue;
        } else if (strcmp(argv[i], "--run-lnb") == 0 && i + 1 < argc) {
            g_run_lnb = (uint32_t)strtoul(argv[++i], NULL, 0);
            g_run_lnb_set = true;
            continue;
        } else if (strcmp(argv[i], "--run") == 0 && i + 1 < argc) {
            g_run_path = argv[++i];
            /* An optional step budget.  The architecture has NO halt
             * instruction -- HALT is an emulator extension (Order Code 1.4,
             * ILLEGAL function code), so a program that has to terminate cannot
             * say so, and a test has to stop it.  Sampling the state after a
             * fixed number of steps also asserts more than a halt would: it
             * checks the value partway through, not just at the end. */
            if (i + 1 < argc && argv[i + 1][0] >= '0' && argv[i + 1][0] <= '9')
                g_run_steps = strtoull(argv[++i], NULL, 10);
            /* Then the ring. Card code 0x18 is PRCL from a user ring and DIAG
             * at ring 0 (SFL.md 125), and the emulator resolves it with a
             * SUBOP_BY_RING table rather than an instruction type. A program
             * is user code, so the default is a user ring. */
            if (i + 1 < argc && argv[i + 1][0] >= '0' && argv[i + 1][0] <= '9')
                g_run_ring = (uint32_t)strtoul(argv[++i], NULL, 10);
            /* Then the start address, a byte offset into the loaded words (0x hex
             * or decimal). It is a third optional number, so it needs the ring. */
            if (i + 1 < argc && argv[i + 1][0] >= '0' && argv[i + 1][0] <= '9')
                g_run_start = (uint32_t)strtoul(argv[++i], NULL, 0);
            continue;
        } else if (strcmp(argv[i], "--host") == 0 && i + 1 < argc) {
            char kind = 0;
            unsigned long e = 0, a0 = 0, a1 = 0, a2 = 0, a3 = 0;
            int n = sscanf(argv[++i], "%c:%lx:%lx:%lx:%lx:%lx", &kind, &e, &a0, &a1, &a2, &a3);
            /* W needs two argument addresses, P one, O two, and nothing else. */
            int need = kind == 'W' ? 5 : kind == 'P' ? 3 : kind == 'O' ? 4 : -1;
            if (g_nhost >= MAX_HOST_SVC || need < 0 || n < need) {
                printf("[MAIN] bad --host spec '%s'\n", argv[i]);
                g_arg_error = 1;
            } else {
                g_host[g_nhost].kind = kind;
                g_host[g_nhost].entry = (uint32_t)e;
                g_host[g_nhost].a0 = (uint32_t)a0;
                g_host[g_nhost].a1 = (uint32_t)a1;
                g_host[g_nhost].a2 = (uint32_t)a2;
                g_host[g_nhost].a3 = (uint32_t)a3;
                g_nhost++;
            }
            continue;
        } else if (strcmp(argv[i], "--objfile") == 0 && i + 1 < argc) {
            g_objfile_path = argv[++i];
            continue;
        } else if (strcmp(argv[i], "--init") == 0 && i + 1 < argc) {
            g_init_device = true;
            /* --init <port>,<trunk>,<stream>,<pc>: host-side load of the first
             * record/sector of a configured device into real address 0, then jump
             * to <pc>. This is the ftx TUI's init command equivalent; for tape it
             * is intentionally a staged transfer + diagnostics, not a working IPL. */
            {
                char *spec = argv[++i];
                uint32_t vals[4];
                int n = 0;
                char *tok = spec;
                bool valid = true;
                while (tok && n < 4) {
                    char *comma = strchr(tok, ',');
                    if (comma) *comma = '\0';
                    char *end = NULL;
                    unsigned long long v = strtoull(tok, &end, 0);
                    if (end == tok || *end != '\0' || v > UINT32_MAX ||
                        (n < 3 && v > UINT16_MAX)) {
                        valid = false;
                        break;
                    }
                    vals[n++] = (uint32_t)v;
                    tok = comma ? comma + 1 : NULL;
                }
                if (!valid || n != 4 || tok != NULL) {
                    fprintf(stderr, "[MAIN] --init needs <port,trunk,stream,pc> with valid numeric fields\n");
                    g_arg_error = 1;
                } else {
                    g_init_port = (uint16_t)vals[0];
                    g_init_trunk = (uint16_t)vals[1];
                    g_init_stream = (uint16_t)vals[2];
                    g_init_pc = vals[3];
                }
            }
            continue;
        } else if (argv[i][0] == '-') {
            /* An unrecognised option used to be ignored silently, so a typo in
             * a test harness read as "the emulator ran and said nothing wrong".
             * Printing the complaint was not the fix, though: main still
             * returned 0, which is exactly the reading the complaint was meant
             * to prevent, so a harness keying on the exit status saw a clean
             * run either way.  The status is set now, and main returns it from
             * every path. */
            fprintf(stderr, "[MAIN] unrecognised option '%s'\n", argv[i]);
            g_arg_error = 1;
        } else {
            /* A bare positional argument had NO branch at all, so it was
             * discarded with no output whatsoever.  `make valgrind` runs
             * `valgrind --leak-check=full ./vme boot.img`, and boot.img was
             * being dropped on the floor: the valgrind target measured a run
             * with no disc image loaded at all. */
            fprintf(stderr, "[MAIN] unrecognised argument '%s' "
                            "(this emulator takes options only)\n", argv[i]);
            g_arg_error = 1;
        }
    }
}

static void set_ocp_port(system_t *sys, uint8_t port) {
    sys->cpu->ocp_port = port;
    sys->cpu->SSR = (sys->cpu->SSR & ~(0x3u << 26)) | ((uint32_t)port << 26);
}

static void load_system_config(system_t *sys) {
    const char *path = g_config_path ? g_config_path : "devices.conf";
    if (g_no_config) {
        printf("[CONFIG] Configuration loading disabled via --no-config\n");
        return;
    }
    int ret = grope_load_config(sys, path);
    if (ret == 0) {
        printf("[CONFIG] Failed to load '%s', using hardcoded defaults\n", path);
    } else {
        printf("[CONFIG] Loaded configuration from '%s'\n", path);
    }
}

/* Real word 8 is where the IPL hardware leaves the identity of the device the system was loaded from:
 * port << 8 | trunk << 4 | stream.  CHOPSUPE reports it ("P2/0 IPLed from 100") and takes its IPL SAC port from
 * it (IPL SAC PORT = word 8 >> 8).  The images are copied to real 0 whole, so set it afterwards: from the
 * controller named by boot_device (matched by type), else the first configured controller. */
static void ipl_set_device_word(system_t *sys) {
    const device_layout_t *dl = &sys->device_layout;
    const controller_info_t *pick = NULL;
    for (int i = 0; i < dl->num_controllers && i < MAX_CONTROLLERS; i++) {
        const controller_info_t *c = &dl->controllers[i];
        if (dl->boot_device[0] && strncmp(c->type, dl->boot_device, strlen(dl->boot_device)) == 0) { pick = c; break; }
        if (!pick) pick = c;
    }
    if (!pick) return;
    mem_write32_phys(sys, 8u, ((uint32_t)pick->port & 0xFu) << 8 | ((uint32_t)pick->trunk & 0xFu) << 4);
    /* [machine] auto_sload: the AUTO SLOAD parameters the loader reads at physical word 12. */
    if (sys->config.has_auto_sload) mem_write32_phys(sys, 12u, sys->config.auto_sload);
}

static void init_peripherals_from_config(system_t *sys) {
    static bool gpc_initialized = false;
    static bool dcu2_initialized = false;
    if (g_no_config) {
        gpc_init(sys, 2900);
        gpc_initialized = true;
        dcu2_init(sys);
        mtu_init(sys);
        prt_init(sys, 0, 3, 0);
        crd_init(sys, 0, 4, 0);
        ptp_init(sys);
        smlcc_init(sys);
        nps_init(sys);
        return;
    }

    for (int i = 0; i < sys->device_layout.num_controllers; i++) {
        controller_info_t *ct = &sys->device_layout.controllers[i];
        if (strcmp(ct->type, "gpc") == 0) {
            if (!gpc_initialized) {
                gpc_init(sys, ct->port ? ct->port : 2900);
                gpc_initialized = true;
            }
        } else if (strcmp(ct->type, "tape") == 0) {
            mtu_init(sys);
        } else if (strcmp(ct->type, "store") == 0) {
            /* Store controller - no special init needed */
        }
    }

    smlcc_init(sys);
    nps_init(sys);

    for (int i = 0; i < sys->device_layout.num_devices; i++) {
        device_info_t *dv = &sys->device_layout.devices[i];
        if (dv->drive_type_valid) {
            if (!dcu2_initialized) {
                dcu2_init_with_drive(sys, dv->drive_type);
                dcu2_initialized = true;
            } else if (sys->dcu2.drive_type != dv->drive_type) {
                printf("[DCU/2_ERR] Multiple drive types are not supported by one DCU/2 state\n");
                continue;
            }
            controller_info_t *own_ct = NULL;
            for (int c = 0; c < sys->device_layout.num_controllers; c++)
                if (sys->device_layout.controllers[c].port == dv->port && sys->device_layout.controllers[c].trunk == dv->trunk) own_ct = &sys->device_layout.controllers[c];
            if (dv->file[0] && own_ct && strcmp(own_ct->type, "dcu2") == 0) {
                /* A disc on a DCU2 port has its own image, found by (port, stream) in scu1.c. */
                dcu2_unit_attach(dv->port, (uint32_t)strtoul(dv->stream, NULL, 0), dv->drive_type, dv->file);
            } else if (dv->file[0]) {
                /* One DCU/2 unit: the command set has no unit field, so a second disc image cannot be addressed. */
                static bool disc_image_mounted = false;
                if (disc_image_mounted) {
                    printf("[DCU/2_ERR] only one disc unit is supported; '%s' is not mounted\n", dv->file);
                } else if (dcu2_load_image(sys, dv->file) == 0) {
                    disc_image_mounted = true;
                }
            }
        } else if (strcmp(dv->type, "tape1") == 0 || strcmp(dv->type, "tape") == 0) {
            /* A tape device is a drive: its stream number selects which of the RAW_TAPE_DRIVE_COUNT drives it
             * mounts on.  Each mount is reported, and a failure is said plainly rather than ignored. */
            if (dv->file[0]) {
                char *end = NULL;
                long drive = strtol(dv->stream, &end, 10);
                if (end == dv->stream || *end != '\0' || drive < 0 || drive >= RAW_TAPE_DRIVE_COUNT) {
                    printf("[MTU_ERR] tape stream '%s' is not a drive number (0-%d); not mounted\n",
                           dv->stream, RAW_TAPE_DRIVE_COUNT - 1);
                    continue;
                }
                int saved = mtu_get_drive();
                mtu_set_drive((int)drive);
                if (mtu_load_image_rw(sys, dv->file, dv->writable) == 0) {
                    printf("[MTU] Drive %ld mounted '%s' (%s)\n", drive, dv->file,
                           dv->writable ? "read-write" : "read-only");
                } else {
                    printf("[MTU_ERR] Drive %ld: cannot mount '%s' (a tape needs its record map '%s.manifest')\n",
                           drive, dv->file, dv->file);
                }
                mtu_set_drive(saved);
            }
        } else if (strcmp(dv->type, "terminal") == 0) {
            /* Terminal handled by GPC */
        } else if (strcmp(dv->type, "line_printer") == 0) {
            prt_init(sys, dv->port, dv->trunk, (uint16_t)atoi(dv->stream));
        } else if (strcmp(dv->type, "card_reader") == 0) {
            crd_init(sys, dv->port, dv->trunk, (uint16_t)atoi(dv->stream));
        } else if (strcmp(dv->type, "card_punch") == 0) {
            cpm_init(sys);
        }
    }
}

int boot_find_device(system_t *sys, uint16_t port, uint16_t trunk,
                     uint16_t stream) {
    if (!sys) return -1;
    for (int i = 0; i < sys->device_layout.num_devices; i++) {
        device_info_t *dv = &sys->device_layout.devices[i];
        char *end = NULL;
        unsigned long device_stream = strtoul(dv->stream, &end, 10);
        if (dv->port == port && dv->trunk == trunk && end != dv->stream &&
            *end == '\0' && device_stream == stream)
            return i;
    }
    return -1;
}

/* Transfer a configured device's initial payload into real address 0. Disc
 * payloads contain a PSD 9.3 initial-state block, which is applied after the
 * transfer. Tape staging reads exactly the first manifest record and stops:
 * the emulator does not yet model the SAC flag source or start the guest tape
 * channel, so it must not claim a completed tape IPL. */
int boot_init_device(system_t *sys, int dev_idx) {
    if (!sys || dev_idx < 0 || dev_idx >= sys->device_layout.num_devices) return -1;
    device_info_t *dv = &sys->device_layout.devices[dev_idx];
    bool tape = strcmp(dv->type, "tape") == 0 || strcmp(dv->type, "tape1") == 0;
    bool disc = dv->drive_type_valid || strcmp(dv->type, "disc") == 0 ||
                strcmp(dv->type, "disc_2812") == 0 || strcmp(dv->type, "disk1") == 0;
    if (!tape && !disc) {
        printf("[INIT] device at index %d is not a supported disc or tape device\n", dev_idx);
        return -1;
    }

    if (tape) {
        /* Tape IPL image: the configured raw file is transferred whole into real
         * address 0, as the disc path does. The response word CRESP0 (word 6)
         * is set to 0 so dboot22s takes its tape branch (stream 0), and CRESP1
         * (word 7) is left as the image supplies it (MT IPL PTS). This is a
         * host-side transfer, not guest-driven tape channel I/O. */
        if (!dv->file[0]) {
            printf("[INIT] tape device has no image file configured\n");
            return -1;
        }
        FILE *tf = fopen(dv->file, "rb");
        if (!tf) {
            printf("[INIT] cannot open tape image '%s'\n", dv->file);
            return -1;
        }
        size_t capacity = sys->legacy_ram_size;
        if (capacity == 0 || capacity > UINT32_MAX) capacity = LEGACY_RAM_SIZE;
        uint8_t *image = malloc(capacity);
        if (!image) {
            fclose(tf);
            printf("[INIT] unable to allocate tape image buffer\n");
            return -1;
        }
        size_t total = fread(image, 1, capacity, tf);
        bool read_err = ferror(tf) != 0;
        fclose(tf);
        if (read_err || total < 52u * 4u) {
            free(image);
            printf("[INIT] tape image is unreadable or too short for PSD 9.3 state (%u bytes)\n",
                   (unsigned)total);
            return -1;
        }
        for (size_t i = 0; i < total; i++) mem_write8_phys(sys, (uint32_t)i, image[i]);
        free(image);
        mem_write32_phys(sys, 6u * 4u, 0u);
        ipl_set_device_word(sys);
        cpu_bootstrap_psd_93(sys);
        sys->cpu->halted = false;
        printf("[INIT] tape image transferred to real 0 (%u bytes); CRESP0=0, CRESP1=%08X\n",
               (unsigned)total, mem_read32_phys(sys, 7u * 4u));
        return 0;
    }

    if (!sys->dcu2.image_fp) {
        printf("[INIT] no disc image mounted for device index %d\n", dev_idx);
        return -1;
    }
    FILE *f = sys->dcu2.image_fp;
    rewind(f);
    size_t capacity = sys->legacy_ram_size;
    if (capacity == 0 || capacity > UINT32_MAX) capacity = LEGACY_RAM_SIZE;
    uint8_t *image = malloc(capacity);
    if (!image) {
        printf("[INIT] unable to allocate disc image buffer\n");
        return -1;
    }
    size_t total = fread(image, 1, capacity, f);
    bool read_err = ferror(f) != 0;
    if (read_err || total < 52u * 4u) {
        free(image);
        printf("[INIT] disc image is unreadable or too short for PSD 9.3 state (%u bytes)\n",
               (unsigned)total);
        return -1;
    }
    for (size_t i = 0; i < total; i++) mem_write8_phys(sys, (uint32_t)i, image[i]);
    free(image);
    ipl_set_device_word(sys);
    cpu_bootstrap_psd_93(sys);
    sys->cpu->halted = false;
    printf("[INIT] disc image transferred to real 0 (%u bytes)\n", (unsigned)total);
    return 0;
}

/* Returns non-zero if the demo was stopped rather than completing. */

static int run_demonstrations(system_t *sys) {
    printf("--- Phase 3: GPC Console I/O & SMAC CCW Chain ---\n");
    uint32_t payload_addr = 0x00006000;
    uint8_t ebcdic_msg[] = {
        0xC9,0xC3,0xD3,0x40,0xF2,0xF9,0xF0,0xF0,0x40,
        0xE2,0xE3,0xC1,0xC7,0xC5,0x40,0xF3,0x25
    };
    for (size_t i = 0; i < sizeof(ebcdic_msg); i++)
        mem_write8_acr(sys, payload_addr + i, ebcdic_msg[i], cpu_get_acr(sys));
    uint32_t ccw_start = 0x00004000;
    ccw_descriptor_t descriptors[2] = {
        {.cmd=CCW_CMD_WRITE,.flags=CCW_FLAG_CHAIN,.length=sizeof(ebcdic_msg),.buffer_addr=payload_addr},
        {.cmd=CCW_CMD_STUB,.flags=CCW_FLAG_IRQ,.length=512,.buffer_addr=0x00000300}
    };
    for (size_t i = 0; i < sizeof(descriptors); i++)
        mem_write8_acr(sys, ccw_start + i, ((uint8_t*)&descriptors)[i], cpu_get_acr(sys));
    printf("--- Output Start ---\n");
    smac_execute_ccw_chain(sys, ccw_start);
    printf("--- Output End ---\n\n");

    printf("--- Phase 4: DCU/2 Disc & GROPE Discovery ---\n");
    grope_run_discovery_scan(sys);
    if (!g_no_config && sys->device_layout.num_devices > 0) {
        printf("[CONFIG] Device layout has %d controllers and %d devices\n",
               sys->device_layout.num_controllers, sys->device_layout.num_devices);
    }
    /* The test uses the mounted drive's own sector size and a sector inside its geometry, so it works for any disc
     * class (2812 pack drive, EMAS EDS/FDS). */
    uint32_t test_src = 0x00010000;
    uint32_t test_dst = 0x00020000;
    if (!sys->dcu2.image_fp) {
        printf("[DCU/2_TEST] skipped: no disc image is mounted\n\n");
    } else {
        const uint32_t size = sys->dcu2.sector_size;
        const uint32_t lba = sys->dcu2.total_sectors / 2;
        for (uint32_t i = 0; i < size; i++) mem_write8_acr(sys, test_src + i, 0xAA, cpu_get_acr(sys));
        dcu2_execute_command(sys, DCU_CMD_SEEK, lba, 0);
        for (int i = 0; i < 100; i++) { sys->master_beats++; dcu2_process_pending(sys); }
        dcu2_execute_command(sys, DCU_CMD_WRITE_SEC, lba, test_src);
        for (int i = 0; i < 100; i++) { sys->master_beats++; dcu2_process_pending(sys); }
        dcu2_execute_command(sys, DCU_CMD_READ_SEC, lba, test_dst);
        for (int i = 0; i < 100; i++) { sys->master_beats++; dcu2_process_pending(sys); }
        if (memcmp(&sys->main_store[test_src], &sys->main_store[test_dst], size) == 0)
            printf("[DCU/2_TEST] Data Integrity Verified! %u bytes match.\n", size);
        else
            printf("[DCU/2_TEST] Data Integrity Failure!\n");
    }
    printf("\n");

    printf("--- Phase 4b: Extended Peripherals ---\n");
    mtu_execute_cmd(sys, MTU_CMD_REWIND, 0, 0);
    mtu_execute_cmd(sys, MTU_CMD_READ_FORWARD, 0x00007000, 128);
    prt_print_line(sys, 0x00007000, 32);
    crd_read_card(sys, 0x00008000);
    ptp_read_tape(sys, 0x00008500, 64);
    smlcc_mmio_write(sys, SMLCC_REG_CONTROL, 0x0001);
    printf("[SMLCC] Cache hits: %u misses: %u\n",
           smlcc_mmio_read(sys, SMLCC_REG_CACHE_HITS),
           smlcc_mmio_read(sys, SMLCC_REG_CACHE_MISSES));
    nps_mmio_write(sys, NPS_REG_CONTROL, 0x0001);
    printf("[NPS] Packets sent: %u recv: %u\n",
           nps_mmio_read(sys, NPS_REG_PACKETS_SENT),
           nps_mmio_read(sys, NPS_REG_PACKETS_RECV));
    printf("\n");

    printf("--- Phase 5: Host-Side SFL and Synthetic Media Helpers ---\n");
    tools_sfl_assemble(sys, "L", 0, 0x0020, 0x00002000);
    tools_sfl_assemble(sys, "ADD", 0, 0x0005, 0x00002004);
    tools_sfl_assemble(sys, "HALT", 0, 0x0000, 0x00002008);
    printf("\n");

    printf("--- Phase 6: Event Scheduler ---\n");
    scheduler_schedule(sys, 2, 0, 0);
    scheduler_schedule(sys, 4, 1, 0x4000);
    scheduler_schedule(sys, 6, 2, 0x100);
    scheduler_schedule_timer(sys, 10); /* Timer tick at beat 10 → VECT_TIMER_IRQ */
    while (sys->master_beats < 20) {
        sys->master_beats++;
        scheduler_process(sys);
    }
    printf("\n");

    printf("--- Phase 7: Bus Sync ---\n");
    sys->bus.smac_dma_active = true;
    sys->bus.smac_bytes_left = 256;
    for (int i = 0; i < 10; i++) bus_sync_step(sys);
    bus_sync_run(sys, 100);
    printf("\n");

    printf("--- Phase 8: MMU TLB & Interrupt Arbitration ---\n");
    cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
    cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);
    for (int i = 0; i < 5; i++) {
        cpu_arbitrate_interrupts(sys);
        sys->master_beats++;
    }
    printf("\n");

    printf("--- Phase 9: Full 0x00-0xFF Opcode Matrix ---\n");
    cpu_build_opcode_matrix(sys);
    memset(sys->cpus, 0, sizeof sys->cpus); sys->cpu = &sys->cpus[0]; sys->cur_ocp = 0; sys->num_ocps = 1;
    sys->cpu->SP = 0x00003000;
    sys->cpu->PC = 0x00001000;
    mem_write8_acr(sys, 0x1000, 0x10, cpu_get_acr(sys)); mem_write8_acr(sys, 0x1001, 1, cpu_get_acr(sys)); mem_write8_acr(sys, 0x1002, 0x00, cpu_get_acr(sys)); mem_write8_acr(sys, 0x1003, 0x20, cpu_get_acr(sys));
    mem_write8_acr(sys, 0x1004, 0xE6, cpu_get_acr(sys)); mem_write8_acr(sys, 0x1005, 0, cpu_get_acr(sys)); mem_write8_acr(sys, 0x1006, 0x00, cpu_get_acr(sys)); mem_write8_acr(sys, 0x1007, 0x20, cpu_get_acr(sys));
    mem_write8_acr(sys, 0x1008, 0x72, cpu_get_acr(sys)); mem_write8_acr(sys, 0x1009, 2, cpu_get_acr(sys)); mem_write8_acr(sys, 0x100A, 0x00, cpu_get_acr(sys)); mem_write8_acr(sys, 0x100B, 0x10, cpu_get_acr(sys));
    {   /* HALT: an emulator extension, so the unassigned k"=1 operand form */
        uint32_t w = cpu_extension_word(OP_HALT, 0, 0);
        for (int b = 0; b < 4; b++)
            mem_write8_acr(sys, 0x100C + b, (w >> (24 - 8 * b)) & 0xFF, cpu_get_acr(sys));
    }
    /* Bounded, like main_loop: a demo that never halts used to be
     * indistinguishable from one that had, because every exit returned 0. */
    {
        uint32_t steps = 0;
        while (!sys->cpu->halted) {
            if (++steps > VME_STEP_LIMIT) {
                printf("[EMULATOR] step limit reached in the demo at "
                       "PC=0x%08X\n", sys->cpu->PC);
                return 1;
            }
            cpu_step_matrix(sys);
        }
    }
    printf("Execution Successful.\n");
    printf("  Beats: %lu\n", sys->master_beats);
    printf("  ACC:   %d\n", sys->cpu->ACC);
    printf("  PSR:   0x%08X\n", sys->cpu->PSR);
    printf("  B:     0x%08X\n", sys->cpu->B);
    printf("\n");

    perf_report(sys);
    printf("\n=====================================================\n");
    printf(" ICL 2900 Emulator - Demonstration Sequence Complete\n");
    printf("=====================================================\n");
    return 0;
}

void main_repl(system_t *sys) {
    if (!g_demo) return;
    printf("[REPL] Integrated ICL 2900 Emulator Ready\n");
    printf("=====================================================\n");
    printf(" ICL 2900 / Series 39 Emulator - Selected Host-Side Demonstrations\n");
    printf("=====================================================\n\n");
    run_demonstrations(sys);   /* void main_repl: it has no status to give */
}


/* Host services: an IMP80 program calls WRITE and PRINTSTRING, which the
 * compiler gives a stub (EXIT) at a label. --host makes the emulator perform the
 * action when PC reaches that stub, so the EXIT then returns to the caller.
 *   --host W:<entry>:<V addr>:<W addr>   WRITE(V,W): print V in field width W
 *   --host P:<entry>:<S addr>            PRINTSTRING(S): print the %STRING at S
 *   --host O:<entry>:<buf addr>:<len addr>  OBJFLUSH: append the record in the
 *                                        stub's buffer to --objfile
 * Addresses are hex. The argument addresses are the cells holding the values.
 *
 * LPUT and CPUTIME are not here: they are 2900 routines in
 * emas2_bootstrap/src/imp80/tests/run/imp8004_stubs.asm, so the machine builds
 * the records and keeps its own clock. The only part the host can do is write the
 * bytes out, which is what OBJFLUSH is for: the stub assembles one record in its
 * buffer, calls OBJFLUSH, and the host appends it. */

static FILE *g_objfile = NULL;
static int g_objfile_failed = 0;

static void obj_append(system_t *sys, const host_svc_t *h) {
    uint8_t acr = cpu_get_acr(sys);
    if (!g_objfile_path || g_objfile_failed) return;
    if (!g_objfile && !(g_objfile = fopen(g_objfile_path, "wb"))) {
        fprintf(stderr, "[HOST] cannot create %s\n", g_objfile_path);
        g_objfile_failed = 1;
        return;
    }
    uint32_t buf = mem_read32_acr(sys, h->a0, acr);
    uint32_t len = mem_read32_acr(sys, h->a1, acr);
    for (uint32_t k = 0; k < len; k++)
        fputc(mem_read8_acr(sys, buf + k, acr), g_objfile);
    fflush(g_objfile);
}

static void host_call(system_t *sys, const host_svc_t *h) {
    uint8_t acr = cpu_get_acr(sys);
    if (h->kind == 'O') {
        obj_append(sys, h);
        return;
    }
    if (h->kind == 'W') {
        int32_t v = (int32_t)mem_read32_acr(sys, h->a0, acr);
        int w = (int)mem_read32_acr(sys, h->a1, acr);
        printf("%*d", w, v);
    } else {
        /* %STRING descriptor: word 0 is length*256 + 0x1A, word 1 the buffer. */
        uint32_t len = mem_read32_acr(sys, h->a0, acr) >> 8;
        uint32_t buf = mem_read32_acr(sys, h->a0 + 4, acr);
        for (uint32_t k = 0; k < len; k++)
            putchar(mem_read8_acr(sys, buf + k, acr));
    }
    fflush(stdout);
}

/* Run at most `limit` steps, or until the processor halts.  Returns 0 if it
 * halted and 1 if the budget ran out, so the two are distinguishable. */
/* IPL file 2 injection (experiment): the real boot tape's second file is not
 * read by the bootstrap; the bootstrap only moves part 1 and part 2 of the
 * image.  If IPL_FILE2 names a file and IPL_FILE2_RA its real address, the
 * file is written into real store the first time the CPU enters virtual
 * addressing (PC >= 0x80000000), i.e. after the bootstrap's relocation. */
static void ipl_inject_file2(system_t *sys) {
    static int done = 0;
    if (done) return;
    const char *path = getenv("IPL_FILE2");
    const char *ra = getenv("IPL_FILE2_RA");
    if (!path || !ra) { done = 1; return; }
    if (sys->cpu->PC < 0x80000000u) return;
    done = 1;
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "[IPL] cannot open %s\n", path); return; }
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    unsigned char *buf = malloc((size_t)n);
    if (!buf || fread(buf, 1, (size_t)n, f) != (size_t)n) { fclose(f); free(buf); return; }
    fclose(f);
    uint32_t base = (uint32_t)strtoul(ra, NULL, 0);
    for (long i = 0; i < n; i++) mem_write8_phys(sys, base + (uint32_t)i, buf[i]);
    fprintf(stderr, "[IPL] injected %ld bytes of file 2 at real 0x%08X (PC=0x%08X)\n",
            n, base, sys->cpu->PC);
    free(buf);
}

int run_steps(system_t *sys, uint64_t limit) {
    uint64_t steps = 0;
    while (!sys->cpu->halted) {
        ipl_inject_file2(sys);
        if (++steps > limit) {
            printf("[EMULATOR] step limit of %llu reached at PC=0x%08X -- the "
                   "program is not terminating\n", (unsigned long long)limit, sys->cpu->PC);
            return 1;
        }
        {   /* VME_PC_SAMPLE=n: the PC, and which stack it is on, every n steps (where is a stuck machine?) */
            static unsigned long long every = 0u;
            static bool known;
            if (!known) { const char *e = getenv("VME_PC_SAMPLE"); every = e ? strtoull(e, NULL, 10) : 0u; known = true; }
            if (every && steps % every == 0u)
            {
                fprintf(stderr, "[PC] %llu PC=%08X LNB=%08X SF=%08X PSR=%08X\n", (unsigned long long)steps, sys->cpu->PC, sys->cpu->LNB, sys->cpu->SF, sys->cpu->PSR);
                if (getenv("VME_PC_BYTES")) {
                    fprintf(stderr, "[PC]   code:");
                    for (int k = -16; k < 16; k++) fprintf(stderr, " %02X", mem_read8_acr(sys, sys->cpu->PC + (uint32_t)k, 0u));
                    fprintf(stderr, "\n");
                }
            }
        }
        for (int i = 0; i < g_nhost; i++)
            if (sys->cpu->PC == g_host[i].entry) host_call(sys, &g_host[i]);
        {   /* VME_RING_PC=addr: on the first arrival at addr, print the last 256 PCs (with ACC and B) that led there */
            static uint32_t target; static bool known, done;
            static struct { uint32_t pc, acc, b, lnb; } ring[256];
            static unsigned rn; static unsigned ring_after;
            if (!known) { const char *e = getenv("VME_RING_PC"); target = e ? (uint32_t)strtoul(e, NULL, 16) : 0u; known = true; }
            if (ring_after) { ring_after--; fprintf(stderr, "[A] PC=%08X ACC=%08X B=%08X DR=%08X CC=%u\n", sys->cpu->PC, sys->cpu->ACC, sys->cpu->B, sys->cpu->DR, (unsigned)sys->cpu->cc); }
            if (target && !done) {
                ring[rn & 255u].pc = sys->cpu->PC; ring[rn & 255u].acc = sys->cpu->ACC; ring[rn & 255u].b = sys->cpu->B; ring[rn & 255u].lnb = sys->cpu->LNB; rn++;
                if (sys->cpu->PC == target) {
                    done = true; ring_after = 60;
                    if (getenv("VME_RING_MEM")) {
                        uint32_t base = (uint32_t)strtoul(getenv("VME_RING_MEM"), NULL, 16);
                        for (unsigned k = 0; k < 16u; k++)
                            fprintf(stderr, "[M] %08X: %08X\n", base + 4u * k, mem_read32_phys(sys, base + 4u * k));
                    }
                    for (unsigned k = rn > 256u ? rn - 256u : 0u; k < rn; k++)
                        fprintf(stderr, "[R] PC=%08X ACC=%08X B=%08X LNB=%08X\n", ring[k & 255u].pc, ring[k & 255u].acc, ring[k & 255u].b, ring[k & 255u].lnb);
                }
            }
        }
        {   /* VME_RANGE_PC=lo,hi: the first 40 arrivals at a PC in [lo,hi] (hex) */
            static uint32_t lo, hi; static bool known; static unsigned shown;
            if (!known) { known = true; const char *e = getenv("VME_RANGE_PC"); if (e) { char *q; lo = (uint32_t)strtoul(e, &q, 16); hi = *q == ',' ? (uint32_t)strtoul(q + 1, NULL, 16) : 0u; } }
            if (hi && shown < 40u && sys->cpu->PC >= lo && sys->cpu->PC <= hi) { shown++; fprintf(stderr, "[RG] %llu PC=%08X B=%08X ACC=%08X\n", (unsigned long long)steps, sys->cpu->PC, sys->cpu->B, sys->cpu->ACC); }
        }
        {   /* VME_COUNT_PC=addr[,addr]: print the step number of every arrival at each address (first 200) */
            static uint32_t tg[4]; static unsigned ntg, shown; static bool known;
            if (!known) {
                known = true;
                const char *e = getenv("VME_COUNT_PC");
                while (e && *e && ntg < 4u) { tg[ntg++] = (uint32_t)strtoul(e, (char **)&e, 16); if (*e == ',') e++; else break; }
            }
            for (unsigned k = 0; k < ntg; k++)
                if (((tg[k] > 0xFFFFFu) ? sys->cpu->PC == tg[k] : (tg[k] > 0xFFFFu) ? (sys->cpu->PC & 0xFFFFFu) == tg[k] : (sys->cpu->PC & 0xFFFFu) == tg[k]) && shown < 200u) { shown++; fprintf(stderr, "[C] %llu PC=%08X B=%08X ACC=%08X CTB=%08X XNB=%08X\n", (unsigned long long)steps, sys->cpu->PC, sys->cpu->B, sys->cpu->ACC, sys->cpu->CTB, sys->cpu->XNB); }
        }
        {   /* VME_TRACE_AT=n: a full trace of 40 steps from step n */
            static unsigned long long at = ~0ull;
            static bool known;
            if (!known) { const char *e = getenv("VME_TRACE_AT"); if (e) at = strtoull(e, NULL, 10); known = true; }
            if (steps >= at && steps < at + 40u)
                fprintf(stderr, "[T] PC=%08X ACC=%08X B=%08X DR=%08X DRH=%08X XNB=%08X SF=%08X LNB=%08X CC=%u insn=%08X\n",
                        sys->cpu->PC, sys->cpu->ACC, sys->cpu->B, sys->cpu->DR, sys->cpu->DR_HI, sys->cpu->XNB, sys->cpu->SF, sys->cpu->LNB,
                        (unsigned)sys->cpu->cc, sys->cpu->insn);
        }
        if (g_trace)
            fprintf(stderr, "[TRACE] %6llu PC=%08X ACC=%08X B=%08X DR=%08X SP=%08X LNB=%08X SF=%08X XNB=%08X DRH=%08X CC=%u\n",
                    (unsigned long long)steps, sys->cpu->PC, sys->cpu->ACC, sys->cpu->B, sys->cpu->DR,
                    sys->cpu->SP, sys->cpu->LNB, sys->cpu->SF, sys->cpu->XNB, sys->cpu->DR_HI, (unsigned)sys->cpu->cc);
        system_step(sys);
    }
    return 0;
}

int main_loop(system_t *sys) {
    return run_steps(sys, VME_STEP_LIMIT);
}

/* --run <file>: load a flat program of 32-bit words and run it.
 *
 * This allows tests and users to run hand-assembled words without preparing a
 * disk image. The end-to-end gate checks execution results in addition to the
 * decoder's word-level conformance check.
 *
 * The file is whitespace-separated 32-bit hexadecimal words, `#` to end of line.
 * Text rather than binary so a failing test can print the program it ran and the
 * state it got, which is the whole value of the thing.
 */
static int run_program_file(system_t *sys, const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { printf("[MAIN] cannot open %s\n", path); return 2; }
    /* Load at 0, not at the demo's 0x1000.  The executable format accepted
     * here uses addresses relative to a code base of 0, so loading it anywhere
     * else would make its L and ST references point at the wrong place.  The
     * demo hand-writes absolute addresses for its four instructions, which is
     * why it uses 0x1000. */
    const uint32_t load = 0x00000000;
    uint32_t off = 0, lineno = 0;   /* next byte address to load */
    char line[256];
    while (fgets(line, sizeof line, f)) {
        lineno++;
        char *p = line;
        char *hash = strchr(p, '#');
        if (hash) *hash = 0;
        while (*p) {
            while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
            if (!*p) break;
            char *end = NULL;
            char *tok = p;
            unsigned long w = strtoul(p, &end, 16);
            if (end == p) {
                printf("[MAIN] %s:%u: '%s' is not a hex word\n", path, lineno, p);
                fclose(f); return 2;
            }
            size_t digits = (size_t)(end - tok);
            p = end;
            /* A token's width is its digit count: 8 digits is a 4-byte item,
             * 4 digits a 2-byte one (a short-form instruction).  Items are
             * packed, so the loader places each at the next byte address. */
            if (digits == 8) {
                mem_write32_acr(sys, load + off, (uint32_t)w, cpu_get_acr(sys));
                off += 4;
            } else if (digits == 4) {
                mem_write8_acr(sys, load + off, (uint8_t)(w >> 8), cpu_get_acr(sys));
                mem_write8_acr(sys, load + off + 1, (uint8_t)w, cpu_get_acr(sys));
                off += 2;
            } else {
                printf("[MAIN] %s:%u: '%s' is not a 2- or 4-byte word\n", path, lineno, tok);
                fclose(f); return 2;
            }
        }
    }
    fclose(f);
    if (off == 0) { printf("[MAIN] %s contains no words\n", path); return 2; }
    if (g_run_start >= off) {
        printf("[MAIN] start 0x%08X is not inside the %u loaded bytes\n", g_run_start, off);
        return 2;
    }
    if (g_run_psd93) {
        /* PSD 9.3 post-transfer half: the image's own initial state (LNB, PSR,
         * PC, SSR, ...) is taken from real words 32-51, so a privileged image
         * starts privileged.  The ring, start address and LNB come from it. */
        ipl_set_device_word(sys);
        cpu_bootstrap_psd_93(sys);
        sys->cpu->halted = false;
    } else {
        cpu_set_pc(sys, load + g_run_start);
        /* --run is now an alternative to the IPL, not a step after it (see
         * main()), so the machine is still in its power-on state here.  Clear
         * `halted` anyway: a rejected command line, or a --demo path, must not
         * be able to leave it set for a program that has not started. */
        sys->cpu->halted = false;
        /* The compiled program addresses its labels LNB-relative, and its image
         * is loaded at 0, so with host services LNB must be 0 for the labels to
         * see the image (the argument cells and the string descriptors). */
        if (g_run_lnb_set) sys->cpu->LNB = g_run_lnb;
        else if (g_nhost > 0) sys->cpu->LNB = 0;
    }
    /* The interval timer is armed from power-on, for every run. Its vector
     * (physical 0x80) is empty in a bare image, so each tick would trap again
     * until the kernel stack ran out. Install a handler that only returns: an
     * IRET at 0x400, which the vector points to. The image is linked at 0x1000,
     * so 0x0-0xFFF is free for vectors. A program that runs from address 0 can
     * own those words, though, so the handler is written only where both slots
     * are still empty; otherwise the program keeps them and the timer is left
     * without a handler. */
    const uint32_t timer_isr = 0x00000400;
    if (mem_read32_phys(sys, VECT_HW_BASE + VECT_TIMER_IRQ) == 0 &&
        mem_read32_phys(sys, timer_isr) == 0) {
        mem_write32_phys(sys, VECT_HW_BASE + VECT_TIMER_IRQ, timer_isr);
        mem_write32_phys(sys, timer_isr, cpu_extension_word(OP_IRET, 0, 0));
    }
    if (!g_run_psd93) cpu_set_acr(sys, g_run_ring);
    printf("[MAIN] loaded %u bytes at 0x%08X, PC=0x%08X, ring %u%s\n",
           off, load, sys->cpu->PC, g_run_psd93 ? (unsigned)cpu_get_acr(sys) : g_run_ring,
           g_run_psd93 ? " (PSD 9.3 state)" : "");

    int status = g_run_steps ? run_steps(sys, g_run_steps) : main_loop(sys);
    /* A program that fell off the end of itself is not the same as one that
     * used its whole budget, and run_steps() cannot tell them apart: it returns
     * 1 whenever the loop exits on the step count, and a program with no halt --
     * which is every real program, since HALT is an emulator extension -- always
     * exits that way.  So the state is reported as well as the status, and the
     * end is detectable: PC is outside the words that were loaded.  Without this
     * a test cannot assert "the program completed" for anything, which is the
     * whole reason the budget exists.
     */
    int past_end = (sys->cpu->PC < load) || (sys->cpu->PC >= load + off);
    /* The state a test asserts on, in one greppable line each. */
    printf("[RUN] halted   %d\n", sys->cpu->halted ? 1 : 0);
    printf("[RUN] budget   %llu\n", (unsigned long long)g_run_steps);
    printf("[RUN] ring     %u\n", g_run_ring);
    printf("[RUN] status   %d\n", status);
    printf("[RUN] past_end %d\n", past_end);
    printf("[RUN] bytes    %u\n", off);
    printf("[RUN] beats    %lu\n", sys->master_beats);
    printf("[RUN] PC       0x%08X\n", sys->cpu->PC);
    {   /* VME_DUMP_MEM=file: the first 4 MB of real store at the end of the run (to read OPERLOG and the like) */
        const char *df = getenv("VME_DUMP_MEM");
        FILE *dfp = df ? fopen(df, "wb") : NULL;
        if (dfp) { for (uint32_t a = 0; a < 0x400000u; a++) fputc(mem_read8_phys(sys, a), dfp); fclose(dfp); }
    }
    printf("[RUN] ACC      0x%08X\n", sys->cpu->ACC);
    printf("[RUN] B        0x%08X\n", sys->cpu->B);
    printf("[RUN] DR       0x%08X\n", sys->cpu->DR);
    printf("[RUN] SP       0x%08X\n", sys->cpu->SP);
    printf("[RUN] SF       0x%08X\n", sys->cpu->SF);
    printf("[RUN] LNB      0x%08X\n", sys->cpu->LNB);
    /* TOS is program-visible rather than a hardware register (it is absent
     * from SFL.md 10.1's register table), and PRECALL leaves it at the new
     * frame base. Printed so a test can assert that without moving it into a
     * register first. */
    printf("[RUN] TOS      0x%08X\n", sys->cpu->TOS);
    printf("[RUN] PSR      0x%08X\n", sys->cpu->PSR);
    printf("[RUN] CC       %u\n", (unsigned)sys->cpu->cc);
    /* A window of memory, so a test can check what a program stored without it
     * having to move everything back into a register.  It is LNB-RELATIVE,
     * because that is how L-number operands address data: `K` at LNB+8 is
     * loaded as `L .L 8` -- k" = 2, the L-number bank. A window keyed on
     * absolute addresses reads whatever is at 0x1000-ish and reports zeros for
     * a program that worked. */
    printf("[RUN] lnb 0x%08X\n", sys->cpu->LNB);
    /* VME_RUN_MEM_OFFSET (bytes, decimal or 0x hex) moves the window, so a test
     * can read a cell the default window does not reach. Default 0. */
    uint32_t mem_off = 0;
    const char *mo = getenv("VME_RUN_MEM_OFFSET");
    if (mo && *mo) mem_off = (uint32_t)strtoul(mo, NULL, 0);
    printf("[RUN] mem");
    for (uint32_t i = 0; i < 16; i++)
        printf(" 0x%08X", mem_read32_acr(sys, sys->cpu->LNB + mem_off + 4 * i, cpu_get_acr(sys)));
    printf("\n");
    return status;
}

int main(int argc, char **argv) {
    int status = 0;                 /* 0 = ran to completion, 1 = stopped */
    setvbuf(stdout, NULL, _IONBF, 0);
    parse_args(argc, argv);
    printf("[EMULATOR 0,0,0] START\n");

    system_t *sys = calloc(1, sizeof(system_t));
    if (!sys) {
        fprintf(stderr, "Failed to allocate system state\n");
        return 1;
    }
    sys->num_smacs = 16;
    g_system = sys;

    cpu_init(sys);
    /* A P-series (SMAC/SAC) OCP is on port 2: CHOPSUPE reads (SSR>>26)&3 as its IPL OCP port and the supervisor numbers
     * its per-OCP segments from it.  [machine] ocp_port overrides (applied once the configuration is read). */
    set_ocp_port(sys, 2u);
    mem_init(sys);
    smac_init(sys);
    grope_init(sys);
    scheduler_init(sys);
    clock_init(sys);
    tools_init(sys);

    load_system_config(sys);
    if (sys->config.ocp_port) set_ocp_port(sys, (uint8_t)(sys->config.ocp_port - 1));
    /* The machine selector is the [machine] processor_type from the config, applied by
     * grope_load_config().  --debug-ocp-module used to force it to 0x41 (a 2976) here,
     * after the config had been read, so every debug run reported P4/1 to the bootstrap
     * whatever emas.conf said and took the OCPTYPE=4 paths (e.g. the *LSS_(X'4469')
     * interleaved-state probe).  It is a logging switch; it must not change the machine. */
    scu1_configure_devices(sys);
    mem_reinit(sys);
    init_peripherals_from_config(sys);
    if (g_assemble_path) {
        int rc = tools_assemble_file(sys, g_assemble_path);
        if (rc != 0) {
            fprintf(stderr, "[MAIN] assembly of %s failed\n", g_assemble_path);
            dcu2_shutdown(sys);
            mem_shutdown(sys);
            free(sys);
            return 1;
        }
        printf("[MAIN] Assembled %s into RAM at 0x1000\n", g_assemble_path);
        printf("[EMULATOR 0,0,0] FINISH\n");
        dcu2_shutdown(sys);
        mem_shutdown(sys);
        free(sys);
        return 0;
    }

/* Initialize the bus synchronization demo before guest execution. */
    sys->bus.smac_dma_active = true;
    sys->bus.smac_bytes_left = 256;
    bus_sync_run(sys, 100);

    /* Clear pending interrupts before starting CPU */
    sys->cpu->pending_interrupts = 0;

    /* GROPE discovery after memory is finalized */
    grope_discover(sys);

    /* A program supplied with --run replaces configured-device execution, so
     * it starts in the machine's power-on state. */
    if (g_run_path) {
        int rc = run_program_file(sys, g_run_path);
        gpc_net_shutdown(sys);
        scheduler_shutdown(sys);
        mem_shutdown(sys);
        dcu2_shutdown(sys);
        free(sys);
        return rc;
    }

    if (g_init_device) {
        int dev_idx = boot_find_device(sys, g_init_port, g_init_trunk, g_init_stream);
        int init_rc = -1;
        if (dev_idx < 0) {
            printf("[INIT] no device at port %u trunk %u stream %u\n",
                   g_init_port, g_init_trunk, g_init_stream);
        } else {
            init_rc = boot_init_device(sys, dev_idx);
            if (init_rc != 0)
                printf("[INIT] init device failed for port %u trunk %u stream %u\n",
                       g_init_port, g_init_trunk, g_init_stream);
        }
        if (init_rc != 0) {
            status = 2;
            sys->cpu->halted = true;
            sys->cpu->PC = 0;
        }
        printf("[CPU] Starting execution from 0x%08X\n", sys->cpu->PC);
    } else {
        sys->cpu->PC = 0;
        sys->cpu->halted = true;
        printf("[BOOT] Host IPL is unsupported; CPU halted\n");
        printf("[CPU] Starting execution from 0x%08X\n", sys->cpu->PC);
    }

    if (!g_demo) {
        /* main_loop, not a third copy of this loop.  There were three: this one,
         * the demo's, and main_loop's own -- and main_loop was declared in
         * src/include/vme.h and called from nowhere. */
        status = main_loop(sys);
        printf("CPU %s at beat %lu, PC=0x%08X\n",
               sys->cpu->halted ? "halted" : "STOPPED",
               sys->master_beats, sys->cpu->PC);
    } else {
        printf("CPU halted at beat %lu (demo mode: pre-demo execution skipped)\n", sys->master_beats);
    }

    /* Run demonstrations */
    if (g_demo) {
        main_repl(sys);
    }

    /* Process any pending async commands before shutdown */
    if (g_demo) {
        for (int i = 0; i < 200; i++) {
            sys->master_beats++;
            gpc_process_pending(sys);
            dcu2_process_pending(sys);
        }
    }

    /* Cleanup */
    gpc_net_shutdown(sys);
    scheduler_shutdown(sys);
    mem_shutdown(sys);
    dcu2_shutdown(sys);
    printf("[EMULATOR 0,0,0] FINISH\n");
    free(sys);

    /* Every path out of this function used to return 0, so "ran to completion"
     * and "hung until the step limit" and "trapped at instruction N" were
     * indistinguishable by exit status.  Anything running this -- `make run`,
     * a CI job, a shell loop -- needs them to differ.
     * A command line the emulator did not understand is also a difference: it
     * used to print "unrecognised option" and exit 0, which is the reading the
     * message exists to prevent. */
    if (g_arg_error) return 2;
    return status;
}
