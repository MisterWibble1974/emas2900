#include "fep.h"
#include "include/vme.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t g_grope_registered_count = 0;

static char *trim(char *s) {
    while (*s == ' ' || *s == '\t' || *s == '\r') s++;
    char *end = s + strlen(s) - 1;
    while (end > s && (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n')) end--;
    end[1] = '\0';
    return s;
}

static char *parse_line(char *line, char *key, char *val) {
    char *eq = strchr(line, '=');
    if (!eq) return NULL;
    *eq = '\0';
    strncpy(key, trim(line), 255);
    key[255] = '\0';
    strncpy(val, trim(eq + 1), 255);
    val[255] = '\0';
    return key;
}

static int parse_int(const char *s, int *out) {
    char *end;
    long v = strtol(s, &end, 10);
    if (*end != '\0') return -1;
    *out = (int)v;
    return 0;
}

static int parse_uint16(const char *s, uint16_t *out) {
    char *end;
    unsigned long v = strtoul(s, &end, 10);
    if (*end != '\0') return -1;
    *out = (uint16_t)v;
    return 0;
}

static bool grope_is_disc_type(const char *type) {
    dcu2_drive_type_t drive_type;
    return strcmp(type, "disk1") == 0 || dcu2_drive_type_from_name(type, &drive_type);
}

/* --- [machine] section: image store line 16, named as sheet 27 names it -------
 *
 * Line 16 is a MACHINE SELECTOR, not a description.  dboot22s.asm:200-241 branches on
 * it twice within a few instructions of IPL -- bits 16-23 for "SCU based system?" and
 * bits 4-7 for "P4?" -- and sheet 28's note 3 marks eleven of the 0x60 registers
 * "for use by SCU based systems", which is the same choice from the other side.
 *
 * So the values are the sheet's NAMES rather than raw hex, and an unrecognised one is
 * reported and ignored rather than silently written as zero -- zero is a real value in
 * these fields and would be a claim, not a default.
 *
 * Sheet 27, bits 24-31 "Processor Type":  10 2950, 20 2960, 21 2956, 30 2970,
 * 40 2980, 41 2976, 43 2982, and the three series aliases 28 (S2+), 31 (S3S),
 * 32 (S3M).  Only the model numbers are accepted by name; the aliases have no model
 * name to be spelled. */
static bool ocp_processor_type_code(const char *val, unsigned *out)
{
    static const struct { const char *name; unsigned code; } t[] = {
        { "2950", 0x10 }, { "2956", 0x21 }, { "2960", 0x20 }, { "2970", 0x30 },
        { "2976", 0x41 }, { "2980", 0x40 }, { "2982", 0x43 },
    };
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++) {
        if (strcmp(val, t[i].name) == 0) { *out = t[i].code; return true; }
    }
    return false;
}

/* Sheet 27, bits 8-15 "Infrastructure Type": 00 SMAC/SAC, 01 SCU1, 02 SCU2. */
static bool ocp_infrastructure_code(const char *val, unsigned *out)
{
    if (strcmp(val, "SMAC/SAC") == 0 || strcmp(val, "smac/sac") == 0) {
        *out = 0x00; return true;
    }
    if (strcmp(val, "SCU1") == 0 || strcmp(val, "scu1") == 0) { *out = 0x01; return true; }
    if (strcmp(val, "SCU2") == 0 || strcmp(val, "scu2") == 0) { *out = 0x02; return true; }
    return false;
}

bool grope_load_config(system_t *sys, const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) {
        printf("[GROPE/CONFIG] Cannot open config file '%s'\n", path);
        return false;
    }

    memset(&sys->device_layout, 0, sizeof(device_layout_t));
    strncpy(sys->device_layout.path, path, VME_DEVICE_CONFIG_PATH_MAX - 1);
    sys->device_layout.loaded = true;
    sys->legacy_ram_size = LEGACY_RAM_SIZE;
    sys->max_memory_size = SYSTEM_RAM_SIZE;

    char line[512];
    char section[64] = "";
    int controller_count = 0;
    int device_count = 0;
    bool in_controller = false;
    bool in_device = false;
    bool in_memory = false;
    bool in_machine = false;
    uint16_t cur_port = 0;
    uint16_t cur_trunk = 0;

    while (fgets(line, sizeof(line), f)) {
        char *trimmed = trim(line);
        if (trimmed[0] == '\0' || trimmed[0] == '#') continue;

        if (trimmed[0] == '[') {
            char *close = strchr(trimmed, ']');
            if (close) {
                *close = '\0';
                strncpy(section, trimmed + 1, sizeof(section) - 1);
            }
            /* EVERY branch must clear every flag.  `in_machine` was only cleared in
             * two of them, and the key dispatch below tests it BEFORE in_device --
             * so a [machine] section anywhere earlier in the file left it set for the
             * rest of the parse and every subsequent [device] key was silently
             * swallowed.  Measured: "Parsed 5 controllers and 0 devices" from a
             * devices.conf that has 5 and 12. */
            if (strcmp(section, "controller") == 0) {
                in_controller = true;
                in_device = false;
                in_memory = false;
                in_machine = false;
                controller_count++;
            } else if (strcmp(section, "device") == 0) {
                in_controller = false;
                in_device = true;
                in_memory = false;
                in_machine = false;
                device_count++;
            } else if (strcmp(section, "memory") == 0) {
                in_controller = false;
                in_device = false;
                in_memory = true;
                in_machine = false;
            } else if (strcmp(section, "machine") == 0) {
                in_controller = false;
                in_device = false;
                in_memory = false;
                in_machine = true;
            } else {
                in_controller = false;
                in_device = false;
                in_memory = false;
            }
            continue;
        }

        char key[256], val[256];
        if (!parse_line(trimmed, key, val)) continue;

        if (in_controller) {
            int idx = controller_count - 1;
            if (idx >= MAX_CONTROLLERS) {
                printf("[GROPE/CONFIG] Too many controllers, skipping\n");
                continue;
            }
            controller_info_t *ct = &sys->device_layout.controllers[idx];
            if (strcmp(key, "port") == 0) {
                parse_uint16(val, &ct->port);
                cur_port = ct->port;
            } else if (strcmp(key, "trunk") == 0) {
                parse_uint16(val, &ct->trunk);
                cur_trunk = ct->trunk;
            } else if (strcmp(key, "type") == 0) {
                snprintf(ct->type, sizeof(ct->type), "%.*s", (int)sizeof(ct->type) - 1, val);
            } else if (strcmp(key, "num_drives") == 0) {
                parse_int(val, &ct->num_drives);
            } else if (strcmp(key, "boot_device") == 0) {
                snprintf(sys->device_layout.boot_device, sizeof(sys->device_layout.boot_device), "%.*s", (int)sizeof(sys->device_layout.boot_device) - 1, val);
            }
        } else if (in_memory) {
            char *end;
            if (strcmp(key, "legacy_ram") == 0) {
                sys->legacy_ram_size = (size_t)strtoul(val, &end, 10);
            } else if (strcmp(key, "max_memory") == 0) {
                sys->max_memory_size = (size_t)strtoul(val, &end, 10);
            }
        } else if (in_machine) {
            /* The [machine] section sets image store block 0 line 16, which is the
             * MACHINE SELECTOR rather than a description.  Sheet 27's field names are
             * used rather than raw hex so the file reads the way the sheet does. */
            if (strcmp(key, "ocps") == 0) {
                unsigned n = (unsigned)strtoul(val, NULL, 10);
                sys->ocps_configured = (n >= 1u && n <= MAX_OCPS) ? n : 1u;
            } else if (strcmp(key, "processor_type") == 0) {
                unsigned t;
                if (ocp_processor_type_code(val, &t))
                    sys->ocp_characteristics =
                        (sys->ocp_characteristics & ~(0xFFu << IMGLINE_PROCESSOR_SHIFT))
                        | (t << IMGLINE_PROCESSOR_SHIFT);
                else
                    printf("[GROPE/CONFIG] unknown processor_type '%s' -- sheet 27 "
                           "lists 2950, 2956, 2960, 2970, 2976, 2980, 2982\n", val);
            } else if (strcmp(key, "infrastructure") == 0) {
                unsigned t;
                if (ocp_infrastructure_code(val, &t))
                    sys->ocp_characteristics =
                        (sys->ocp_characteristics & ~(0xFFu << IMGLINE_INFRA_SHIFT))
                        | (t << IMGLINE_INFRA_SHIFT);
                else
                    printf("[GROPE/CONFIG] unknown infrastructure '%s' -- sheet 27 "
                           "lists 'SMAC/SAC', 'SCU1', 'SCU2'\n", val);
            } else if (strcmp(key, "num_smacs") == 0) {
                char *e2;
                unsigned v = (unsigned)strtoul(val, &e2, 10);
                if (v >= 1 && v <= 16) {
                    sys->num_smacs = v;
                    size_t requested = (size_t)v * 2 * 1024 * 1024;
                    if (requested > LEGACY_RAM_SIZE) requested = LEGACY_RAM_SIZE;
                    sys->legacy_ram_size = requested;
                } else {
                    printf("[GROPE/CONFIG] num_smacs must be 1-16, got %u\n", v);
                }
            } else if (strcmp(key, "mod_level") == 0) {
                char *e2;
                unsigned long v = strtoul(val, &e2, 10);
                sys->ocp_characteristics =
                    (sys->ocp_characteristics & ~(0xFFu << IMGLINE_AML_SHIFT))
                    | ((uint32_t)(v & 0xFFu) << IMGLINE_AML_SHIFT);
            } else if (strcmp(key, "module") == 0) {
                char *e2;
                unsigned long v = strtoul(val, &e2, 10);
                sys->ocp_characteristics =
                    (sys->ocp_characteristics & ~(0xFFu << IMGLINE_MODULE_SHIFT))
                    | ((uint32_t)(v & 0xFFu) << IMGLINE_MODULE_SHIFT);
            } else if (strcmp(key, "switches") == 0) {
                /* Hand switches read at OCP 0x6006.  The bootstrap (stboot1s GO) decodes
                 * bits 0-7 as DCU port, 8-15 as stream and 24-26 as mechanism; zero means
                 * "same media as SEM/APF".  Base 0 accepts 0x... hex or decimal. */
                char *e2;
                unsigned long v = strtoul(val, &e2, 0);
                sys->ocp.reg[0x06] = (uint32_t)v;
            } else if (strcmp(key, "clock") == 0) {
                snprintf(sys->config.clock, sizeof sys->config.clock, "%.*s", (int)sizeof sys->config.clock - 1, val);
            } else if (strcmp(key, "ocp_port") == 0) {
                sys->config.ocp_port = (int)(strtoul(val, NULL, 0) & 3u) + 1;
            } else if (strcmp(key, "auto_sload") == 0) {
                sys->config.has_auto_sload = true;
                sys->config.auto_sload = (uint32_t)strtoul(val, NULL, 0);
            }
        } else if (in_device) {
            int idx = device_count - 1;
            if (idx >= MAX_DEVICES) {
                printf("[GROPE/CONFIG] Too many devices, skipping\n");
                continue;
            }
            device_info_t *dv = &sys->device_layout.devices[idx];
            if (dv->type[0] == '\0' && dv->file[0] == '\0') dv->writable = false;
            dv->port = cur_port;
            dv->trunk = cur_trunk;
            if (strcmp(key, "stream") == 0) {
                snprintf(dv->stream, sizeof(dv->stream), "%.*s", (int)sizeof(dv->stream) - 1, val);
            } else if (strcmp(key, "type") == 0) {
                snprintf(dv->type, sizeof(dv->type), "%.*s", (int)sizeof(dv->type) - 1, val);
                dcu2_drive_type_t named;
                if (strcmp(dv->type, "disk1") == 0 || strncmp(dv->type, "disc", 4) == 0 ||
                    dcu2_drive_type_from_name(dv->type, &named)) {
                    if (strcmp(dv->type, "disk1") == 0) {
                        dv->drive_type = DCU2_DRIVE_2812;
                        dv->drive_type_valid = true;
                    } else {
                        dv->drive_type_valid = dcu2_drive_type_from_name(dv->type, &dv->drive_type);
                        if (!dv->drive_type_valid) {
                            printf("[GROPE/CONFIG] Unknown disc drive type '%s' for '%s'\n", dv->type, path);
                        }
                    }
                }
            } else if (strcmp(key, "input") == 0) {
                snprintf(sys->config.oper_input, sizeof sys->config.oper_input, "%.*s",
                         (int)sizeof sys->config.oper_input - 1, val);
            } else if (strcmp(key, "input_after") == 0) {
                sys->config.oper_after = strtoull(val, NULL, 0);
            } else if (strcmp(key, "listen") == 0) {
                fep_listen_on((int)strtol(val, NULL, 10));
            } else if (strcmp(key, "file") == 0) {
                snprintf(dv->file, sizeof(dv->file), "%.*s", (int)sizeof(dv->file) - 1, val);
            } else if (strcmp(key, "write") == 0) {
                /* Tapes are read-only unless the device says otherwise; the IPL media must not change. */
                dv->writable = strcmp(val, "yes") == 0 || strcmp(val, "1") == 0 || strcmp(val, "true") == 0;
            }
        }
    }
    fclose(f);

    /* Count entries with non-empty type */
    controller_count = 0;
    for (int i = 0; i < MAX_CONTROLLERS; i++) {
        if (strlen(sys->device_layout.controllers[i].type) > 0) controller_count++;
    }
    device_count = 0;
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (strlen(sys->device_layout.devices[i].type) > 0) device_count++;
    }

    /* Compact controllers */
    if (controller_count > 0) {
        int dst = 0;
        for (int i = 0; i < MAX_CONTROLLERS; i++) {
            if (strlen(sys->device_layout.controllers[i].type) > 0) {
                if (dst != i) {
                    memcpy(&sys->device_layout.controllers[dst], &sys->device_layout.controllers[i], sizeof(controller_info_t));
                    memset(&sys->device_layout.controllers[i], 0, sizeof(controller_info_t));
                }
                dst++;
            }
        }
    }

    /* Compact devices */
    if (device_count > 0) {
        int dst = 0;
        for (int i = 0; i < MAX_DEVICES; i++) {
            if (strlen(sys->device_layout.devices[i].type) > 0) {
                if (dst != i) {
                    memcpy(&sys->device_layout.devices[dst], &sys->device_layout.devices[i], sizeof(device_info_t));
                    memset(&sys->device_layout.devices[i], 0, sizeof(device_info_t));
                }
                dst++;
            }
        }
    }

    sys->device_layout.controller_count = controller_count;
    sys->device_layout.num_controllers = controller_count;
    sys->device_layout.num_devices = device_count;

    printf("[GROPE/CONFIG] Parsed %d controllers and %d devices from '%s'\n",
           controller_count, device_count, path);

    for (int i = 0; i < controller_count; i++) {
        controller_info_t *ct = &sys->device_layout.controllers[i];
        printf("  Controller %d: port=%u trunk=%u type=%s num_drives=%d\n",
               i, ct->port, ct->trunk, ct->type, ct->num_drives);
    }
    for (int i = 0; i < device_count; i++) {
        device_info_t *dv = &sys->device_layout.devices[i];
        printf("  Device %d: stream=%s type=%s file=%s\n",
               i, dv->stream, dv->type, dv->file[0] ? dv->file : "(none)");
    }

    return true;
}

void grope_init(system_t *sys) {
    (void)sys;
    g_grope_registered_count = 0;
    memset(&sys->device_layout, 0, sizeof(device_layout_t));
    sys->device_layout.loaded = false;
    printf("[GROPE] Discovery engine initialized\n");
}

void grope_register_device(system_t *sys, grope_descriptor_t desc) {
    if (g_grope_registered_count >= MAX_GROPE_DEVICES) {
        printf("[GROPE_ERR] Max descriptors reached\n");
        return;
    }
    uint32_t target_addr = GROPE_MAP_BASE + (g_grope_registered_count * GROPE_DESC_SIZE);
    uint8_t *src = (uint8_t *)&desc;
    for (size_t i = 0; i < sizeof(grope_descriptor_t); i++) {
        mem_write8_acr(sys, target_addr + i, src[i], cpu_get_acr(sys));
    }
    g_grope_registered_count++;
}

static vme_device_type_t grope_device_type_from_string(const char *type) {
    if (strcmp(type, "gpc") == 0) return VME_DEVICE_GPC;
    if (strcmp(type, "terminal") == 0) return VME_DEVICE_TERMINAL;
    if (strcmp(type, "front_end") == 0) return VME_DEVICE_TERMINAL;
    if (strcmp(type, "line_printer") == 0) return VME_DEVICE_LINE_PRINTER;
    if (strcmp(type, "card_reader") == 0) return VME_DEVICE_CARD_READER;
    if (strcmp(type, "paper_tape") == 0) return VME_DEVICE_PAPER_TAPE;
    if (grope_is_disc_type(type)) return VME_DEVICE_DISC;
    if (strcmp(type, "tape") == 0) return VME_DEVICE_TAPE;
    if (strcmp(type, "store_ctrl") == 0) return VME_DEVICE_STORE;
    return VME_DEVICE_UNKNOWN;
}

static uint16_t grope_pcsw_for_type(vme_device_type_t type) {
    switch (type) {
        case VME_DEVICE_GPC:       return 0x8001;
        case VME_DEVICE_TERMINAL:  return 0x8001;
        case VME_DEVICE_LINE_PRINTER:  return 0x800B;
        case VME_DEVICE_CARD_READER:   return 0x800C;
        case VME_DEVICE_PAPER_TAPE:    return 0x800D;
        case VME_DEVICE_DISC:      return 0x8001;
        case VME_DEVICE_TAPE:      return 0x800A;
        case VME_DEVICE_STORE:     return 0x800E;
        default:                   return 0x8000;
    }
}

static uint16_t grope_subsystem_for_type(vme_device_type_t type) {
    switch (type) {
        case VME_DEVICE_GPC:       return 0x2812;
        case VME_DEVICE_TERMINAL:  return 0x2812;
        case VME_DEVICE_LINE_PRINTER:  return 0x2903;
        case VME_DEVICE_CARD_READER:   return 0x2906;
        case VME_DEVICE_PAPER_TAPE:    return 0x2907;
        case VME_DEVICE_DISC:      return 0x2812;
        case VME_DEVICE_TAPE:      return 0x2902;
        case VME_DEVICE_STORE:     return 0x2908;
        default:                   return 0x7000;
    }
}

static uint16_t grope_class_for_type(vme_device_type_t type) {
    switch (type) {
        case VME_DEVICE_GPC:       return 0x0004;
        case VME_DEVICE_TERMINAL:  return 0x0004;
        case VME_DEVICE_DISC:      return 0x0004;
        case VME_DEVICE_TAPE:      return 0x0002;
        case VME_DEVICE_LINE_PRINTER:  return 0x0003;
        case VME_DEVICE_CARD_READER:   return 0x0006;
        case VME_DEVICE_PAPER_TAPE:    return 0x0007;
        case VME_DEVICE_STORE:     return 0x0006;
        default:                   return 0x0005;
    }
}

#define MAX_GROPE_PORTS   8
#define MAX_GROPE_TRUNKS  16
#define MAX_GROPE_STREAMS 32

void grope_discover(system_t *sys) {
    for (uint32_t i = GROPE_MAP_BASE; i <= GROPE_MAP_END; i++) {
        mem_write8_acr(sys, i, 0, cpu_get_acr(sys));
    }
    g_grope_registered_count = 0;

    if (sys->device_layout.loaded && sys->device_layout.num_devices > 0) {
        for (int i = 0; i < sys->device_layout.num_devices; i++) {
            device_info_t *dv = &sys->device_layout.devices[i];
            if (g_grope_registered_count >= MAX_GROPE_DEVICES) break;
            grope_descriptor_t desc = {0};
            desc.pcsw = grope_pcsw_for_type(grope_device_type_from_string(dv->type));
            desc.vendor_id = 0x2900;
            desc.device_class = grope_class_for_type(grope_device_type_from_string(dv->type));
            desc.subsystem_id = grope_subsystem_for_type(grope_device_type_from_string(dv->type));
            desc.port_number = dv->port;
            desc.trunk_number = dv->trunk;
            desc.stream_number = (uint16_t)atoi(dv->stream);
            desc.device_type = grope_device_type_from_string(dv->type);
            desc.bootable = 0;
            snprintf(desc.device_tag, sizeof(desc.device_tag), "%s", dv->type);
            grope_register_device(sys, desc);
        }
        printf("[GROPE] Configuration-based map generated (%d devices).\n", g_grope_registered_count);
        return;
    }

    {
        struct { uint16_t port, trunk, stream; const char *type; const char *tag; } devs[] = {
            {1, 0, 0, "disc", "DCU2_DISC_CTRL"},
            {0, 2, 0, "tape", "MTU_TAPE_CTRL"},
            {0, 3, 0, "line_printer", "PRT_LINE_PRINTER"},
            {0, 4, 0, "card_reader", "CRD_CARD_READER"},
            {0, 5, 0, "paper_tape", "PTP_PAPER_TAPE"},
        };
        for (size_t i = 0; i < sizeof(devs)/sizeof(devs[0]); i++) {
            if (g_grope_registered_count >= MAX_GROPE_DEVICES) break;
            grope_descriptor_t desc = {0};
            vme_device_type_t t = grope_device_type_from_string(devs[i].type);
            desc.pcsw = grope_pcsw_for_type(t);
            desc.vendor_id = 0x2900;
            desc.device_class = grope_class_for_type(t);
            desc.subsystem_id = grope_subsystem_for_type(t);
            desc.port_number = devs[i].port;
            desc.trunk_number = devs[i].trunk;
            desc.stream_number = devs[i].stream;
            desc.device_type = t;
            desc.bootable = 0;
            snprintf(desc.device_tag, sizeof(desc.device_tag), "%s", devs[i].tag);
            grope_register_device(sys, desc);
        }
    }

    {
        static const char *tags[] = {
            "SCU_SYSTEM_CTRL", "DSC_DISC_SECONDARY", "HSDC_HIGH_SPEED_COMM",
            "DFC_DISC_FILE_CTRL", "CLC_CLOCK_CTRL", "SMLCC_MULTI_LINE", "NPS_NET_PROC_SUB"
        };
        static const char *types[] = {
            "gpc", "gpc", "gpc", "gpc", "gpc", "gpc", "gpc"
        };
        static const uint8_t trunks[] = {6,7,8,9,10,11,12};
        for (size_t i = 0; i < sizeof(tags)/sizeof(tags[0]); i++) {
            if (g_grope_registered_count >= MAX_GROPE_DEVICES) break;
            grope_descriptor_t desc = {0};
            vme_device_type_t t = grope_device_type_from_string(types[i]);
            desc.pcsw = 0x8000 | (i + 2);
            desc.vendor_id = 0x2900;
            desc.device_class = 0x0005;
            desc.subsystem_id = 0x7000 + (uint16_t)i;
            desc.port_number = 0;
            desc.trunk_number = trunks[i];
            desc.stream_number = 0;
            desc.device_type = t;
            desc.bootable = 0;
            snprintf(desc.device_tag, sizeof(desc.device_tag), "%.*s",
                     (int)sizeof(desc.device_tag) - 1, tags[i]);
            grope_register_device(sys, desc);
        }
    }
    printf("[GROPE] Hardware Discovery Map generated (%d devices).\n", g_grope_registered_count);
}

void grope_run_discovery_scan(system_t *sys) {
    printf("\n--- GROPE Discovery Scan ---\n");
    for (uint32_t i = 0; i < g_grope_registered_count; i++) {
        uint32_t addr = GROPE_MAP_BASE + i * GROPE_DESC_SIZE;
        grope_descriptor_t desc;
        uint8_t *dst = (uint8_t *)&desc;
        for (size_t j = 0; j < sizeof(grope_descriptor_t); j++) {
            dst[j] = mem_read8_acr(sys, addr + j, cpu_get_acr(sys));
        }
        printf("  [Dev %02d] Tag: %-22s | PCSW: 0x%04X | Port: %u Trunk: %u Stream: %u Type: %u Boot: %u\n",
               i, desc.device_tag, desc.pcsw,
               desc.port_number, desc.trunk_number, desc.stream_number,
               desc.device_type, desc.bootable);
    }
    printf("--- End Scan ---\n\n");
}

const char *grope_config_path(system_t *sys) {
    return sys->device_layout.loaded ? sys->device_layout.path : "";
}