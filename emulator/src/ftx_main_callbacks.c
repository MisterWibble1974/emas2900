/* ftx_main_callbacks.c — ftx callbacks that touch emulator state.
 *
 * These are the functions the ftx TUI calls through its callback table to:
 *   - reset machine state and capture,
 *   - continue execution for a bounded chunk (cooperative run loop),
 *   - load a whitespace hex-word program file,
 *   - report that the processor halted.
 *
 * They own their own feedback lines (written via ftx_push) so all output stays
 * inside the ftx capture surface rather than leaking to stdout.
 *
 * All callbacks take void *user (matching the ftx callback typedefs in ftx.h)
 * and cast internally to system_t *.  main.c passes (void *)sys when calling
 * them directly from the command dispatch loop.
 *
 * The callbacks need a handle to the live ftx_t in order to push feedback into
 * the capture surface.  main.c sets it with ftx_set_main_ftx() right after
 * ftx_open() succeeds.  Until then the callbacks are inert (no feedback).
 *
 */

#include "ftx_callbacks.h"
#include "ftx.h"
#include "vme.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* boot_find_device / boot_init_device are defined in main.c (non-static). */
int boot_find_device(system_t *sys, uint16_t port, uint16_t trunk, uint16_t stream);
int boot_init_device(system_t *sys, int dev_idx);

/* --init state is defined in main.c (non-static). */
extern bool g_init_device;
extern uint16_t g_init_port;
extern uint16_t g_init_trunk;
extern uint16_t g_init_stream;
extern uint32_t g_init_pc;

static ftx_t *g_ftx = NULL;

void ftx_set_main_ftx(ftx_t *ftx) {
    g_ftx = ftx;
}

/* The ring the continue callback uses when it re-enters the CPU.  The `ring`
 * command updates this; the continue callback applies it before running a
 * chunk.  Default 5 (user ring) so PRCL stays PRCL and DIAG stays DIAG only at
 * ring 0. */
static uint8_t g_ftx_ring = 5u;

/* Reset: clear CPU state the way a fresh power-on would.  The TUI calls
 * ftx_clear() separately so the user gets a clean screen after a reset. */
void ftx_reset(void *user) {
    system_t *sys = (system_t *)user;
    if (!sys) return;
    cpu_init(sys);
    mem_init(sys);
    smac_init(sys);
    grope_init(sys);
    scheduler_init(sys);
    clock_init(sys);
    tools_init(sys);
    mem_reinit(sys);

    sys->cpu->halted = false;
    sys->cpu->PC = 0;
    sys->cpu->ACC = 0;
    sys->cpu->B = 0;
    sys->cpu->DR = 0;
    sys->cpu->SP = 0;
    sys->cpu->SF = 0;
    sys->cpu->LNB = 0;
    sys->cpu->TOS = 0;
    sys->cpu->PSR = 0;
    sys->cpu->cc = 0;
    sys->cpu->acr_fault_kind = ACR_FAULT_NONE;
    sys->cpu->pending_interrupts = 0;
    memset(&sys->bus, 0, sizeof(sys->bus));

    ftx_push(g_ftx, "[ftx] machine reset (caller clears capture)");
}

/* Continue: run the CPU for up to `step_budget` instructions, or until halted.
 * This is the cooperative chunk the TUI uses so the prompt stays live. */
void ftx_continue(void *user, uint32_t step_budget) {
    system_t *sys = (system_t *)user;
    if (!sys) return;
    if (sys->cpu->halted) return;

    cpu_set_acr(sys, g_ftx_ring);

    uint32_t steps = 0;
    while (!sys->cpu->halted) {
        if (step_budget != 0 && ++steps > step_budget) break;
        cpu_step(sys);
    }

    if (sys->cpu->halted) {
        ftx_push(g_ftx, "[CPU] processor halted");
    }
}

/* Load a whitespace-separated hex-word file into RAM at `load_addr` (default 0)
 * using the same loader as the --run path.  Returns true on success. */
bool ftx_load_hex(void *user, const char *path, uint32_t load_addr) {
    system_t *sys = (system_t *)user;
    if (!sys || !path) return false;

    FILE *f = fopen(path, "r");
    if (!f) {
        ftx_push(g_ftx, "");
        ftx_push(g_ftx, "[ftx_ERR] cannot open");
        ftx_push(g_ftx, path);
        return false;
    }

    uint32_t n = 0;
    char line[256];
    while (fgets(line, sizeof line, f)) {
        char *p = line;
        char *hash = strchr(p, '#');
        if (hash) *hash = 0;
        while (*p) {
            while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
            if (!*p) break;
            char *end = NULL;
            unsigned long w = strtoul(p, &end, 16);
            if (end == p) { fclose(f); return false; }
            p = end;
            if (w > 0xFFFFFFFFul) { fclose(f); return false; }
            mem_write32_acr(sys, load_addr + 4 * n, (uint32_t)w, cpu_get_acr(sys));
            n++;
        }
    }
    fclose(f);

    if (n == 0) {
        ftx_push(g_ftx, "[ftx_ERR] file contains no words");
        return false;
    }

    cpu_set_pc(sys, load_addr);
    sys->cpu->halted = false;

    char buf[128];
    snprintf(buf, sizeof buf, "[ftx] loaded %u words at 0x%08X", n, load_addr);
    ftx_push(g_ftx, buf);
    return true;
}

/* --init: load the named device through the same host-side helper as main.c.
 * Returns true on success. */
bool ftx_init_device(void *user) {
    system_t *sys = (system_t *)user;
    if (!sys) return false;

    int dev_idx = boot_find_device(sys, g_init_port, g_init_trunk, g_init_stream);
    if (dev_idx < 0) {
        ftx_push(g_ftx, "");
        ftx_push(g_ftx, "[ftx_ERR] no device at port"
                      " u port");
        /* The placeholder was a typo; use the real requested identity in the
         * feedback line so this mirrors the main.c --init complaint. */
        char buf[128];
        snprintf(buf, sizeof buf,
                 "[ftx_ERR] no device at port %u trunk %u stream %u",
                 g_init_port, g_init_trunk, g_init_stream);
        ftx_push(g_ftx, buf);
        return false;
    }
    if (boot_init_device(sys, dev_idx) != 0) {
        return false;
    }
    char buf[160];
    snprintf(buf, sizeof buf,
             "[ftx] initial load from device %u,%u,%u completed; PC=0x%08X",
             g_init_port, g_init_trunk, g_init_stream, sys->cpu->PC);
    ftx_push(g_ftx, buf);
    return true;
}

/* Halted notice: the TUI calls this when the processor halted so the capture
 * surface reflects it. */
void ftx_halted(void *user) {
    system_t *sys = (system_t *)user;
    (void)sys;
    if (g_ftx) {
        ftx_push(g_ftx, "");
        ftx_push(g_ftx, "[CPU] processor halted");
    }
}

struct ftx_cmds ftx_emu_cmds(system_t *sys) {
    struct ftx_cmds c = {0};
    c.user = (void *)sys;
    c.reset = ftx_reset;
    c.continue_cb = ftx_continue;
    c.load_hex = ftx_load_hex;
    c.init_device = ftx_init_device;
    return c;
}

void ftx_set_emu_ring(uint8_t ring) {
    if (ring <= 15u) g_ftx_ring = ring;
}

uint8_t ftx_get_emu_ring(void) {
    return g_ftx_ring;
}

