/* ftx_callbacks.h — ftx callbacks that touch emulator state.
 *
 * Defined in src/ftx_main_callbacks.c.  main.c includes this to:
 *   - build the ftx_cmds table passed to ftx_open for interactive sessions,
 *   - pass ftx_continue and ftx_halted to ftx_pump,
 *   - call ftx_reset / ftx_load_hex directly from the command dispatch
 *     loop (passing (void *)sys).
 *
 * All callbacks take void *user and cast internally to system_t *, so they match
 * the ftx callback typedefs in ftx.h.
 */

#ifndef FTX_CALLBACKS_H
#define FTX_CALLBACKS_H

#include "ftx.h"
#include "vme.h"

/* Build the ftx_cmds table for an interactive session using the live system.
 * The `user` pointer is the emulator's system_t *. */
struct ftx_cmds ftx_emu_cmds(system_t *sys);

/* Set the ftx handle the callbacks should push feedback into.  Called by main.c
 * right after ftx_open() succeeds. */
void ftx_set_main_ftx(ftx_t *ftx);

/* Ring accessor used by the interactive `ring` command. */
void ftx_set_emu_ring(uint8_t ring);
uint8_t ftx_get_emu_ring(void);

/* Callbacks exposed to main.c for direct use in the command dispatch loop.
 * All take void *user (cast to system_t * internally). */
void ftx_reset(void *user);
void ftx_continue(void *user, uint32_t step_budget);
bool ftx_load_hex(void *user, const char *path, uint32_t load_addr);
bool ftx_init_device(void *user);
void ftx_halted(void *user);

#endif /* FTX_CALLBACKS_H */
