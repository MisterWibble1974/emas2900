/* ftx.h — terminal UI / REPL capture surface for the 2900 emulator.
 *
 * When active, ftx becomes the sole output surface: everything written to
 * stdout/stderr by the emulator (and any library) is captured into an internal
 * ring buffer and rendered to the terminal screen, with the real terminal kept
 * quiet.  An always-on command prompt bar at the bottom accepts a small command
 * set for controlling and inspecting the emulator both before IPL and during
 * the main loop.
 *
 * Design notes
 * ------------
 * - ncurses owns the terminal.  While ftx is active, do NOT mix raw printf
 *   into the terminal; the capture layer diverts stdout/stderr into the ring.
 * - The capture is fd-level: we dup2 stdout/stderr onto pipe write ends and
 *   read the read ends in a helper.  That genuinely captures "any output",
 *   including from code we did not edit.
 * - The ring is a simple circular buffer of lines (not a full PTY).  Very long
 *   lines are truncated to the screen width; extremely long output is bounded.
 * - Tagged lines of the form "[TAG] ..." are colored by tag for readability;
 *   untagged lines are rendered plainly.  This is cosmetic only.
 * - The command set is minimal by design: run control, inspection, load/run
 *   control, and a small file-read helper so programs can be loaded from inside
 *   the TUI.  It is NOT a general shell.
 *
 * Naming
 * ------
 * "ftx" is this UI's name.  It is a single terminal UI window that acts as the
 * REPL + capture screen.  It is not a filesystem, not a shell, and not a second
 * stdout.
 */

#ifndef FTX_H
#define FTX_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>

/* Opaque handle.  Create with ftx_open, destroy with ftx_close. */
typedef struct ftx_t ftx_t;

/* Tag colors.  These are ncurses color indices local to ftx; they do not need
 * to match anything outside the TUI. */
enum ftx_tag_color {
    FTX_TAG_COLOR_DEFAULT = 0,
    FTX_TAG_COLOR_BOOT,
    FTX_TAG_COLOR_CPU,
    FTX_TAG_COLOR_RUN,
    FTX_TAG_COLOR_EMULATOR,
    FTX_TAG_COLOR_ERROR,
    FTX_TAG_COLOR_INFO,
    FTX_TAG_COLOR_COUNT
};

/* Command codes returned by the prompt parser.  The dispatch lives in ftx; the
 * emulator-facing effects are applied by the caller through the ftx control
 * callbacks it supplied at open time. */
enum ftx_cmd {
    FTX_CMD_HELP,
    FTX_CMD_QUIT,
    FTX_CMD_RUN,       /* continue execution until halted or step budget */
    FTX_CMD_STEP,      /* single instruction */
    FTX_CMD_HALT,      /* request halt */
    FTX_CMD_RESET,     /* reset machine state and capture buffer */
    FTX_CMD_LOAD,      /* load a hex program file at a given load address */
    FTX_CMD_INIT,      /* DMA-read the --init device into real 0 and jump to PC */
    FTX_CMD_RING,      /* set run ring */
    FTX_CMD_STEPS,     /* set step budget for RUN */
    FTX_CMD_STATE,     /* dump machine state to the capture surface */
    FTX_CMD_REGS,      /* dump registers */
    FTX_CMD_MEM,       /* dump a memory window */
    FTX_CMD_CLEAR,     /* clear the capture scrollback */
    FTX_CMD_INVALID
};

/* Callbacks the TUI uses to affect emulator state without knowing internals. */
typedef void (*ftx_void_cb)(void *user);
typedef void (*ftx_reset_cb)(void *user);
typedef void (*ftx_continue_cb)(void *user, uint32_t step_budget);
typedef bool (*ftx_load_hex_cb)(void *user, const char *path, uint32_t load_addr);
typedef bool (*ftx_init_device_cb)(void *user);
typedef bool (*ftx_read_file_cb)(void *user, const char *path,
                                 uint8_t *buf, size_t buf_len, size_t *out_len);

struct ftx_cmds {
    void          *user;
    ftx_reset_cb          reset;
    ftx_continue_cb       continue_cb;   /* called with a step budget to run */
    ftx_load_hex_cb       load_hex;
    ftx_init_device_cb    init_device;   /* --init: DMA-read device into real 0, jump */
    ftx_read_file_cb      read_file;
};

/* Line cap for the capture ring.  Past this, oldest lines are dropped. */
#define FTX_RING_LINES 4096
/* Maximum captured line length (longer input lines are truncated). */
#define FTX_LINE_CAP 1024
/* Width of the prompt/status area at the bottom. */
#define FTX_PROMPT_ROWS 2

/* Open the TUI as the capture surface.
 *
 * - If `cmds` is NULL, the TUI still captures output and shows a prompt, but
 *   the prompt commands are limited to help/quit/clear and informational dumps
 *   that do not touch emulator state.
 * - `screen_rows`/`screen_cols` are advisory; ncurses derives the real size.
 * - Returns NULL on failure (ncurses init, pipe, terminal problem, etc.).
 */
ftx_t *ftx_open(const struct ftx_cmds *cmds, int screen_rows, int screen_cols);

/* Tear down the TUI and restore the terminal and the original stdout/stderr
 * fds.  After ftx_close, output resumes going to the real terminal as before.
 * This should be called before process exit when ftx_open succeeded. */
void ftx_close(ftx_t *ftx);

/* Push an arbitrary line into the capture surface.  Used by the ftx command
 * dispatcher for its own feedback and by callers that want to emit into the
 * TUI without going through stdout (for example, prompt feedback). */
void ftx_push(ftx_t *ftx, const char *line);

/* Emit a tagged line.  `tag` is the word inside brackets, e.g. "CPU".  If the
 * line already starts with "[TAG] ", the tag is extracted from it; otherwise
 * the supplied tag is used as a prefix.  This is the preferred interface for
 * callers that want tagged output inside the TUI. */
void ftx_push_tagged(ftx_t *ftx, const char *line, const char *tag);

/* Main loop integration.  Call this repeatedly from the emulator's run loop
 * while ftx is the active output surface.  It:
 *
 *  - pumps the captured-output reader so the screen stays current,
 *  - services ncurses input and the prompt line,
 *  - honors a "run for up to `step_budget` instructions, then return" contract
 *    when the emulator is in a running state,
 *  - returns one of:
 *      FTX_RUN_AGAIN   — keep stepping (or keep running the inner loop)
 *      FTX_RUN_PAUSE   — yield to the prompt (a command arrived, or user asked)
 *      FTX_RUN_HALTED  — the emulator halted
 *      FTX_RUN_CMD     — a command was accepted and the caller should dispatch it
 *      FTX_RUN_QUIT    — the user asked to quit
 *
 * The intended usage is:
 *     while (!halted) {
 *         enum ftx_run_ret r = ftx_pump(run_ctx, sys, steps_this_chunk);
 *         if (r == FTX_RUN_PAUSE || r == FTX_RUN_CMD || r == FTX_RUN_QUIT) break;
 *         if (r == FTX_RUN_HALTED) { halted = true; break; }
 *     }
 *
 * The `sys` pointer is used only by the continue callback and the state dumps;
 * the TUI does not touch CPU state directly.
 */
enum ftx_run_ret {
    FTX_RUN_AGAIN,
    FTX_RUN_PAUSE,
    FTX_RUN_HALTED,
    FTX_RUN_CMD,
    FTX_RUN_QUIT
};
enum ftx_run_ret ftx_pump(ftx_t *ftx, void *sys,
                           uint32_t step_budget,
                           bool halted,
                           ftx_continue_cb continue_cb,
                           ftx_void_cb halted_cb);

/* Convenience: render a one-line status bar (prompt line + prompt input).  The
 * prompt itself is driven by ftx_pump; this is for callers that want to paint
 * status outside the pump (rare). */
void ftx_status(ftx_t *ftx, const char *status);
void ftx_clear(ftx_t *ftx);

/* The command dispatcher.  Called by the TUI when the user submits a command
 * line.  It parses the line, runs the requested command via the callbacks in
 * `cmds`, and writes feedback into the capture surface.  Returns the command
 * enum (for diagnostics) and may set *out_arg or *out_arg2 for commands that need
 * to return parsed values to the caller.
 *
 * This is exposed so the run loop can dispatch without ftx knowing about the
 * emulator; the TUI still owns parsing and feedback.
 */
enum ftx_cmd ftx_dispatch(ftx_t *ftx, const char *line, const struct ftx_cmds *cmds,
                          uint32_t *out_arg, uint32_t *out_arg2);

/* Accessors for the command the prompt most recently submitted (set when
 * ftx_pump returns FTX_RUN_CMD).  The run loop reads these, acts on them, then
 * calls ftx_dispatch_consume() to clear them. */
enum ftx_cmd ftx_last_cmd(ftx_t *ftx);
uint32_t ftx_last_arg(ftx_t *ftx);
uint32_t ftx_last_arg2(ftx_t *ftx);
bool ftx_dispatch_ready(ftx_t *ftx);
void ftx_dispatch_consume(ftx_t *ftx);

/* Output through the ftx capture surface.
 *
 * When ftx is active, stdout and stderr are replaced with ftx-backed streams so
 * that every printf/fprintf(stderr) in the emulator (and any library) routes
 * through these functions into the capture ring instead of the terminal.  The
 * terminal screen is driven by ncurses directly, so printf does not touch the
 * visible screen.
 *
 * ftx_vprintf appends to an internal line buffer and flushes a complete line
 * into the ring when it sees a newline (or on flush).  Very long lines are
 * folded at FTX_LINE_CAP. */
int ftx_vprintf(ftx_t *ftx, const char *fmt, va_list ap);
int ftx_printf(ftx_t *ftx, const char *fmt, ...);

/* Install ftx-backed streams over stdout/stderr so that subsequent stdio output
 * goes through ftx.  Returns 0 on success, -1 if the host does not support
 * fopencookie (in which case the caller should keep using the fd-capture path).
 * It is safe to call this only after ncurses has been initialized to the real
 * terminal; otherwise ncurses output would itself be captured. */
int ftx_install_stdio(ftx_t *ftx);

/* Restore the original stdout/stderr and close the ftx streams.  Must be paired
 * with ftx_install_stdio when ftx is torn down. */
void ftx_restore_stdio(ftx_t *ftx);

#endif /* FTX_H */
