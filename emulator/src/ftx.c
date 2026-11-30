#include <stddef.h>
/* ftx.c — terminal UI / REPL capture surface for the 2900 emulator.
 *
 * See src/include/ftx.h for the interface and design notes.
 *
 * This file is the UI subsystem only.  It does not know about the emulator's
 * internal state; it affects the emulator through the callbacks supplied at
 * open time.  That keeps the UI testable and keeps the existing non-interactive
 * paths untouched.
 *
 * Screen log
 * ----------
 * Everything shown on the ftx screen is appended to ./ftx_screen.log as it is
 * displayed: ring lines (with their [TAG] prefix), the status line, and the
 * prompt input.  The log is flushed (and fsynced) after each write so a crash
 * leaves a useful record.
 */

#include "ftx.h"

#include <assert.h>
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#define _GNU_SOURCE
#include <ncurses.h>

/* pthread availability (for the reader thread path). */
#if defined(__has_include)
#if __has_include(<pthread.h>)
#define HAVE_PTHREAD_H 1
#include <pthread.h>
#endif
#endif
#ifndef HAVE_PTHREAD_H
#define HAVE_PTHREAD_H 0
#endif

/* ---------------------------------------------------------------------------
 * Ring buffer of captured lines.
 * --------------------------------------------------------------------------- */
struct line_rec {
    char buf[FTX_LINE_CAP];
    int  tag_color;     /* enum ftx_tag_color for rendering */
    bool tagged;        /* was it a "[TAG] ..." line? */
};

struct ftx_t {
    /* ncurses window infrastructure. */
    WINDOW *win_main;
    WINDOW *win_prompt;
    int rows;
    int cols;

    /* fopencookie-backed stdout/stderr streams that feed the ring. */
    FILE *saved_stdout_file;
    FILE *saved_stderr_file;
    struct ftx_stdio_cookie *ftx_out_cookie;
    struct ftx_stdio_cookie *ftx_err_cookie;

    /* Capture active flag: when false, the pump does not read input or render
     * (used during teardown). */
    bool capture_active;

    /* Output ring. */
    struct line_rec ring[FTX_RING_LINES];
    size_t ring_head;    /* next write slot */
    size_t ring_count;   /* valid entries */
    size_t ring_oldest;  /* oldest valid entry (when ring_count > 0) */

    /* Prompt state. */
    char prompt_input[FTX_LINE_CAP];
    size_t prompt_pos;   /* cursor position within prompt_input */
    size_t prompt_len;
    bool prompt_active;
    bool prompt_dispatching;

    /* Status line. */
    char status_line[256];

    /* Persistent screen log: everything shown on the ftx screen is appended to
     * this file as it is displayed.  Opened in ftx_open, closed in ftx_close.
     * The path is hardcoded to ./ftx_screen.log; change here to alter it. */
    char log_path[256];
    FILE *log_fp;
    size_t log_lines;

    /* Callback table. */
    struct ftx_cmds cmds;

    /* Rendering flags. */
    bool color_enabled;
    int  tag_colors[FTX_TAG_COLOR_COUNT];

    /* Run-loop yielded flag: set when the user hit Enter on an empty line or
     * requested a pause. */
    bool ready_to_dispatch;
    enum ftx_cmd ready_cmd;
    uint32_t ready_arg;
    uint32_t ready_arg2;

    /* Filter: prefix to highlight.  Empty means show all. */
    char filter[64];
};

/* ---------------------------------------------------------------------------
 * Helpers
 * --------------------------------------------------------------------------- */



static const char *g_tag_names[] = {
    "BOOT",
    "CPU",
    "RUN",
    "EMULATOR",
    "ERROR",
    "INFO",
};

static const char *ftx_tag_name_impl(int color) {
    if (color < 0 || color >= FTX_TAG_COLOR_COUNT) return "";
    return g_tag_names[color];
}


/* Extract a "[TAG] ..." prefix from a line.  Returns the tag (inside brackets)
 * and sets *tagged.  If there is no "[word] " prefix, *tagged is false and
 * tag is empty. */
static void ftx_extract_tag(const char *line, const char **tag_out, bool *tagged) {
    const char *p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (*p != '[') { *tagged = false; *tag_out = ""; return; }
    const char *start = p + 1;
    const char *end = start;
    while (*end && *end != ']') end++;
    if (*end != ']') { *tagged = false; *tag_out = ""; return; }
    if (end == start) { *tagged = false; *tag_out = ""; return; }
    size_t len = (size_t)(end - start);
    char buf[64];
    if (len >= sizeof buf) len = sizeof buf - 1;
    memcpy(buf, start, len);
    buf[len] = '\0';

    /* Look up the canonical colour index for this tag. */
    for (int i = 0; i < FTX_TAG_COLOR_COUNT; i++) {
        if (strcmp(buf, ftx_tag_name_impl(i)) == 0) {
            *tagged = true;
            *tag_out = buf;
            return;
        }
    }
    *tagged = false;
    *tag_out = "";
}

/* Tag-name table, indexed by ftx_tag_color_for / ftx_tag_name. */
;

/* Canonical colour index for a tag, or FTX_TAG_COLOR_DEFAULT. */
static int ftx_tag_color_for_impl(const char *tag) {
    if (!tag) return FTX_TAG_COLOR_DEFAULT;
    for (int i = 0; i < FTX_TAG_COLOR_COUNT; i++) {
        if (strcmp(tag, g_tag_names[i]) == 0) return i;
    }
    return FTX_TAG_COLOR_DEFAULT;
}


const char *ftx_tag_name(int color) {
    return ftx_tag_name_impl(color);
}

int ftx_tag_color_for(const char *tag) {
    return ftx_tag_color_for_impl(tag);
}


/* Ring operations. */
static size_t ftx_ring_next(size_t n) {
    return (n + 1) % FTX_RING_LINES;
}

bool ftx_ring_put(ftx_t *ftx, const char *line, int color, bool tagged) {
    if (!ftx || !line) return false;
    size_t n = ftx_ring_next(ftx->ring_head);
    struct line_rec *r = &ftx->ring[n];
    strncpy(r->buf, line, FTX_LINE_CAP - 1);
    r->buf[FTX_LINE_CAP - 1] = '\0';
    r->tag_color = color;
    r->tagged = tagged;
    if (ftx->ring_count < FTX_RING_LINES) {
        ftx->ring_count++;
        if (ftx->ring_count == 1) ftx->ring_oldest = n;
    } else {
        ftx->ring_oldest = ftx_ring_next(ftx->ring_oldest);
    }
    ftx->ring_head = n;
    return true;
}

const char *ftx_ring_line_at(ftx_t *ftx, size_t age) {
    if (!ftx || age >= ftx->ring_count) return "";
    size_t idx = ftx->ring_oldest;
    for (size_t i = 0; i < age; i++) idx = ftx_ring_next(idx);
    return ftx->ring[idx].buf;
}

int ftx_ring_color_at(ftx_t *ftx, size_t age) {
    if (!ftx || age >= ftx->ring_count) return FTX_TAG_COLOR_DEFAULT;
    size_t idx = ftx->ring_oldest;
    for (size_t i = 0; i < age; i++) idx = ftx_ring_next(idx);
    return ftx->ring[idx].tag_color;
}

void ftx_ring_clear(ftx_t *ftx) {
    if (!ftx) return;
    ftx->ring_head = 0;
    ftx->ring_count = 0;
    ftx->ring_oldest = 0;
}

/* Persistent screen log. */

static void ftx_log_line(ftx_t *ftx, const char *line) {
    if (!ftx || !ftx->log_fp || !line) {
        fprintf(stderr, "[FTX_LOG_SKIP] ftx=%p log_fp=%p line=%p\n", ftx, ftx ? ftx->log_fp : NULL, line);
        return;
    }
    fprintf(stderr, "[FTX_LOG_WRITE] line='%s' log_fp=%p\n", line, ftx->log_fp);
    fputc('\n', ftx->log_fp);
    fputs(line, ftx->log_fp);
    fputc('\n', ftx->log_fp);
    ftx->log_lines++;
    if (ftx->log_lines > 200000) {
        fseek(ftx->log_fp, 0, SEEK_END);
        if (ftruncate(fileno(ftx->log_fp), 0) < 0) {}
        fputs("[ftx] screen log rolled over (line cap exceeded)\n", ftx->log_fp);
        fputc('\n', ftx->log_fp);
        ftx->log_lines = 0;
    }
    fflush(ftx->log_fp);
    fsync(fileno(ftx->log_fp));
    fprintf(stderr, "[FTX_LOG_WRITE_DONE]\n");
}

static void ftx_log_status(ftx_t *ftx) {
    if (!ftx || !ftx->log_fp) return;
    if (ftx->status_line[0]) {
        fputc('\n', ftx->log_fp);
        fputs(ftx->status_line, ftx->log_fp);
        fputc('\n', ftx->log_fp);
        ftx->log_lines++;
        fflush(ftx->log_fp);
    }
}

static void ftx_log_prompt(ftx_t *ftx) {
    if (!ftx || !ftx->log_fp) return;
    fputc('\n', ftx->log_fp);
    fputs("ftx> ", ftx->log_fp);
    fputs(ftx->prompt_input, ftx->log_fp);
    fputc('\n', ftx->log_fp);
    ftx->log_lines++;
    fflush(ftx->log_fp);
}

/* ---------------------------------------------------------------------------
 * ncurses window setup / teardown.
 * --------------------------------------------------------------------------- */


/* ---------------------------------------------------------------------------
 * Public API
 * --------------------------------------------------------------------------- */

ftx_t *ftx_open(const struct ftx_cmds *cmds, int screen_rows, int screen_cols) {
    if (!cmds) {
        struct ftx_cmds empty = {0};
        cmds = &empty;
    }

    ftx_t *ftx = calloc(1, sizeof *ftx);
    if (!ftx) return NULL;
    strcpy(ftx->log_path, "./ftx_screen.log");
    ftx->saved_stdout_file = fdopen(dup(STDOUT_FILENO), "w");
    ftx->saved_stderr_file = fdopen(dup(STDERR_FILENO), "w");
    if (!ftx->saved_stdout_file || !ftx->saved_stderr_file) {
        if (ftx->saved_stdout_file) fclose(ftx->saved_stdout_file);
        if (ftx->saved_stderr_file) fclose(ftx->saved_stderr_file);
        ftx_close(ftx);
        return NULL;
    }
    setbuf(ftx->saved_stdout_file, NULL);
    setbuf(ftx->saved_stderr_file, NULL);
    ftx->log_fp = fopen(ftx->log_path, "a");
    fprintf(stderr, "[FTX_OPEN] log_path='%s' log_fp=%p\n", ftx->log_path, ftx->log_fp);
    if (ftx->log_fp) {
        fputc('\n', ftx->log_fp);
        fputc('\n', ftx->log_fp);
        fputs("=== ftx screen log start ===\n", ftx->log_fp);
        fputc('\n', ftx->log_fp);
        fflush(ftx->log_fp);
        fprintf(stderr, "[FTX_OPEN] log start marker written\n");
    }

    /* Point ncurses at the real terminal BEFORE we hijack stdout/stderr, so the
     * visible screen is independent of the stdio streams we are about to replace. */
    if (initscr() == NULL) { ftx_close(ftx); return NULL; }
    (void)cbreak();
    (void)noecho();
    (void)curs_set(0);
    (void)nonl();
    (void)intrflush(stdscr, FALSE);
    (void)keypad(stdscr, TRUE);

    if (has_colors()) {
        start_color();
        use_default_colors();
        ftx->color_enabled = true;
        init_pair(FTX_TAG_COLOR_BOOT,     COLOR_CYAN,     COLOR_BLACK);
        init_pair(FTX_TAG_COLOR_CPU,      COLOR_GREEN,    COLOR_BLACK);
        init_pair(FTX_TAG_COLOR_RUN,      COLOR_YELLOW,   COLOR_BLACK);
        init_pair(FTX_TAG_COLOR_EMULATOR, COLOR_MAGENTA,  COLOR_BLACK);
        init_pair(FTX_TAG_COLOR_ERROR,    COLOR_RED,      COLOR_BLACK);
        init_pair(FTX_TAG_COLOR_INFO,     COLOR_WHITE,    COLOR_BLACK);
        for (int i = 0; i < FTX_TAG_COLOR_COUNT; i++) ftx->tag_colors[i] = i;
    } else {
        ftx->color_enabled = false;
        for (int i = 0; i < FTX_TAG_COLOR_COUNT; i++) ftx->tag_colors[i] = 0;
    }

    int rows = screen_rows > 0 ? screen_rows : LINES;
    int cols = screen_cols > 0 ? screen_cols : COLS;
    if (rows < 6 || cols < 10) { ftx_close(ftx); return NULL; }
    ftx->rows = rows;
    ftx->cols = cols;

    ftx->win_main = newwin(rows - FTX_PROMPT_ROWS, cols, 0, 0);
    ftx->win_prompt = newwin(FTX_PROMPT_ROWS, cols, rows - FTX_PROMPT_ROWS, 0);
    if (!ftx->win_main || !ftx->win_prompt) { ftx_close(ftx); return NULL; }
    (void)scrollok(ftx->win_main, TRUE);
    (void)idlok(ftx->win_main, TRUE);
    (void)nodelay(ftx->win_main, TRUE);
    (void)nodelay(ftx->win_prompt, TRUE);

    ftx->prompt_input[0] = '\0';
    ftx->prompt_pos = 0;
    ftx->prompt_len = 0;
    ftx->prompt_active = true;
    ftx->status_line[0] = '\0';

    ftx->cmds = *cmds;

    fprintf(stderr, "[FTX_OPEN] windows ready, LINES=%d COLS=%d rows=%d cols=%d prompt_rows=%d\n",
            LINES, COLS, rows, cols, FTX_PROMPT_ROWS);
    fprintf(stderr, "[FTX_OPEN] about to install stdio\n");

    if (ftx_install_stdio(ftx) != 0) {
        fprintf(stderr, "[FTX_OPEN] install_stdio failed\n");
        ftx_close(ftx);
        return NULL;
    }
    fprintf(stderr, "[FTX_OPEN] install_stdio ok, capture_active=%d\n", (int)ftx->capture_active);

    ftx_push(ftx, "[ftx] ftx terminal UI active");
    ftx_push(ftx, "[ftx] type help for commands, Ctrl-C to abort input line");

    return ftx;
}

void ftx_close(ftx_t *ftx) {
    fprintf(stderr, "[FTX_CLOSE] enter, capture_active=%d\n", ftx ? (int)ftx->capture_active : -1);
    if (!ftx) return;
    ftx->capture_active = false;
    ftx->prompt_active = false;
    endwin();
    (void)fflush(stdout);
    (void)fflush(stderr);
    ftx_restore_stdio(ftx);
    if (ftx->win_prompt) { delwin(ftx->win_prompt); ftx->win_prompt = NULL; }
    if (ftx->win_main)   { delwin(ftx->win_main);   ftx->win_main   = NULL; }
    endwin();
    (void)fflush(stdout);
    (void)fflush(stderr);
    if (ftx->log_fp) {
        fprintf(stderr, "[FTX_CLOSE] about to log close marker\n");
        fputc('\n', ftx->log_fp);
        fputc('\n', ftx->log_fp);
        fputs("=== ftx screen log end ===\n", ftx->log_fp);
        fputc('\n', ftx->log_fp);
        fflush(ftx->log_fp);
        fsync(fileno(ftx->log_fp));
        fprintf(stderr, "[FTX_CLOSE] close marker written, closing log_fp\n");
        fclose(ftx->log_fp);
        ftx->log_fp = NULL;
        fprintf(stderr, "[FTX_CLOSE] log_fp closed\n");
    }
    free(ftx);
    fprintf(stderr, "[FTX_CLOSE] done\n");
}

void ftx_push(ftx_t *ftx, const char *line) {
    if (!ftx || !line) {
        fprintf(stderr, "[FTX_PUSH_SKIP] ftx=%p line=%p\n", ftx, line);
        return;
    }
    fprintf(stderr, "[FTX_PUSH] line='%s' log_fp=%p\n", line, ftx->log_fp);
    ftx_ring_put(ftx, line, FTX_TAG_COLOR_DEFAULT, false);
    fprintf(stderr, "[FTX_PUSH_DONE] line='%s'\n", line);
}

void ftx_push_tagged(ftx_t *ftx, const char *line, const char *tag) {
    if (!ftx) return;
    if (!line) line = "";
    char tmp[FTX_LINE_CAP];
    if (tag && *tag) {
        int tu = (int)strlen(tag);
        if (tu < FTX_LINE_CAP - 4) {
            snprintf(tmp, sizeof tmp, "[%s] %s", tag, line);
            ftx_ring_put(ftx, tmp, ftx_tag_color_for(tag), true);
            return;
        }
    }
    ftx_ring_put(ftx, line, FTX_TAG_COLOR_DEFAULT, false);
}

void ftx_status(ftx_t *ftx, const char *status) {
    if (!ftx) return;
    if (!status) status = "";
    fprintf(stderr, "[FTX_STATUS] status='%s' log_fp=%p\n", status, ftx->log_fp);
    strncpy(ftx->status_line, status, sizeof ftx->status_line - 1);
    ftx->status_line[sizeof ftx->status_line - 1] = '\0';
    fprintf(stderr, "[FTX_STATUS_DONE] status_line='%s'\n", ftx->status_line);
}

void ftx_clear(ftx_t *ftx) {
    if (!ftx) return;
    ftx_ring_clear(ftx);
    if (ftx->log_fp) {
        fputc('\n', ftx->log_fp);
        fputc('\n', ftx->log_fp);
        fputs("[ftx] screen log cleared\n", ftx->log_fp);
        fputc('\n', ftx->log_fp);
        fflush(ftx->log_fp);
    }
}

/* ---------------------------------------------------------------------------
 * Rendering
 * --------------------------------------------------------------------------- */

static void ftx_render(ftx_t *ftx) {
    if (!ftx || !ftx->win_main) return;

    wclear(ftx->win_main);
    int h = ftx->rows - FTX_PROMPT_ROWS;
    int w = ftx->cols;

    if (h <= 0 || w <= 0) {
        wnoutrefresh(ftx->win_main);
        return;
    }

    size_t visible = (size_t)h;
    size_t start = 0;
    if (ftx->ring_count > visible) {
        start = ftx->ring_count - visible;
    }

    if (ftx->filter[0]) {
        for (size_t i = ftx->ring_count; i > 0; ) {
            i--;
            const char *line = ftx_ring_line_at(ftx, i);
            if (strstr(line, ftx->filter)) {
                size_t want = ftx->ring_count - i;
                if (want > visible) want = visible;
                start = i;
                visible = want;
                break;
            }
        }
    }

    for (int y = 0; y < h; y++) {
        size_t idx = start + (size_t)(h - 1 - y);
        if (idx >= ftx->ring_count) {
            wattron(ftx->win_main, A_DIM);
            mvwprintw(ftx->win_main, y, 0, "%*s", w, "");
            wattroff(ftx->win_main, A_DIM);
            continue;
        }
        const char *line = ftx_ring_line_at(ftx, idx);
        int color = ftx_ring_color_at(ftx, idx);
        int attr = 0;
        if (!ftx->color_enabled) color = FTX_TAG_COLOR_DEFAULT;

        if (color == FTX_TAG_COLOR_ERROR) {
            attr = COLOR_PAIR(FTX_TAG_COLOR_ERROR) | A_BOLD;
        } else if (color != FTX_TAG_COLOR_DEFAULT) {
            attr = COLOR_PAIR(color);
        }

        if (ftx->filter[0] && strstr(line, ftx->filter)) {
            attr |= A_REVERSE;
        }

        wattron(ftx->win_main, attr);
        mvwaddnstr(ftx->win_main, y, 0, line, w);
        wattroff(ftx->win_main, attr);

        /* Mirror to the persistent screen log. */
        ftx_log_line(ftx, line);
    }

    /* Prompt bar. */
    box(ftx->win_prompt, 0, 0);
    wmove(ftx->win_prompt, 1, 1);

    char prompt_text[FTX_LINE_CAP + 8];
    snprintf(prompt_text, sizeof prompt_text, "ftx> %s", ftx->prompt_input);
    wattrset(ftx->win_prompt, A_NORMAL);
    waddnstr(ftx->win_prompt, prompt_text, w - 4);

    int cursor_x = 6 + (int)ftx->prompt_pos;
    if (cursor_x < 1) cursor_x = 1;
    if (cursor_x >= w - 1) cursor_x = w - 2;
    wmove(ftx->win_prompt, 1, cursor_x);
    curs_set(1);

    if (ftx->status_line[0]) {
        int sw = w - 2;
        if ((int)strlen(ftx->status_line) > sw) {
            char tmp[256];
            snprintf(tmp, sizeof tmp, "%.*s...", (sw > 3 ? sw - 3 : 0), ftx->status_line);
            strncpy(ftx->status_line, tmp, sizeof ftx->status_line - 1);
            ftx->status_line[sizeof ftx->status_line - 1] = '\0';
        }
        mvwprintw(ftx->win_prompt, 0, 1, "%*s", w - 2, "");
        wattron(ftx->win_prompt, A_DIM);
        mvwprintw(ftx->win_prompt, 0, 1, "%s", ftx->status_line);
        wattroff(ftx->win_prompt, A_DIM);
    } else {
        mvwprintw(ftx->win_prompt, 0, 1, "%*s", w - 2, "");
    }

    wnoutrefresh(ftx->win_main);
    wnoutrefresh(ftx->win_prompt);
    doupdate();

    /* Mirror prompt + status to the persistent screen log. */
    ftx_log_prompt(ftx);
    ftx_log_status(ftx);
}

/* ---------------------------------------------------------------------------
 * Prompt input handling
 * --------------------------------------------------------------------------- */

static void ftx_prompt_reset_input(ftx_t *ftx) {
    if (!ftx) return;
    ftx->prompt_pos = 0;
    ftx->prompt_len = 0;
    ftx->prompt_input[0] = '\0';
}

static void ftx_prompt_insert_char(ftx_t *ftx, char c) {
    if (!ftx) return;
    if (ftx->prompt_pos >= FTX_LINE_CAP - 1) return;
    size_t after = ftx->prompt_len - ftx->prompt_pos;
    memmove(ftx->prompt_input + ftx->prompt_pos + 1,
            ftx->prompt_input + ftx->prompt_pos,
            after + 1);
    ftx->prompt_input[ftx->prompt_pos] = c;
    ftx->prompt_pos++;
    ftx->prompt_len++;
}

static void ftx_prompt_delete_before(ftx_t *ftx) {
    if (!ftx || ftx->prompt_pos == 0) return;
    size_t after = ftx->prompt_len - ftx->prompt_pos;
    memmove(ftx->prompt_input + ftx->prompt_pos - 1,
            ftx->prompt_input + ftx->prompt_pos,
            after + 1);
    ftx->prompt_pos--;
    ftx->prompt_len--;
    ftx->prompt_input[ftx->prompt_len] = '\0';
}

static void ftx_prompt_delete_after(ftx_t *ftx) {
    if (!ftx) return;
    if (ftx->prompt_pos >= ftx->prompt_len) return;
    memmove(ftx->prompt_input + ftx->prompt_pos,
            ftx->prompt_input + ftx->prompt_pos + 1,
            ftx->prompt_len - ftx->prompt_pos);
    ftx->prompt_len--;
    ftx->prompt_input[ftx->prompt_len] = '\0';
}

static void ftx_prompt_move_left(ftx_t *ftx) {
    if (!ftx) return;
    if (ftx->prompt_pos > 0) ftx->prompt_pos--;
}

static void ftx_prompt_move_right(ftx_t *ftx) {
    if (!ftx) return;
    if (ftx->prompt_pos < ftx->prompt_len) ftx->prompt_pos++;
}

static void ftx_prompt_move_home(ftx_t *ftx) {
    if (!ftx) return;
    ftx->prompt_pos = 0;
}

static void ftx_prompt_move_end(ftx_t *ftx) {
    if (!ftx) return;
    ftx->prompt_pos = ftx->prompt_len;
}

/* ---------------------------------------------------------------------------
 * Command dispatch
 * --------------------------------------------------------------------------- */

static void ftx_take_word(const char *src, char *dst, size_t dsz, const char **next) {
    if (!src || !dst || dsz == 0) { if (next) *next = src; return; }
    while (*src == ' ' || *src == '\t') src++;
    const char *end = src;
    while (*end && *end != ' ' && *end != '\t') end++;
    size_t len = (size_t)(end - src);
    if (len >= dsz) len = dsz - 1;
    memcpy(dst, src, len);
    dst[len] = '\0';
    if (next) *next = (*end) ? end : end;
}

static int ftx_parse_hex32(const char *s, uint32_t *out) {
    if (!s || !out) return -1;
    while (*s == ' ' || *s == '\t') s++;
    if (!*s) return -1;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 16);
    if (end == s || (*end && *end != ' ' && *end != '\t')) return -1;
    *out = (uint32_t)v;
    return 0;
}

static int ftx_parse_uint32(const char *s, uint32_t *out) {
    if (!s || !out) return -1;
    while (*s == ' ' || *s == '\t') s++;
    if (!*s) return -1;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (end == s || (*end && *end != ' ' && *end != '\t')) return -1;
    *out = (uint32_t)v;
    return 0;
}

enum ftx_cmd ftx_dispatch(ftx_t *ftx, const char *line, const struct ftx_cmds *cmds,
                           uint32_t *out_arg, uint32_t *out_arg2) {
    if (!ftx || !line) return FTX_CMD_INVALID;
    const char *p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (!*p) return FTX_CMD_INVALID;

    char word[64];
    ftx_take_word(p, word, sizeof word, &p);
    if (!word[0]) return FTX_CMD_INVALID;

    if (strcmp(word, "help") == 0) {
        ftx_push(ftx, "ftx commands:");
        ftx_push(ftx, "  help     this message");
        ftx_push(ftx, "  quit     exit the ftx screen");
        ftx_push(ftx, "  clear    clear the ring");
        ftx_push(ftx, "  filter   set/clear text filter");
        ftx_push(ftx, "  reset    reset machine and clear ring");
        ftx_push(ftx, "  run      continue execution");
        ftx_push(ftx, "  step     single step");
        ftx_push(ftx, "  halt     halt execution");
        ftx_push(ftx, "  ring     set run ring (0-15)");
        ftx_push(ftx, "  steps    set step budget");
        ftx_push(ftx, "  load     load a hex file");
        ftx_push(ftx, "  init     DMA-read --init device into real 0 and jump to PC");
        ftx_push(ftx, "  state    request state dump");
        ftx_push(ftx, "  regs     request register dump");
        ftx_push(ftx, "  mem      request memory dump");
        return FTX_CMD_HELP;
    }
    if (strcmp(word, "quit") == 0) {
        return FTX_CMD_QUIT;
    }
    if (strcmp(word, "clear") == 0) {
        ftx_ring_clear(ftx);
        return FTX_CMD_CLEAR;
    }
    if (strcmp(word, "filter") == 0) {
        char ftext[64] = {0};
        ftx_take_word(p, ftext, sizeof ftext, &p);
        if (!ftext[0]) {
            ftx->filter[0] = '\0';
            ftx_push(ftx, "[ftx] filter cleared");
        } else {
            strncpy(ftx->filter, ftext, sizeof ftx->filter - 1);
            ftx->filter[sizeof ftx->filter - 1] = '\0';
            ftx_push(ftx, "[ftx] filter set to: ");
            ftx_push(ftx, ftext);
        }
        return FTX_CMD_CLEAR;
    }

    if (strcmp(word, "reset") == 0) {
        if (cmds && cmds->reset) cmds->reset(cmds->user);
        ftx_ring_clear(ftx);
        ftx_push(ftx, "[ftx] machine reset and capture cleared");
        return FTX_CMD_RESET;
    }

    if (strcmp(word, "run") == 0) {
        ftx_push(ftx, "[ftx] continuing execution...");
        return FTX_CMD_RUN;
    }
    if (strcmp(word, "step") == 0) {
        ftx_push(ftx, "[ftx] single step...");
        return FTX_CMD_STEP;
    }
    if (strcmp(word, "halt") == 0) {
        ftx_push(ftx, "[ftx] halt requested");
        return FTX_CMD_HALT;
    }

    if (strcmp(word, "ring") == 0) {
        uint32_t v = 0;
        if (ftx_parse_uint32(p, &v) != 0 || v > 15) {
            ftx_push(ftx, "[ftx] usage: ring <0-15>");
            return FTX_CMD_INVALID;
        }
        if (out_arg) *out_arg = v;
        char buf[64];
        snprintf(buf, sizeof buf, "[ftx] run ring set to %u", v);
        ftx_push(ftx, buf);
        return FTX_CMD_RING;
    }
    if (strcmp(word, "steps") == 0) {
        uint32_t v = 0;
        if (ftx_parse_uint32(p, &v) != 0 || v == 0) {
            ftx_push(ftx, "[ftx] usage: steps <N>  (N > 0)");
            return FTX_CMD_INVALID;
        }
        if (out_arg) *out_arg = v;
        char buf[64];
        snprintf(buf, sizeof buf, "[ftx] step budget set to %u", v);
        ftx_push(ftx, buf);
        return FTX_CMD_STEPS;
    }

    if (strcmp(word, "load") == 0) {
        char path[256] = {0};
        ftx_take_word(p, path, sizeof path, &p);
        if (!path[0]) {
            ftx_push(ftx, "[ftx] usage: load <hexfile> [addr]");
            return FTX_CMD_INVALID;
        }
        uint32_t addr = 0;
        if (*p) {
            if (ftx_parse_hex32(p, &addr) != 0) {
                ftx_push(ftx, "[ftx] usage: load <hexfile> [addr]");
                return FTX_CMD_INVALID;
            }
        }
        if (out_arg) *out_arg = addr;
        if (cmds && cmds->load_hex) {
            if (cmds->load_hex(cmds->user, path, addr)) {
                char buf[128];
                snprintf(buf, sizeof buf, "[ftx] loaded %s at 0x%08X", path, addr);
                ftx_push(ftx, buf);
                return FTX_CMD_LOAD;
            } else {
                ftx_push_tagged(ftx, "", "ftx");
                ftx_push(ftx, "[ftx_ERR] failed to load");
                return FTX_CMD_INVALID;
            }
        } else {
            ftx_push_tagged(ftx, "", "ftx");
            ftx_push(ftx, "[ftx_ERR] load not available");
            return FTX_CMD_INVALID;
        }
    }

    if (strcmp(word, "init") == 0) {
        if (cmds && cmds->init_device) {
            if (cmds->init_device(cmds->user)) {
                ftx_push(ftx, "[ftx] init device issued");
                return FTX_CMD_INIT;
            } else {
                ftx_push_tagged(ftx, "", "ftx");
                ftx_push(ftx, "[ftx_ERR] init device failed");
                return FTX_CMD_INVALID;
            }
        } else {
            ftx_push_tagged(ftx, "", "ftx");
            ftx_push(ftx, "[ftx_ERR] init not available");
            return FTX_CMD_INVALID;
        }
    }

    if (strcmp(word, "state") == 0) {
        ftx_push_tagged(ftx, "", "ftx");
        ftx_push(ftx, "[ftx] state dump requested (emulator handles detail)");
        return FTX_CMD_STATE;
    }
    if (strcmp(word, "regs") == 0) {
        ftx_push_tagged(ftx, "", "ftx");
        ftx_push(ftx, "[ftx] register dump requested (emulator handles detail)");
        return FTX_CMD_REGS;
    }
    if (strcmp(word, "mem") == 0) {
        uint32_t addr = 0;
        if (ftx_parse_hex32(p, &addr) != 0) {
            ftx_push(ftx, "[ftx] usage: mem <addr> [words]");
            return FTX_CMD_INVALID;
        }
        uint32_t words = 16;
        const char *after_addr = p;
        char tmpw[128];
        const char *tmpw_next = NULL;
        ftx_take_word(after_addr, tmpw, sizeof tmpw, &tmpw_next);
        if (tmpw[0]) {
            if (ftx_parse_uint32(tmpw, &words) != 0 || words == 0) {
                ftx_push(ftx, "[ftx] usage: mem <addr> [words]");
                return FTX_CMD_INVALID;
            }
        }
        if (out_arg) *out_arg = addr;
        if (out_arg2) *out_arg2 = words;
        char buf[128];
        snprintf(buf, sizeof buf, "[ftx] memory dump requested at 0x%08X, %u words", addr, words);
        ftx_push(ftx, buf);
        return FTX_CMD_MEM;
    }

    {
        char buf[128];
        snprintf(buf, sizeof buf, "[ftx_ERR] unknown command: %s", word);
        ftx_push(ftx, buf);
        ftx_push(ftx, "type help for available commands");
        return FTX_CMD_INVALID;
    }
}

/* ---------------------------------------------------------------------------
 * Pump: called repeatedly from the run loop.
 * --------------------------------------------------------------------------- */

/* Public accessors for the command the prompt most recently submitted.
 * These are the supported way for the run loop to read the dispatched command;
 * direct access to ftx->ready_cmd etc. is not part of the API. */
enum ftx_cmd ftx_last_cmd(ftx_t *ftx) {
    if (!ftx) return FTX_CMD_INVALID;
    return ftx->ready_cmd;
}
uint32_t ftx_last_arg(ftx_t *ftx) {
    if (!ftx) return 0;
    return ftx->ready_arg;
}
uint32_t ftx_last_arg2(ftx_t *ftx) {
    if (!ftx) return 0;
    return ftx->ready_arg2;
}
bool ftx_dispatch_ready(ftx_t *ftx) {
    if (!ftx) return false;
    return ftx->ready_to_dispatch;
}
void ftx_dispatch_consume(ftx_t *ftx) {
    if (!ftx) return;
    ftx->ready_to_dispatch = false;
    ftx->ready_cmd = FTX_CMD_INVALID;
}

enum ftx_run_ret ftx_pump(ftx_t *ftx, void *sys, uint32_t step_budget,
                          bool halted, ftx_continue_cb continue_cb,
                          ftx_void_cb halted_cb) {
    fprintf(stderr, "[FTX_PUMP_ENTER] capture_active=%d halted=%d log_fp=%p win_prompt=%p\n",
            ftx ? (int)ftx->capture_active : -1, halted, ftx ? ftx->log_fp : NULL, ftx ? ftx->win_prompt : NULL);
    (void)sys;
    (void)step_budget;
    (void)halted;
    (void)continue_cb;
    (void)halted_cb;

    if (!ftx) { fprintf(stderr, "[FTX_PUMP] quit (no ftx)\n"); return FTX_RUN_QUIT; }
    if (!ftx->capture_active) { fprintf(stderr, "[FTX_PUMP] pause\n"); return FTX_RUN_PAUSE; }

    fprintf(stderr, "[FTX_PUMP] about to wgetch win_prompt=%p\n", ftx->win_prompt);
    {
        int ch = wgetch(ftx->win_prompt);
        fprintf(stderr, "[FTX_PUMP] wgetch returned 0x%02x (win_prompt=%p)\n", ch, ftx->win_prompt);
        if (ch == ERR) {
            ftx_render(ftx);
            fprintf(stderr, "[FTX_PUMP] ERR->render done, log_fp=%p\n", ftx->log_fp);
            return FTX_RUN_AGAIN;
        }

        /* Any other key: dispatch interactive editing. */
        fprintf(stderr, "[FTX_PUMP] key=0x%02x (win_prompt=%p)\n", ch, ftx->win_prompt);

        if (ch == 27 || ch == 3) {
            ftx_prompt_reset_input(ftx);
            ftx_render(ftx);
            fprintf(stderr, "[FTX_PUMP] esc->render done\n");
            return FTX_RUN_AGAIN;
        }

        if (ch == '\n' || ch == KEY_ENTER) {
            char submitted[FTX_LINE_CAP];
            memcpy(submitted, ftx->prompt_input, ftx->prompt_len + 1);
            enum ftx_cmd cmd = ftx_dispatch(ftx, submitted, &ftx->cmds, &ftx->ready_arg, &ftx->ready_arg2);
            ftx->ready_to_dispatch = true;
            ftx->ready_cmd = cmd;
            ftx_prompt_reset_input(ftx);
            fprintf(stderr, "[FTX_PUMP] enter dispatched cmd=%d\n", (int)cmd);

            if (cmd == FTX_CMD_QUIT) { fprintf(stderr, "[FTX_PUMP] quit\n"); return FTX_RUN_QUIT; }
            fprintf(stderr, "[FTX_PUMP] returning CMD\n");
            return FTX_RUN_CMD;
        }

        if (ch == KEY_LEFT)  { ftx_prompt_move_left(ftx); }
        else if (ch == KEY_RIGHT) { ftx_prompt_move_right(ftx); }
        else if (ch == KEY_HOME)  { ftx_prompt_move_home(ftx); }
        else if (ch == KEY_END)   { ftx_prompt_move_end(ftx); }
        else if (ch == KEY_DC || ch == '\177') { ftx_prompt_delete_after(ftx); }
        else if (ch == KEY_BACKSPACE || ch == 127 || ch == 8) { ftx_prompt_delete_before(ftx); }
        else if (ch == '\t') {
            if (ftx->prompt_pos < FTX_LINE_CAP - 1) {
                ftx_prompt_insert_char(ftx, ' ');
            }
        } else if (ch >= 32 && ch < 127) {
            ftx_prompt_insert_char(ftx, (char)ch);
        }

        ftx_render(ftx);
        fprintf(stderr, "[FTX_PUMP] otherkey=0x%02x render, log_fp=%p\n", ch, ftx->log_fp);
        return FTX_RUN_AGAIN;
    }
}

/* ---------------------------------------------------------------------------
 * ftx vararg output: format into the ring, line by line.
 * --------------------------------------------------------------------------- */

struct ftx_printf_ctx {
    ftx_t *ftx;
    char  buf[FTX_LINE_CAP];
    size_t pos;
};

static void ftx_printf_flush_line(struct ftx_printf_ctx *ctx) {
    if (!ctx || ctx->pos == 0) return;
    ctx->buf[ctx->pos] = '\0';
    ftx_push(ctx->ftx, ctx->buf);
    ctx->pos = 0;
}

static void ftx_printf_putc(struct ftx_printf_ctx *ctx, char c) {
    if (!ctx) return;
    if (ctx->pos >= FTX_LINE_CAP - 1) { ftx_printf_flush_line(ctx); }
    if (c == '\n') { ftx_printf_flush_line(ctx); return; }
    ctx->buf[ctx->pos++] = c;
}

int ftx_vprintf(ftx_t *ftx, const char *fmt, va_list ap) {
    if (!ftx || !fmt) {
        if (!ftx) {
            va_list ap_copy; va_copy(ap_copy, ap);
            int r = vfprintf(stderr, fmt, ap_copy); va_end(ap_copy); return r;
        }
        return -1;
    }
    struct ftx_printf_ctx ctx = { .ftx = ftx, .pos = 0 };
    va_list ap_copy; va_copy(ap_copy, ap);
    int n = vsnprintf(ctx.buf, FTX_LINE_CAP, fmt, ap_copy); va_end(ap_copy);
    if (n < 0) return -1;
    if ((size_t)n >= FTX_LINE_CAP) {
        for (size_t i = 0; i < FTX_LINE_CAP - 1; i++) ftx_printf_putc(&ctx, ctx.buf[i]);
        ftx_printf_flush_line(&ctx); return n;
    }
    for (int i = 0; i < n; i++) ftx_printf_putc(&ctx, ctx.buf[i]);
    ftx_printf_flush_line(&ctx); return n;
}

int ftx_printf(ftx_t *ftx, const char *fmt, ...) {
    if (!ftx) return -1;
    va_list ap; va_start(ap, fmt); int r = ftx_vprintf(ftx, fmt, ap); va_end(ap); return r;
}

/* ---------------------------------------------------------------------------
 * fopencookie write callback: route stdio bytes into ftx line-by-line.
 * --------------------------------------------------------------------------- */

struct ftx_stdio_cookie {
    ftx_t *ftx;
    char  line[FTX_LINE_CAP];
    size_t pos;
};

static ssize_t ftx_stdio_write(void *cookie, const char *buf, size_t count) {
    struct ftx_stdio_cookie *c = (struct ftx_stdio_cookie *)cookie;
    if (!c || !c->ftx || !buf) return -1;
    for (size_t i = 0; i < count; i++) {
        char ch = buf[i];
        if (ch == '\n') {
            c->line[c->pos] = '\0';
            const char *tag = NULL; bool tagged = false;
            ftx_extract_tag(c->line, &tag, &tagged);
            int color = tagged ? ftx_tag_color_for(tag) : FTX_TAG_COLOR_DEFAULT;
            ftx_ring_put(c->ftx, c->line, color, tagged);
            c->pos = 0; continue;
        }
        if (ch == '\r') continue;
        if (c->pos >= FTX_LINE_CAP - 1) {
            c->line[c->pos] = '\0';
            const char *tag2 = NULL; bool tagged2 = false;
            ftx_extract_tag(c->line, &tag2, &tagged2);
            int color2 = tagged2 ? ftx_tag_color_for(tag2) : FTX_TAG_COLOR_DEFAULT;
            ftx_ring_put(c->ftx, c->line, color2, tagged2);
            c->pos = 0;
        }
        c->line[c->pos++] = ch;
    }
    return (ssize_t)count;
}

static int ftx_stdio_close(void *cookie) {
    struct ftx_stdio_cookie *c = (struct ftx_stdio_cookie *)cookie;
    if (!c) return 0;
    if (c->pos > 0) { c->line[c->pos] = '\0'; if (c->ftx) ftx_push(c->ftx, c->line); }
    free(c); return 0;
}

int ftx_install_stdio(ftx_t *ftx) {
    if (!ftx) return -1;
    FILE *real_out = fdopen(dup(STDOUT_FILENO), "w");
    FILE *real_err = fdopen(dup(STDERR_FILENO), "w");
    if (!real_out || !real_err) {
        if (real_out) fclose(real_out);
        if (real_err) fclose(real_err);
        return -1;
    }
    struct ftx_stdio_cookie *out_cookie = calloc(1, sizeof(*out_cookie));
    struct ftx_stdio_cookie *err_cookie = calloc(1, sizeof(*err_cookie));
    if (!out_cookie || !err_cookie) {
        free(out_cookie); free(err_cookie);
        fclose(real_out); fclose(real_err);
        return -1;
    }
    out_cookie->ftx = ftx; err_cookie->ftx = ftx;
    FILE *ftx_out = fopencookie(out_cookie, "w", (cookie_io_functions_t){.write = ftx_stdio_write, .close = ftx_stdio_close});
    FILE *ftx_err = fopencookie(err_cookie, "w", (cookie_io_functions_t){.write = ftx_stdio_write, .close = ftx_stdio_close});
    if (!ftx_out || !ftx_err) {
        if (ftx_out) fclose(ftx_out);
        if (ftx_err) fclose(ftx_err);
        fclose(real_out); fclose(real_err);
        free(out_cookie); free(err_cookie);
        return -1;
    }
    ftx->saved_stdout_file = real_out; ftx->saved_stderr_file = real_err;
    ftx->ftx_out_cookie = out_cookie; ftx->ftx_err_cookie = err_cookie;
    fclose(stdout); fclose(stderr); stdout = ftx_out; stderr = ftx_err;
    ftx->capture_active = true;
    return 0;
}

void ftx_restore_stdio(ftx_t *ftx) {
    if (!ftx) return;
    if (ftx->saved_stdout_file) { fclose(stdout); stdout = ftx->saved_stdout_file; ftx->saved_stdout_file = NULL; }
    if (ftx->saved_stderr_file) { fclose(stderr); stderr = ftx->saved_stderr_file; ftx->saved_stderr_file = NULL; }
    ftx->ftx_out_cookie = NULL; ftx->ftx_err_cookie = NULL;
}