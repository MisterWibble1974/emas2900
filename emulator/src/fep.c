/* Front end processor.  See include/fep.h.
 *
 * A control message is six big-endian words.  Mainframe -> front end: word 0 = external line << 16 | the code to
 * reply with; word 1 = stream state << 24 | mode << 16 | length; for a connect (code 13) word 5 is the mainframe's
 * own stream number.  Front end -> mainframe: word 0 = the mainframe's stream number << 16 | code, then five words
 * (comms61s: word 1 is the status, 0 = successful).  Line -1 in word 0 is the idle message sent every 15 seconds. */
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "fep.h"

#define MSG_BYTES    24u
#define CODE_CONNECT 13u
#define CODE_ENABLE  15u
#define CODE_DISABLE 16u
#define CODE_DISCONNECT 17u
#define CODE_WANT    10u          /* front end -> mainframe: "transfer requested" */
#define LINES        64u          /* control lines 2-9; terminal n (even, 16 up) uses lines n and n+1 */
#define IN_MAX       512u
#define FTP_IN_CONTROL  6u
#define FTP_OUT_CONTROL 7u
#define FTP_DATA_LINE0  48u                 /* FTP call n (pair reference n) uses lines 48+2(n-1) and 49+2(n-1) */
#define QUEUE_LEN    64u

static uint32_t queue[QUEUE_LEN][6];
static uint8_t queue_line[QUEUE_LEN];           /* for a request to read a line's output: the line, else 0 */
static unsigned head, tail;
static bool attention_pending;
static unsigned unanswered;           /* polls since asking: a completion on the stream can overwrite the attention */
#define ASK_AGAIN 100u

static uint16_t host_stream[LINES];                 /* the mainframe's number for each connected line */
static bool     enabled[LINES];
static struct { uint8_t b[IN_MAX]; uint32_t n; } input[LINES];      /* waiting for the mainframe to read */
/* An output line is a circular buffer in the mainframe: its size, how far we have read, how far it has filled. */
static struct { uint32_t size, taken, filled, prompt, shown; bool waiting, moved; } output[LINES];  /* waiting: for it to drain */

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

static void queue_message(uint32_t w0, uint32_t w1)
{
    const unsigned next = (tail + 1u) % QUEUE_LEN;
    if (next == head) { fprintf(stderr, "[FEP] control queue full\n"); return; }
    memset(queue[tail], 0, sizeof queue[tail]);
    queue_line[tail] = 0u;
    queue[tail][0] = w0;
    queue[tail][1] = w1;
    tail = next;
}

/* Send bytes up an input line: keep them, and ask the mainframe to read. */
static struct { uint8_t b[IN_MAX]; uint32_t n; } held[LINES];       /* FTP data not yet delivered: one piece per enable */

static void raw_input(unsigned line, const uint8_t *b, uint32_t n);

/* FTRANS enables its input after it sends, and wants each transfer control code (00 4x yy) in a block of its own. */
static void deliver_held(unsigned line)
{
    uint32_t k = held[line].n >= 3u && held[line].b[0] == 0u && (held[line].b[1] & 0xF0u) == 0x40u ? 3u : 0u;
    if (!k) {                                   /* data go with the control code that ends them (the end of a block flags a TCC) */
        for (k = 1u; k < held[line].n && !(held[line].b[k] == 0u && k + 1u < held[line].n && (held[line].b[k + 1u] & 0xF0u) == 0x40u); k++) ;
        k = k + 3u <= held[line].n ? k + 3u : held[line].n;
    }
    uint8_t piece[IN_MAX];
    memcpy(piece, held[line].b, k);
    memmove(held[line].b, held[line].b + k, held[line].n - k);
    held[line].n -= k;
    if (getenv("VME_FEP_TRACE")) fprintf(stderr, "[FEP] deliver %u bytes on line %u, %u left\n", k, line, held[line].n);
    raw_input(line, piece, k);
}

/* Ask the mainframe to write a line's output.  A terminal's request is completed as it is sent (fep_to_host). */
static void want_output(unsigned line)
{
    const unsigned at = tail;
    queue_message((uint32_t)host_stream[line] << 16 | CODE_WANT, 0u);
    if (tail != at && line >= 16u && line < 48u) queue_line[at] = (uint8_t)line;
}

static void send_input(unsigned line, const uint8_t *b, uint32_t n)
{
    if (line >= FTP_DATA_LINE0 && line < LINES && n <= IN_MAX - held[line].n) {
        memcpy(held[line].b + held[line].n, b, n);
        held[line].n += n;
        if (enabled[line] && input[line].n == 0u) deliver_held(line);
        return;
    }
    raw_input(line, b, n);
}

static void raw_input(unsigned line, const uint8_t *b, uint32_t n)
{
    if (line >= LINES || !enabled[line] || n > IN_MAX - input[line].n) { fprintf(stderr, "[FEP] line %u cannot take input\n", line); return; }
    memcpy(input[line].b + input[line].n, b, n);
    input[line].n += n;
    queue_message((uint32_t)host_stream[line] << 16 | CODE_WANT, 0u);
}

/* The line to a workstation controller: one TCP connection (loopback, port VME_FEP_PORT) carrying up to DEVICES
 * terminals.  Every frame is: type, device, payload length (two bytes, big-endian), payload.
 *   controller -> front end:  'L' log on (user, NUL, password)  'I' a line of input  'Q' end the session
 *                             'K' interrupt (one letter: the INT:x of a terminal)
 *   front end -> controller:  'R' log on reply (code, text)     'O' output           'E' the session has ended
 * Device d is the mainframe's terminal 16 + 2d: that line is its input, the next its output.  A log on and its reply
 * go over the control lines 2 and 3 in the Director's format (c04xop, INPUT MESSAGE FROM FEP). */
#define DEVICES   16u
#define TERM(d)   (16u + 2u * (d))
#define FRAME_MAX 256u

static int listener = -1, controller = -1;
static uint8_t from_wsc[4u + FRAME_MAX];
static uint32_t from_wsc_n;
static bool active[DEVICES];                 /* logging on or logged on */
static bool stopping[DEVICES];               /* to be sent INT:Y as soon as its line is enabled */

static void drop_controller(void);

static void to_controller(char type, unsigned dev, const uint8_t *b, uint32_t n)
{
    if (controller < 0) return;
    uint8_t f[4u + FEP_MAX_TRANSFER];
    if (n > FEP_MAX_TRANSFER) n = FEP_MAX_TRANSFER;
    f[0] = (uint8_t)type; f[1] = (uint8_t)dev; f[2] = (uint8_t)(n >> 8); f[3] = (uint8_t)n;
    if (n) memcpy(f + 4, b, n);
    /* A controller that does not keep up loses the line rather than stalling the machine. */
    if (send(controller, f, 4u + n, MSG_NOSIGNAL) != (ssize_t)(4u + n)) drop_controller();
}

/* A terminal's INT:x: a message with code 0 on the input line goes to the process's asynchronous service, and word 2
 * is a count of 1 and the letter (b04cont, POST ACT(1)). */
static void interrupt(unsigned line, uint8_t letter)
{
    const unsigned next = (tail + 1u) % QUEUE_LEN;
    if (next == head) { fprintf(stderr, "[FEP] control queue full\n"); return; }
    memset(queue[tail], 0, sizeof queue[tail]);
    queue_line[tail] = 0u;
    queue[tail][0] = (uint32_t)host_stream[line] << 16;
    queue[tail][2] = 0x01000000u | (uint32_t)letter << 16;
    tail = next;
}

/* INT:Y is what a front end sends to force a log off (total0302ls); used when the line to a terminal is lost. */
static void end_session(unsigned dev)
{
    if (!active[dev]) return;
    if (enabled[TERM(dev)]) interrupt(TERM(dev), 'Y');
    else stopping[dev] = true;
}

static void drop_controller(void)
{
    if (controller < 0) return;
    close(controller);
    controller = -1;
    from_wsc_n = 0u;
    fprintf(stderr, "[FEP] controller gone\n");
    for (unsigned d = 0; d < DEVICES; d++) end_session(d);
}

static void log_on(unsigned dev, const uint8_t *b, uint32_t n)
{
    const uint8_t *nul = memchr(b, 0, n);
    const uint32_t user = nul ? (uint32_t)(nul - b) : 0u, pass = nul ? n - user - 1u : 0u;
    const char *why = !nul || user > 31u || pass > 31u ? "Bad log on request" :
                      !enabled[2] ? "The mainframe is not ready" : active[dev] ? "Device in use" : NULL;
    if (why) {
        uint8_t r[64] = { 255u };
        const size_t len = strlen(why);
        memcpy(r + 1, why, len);
        to_controller('R', dev, r, 1u + (uint32_t)len);
        return;
    }
    uint8_t m[128];
    uint32_t k = 1u;
    m[k++] = 1u; m[k++] = 0u; m[k++] = (uint8_t)TERM(dev);
    m[k++] = 2u; m[k++] = 'T'; m[k++] = (uint8_t)('A' + dev);                      /* ITADDR */
    m[k++] = (uint8_t)user; memcpy(m + k, b, user); k += user;
    m[k++] = (uint8_t)pass; memcpy(m + k, nul + 1, pass); k += pass;
    m[0] = (uint8_t)(k - 1u);
    active[dev] = true;
    send_input(2u, m, k);
}

static void from_controller(unsigned type, unsigned dev, const uint8_t *b, uint32_t n)
{
    if (dev >= DEVICES) return;
    if (type == 'L') log_on(dev, b, n);
    else if (type == 'Q') end_session(dev);
    else if (type == 'K' && n == 1u && active[dev] && enabled[TERM(dev)] && b[0] >= 'A' && b[0] <= 'Z') interrupt(TERM(dev), b[0]);
    else if (type == 'I' && active[dev] && enabled[TERM(dev)]) {
        uint8_t line[FRAME_MAX + 1u];
        memcpy(line, b, n);
        line[n] = '\n';
        send_input(TERM(dev), line, n + 1u);
    }
}

/* Control line 3 carries the Director's messages to the front end: collect them and pass on the log on replies. */
static void director_output(const uint8_t *b, uint32_t n)
{
    static uint8_t m[256];
    static uint32_t have;
    for (uint32_t i = 0; i < n; i++) {
        if (have == 0u && b[i] == 0u) continue;
        m[have++] = b[i];
        if (have < m[0] && have < sizeof m) continue;
        if (have >= 7u && m[1] == 1u) {                 /* len, 1, terminal (2), flag, code, counted text */
            const unsigned term = (unsigned)m[2] << 8 | m[3];
            if (term >= TERM(0) && term < TERM(DEVICES) && !(term & 1u)) {
                const unsigned dev = (term - TERM(0)) / 2u;
                uint8_t r[256];
                uint32_t len = m[6];
                if (len > have - 7u) len = have - 7u;
                r[0] = m[5];
                memcpy(r + 1, m + 7, len);
                if (m[5] != 0u) active[dev] = false;    /* refused */
                to_controller('R', dev, r, 1u + len);
            }
        }
        have = 0u;
    }
}

static int listen_port;                      /* 0: no workstation controller */

void fep_listen_on(int port) { listen_port = port; }

void fep_net_poll(void)
{
    static bool started;
    if (!started) {
        started = true;
        if (listen_port <= 0) return;
        struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)listen_port),
                                 .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
        const int on = 1;
        listener = socket(AF_INET, SOCK_STREAM, 0);
        if (listener >= 0) setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
        if (listener < 0 || bind(listener, (struct sockaddr *)&a, sizeof a) || listen(listener, 1) ||
            fcntl(listener, F_SETFL, O_NONBLOCK)) {
            perror("[FEP] cannot listen");
            if (listener >= 0) close(listener);
            listener = -1;
            return;
        }
        fprintf(stderr, "[FEP] listening for a workstation controller on port %d\n", listen_port);
    }
    if (listener < 0) return;
    if (controller < 0) {
        controller = accept(listener, NULL, NULL);
        if (controller < 0) return;
        fcntl(controller, F_SETFL, O_NONBLOCK);
        fprintf(stderr, "[FEP] controller connected\n");
    }
    /* One frame per call at most, so the front end's queues cannot be flooded. */
    for (;;) {
        const uint32_t len = from_wsc_n >= 4u ? (uint32_t)from_wsc[2] << 8 | from_wsc[3] : 0u;
        if (len > FRAME_MAX) { drop_controller(); return; }
        const uint32_t want = from_wsc_n < 4u ? 4u : 4u + len;
        if (from_wsc_n >= 4u && from_wsc_n == want) {
            from_wsc_n = 0u;
            from_controller(from_wsc[0], from_wsc[1], from_wsc + 4, len);
            return;
        }
        const ssize_t got = recv(controller, from_wsc + from_wsc_n, want - from_wsc_n, 0);
        if (got > 0) { from_wsc_n += (uint32_t)got; continue; }
        if (got == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) drop_controller();
        return;
    }
}

/* The mainframe asked to be told when this output has gone (comms61s control msg6, its REQUEST OUTPUT with a
 * trigger): a message with code 0 goes to the line's owner, status 0, word 4 = how far we have read. */
static void output_drained(unsigned line)
{
    if (!output[line].waiting || output[line].taken != output[line].filled) return;
    const unsigned next = (tail + 1u) % QUEUE_LEN;
    if (next == head) { fprintf(stderr, "[FEP] control queue full\n"); return; }
    output[line].waiting = false;
    memset(queue[tail], 0, sizeof queue[tail]);
    queue_line[tail] = 0u;
    queue[tail][0] = (uint32_t)host_stream[line] << 16;
    queue[tail][4] = output[line].taken;
    tail = next;
}

static void control_message(const uint8_t *m)
{
    uint32_t w[6];
    for (unsigned i = 0; i < 6u; i++) w[i] = get32(m + 4u * i);
    if (w[0] == 0xFFFFFFFFu) return;                           /* idle */
    const unsigned line = w[0] >> 16, code = w[0] & 0xFFFFu;
    if (getenv("VME_FEP_TRACE") && line >= 4u && line != 16u + 2u * 0u && (line < 16u || line >= 48u))
        fprintf(stderr, "[FEP] control: line %u code %u words %08X %08X %08X %08X %08X\n", line, code, w[1], w[2], w[3], w[4], w[5]);
    if (line >= LINES) return;
    if (code == CODE_CONNECT) {
        host_stream[line] = (uint16_t)w[5];
        queue_message((w[5] & 0xFFFFu) << 16 | CODE_CONNECT, 0u);
    } else if (code == CODE_ENABLE) {
        enabled[line] = true;
        output[line].size = (w[5] & 0xFFFFu) + 1u;
        output[line].taken = output[line].filled = 0u;
        output[line].waiting = output[line].moved = false;
        output[line].prompt = output[line].shown = 0u;
        queue_message((uint32_t)host_stream[line] << 16 | CODE_ENABLE, 0u);
        if (held[line].n) deliver_held(line);
        /* FTRANS enables a data stream to send one command or block (mode X'40' data, X'50' untranslated data, X'60' command): the
         * buffer, as long as it is, is full already. */
        if (line >= FTP_DATA_LINE0 && (host_stream[line] & 1u) && (w[1] >> 20 & 0xFu) >= 4u && (w[1] >> 20 & 0xFu) <= 6u) {
            output[line].size = (w[5] & 0xFFFFu) + 2u;        /* the word is the length less one; a full buffer must not look empty */
            output[line].filled = (w[5] & 0xFFFFu) + 1u;
            queue_message((uint32_t)host_stream[line] << 16 | CODE_WANT, 0u);
        }
        if (line >= TERM(0) && line < TERM(DEVICES) && !(line & 1u) && stopping[(line - TERM(0)) / 2u]) {
            stopping[(line - TERM(0)) / 2u] = false;
            end_session((line - TERM(0)) / 2u);
        }
    } else if (code == CODE_DISABLE) {
        enabled[line] = false;
        input[line].n = 0u;
        queue_message((uint32_t)host_stream[line] << 16 | CODE_DISABLE, 0u);
    } else if (code == CODE_DISCONNECT) {
        enabled[line] = false;
        input[line].n = held[line].n = 0u;
        output[line].size = 0u;
        queue_message((uint32_t)host_stream[line] << 16 | CODE_DISCONNECT, 0u);
        if (line >= TERM(0) && line < TERM(DEVICES) && !(line & 1u) && active[(line - TERM(0)) / 2u]) {
            const unsigned dev = (line - TERM(0)) / 2u;
            active[dev] = stopping[dev] = false;
            to_controller('E', dev, NULL, 0u);
        }
    } else if (code == 0u && (host_stream[line] & 1u) && enabled[line]) {   /* output: "filled the buffer to here" */
        output[line].filled = w[1] % output[line].size;
        output[line].prompt = output[line].shown = 0u;               /* new output overwrites it */
        if (w[2] != 0xFFFFFFFFu) output[line].waiting = true;        /* the trigger position; -1 = none */
        if (output[line].filled != output[line].taken) want_output(line);
        output_drained(line);
    } else if (code == 0u && line >= TERM(0) && line < TERM(DEVICES) && !(line & 1u) && enabled[line + 1u]) {
        /* Input request.  The prompt is in the output buffer, from the filled position to the one in word 1.  It is
         * not part of the output stream (what comes next is written over it): read it but take nothing. */
        const unsigned o = line + 1u;
        const uint32_t n = (w[1] % output[o].size + output[o].size - output[o].filled) % output[o].size;
        if (n > 0u && n <= FRAME_MAX) {
            output[o].prompt = n;
            output[o].shown = 0u;
            if (output[o].taken == output[o].filled) want_output(o);
        }
    }
}

/* FTRANS's FTP control lines (ft12s FTP in/out control stream 6 and 7): it writes FTP messages on 7 and reads our replies on 6.
 * A message is a length byte (the index of its last byte), a type, a halfword pair reference, the in and out idents of the
 * data stream pair (halfwords), then the station address as a counted string at byte 8.  Type 1 (NSI) or 4 (TS) with a pair
 * reference is an allocate request: we answer with the same type, the same reference, and the numbers of two lines for
 * the call's data streams (an ident of 0 would refuse the call). */

#define MAX_CALLS 7u
static struct { uint8_t rec[512]; uint32_t have; uint8_t sub[64]; uint32_t nsub; unsigned phase; char name[64]; FILE *out; bool send; } ftp_call[MAX_CALLS];

static void ftp_control(const uint8_t *b, uint32_t n)
{
    static uint8_t m[256];
    static uint32_t have;
    for (uint32_t i = 0; i < n; i++) {
        if (have == 0u && b[i] == 0u) continue;
        m[have++] = b[i];
        if (have < (uint32_t)m[0] + 1u && have < sizeof m) continue;
        const unsigned type = m[1], pair = (unsigned)m[2] << 8 | m[3];
        if ((type == 1u || type == 4u) && pair >= 1u && pair <= (LINES - FTP_DATA_LINE0) / 2u) {
            const unsigned in = FTP_DATA_LINE0 + 2u * (pair - 1u), out = in + 1u;
            const uint8_t r[8] = { 7u, (uint8_t)type, m[2], m[3], 0u, (uint8_t)in, 0u, (uint8_t)out };
            fprintf(stderr, "[FEP] FTP allocate, pair %u: data lines %u and %u\n", pair, in, out);
            send_input(FTP_IN_CONTROL, r, sizeof r);
        } else if (type == 3u && pair >= 1u && pair <= (LINES - FTP_DATA_LINE0) / 2u) {      /* deallocate: the call is over */
            const uint8_t r[8] = { 7u, 3u, m[2], m[3], 0u, 0u, 0u, 0u };
            fprintf(stderr, "[FEP] FTP deallocate, pair %u\n", pair);
            ftp_call[pair - 1u] = (typeof(ftp_call[0])){ 0 };
            send_input(FTP_IN_CONTROL, r, sizeof r);
        } else
            fprintf(stderr, "[FEP] FTP message type %u, pair %u not handled\n", type, pair);
        have = 0u;
    }
}

/* The data lines of an FTP call.  FTRANS is the P station and we are the Q station (the receiver of a file, for now; the
 * file goes to $VME_FTP_DIR/<its name>).
 * Commands go in sub-records: a length byte (up to 63, X'80' on the last of a command), then that many bytes.  A command
 * is a type (SFT 4, GO 1, RPOS 2, RNEG 3, STOP 0, STOPACK 5), a parameter count and the parameters: an identifier, an
 * operator (X'20' bits: two bytes of value follow; X'30' strings: a counted string; X'80' monitor: the Q station says what
 * it chose), then the value.  After the SFT and its answer comes a GO; then the data, in its own mode. */

static void ftp_dump_command(const uint8_t *r, uint32_t n)
{
    static const char *const names[] = { "STOP", "GO", "RPOS", "RNEG", "SFT", "STOPACK" };
    if (n < 2u) { fprintf(stderr, "[FEP]   short command\n"); return; }
    fprintf(stderr, "[FEP]   %s, %u parameters\n", r[0] < 6u ? names[r[0]] : "?", r[1]);
    uint32_t i = 2u;
    for (unsigned k = 0; k < r[1] && i + 2u <= n; k++) {
        const unsigned id = r[i], op = r[i + 1u];
        i += 2u;
        if ((op & 0x70u) == 0x20u && i + 2u <= n) {
            fprintf(stderr, "[FEP]     %02X %02X bits %04X\n", id, op, (unsigned)r[i] << 8 | r[i + 1u]);
            i += 2u;
        } else if ((op & 0x70u) == 0x30u && i < n) {
            const unsigned l = r[i];
            fprintf(stderr, "[FEP]     %02X %02X string \"%.*s\"\n", id, op, (int)(i + 1u + l <= n ? l : n - i - 1u), r + i + 1u);
            i += 1u + l;
        } else
            fprintf(stderr, "[FEP]     %02X %02X (value not understood)\n", id, op);
    }
}

/* P receives: send the file $VME_FTP_DIR/<name> as SS, CS, the records, ES. */
static void ftp_send_file(unsigned call)
{
    const char *dir = getenv("VME_FTP_DIR");
    char path[256];
    snprintf(path, sizeof path, "%s/%s", dir ? dir : ".", ftp_call[call].name);
    FILE *f = fopen(path, "rb");
    fprintf(stderr, "[FEP] call %u: %s %s\n", call + 1u, f ? "reading" : "cannot read", path);
    static uint8_t buf[8192];
    uint32_t n = 0u;
    static const uint8_t ss[3] = { 0x00u, 0x40u, 0x00u }, cs[3] = { 0x00u, 0x42u, 0xC0u }, es[3] = { 0x00u, 0x43u, 0x00u };
    memcpy(buf, ss, 3u); memcpy(buf + 3, cs, 3u); n = 6u;
    char line[256];
    while (f && fgets(line, sizeof line, f) && n + 70u < sizeof buf) {
        size_t len = strlen(line);
        if (len && line[len - 1u] == '\n') len--;
        for (size_t i = 0;; ) {
            const size_t c = len - i > 63u ? 63u : len - i;
            const bool last = i + c >= len;
            buf[n++] = (uint8_t)(c | (last ? 0x80u : 0u));
            memcpy(buf + n, line + i, c); n += (uint32_t)c; i += c;
            if (last) break;
        }
    }
    if (f) fclose(f);
    memcpy(buf + n, es, 3u); n += 3u;
    send_input(FTP_DATA_LINE0 + 2u * call, buf, n);
}

static void ftp_command(unsigned call, const uint8_t *r, uint32_t n)
{
    unsigned *phase = &ftp_call[call].phase;
    fprintf(stderr, "[FEP] call %u command (phase %u):\n", call + 1u, *phase);
    ftp_dump_command(r, n);
    if (*phase == 0u && n >= 2u && r[0] == 4u) {                  /* SFT: agree, and say what we chose where P left a choice */
        uint8_t rpos[64] = { 0u, 0x02u, 0u };                       /* sub-record length, RPOS, parameter count */
        uint32_t k = 3u, i = 2u;
        for (unsigned q = 0; q < r[1] && i + 2u <= n; q++) {
            const unsigned id = r[i], op = r[i + 1u];
            i += 2u;
            if ((op & 0x70u) == 0x20u && i + 2u <= n) {
                const unsigned v = (unsigned)r[i] << 8 | r[i + 1u];
                i += 2u;
                if (id == 0x01u) ftp_call[call].send = (v & 0x8000u) != 0u;     /* mode bit X'8000': P wants to receive, so we send */
                if ((op & 0x80u) || (op & 7u) != 2u) {              /* a choice, or a request to be told */
                    unsigned pick = v;
                    if (id == 0x02u || id == 0x03u || id == 0x20u) pick = v & -v;      /* the lowest permitted */
                    if (id == 0x02u || id == 0x03u) pick = 1u;       /* ISO text, OSI text format */
                    rpos[k++] = (uint8_t)id; rpos[k++] = 0x22u; rpos[k++] = (uint8_t)(pick >> 8); rpos[k++] = (uint8_t)pick;
                    rpos[2]++;
                }
            } else if ((op & 0x70u) == 0x30u && i < n) {
                if (id == 0x40u) {                                   /* the file name: kept to the characters a host file may have */
                    unsigned m = 0u;
                    for (unsigned c = 0; c < r[i] && i + 1u + c < n && m < sizeof ftp_call[call].name - 1u; c++) {
                        const char ch = (char)r[i + 1u + c];
                        ftp_call[call].name[m++] = (ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
                                                    ch == '_' || ch == '-' ? ch : '_';
                    }
                    ftp_call[call].name[m] = '\0';
                }
                i += 1u + r[i];
            }
        }
        if (ftp_call[call].send) {                                  /* P wants a file: refuse it if there is none */
            const char *dir = getenv("VME_FTP_DIR");
            char path[256];
            snprintf(path, sizeof path, "%s/%s", dir ? dir : ".", ftp_call[call].name);
            FILE *f = fopen(path, "rb");
            if (f) fclose(f);
            else {
                fprintf(stderr, "[FEP] call %u: no file %s: RNEG\n", call + 1u, path);
                const uint8_t rneg[7] = { 0x86u, 0x03u, 0x01u, 0x0Fu, 0x22u, 0x10u, 0x02u };   /* RNEG, one parameter: status X'1002' (rejected attribute) */
                send_input(FTP_DATA_LINE0 + 2u * call, rneg, sizeof rneg);
                *phase = 1u;
                return;
            }
        }
        rpos[0] = (uint8_t)(0x80u | (k - 1u));
        send_input(FTP_DATA_LINE0 + 2u * call, rpos, k);
        *phase = 1u;
    } else if (*phase == 1u && n >= 2u && r[0] == 1u) {
        if (ftp_call[call].send) { ftp_send_file(call); *phase = 6u; }
        else *phase = 2u;                                           /* GO: the data follow */
    } else if (n >= 2u && r[0] == 0u) {                             /* STOP: acknowledge it with the same status */
        uint8_t ack[16] = { 0u, 0x05u, 0x01u };
        uint32_t k = 3u;
        for (uint32_t i = 2u; i + 4u <= n && k + 4u <= sizeof ack; i++)
            if (r[i] == 0x0Fu && r[i + 1u] == 0x22u) { memcpy(ack + k, r + i, 4u); k += 4u; break; }
        if (k == 3u) { ack[2] = 0u; }
        ack[0] = (uint8_t)(0x80u | (k - 1u));
        send_input(FTP_DATA_LINE0 + 2u * call, ack, k);
        *phase = 4u;
    }
}

static void ftp_data(unsigned call, const uint8_t *b, uint32_t n)
{
    if (ftp_call[call].phase == 2u) {
        fprintf(stderr, "[FEP] call %u data, %u bytes\n", call + 1u, n);
        uint32_t end = n;
        if (n >= 3u && b[n - 3u] == 0u && (b[n - 2u] & 0xF0u) == 0x40u) end = n - 3u;     /* a transfer control code at the end */
        if (!ftp_call[call].out) {
            const char *dir = getenv("VME_FTP_DIR");
            char path[256];
            snprintf(path, sizeof path, "%s/%s", dir ? dir : ".", ftp_call[call].name[0] ? ftp_call[call].name : "FTPFILE");
            ftp_call[call].out = fopen(path, "wb");
            fprintf(stderr, "[FEP] call %u: %s %s\n", call + 1u, ftp_call[call].out ? "writing" : "cannot write", path);
        }
        for (uint32_t i = 0; i < end;) {                            /* sub-records of text: a length, X'80' at the end of a record */
            const uint32_t len = b[i] & 0x3Fu, eor = b[i] & 0x80u;
            i++;
            if (ftp_call[call].out) {
                fwrite(b + i, 1, i + len <= end ? len : end - i, ftp_call[call].out);
                if (eor) fputc('\n', ftp_call[call].out);
            }
            i += len;
        }
        if (end < n && (b[n - 2u] & 0x0Fu) == 3u) {                  /* ES: the end of the data; we say it arrived */
            if (ftp_call[call].out) { fclose(ftp_call[call].out); ftp_call[call].out = NULL; }
            const uint8_t er[3] = { 0x00u, 0x47u, 0x00u };
            send_input(FTP_DATA_LINE0 + 2u * call, er, sizeof er);
            ftp_call[call].phase = 3u;
        }
        return;
    }
    if (ftp_call[call].phase == 6u && n == 3u && b[0] == 0u && (b[1] & 0xF0u) == 0x40u) return;     /* P's ER: the file has arrived */
    if (ftp_call[call].phase == 3u || ftp_call[call].phase == 4u) {
        /* after the data, FTRANS sends a STOP in command mode; fall through to read it */
    } else if (ftp_call[call].phase > 4u && ftp_call[call].phase != 6u) return;
    for (uint32_t i = 0; i < n; i++) {
        unsigned *have = (unsigned *)&ftp_call[call].have;
        if (ftp_call[call].nsub == 0u) { ftp_call[call].sub[0] = b[i]; ftp_call[call].nsub = 1u; }
        else ftp_call[call].sub[ftp_call[call].nsub++] = b[i];
        const uint32_t want = (ftp_call[call].sub[0] & 0x3Fu) + 1u;
        if (ftp_call[call].nsub < want) continue;
        if (*have + want - 1u <= sizeof ftp_call[call].rec) {
            memcpy(ftp_call[call].rec + *have, ftp_call[call].sub + 1, want - 1u);
            *have += want - 1u;
        }
        const bool last = ftp_call[call].sub[0] & 0x80u;
        ftp_call[call].nsub = 0u;
        if (last) {
            const uint32_t total = *have;
            *have = 0u;
            ftp_command(call, ftp_call[call].rec, total);
        }
    }
}

uint32_t fep_from_host(int line, const uint8_t *buf, uint32_t len, bool *end)
{
    *end = false;
    if (line == FEP_CONTROL_OUT) {
        for (uint32_t i = 0; i + MSG_BYTES <= len; i += MSG_BYTES) control_message(buf + i);
        return len;
    }
    if (line < 0 || line >= (int)LINES || !output[line].size) return 0u;
    const uint32_t due = (output[line].filled + output[line].size - output[line].taken) % output[line].size;
    if (due == 0u && output[line].prompt) {
        if (len > output[line].prompt) len = output[line].prompt;
        if (line > (int)TERM(0) && line < (int)TERM(DEVICES) && (line & 1)) {
            to_controller('O', ((unsigned)line - TERM(0)) / 2u, buf, len);
            output[line].prompt -= len;
            output[line].shown += len;
            if (output[line].prompt) {              /* the rest is past the end of the buffer (or page) */
                output[line].moved = true;
                want_output((unsigned)line);
            }
        } else
            output[line].prompt = 0u;
        return 0u;
    }
    if (len > due) len = due;
    if (getenv("VME_FEP_TRACE") && line != 3) {      /* what the mainframe writes on a control line */
        fprintf(stderr, "[FEP] line %d (host stream %u): %u bytes:", line, host_stream[line], len);
        for (uint32_t i = 0; i < len && i < 64u; i++) fprintf(stderr, " %02X", buf[i]);
        fputc('\n', stderr);
    }
    output[line].taken = (output[line].taken + len) % output[line].size;
    if (len) output[line].moved = false;            /* the mainframe's cursor is where ours is again */
    if (line == (int)FTP_OUT_CONTROL) ftp_control(buf, len);
    if (line >= (int)FTP_DATA_LINE0 && (line & 1) && (unsigned)(line - FTP_DATA_LINE0) / 2u < MAX_CALLS) ftp_data((unsigned)(line - FTP_DATA_LINE0) / 2u, buf, len);
    if (line == 3) director_output(buf, len);
    else if (line > (int)TERM(0) && line < (int)TERM(DEVICES) && (line & 1))
        to_controller('O', ((unsigned)line - TERM(0)) / 2u, buf, len);
    if (line >= (int)FTP_DATA_LINE0 && (line & 1) && output[line].taken == output[line].filled)
        *end = true;                              /* a whole command or block has gone: the sender is told (comms61s "y") */
    output_drained((unsigned)line);
    if (output[line].taken != output[line].filled || output[line].prompt) want_output((unsigned)line);
    return len;
}

uint32_t fep_to_host(int line, uint8_t *buf, uint32_t room, bool *end)
{
    *end = false;
    if (line != FEP_CONTROL_IN) {
        if (line < 0 || line >= (int)LINES) return 0u;
        const uint32_t n = input[line].n < room ? input[line].n : room;
        memcpy(buf, input[line].b, n);
        memmove(input[line].b, input[line].b + n, input[line].n - n);
        input[line].n -= n;
        *end = input[line].n == 0u;
        if (!*end)                  /* the mainframe's circular buffer ran out: ask again for the rest */
            queue_message((uint32_t)host_stream[line] << 16 | CODE_WANT, 0u);
        return n;
    }
    uint32_t n = 0u;
    while (head != tail && n + MSG_BYTES <= room) {
        /* Word 1 of a request for output says where in its circular buffer the mainframe is to read from (comms61s
         * `transfer requested`: stream_cursor = status&X'FFFF', unchanged when the word is zero).  Its cursor only moves
         * over bytes we take, and we take nothing of a prompt, so a prompt that ran over the end of the buffer was cut
         * off there: "Comm" with no "and:".  Only then is a position needed, to the rest and back again afterwards;
         * it is worked out now, not when the request was queued, so that it cannot be out of date. */
        const unsigned o = queue_line[head];
        if (o && output[o].moved)
            queue[head][1] = 0x10000u | (output[o].taken + output[o].shown) % output[o].size;
        for (unsigned i = 0; i < 6u; i++) put32(buf + n + 4u * i, queue[head][i]);
        n += MSG_BYTES;
        head = (head + 1u) % QUEUE_LEN;
    }
    attention_pending = false;
    return n;
}

bool fep_wants_attention(void)
{
    if (head == tail) return false;
    return !attention_pending || ++unanswered >= ASK_AGAIN;
}

void fep_attention_sent(void)
{
    attention_pending = true;
    unanswered = 0u;
}
