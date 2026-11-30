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
#define QUEUE_LEN    64u

static uint32_t queue[QUEUE_LEN][6];
static unsigned head, tail;
static bool attention_pending;
static unsigned unanswered;           /* polls since asking: a completion on the stream can overwrite the attention */
#define ASK_AGAIN 100u

static uint16_t host_stream[LINES];                 /* the mainframe's number for each connected line */
static bool     enabled[LINES];
static struct { uint8_t b[IN_MAX]; uint32_t n; } input[LINES];      /* waiting for the mainframe to read */
/* An output line is a circular buffer in the mainframe: its size, how far we have read, how far it has filled. */
static struct { uint32_t size, taken, filled, prompt; bool waiting; } output[LINES];  /* waiting: for it to drain */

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
    queue[tail][0] = w0;
    queue[tail][1] = w1;
    tail = next;
}

/* Send bytes up an input line: keep them, and ask the mainframe to read. */
static void send_input(unsigned line, const uint8_t *b, uint32_t n)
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
    if (line >= LINES) return;
    if (code == CODE_CONNECT) {
        host_stream[line] = (uint16_t)w[5];
        queue_message((w[5] & 0xFFFFu) << 16 | CODE_CONNECT, 0u);
    } else if (code == CODE_ENABLE) {
        enabled[line] = true;
        output[line].size = (w[5] & 0xFFFFu) + 1u;
        output[line].taken = output[line].filled = 0u;
        output[line].waiting = false;
        output[line].prompt = 0u;
        queue_message((uint32_t)host_stream[line] << 16 | CODE_ENABLE, 0u);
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
        input[line].n = 0u;
        output[line].size = 0u;
        queue_message((uint32_t)host_stream[line] << 16 | CODE_DISCONNECT, 0u);
        if (line >= TERM(0) && line < TERM(DEVICES) && !(line & 1u) && active[(line - TERM(0)) / 2u]) {
            const unsigned dev = (line - TERM(0)) / 2u;
            active[dev] = stopping[dev] = false;
            to_controller('E', dev, NULL, 0u);
        }
    } else if (code == 0u && (host_stream[line] & 1u) && enabled[line]) {   /* output: "filled the buffer to here" */
        output[line].filled = w[1] % output[line].size;
        output[line].prompt = 0u;                                    /* new output overwrites it */
        if (w[2] != 0xFFFFFFFFu) output[line].waiting = true;        /* the trigger position; -1 = none */
        if (output[line].filled != output[line].taken) queue_message((uint32_t)host_stream[line] << 16 | CODE_WANT, 0u);
        output_drained(line);
    } else if (code == 0u && line >= TERM(0) && line < TERM(DEVICES) && !(line & 1u) && enabled[line + 1u]) {
        /* Input request.  The prompt is in the output buffer, from the filled position to the one in word 1.  It is
         * not part of the output stream (what comes next is written over it): read it but take nothing. */
        const unsigned o = line + 1u;
        const uint32_t n = (w[1] % output[o].size + output[o].size - output[o].filled) % output[o].size;
        if (n > 0u && n <= FRAME_MAX) {
            output[o].prompt = n;
            if (output[o].taken == output[o].filled) queue_message((uint32_t)host_stream[o] << 16 | CODE_WANT, 0u);
        }
    }
}

uint32_t fep_from_host(int line, const uint8_t *buf, uint32_t len)
{
    if (line == FEP_CONTROL_OUT) {
        for (uint32_t i = 0; i + MSG_BYTES <= len; i += MSG_BYTES) control_message(buf + i);
        return len;
    }
    if (line < 0 || line >= (int)LINES || !output[line].size) return 0u;
    const uint32_t due = (output[line].filled + output[line].size - output[line].taken) % output[line].size;
    if (due == 0u && output[line].prompt) {
        if (len > output[line].prompt) len = output[line].prompt;
        output[line].prompt = 0u;
        if (line > (int)TERM(0) && line < (int)TERM(DEVICES) && (line & 1))
            to_controller('O', ((unsigned)line - TERM(0)) / 2u, buf, len);
        return 0u;
    }
    if (len > due) len = due;
    output[line].taken = (output[line].taken + len) % output[line].size;
    if (line == 3) director_output(buf, len);
    else if (line > (int)TERM(0) && line < (int)TERM(DEVICES) && (line & 1))
        to_controller('O', ((unsigned)line - TERM(0)) / 2u, buf, len);
    output_drained((unsigned)line);
    if (output[line].taken != output[line].filled || output[line].prompt)
        queue_message((uint32_t)host_stream[line] << 16 | CODE_WANT, 0u);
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
