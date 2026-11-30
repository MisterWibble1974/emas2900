#include <stdlib.h>
#include "include/vme.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>

static int g_stdin_configured = 0;
static int g_stdin_saved_flags = -1;

/* EBCDIC (CP037) <-> ASCII translation for the GPC character set.
 *
 * EBCDIC_TRANSLATE_UNMAPPED is returned for code points that have no ASCII
 * equivalent. It is deliberately not 0x00, so that a genuine NUL (EBCDIC 0x00
 * maps to ASCII 0x00) can still cross the terminal. */
#define EBCDIC_TRANSLATE_UNMAPPED 0xFF

/* Both directions are generated from one CP037 table and are exact inverses
 * over the printable range; 0xFF marks a code point with no counterpart.
 * Hand-editing either table independently is how '-' ended up encoding as
 * ')' — regenerate both together if the set ever changes. */
static const uint8_t ebcdic_to_ascii[256] = {
    /* 0x00 */ 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x09, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x0B, 0x0C, 0x0D, 0xFF, 0xFF,
    /* 0x10 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x0A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x1B, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0x20 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x0A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0x30 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0x40 */ 0x20, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x2E, 0x3C, 0x28, 0x2B, 0x7C,
    /* 0x50 */ 0x26, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x21, 0x24, 0x2A, 0x29, 0x3B, 0x5E,
    /* 0x60 */ 0x2D, 0x2F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x2C, 0x25, 0x5F, 0x3E, 0x3F,
    /* 0x70 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x60, 0x3A, 0x23, 0x40, 0x27, 0x3D, 0x22,
    /* 0x80 */ 0xFF, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0x90 */ 0xFF, 0x6A, 0x6B, 0x6C, 0x6D, 0x6E, 0x6F, 0x70, 0x71, 0x72, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xA0 */ 0xFF, 0x7E, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0xFF, 0xFF, 0xFF, 0x5B, 0xFF, 0xFF,
    /* 0xB0 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x5D, 0xFF, 0xFF,
    /* 0xC0 */ 0x7B, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xD0 */ 0x7D, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x50, 0x51, 0x52, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xE0 */ 0x5C, 0xFF, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xF0 */ 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
};

static const uint8_t ascii_to_ebcdic[256] = {
    /* 0x00 */ 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x05, 0x25, 0xFF, 0xFF, 0x0D, 0xFF, 0xFF,
    /* 0x10 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x1B, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0x20 */ 0x40, 0x5A, 0x7F, 0x7B, 0x5B, 0x6C, 0x50, 0x7D, 0x4D, 0x5D, 0x5C, 0x4E, 0x6B, 0x60, 0x4B, 0x61,
    /* 0x30 */ 0xF0, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0x7A, 0x5E, 0x4C, 0x7E, 0x6E, 0x6F,
    /* 0x40 */ 0x7C, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xD1, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6,
    /* 0x50 */ 0xD7, 0xD8, 0xD9, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xAD, 0xE0, 0xBD, 0x5F, 0x6D,
    /* 0x60 */ 0x79, 0x81, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x91, 0x92, 0x93, 0x94, 0x95, 0x96,
    /* 0x70 */ 0x97, 0x98, 0x99, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xC0, 0x4F, 0xD0, 0xA1, 0x07,
    /* 0x80 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0x90 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xA0 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xB0 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xC0 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xD0 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xE0 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* 0xF0 */ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
};

/* Translate one EBCDIC character for display. Unmapped code points become
 * '?' so the terminal never emits a raw 0xFF byte. */
char gpc_ebcdic_to_ascii(uint8_t ebcdic) {
    uint8_t a = ebcdic_to_ascii[ebcdic];
    if (a == EBCDIC_TRANSLATE_UNMAPPED) return '?';
    return (char)a;
}

/* Translate one ASCII character received from a terminal into EBCDIC.
 * Control characters the GPC cannot represent fall back to EBCDIC space. */
uint8_t gpc_ascii_to_ebcdic(uint8_t ascii) {
    uint8_t e = ascii_to_ebcdic[ascii];
    return (e == EBCDIC_TRANSLATE_UNMAPPED) ? 0x40 : e;
}

typedef struct {
    uint8_t cmd;
    uint8_t data;
    uint64_t target_beat;
    bool active;
} gpc_pending_tx_t;

static gpc_pending_tx_t gpc_pending_tx;

void gpc_net_init(system_t *sys, uint16_t port) {
    sys->gpc.server_fd = -1;
    sys->gpc.client_fd = -1;
    sys->gpc.tcp_port = port;
    memset(&gpc_pending_tx, 0, sizeof(gpc_pending_tx));

    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        printf("[GPC_NET_ERR] Failed to create socket\n");
        return;
    }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    fcntl(server_fd, F_SETFL, O_NONBLOCK);

    struct sockaddr_in address;
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    uint16_t active_port = port;
    int bound = -1;
    for (int retry = 0; retry < 5; retry++) {
        address.sin_port = htons(active_port);
        if (bind(server_fd, (struct sockaddr *)&address, sizeof(address)) == 0) {
            bound = 0;
            break;
        }
        active_port++;
    }

    if (bound < 0) {
        printf("[GPC_NET_ERR] Bind failed on ports %u-%u\n", port, active_port - 1);
        close(server_fd);
        return;
    }
    sys->gpc.tcp_port = active_port;

    if (listen(server_fd, 3) < 0) {
        printf("[GPC_NET_ERR] Listen failed\n");
        close(server_fd);
        return;
    }

    sys->gpc.server_fd = server_fd;
    sys->gpc.net_active = true;
    printf("[GPC_NET] TCP Terminal Controller active. Listening on telnet/tcp port %u\n", sys->gpc.tcp_port);
}

void gpc_net_poll(system_t *sys) {
    if (!sys->gpc.net_active || sys->gpc.server_fd < 0) return;

    /* `input = stdin` gives standard input to the operator console (cpu.c, gpc_host_poll): leave it alone here. */
    const bool oper_stdin = strcmp(sys->config.oper_input, "stdin") == 0;

    if (!oper_stdin && !g_stdin_configured) {
        g_stdin_saved_flags = fcntl(STDIN_FILENO, F_GETFL);
        fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);
        g_stdin_configured = 1;
    }

    /* Check for incoming TCP terminal client connections */
    if (sys->gpc.client_fd < 0) {
        struct sockaddr_in client_addr;
        socklen_t addrlen = sizeof(client_addr);
        int client_fd = accept(sys->gpc.server_fd, (struct sockaddr *)&client_addr, &addrlen);
        if (client_fd >= 0) {
            fcntl(client_fd, F_SETFL, O_NONBLOCK);
            sys->gpc.client_fd = client_fd;
            printf("[GPC_NET] Terminal Client Connected on TCP Socket %d!\n", client_fd);
            const char *welcome = "\r\n--- ICL 2900 Series 39 Terminal Controller ---\r\nReady.\r\n";
            send(client_fd, welcome, strlen(welcome), 0);
        }
    }

    /* Read from stdin as built-in terminal if no TCP client */
    if (sys->gpc.client_fd < 0 && !oper_stdin) {
        uint8_t buf[64];
        ssize_t bytes_read = read(STDIN_FILENO, buf, sizeof(buf));
        if (bytes_read > 0) {
            for (ssize_t i = 0; i < bytes_read; i++) {
                uint8_t ch = buf[i];
                uint8_t ebcdic = gpc_ascii_to_ebcdic(ch);
                printf("[GPC_CONSOLE] Received stdin ASCII '%c' 0x%02X -> EBCDIC 0x%02X\n", ch, ch, ebcdic);
                uint8_t next_head = (sys->gpc.rx_head + 1) % sizeof(sys->gpc.rx_fifo);
                if (next_head != sys->gpc.rx_tail) {
                    sys->gpc.rx_fifo[sys->gpc.rx_head] = ebcdic;
                    sys->gpc.rx_head = next_head;
                }
            }
            sys->gpc.sr |= GPC_SR_INT_PEND;
            cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
        }
    } else if (sys->gpc.client_fd >= 0) {
        /* Read incoming characters from connected TCP terminal client */
        uint8_t buf[64];
        ssize_t bytes_read = recv(sys->gpc.client_fd, buf, sizeof(buf), 0);
        if (bytes_read > 0) {
            for (ssize_t i = 0; i < bytes_read; i++) {
                uint8_t ch = buf[i];
                uint8_t ebcdic = gpc_ascii_to_ebcdic(ch);
                printf("[GPC_NET] Received ASCII '%c' 0x%02X -> EBCDIC 0x%02X\n", ch, ch, ebcdic);
                uint8_t next_head = (sys->gpc.rx_head + 1) % sizeof(sys->gpc.rx_fifo);
                if (next_head != sys->gpc.rx_tail) {
                    sys->gpc.rx_fifo[sys->gpc.rx_head] = ebcdic;
                    sys->gpc.rx_head = next_head;
                }
            }
            sys->gpc.sr |= GPC_SR_INT_PEND;
            cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
        } else if (bytes_read == 0 || (bytes_read < 0 && errno != EWOULDBLOCK && errno != EAGAIN)) {
            printf("[GPC_NET] Terminal Client Disconnected.\n");
            close(sys->gpc.client_fd);
            sys->gpc.client_fd = -1;
        }
    }
}

void gpc_net_shutdown(system_t *sys) {
    if (sys->gpc.client_fd >= 0) {
        close(sys->gpc.client_fd);
        sys->gpc.client_fd = -1;
    }
    if (sys->gpc.server_fd >= 0) {
        close(sys->gpc.server_fd);
        sys->gpc.server_fd = -1;
    }
    if (g_stdin_configured && g_stdin_saved_flags >= 0) {
        fcntl(STDIN_FILENO, F_SETFL, g_stdin_saved_flags);
        g_stdin_configured = 0;
    }
    sys->gpc.net_active = false;
    printf("[GPC_NET] Terminal Controller network server shut down.\n");
}

void gpc_init(system_t *sys, uint16_t port) {
    memset(&sys->gpc, 0, sizeof(sys->gpc));
    sys->gpc.server_fd = -1;
    sys->gpc.client_fd = -1;
    sys->gpc.sr = 0x8800;
    gpc_net_init(sys, port);
    printf("[GPC] Console Stream Proxy Initialized (Port 0, Trunk 0).\n");
}

void gpc_write_register(system_t *sys, uint32_t offset, uint32_t val) {
    if (offset == 0x00) {
        sys->gpc.ccr = (uint16_t)val;
        uint8_t cmd = sys->gpc.ccr & 0xFF;
        printf("[GPC @ Beat %lu] CCR write offset=0x%02X val=0x%04X cmd=0x%02X data_pending=0x%02X\n", sys->master_beats, offset, val, cmd, sys->gpc.data & 0xFF);
        if (cmd == GPC_CMD_WRITE_CHAR) {
            uint8_t ebcdic_char = (uint8_t)(sys->gpc.data & 0xFF);
            char ascii_char = gpc_ebcdic_to_ascii(ebcdic_char);
            printf("[GPC] Write char EBCDIC 0x%02X -> ASCII '%c'\n", ebcdic_char, ascii_char);
            /* Output locally to stdout */
            putchar(ascii_char);
            fflush(stdout);
            /* Broadcast to connected TCP terminal client if active */
            if (sys->gpc.client_fd >= 0) {
                send(sys->gpc.client_fd, &ascii_char, 1, 0);
            }
            sys->gpc.sr |= (GPC_SR_RDY | GPC_SR_TX_READY);
        } else if (cmd == GPC_CMD_CLEAR_SCR) {
            printf("\033[H\033[J");
            fflush(stdout);
            if (sys->gpc.client_fd >= 0) {
                const char *cls = "\033[H\033[J";
                send(sys->gpc.client_fd, cls, strlen(cls), 0);
            }
        }
    } else if (offset == 0x04) {
        sys->gpc.data = val;
        printf("[GPC @ Beat %lu] DATA write offset=0x%02X val=0x%08X\n", sys->master_beats, offset, val);
    }
}

static void gpc_complete_tx(system_t *sys) {
    gpc_pending_tx.active = false;
    sys->gpc.sr |= GPC_SR_TX_READY;
    printf("[GPC] Async TX complete at beat %lu\n", sys->master_beats);
}

void gpc_schedule_tx(system_t *sys, uint8_t data) {
    uint64_t delay = 32;
    if (delay < 2) delay = 2;
    gpc_pending_tx.target_beat = sys->master_beats + delay;
    gpc_pending_tx.data = data;
    gpc_pending_tx.active = true;
    sys->gpc.sr &= ~GPC_SR_TX_READY;
}

void gpc_process_pending(system_t *sys) {
    if (!gpc_pending_tx.active) return;
    if ((int64_t)(sys->master_beats - gpc_pending_tx.target_beat) < 0) return;
    char ascii_char = gpc_ebcdic_to_ascii(gpc_pending_tx.data);
    putchar(ascii_char);
    fflush(stdout);
    if (sys->gpc.client_fd >= 0) {
        send(sys->gpc.client_fd, &ascii_char, 1, 0);
    }
    gpc_complete_tx(sys);
}

uint32_t gpc_read_register(system_t *sys, uint32_t offset) {
    gpc_net_poll(sys);
    if (offset == 0x02) return sys->gpc.sr;
    if (offset == 0x04) {
        if (sys->gpc.rx_tail != sys->gpc.rx_head) {
            uint8_t ebcdic = sys->gpc.rx_fifo[sys->gpc.rx_tail];
            sys->gpc.rx_tail = (sys->gpc.rx_tail + 1) % sizeof(sys->gpc.rx_fifo);
            if (sys->gpc.rx_tail == sys->gpc.rx_head) {
                sys->gpc.sr &= ~GPC_SR_INT_PEND;
            }
            return ebcdic;
        }
        return sys->gpc.data;
    }
    return 0;
}
