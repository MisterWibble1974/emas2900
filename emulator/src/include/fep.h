/* The front end processor (EMAS "mk1 FE"), as the mainframe sees it: one GPC stream carrying numbered lines.
 * Protocol read from the host side, EMAS supervisor comms61s `mk1 fe adaptor`. */
#ifndef FEP_H
#define FEP_H
#include <stdbool.h>
#include <stdint.h>

#define FEP_CONTROL_OUT  (-1)     /* mainframe -> front end: 24-byte control messages */
#define FEP_CONTROL_IN   (-2)     /* front end -> mainframe, read after an attention */
#define FEP_MAX_TRANSFER 4096u

/* The mainframe wrote len bytes to a line: returns how many the front end took.  On a data line that is only as far
 * as the mainframe had said it had filled its buffer. */
uint32_t fep_from_host(int line, const uint8_t *buf, uint32_t len, bool *end);
/* The mainframe is reading a line with room for `room` bytes: returns how many were put in buf.  *end is set when
 * that is the end of a message (the host then tells the line's owner). */
uint32_t fep_to_host(int line, uint8_t *buf, uint32_t room, bool *end);
/* True when the front end has something to say and has not yet asked for attention; fep_attention_sent() then. */
bool fep_wants_attention(void);
void fep_attention_sent(void);
/* Serve the TCP line to the workstation controller (VME_FEP_PORT); call it often.  See fep.c for the frames. */
void fep_net_poll(void);
/* Listen for the workstation controller (tools/wsc.py) on this local TCP port. */
void fep_listen_on(int port);

#endif
