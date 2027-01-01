/* SPDX-License-Identifier: MIT */
#ifndef AR_RC_UART_H
#define AR_RC_UART_H
#include "ar_rc.h"

/* SBUS on the radio chip's UART1, polled: 100000 baud, 8E2. The line's
 * inversion is the board's. Registers and setup order are stock's (18.21.7
 * air image: UART init 0x218160, interface construction 0x210f00). */
struct ar_rc_uart_ops { uint32_t (*read)(uint32_t address); void (*write)(uint32_t address, uint32_t value); };
struct ar_rc_uart {
	uint8_t on, bytes[25], used, skip;              /* coming in; skip: until the next pause */
	uint8_t out[25], out_used, next[25], next_valid; /* going out */
	uint32_t divisor, heard_us, frames_out, errors;
	struct ar_rc in;
};
/* -95: a clock setting stock does not use either; the UART stays off. */
int ar_rc_uart_start(struct ar_rc_uart *uart, const struct ar_rc_uart_ops *ops);
/* Takes what came in, puts out what is due. At least once a millisecond. */
void ar_rc_uart_poll(struct ar_rc_uart *uart, const struct ar_rc_uart_ops *ops, uint32_t now_us, uint32_t now_ms);
/* A whole frame goes out, after the one going out now; the newest one wins. */
void ar_rc_uart_send(struct ar_rc_uart *uart, const uint8_t frame[25]);
#endif
