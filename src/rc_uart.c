/* SPDX-License-Identifier: MIT */
/* SBUS on UART1, a 16550 with a status register. See ar_rc_uart.h. */
#include "ar_rc_uart.h"
#include <string.h>

#define UART UINT32_C(0x01502000)
#define DATA (UART + 0)
#define INTERRUPTS (UART + 4)
#define FIFO (UART + 8)
#define LINE (UART + 0xc)
#define MODEM (UART + 0x10)
#define LINE_STATUS (UART + 0x14)
#define STATUS (UART + 0x7c)            /* bit 1: room to send, bit 3: received */
#define RESET UINT32_C(0x01a00004)
#define CLOCK_SELECT UINT32_C(0x0a104004)
#define PIN_MUX UINT32_C(0x0a10a02c)    /* bank A, a nibble a pin */
#define BAUD 100000u
/* A frame's bytes follow each other every 120 us; frames are 4 ms apart. */
#define GAP_US 2000u

int ar_rc_uart_start(struct ar_rc_uart *uart, const struct ar_rc_uart_ops *ops)
{
	static const uint32_t sources[5] = {40000000, 400000000, 150000000, 100000000, 300000000};
	memset(uart, 0, sizeof *uart);
	uint32_t clock = ops->read(CLOCK_SELECT);
	if (clock & 0x80000000) { clock >>= 16; }
	unsigned source = clock >> 8 & 7, divider = clock & 127;
	if (source >= 5 || !divider) { return -95; }
	uint32_t tenths = sources[source] / divider * 10 / BAUD / 16;
	uart->divisor = tenths / 10 + (tenths % 10 > 4);
	if (!uart->divisor || uart->divisor > 0xffff) { return -95; }
	ops->write(RESET, ~UINT32_C(2));
	ops->write(INTERRUPTS, 0);
	ops->write(FIFO, 0x37);
	ops->write(LINE, 0x80);
	ops->write(DATA, uart->divisor & 255); ops->write(INTERRUPTS, uart->divisor >> 8);
	ops->write(MODEM, 0);
	ops->write(LINE, 0x1f);             /* 8 bits, even, 2 stop */
	ops->write(INTERRUPTS, 0);
	/* Functions 0x9a and 0x99 on A1 and A2. */
	ops->write(PIN_MUX, (ops->read(PIN_MUX) & ~UINT32_C(0xff0)) | 0x330);
	uart->on = 1;
	return 0;
}

void ar_rc_uart_poll(struct ar_rc_uart *uart, const struct ar_rc_uart_ops *ops, uint32_t now_us, uint32_t now_ms)
{
	if (!uart->on) { return; }
	for (unsigned i = 0; i < 64 && ops->read(STATUS) & 8; i++) {
		/* SBUS has no checksum: only the pause tells where a frame begins. */
		if (now_us - uart->heard_us > GAP_US) { uart->errors += uart->used > 0; uart->used = uart->skip = 0; }
		unsigned bad = ops->read(LINE_STATUS) & 0x1e;
		uint8_t byte = (uint8_t)ops->read(DATA);
		uart->heard_us = now_us;
		if (uart->skip) { continue; }
		if (bad) { uart->used = 0; uart->skip = 1; uart->errors++; continue; }
		uart->bytes[uart->used++] = byte;
		if (uart->used < sizeof uart->bytes) { continue; }
		uint32_t frames = uart->in.frames;
		ar_rc_feed(&uart->in, uart->bytes, sizeof uart->bytes, now_ms);
		uart->in.used = 0; uart->used = 0; uart->skip = 1; uart->errors += uart->in.frames == frames;
	}
	for (unsigned i = 0; i < 64 && (uart->out_used || uart->next_valid) && ops->read(STATUS) & 2; i++) {
		if (!uart->out_used) {
			memcpy(uart->out, uart->next, sizeof uart->out); uart->next_valid = 0;
		}
		ops->write(DATA, uart->out[uart->out_used++]);
		if (uart->out_used == sizeof uart->out) { uart->out_used = 0; uart->frames_out++; }
	}
}

void ar_rc_uart_send(struct ar_rc_uart *uart, const uint8_t frame[25])
{
	memcpy(uart->next, frame, sizeof uart->next); uart->next_valid = 1;
}
