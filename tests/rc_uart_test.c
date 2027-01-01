/* SPDX-License-Identifier: MIT */
#include "ar_rc_uart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* The UART: what was written in order, bytes waiting, room to send. */
static uint32_t clock_select, mux = 0x12345678, writes[32][2];
static unsigned count, waiting, at, room, sent;
static uint8_t fifo[256], errors[256], line[256];
static uint32_t rd(uint32_t address)
{
	switch (address) {
	case 0x0a104004: return clock_select;
	case 0x0a10a02c: return mux;
	case 0x0150207c: return (at < waiting ? 8u : 0) | (room ? 2u : 0);
	case 0x01502014: return errors[at];
	case 0x01502000: assert(at < waiting); return fifo[at++];
	}
	assert(0); return 0;
}
static void wr(uint32_t address, uint32_t value)
{
	if (address == 0x01502000 && room) { assert(value < 256); line[sent++] = (uint8_t)value; room--; return; }
	assert(count < 32); writes[count][0] = address; writes[count++][1] = value;
}
static const struct ar_rc_uart_ops ops = {rd, wr};
static struct ar_rc_uart u;
static uint32_t us;
static void come(const uint8_t *bytes, unsigned n) { at = waiting = 0; memcpy(fifo, bytes, n); memset(errors, 0, sizeof errors); waiting = n; }
static void step(uint32_t by) { us += by; ar_rc_uart_poll(&u, &ops, us, us / 1000); }

int main(void)
{
	/* Stock's order; 400 MHz from either half of the clock select. */
	static const uint32_t order[][2] = {{0x01a00004, ~2u}, {0x01502004, 0}, {0x01502008, 0x37}, {0x0150200c, 0x80}, {0x01502000, 250},
		{0x01502004, 0}, {0x01502010, 0}, {0x0150200c, 0x1f}, {0x01502004, 0}, {0x0a10a02c, 0x12345338}};
	for (unsigned half = 0; half < 2; half++) {
		clock_select = half ? 0x91010000 : 0x1101; count = 0;
		assert(!ar_rc_uart_start(&u, &ops) && u.on && count == 10 && !memcmp(writes, order, sizeof order));
	}
	clock_select = 0x0001; assert(!ar_rc_uart_start(&u, &ops) && u.divisor == 25);
	static const uint32_t bad[] = {0x0100, 0x0501, 0x0701, 0x0140};   /* no divider, no such source; the last is too slow */
	for (unsigned i = 0; i < 3; i++) { clock_select = bad[i]; count = 0; assert(ar_rc_uart_start(&u, &ops) == -95 && !u.on && !count); ar_rc_uart_poll(&u, &ops, 0, 0); }
	clock_select = 0x1101; assert(!ar_rc_uart_start(&u, &ops)); us = 0xfffff000;   /* and past the timer's end */

	/* A frame that holds the start byte all over, in any pieces. */
	uint8_t f[25]; memset(f, 0x0f, sizeof f); f[23] = 0; f[24] = 0;
	for (unsigned cut = 1; cut < 25; cut++) {
		uint32_t frames = u.in.frames;
		step(4000); come(f, cut); step(500); come(f + cut, 25 - cut); assert(u.in.frames == frames); step(500);
		assert(u.in.frames == frames + 1 && !memcmp(u.in.frame, f, 25));
	}
	assert(!u.errors);
	/* Switched on in the middle of one: nothing until the next pause, though
	 * these 25 bytes look like a frame too. */
	uint8_t shifted[40]; memcpy(shifted, f + 8, 17); memcpy(shifted + 17, f, 23);
	uint32_t frames = u.in.frames;
	step(4000); come(shifted, 17); step(1000); step(4000); come(f, 25); step(1000); assert(u.in.frames == frames + 1 && u.errors == 1);
	/* More bytes than a frame, and a bad byte: that much is thrown away. */
	step(4000); come(f, 25); memcpy(fifo + 25, f, 25); waiting = 50; step(1000); assert(u.in.frames == frames + 2);
	step(4000); come(f, 25); errors[12] = 4; step(1000); assert(u.in.frames == frames + 2 && u.errors == 2);
	step(4000); come(f, 25); fifo[0] = 0; step(1000); assert(u.in.frames == frames + 2 && u.errors == 3);
	step(4000); come(f, 25); step(1000); assert(u.in.frames == frames + 3);

	/* Out: whole frames only, the newest next, nothing by itself. */
	uint8_t a[25], b[25], c[25]; memset(a, 1, 25); memset(b, 2, 25); memset(c, 3, 25);
	room = 200; step(1000); assert(!sent); room = 0;
	ar_rc_uart_send(&u, a); step(100); assert(!sent); room = 16; step(100); assert(sent == 16);
	ar_rc_uart_send(&u, b); ar_rc_uart_send(&u, c); room = 16; step(1000); assert(sent == 32); room = 100; step(1000);
	assert(sent == 50 && u.frames_out == 2 && !memcmp(line, a, 25) && !memcmp(line + 25, c, 25));
	step(1000); step(100000); assert(sent == 50);
	puts("SBUS UART passed");
	return 0;
}
