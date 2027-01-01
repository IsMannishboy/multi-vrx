/* SPDX-License-Identifier: MIT */
#include "ar_rc.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void frame(uint8_t out[25], const uint16_t channels[16], unsigned flags, uint8_t end)
{
	memset(out, 0, 25); out[0] = 0x0f; out[23] = (uint8_t)flags; out[24] = end;
	for (unsigned bit = 0; bit < 176; bit++) { out[1 + bit / 8] |= (uint8_t)((channels[bit / 11] >> (bit % 11) & 1) << (bit % 8)); }
}
int main(void)
{
	uint16_t a[16], b[16]; uint8_t f[25], g[25]; struct ar_rc x = {0}, y = {0}; struct ar_rc_check c;
	for (unsigned i = 0; i < 16; i++) { a[i] = (uint16_t)(172 + i * 100); }
	a[3] = 0x0f; a[6] = 0x7ff; memcpy(b, a, sizeof b); frame(f, a, 0, 0);

	/* Every split, and from the middle of a frame on. */
	for (unsigned cut = 0; cut <= 25; cut++) {
		memset(&x, 0, sizeof x); ar_rc_feed(&x, f, cut, 1); assert(x.valid == (cut == 25)); ar_rc_feed(&x, f + cut, 25 - cut, 2);
		assert(x.frames == 1 && !memcmp(x.channels, a, sizeof a) && !x.skipped);
		memset(&x, 0, sizeof x); ar_rc_feed(&x, f + cut, 25 - cut, 1);
		for (unsigned i = 0; i < 4; i++) { ar_rc_feed(&x, f, 25, 3); }
		assert(x.frames >= 3 && !memcmp(x.channels, a, sizeof a));
	}
	static const uint8_t ends[] = {0, 4, 0x14, 0x24, 0x34, 1, 0x44, 0xff};
	for (unsigned i = 0; i < 8; i++) { memset(&x, 0, sizeof x); frame(g, a, 0, ends[i]); ar_rc_feed(&x, g, 25, 1); assert(x.valid == (i < 5)); }

	/* Nobody to compare with; nothing sent; too old; failsafe. */
	memset(&x, 0, sizeof x); uint32_t now = 0xffffffff; c = ar_rc_compare(&x, &y, now); assert(!c.faults);
	ar_rc_feed(&x, f, 25, now); c = ar_rc_compare(&x, &y, now + 299); assert(c.faults == AR_RC_NONE_SENT && !c.channel);
	c = ar_rc_compare(&x, &y, now + 300); assert(!c.faults);
	frame(g, b, 8, 0); ar_rc_feed(&y, g, 25, now); c = ar_rc_compare(&x, &y, now); assert(c.faults == AR_RC_FAILSAFE);
	c = ar_rc_compare(&y, &x, now); assert(!c.faults);

	/* Each channel at its limit and past it, either way. */
	for (unsigned i = 0; i < 16; i++) {
		unsigned limit = i < 4 ? AR_RC_STICK_LIMIT : AR_RC_SWITCH_LIMIT, fault = i < 4 ? AR_RC_STICK : i == 4 ? AR_RC_ARM : AR_RC_SWITCH;
		for (unsigned way = 0; way < 2; way++) {
			for (unsigned i2 = 0; i2 < 16; i2++) { a[i2] = b[i2] = 992; }
			b[i] = (uint16_t)(way ? 992 - limit : 992 + limit); frame(f, a, 0, 0); frame(g, b, 0, 0);
			ar_rc_feed(&x, f, 25, now); ar_rc_feed(&y, g, 25, now); c = ar_rc_compare(&x, &y, now); assert(!c.faults && !c.channel);
			b[i] = (uint16_t)(way ? b[i] - 1 : b[i] + 1); frame(g, b, 0, 0); ar_rc_feed(&y, g, 25, now); c = ar_rc_compare(&x, &y, now);
			assert(c.faults == fault && c.channel == i + 1 && c.difference == (i < 4 ? 10 : 25));
		}
	}
	/* Several at once: arming is named, then the stick furthest off. */
	for (unsigned i = 0; i < 16; i++) { a[i] = 172; b[i] = 1811; } b[1] = 800; b[2] = 2047; a[4] = 1811; b[4] = 172;
	frame(f, a, 0, 0); frame(g, b, 0, 0); ar_rc_feed(&x, f, 25, now); ar_rc_feed(&y, g, 25, now); c = ar_rc_compare(&x, &y, now);
	assert(c.faults == (AR_RC_ARM | AR_RC_STICK | AR_RC_SWITCH) && c.channel == 5 && c.difference == 99);
	b[4] = 1811; frame(g, b, 0, 0); ar_rc_feed(&y, g, 25, now); c = ar_rc_compare(&x, &y, now);
	assert(c.faults == (AR_RC_STICK | AR_RC_SWITCH) && c.channel == 3 && c.difference == 100);
	puts("SBUS stream and control comparison passed");
	return 0;
}
