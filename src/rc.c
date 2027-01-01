/* SPDX-License-Identifier: MIT */
/* SBUS frames and the comparison of two grounds' control. See ar_rc.h. */
#include "ar_rc.h"
#include <string.h>

static int footer(uint8_t byte) { return !byte || (byte & 0xcf) == 4; }   /* SBUS, SBUS2 */

static void take(struct ar_rc *rc, uint32_t now_ms)
{
	for (unsigned i = 0; i < AR_RC_CHANNELS; i++) {
		unsigned bit = i * 11, at = 1 + bit / 8;
		uint32_t word = rc->bytes[at] | (uint32_t)rc->bytes[at + 1] << 8 | (uint32_t)rc->bytes[at + 2] << 16;
		rc->channels[i] = word >> (bit % 8) & 0x7ff;
	}
	rc->failsafe = rc->bytes[23] >> 3 & 1;
	memcpy(rc->frame, rc->bytes, sizeof rc->frame);
	rc->valid = 1; rc->at_ms = now_ms; rc->frames++;
}

void ar_rc_feed(struct ar_rc *rc, const uint8_t *data, size_t length, uint32_t now_ms)
{
	if (length == sizeof rc->bytes && data[0] == 0x0f && footer(data[24])) {
		memcpy(rc->bytes, data, length); take(rc, now_ms); rc->used = 0; return;
	}
	while (length--) {
		rc->bytes[rc->used++] = *data++;
		if (rc->used == sizeof rc->bytes && rc->bytes[0] == 0x0f && footer(rc->bytes[24])) { take(rc, now_ms); rc->used = 0; continue; }
		/* Not a frame here: on to the next byte that may begin one. */
		while (rc->used && (rc->bytes[0] != 0x0f || rc->used == sizeof rc->bytes)) {
			const uint8_t *next = memchr(rc->bytes + 1, 0x0f, rc->used - 1u);
			unsigned skip = next ? (unsigned)(next - rc->bytes) : rc->used;
			rc->used = (uint8_t)(rc->used - skip); rc->skipped += skip;
			memmove(rc->bytes, rc->bytes + skip, rc->used);
		}
	}
}

static int fresh(const struct ar_rc *rc, uint32_t now_ms) { return rc->valid && now_ms - rc->at_ms < AR_RC_FRESH_MS; }

struct ar_rc_check ar_rc_compare(const struct ar_rc *active, const struct ar_rc *other, uint32_t now_ms)
{
	struct ar_rc_check check = {0};
	if (!fresh(active, now_ms) || active->failsafe) { return check; }
	if (!fresh(other, now_ms)) { check.faults = AR_RC_NONE_SENT; return check; }
	if (other->failsafe) { check.faults = AR_RC_FAILSAFE; return check; }
	unsigned most = 0, rank = 0;
	for (unsigned i = 0; i < AR_RC_CHANNELS; i++) {
		int signed_difference = (int)other->channels[i] - active->channels[i];
		unsigned difference = (unsigned)(signed_difference < 0 ? -signed_difference : signed_difference);
		unsigned stick = i < 4, arm = i + 1 == AR_RC_ARM_CHANNEL, own = arm ? 3 : stick ? 2 : 1;
		if (difference <= (stick ? AR_RC_STICK_LIMIT : AR_RC_SWITCH_LIMIT)) { continue; }
		check.faults |= arm ? AR_RC_ARM : stick ? AR_RC_STICK : AR_RC_SWITCH;
		if (own < rank || (own == rank && difference <= most)) { continue; }
		rank = own; most = difference; check.channel = (uint8_t)(i + 1);
		check.difference = (uint8_t)(difference >= AR_RC_RANGE ? 100 : difference * 100 / AR_RC_RANGE);
	}
	return check;
}
