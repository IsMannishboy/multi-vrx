/* SPDX-License-Identifier: MIT */
#ifndef AR_RC_H
#define AR_RC_H
#include <stddef.h>
#include <stdint.h>

/* The SBUS stream of a ground, and how far one that wants control is from the
 * one that has it. Channels are numbered from 1: 1 to 4 are the sticks in any
 * order, AR_RC_ARM_CHANNEL arms, the rest are switches. */
#define AR_RC_CHANNELS 16
#ifndef AR_RC_ARM_CHANNEL
#define AR_RC_ARM_CHANNEL 5
#endif
#define AR_RC_RANGE 1640            /* 172 to 1811, full travel */
#define AR_RC_STICK_LIMIT 164       /* 10% of it */
#define AR_RC_SWITCH_LIMIT 410      /* 25%: another position */
#define AR_RC_FRESH_MS 300

struct ar_rc {
	uint8_t bytes[25], used, valid, failsafe, frame[25];   /* frame: the last good one */
	uint16_t channels[AR_RC_CHANNELS];
	uint32_t at_ms, frames, skipped;
};
enum ar_rc_fault { AR_RC_NONE_SENT = 1, AR_RC_FAILSAFE = 2, AR_RC_ARM = 4, AR_RC_STICK = 8, AR_RC_SWITCH = 16 };
/* faults: a set. channel and difference (% of travel) are those of the one
 * that matters most: arming, else the stick furthest off, else the switch. */
struct ar_rc_check { uint8_t faults, channel, difference; };
/* Stream bytes, split anywhere; 25 that are a frame are taken as that. */
void ar_rc_feed(struct ar_rc *rc, const uint8_t *data, size_t length, uint32_t now_ms);
/* `other` against `active`. No fresh control from the active ground: nothing
 * to compare with, no fault. */
struct ar_rc_check ar_rc_compare(const struct ar_rc *active, const struct ar_rc *other, uint32_t now_ms);
#endif
