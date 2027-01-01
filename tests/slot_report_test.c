/* SPDX-License-Identifier: MIT */
#include "ar_slot_report.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
	struct ar_ap_config config = {.ground_count = 8, .timeout_ms = 1000};
	struct ar_ap ap[8]; struct ar_ap *const slots[8] = {&ap[0], &ap[1], &ap[2], &ap[3], &ap[4], &ap[5], &ap[6], &ap[7]};
#define a ap[0]
#define b ap[1]
	for (unsigned i = 0; i < 8; i++) { ar_ap_init(&ap[i], &config, (uint8_t)(1 + 30 * i)); ap[i].slot = (uint8_t)i; }
	b.hold_ms = 5000;
	struct ar_slot_quality q[8] = {0};
	struct ar_slot_report r, back;
	struct ar_slot_switch control; ar_slot_switch_init(&control);
	a.state = b.state = AR_AP_CONNECTED; a.ground[0] = 1; b.ground[0] = 2; b.connected_ms = 1000;
	ar_slot_quality_poll(&q[0], &a, 1000, 8000); ar_slot_quality_poll(&q[1], &b, 1000, 8000);

	/* Nothing before a window is full; then its mean, and a lost third. */
	for (unsigned i = 0; i < 40; i++) { ar_slot_quality_sample(&q[1], (uint16_t)(65000 + i), i < 4); }
	ar_slot_quality_poll(&q[1], &b, 1499, 8000);
	ar_slot_report_build(&r, q, slots, &control, 1499); assert(!r.slots[1].samples && r.slots[1].left == 46);
	ar_slot_quality_poll(&q[0], &a, 1500, 8000); ar_slot_quality_poll(&q[1], &b, 1500, 8000);
	ar_slot_report_build(&r, q, slots, &control, 1500);
	assert(r.frames == 62 && r.slots[1].samples == 40 && r.slots[1].errors == 4 && r.slots[1].snr == 65019);
	assert(!r.slots[0].samples && !r.slots[0].snr && r.slots[0].left == AR_SLOT_NO_LIMIT && r.slots[1].left == 45);

	/* A new ground in the slot never inherits them, polled or not. */
	b.ground[0] = 3; ar_slot_report_build(&r, q, slots, &control, 1501); assert(!r.slots[1].samples);
	ar_slot_quality_poll(&q[1], &b, 1501, 8000); b.ground[0] = 2;
	ar_slot_report_build(&r, q, slots, &control, 1501); assert(!r.slots[1].samples);

	/* Any number of grounds survives the trip, whoever is logging in. */
	struct ar_slot_report seen; memset(&seen, 0, sizeof seen);
	for (unsigned windows = 1; windows <= 8; windows++) {
		for (unsigned state = 0; state < 3; state++) {
			for (unsigned i = 0; i < 8; i++) { ap[i].state = i + 1 < windows ? AR_AP_CONNECTED : i + 1 == windows ? (uint8_t)state : 0; ap[i].ground[0] = ap[i].state ? (uint8_t)(i + 1) : 0; }
			memcpy(control.owner, "abcd", 4); control.active = (uint8_t)(windows - 1);
			memcpy(control.ground, "wxyz", 4); control.rc = (struct ar_rc_check){.faults = (uint8_t)state, .channel = 5, .difference = 99};
			ar_slot_report_build(&r, q, slots, &control, 2000);
			assert(!memcmp(r.to, state ? "wxyz" : "\0\0\0", 4) && r.rc_faults == state && r.rc_channel == (state ? 5 : 0));
			for (unsigned i = 0; i < windows; i++) { if (r.slots[i].state) { r.slots[i].snr = (uint16_t)(0x1234 + i); r.slots[i].down_snr = 0x4321; r.slots[i].down_lost = (uint8_t)(50 + i); } }
			r.phase = 1; r.asking = 7; r.sequence = 200; r.left = 100; r.outcome = 0x82; r.outcome_slot = 6; r.outcome_sequence = 199;
			/* All at once where there is room, and in turns where not. */
			for (unsigned room = 0; room < 2; room++) {
				if (!room) { memset(&seen, 0xff, sizeof seen); memset(seen.reserved, 0, 3); seen.reserved2 = 0; for (unsigned i = 0; i < 8; i++) { memset(seen.slots[i].reserved, 0, 3); } }
				for (unsigned turn = 0; turn < 8; turn++) {
					uint8_t c[200]; struct ar_dev_control heard;
					a.sequence = 8;
					size_t n = ar_ap_slots_control(slots, windows, c, sizeof c), all = n + AR_SLOT_REPORT_HEAD;
					assert(ar_slot_report_append(c, n, all - 1, &r, turn) == n && !ar_dev_control_decode(c, n, &heard));
					assert(heard.slot_bitmap == (1u << windows) - 1 && ar_slot_report_decode(&heard, &back) == -22);
					size_t longer = ar_slot_report_append(c, n, room ? sizeof c : all + AR_SLOT_REPORT_ENTRY, &r, turn);
					assert(!ar_dev_control_decode(c, longer, &heard) && !ar_slot_report_decode(&heard, &seen));
					assert(longer <= 200);
					unsigned taken = 0; for (unsigned i = 0; i < 8; i++) { taken += !!r.slots[i].state; }
					if (room && all + taken * AR_SLOT_REPORT_ENTRY <= 200) { assert(!memcmp(&seen, &r, sizeof r)); }
					else if (room) { assert(windows == 8 && longer + AR_SLOT_REPORT_ENTRY > 200); }
					c[longer - 1] ^= 0x80; assert(ar_dev_control_decode(c, longer, &heard));
				}
				assert(!memcmp(&seen, &r, sizeof r));
			}
		}
	}
	uint8_t compact[40] = {0};
	assert(ar_slot_report_append(compact, 6, sizeof compact, &r, 0) == 6);
	puts("slot quality windows, ownership and broadcast form passed");
	return 0;
}
