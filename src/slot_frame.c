/* SPDX-License-Identifier: MIT */
#include "ar_slot_frame.h"

int ar_slot_frame_build(struct ar_command_descriptor out[AR_SLOT_FRAME_MAX],
	unsigned dev_role, unsigned bitmap, unsigned own_slot)
{
	if (!out || dev_role > 1 || !bitmap || bitmap > 0xff) { return -22; }
	if (dev_role && (own_slot >= AR_SLOT_FRAME_SLOTS || !(bitmap & (1u << own_slot)))) { return -22; }
	int count = 0;
	/* Broadcast and measurement as build_commands() has them. The AP's
	 * pre-encode stays at the start of the last uplink window (4 entries on
	 * with one slot), so a block is not filled earlier for the added slots. */
	int lead = 2 + 2 * __builtin_popcount(bitmap);
	out[count++] = dev_role ? (struct ar_command_descriptor){0x3621, 0} :
		(struct ar_command_descriptor){0x0621, (int16_t)lead};
	out[count++] = (struct ar_command_descriptor){0x0358, 0};
	for (unsigned slot = 0; slot < AR_SLOT_FRAME_SLOTS; slot++) {
		if (!(bitmap & (1u << slot))) { continue; }
		/* Opcode 3, mode 1: an AP receives; ar_command_build() turns it
		 * into a DEV's transmit. 0x39c is opcode 12 on raw user 14. */
		unsigned word = !dev_role ? 0x3413 | slot << 6 : slot == own_slot ? 0x3413 : 0x039c;
		out[count++] = (struct ar_command_descriptor){(uint16_t)word, 0};
	}
	return count;
}

static uint32_t microseconds(uint16_t count) { return ((uint32_t)count * 640 + 500) / 1000; }

uint32_t ar_slot_frame_us(unsigned bitmap, uint16_t prepare, uint16_t broadcast,
	uint16_t special, const uint16_t slots[AR_SLOT_FRAME_SLOTS])
{
	uint32_t total = microseconds(prepare) * 2 + microseconds(broadcast) + microseconds(special);
	for (unsigned slot = 0; slot < AR_SLOT_FRAME_SLOTS; slot++) {
		if (bitmap & (1u << slot)) { total += microseconds(prepare) + microseconds(slots[slot]); }
	}
	return total;
}
