/* SPDX-License-Identifier: MIT */
#ifndef AR_SLOT_FRAME_H
#define AR_SLOT_FRAME_H
#include "ar_command.h"

/* One broadcast down, one uplink window per slot: the frame stock 18.21.7
 * builds for its mode 3 (0x22c7a0). Slot n is hardware user n. With bitmap 1
 * this is exactly the mode-0 frame Open8030 runs today.
 * Source-only: not yet used by the radio, not run on hardware. */
#define AR_SLOT_FRAME_SLOTS 8u
#define AR_SLOT_FRAME_MAX (2u + AR_SLOT_FRAME_SLOTS)

/* Fills `out` (AR_SLOT_FRAME_MAX entries) for ar_command_build() and returns
 * the count, or -22. Every radio on the link needs the same bitmap, or their
 * frames differ in length. An AP receives slot n as user n and ignores
 * own_slot. A DEV sends as its user 0 in own_slot's window, as it does today,
 * and waits the other windows out (opcode 12, stock's CSMA wait), so it never
 * sends or decodes in another's. That choice is ours: stock's DEV uses user n. */
int ar_slot_frame_build(struct ar_command_descriptor out[AR_SLOT_FRAME_MAX],
	unsigned dev_role, unsigned bitmap, unsigned own_slot);

/* Frame length in us from 640 ns register counts, each rounded as stock does
 * (0x21aeea). An AP's window for slot n is half n & 1 of 0xa10 + 4 * (n / 2);
 * a DEV's own is 0xa00 [15:0] and its wait AR_SLOT_WAIT(count) 20 ns units in
 * 0x988 [15:0] and 0x98c [31:28], one length for every slot it waits out. */
#define AR_SLOT_WAIT(count) ((uint32_t)(count) * 32u)
uint32_t ar_slot_frame_us(unsigned bitmap, uint16_t prepare, uint16_t broadcast,
	uint16_t special, const uint16_t slots[AR_SLOT_FRAME_SLOTS]);
#endif
