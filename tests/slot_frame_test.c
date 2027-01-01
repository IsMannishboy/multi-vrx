/* SPDX-License-Identifier: MIT */
#include "ar_slot_frame.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t registers[1024];
static void write_field(uint32_t encoded, uint32_t value, void *context)
{
	(void)context;
	unsigned offset = encoded >> 16, shift = encoded >> 8 & 31, width = encoded & 31;
	uint32_t mask = ((1u << width) - 1) << shift;
	registers[offset / 4] = (registers[offset / 4] & ~mask) | (value << shift & mask);
}
static unsigned byte_at(unsigned base, unsigned i) { return registers[(base + i / 4 * 4) / 4] >> (i % 4 * 8) & 0xff; }
static unsigned user_at(unsigned i) { return registers[(0x870 + i / 8 * 4) / 4] >> (i % 8 * 4) & 15; }
static struct ar_command_program program;
static void build(const struct ar_command_descriptor *frame, int count, unsigned dev)
{
	struct ar_command_profile profiles[AR_COMMAND_USERS];
	for (unsigned i = 0; i < AR_COMMAND_USERS; i++) {
		profiles[i] = (struct ar_command_profile){{5770000,5770000},{2,2},0};
	}
	memset(registers, 0, sizeof registers); memset(&program, 0, sizeof program);
	assert(!ar_command_build(&program, frame, (size_t)count, dev, profiles, write_field, NULL));
}
/* One slot must leave today's radio unchanged: same entries, same registers. */
static void one_slot(void)
{
	static const struct ar_command_descriptor now[2][3] = {
		{{0x0621,4},{0x358,0},{0x3413,0}}, {{0x3621,0},{0x358,0},{0x3413,0}}};
	for (unsigned dev = 0; dev < 2; dev++) {
		struct ar_command_descriptor frame[AR_SLOT_FRAME_MAX];
		assert(ar_slot_frame_build(frame, dev, 1, 0) == 3);
		assert(!memcmp(frame, now[dev], sizeof now[dev]));
	}
}
/* For every bitmap: the AP never transmits outside the broadcast, and a ground
 * transmits once, in its own slot's window, and waits in every other. */
static void every_bitmap(void)
{
	for (unsigned bitmap = 1; bitmap < 256; bitmap++) {
		struct ar_command_descriptor frame[AR_SLOT_FRAME_MAX];
		unsigned slots = (unsigned)__builtin_popcount(bitmap), users[AR_SLOT_FRAME_MAX];
		assert(ar_slot_frame_build(frame, 0, bitmap, 0) == (int)slots + 2);
		build(frame, (int)slots + 2, 0);
		assert(program.count == slots + 2);
		for (unsigned i = 0; i < program.count; i++) {
			users[i] = program.entries[i].bits >> 4 & 15;
			assert((program.entries[i].bits >> 8 & 3) == (i ? 1u : 2u));
		}
		assert(users[0] == 8 && users[1] == 13);
		/* The terminator, and the broadcast's pre-encode in the last window. */
		assert(byte_at(0x810, 2 * (slots + 2)) & 0x80);
		assert(byte_at(0x8a0, 2 * (slots + 2) - 1) == (0x80 | 8));
		for (unsigned own = 0; own < 8; own++) {
			if (!(bitmap & (1u << own))) { assert(ar_slot_frame_build(frame, 1, bitmap, own) == -22); continue; }
			assert(ar_slot_frame_build(frame, 1, bitmap, own) == (int)slots + 2);
			build(frame, (int)slots + 2, 1);
			for (unsigned i = 0; i < program.count; i++) {
				unsigned user = program.entries[i].bits >> 4 & 15, mine = i > 1 && users[i] == own;
				assert(user == (i < 2 ? users[i] : mine ? 0u : 14u) && user_at(2 * i + 1) == user);
				assert((program.entries[i].bits >> 8 & 3) == (mine ? 2u : 1u));
				if (i > 1) { assert((program.entries[i].bits & 15) == (mine ? 3u : 12u)); }
			}
		}
	}
}
static void timing(void)
{
	/* 0x9c = 100 us (also the prepare interval), 0x1250 = 3000 us. */
	uint16_t slots[8] = {0x0da3, 0x0b32};
	assert(ar_slot_frame_us(1, 0x9c, 0x1250, 0x9c, slots) == 5634);   /* today's standard frame */
	assert(ar_slot_frame_us(3, 0x9c, 0x1250, 0x9c, slots) == 7568);   /* stock's second window as left */
	/* Slot 0 on the short frame's window; the guest in what that frees. */
	slots[0] = 0x07a3; slots[1] = 0x0564;
	assert(ar_slot_frame_us(3, 0x9c, 0x1250, 0x9c, slots) == 5634);
	assert(AR_SLOT_WAIT(0x0da3) * 20 == 0x0da3u * 640);
	slots[1] = 0x07a3;
	assert(ar_slot_frame_us(3, 0x9c, 0x1250, 0x9c, slots) == 6002);
}
int main(void)
{
	struct ar_command_descriptor frame[AR_SLOT_FRAME_MAX];
	assert(ar_slot_frame_build(NULL, 0, 1, 0) == -22 && ar_slot_frame_build(frame, 2, 1, 0) == -22);
	assert(ar_slot_frame_build(frame, 0, 0, 0) == -22 && ar_slot_frame_build(frame, 0, 256, 0) == -22);
	assert(ar_slot_frame_build(frame, 1, 1, 8) == -22);
	one_slot(); every_bitmap(); timing();
	puts("slot frame tests passed");
	return 0;
}
