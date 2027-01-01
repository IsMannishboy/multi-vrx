/* SPDX-License-Identifier: MIT */
/* Two slots end to end in software: one AP, ground A in slot 0 and ground B
 * in slot 1, each through the DEV's own admission, lock and compact checks. */
#include "ar_ap.h"
#include "ar_dev.h"
#include "ar_dev_tx.h"
#include "ar_mac.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static const uint8_t ap_mac[1][4] = {{0x12, 0x34, 0x56, 0x78}};
struct ground { struct ar_dev_idle_config config; uint8_t slot, state, token, ack; };
static struct ar_ap a0, a1;
static struct ar_ap *const slots[2] = {&a0, &a1};

static struct ground ground(uint8_t id, uint8_t slot)
{
	struct ground g = {.slot = slot, .config = {.channel_count = 20, .receive_channel = 15, .slot_bitmap = 3,
		.candidate_count = 1, .candidates = ap_mac, .own_slot = slot}};
	memset(g.config.local, id, 4);
	return g;
}
static void hear(struct ground *g, const uint8_t *data, size_t length)
{
	if (length == 6) {
		struct ar_dev_compact compact;
		assert(!ar_dev_compact_decode(data, length, &compact));
		if (g->state == 2 && !g->slot && (compact.token != g->token || compact.state != 2)) { g->state = 0; }
		return;
	}
	struct ar_dev_control control;
	assert(!ar_dev_control_decode(data, length, &control) && control.slot_bitmap == 3);
	if (g->state == 2) {
		if (control.slots[g->slot] >> 8 != g->token || (control.slots[g->slot] >> 1 & 3) != 2) { g->state = 0; }
		return;
	}
	struct ar_dev_acquisition plan;
	if (!g->state) {
		if (ar_dev_idle_evaluate(&g->config, &control, &plan) == AR_DEV_READY) { assert(plan.selected_slot == g->slot); g->state = 1; }
		return;
	}
	struct ar_dev_lock_context lock = {.selected_slot = g->slot, .assigned_slot = 8, .transmit_channel = 15};
	struct ar_dev_login login;
	memcpy(lock.peer, ap_mac[0], 4);
	enum ar_dev_lock_result result = ar_dev_lock_evaluate(&g->config, &lock, &control, &login);
	if (result == AR_DEV_LOCK_TEARDOWN) { g->state = 0; }
	if (result != AR_DEV_LOCK_ASSIGNMENT) { return; }
	assert(login.slot == g->slot && login.ap_state == 2);
	g->state = 2; g->token = login.token; g->ack = 1;
}
static void speak(struct ground *g, uint32_t now)
{
	if (!g->state) { return; }   /* TX held until admission */
	if (g->ack) {
		uint8_t check = 0, envelope[5];
		for (unsigned i = 0; i < 4; i++) { check = ar_mac_crc8_step(check); }
		assert(!ar_dev_command_encode(envelope, sizeof envelope, 4, &check, 1));
		ar_ap_command(slots[g->slot], envelope, sizeof envelope, now); g->ack = 0;
	}
	struct ar_dev_report r = {.state = g->state, .assigned_slot = g->state == 2 ? g->slot : 8, .receive_channel = 15};
	uint8_t bytes[16];
	memcpy(r.local, g->config.local, 4);
	assert(!ar_dev_report_encode(bytes, 16, &r));
	(void)ar_ap_report(slots[g->slot], bytes, 16, now);
}
static uint32_t now;
static unsigned full, compact;
static void frame(struct ground *a, struct ground *b)
{
	uint8_t data[200];
	size_t length = ar_ap_slots_control(slots, 2, data, sizeof data);
	assert(length);
	if (length == 6) { compact++; } else { full++; }
	if (a) { hear(a, data, length); speak(a, now); }
	if (b) { hear(b, data, length); speak(b, now); }
	now += 8;
	(void)ar_ap_poll(&a0, now); (void)ar_ap_poll(&a1, now);
}
int main(void)
{
	struct ar_ap_config c = {.ground_count = 2, .channel = 15, .status = 0x50, .login_value = 15, .timeout_ms = 500};
	memcpy(c.local, ap_mac[0], 4); memset(c.grounds[0], 0xaa, 4); memset(c.grounds[1], 0xbb, 4);
	ar_ap_init(&a0, &c, 10); ar_ap_init(&a1, &c, 140); a1.slot = 1;
	struct ground a = ground(0xaa, 0), b = ground(0xbb, 1);

	for (unsigned i = 0; i < 6; i++) { frame(&a, NULL); }
	assert(a.state == 2 && a0.state == AR_AP_CONNECTED && a1.state == AR_AP_IDLE);

	/* B joins; A neither loses its link nor sees its token move. */
	uint8_t token = a.token;
	unsigned frames = 0;
	while (a1.state != AR_AP_CONNECTED) { frame(&a, &b); assert(a.state == 2 && a.token == token && ++frames < 30); }
	assert(b.state == 2 && b.token != a.token && !memcmp(a1.ground, b.config.local, 4));
	full = compact = 0;
	for (unsigned i = 0; i < 800; i++) { frame(&a, &b); assert(a.state == 2 && b.state == 2); }
	assert(full == 100 && compact == 700);
	assert(!a0.drops && !a1.drops && !a0.foreign_reports && !a1.foreign_reports && a1.reports > 800);

	/* B leaves without a word: its slot is offered again, A stays. */
	for (unsigned i = 0; i < 80; i++) { frame(&a, NULL); assert(a.state == 2); }
	assert(a1.state == AR_AP_IDLE && a1.drops == 1);
	/* The old B holds a stale token and lets go; then it is back. */
	unsigned lost = 0;
	for (unsigned i = 0; i < 40; i++) { frame(&a, &b); lost |= !b.state; assert(a.state == 2); }
	assert(lost && b.state == 2 && a1.state == AR_AP_CONNECTED && a1.connects == 2);

	/* A goes: B keeps slot 1, and a ground listed second may take slot 0. */
	struct ground second = ground(0xbb, 0);
	for (unsigned i = 0; i < 80; i++) { frame(NULL, &b); assert(b.state == 2); }
	assert(a0.state == AR_AP_IDLE && a0.drops == 1);
	for (unsigned i = 0; i < 24; i++) { frame(&second, &b); assert(b.state == 2); }
	assert(second.state == 2 && a0.state == AR_AP_CONNECTED);

	/* A ground not served gets neither slot. */
	ar_ap_init(&a1, &c, 77); a1.slot = 1;
	struct ground stranger = ground(0xcc, 1);
	for (unsigned i = 0; i < 40; i++) { frame(&second, &stranger); }
	assert(!stranger.state && a1.state == AR_AP_IDLE);

	/* A time limit on slot 1: B is sent away; slot 0 has none. */
	ar_ap_init(&a1, &c, 77); a1.slot = 1; a1.hold_ms = 1000;
	struct ground c1 = ground(0xbb, 1);
	while (a1.state != AR_AP_CONNECTED) { frame(&second, &c1); }
	uint32_t entered = now;
	while (a1.state == AR_AP_CONNECTED) { frame(&second, &c1); assert(now - entered < 1100); }
	assert(now - entered >= 992 && a1.limits == 1 && a1.drops == 1 && second.state == 2 && !a0.limits);
	assert(ar_ap_hold_left(&a1, now) == UINT32_MAX && ar_ap_hold_left(&a0, now) == UINT32_MAX);

	/* One window: any served ground may take it, whatever its place. */
	ar_ap_init(&a0, &c, 9);
	struct ground lone = ground(0xbb, 0); lone.config.slot_bitmap = 1;
	uint8_t one[200]; struct ar_dev_control control; struct ar_dev_acquisition plan;
	size_t size = ar_ap_slots_control(slots, 1, one, sizeof one);
	assert(!ar_dev_control_decode(one, size, &control) && ar_dev_idle_evaluate(&lone.config, &control, &plan) == AR_DEV_LOCAL_POSITION);
	lone.config.any_slot = 1; assert(ar_dev_idle_evaluate(&lone.config, &control, &plan) == AR_DEV_READY && !plan.selected_slot);

	/* Bad arguments, a slot number that does not match its place. */
	uint8_t data[200];
	assert(!ar_ap_slots_control(slots, 0, data, 200) && !ar_ap_slots_control(NULL, 2, data, 200));
	a1.slot = 0; assert(!ar_ap_slots_control(slots, 2, data, 200));
	puts("two-slot login, hold, loss and rejoin passed");
	return 0;
}
