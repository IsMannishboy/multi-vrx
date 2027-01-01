/* SPDX-License-Identifier: MIT */
#include "ar_slot_switch.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static struct ar_ap ap[8];
#define a ap[0]
#define b ap[1]
#define c ap[5]
static struct ar_ap *const slots[8] = {&ap[0], &ap[1], &ap[2], &ap[3], &ap[4], &ap[5], &ap[6], &ap[7]};
static struct ar_slot_switch s;
static uint32_t now;
static void start(void)
{
	memset(ap, 0, sizeof ap); for (unsigned i = 0; i < 8; i++) { ap[i].slot = (uint8_t)i; }
	ar_slot_switch_init(&s);
	a.state = b.state = AR_AP_CONNECTED; a.ground[0] = 1; b.ground[0] = 2; b.slot = 1;
	now = 0xffffe000u;   /* across the clock's wrap */
	assert(s.active == AR_SWITCH_NOBODY && ar_slot_switch_poll(&s, slots, 5000, now) && s.owner[0] == 1);
}
/* `ms` of both grounds talking: bit 0/1 slot 0/1 heard, bit 2/3 with control. */
static unsigned run(unsigned ms, unsigned who)
{
	unsigned changes = 0;
	for (unsigned t = 0; t < ms; t += 10) {
		now += 10;
		for (unsigned i = 0; i < 2; i++) { if (who >> i & 1) { ar_slot_switch_heard(&s, i, who >> (i + 2) & 1, now); } }
		changes += (unsigned)ar_slot_switch_poll(&s, slots, 5000, now);
	}
	return changes;
}
static void say(unsigned slot, unsigned action, uint8_t sequence) { ar_slot_switch_message(&s, slots, slot, action, sequence, now); }
static void accepted(unsigned who)
{
	say(1, AR_SLOT_REQUEST, 1); say(0, AR_SLOT_ACCEPT, 1);
	assert(!s.active && s.phase == AR_SWITCH_CHECKING);
	assert(!run(4990, who) && !s.active && run(10, who) == 1 && s.active == 1 && s.phase == AR_SWITCH_TRIAL);
}

int main(void)
{
	/* Only a visitor has a limit. */
	start(); assert(!s.active && !a.hold_ms && b.hold_ms == 5000);
	/* Refused: nothing moves; the same request repeated is not a new one. */
	run(1500, 15); say(1, AR_SLOT_REQUEST, 7); assert(!b.hold_ms); run(20, 15);
	assert(s.phase == AR_SWITCH_ASKING && !b.hold_ms && !s.active && ar_slot_switch_left(&s, now) == 10980);
	say(1, AR_SLOT_ACCEPT, 7); say(0, AR_SLOT_ACCEPT, 6); say(0, AR_SLOT_REQUEST, 9);
	assert(s.phase == AR_SWITCH_ASKING && s.sequence == 7);   /* not its own, not an old one, not the active's */
	say(0, AR_SLOT_REFUSE | AR_SLOT_AUTO, 7);
	assert(s.phase == AR_SWITCH_IDLE && s.outcome == (AR_OUTCOME_REFUSED | AR_SLOT_AUTO) && s.outcome_sequence == 7);
	say(1, AR_SLOT_REQUEST, 7); assert(s.phase == AR_SWITCH_IDLE);
	assert(!run(20, 15) && ar_ap_hold_left(&b, now) <= 1000);   /* then it leaves */
	/* Nobody answers, and a request taken back. */
	say(1, AR_SLOT_REQUEST, 8); assert(!run(10990, 15) && s.phase == AR_SWITCH_ASKING);
	assert(!run(20, 15) && s.phase == AR_SWITCH_IDLE && s.outcome == AR_OUTCOME_NO_ANSWER && !s.active);
	say(1, AR_SLOT_REQUEST, 9); say(1, AR_SLOT_CANCEL, 9); assert(s.outcome == AR_OUTCOME_CANCELLED);
	say(1, AR_SLOT_REQUEST, 10); b.state = AR_AP_IDLE; run(10, 5); assert(s.outcome == AR_OUTCOME_CANCELLED && !s.active);

	/* Accepted and kept: the limit moves to the old ground. */
	start(); run(500, 15); accepted(15);
	assert(s.active == 1 && s.phase == AR_SWITCH_TRIAL && s.previous == 0 && s.needs_control);
	run(2980, 15); assert(s.phase == AR_SWITCH_TRIAL && !a.hold_ms && !b.hold_ms);
	run(40, 15); assert(s.outcome == AR_OUTCOME_KEPT && s.active == 1 && a.hold_ms == 5000 && !b.hold_ms);
	assert(ar_ap_hold_left(&a, now) > 4900);
	/* Lost later while the old one is still there: straight back to it. */
	b.state = AR_AP_IDLE; assert(run(10, 5) == 1 && !s.active && s.returns == 1 && s.outcome == AR_OUTCOME_GIVEN_BACK);

	/* While checked the old one keeps control, and any break ends it: no
	 * control where the old one sends it, control that stops, silence. */
	for (unsigned i = 0; i < 3; i++) {
		start(); run(500, i ? 15 : 7); say(1, AR_SLOT_REQUEST, 1); say(0, AR_SLOT_ACCEPT, 1);
		if (i) { assert(!run(2000, 15) && s.phase == AR_SWITCH_CHECKING); }
		assert(!run(90, i == 2 ? 5 : 7) && s.phase == AR_SWITCH_CHECKING && !run(20, i == 2 ? 5 : 7));
		assert(s.phase == AR_SWITCH_IDLE && !s.active && s.outcome == AR_OUTCOME_BREAKS && !s.switches);
	}
	/* Short gaps are not breaks; either pilot can still stop it; the old one
	 * lost meanwhile hands over at once. */
	start(); run(500, 15); say(1, AR_SLOT_REQUEST, 1); say(0, AR_SLOT_ACCEPT, 1);
	for (unsigned i = 0; i < 30; i++) { run(80, 5); run(10, 15); }
	assert(s.phase == AR_SWITCH_CHECKING); say(0, AR_SLOT_REFUSE, 1); assert(!s.phase && s.outcome == AR_OUTCOME_REFUSED);
	say(1, AR_SLOT_REQUEST, 2); say(0, AR_SLOT_ACCEPT, 2); say(1, AR_SLOT_CANCEL, 2); assert(!s.phase && s.outcome == AR_OUTCOME_CANCELLED);
	say(1, AR_SLOT_REQUEST, 3); say(0, AR_SLOT_ACCEPT, 3); a.state = AR_AP_IDLE; assert(run(10, 10) == 1 && s.active == 1);
	/* Control that differs: no switch until both are alike for a while. */
	static const struct ar_rc_check alike, differs = {AR_RC_ARM, 5, 99};
	start(); run(500, 15); say(1, AR_SLOT_REQUEST, 1); ar_slot_switch_rc(&s, differs, now); assert(s.rc.channel == 5);
	say(0, AR_SLOT_ACCEPT, 1);
	for (unsigned i = 0; i < 800; i++) { ar_slot_switch_rc(&s, i % 20 ? differs : alike, now); assert(!run(10, 15)); }   /* in passing is not alike */
	assert(s.phase == AR_SWITCH_CHECKING && !s.active && ar_slot_switch_left(&s, now) == 7000);
	for (unsigned i = 0; i < 28; i++) { ar_slot_switch_rc(&s, alike, now); assert(!run(10, 15)); }
	ar_slot_switch_rc(&s, alike, now); assert(run(10, 15) == 1 && s.active == 1 && s.phase == AR_SWITCH_TRIAL);
	/* Never alike: given up, and the reason stays to be read. */
	start(); run(500, 15); say(1, AR_SLOT_REQUEST, 1); say(0, AR_SLOT_ACCEPT, 1);
	for (unsigned i = 0; i < 1499; i++) { ar_slot_switch_rc(&s, differs, now); assert(!run(10, 15) && s.phase == AR_SWITCH_CHECKING); }
	ar_slot_switch_rc(&s, differs, now); run(10, 15); assert(!s.phase && !s.active && s.outcome == AR_OUTCOME_RC_DIFFERS);
	ar_slot_switch_rc(&s, alike, now); assert(s.rc.faults == AR_RC_ARM);
	say(1, AR_SLOT_REQUEST, 2); assert(!s.rc.faults); say(0, AR_SLOT_REFUSE, 2); ar_slot_switch_rc(&s, differs, now); assert(!s.rc.faults);

	/* In the trial: control that stops, and a ground that falls silent. */
	start(); run(500, 15); accepted(15);
	run(1000, 15); assert(!run(280, 7) && run(40, 7) == 1 && !s.active);
	start(); run(500, 15); accepted(15);
	run(1000, 15); assert(!run(280, 5) && run(40, 5) == 1 && !s.active);
	/* No control before either (a bench without SBUS): being heard is enough. */
	start(); run(500, 3); accepted(3);
	assert(!s.needs_control && !run(3100, 3) && s.active == 1 && s.outcome == AR_OUTCOME_KEPT);
	/* ... and back again, asked for from slot 0. */
	say(0, AR_SLOT_REQUEST, 1); say(1, AR_SLOT_ACCEPT, 1); assert(run(8100, 3) == 1 && !s.active && s.outcome == AR_OUTCOME_KEPT);

	/* Nobody to ask: at once; the active one lost while being asked: too. */
	start(); a.state = AR_AP_IDLE; run(10, 2); say(1, AR_SLOT_REQUEST, 1);
	assert(s.active == 1 && s.previous == AR_SWITCH_NOBODY && !run(3100, 2) && s.outcome == AR_OUTCOME_KEPT);
	start(); run(100, 15); say(1, AR_SLOT_REQUEST, 1); a.state = AR_AP_IDLE; assert(run(10, 10) == 1 && s.active == 1);
	/* Nowhere to go back to: control stays where it was given. */
	b.state = AR_AP_IDLE; assert(run(400, 0) == 1 && s.active == AR_SWITCH_NOBODY && s.owner[0] == 2 && s.phase == AR_SWITCH_IDLE);

	/* Control is the ground's, not the slot's: lost, it finds it again in any
	 * slot, and who sits in its old one gets nothing. */
	start(); b.state = AR_AP_IDLE; a.state = AR_AP_IDLE; run(50, 0); assert(s.active == AR_SWITCH_NOBODY);
	a.state = AR_AP_CONNECTED; a.ground[0] = 9; run(50, 1); assert(s.active == AR_SWITCH_NOBODY && a.hold_ms == 5000);
	c.state = AR_AP_CONNECTED; c.ground[0] = 1; assert(run(50, 33) == 1 && s.active == 5 && !c.hold_ms);
	/* Its slot taken over between two polls: the same. */
	c.ground[0] = 7; run(10, 33); assert(s.active == AR_SWITCH_NOBODY);

	/* Three at once: the third keeps its limit, and cannot answer or cut in. */
	start(); c.state = AR_AP_CONNECTED; c.ground[0] = 3; c.connected_ms = now; run(100, 15);
	assert(b.hold_ms == 5000 && c.hold_ms == 5000);
	say(1, AR_SLOT_REQUEST, 1); say(5, AR_SLOT_REQUEST, 1); say(5, AR_SLOT_ACCEPT, 1); run(10, 15);
	assert(s.phase == AR_SWITCH_ASKING && s.slot == 1 && !b.hold_ms && c.hold_ms == 5000 && !a.hold_ms);
	say(0, AR_SLOT_ACCEPT, 1); run(8200, 15); assert(s.active == 1 && s.outcome == AR_OUTCOME_KEPT && !ar_ap_hold_left(&c, now));
	assert(a.hold_ms == 5000 && !b.hold_ms);
	/* From the highest slot: control moves there. */
	c.connected_ms = now; say(5, AR_SLOT_REQUEST, 4); say(1, AR_SLOT_ACCEPT, 4);
	for (unsigned t = 0; t < 8200; t += 10) { ar_slot_switch_heard(&s, 5, 1, now); run(10, 15); }
	assert(s.active == 5 && s.outcome == AR_OUTCOME_KEPT && !c.hold_ms && b.hold_ms == 5000);

	/* The rule: clearly better or nothing. */
#undef a
#undef b
#undef c
	struct ar_slot_hearing own = {360, 62, 0}, other = {700, 62, 0};
	assert(!ar_slot_switch_prefers_other(own, other, 62)); other.snr = 720; assert(ar_slot_switch_prefers_other(own, other, 62));
	other.errors = 3; assert(!ar_slot_switch_prefers_other(own, other, 62));
	own = (struct ar_slot_hearing){3600, 50, 0}; other = (struct ar_slot_hearing){360, 62, 0};
	assert(ar_slot_switch_prefers_other(own, other, 62));   /* a fifth of ours never arrives */
	other.samples = 0; assert(!ar_slot_switch_prefers_other(own, other, 62));
	own.samples = 0; assert(!ar_slot_switch_prefers_other(own, other, 62)); other.samples = 10; assert(ar_slot_switch_prefers_other(own, other, 62));
	puts("request, answers, trial, return and the automatic rule passed");
	return 0;
}
