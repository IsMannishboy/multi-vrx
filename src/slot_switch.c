/* SPDX-License-Identifier: MIT */
/* The active ground: request, answer, trial and return. See ar_slot_switch.h. */
#include "ar_slot_switch.h"
#include <string.h>

void ar_slot_switch_init(struct ar_slot_switch *ctx)
{
	memset(ctx, 0, sizeof *ctx);
	ctx->active = ctx->previous = AR_SWITCH_NOBODY; ctx->limited = 0xff;
}

static int connected(struct ar_ap *const slots[AR_SWITCH_SLOTS], unsigned slot)
{
	return slot < AR_SWITCH_SLOTS && slots[slot]->state == AR_AP_CONNECTED;
}
/* The ground in control is there: its slot may have another one by now. */
static int present(const struct ar_slot_switch *ctx, struct ar_ap *const slots[AR_SWITCH_SLOTS])
{
	return connected(slots, ctx->active) && !memcmp(slots[ctx->active]->ground, ctx->owner, 4);
}
static void own(struct ar_slot_switch *ctx, struct ar_ap *const slots[AR_SWITCH_SLOTS], unsigned slot)
{
	ctx->active = (uint8_t)slot; memcpy(ctx->owner, slots[slot]->ground, 4);
}

static void finish(struct ar_slot_switch *ctx, unsigned outcome)
{
	ctx->phase = AR_SWITCH_IDLE;
	ctx->outcome = (uint8_t)outcome; ctx->outcome_slot = ctx->slot; ctx->outcome_sequence = ctx->sequence;
}

static void check(struct ar_slot_switch *ctx, uint32_t now_ms)
{
	/* Control is asked of the new ground only where the old one gives it. */
	ctx->needs_control = ctx->controlled[ctx->active] && now_ms - ctx->control_ms[ctx->active] < 1000;
	ctx->phase = AR_SWITCH_CHECKING; ctx->started_ms = now_ms;
}

static void take(struct ar_slot_switch *ctx, struct ar_ap *const slots[AR_SWITCH_SLOTS], uint32_t now_ms)
{
	ctx->previous = present(ctx, slots) ? ctx->active : AR_SWITCH_NOBODY;
	own(ctx, slots, ctx->slot); ctx->phase = AR_SWITCH_TRIAL; ctx->started_ms = now_ms;
	ctx->switches++;
}

void ar_slot_switch_rc(struct ar_slot_switch *ctx, struct ar_rc_check check, uint32_t now_ms)
{
	if (ctx->phase == AR_SWITCH_ASKING || ctx->phase == AR_SWITCH_CHECKING) {
		ctx->rc = check;
		if (check.faults) { ctx->rc_differed = 1; ctx->rc_ms = now_ms; }
	} else if (ctx->phase != AR_SWITCH_IDLE || ctx->outcome != AR_OUTCOME_RC_DIFFERS) { ctx->rc = (struct ar_rc_check){0}; }
}

void ar_slot_switch_heard(struct ar_slot_switch *ctx, unsigned slot, unsigned control, uint32_t now_ms)
{
	if (slot >= AR_SWITCH_SLOTS) { return; }
	ctx->heard_ms[slot] = now_ms;
	if (control) { ctx->control_ms[slot] = now_ms; ctx->controlled[slot] = 1; }
}

void ar_slot_switch_message(struct ar_slot_switch *ctx, struct ar_ap *const slots[AR_SWITCH_SLOTS], unsigned slot,
	unsigned action, uint8_t sequence, uint32_t now_ms)
{
	if (!connected(slots, slot)) { return; }
	unsigned kind = action & 0x7f;
	if (kind == AR_SLOT_REQUEST) {
		if (ctx->phase != AR_SWITCH_IDLE || slot == ctx->active) { return; }
		if (ctx->outcome && ctx->outcome_slot == slot && ctx->outcome_sequence == sequence &&
		    !memcmp(ctx->ground, slots[slot]->ground, 4)) { return; }
		ctx->slot = (uint8_t)slot; ctx->sequence = sequence; ctx->started_ms = now_ms;
		memcpy(ctx->ground, slots[slot]->ground, 4);
		ctx->phase = AR_SWITCH_ASKING; ctx->rc = (struct ar_rc_check){0}; ctx->rc_differed = 0;
		slots[slot]->hold_ms = 0; ctx->limited &= (uint8_t)~(1u << slot);   /* now, not at the next poll */
		if (!present(ctx, slots)) { take(ctx, slots, now_ms); }
		return;
	}
	/* Either pilot may still stop it while the new ground is checked. */
	unsigned asking = ctx->phase == AR_SWITCH_ASKING;
	if ((!asking && ctx->phase != AR_SWITCH_CHECKING) || sequence != ctx->sequence) { return; }
	if (kind == AR_SLOT_CANCEL && slot == ctx->slot) { finish(ctx, AR_OUTCOME_CANCELLED); }
	else if (kind == AR_SLOT_REFUSE && slot == ctx->active) { finish(ctx, AR_OUTCOME_REFUSED | (action & AR_SLOT_AUTO)); }
	else if (kind == AR_SLOT_ACCEPT && slot == ctx->active && asking) { check(ctx, now_ms); }
}

static uint32_t since(uint32_t now_ms, uint32_t heard_ms, uint32_t started_ms)
{
	uint32_t a = now_ms - heard_ms, b = now_ms - started_ms;
	return a < b ? a : b;
}

/* The slot's ground not heard, or its control missing, for `limit` ms of the
 * phase under way. */
static unsigned quiet(const struct ar_slot_switch *ctx, unsigned slot, uint32_t limit, uint32_t now_ms)
{
	if (since(now_ms, ctx->heard_ms[slot], ctx->started_ms) >= limit) { return 1; }
	return ctx->needs_control && (ctx->controlled[slot] ? since(now_ms, ctx->control_ms[slot], ctx->started_ms) :
		now_ms - ctx->started_ms) >= limit;
}

int ar_slot_switch_poll(struct ar_slot_switch *ctx, struct ar_ap *const slots[AR_SWITCH_SLOTS], unsigned hold_ms, uint32_t now_ms)
{
	unsigned before = ctx->active;
	for (unsigned i = 0; i < AR_SWITCH_SLOTS; i++) { if (!connected(slots, i)) { ctx->controlled[i] = 0; } }
	if (ctx->phase == AR_SWITCH_ASKING || ctx->phase == AR_SWITCH_CHECKING) {
		unsigned asking = ctx->phase == AR_SWITCH_ASKING;
		if (!connected(slots, ctx->slot)) { finish(ctx, AR_OUTCOME_CANCELLED); }
		else if (!present(ctx, slots)) { take(ctx, slots, now_ms); }
		else if (asking) {
			if (now_ms - ctx->started_ms >= AR_SWITCH_ASK_MS) { finish(ctx, AR_OUTCOME_NO_ANSWER); }
		} else if (quiet(ctx, ctx->slot, AR_SWITCH_BREAK_MS, now_ms)) { finish(ctx, AR_OUTCOME_BREAKS); }
		else if (now_ms - ctx->started_ms >= AR_SWITCH_CHECK_MS) {
			if (!ctx->rc_differed || now_ms - ctx->rc_ms >= AR_SWITCH_MATCH_MS) { take(ctx, slots, now_ms); }
			else if (now_ms - ctx->started_ms >= AR_SWITCH_CHECK_MS + AR_SWITCH_WAIT_MS) { finish(ctx, AR_OUTCOME_RC_DIFFERS); }
		}
	} else {
		if (ctx->previous != AR_SWITCH_NOBODY && !connected(slots, ctx->previous)) { ctx->previous = AR_SWITCH_NOBODY; }
		unsigned on = (unsigned)present(ctx, slots), trial = ctx->phase == AR_SWITCH_TRIAL;
		unsigned silent = !on || (trial && quiet(ctx, ctx->active, AR_SWITCH_SILENT_MS, now_ms));
		if (silent && ctx->previous != AR_SWITCH_NOBODY) {
			/* Its ground is still connected, as it has been throughout. */
			own(ctx, slots, ctx->previous); ctx->previous = AR_SWITCH_NOBODY; ctx->returns++;
			if (trial) { finish(ctx, AR_OUTCOME_GIVEN_BACK); }
			else { ctx->outcome = AR_OUTCOME_GIVEN_BACK; }
		} else if (trial && !on) { finish(ctx, AR_OUTCOME_GIVEN_BACK); }
		else if (trial && now_ms - ctx->started_ms >= AR_SWITCH_TRIAL_MS) { finish(ctx, AR_OUTCOME_KEPT); }
	}
	if (ctx->phase == AR_SWITCH_IDLE && !present(ctx, slots)) {
		static const uint8_t none[4];
		ctx->active = AR_SWITCH_NOBODY;
		for (unsigned i = 0; i < AR_SWITCH_SLOTS && ctx->active == AR_SWITCH_NOBODY; i++) {
			if (connected(slots, i) && (!memcmp(ctx->owner, none, 4) || !memcmp(ctx->owner, slots[i]->ground, 4))) { own(ctx, slots, i); }
		}
	}
	/* The limit: on every slot but the one in control, the one that asks and
	 * the one kept ready. It starts when that ends, short after a request. */
	for (unsigned i = 0; i < AR_SWITCH_SLOTS; i++) {
		unsigned busy = ctx->phase != AR_SWITCH_IDLE && (i == ctx->slot || i == ctx->previous);
		unsigned limited = i != ctx->active && !busy, was = ctx->limited >> i & 1;
		slots[i]->hold_ms = limited ? (uint16_t)hold_ms : 0;
		if (limited == was) { continue; }
		ctx->limited ^= (uint8_t)(1u << i);
		if (limited) {
			unsigned asked = ctx->outcome && ctx->outcome_slot == i;
			slots[i]->connected_ms = asked && hold_ms > 1000 ? now_ms - hold_ms + 1000 : now_ms;
		}
	}
	return ctx->active != before;
}

uint32_t ar_slot_switch_left(const struct ar_slot_switch *ctx, uint32_t now_ms)
{
	uint32_t total = ctx->phase == AR_SWITCH_ASKING ? AR_SWITCH_ASK_MS :
		ctx->phase == AR_SWITCH_CHECKING ? AR_SWITCH_CHECK_MS : ctx->phase == AR_SWITCH_TRIAL ? AR_SWITCH_TRIAL_MS : 0;
	uint32_t passed = now_ms - ctx->started_ms;
	if (ctx->phase == AR_SWITCH_CHECKING && passed >= total) { total += AR_SWITCH_WAIT_MS; }
	return passed < total ? total - passed : 0;
}

static unsigned lost_percent(struct ar_slot_hearing h, unsigned frames)
{
	unsigned good = h.samples > h.errors ? h.samples - h.errors : 0;
	if (frames < h.samples) { frames = h.samples; }
	return frames && good < frames ? 100 * (frames - good) / frames : frames ? 0 : 100;
}

int ar_slot_switch_prefers_other(struct ar_slot_hearing own, struct ar_slot_hearing other, unsigned frames)
{
	if (!other.samples) { return 0; }
	if (!own.samples) { return 1; }
	unsigned lost = lost_percent(own, frames), less = lost_percent(other, frames);
	return lost >= less + 10 || (other.snr >= 2u * own.snr && less <= lost);
}
