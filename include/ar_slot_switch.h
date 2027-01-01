/* SPDX-License-Identifier: MIT */
#ifndef AR_SLOT_SWITCH_H
#define AR_SLOT_SWITCH_H
#include "ar_ap.h"
#include "ar_rc.h"
#include <stdint.h>

/* Which ground is in control, decided on the air unit's radio. Grounds keep
 * their slots: control moves to the slot of the ground that gets it. It belongs
 * to that ground (`owner`), not to the slot: lost and back in another slot, it
 * is in control again, and nobody else is without a request. The first ground
 * after the air unit's start is in control.
 *
 *   IDLE -> request from another slot -> ASKING -> refused, or accepted
 *        -> CHECKING: both grounds send, the old one is still in control; any
 *           break in the new one's packets or control ends it there, and it
 *           waits while the new one's sticks and switches differ (ar_rc.h)
 *        -> TRIAL: the new ground is in control and the old one kept ready
 *        -> kept, or given back when the new one falls silent
 *
 * With no active ground connected there is nobody to ask: granted at once. */
#define AR_SWITCH_ASK_MS 11000      /* the pilot's 10 s and one for the ground's own rule */
#define AR_SWITCH_CHECK_MS 5000     /* both heard, the old one in control */
#define AR_SWITCH_BREAK_MS 100      /* a break while checked: a dozen frames */
#define AR_SWITCH_MATCH_MS 300      /* alike for this long: not a stick passing by */
#define AR_SWITCH_WAIT_MS 10000     /* after the check, for the two to become alike */
#define AR_SWITCH_TRIAL_MS 3000
#define AR_SWITCH_SILENT_MS 300     /* in the trial: no packet, or no control, for this long */
#define AR_SWITCH_CONTROL_PORT 1    /* MAC port of the SBUS stream (socket 0) */
#define AR_SWITCH_NOBODY 255
#define AR_SWITCH_SLOTS 8

enum ar_switch_phase { AR_SWITCH_IDLE, AR_SWITCH_ASKING, AR_SWITCH_CHECKING, AR_SWITCH_TRIAL };
enum ar_switch_action { AR_SLOT_NONE, AR_SLOT_REQUEST, AR_SLOT_CANCEL, AR_SLOT_ACCEPT, AR_SLOT_REFUSE,
	AR_SLOT_VISIT /* host to ground only: connect to be measured */,
	AR_SLOT_AUTO = 0x80 /* with accept or refuse: the ground's rule, not its pilot */ };
enum ar_switch_outcome { AR_OUTCOME_NONE, AR_OUTCOME_KEPT, AR_OUTCOME_REFUSED, AR_OUTCOME_NO_ANSWER,
	AR_OUTCOME_CANCELLED, AR_OUTCOME_GIVEN_BACK, AR_OUTCOME_BREAKS, AR_OUTCOME_RC_DIFFERS };

struct ar_slot_switch {
	uint8_t active, previous;       /* or NOBODY; previous: still connected since it was active */
	uint8_t owner[4];
	uint8_t phase, slot, sequence;  /* the request under way */
	uint8_t outcome, outcome_slot, outcome_sequence;   /* of the last one; outcome | AR_SLOT_AUTO */
	uint8_t needs_control, limited, ground[4];         /* limited: slots with a time limit */
	uint32_t started_ms, heard_ms[AR_SWITCH_SLOTS], control_ms[AR_SWITCH_SLOTS];
	uint8_t controlled[AR_SWITCH_SLOTS];          /* control_ms is set, for the ground connected now */
	struct ar_rc_check rc;          /* the asking ground's control; stays after RC_DIFFERS */
	uint8_t rc_differed; uint32_t rc_ms;
	uint32_t switches, returns;
};
void ar_slot_switch_init(struct ar_slot_switch *ctx);
/* A valid packet from the slot's connected ground, with control in it or not. */
void ar_slot_switch_heard(struct ar_slot_switch *ctx, unsigned slot, unsigned control, uint32_t now_ms);
/* A ground's message. Repeats of one (slot, sequence) change nothing. */
void ar_slot_switch_message(struct ar_slot_switch *ctx, struct ar_ap *const slots[AR_SWITCH_SLOTS], unsigned slot,
	unsigned action, uint8_t sequence, uint32_t now_ms);
/* How the asking ground's control compares now: before each poll. */
void ar_slot_switch_rc(struct ar_slot_switch *ctx, struct ar_rc_check check, uint32_t now_ms);
/* Time-outs, lost links, and the visitors' limit `hold_ms`, which the active
 * ground and one that asks are free of. Returns 1 if the active slot changed. */
int ar_slot_switch_poll(struct ar_slot_switch *ctx, struct ar_ap *const slots[AR_SWITCH_SLOTS], unsigned hold_ms, uint32_t now_ms);
uint32_t ar_slot_switch_left(const struct ar_slot_switch *ctx, uint32_t now_ms);

/* The active ground's rule when its pilot does not answer: give control away
 * only if the air unit hears the other clearly better - 3 dB and no more
 * packets lost, or 10 points fewer lost. SNR in linear units. */
struct ar_slot_hearing { uint16_t snr; uint8_t samples, errors; };
int ar_slot_switch_prefers_other(struct ar_slot_hearing own, struct ar_slot_hearing other, unsigned frames);
#endif
