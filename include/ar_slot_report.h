/* SPDX-License-Identifier: MIT */
#ifndef AR_SLOT_REPORT_H
#define AR_SLOT_REPORT_H
#include "ar_ap.h"
#include "ar_mac.h"
#include "ar_slot_switch.h"
#include <stddef.h>
#include <stdint.h>

/* How the air unit hears the ground in each slot, broadcast to every ground
 * (Open8030's own, several-slot builds). It follows the extensions of the full
 * control form, inside its length and checksum:
 *   'Q', version, frames in the window, active slot (255: nobody's there),
 *   switch phase, requesting slot, its sequence, time left,
 *   last outcome, its slot, its sequence, the ground in control[4],
 *   a message to one ground, which others drop: its id[4] (0: none), faults
 *   of its control (enum ar_rc_fault), channel, difference in %,
 *   taken slots (bitmap), and for as many of them as there is room:
 *   [slot << 4 | state, ground id[4], SNR lo, SNR hi, samples, errors, time
 *    left, SNR lo, SNR hi, packets lost in %: how that ground hears the air]
 * Times are 100 ms units. SNR is the mean in the chip's units (36 = 0 dB). */
#define AR_SLOT_REPORT_SLOTS AR_SWITCH_SLOTS
#define AR_SLOT_REPORT_HEAD 23
#define AR_SLOT_REPORT_ENTRY 13
#define AR_SLOT_REPORT_WINDOW_MS 500
#define AR_SLOT_NO_LIMIT 255

struct ar_slot_report {
	uint8_t frames, active, phase, asking, sequence, left, outcome, outcome_slot, outcome_sequence;
	uint8_t reserved[3], owner[4];
	uint8_t to[4], rc_faults, rc_channel, rc_difference, reserved2;
	struct ar_slot_report_entry {
		uint8_t state, samples, errors, left;   /* packets measured, those with decode errors */
		uint8_t ground[4];
		uint16_t snr, down_snr;                 /* down: 0 until the ground has told */
		uint8_t down_lost, reserved[3];
	} slots[AR_SLOT_REPORT_SLOTS];
};
/* A ground's port-0 command: [action, sequence, SNR lo, SNR hi, lost %]. */
#define AR_SLOT_COMMAND 0x53
#define AR_SLOT_COMMAND_BYTES 5
/* One slot's measurements: the window under way and the last complete one. */
struct ar_slot_quality {
	uint8_t state, ground[4];
	uint32_t started_ms, snr_sum, samples, errors;
	uint16_t snr; uint8_t shown_samples, shown_errors, shown_frames;
	uint16_t down_snr; uint8_t down_lost;
};
void ar_slot_quality_sample(struct ar_slot_quality *quality, uint16_t snr, unsigned bad);
/* Regularly: closes a window, and starts afresh when the slot's ground or its
 * state changed, so one ground's numbers never show under another's name. */
void ar_slot_quality_poll(struct ar_slot_quality *quality, const struct ar_ap *ap, uint32_t now_ms, uint32_t frame_us);
void ar_slot_report_build(struct ar_slot_report *report, const struct ar_slot_quality quality[AR_SLOT_REPORT_SLOTS],
	struct ar_ap *const slots[AR_SLOT_REPORT_SLOTS], const struct ar_slot_switch *control, uint32_t now_ms);
/* Append to the full control form at `control`, the slots from `first` on in
 * turn. Returns the new length, or `length` with nothing changed for the
 * compact form or without room. */
size_t ar_slot_report_append(uint8_t *control, size_t length, size_t capacity,
	const struct ar_slot_report *report, unsigned first);
/* Updates `report`: a taken slot that had no room keeps what it says. 0, or
 * -22 if the (valid) control carries none. */
int ar_slot_report_decode(const struct ar_dev_control *control, struct ar_slot_report *report);
#endif
