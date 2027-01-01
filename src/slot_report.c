/* SPDX-License-Identifier: MIT */
/* Each slot's uplink quality, measured and broadcast. See ar_slot_report.h. */
#include "ar_slot_report.h"
#include <string.h>

static uint8_t byte(uint32_t value) { return value > 255 ? 255 : (uint8_t)value; }
/* Rounded up: nonzero until it is over. 255 means no limit. */
static uint8_t tenths(uint32_t ms) { return ms > 25400 ? 254 : (uint8_t)((ms + 99) / 100); }

void ar_slot_quality_sample(struct ar_slot_quality *q, uint16_t snr, unsigned bad)
{
	q->snr_sum += snr; q->samples++; q->errors += !!bad;
}

void ar_slot_quality_poll(struct ar_slot_quality *q, const struct ar_ap *ap, uint32_t now_ms, uint32_t frame_us)
{
	if (q->state != ap->state || memcmp(q->ground, ap->ground, 4)) {
		memset(q, 0, sizeof *q);
		q->state = ap->state; memcpy(q->ground, ap->ground, 4); q->started_ms = now_ms;
		return;
	}
	uint32_t window = now_ms - q->started_ms;
	if (window < AR_SLOT_REPORT_WINDOW_MS) { return; }
	q->snr = q->samples ? (uint16_t)(q->snr_sum / q->samples) : 0;
	q->shown_samples = byte(q->samples); q->shown_errors = byte(q->errors);
	q->shown_frames = window < 4000 && frame_us ? byte(window * 1000 / frame_us) : 255;
	q->snr_sum = q->samples = q->errors = 0; q->started_ms = now_ms;
}

void ar_slot_report_build(struct ar_slot_report *report, const struct ar_slot_quality quality[AR_SLOT_REPORT_SLOTS],
	struct ar_ap *const slots[AR_SLOT_REPORT_SLOTS], const struct ar_slot_switch *control, uint32_t now_ms)
{
	memset(report, 0, sizeof *report);
	report->active = control->active; memcpy(report->owner, control->owner, 4);
	if (control->rc.faults) {
		memcpy(report->to, control->ground, 4); report->rc_faults = control->rc.faults;
		report->rc_channel = control->rc.channel; report->rc_difference = control->rc.difference;
	}
	report->phase = control->phase; report->asking = control->slot; report->sequence = control->sequence;
	report->left = tenths(ar_slot_switch_left(control, now_ms));
	report->outcome = control->outcome; report->outcome_slot = control->outcome_slot;
	report->outcome_sequence = control->outcome_sequence;
	for (unsigned i = 0; i < AR_SLOT_REPORT_SLOTS; i++) {
		const struct ar_slot_quality *q = &quality[i];
		struct ar_slot_report_entry *entry = &report->slots[i];
		if (slots[i]->state == AR_AP_IDLE) { continue; }
		uint32_t left = ar_ap_hold_left(slots[i], now_ms);
		entry->state = slots[i]->state; memcpy(entry->ground, slots[i]->ground, 4);
		entry->left = left == UINT32_MAX ? AR_SLOT_NO_LIMIT : tenths(left);
		if (q->state != entry->state || memcmp(q->ground, entry->ground, 4)) { continue; }
		entry->down_snr = q->down_snr; entry->down_lost = q->down_lost;
		entry->snr = q->snr; entry->samples = q->shown_samples; entry->errors = q->shown_errors;
		if (q->shown_frames > report->frames) { report->frames = q->shown_frames; }
	}
}

size_t ar_slot_report_append(uint8_t *control, size_t length, size_t capacity,
	const struct ar_slot_report *report, unsigned first)
{
	if (length < 32 || capacity > 200 || length + AR_SLOT_REPORT_HEAD > capacity) { return length; }
	uint8_t *p = control + length, *taken = p + 22;
	p[0] = 'Q'; p[1] = 4; p[2] = report->frames; p[3] = report->active;
	p[4] = report->phase; p[5] = report->asking; p[6] = report->sequence; p[7] = report->left;
	p[8] = report->outcome; p[9] = report->outcome_slot; p[10] = report->outcome_sequence;
	memcpy(p + 11, report->owner, 4); *taken = 0;
	memcpy(p + 15, report->to, 4); p[19] = report->rc_faults; p[20] = report->rc_channel; p[21] = report->rc_difference;
	p += AR_SLOT_REPORT_HEAD; length += AR_SLOT_REPORT_HEAD;
	for (unsigned k = 0; k < AR_SLOT_REPORT_SLOTS; k++) {
		unsigned i = (first + k) % AR_SLOT_REPORT_SLOTS;
		const struct ar_slot_report_entry *entry = &report->slots[i];
		if (!entry->state) { continue; }
		*taken |= (uint8_t)(1u << i);
		if (length + AR_SLOT_REPORT_ENTRY > capacity) { continue; }
		p[0] = (uint8_t)(i << 4 | entry->state); memcpy(p + 1, entry->ground, 4);
		p[5] = (uint8_t)entry->snr; p[6] = (uint8_t)(entry->snr >> 8);
		p[7] = entry->samples; p[8] = entry->errors; p[9] = entry->left;
		p[10] = (uint8_t)entry->down_snr; p[11] = (uint8_t)(entry->down_snr >> 8); p[12] = entry->down_lost;
		p += AR_SLOT_REPORT_ENTRY; length += AR_SLOT_REPORT_ENTRY;
	}
	control[0] = (uint8_t)length; control[2] = ar_ap_checksum(control, length, 2);
	return length;
}

int ar_slot_report_decode(const struct ar_dev_control *control, struct ar_slot_report *report)
{
	size_t used = 32;
	for (unsigned i = 0; i < 6; i++) { used += control->extension[i].length; }
	if (control->length < used + AR_SLOT_REPORT_HEAD) { return -22; }
	size_t rest = control->length - used - AR_SLOT_REPORT_HEAD;
	const uint8_t *p = control->data + used;
	if (p[0] != 'Q' || p[1] != 4 || rest % AR_SLOT_REPORT_ENTRY || rest > AR_SLOT_REPORT_SLOTS * AR_SLOT_REPORT_ENTRY) { return -22; }
	unsigned taken = p[22];
	report->frames = p[2]; report->active = p[3]; report->phase = p[4]; report->asking = p[5];
	report->sequence = p[6]; report->left = p[7]; report->outcome = p[8];
	report->outcome_slot = p[9]; report->outcome_sequence = p[10]; memcpy(report->owner, p + 11, 4);
	memcpy(report->to, p + 15, 4); report->rc_faults = p[19]; report->rc_channel = p[20]; report->rc_difference = p[21];
	for (unsigned i = 0; i < AR_SLOT_REPORT_SLOTS; i++) {
		if (!(taken & (1u << i))) { memset(&report->slots[i], 0, sizeof report->slots[i]); }
	}
	for (p += AR_SLOT_REPORT_HEAD; rest; rest -= AR_SLOT_REPORT_ENTRY, p += AR_SLOT_REPORT_ENTRY) {
		if (p[0] >> 4 >= AR_SLOT_REPORT_SLOTS) { continue; }
		struct ar_slot_report_entry *entry = &report->slots[p[0] >> 4];
		entry->state = p[0] & 15; memcpy(entry->ground, p + 1, 4);
		entry->snr = (uint16_t)(p[5] | p[6] << 8);
		entry->samples = p[7]; entry->errors = p[8]; entry->left = p[9];
		entry->down_snr = (uint16_t)(p[10] | p[11] << 8); entry->down_lost = p[12];
	}
	return 0;
}
