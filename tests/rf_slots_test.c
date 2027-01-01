/* SPDX-License-Identifier: MIT */
/* The radio code built with several uplink slots, on rf_device_test.c's
 * synthetic registers: the air unit with grounds coming and going, then a
 * ground that finds slot TEST_SLOT free. Packets and logins are real, the air
 * and its timing are not. */
#define main rf_device_main
#include "rf_device_test.c"
#undef main
#include "ar_ap.h"
#include "ar_dev.h"
#include "ar_dev_tx.h"
#include "ar_slot_frame.h"
#ifndef TEST_SLOT
#define TEST_SLOT 0
#endif

static const uint8_t air[4] = {5, 6, 7, 9}, us[4] = {1, 2, 3, 4};
static const uint8_t ground_a[4] = {0x11, 0x22, 0x33, 0x44}, ground_b[4] = {0x55, 0x66, 0x77, 0x88};
static uint8_t plan[AR_RF_DEV4_PREFIX + 4];
static struct ar_power_config power;

static void make_plan(const char magic[4], const uint8_t local[4])
{
	memset(plan, 0, sizeof plan);
	memcpy(plan, magic, 4); memcpy(plan + 4, local, 4);
	plan[20] = 0; plan[22] = 2; plan[23] = 2; plan[28] = 25; plan[29] = 6;
	plan[32] = 1; plan[33] = 5; plan[34] = 2;
	plan[40] = plan[41] = 255; plan[42] = 1; plan[43] = 2; plan[48] = 1; plan[60] = 5;
	for (unsigned i = 0; i < 25; i++) { put32(plan + 168 + i * 4, (i / 9) << 16 | ((i / 3) % 3) << 8 | i % 3); }
	put32(plan + 168 + 5 * 4, 65536); put32(plan + 168 + 9 * 4, 258);
	put32(plan + 168, 2); put32(plan + 168 + 2 * 4, 0);
	put32(plan + AR_RF_DEV4_PREFIX, 5770000);
	memset(&power, 0, sizeof power);
	power = (struct ar_power_config){.valid = 0x7fffffff, .closed = {1, 1}, .high_clock = 1,
		.dev_role = magic[0] == 'D', .path_offset = {-1, 1}, .csma_offset = 8};
	for (unsigned i = 0; i < AR_POWER_LEVELS; i++) {
		power.calibration[i][0] = 12 + i; power.calibration[i][1] = 2 * i;
		power.calibration[i][2] = 45 - i; power.calibration[i][3] = 3 * i;
	}
	memcpy(plan + 24, power.calibration[15], 2); memcpy(plan + 26, power.calibration[17] + 2, 2);
}
static unsigned command_users(uint8_t users[20])
{
	const struct ar_command_program *c = ar_rf_command_information();
	for (unsigned i = 0; i < c->count; i++) { users[i] = c->entries[i].bits >> 4 & 15; }
	return c->count;
}
/* One received packet; `user` < 0 leaves the chip's user bitmap empty, as an
 * AP sees it, with the header naming hardware user -user - 1. */
static void packet(int user, const uint8_t *outband, size_t length, const uint8_t *payload, size_t bytes, unsigned port)
{
	static uint8_t sequence;
	size_t size;
	struct ar_mac_payload part = {.data = payload, .length = bytes, .port = port};
	assert(!ar_mac_encode(valid_packet, sizeof valid_packet, sequence++, 0, outband, length,
		bytes ? &part : NULL, bytes ? 1 : 0, &size));
	*reg(0x0a110f88) = user < 0 ? 0 : 1u << user;
	*reg(0x0a110f00) = (uint32_t)(user < 0 ? -user - 1 : user) << 9 | 0x80;
	*reg(0x0a110f90) = (uint32_t)size;
	inject_valid = inject_receive = 1; injected = 0; ar_rf_poll(); ar_rf_poll();
	inject_receive = 0;
}
static void report(int user, const uint8_t id[4], unsigned state, unsigned slot, const uint8_t *payload, size_t bytes, unsigned port)
{
	struct ar_dev_report r = {.state = state, .assigned_slot = slot};
	uint8_t out[16];
	memcpy(r.local, id, 4);
	assert(!ar_dev_report_encode(out, sizeof out, &r));
	packet(user, out, sizeof out, payload, bytes, port);
}
extern const uint8_t *ar_rf_test_air_packet, *ar_rf_test_ground_packet;
static size_t air_control(uint8_t *out)
{
	struct ar_mac_frame f;
	*reg(0x0a110f70) = 8u << 12; *reg(0x0a110f5c) = 128u << 16; irq(19);
	assert(!ar_mac_decode(ar_rf_test_air_packet, 128, &f));
	memcpy(out, f.outband, f.outband_length);
	return f.outband_length;
}
static void ack(int user, const uint8_t id[4], unsigned slot)
{
	uint8_t check = 0, envelope[5];
	for (unsigned i = 0; i < 4; i++) { check = ar_mac_crc8_step(check); }
	assert(!ar_dev_command_encode(envelope, sizeof envelope, 4, &check, 1));
	report(user, id, 2, slot, envelope, sizeof envelope, 0);
}

/* A ground's message: how it hears us, and what it wants. */
static void air_talk(int user, const uint8_t id[4], unsigned action, uint8_t sequence)
{
	const uint8_t payload[AR_SLOT_COMMAND_BYTES] = {(uint8_t)action, sequence, 8, 7, 3};
	uint8_t envelope[4 + AR_SLOT_COMMAND_BYTES];
	assert(!ar_dev_command_encode(envelope, sizeof envelope, AR_SLOT_COMMAND, payload, sizeof payload));
	report(user, id, 2, (unsigned)user, envelope, sizeof envelope, 0);
}
#define AP ar_rf_ap_information()   /* each read refreshes the links' part */
#define INFO ar_rf_slot_information()
static const uint8_t ground_c[4] = {0x21, 0x43, 0x65, 0x87};
/* A frame's two ends: IRQ 17 writes the next header, IRQ 5 changes frames. */
static void air_frame(void) { ticks += AP->frame_us * 40; irq(17); irq(5); }
/* `ms` of them, with the grounds in `who` (slot bits) talking, bit 8 + slot
 * with control. Every ground stays within the windows the frame has. */
static const uint8_t *in_slot[8];
static uint8_t rc_frame[8][25];   /* what each slot's ground sends as control */
/* All channels centred but for two. */
static void rc_set(unsigned slot, unsigned channel, unsigned value, unsigned second, unsigned to)
{
	uint8_t *f = rc_frame[slot]; memset(f, 0, 25); f[0] = 0x0f;
	for (unsigned bit = 0; bit < 176; bit++) {
		unsigned c = bit / 11 + 1, v = c == channel ? value : c == second ? to : 992;
		f[1 + bit / 8] |= (uint8_t)((v >> (bit % 11) & 1) << (bit % 8));
	}
}
/* The flight controller got `count` frames since the last call, all of them
 * this slot's. */
static void controller_got(unsigned slot, unsigned count)
{
	ar_rf_poll(); assert(uart_sent == count * 25);
	for (unsigned i = 0; i < count; i++) { assert(!memcmp(uart_line + 25 * i, rc_frame[slot], 25)); }
	uart_sent = 0;
}
static void air_time(unsigned ms, unsigned who)
{
	for (unsigned t = 0; t < ms; t += 50) {
		uint64_t until = ticks + 50 * 40000;
		while (ticks + AP->frame_us * 40 <= until) { air_frame(); }
		ticks = until;
		for (unsigned i = 0; i < 8; i++) { if (who >> i & 1) { report((int)i, in_slot[i], 2, i, who >> (i + 8) & 1 ? rc_frame[i] : NULL, who >> (i + 8) & 1 ? 25 : 0, 1); } }
	}
}
static unsigned link_events;
static unsigned link_ups;
static void link_only(unsigned id, const uint8_t *data, size_t length, void *context)
{
	(void)id; (void)data; (void)length; (void)context;
	link_events += !id; link_ups += !id && data[1] == 2;
}
static void air_login(unsigned slot, const uint8_t id[4])
{
	report((int)slot, id, 1, 8, NULL, 0, 0); assert(INFO->report.slots[slot].state == AR_AP_LOGIN);
	ack((int)slot, id, slot); assert(INFO->report.slots[slot].state == AR_AP_CONNECTED && !memcmp(INFO->report.slots[slot].ground, id, 4));
	in_slot[slot] = id;
}
static void windows_are(unsigned count)
{
	uint8_t users[20], c[200];
	assert(INFO->windows == count && command_users(users) == count + 2 && users[0] == 8);
	for (unsigned i = 0; i < count; i++) { assert(users[2 + i] == i); }
	assert(AP->frame_us == 4651 + (count - 1) * 1351);
	size_t n = 6;
	for (unsigned i = 0; i < 9 && n == 6; i++) { n = air_control(c); }
	assert(n > 32 && c[4] == (1u << count) - 1);
}
static void air_tests(void)
{
	for (unsigned i = 0; i < 8; i++) { rc_set(i, 5, 1811, 0, 0); }
	make_plan("AP04", us);
	assert(!ar_rf_prepare_config(5770000, 4, plan, sizeof plan, 0, &power));
	uint8_t grounds[402] = {0, 8};
	memcpy(grounds + 2, ground_a, 4); memcpy(grounds + 6, ground_b, 4); memcpy(grounds + 10, ground_c, 4);
	for (unsigned i = 3; i < 8; i++) { memset(grounds + 2 + 4 * i, (int)(0xa0 + i), 4); }
	assert(!ar_rf_host_candidates(grounds, sizeof grounds));
	assert(!ar_rf_host_control(0, 0));

	/* Nobody: one short window, as stock's short frame. */
	windows_are(1);
	for (unsigned i = 0; i < 4; i++) { assert(*reg(0x0a110a10 + 4 * i) == 0x07a307a3); }
	for (unsigned i = 0; i < 8; i++) { assert(*reg(0x0a1109a0 + 8 * i) == 0x3cb0012a); }
	assert((*reg(0x0a110b84) >> 16 & 255) == (1 ^ 2 ^ 3 ^ 4));   /* its identity, from the start */

	/* A is in: in control, and a second window opens - counted down in the
	 * headers, the frame changing with the count's end and not before. */
	air_login(0, ground_a); report(0, ground_a, 2, 0, NULL, 0, 0);
	assert(!INFO->report.active && !memcmp(INFO->report.owner, ground_a, 4) && INFO->windows == 1);
	unsigned frames = 0, last = 99, counted = 0;
	while (INFO->windows == 1) {
		unsigned w0 = *reg(0x0a110b8c), w1 = *reg(0x0a110b90);
		unsigned command = w0 >> 8 & 15, life = (w0 >> 12 & 15) | (w0 >> 16 & 1) << 4;
		if (command == 8) { assert((w0 >> 24 & 15) == 9 && (w1 & 255) == 2 && life < last); last = life; counted++; }
		report(0, ground_a, 2, 0, NULL, 0, 0); air_frame(); assert(++frames < 400);
	}
	assert(counted >= 7 && last == 2);   /* 1 goes out in the frame that ends with the change */ windows_are(2);

	/* B, C: each gets a free window of its own, A's never moves. */
	air_time(100, 1); air_login(1, ground_b); air_time(500, 3); windows_are(3);
	air_login(2, ground_c); air_time(500, 7); windows_are(4);
	assert(!AP->drops && !AP->guest_drops && !INFO->report.active);
	/* Without the chip's user bit the header names the slot. */
	uint32_t packets = AP->guest_packets; report(-3, ground_c, 2, 2, NULL, 0, 0); assert(AP->guest_packets == packets + 1);

	/* Only the one in control is passed on. */
	static const uint8_t sbus[5] = {0x0f, 1, 2, 3, 4};
	forwarded_count = 0;
	report(1, ground_b, 2, 1, sbus, sizeof sbus, 3); report(2, ground_c, 2, 2, sbus, sizeof sbus, 1);
	report(0, ground_b, 2, 0, sbus, sizeof sbus, 3); assert(!forwarded_count && AP->foreign_payloads == 1);
	report(0, ground_a, 2, 0, sbus, sizeof sbus, 3); assert(forwarded_count == 1 && forwarded_port == 3);

	/* Each slot's measurement is its own. */
	for (unsigned i = 0; i < 150; i++) {
		ticks += 8 * 40000;
		for (unsigned u = 0; u < 3; u++) { *reg(0x0a110ea0 + 8 * u) = 360 * (u + 1); *reg(0x0a110f08 + 4 * u) = u == 2 && !(i & 3); *reg(0x0a110fbc) = u << 20; irq(12); }
		if (!(i & 7)) { report(0, ground_a, 2, 0, NULL, 0, 0); report(1, ground_b, 2, 1, NULL, 0, 0); report(2, ground_c, 2, 2, NULL, 0, 0); }
	}
	const struct ar_slot_report_entry *at = INFO->report.slots;
	assert(at[0].snr == 360 && at[1].snr == 720 && at[2].snr == 1080 && !at[0].errors && !at[1].errors && at[2].errors > 10);
	assert(at[0].left == AR_SLOT_NO_LIMIT && at[1].left < 50 && at[2].left < 50);

	/* Their time is up though they still talk: gone, and their windows too. */
	air_time(6000, 7); (void)INFO;
	assert(at[0].state == 2 && !at[1].state && !at[2].state && AP->state == AR_AP_CONNECTED && !AP->drops);
	windows_are(2);

	/* C from slot 1 while B leaves it... B first, then C above it: a hole
	 * below C is where the next one goes, and C does not move. */
	air_login(1, ground_b); air_time(300, 3); air_login(2, ground_c); air_time(100, 7);
	air_talk(2, ground_c, AR_SLOT_REQUEST, 50); INFO;
	assert(INFO->report.phase == AR_SWITCH_ASKING && INFO->report.asking == 2 && at[2].left == AR_SLOT_NO_LIMIT && at[1].left < 50);
	air_time(5000, 7); INFO; assert(!at[1].state && at[2].state == 2); windows_are(3);
	air_talk(1, ground_b, AR_SLOT_ACCEPT, 50); assert(INFO->report.phase == AR_SWITCH_ASKING);

	/* A agrees: first both are heard and A flies, then C does, from slot 2. */
	air_time(500, 0x505); air_talk(0, ground_a, AR_SLOT_ACCEPT, 50); forwarded_count = 0;
	/* The flight controller's line: A's frames alone, then C's alone. */
	assert(INFO->rc.divisor == 250 && (*reg(0x0a10a02c) & 0xff0) == 0x330);
	rc_set(2, 5, 1811, 3, 1000); ar_rf_poll(); uart_sent = 0;
	air_time(4800, 0x505); assert(!INFO->report.active && INFO->report.phase == AR_SWITCH_CHECKING && forwarded_count == 96);
	controller_got(0, 96);
	while (!INFO->report.active) { uart_sent = 0; air_time(50, 0x505); } assert(INFO->report.active == 2 && INFO->report.phase == AR_SWITCH_TRIAL);
	ar_rf_poll(); uart_sent = 0; air_time(500, 0x505); controller_got(2, 10);
	air_time(200, 5); controller_got(2, 0);   /* nothing comes, nothing goes */
	forwarded_count = 0; report(0, ground_a, 2, 0, sbus, sizeof sbus, 1); assert(!forwarded_count);
	report(2, ground_c, 2, 2, sbus, sizeof sbus, 1); assert(forwarded_count == 1);
	uint8_t status[300]; assert(!ar_rf_host_status(0x3ff, status) && status[252] == 2 && !memcmp(status + 254, ground_c, 4));
	/* C stops sending control: A again at once. */
	air_time(400, 0x105 | 0); INFO;
	assert(!INFO->report.active && INFO->report.outcome == AR_OUTCOME_GIVEN_BACK && !memcmp(INFO->report.owner, ground_a, 4));
	ar_rf_poll(); uart_sent = 0; air_time(200, 0x505); controller_got(0, 4);

	/* C disarmed and its throttle elsewhere, seen at the request and told to C
	 * by its address; even agreed to, control does not move. */
	rc_set(2, 5, 172, 3, 1400);
	air_talk(2, ground_c, AR_SLOT_REQUEST, 60); air_time(200, 0x505); INFO;
	assert(INFO->report.phase == AR_SWITCH_ASKING && !memcmp(INFO->report.to, ground_c, 4));
	assert(INFO->report.rc_faults == (AR_RC_ARM | AR_RC_STICK) && INFO->report.rc_channel == 5 && INFO->report.rc_difference == 99);
	{
		uint8_t c[200]; size_t n = 6; struct ar_dev_control heard; struct ar_slot_report sent;
		for (unsigned i = 0; i < 9 && n == 6; i++) { n = air_control(c); }
		assert(!ar_dev_control_decode(c, n, &heard) && !ar_slot_report_decode(&heard, &sent) && !memcmp(sent.to, ground_c, 4) && sent.rc_channel == 5);
	}
	air_talk(0, ground_a, AR_SLOT_ACCEPT, 60); air_time(7000, 0x505); INFO;
	assert(!INFO->report.active && INFO->report.phase == AR_SWITCH_CHECKING && INFO->report.rc_faults);
	rc_set(2, 5, 1811, 3, 1400); air_time(200, 0x505); assert(!INFO->report.active && INFO->report.rc_faults == AR_RC_STICK && INFO->report.rc_channel == 3);
	/* Put right: it moves. Given back again for the next part. */
	rc_set(2, 5, 1811, 0, 0); air_time(500, 0x505); assert(INFO->report.active == 2 && !INFO->report.rc_faults);
	air_time(400, 0x105); assert(!INFO->report.active);

	/* Once more and kept; A's visit ends, the broadcast goes on for C. */
	air_talk(2, ground_c, AR_SLOT_REQUEST, 51); air_talk(0, ground_a, AR_SLOT_ACCEPT, 51);
	ar_rf_set_event_callback(link_only, NULL); link_events = 0;
	air_time(8500, 0x505); assert(INFO->report.active == 2 && INFO->report.outcome == AR_OUTCOME_KEPT);
	air_time(5500, 0x505); INFO; assert(!at[0].state && at[2].state == 2);
	assert(!link_events);   /* the host saw no link loss */
	memset(transmit_source, 0x5a, sizeof transmit_source); transmit_remaining = 8; transmit_commits = 0;
	ar_rf_set_tx_callbacks(transmit_peek, transmit_commit, transmit_source);
	*reg(0x0a110f70) = 8u << 12; *reg(0x0a110f5c) = 512u << 16; irq(19);
	assert(transmit_commits == 1 && !transmit_remaining);
	ar_rf_set_tx_callbacks(NULL, NULL, NULL);

	/* C is lost, B takes a slot: no control for B. C back elsewhere: its own. */
	air_time(1500, 0); INFO; assert(!at[2].state && INFO->report.active == AR_SWITCH_NOBODY); windows_are(1);
	air_login(0, ground_b); air_time(300, 1); assert(INFO->report.active == AR_SWITCH_NOBODY); windows_are(2);
	forwarded_count = 0; report(0, ground_b, 2, 0, sbus, sizeof sbus, 1); assert(!forwarded_count);
	air_login(1, ground_c); air_time(50, 3); assert(INFO->report.active == 1);

	/* Slot 0's ground lets go in the middle of a countdown: the count goes on
	 * (the others follow it), then the frame is put right. */
	assert(INFO->windows == 2 && (*reg(0x0a110b8c) >> 8 & 15) == 8);
	report(0, ground_b, 1, 8, NULL, 0, 0); INFO; assert(at[0].state != 2);
	unsigned seen = 0;
	for (unsigned i = 0; i < 12; i++) { report(1, ground_c, 2, 1, NULL, 0, 0); air_frame(); seen |= 1u << INFO->windows; }
	assert(seen >> 3 & 1);
	air_time(2500, 2); windows_are(2); assert(INFO->report.active == 1);

	/* All eight. */
	in_slot[1] = ground_c;
	for (unsigned i = 0; i < 8; i++) {
		static uint8_t more[8][4];
		if (i == 1) { continue; }
		memset(more[i], (int)(0xa0 + (i > 2 ? i : 3)), 4);
		if (i == 0) { memcpy(more[i], ground_a, 4); } else if (i == 2) { memcpy(more[i], ground_b, 4); }
		air_login(i, more[i]);
		unsigned who = (1u << (i + 1)) - 1; who |= 2; air_time(250, who);
	}
	windows_are(8); INFO;
	for (unsigned i = 0; i < 8; i++) { assert(at[i].state == 2); }
	assert(INFO->report.active == 1 && AP->frame_us == 14108);
	air_time(6000, 255); windows_are(2); INFO; assert(at[1].state == 2 && INFO->report.active == 1);
	assert(!ar_rf_host_control(1, 0));
}

/* The slot command in the ground's next uplink packets, if it sends one. */
static int told(uint8_t payload[AR_SLOT_COMMAND_BYTES])
{
	for (unsigned i = 0; i < 4; i++) {
		struct ar_mac_frame f; struct ar_mac_payload p;
		*reg(0x0a110f70) = 0; *reg(0x0a110f5c) = 64u << 16; irq(19);
		const struct ar_rf_rx_info *rx = ar_rf_receive_information();
		assert(!ar_mac_decode(rx->last_tx_extended, rx->last_tx_length, &f)); irq(11);
		if (!f.descriptor_count || ar_mac_payload_at(&f, 0, &p) || p.port || p.length != 4 + AR_SLOT_COMMAND_BYTES || p.data[1] != AR_SLOT_COMMAND) { continue; }
		memcpy(payload, p.data + 4, AR_SLOT_COMMAND_BYTES); return 1;
	}
	return 0;
}
/* An air unit of ar_ap.c with `windows` windows and these numbers: one full
 * control, with what comes before it, heard by the ground. */
static struct ar_ap aps[8];
static struct ar_ap *const at_air[8] = {&aps[0], &aps[1], &aps[2], &aps[3], &aps[4], &aps[5], &aps[6], &aps[7]};
static unsigned windows;
static struct ar_slot_report numbers;
static void hear(void)
{
	uint8_t c[200]; size_t n, full;
	do {
		for (unsigned i = 0; i < 8; i++) { numbers.slots[i].state = aps[i].state; memcpy(numbers.slots[i].ground, aps[i].ground, 4); }
		n = full = ar_ap_slots_control(at_air, windows, c, sizeof c); n = ar_slot_report_append(c, n, sizeof c, &numbers, 0);
		packet(8, c, n, NULL, 0, 0);
	} while (full == 6);
}
static void sweep(void) { ticks += ar_rf_receive_information()->search_frame_us * 40; irq(5); }
/* Its frame: one window of its own, as user 0, the others waited out. */
static void frame_is(unsigned count, unsigned own)
{
	uint8_t users[20];
	assert(command_users(users) == count + 2 && users[0] == 8);
	for (unsigned i = 0; i < count; i++) { assert(users[2 + i] == (i == own ? 0 : 14)); }
	assert(ar_rf_receive_information()->search_frame_us == 4651 + (count - 1) * 1351);
	assert((*reg(0x0a110a00) & 0xffff) == 0x07a3 && (*reg(0x0a110b00) >> 18 & 7) == 1);
	assert(((*reg(0x0a110988) & 0xffff) | *reg(0x0a11098c) >> 28 << 16) == AR_SLOT_WAIT(0x07a3));
}
static void silent(void) { assert(*reg(0x0a110800) & 4); assert(!ar_rf_receive_information()->acquisition_ready); }
/* From a free slot to a link in it. */
static void ground_login(struct ar_ap *mine)
{
	const struct ar_rf_rx_info *rx = ar_rf_receive_information(); struct ar_mac_frame f;
	for (unsigned i = 0; i < 6 && !rx->acquisition_ready; i++) { hear(); sweep(); }
	assert(rx->acquisition_ready && rx->transition_status == 1 && !(*reg(0x0a110800) & 4) && rx->assigned_slot == 8);
	*reg(0x0a110f70) = 0; *reg(0x0a110f5c) = 64u << 16; irq(19);
	assert(!ar_mac_decode(rx->last_tx_packet, 24, &f) && f.outband_length == 16); irq(11);
	assert(ar_ap_report(mine, f.outband, 16, 1) >= 0 && mine->state == AR_AP_LOGIN && !memcmp(mine->ground, us, 4));
	hear(); assert(rx->dev_state == 2 && rx->assigned_slot == mine->slot && INFO->own_slot == mine->slot);
	mine->state = AR_AP_CONNECTED;
}
/* `count` frames of video, as the broadcast carries it: all of it must reach
 * the host, and the receiver must not be restarted for a search meanwhile. */
static void watch(unsigned count)
{
	static const uint8_t video[6] = {1, 2, 3, 4, 5, 6};
	const struct ar_rf_rx_info *rx = ar_rf_receive_information();
	uint32_t searches = rx->search_restarts; uint8_t c[200], status[300];
	forwarded_count = 0;
	for (unsigned i = 0; i < count; i++) {
		size_t n = ar_ap_slots_control(at_air, windows, c, sizeof c);
		if (n > 6) { n = ar_slot_report_append(c, n, sizeof c, &numbers, 0); }
		packet(8, c, n, video, sizeof video, 4); sweep();
	}
	assert(forwarded_count == count && forwarded_port == 4 && rx->search_restarts == searches);
	assert(!ar_rf_host_status(0x3ff, status) && status[252] == 2 && !memcmp(status + 254, air, 4));
}
/* A frame from the remote control, `channel16` telling them apart; then the
 * next uplink packets, as many as `packets`: how many carried it. */
static unsigned remote(unsigned channel16, unsigned packets)
{
	const struct ar_rf_rx_info *rx = ar_rf_receive_information(); unsigned found = 0;
	ticks += 5 * 40000; rc_set(7, 5, 1811, 16, channel16);
	memcpy(uart_in, rc_frame[7], 25); uart_waiting = 25; uart_at = 0; ar_rf_poll(); assert(uart_at == 25);
	for (unsigned i = 0; i < packets; i++) {
		struct ar_mac_frame f; struct ar_mac_payload p;
		*reg(0x0a110f70) = 0; *reg(0x0a110f5c) = 128u << 16; irq(19); irq(11);
		assert(!ar_mac_decode(ar_rf_test_ground_packet, rx->last_tx_length, &f));
		for (unsigned d = 0; d < f.descriptor_count; d++) {
			if (ar_mac_payload_at(&f, d, &p) || p.port != 1) { continue; }
			assert(p.length == 25 && !memcmp(p.data, rc_frame[7], 25)); found++;
		}
	}
	return found;
}
static void ground_tests(void)
{
	make_plan("DEV4", us);
	assert(!ar_rf_prepare_config(5770000, 4, plan, sizeof plan, 1, &power));
	uint8_t candidates[402] = {0, 1};
	memcpy(candidates + 2, air, 4);
	assert(!ar_rf_host_candidates(candidates, sizeof candidates));
	if (ar_rf_information()->phase != AR_RF_RECEIVING) { assert(!ar_rf_host_control(0, 0)); }
	const struct ar_rf_rx_info *rx = ar_rf_receive_information();
	ar_rf_set_event_callback(link_only, NULL); link_events = link_ups = 0;
	*reg(0x0a110fa8) = 0x300;
	frame_is(1, 0); silent();
	assert((*reg(0x0a110de0) & 255) == (5 ^ 6 ^ 7 ^ 9));   /* it listens for the AP's own identity */

	struct ar_ap_config config = {.ground_count = 2, .status = 0x50, .login_value = 15, .timeout_ms = 1000};
	memcpy(config.local, air, 4); memcpy(config.grounds[0], ground_a, 4); memcpy(config.grounds[1], us, 4);
	for (unsigned i = 0; i < 8; i++) { ar_ap_init(&aps[i], &config, (uint8_t)(10 + 30 * i)); aps[i].slot = (uint8_t)i; }
	for (unsigned i = 0; i != TEST_SLOT; i++) { aps[i].state = AR_AP_CONNECTED; memset(aps[i].ground, (int)(0xa0 + i), 4); }
	windows = TEST_SLOT + 1; numbers.active = TEST_SLOT ? 0 : AR_SWITCH_NOBODY; numbers.frames = 62;
	struct ar_ap *mine = &aps[TEST_SLOT];
	uint8_t action = AR_SLOT_VISIT; assert(ar_rf_host_slot_action(&action, 1) == -16);   /* nobody heard yet */
	if (TEST_SLOT) {
		/* Control is another's: it takes the frame, listens and says nothing,
		 * until its pilot wants a slot. Its window comes first, TX after. */
		memcpy(numbers.owner, ground_a, 4);
		hear(); sweep(); frame_is(1, 0); hear(); frame_is(1, 0); sweep(); frame_is(windows, 0);
		for (unsigned i = 0; i < 40; i++) { hear(); sweep(); silent(); }
		/* It watches: the host has a link and the video, and what the host
		 * sends meanwhile is dropped, not kept for a later login. */
		assert(link_events == 1 && link_ups == 1); watch(200); silent(); assert(link_events == 1);
		assert((*reg(0x0a110bf0) & 7) == 1);
		memset(transmit_source, 0x5a, sizeof transmit_source); transmit_remaining = 8; transmit_commits = 0;
		ar_rf_set_tx_callbacks(transmit_peek, transmit_commit, transmit_source);
		hear(); assert(transmit_commits && !transmit_remaining); ar_rf_set_tx_callbacks(NULL, NULL, NULL);
		assert(INFO->updates > 40 && INFO->own_slot == 255 && INFO->windows == windows);
		assert(!ar_rf_host_slot_action(&action, 1)); hear(); silent(); sweep(); frame_is(windows, TEST_SLOT); silent();
		action = AR_SLOT_CANCEL;
	}
	ground_login(mine); watch(40); assert(link_events == 1);

	/* The broadcast's data reaches its host, and compact forms keep it. */
	static const uint8_t video[6] = {1, 2, 3, 4, 5, 6};
	uint8_t c[200]; size_t n;
	forwarded_count = 0;
	for (unsigned i = 0; i < 16; i++) { n = ar_ap_slots_control(at_air, windows, c, sizeof c); packet(8, c, n, video, sizeof video, 4); assert(rx->dev_state == 2); }
	assert(forwarded_count == 16 && forwarded_port == 4);
	if (TEST_SLOT) { assert(!ar_rf_mcs_information()->requests); }   /* not the one that steers */

	/* A window added and dropped: at the counted IRQ 5, its own in place,
	 * whichever of the headers came through. */
	for (unsigned heard = 0; heard < 3; heard++) {
		unsigned more = TEST_SLOT + 2 - (heard & 1), was = (unsigned)INFO->windows;
		for (unsigned life = 10; life > 2; life--) {
			const uint8_t word[4] = {9, (uint8_t)more, 0, 0};
			if (heard != 1 || life == 7) { ticks += 2000 * 40; ap_command(8, life, word, 4); ticks -= 2000 * 40; }
			sweep(); frame_is(was, TEST_SLOT);
		}
		sweep(); frame_is(more, TEST_SLOT); windows = more; hear(); hear(); sweep(); frame_is(more, TEST_SLOT);
		assert(rx->dev_state == 2);
	}
	/* Every header lost: the broadcast itself tells, the link stays. */
	windows = TEST_SLOT + 1; hear(); hear(); sweep(); frame_is(windows, TEST_SLOT); assert(rx->dev_state == 2);

	/* The pilot's word reaches the air unit in the next packets. */
	unsigned other = !TEST_SLOT;
	if (!TEST_SLOT) { windows = 2; aps[1].state = AR_AP_CONNECTED; memset(aps[1].ground, 0xa1, 4); hear(); hear(); sweep(); }
	numbers.active = (uint8_t)other; hear();
	action = AR_SLOT_ACCEPT; assert(ar_rf_host_slot_action(&action, 1) == -2);
	action = 9; assert(ar_rf_host_slot_action(&action, 1) == -22);
	assert(!remote(993, 6) && !INFO->rc.allowed && INFO->rc.in);   /* in a slot, but only to be measured */
	action = AR_SLOT_REQUEST; assert(!ar_rf_host_slot_action(&action, 1));
	uint8_t said[AR_SLOT_COMMAND_BYTES];
	assert(told(said) && said[0] == AR_SLOT_REQUEST); uint8_t sequence = said[1];
	numbers.phase = AR_SWITCH_ASKING; numbers.asking = TEST_SLOT; numbers.sequence = sequence; numbers.left = 100;
	hear(); ticks += 300 * 40000; assert(told(said) && !said[0]);   /* taken: only how we hear it */
	assert(remote(994, 6) == 1 && INFO->rc.allowed);
	assert(ar_rf_host_slot_action(&action, 1) == -16);
	action = AR_SLOT_CANCEL; assert(!ar_rf_host_slot_action(&action, 1) && told(said) && said[0] == AR_SLOT_CANCEL && said[1] == sequence);

	/* Asked of us: the pilot's answer, once; else the rule's in the last second. */
	numbers.phase = 0; hear(); assert(!remote(995, 6) && !INFO->rc.allowed);   /* refused, or over */
	numbers.phase = 0; numbers.active = TEST_SLOT; memcpy(numbers.owner, us, 4); hear();
	assert(remote(996, 6) == 1);   /* in control: each frame once */
	assert(ar_rf_host_slot_action(&(uint8_t){AR_SLOT_REQUEST}, 1) == -16);   /* ours already */
	numbers.phase = AR_SWITCH_ASKING; numbers.asking = (uint8_t)other; numbers.sequence = 77; hear();
	action = AR_SLOT_REFUSE; assert(!ar_rf_host_slot_action(&action, 1) && told(said) && said[0] == AR_SLOT_REFUSE && said[1] == 77);
	numbers.left = 5; hear();
	for (unsigned i = 0; i < 8; i++) { if (told(said)) { assert(said[0] == AR_SLOT_REFUSE || !said[0]); } }
	for (unsigned better = 0; better < 2; better++) {
		numbers.phase = 0; hear();
		numbers.slots[TEST_SLOT].snr = better ? 360 : 3600; numbers.slots[other].snr = better ? 3600 : 360;
		numbers.slots[TEST_SLOT].samples = numbers.slots[other].samples = 62;
		numbers.phase = AR_SWITCH_ASKING; numbers.sequence = (uint8_t)(80 + better); numbers.left = 90; hear();
		ticks += 300 * 40000; assert(told(said) && !said[0]);
		numbers.left = 9; hear();
		assert(told(said) && said[0] == (AR_SLOT_AUTO | (better ? AR_SLOT_ACCEPT : AR_SLOT_REFUSE)) && said[1] == 80 + better);
	}
	numbers.phase = 0; hear(); assert(rx->dev_state == 2);

	/* Given away: on the air through the trial, to be there should it come
	 * back, and off once the other has it for good. */
	numbers.phase = AR_SWITCH_TRIAL; numbers.active = (uint8_t)other; numbers.asking = (uint8_t)other; hear();
	assert(remote(997, 6) == 1);
	numbers.phase = 0; hear(); assert(!remote(998, 6));
	numbers.active = TEST_SLOT; hear(); assert(remote(999, 6) == 1);
	/* The host's data is not crowded out; an old frame is not sent. */
	memset(transmit_source, 0x5a, sizeof transmit_source); transmit_remaining = 8; transmit_commits = 0;
	ar_rf_set_tx_callbacks(transmit_peek, transmit_commit, transmit_source);
	unsigned sent = 0, rounds = 0; while (!transmit_commits) { sent += remote(1000 + rounds, 1); assert(++rounds < 8); }
	assert(sent >= 2); ar_rf_set_tx_callbacks(NULL, NULL, NULL);
	{ uint32_t before = INFO->rc.sent; remote(1010, 0); ticks += 60 * 40000; (void)told(said); (void)told(said); assert(INFO->rc.sent == before); }

	/* A message about our control is ours; another ground's is dropped. */
	memcpy(numbers.to, us, 4); numbers.rc_faults = AR_RC_ARM; numbers.rc_channel = 5; numbers.rc_difference = 99; hear();
	assert(INFO->report.rc_faults == AR_RC_ARM && INFO->report.rc_channel == 5 && INFO->report.rc_difference == 99);
	memcpy(numbers.to, ground_b, 4); hear(); assert(!INFO->report.rc_faults && !INFO->report.rc_channel && !INFO->report.to[0]);
	memset(numbers.to, 0, 4); numbers.rc_faults = numbers.rc_channel = numbers.rc_difference = 0;

	/* Its control goes up whichever slot it has; the air unit sorts it out. */
	memset(transmit_source, 0x5a, sizeof transmit_source); transmit_remaining = 8; transmit_commits = 0;
	ar_rf_set_tx_callbacks(transmit_peek, transmit_commit, transmit_source);
	for (unsigned i = 0; i < 3 && !transmit_commits; i++) { (void)told(said); }
	assert(transmit_commits == 1); ar_rf_set_tx_callbacks(NULL, NULL, NULL);

	/* Lost while in control: it lets go and comes back by itself. */
	mine->state = AR_AP_IDLE; memset(mine->ground, 0, 4); mine->token++; numbers.active = AR_SWITCH_NOBODY;
	for (unsigned i = 0; i < 9 && rx->dev_state == 2; i++) { hear(); }
	assert(rx->dev_state != 2); ground_login(mine);

	/* Not its control any more and its visit over: silent, still listening. */
	memcpy(numbers.owner, ground_a, 4); hear();
	mine->state = AR_AP_IDLE; memset(mine->ground, 0, 4); mine->token++;
	uint32_t updates = INFO->updates;
	for (unsigned i = 0; i < 60; i++) { hear(); sweep(); }
	silent(); assert(INFO->updates > updates + 50);
	/* In and out of slots all this while: one link and one receiver for the
	 * host, and the uplink starts afresh in the next slot. */
	watch(100); silent(); assert(link_events == 1 && !ar_rf_recovery_information()->attempts);

	/* Two want the one free slot and the other gets it: quiet at once, then
	 * after a while the next free one. */
	action = AR_SLOT_REQUEST; numbers.active = (uint8_t)other; assert(!ar_rf_host_slot_action(&action, 1));
	for (unsigned i = 0; i < 6 && !rx->acquisition_ready; i++) { hear(); sweep(); }
	assert(rx->acquisition_ready);
	mine->state = AR_AP_LOGIN; memcpy(mine->ground, ground_b, 4); hear(); hear(); silent();
	mine->state = AR_AP_CONNECTED; windows++; if (!TEST_SLOT) { aps[2].state = AR_AP_IDLE; }
	struct ar_ap *next = &aps[TEST_SLOT ? TEST_SLOT + 1 : 2]; windows = next->slot + 1u;
	unsigned waited = 0;
	while (!rx->acquisition_ready) { hear(); sweep(); ticks += 5 * 40000; assert(++waited < 120); }
	ground_login(next); frame_is(windows, next->slot);
	assert(told(said) && said[0] == AR_SLOT_REQUEST);   /* the request went with it */

	/* Nobody understood: it stops by itself and tries again later. */
	next->state = AR_AP_IDLE; memset(next->ground, 0, 4); next->token++; numbers.phase = 0;
	for (unsigned i = 0; i < 9 && rx->dev_state == 2; i++) { hear(); }
	unsigned on = 0, off = 0, tries = 0, before = 0;
	for (unsigned i = 0; i < 600; i++) { hear(); sweep(); ticks += 5 * 40000; unsigned now_on = rx->acquisition_ready; tries += now_on && !before; before = now_on; if (now_on) { on++; } else { off++; } }
	assert(tries >= 3 && tries <= 15 && on && off);
	watch(20); assert(link_events == 1 && !ar_rf_recovery_information()->attempts);

	/* The air unit is gone: the host is told, and the search begins again. */
	uint32_t searches = rx->search_restarts; inject_valid = 0;
	for (unsigned i = 0; i < 9; i++) { ticks += 100 * 40000; ar_rf_poll(); } assert(link_events == 1);
	for (unsigned i = 0; i < 20; i++) { ticks += 100 * 40000; ar_rf_poll(); }
	uint8_t status[300]; assert(link_events >= 2 && link_events <= 3 && link_ups == 1);   /* a rebuilt receiver says so once more */
	assert(!ar_rf_host_status(0x3ff, status) && status[252] != 2);
	for (unsigned i = 0; i < 20; i++) { ticks += 100 * 40000; ar_rf_poll(); }
	assert(ar_rf_receive_information()->search_restarts != searches);
	/* And back: a link again. */
	hear(); hear(); assert(link_ups == 2); watch(20);
}

int main(void)
{
	*reg(0x0a104080) = 0x80000000; *reg(0x001400a4) = 4; *reg(0x0014009c) = 0x00010000;
	*reg(0x0a1060c8) = 0x80000000;
	assert(!ar_rf_probe());
	uint8_t pins[40] = {0}, records[704 * 8] = {0};
	for (unsigned i = 0; i < 10; i++) { pins[i * 4] = i / 5; pins[i * 4 + 1] = i % 5; pins[i * 4 + 2] = 3; }
	assert(!ar_rf_setup_pins(pins, sizeof pins));
	for (unsigned i = 0; i < 704; i++) { records[i * 8] = i * 4; records[i * 8 + 1] = (i * 4) >> 8; }
	assert(!ar_rf_load_defaults(records, sizeof records));
	*reg(0x0a1100e0) = 0xff00006f; *reg(0x0a110fa8) = 0x300; *reg(0x0a110360) = 6;
	*reg(0x0a1104f0) = 0x8483; *reg(0x0a1104f4) = 0x868500;
	assert(!ar_rf_calibrate());
	*reg(0x0a110fa0) = 0xf700; *reg(0x0a110fa4) = 0xaa991007;
	assert(!ar_rf_setup_psram());
	*reg(0x0a110984) = 0x2210009c;   /* the boards' default: 100 us to prepare */
	*reg(0x0a110f88) = *reg(0x0a110f90) = *reg(0x0a110f00) = 0;
	ar_rf_set_payload_callback(receive_payload, forwarded);
	if (!TEST_SLOT) { air_tests(); }
	ground_tests();
	printf("several-slot radio code passed (ground in slot %u)\n", TEST_SLOT);
	return 0;
}
