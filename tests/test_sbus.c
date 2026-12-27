// SPDX-License-Identifier: BSD-3-Clause
//
// Host tests for the SBUS parser and arming logic, run by scripts/test.sh

#include <stdio.h>
#include <string.h>

#include "sbus_frame.h"
#include "sbus_link.h"

#define FLAG_LOST 0x04
#define FLAG_FAILSAFE 0x08
#define BYTE_US 120
#define FRAME_US 9000

static int failures;

#define CHECK(cond) do { \
	if (!(cond)) { \
		printf("%s:%d: %s: FAILED: %s\n", __FILE__, __LINE__, __func__, #cond); \
		failures++; \
	} \
} while (0)

// A receiver, wire and link, fed one frame at a time
struct rig {
	struct sbus_parser parser;
	struct sbus_link link;
	struct sbus_frame frame;
	uint16_t ch[SBUS_NUM_CHANNELS];
	uint64_t now;
};

static void rig_init(struct rig *r)
{
	memset(r, 0, sizeof(*r));
	r->now = 1000000;
	for (int i = 0; i < SBUS_NUM_CHANNELS; i++) {
		r->ch[i] = SBUS_MID;
	}
	r->ch[SBUS_CH_ARM] = 172;
	sbus_parser_init(&r->parser, r->now);
}

// Independent bit-by-bit encoder
static void encode(const uint16_t *ch, uint8_t flags, uint8_t *buf)
{
	memset(buf, 0, SBUS_FRAME_SIZE);
	buf[0] = 0x0f;
	for (int bit = 0; bit < SBUS_NUM_CHANNELS * 11; bit++) {
		if (ch[bit / 11] & (1 << (bit % 11))) {
			buf[1 + bit / 8] |= 1 << (bit % 8);
		}
	}
	buf[23] = flags;
}

// Send bytes after an inter-frame gap; bad is the index of a byte with a
// UART error, or -1. Returns the number of frames decoded.
static int send(struct rig *r, const uint8_t *buf, int len, int bad)
{
	int frames = 0;

	r->now += FRAME_US - SBUS_FRAME_SIZE * BYTE_US;
	for (int i = 0; i < len; i++) {
		r->now += BYTE_US;
		if (sbus_parser_byte(&r->parser, buf[i], i != bad, r->now, &r->frame)) {
			sbus_link_frame(&r->link, &r->frame, r->now);
			frames++;
		}
	}
	return frames;
}

static int send_frame(struct rig *r, uint8_t flags)
{
	uint8_t buf[SBUS_FRAME_SIZE];

	encode(r->ch, flags, buf);
	return send(r, buf, sizeof(buf), -1);
}

static struct control_state poll(struct rig *r)
{
	struct control_state s;

	sbus_link_poll(&r->link, r->now, &s);
	return s;
}

static void arm(struct rig *r)
{
	r->ch[SBUS_CH_ARM] = 172;
	send_frame(r, 0);
	r->ch[SBUS_CH_ARM] = 1811;
	send_frame(r, 0);
}

static void test_channels(void)
{
	struct rig r;

	rig_init(&r);
	for (int i = 0; i < SBUS_NUM_CHANNELS; i++) {
		r.ch[i] = (i * 397 + 172) & 0x7ff;
	}
	CHECK(send_frame(&r, 0) == 1);
	CHECK(memcmp(r.frame.channels, r.ch, sizeof(r.ch)) == 0);
	CHECK(!r.frame.frame_lost && !r.frame.failsafe);

	// Each channel on its own, all bits set
	for (int i = 0; i < SBUS_NUM_CHANNELS; i++) {
		memset(r.ch, 0, sizeof(r.ch));
		r.ch[i] = 0x7ff;
		CHECK(send_frame(&r, 0) == 1);
		CHECK(memcmp(r.frame.channels, r.ch, sizeof(r.ch)) == 0);
	}
}

static void test_flags(void)
{
	struct rig r;

	rig_init(&r);
	CHECK(send_frame(&r, FLAG_LOST) == 1);
	CHECK(r.frame.frame_lost && !r.frame.failsafe);
	CHECK(send_frame(&r, FLAG_FAILSAFE) == 1);
	CHECK(!r.frame.frame_lost && r.frame.failsafe);
	CHECK(send_frame(&r, 0x03) == 1); // CH17/CH18
	CHECK(!r.frame.frame_lost && !r.frame.failsafe);
}

static void test_bad_frames(void)
{
	struct rig r;
	uint8_t buf[SBUS_FRAME_SIZE];
	const uint8_t garbage[] = { 0x55, 0x0f, 0x00, 0x0f, 0xff };

	rig_init(&r);
	encode(r.ch, 0, buf);

	// Each kind of damage costs that frame only
	CHECK(send(&r, garbage, sizeof(garbage), -1) == 0);
	CHECK(send_frame(&r, 0) == 1);
	CHECK(send(&r, buf, 10, -1) == 0);
	CHECK(send_frame(&r, 0) == 1);
	for (int i = 0; i < SBUS_FRAME_SIZE; i++) {
		CHECK(send(&r, buf, sizeof(buf), i) == 0);
		CHECK(send_frame(&r, 0) == 1);
	}
	buf[24] = 0x01;
	CHECK(send(&r, buf, sizeof(buf), -1) == 0);
	CHECK(send_frame(&r, 0) == 1);
}

static void test_start_mid_frame(void)
{
	struct rig r;
	uint8_t buf[2 * SBUS_FRAME_SIZE];

	// Header value in the data must not be taken for a frame start
	rig_init(&r);
	memset(buf, 0, sizeof(buf));
	buf[0] = 0x0f;
	for (int i = 0; i < (int)sizeof(buf); i++) {
		r.now += BYTE_US;
		CHECK(!sbus_parser_byte(&r.parser, buf[i], true, r.now, &r.frame));
	}
	CHECK(send_frame(&r, 0) == 1);
}

static void test_mapping(void)
{
	struct rig r;

	rig_init(&r);
	arm(&r);
	CHECK(poll(&r).throttle == 0 && poll(&r).steering == 0);

	r.ch[SBUS_CH_THROTTLE] = 1811;
	r.ch[SBUS_CH_STEERING] = 172;
	send_frame(&r, 0);
	CHECK(poll(&r).armed && poll(&r).fresh);
	CHECK(poll(&r).throttle == -311);
	CHECK(poll(&r).steering == 312);

	r.ch[SBUS_CH_THROTTLE] = 0; // beyond 100%
	r.ch[SBUS_CH_STEERING] = 2047;
	send_frame(&r, 0);
	CHECK(poll(&r).throttle == PWM_LIMIT);
	CHECK(poll(&r).steering == -PWM_LIMIT);

	r.ch[SBUS_CH_THROTTLE] = SBUS_MID + 31;
	r.ch[SBUS_CH_STEERING] = SBUS_MID - 32;
	send_frame(&r, 0);
	CHECK(poll(&r).throttle == 0);
	CHECK(poll(&r).steering == 12);
}

static void test_arming(void)
{
	struct rig r;

	// Nothing received yet
	rig_init(&r);
	CHECK(!poll(&r).armed && !poll(&r).fresh);

	// Switch already on at power-up
	r.ch[SBUS_CH_ARM] = 1811;
	send_frame(&r, 0);
	send_frame(&r, 0);
	CHECK(!poll(&r).armed && poll(&r).fresh);

	arm(&r);
	CHECK(poll(&r).armed);
	r.ch[SBUS_CH_ARM] = SBUS_MID; // middle position is off
	send_frame(&r, 0);
	CHECK(!poll(&r).armed);

	// Flip with throttle applied: needs a new flip, not just centring
	r.ch[SBUS_CH_THROTTLE] = 1500;
	arm(&r);
	CHECK(!poll(&r).armed);
	r.ch[SBUS_CH_THROTTLE] = SBUS_MID;
	send_frame(&r, 0);
	CHECK(!poll(&r).armed);
	arm(&r);
	CHECK(poll(&r).armed);
}

static void test_failsafe(void)
{
	struct rig r;

	rig_init(&r);
	arm(&r);
	send_frame(&r, FLAG_FAILSAFE);
	CHECK(!poll(&r).armed);
	send_frame(&r, 0);
	CHECK(!poll(&r).armed);
	arm(&r);
	CHECK(poll(&r).armed);
}

static void test_timeout(void)
{
	struct rig r;

	// Silence
	rig_init(&r);
	arm(&r);
	r.now += INPUT_TIMEOUT_US - 1;
	CHECK(poll(&r).armed && poll(&r).fresh);
	r.now += 1;
	CHECK(!poll(&r).armed && !poll(&r).fresh);
	send_frame(&r, 0);
	CHECK(!poll(&r).armed && poll(&r).fresh);

	// Silence that ends before anyone polls
	arm(&r);
	r.now += INPUT_TIMEOUT_US;
	send_frame(&r, 0);
	CHECK(!poll(&r).armed);

	// A few lost frames are fine, a stream of nothing else isn't
	arm(&r);
	for (int i = 0; i < 5; i++) {
		send_frame(&r, FLAG_LOST);
	}
	CHECK(poll(&r).armed);
	for (int i = 0; i < INPUT_TIMEOUT_US / FRAME_US; i++) {
		send_frame(&r, FLAG_LOST);
	}
	CHECK(!poll(&r).armed && !poll(&r).fresh);
}

int main(void)
{
	test_channels();
	test_flags();
	test_bad_frames();
	test_start_mid_frame();
	test_mapping();
	test_arming();
	test_failsafe();
	test_timeout();

	printf("%s\n", failures ? "FAILED" : "All SBUS tests passed");
	return failures != 0;
}
