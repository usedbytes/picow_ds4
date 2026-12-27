// SPDX-License-Identifier: BSD-3-Clause

#include "sbus_frame.h"

#define SBUS_HEADER 0x0f
#define SBUS_FOOTER 0x00
#define SBUS_FLAG_FRAME_LOST (1 << 2)
#define SBUS_FLAG_FAILSAFE   (1 << 3)

// Bytes within a frame arrive every 120 us and frames are milliseconds
// apart. The header value can also occur in the channel data, so only the
// gap reliably marks the start of a frame.
#define SBUS_GAP_US 1000

void sbus_parser_init(struct sbus_parser *p, uint64_t now_us)
{
	// We may be starting in the middle of a frame
	p->pos = 0;
	p->skip = true;
	p->last_byte_us = now_us;
}

static void decode(const uint8_t *buf, struct sbus_frame *frame)
{
	// 16 channels of 11 bits, packed LSB first
	const uint8_t *data = &buf[1];
	uint32_t bits = 0;
	unsigned int nbits = 0;

	for (unsigned int ch = 0; ch < SBUS_NUM_CHANNELS; ch++) {
		while (nbits < 11) {
			bits |= (uint32_t)*data++ << nbits;
			nbits += 8;
		}
		frame->channels[ch] = bits & 0x7ff;
		bits >>= 11;
		nbits -= 11;
	}

	frame->frame_lost = buf[23] & SBUS_FLAG_FRAME_LOST;
	frame->failsafe = buf[23] & SBUS_FLAG_FAILSAFE;
}

bool sbus_parser_byte(struct sbus_parser *p, uint8_t byte, bool ok,
		      uint64_t now_us, struct sbus_frame *frame)
{
	if (now_us - p->last_byte_us > SBUS_GAP_US) {
		p->pos = 0;
		p->skip = false;
	}
	p->last_byte_us = now_us;

	if (p->skip) {
		return false;
	}

	if (!ok || (p->pos == 0 && byte != SBUS_HEADER)) {
		p->skip = true;
		return false;
	}

	p->buf[p->pos++] = byte;
	if (p->pos < SBUS_FRAME_SIZE) {
		return false;
	}

	p->skip = true;
	if (byte != SBUS_FOOTER) {
		return false;
	}

	decode(p->buf, frame);
	return true;
}
