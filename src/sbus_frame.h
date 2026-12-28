// SPDX-License-Identifier: BSD-3-Clause
//
// SBUS frame parser. No hardware dependencies, see tests/test_sbus.c.

#ifndef SBUS_FRAME_H
#define SBUS_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define SBUS_FRAME_SIZE 25
#define SBUS_NUM_CHANNELS 16

struct sbus_frame {
	uint16_t channels[SBUS_NUM_CHANNELS]; // 0..2047
	bool frame_lost; // receiver missed a radio frame; channels are repeats
	bool failsafe;   // receiver has lost the transmitter
};

struct sbus_parser {
	uint8_t buf[SBUS_FRAME_SIZE];
	uint8_t pos;
	bool skip; // ignore everything until the next gap
	uint64_t last_byte_us;
};

void sbus_parser_init(struct sbus_parser *p, uint64_t now_us);

// Feed one received byte; ok is false if it had a UART error. Returns true
// when it completed a valid frame, which is then written to *frame.
bool sbus_parser_byte(struct sbus_parser *p, uint8_t byte, bool ok,
		      uint64_t now_us, struct sbus_frame *frame);

#endif // SBUS_FRAME_H
