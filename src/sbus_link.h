// SPDX-License-Identifier: BSD-3-Clause
//
// Arming, link supervision and channel mapping for the SBUS control source.
// No hardware dependencies, see tests/test_sbus.c.

#ifndef SBUS_LINK_H
#define SBUS_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "control.h"
#include "sbus_frame.h"

// Channel assignment, counting from 0 (AETR order on the transmitter).
// Throttle is on the elevator stick because that one springs back to centre.
// Don't use CH16: the XM+ can replace it with RSSI.
#define SBUS_CH_STEERING 0 // CH1
#define SBUS_CH_THROTTLE 1 // CH2
#define SBUS_CH_ARM      4 // CH5

// FrSky sends 172..1811 for -100%..+100%
#define SBUS_MID 992
#define SBUS_HALF_RANGE 820

// Dead zone around centre for both axes, in promille of the half-range:
// 40 -> +-32 counts
#define SBUS_DEADZONE_PROMILLE 40

// The arm switch is on above this, so the middle of a 3-position switch
// counts as off
#define SBUS_ARM_THRESHOLD 1400

struct sbus_link {
	uint16_t channels[SBUS_NUM_CHANNELS]; // from the last good frame
	uint64_t last_good_us;                // 0 if there was none yet
	bool armed;
	bool seen_off; // arm switch was off since the link came up/disarmed
};

// Handle a received frame
void sbus_link_frame(struct sbus_link *link, const struct sbus_frame *frame,
		     uint64_t now_us);

// Check for a lost link and get the resulting demand
void sbus_link_poll(struct sbus_link *link, uint64_t now_us,
		    struct control_state *dst);

#endif // SBUS_LINK_H
