// SPDX-License-Identifier: BSD-3-Clause

#include <string.h>

#include "sbus_link.h"

// Offset from centre with the dead zone applied
static int32_t axis(uint16_t value)
{
	const int32_t threshold = SBUS_DEADZONE_PROMILLE * SBUS_HALF_RANGE / 1000;
	int32_t offset = (int32_t)value - SBUS_MID;

	if (offset > -threshold && offset < threshold) {
		return 0;
	}

	return offset;
}

// Same direction as the DS4 source: forward/right shortens the pulse
static int16_t axis_to_ticks(uint16_t value)
{
	int32_t ticks = -PWM_LIMIT * axis(value) / SBUS_HALF_RANGE;

	if (ticks > PWM_LIMIT) {
		return PWM_LIMIT;
	} else if (ticks < -PWM_LIMIT) {
		return -PWM_LIMIT;
	}

	return ticks;
}

static bool link_fresh(const struct sbus_link *link, uint64_t now_us)
{
	return link->last_good_us != 0 &&
		now_us - link->last_good_us < INPUT_TIMEOUT_US;
}

// Arming again takes a complete off -> on flip of the switch
static void disarm(struct sbus_link *link)
{
	link->armed = false;
	link->seen_off = false;
}

void sbus_link_frame(struct sbus_link *link, const struct sbus_frame *frame,
		     uint64_t now_us)
{
	if (frame->failsafe) {
		disarm(link);
		return;
	}

	// Repeats old channel data, so it says nothing about the link
	if (frame->frame_lost) {
		return;
	}

	// The link may have dropped out and come back between two polls
	if (!link_fresh(link, now_us)) {
		disarm(link);
	}

	memcpy(link->channels, frame->channels, sizeof(link->channels));
	link->last_good_us = now_us;

	if (frame->channels[SBUS_CH_ARM] <= SBUS_ARM_THRESHOLD) {
		link->armed = false;
		link->seen_off = true;
	} else if (link->seen_off) {
		// Only the flip itself counts: with the throttle off centre it
		// is ignored, rather than arming once the stick passes centre
		link->armed = axis(frame->channels[SBUS_CH_THROTTLE]) == 0;
		link->seen_off = false;
	}
}

void sbus_link_poll(struct sbus_link *link, uint64_t now_us,
		    struct control_state *dst)
{
	bool fresh = link_fresh(link, now_us);

	if (!fresh) {
		disarm(link);
	}

	dst->throttle = axis_to_ticks(link->channels[SBUS_CH_THROTTLE]);
	dst->steering = axis_to_ticks(link->channels[SBUS_CH_STEERING]);
	dst->armed = link->armed;
	dst->fresh = fresh;
}
