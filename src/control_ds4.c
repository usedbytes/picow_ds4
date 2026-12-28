// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2023 Brian Starkey <stark3y@gmail.com>
//
// Control source: DualShock 4 over Bluetooth

#include <stdio.h>

#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

#include "bt_hid.h"
#include "control.h"

// Full-scale input divisors. A divisor of 2x the input range halves the
// output, e.g. full trigger -> +-308 ticks (+-493 us).
#define THROTTLE_ABS_MAX 512 // trigger range is 0..255
#define STEERING_ABS_MAX 186 // stick range is -128..127

// Steering dead zone around stick centre, in promille of the stick's
// half-range (128): 40 -> +-5 stick units
#define STEERING_DEADZONE_PROMILLE 40

// How long to wait for the Bluetooth core to come up
#define BT_INIT_TIMEOUT_MS 5000

static struct bt_hid_state state;
static bool armed;

// stick: -128..127, centred on 0
static int16_t stick_deadzone(int16_t stick)
{
	const int16_t threshold = STEERING_DEADZONE_PROMILLE * 128 / 1000;

	if (stick > -threshold && stick < threshold) {
		return 0;
	}

	return stick;
}

bool control_init(void)
{
	// Let core 1 pause this core while it writes pairing keys to flash.
	// Must come before the launch: btstack already prepares its flash
	// storage during initialisation.
	if (!flash_safe_execute_core_init()) {
		printf("Flash lockout init failed\n");
		return false;
	}

	multicore_launch_core1(bt_main);

	return bt_hid_wait_init(BT_INIT_TIMEOUT_MS);
}

void control_poll(struct control_state *dst)
{
	bt_hid_get_latest(&state);

	// Both triggers fully pressed arms the outputs. Losing the
	// controller disarms, so it must be re-armed after reconnecting.
	if (state.timestamp_us == 0) {
		armed = false;
	} else if (state.l2 == 255 && state.r2 == 255) {
		armed = true;
	}

	dst->throttle = -PWM_1000US * (state.r2 - state.l2) / THROTTLE_ABS_MAX;
	dst->steering = -PWM_1000US * stick_deadzone(state.rx - 128) / STEERING_ABS_MAX;
	dst->armed = armed;
	dst->fresh = state.timestamp_us != 0 &&
		time_us_64() - state.timestamp_us < INPUT_TIMEOUT_US;
}

void control_print_inputs(void)
{
	printf("buttons: %04x, l: %d,%d, r: %d,%d, l2,r2: %d,%d hat: %d",
			state.buttons, state.lx, state.ly, state.rx, state.ry,
			state.l2, state.r2, state.hat);
}
