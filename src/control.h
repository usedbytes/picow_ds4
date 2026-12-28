// SPDX-License-Identifier: BSD-3-Clause

#ifndef CONTROL_H
#define CONTROL_H

#include <stdbool.h>
#include <stdint.h>

// Outputs are expressed as offsets from the neutral pulse, in PWM ticks of
// 1.6 us (see the PWM timing in main.c).
#define PWM_1000US 620 // ~1000 us worth of ticks

// Hard limit on the pulse offset from neutral sent to the ESC/servo.
// 312 ticks = ~500 us, i.e. the standard 1.0-2.0 ms servo range. Without
// it full DS4 steering lock was ~0.82-2.18 ms, which can drive a servo into
// its end stops. Raise it only if your servo needs (and tolerates) more.
#define PWM_LIMIT 312

// Outputs go to neutral if no valid input arrived for this long (out of
// range, transmitter off/flat, link stalled, wire broken).
#define INPUT_TIMEOUT_US (250 * 1000)

struct control_state {
	int16_t throttle; // offset from neutral, PWM ticks
	int16_t steering; // offset from neutral, PWM ticks
	bool armed;
	bool fresh;       // input arrived within INPUT_TIMEOUT_US
};

// One control source is linked in, selected by CONTROL_SOURCE in CMake.

// Start the control source. Returns false if it can't be used.
bool control_init(void);

// Get the latest demand. The caller must keep the outputs neutral unless
// both armed and fresh are set.
void control_poll(struct control_state *dst);

// Print the raw inputs seen by the last control_poll(), without a newline
void control_print_inputs(void);

#endif // CONTROL_H
