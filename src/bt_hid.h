// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2023 Brian Starkey <stark3y@gmail.com>

#ifndef BT_HID_H
#define BT_HID_H

#include <stdbool.h>
#include <stdint.h>

// Setup and run the bluetooth stack, will never return
// i.e. start this on Core 1 with multicore_launch_core1()
//
// btstack stores pairing keys in flash, which needs the other core to be
// paused: call flash_safe_execute_core_init() on Core 0 first, or the keys
// are silently not saved. That takes over the inter-core FIFO, so don't use
// the FIFO for anything else.
void bt_main(void);

// Wait for bt_main() to finish initialising. Returns false if it failed or
// timed out; don't call any other bt_hid_* function in that case.
bool bt_hid_wait_init(uint32_t timeout_ms);

struct bt_hid_state {
	uint16_t buttons;
	uint8_t lx;
	uint8_t ly;
	uint8_t rx;
	uint8_t ry;
	uint8_t l2;
	uint8_t r2;
	uint8_t hat;
	uint8_t pad;
	// time_us_64() when the last input report arrived; 0 if there has
	// been none since the controller (re)connected.
	uint64_t timestamp_us;
};

// Get the latest controller state
void bt_hid_get_latest(struct bt_hid_state *dst);

#endif // BT_HID_H
