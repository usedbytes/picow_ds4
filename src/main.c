// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2023 Brian Starkey <stark3y@gmail.com>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"

#include "control.h"

// Servo/ESC output pins. Each pin drives both channels of its PWM slice,
// so the throttle signal is on GPIO 6 and 7, steering on GPIO 8 and 9.
#define THROTTLE_PIN 6
#define STEERING_PIN 8

// PWM timing, assuming the default 125 MHz clk_sys:
//   125 MHz / PWM_CLKDIV(200) = 625 kHz -> 1 tick = 1.6 us
//   (PWM_WRAP + 1) ticks = 9.68 ms period (~103 Hz)
#define PWM_CLKDIV 200
#define PWM_WRAP 6048
#define PWM_MID 936          // ~1.5 ms: neutral

// Control loop period, and how many iterations between status lines on
// the UART console (0 disables them). Each line takes ~8 ms at 115200
// baud, so printing every iteration ate ~40% of the loop.
#define LOOP_PERIOD_MS 20
#ifndef STATUS_PRINT_EVERY
#define STATUS_PRINT_EVERY 10
#endif

// Reboot if the control loop stops running for this long. A hung core 0
// would otherwise leave the PWM hardware outputting the last pulse width.
#define WATCHDOG_TIMEOUT_MS 500

struct chassis {
	unsigned int throttle_slice;
	unsigned int steering_slice;
};

static unsigned int servo_pwm_init(unsigned int pin)
{
	unsigned int slice = pwm_gpio_to_slice_num(pin);

	pwm_config cfg = pwm_get_default_config();
	pwm_config_set_clkdiv_mode(&cfg, PWM_DIV_FREE_RUNNING);
	pwm_config_set_clkdiv(&cfg, PWM_CLKDIV);
	pwm_config_set_wrap(&cfg, PWM_WRAP);
	pwm_init(slice, &cfg, false);

	gpio_set_function(pin, GPIO_FUNC_PWM);
	gpio_set_function(pin + 1, GPIO_FUNC_PWM);
	pwm_set_both_levels(slice, PWM_MID, PWM_MID);
	pwm_set_enabled(slice, true);

	return slice;
}

static void chassis_init(struct chassis *chassis)
{
	chassis->throttle_slice = servo_pwm_init(THROTTLE_PIN);
	chassis->steering_slice = servo_pwm_init(STEERING_PIN);
}

static int16_t clamp_pulse(int16_t offset)
{
	if (offset > PWM_LIMIT) {
		return PWM_LIMIT;
	} else if (offset < -PWM_LIMIT) {
		return -PWM_LIMIT;
	}

	return offset;
}

// throttle/steering are offsets from neutral, in PWM ticks
static void chassis_set(struct chassis *chassis, int16_t throttle, int16_t steering)
{
	throttle = clamp_pulse(throttle);
	steering = clamp_pulse(steering);

	pwm_set_both_levels(chassis->throttle_slice, PWM_MID + throttle, PWM_MID + throttle);
	pwm_set_both_levels(chassis->steering_slice, PWM_MID + steering, PWM_MID + steering);
}

int main(void)
{
	stdio_init_all();

	sleep_ms(1000);
	printf("Hello\n");
	if (watchdog_caused_reboot()) {
		printf("Rebooted by watchdog\n");
	}

	if (!control_init()) {
		// Leave the PWM pins undriven: the ESC sees no signal and stays off
		printf("Control source failed to start, halting\n");
		for ( ;; ) {
			sleep_ms(1000);
		}
	}

	struct chassis chassis;
	chassis_init(&chassis);

	// Paused while a debugger halts the core
	watchdog_enable(WATCHDOG_TIMEOUT_MS, true);

	struct control_state control;
	bool was_armed = false;
	unsigned int iteration = 0;
	for ( ;; ) {
		watchdog_update();
		sleep_ms(LOOP_PERIOD_MS);
		control_poll(&control);

		if (control.armed != was_armed) {
			printf("%s\n", control.armed ? "ARMED" : "DISARMED");
			was_armed = control.armed;
		}

		if (!control.armed || !control.fresh) {
			control.throttle = 0;
			control.steering = 0;
		}
		chassis_set(&chassis, control.throttle, control.steering);

		if (STATUS_PRINT_EVERY == 0 || ++iteration % STATUS_PRINT_EVERY != 0) {
			continue;
		}
		control_print_inputs();
		printf(", |%d:%d|%s\n", control.throttle, control.steering,
				control.fresh ? "" : " STALE");
	}
}
