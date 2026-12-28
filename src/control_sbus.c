// SPDX-License-Identifier: BSD-3-Clause
//
// Control source: FrSky XM+ (or any other SBUS receiver) on UART1

#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"

#include "control.h"
#include "sbus_frame.h"
#include "sbus_link.h"

// The console uses UART0 on GPIO 0/1
#define SBUS_UART uart1
#define SBUS_UART_IRQ UART1_IRQ
#define SBUS_RX_PIN 5
#define SBUS_BAUD 100000

#define UART_ERROR_BITS (UART_UARTDR_OE_BITS | UART_UARTDR_BE_BITS | \
			 UART_UARTDR_PE_BITS | UART_UARTDR_FE_BITS)

// Shared with the UART interrupt
static struct sbus_parser parser;
static struct sbus_link rc_link;

// Copy for control_print_inputs()
static struct sbus_link snapshot;

static void sbus_uart_irq(void)
{
	while (uart_is_readable(SBUS_UART)) {
		// Not uart_getc(), which drops the error flags
		uint32_t dr = uart_get_hw(SBUS_UART)->dr;
		uint64_t now = time_us_64();
		struct sbus_frame frame;

		if (sbus_parser_byte(&parser, dr & 0xff, !(dr & UART_ERROR_BITS),
				     now, &frame)) {
			sbus_link_frame(&rc_link, &frame, now);
		}
	}
}

bool control_init(void)
{
	sbus_parser_init(&parser, time_us_64());

	// SBUS is an inverted UART signal. gpio_set_function() clears the
	// override, so invert afterwards. The pull-down is the idle level, so
	// a disconnected wire stays quiet.
	gpio_set_function(SBUS_RX_PIN, GPIO_FUNC_UART);
	gpio_set_inover(SBUS_RX_PIN, GPIO_OVERRIDE_INVERT);
	gpio_pull_down(SBUS_RX_PIN);

	uart_init(SBUS_UART, SBUS_BAUD);
	uart_set_format(SBUS_UART, 8, 2, UART_PARITY_EVEN);
	// Interrupt on every byte: the parser needs to see the gaps between
	// frames, which the FIFO would hide
	uart_set_fifo_enabled(SBUS_UART, false);

	irq_set_exclusive_handler(SBUS_UART_IRQ, sbus_uart_irq);
	irq_set_enabled(SBUS_UART_IRQ, true);
	uart_set_irq_enables(SBUS_UART, true, false);

	printf("Waiting for SBUS on GPIO %d\n", SBUS_RX_PIN);

	return true;
}

void control_poll(struct control_state *dst)
{
	uint32_t irq = save_and_disable_interrupts();
	sbus_link_poll(&rc_link, time_us_64(), dst);
	snapshot = rc_link;
	restore_interrupts(irq);
}

void control_print_inputs(void)
{
	printf("sbus steering: %d, throttle: %d, arm: %d",
			snapshot.channels[SBUS_CH_STEERING],
			snapshot.channels[SBUS_CH_THROTTLE],
			snapshot.channels[SBUS_CH_ARM]);
}
