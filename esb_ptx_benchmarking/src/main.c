/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#if defined(NRF54L15_XXAA)
#include <hal/nrf_clock.h>
#endif /* defined(NRF54L15_XXAA) */
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <nrf.h>
#include <hal/nrf_gpio.h>
#include <esb.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/types.h>
#include <dk_buttons_and_leds.h>
#if defined(CONFIG_CLOCK_CONTROL_NRF2)
#include <hal/nrf_lrcconf.h>
#endif

// Include GRTC
#include <nrfx_grtc.h>

#include <hal/nrf_gpio.h>
#include <nrfx_gpiote.h>

#include <zephyr/sys/crc.h> // For crc32_ieee(), used to checksum the payload's data bytes

#include "esb_bench_protocol.h"

#ifndef CONFIG_ESB_PTX_PIPE
#define CONFIG_ESB_PTX_PIPE 0
#endif

uint64_t send_time = 0, latency_time = 0;
uint64_t interval = ESB_BENCH_TX_INTERVAL_US, last_time = 0; // Interval in microseconds for sending packets, last time for synchronization

bool subtract_offset = false; // Flag to determine whether to subtract the offset from the send time
bool pipe_0 = (CONFIG_ESB_PTX_PIPE == 0); // Which ESB pipe this foot transmits on, set by CONFIG_ESB_PTX_PIPE

static uint16_t bench_seq; // Per-packet sequence number, lets the PRX cross-check gap-inferred loss
bool latency_benchmarking = true;
static bool data_flag = false;

// Array to save timestamp values to avoid LOG as a bottleneck

LOG_MODULE_REGISTER(esb_ptx, CONFIG_ESB_PTX_APP_LOG_LEVEL);

static bool ready = true;
static bool no_ack = false;
static struct esb_payload rx_payload;
static struct esb_payload tx_payload = ESB_CREATE_PAYLOAD(0,
	0x01, 0x00, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08);
// static struct esb_payload tx_payload = ESB_CREATE_PAYLOAD(0, 0x00); // Small packet

#define _RADIO_SHORTS_COMMON                                                   \
	(RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk |         \
	 RADIO_SHORTS_ADDRESS_RSSISTART_Msk |                                  \
	 RADIO_SHORTS_DISABLED_RSSISTOP_Msk)


static void gpiote_evt_handler(nrfx_gpiote_pin_t pin,
                               nrfx_gpiote_trigger_t trigger,
                               void *ctx)
{
    // Save time for latency measurement
	uint64_t current_time = 0;
	nrfx_grtc_syscounter_get(&current_time);
	latency_time = current_time;
	if(!data_flag) {
		data_flag = true;
	}
	// printk("Button pressed on pin %d, latency_time set to: %llu us, data_flag: %d\n", pin, latency_time, data_flag);
}

static const nrfx_gpiote_t gpiote = NRFX_GPIOTE_INSTANCE(30);

static const nrf_gpio_pin_pull_t pull_config = NRF_GPIO_PIN_NOPULL;
static const nrfx_gpiote_trigger_config_t trigger_config = {
	.trigger = NRFX_GPIOTE_TRIGGER_TOGGLE,
};
static const nrfx_gpiote_handler_config_t handler_config = {
	.handler = gpiote_evt_handler,
};
static const nrfx_gpiote_input_pin_config_t input_config = {
	.p_pull_config    = &pull_config,
	.p_trigger_config = &trigger_config,
	.p_handler_config = &handler_config,
};

static const nrfx_gpiote_pin_t pins[] = {0, 1, 2, 4};

void event_handler(struct esb_evt const *event)
{
	ready = true;
	switch (event->evt_id) {
	case ESB_EVENT_TX_SUCCESS:
		// LOG_DBG("TX SUCCESS EVENT");
		// printk("Packet with value 0x%02x, current time: %lld ms\n", tx_payload.data[0], k_uptime_get());
		// printk("TX payload.data: 0x%02x, 0x%02x, 0x%02x, 0x%02x, "
		//        "0x%02x, 0x%02x, 0x%02x, 0x%02x\n",
		//        tx_payload.data[0], tx_payload.data[1],
		//        tx_payload.data[2], tx_payload.data[3],
		//        tx_payload.data[4], tx_payload.data[5],
		//        tx_payload.data[6], tx_payload.data[7]);
		// uint64_t current_time = 0;
		// nrfx_grtc_syscounter_get(&current_time);
		// if (current_time - send_time >= 220) { // Log if we see a significant delay. Tested, never saw this delay occur.
		// 	printk("Hit delay in TX_SUCCESS, current time: %lld us, send time: %lld us\n", current_time, send_time);
		// }
		// printk("Current time IN TX_SUCCESS: %llu us\n", current_time - send_time);
		// printk("TX success\n");

		// Data flag
		// if (latency_benchmarking) {
		// 	data_flag = false;
		// 	uint64_t current_time = 0;
		// 	nrfx_grtc_syscounter_get(&current_time);
		// 	printk("TX success, latency_time: %llu us, current time: %llu us, latency: %lld us\n", latency_time, current_time, current_time - latency_time);
		// }
		break;
	case ESB_EVENT_TX_FAILED:
		// LOG_DBG("TX FAILED EVENT");
		// nrfx_grtc_syscounter_get(&current_time);
		// printk("Current time IN TX_FAILED: %llu us\n", current_time - send_time);
		// printk("TX failed\n");
		break;
	case ESB_EVENT_RX_RECEIVED:
		while (esb_read_rx_payload(&rx_payload) == 0) {
			// Received an ACK payload, check for offset flag in the first byte
			if (rx_payload.data[0] == 0xFF) {
				uint64_t temp_offset = 0;
				// Read the next 4 bytes of the payload into temp_offset
				temp_offset = (uint64_t)rx_payload.data[1] << 24 |
						 (uint64_t)rx_payload.data[2] << 16 |
						 (uint64_t)rx_payload.data[3] << 8 |
						 (uint64_t)rx_payload.data[4];
			
				// Set last_time to current time + received offset
				uint64_t current_time = 0;
				nrfx_grtc_syscounter_get(&current_time);
				last_time = current_time + temp_offset;

				// Turn on no-ACK, synchronization is complete
				tx_payload.noack = true;
				no_ack = true;

				printf("Received ACK payload with offset: %llu us, current time: %llu us, last_time set to: %llu us\n", temp_offset, current_time, last_time);
			}
		}
		break;
	}
}

#if defined(CONFIG_CLOCK_CONTROL_NRF)
int clocks_start(void)
{
	int err;
	int res;
	struct onoff_manager *clk_mgr;
	struct onoff_client clk_cli;

	clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	if (!clk_mgr) {
		LOG_ERR("Unable to get the Clock manager");
		return -ENXIO;
	}

	sys_notify_init_spinwait(&clk_cli.notify);

	err = onoff_request(clk_mgr, &clk_cli);
	if (err < 0) {
		LOG_ERR("Clock request failed: %d", err);
		return err;
	}

	do {
		err = sys_notify_fetch_result(&clk_cli.notify, &res);
		if (!err && res) {
			LOG_ERR("Clock could not be started: %d", res);
			return res;
		}
	} while (err);

#if defined(NRF54L15_XXAA)
	/* MLTPAN-20 */
	nrf_clock_task_trigger(NRF_CLOCK, NRF_CLOCK_TASK_PLLSTART);
#endif /* defined(NRF54L15_XXAA) */

	LOG_DBG("HF clock started");
	return 0;
}

#elif defined(CONFIG_CLOCK_CONTROL_NRF2)

int clocks_start(void)
{
	int err;
	int res;
	const struct device *radio_clk_dev =
		DEVICE_DT_GET_OR_NULL(DT_CLOCKS_CTLR(DT_NODELABEL(radio)));
	struct onoff_client radio_cli;

	/** Keep radio domain powered all the time to reduce latency. */
	nrf_lrcconf_poweron_force_set(NRF_LRCCONF010, NRF_LRCCONF_POWER_DOMAIN_1, true);

	sys_notify_init_spinwait(&radio_cli.notify);

	err = nrf_clock_control_request(radio_clk_dev, NULL, &radio_cli);

	do {
		err = sys_notify_fetch_result(&radio_cli.notify, &res);
		if (!err && res) {
			LOG_ERR("Clock could not be started: %d", res);
			return res;
		}
	} while (err == -EAGAIN);

	nrf_lrcconf_clock_always_run_force_set(NRF_LRCCONF000, 0, true);
	nrf_lrcconf_task_trigger(NRF_LRCCONF000, NRF_LRCCONF_TASK_CLKSTART_0);

	LOG_DBG("HF clock started");
	return 0;
}

#else
BUILD_ASSERT(false, "No Clock Control driver");
#endif /* defined(CONFIG_CLOCK_CONTROL_NRF2) */

int esb_initialize(void)
{
	int err;
	/* These are arbitrary default addresses. In end user products
	 * different addresses should be used for each set of devices.
	 */
	uint8_t base_addr_0[4] = {0xE7, 0xE7, 0xE7, 0xE7};
	uint8_t base_addr_1[4] = {0xC2, 0xC2, 0xC2, 0xC2};
	uint8_t addr_prefix[8] = {0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8};

	struct esb_config config = ESB_DEFAULT_CONFIG;

	config.protocol = ESB_PROTOCOL_ESB_DPL;
	config.payload_length = 8;
	config.retransmit_delay = 600;
	config.retransmit_count = 1;
	config.bitrate = ESB_BITRATE_2MBPS;
	config.event_handler = event_handler;
	config.mode = ESB_MODE_PTX;
	config.selective_auto_ack = true;
	if (IS_ENABLED(CONFIG_ESB_FAST_SWITCHING)) {
		config.use_fast_ramp_up = true;
	}
	config.use_fast_ramp_up = true; // Testing setting this true regardless

	// Increase radio power to +8
	config.tx_output_power = 8;

	err = esb_init(&config);

	if (err) {
		return err;
	}

	err = esb_set_base_address_0(base_addr_0);
	if (err) {
		return err;
	}

	err = esb_set_base_address_1(base_addr_1);
	if (err) {
		return err;
	}

	err = esb_set_prefixes(addr_prefix, ARRAY_SIZE(addr_prefix));
	if (err) {
		return err;
	}

	return 0;
}

static void leds_update(uint8_t value)
{
	uint32_t leds_mask =
		(!(value % 8 > 0 && value % 8 <= 4) ? DK_LED1_MSK : 0) |
		(!(value % 8 > 1 && value % 8 <= 5) ? DK_LED2_MSK : 0) |
		(!(value % 8 > 2 && value % 8 <= 6) ? DK_LED3_MSK : 0) |
		(!(value % 8 > 3) ? DK_LED4_MSK : 0);

	dk_set_leds(leds_mask);
}

// void button_pressed(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
// {
//     // if (pins & BIT(0)) { /* handle pin 0 */ }
//     // if (pins & BIT(1)) { /* handle pin 1 */ }
//     // if (pins & BIT(2)) { /* handle pin 2 */ }
//     // if (pins & BIT(4)) { /* handle pin 4 */ }
// 	if (pins & latency_benchmarking) {
// 		// Save time for latency measurement
// 		uint64_t current_time = 0;
// 		nrfx_grtc_syscounter_get(&current_time);
// 		latency_time = current_time;
// 		data_flag = true;
// 		printk("Button pressed, latency_time set to: %llu us\n", latency_time);
// 	}
// }

int main(void)
{
	int err;

	printk("Started, current time: %lld ms\n", k_uptime_get());

	LOG_INF("Enhanced ShockBurst ptx sample");

	err = clocks_start();
	if (err) {
		return 0;
	}

	// Initialize buttons
	// nrf_gpio_port_pin_input_set(NRF_P0, 0, NRF_GPIO_PIN_NOPULL);
	// nrf_gpio_port_pin_input_set(NRF_P0, 1, NRF_GPIO_PIN_NOPULL);
	// nrf_gpio_port_pin_input_set(NRF_P0, 2, NRF_GPIO_PIN_NOPULL);
	// nrf_gpio_port_pin_input_set(NRF_P0, 4, NRF_GPIO_PIN_NOPULL);

	IRQ_DIRECT_CONNECT(NRFX_IRQ_NUMBER_GET(NRF_GPIOTE30), IRQ_PRIO_LOWEST, nrfx_gpiote_30_irq_handler, 0);

	nrfx_gpiote_init(&gpiote, 0);

	for (int i = 0; i < 4; i++) {
		nrfx_gpiote_input_configure(&gpiote, pins[i], &input_config);
		nrfx_gpiote_trigger_enable(&gpiote, pins[i], true);
	}

	err = esb_initialize();
	if (err) {
		LOG_ERR("ESB initialization failed, err %d", err);
		return 0;
	}

	// Set pipeline
	esb_set_base_address_0((uint8_t[]){0xE7, 0xE7, 0xE7, 0xE7}); // Pipe 0
	esb_set_base_address_1((uint8_t[]){0xC2, 0xC2, 0xC2, 0xC2}); // Pipe 1
	esb_set_prefixes((uint8_t[]){0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8}, 8);

	LOG_INF("Initialization complete");
	LOG_INF("Sending test packet");

	uint64_t current_time = 0;
	nrfx_grtc_syscounter_get(&current_time);

	// Subtract the sleep time to get the correct timestamp for the first packet. Offset by 250 for pipe 0, 500 for pipe 1
	if (pipe_0) {
		// last_time -= interval; // Offset by interval for pipe 0. Works with single power source
		tx_payload.pipe = 0; // Pipe 0
	} else {
		// last_time -= interval / 2; // Offset by half interval for pipe 1. Works with single power source
		tx_payload.pipe = 1; // Pipe 1
	}

	// tx_payload.noack = true; // Ignore synchronization for now
	tx_payload.noack = false; // Set to false before synchronization, so we can receive the ACK payload with the offset
	// uint8_t last_button_state = 0;

	while (1) {
		nrfx_grtc_syscounter_get(&current_time);
		if ((current_time > last_time) && (current_time - last_time >= interval)) { // Loop every `interval` us based on an internal clock
			ready = false;

			tx_payload.noack = no_ack; // Set no-ACK based on whether synchronization is complete

			// bool button_pressed = !nrf_gpio_port_pin_read(NRF_P0, 0);

			// Create a bitmask with all four button states in the first byte of the payload
			// uint8_t button_state = 0;
			// button_state |= (nrf_gpio_port_pin_read(NRF_P0, 0)) << 0; // Button 1 state in bit 0
			// button_state |= (nrf_gpio_port_pin_read(NRF_P0, 1)) << 1; // Button 2 state in bit 1
			// button_state |= (nrf_gpio_port_pin_read(NRF_P0, 2)) << 2; // Button 3 state in bit 2
			// button_state |= (nrf_gpio_port_pin_read(NRF_P0, 4)) << 3; // Button 4 state in bit 3
			// tx_payload.data[0] = button_state;

			// Set tx_payload.data to 0 if data_flag is false, otherwise set it to current_time - latency_time.
			// tx_payload.data[0] = 0;
			// tx_payload.data[1] = 0;
			// tx_payload.data[2] = 0;
			// tx_payload.data[3] = 0;
			// tx_payload.data[4] = 0;
			// tx_payload.data[5] = 0;
			// tx_payload.data[6] = 0;
			// tx_payload.data[7] = 0;
			// if (data_flag) {
			// 	tx_payload.data[0] = current_time - latency_time;
			// 	tx_payload.data[1] = (current_time - latency_time) >> 8;
			// 	tx_payload.data[2] = (current_time - latency_time) >> 16;
			// 	tx_payload.data[3] = (current_time - latency_time) >> 24;
			// 	printf("Current time: %llu us, latency_time: %llu us, difference: %llu\n", current_time, latency_time, current_time - latency_time);
			// 	data_flag = false; // Reset data_flag after sending the packet
			// }

			// Button test: Set the first byte of the payload to the button values (0x00 or 0x01).
			// tx_payload.data[0] = button_state;

			/* Fill the benchmark payload. The sequence number lets the PRX
			 * cross-check the loss it infers from receive gaps, and the
			 * transmit timestamp gives the host a send-to-receive latency
			 * once the constant offset between the two GRTC clocks is
			 * removed. See shared/esb_bench_protocol.h for the layout.
			 */
			uint8_t contact = 0;
			for (int i = 0; i < 4; i++) {
				contact |= (uint8_t)(nrf_gpio_pin_read(pins[i]) != 0) << i;
			}

			uint8_t flags = 0;
			if (no_ack) {
				flags |= ESB_BENCH_FLAG_SYNCED;
			}
			if (data_flag) {
				/* A contact edge landed inside this polling interval. */
				flags |= ESB_BENCH_FLAG_EDGE;
				data_flag = false;
			}

			tx_payload.data[ESB_BENCH_PL_SEQ_LO] = (uint8_t)(bench_seq & 0xFF);
			tx_payload.data[ESB_BENCH_PL_SEQ_HI] = (uint8_t)(bench_seq >> 8);
			tx_payload.data[ESB_BENCH_PL_TTX_0] = (uint8_t)(current_time & 0xFF);
			tx_payload.data[ESB_BENCH_PL_TTX_1] = (uint8_t)((current_time >> 8) & 0xFF);
			tx_payload.data[ESB_BENCH_PL_TTX_2] = (uint8_t)((current_time >> 16) & 0xFF);
			tx_payload.data[ESB_BENCH_PL_TTX_3] = (uint8_t)((current_time >> 24) & 0xFF);
			tx_payload.data[ESB_BENCH_PL_CONTACT] = contact;
			tx_payload.data[ESB_BENCH_PL_FLAGS] = flags;
			tx_payload.length = ESB_BENCH_PAYLOAD_LEN;
			bench_seq++;

			esb_flush_tx();
			err = esb_write_payload(&tx_payload);

			// Print button inputs and current time
			// if (button_state != last_button_state) {
			// 	printk("Button state changed: 0x%02x, current time: %lld us, last time: %lld us\n", button_state, current_time, last_time);
			// 	last_button_state = button_state;
			// }
			// printk("Button state: 0x%02x, current time: %lld ms\n", button_state, k_uptime_get());
			// if (current_time - last_time >= 252) { // Log if we see a significant delay. Tested, never saw this delay occur.
			// 	printk("Hit delay, current time: %lld us, last time: %lld us\n", current_time, last_time);
			// }

			// printf("Writing at time %llu us, last_time: %llu us, payload.data[0]: 0x%02x\n", current_time, last_time, tx_payload.data[0]);
			// last_time += interval; // Increment last_time by the interval
			// while (current_time - last_time > interval) {
			// 	last_time += interval; // Increment last_time by the interval until it reaches the current time, accounts for weird radio delays
			// }
			last_time = current_time; // Set last_time to current time, accounts for weird radio delays
		}
		// k_sleep(K_USEC(500));
	}
}
