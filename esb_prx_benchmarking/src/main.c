/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#if defined(NRF54L15_XXAA)
#include <hal/nrf_clock.h>
#endif /* defined(NRF54L15_XXAA) */
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <nrf.h>
#include <esb.h>
#include <zephyr/kernel.h>
#include <zephyr/types.h>
#include <dk_buttons_and_leds.h>
#if defined(CONFIG_CLOCK_CONTROL_NRF2)
#include <hal/nrf_lrcconf.h>
#endif

// Include GRTC
#include <nrfx_grtc.h>

bool set_0 = false, set_1 = false, latency_mode = true, packet_loss_mode = false, first_packet = true;

uint64_t last_time = 0, last_loss_time = 0, number_of_successful_reads = 0, 
	number_of_lost_packets = 0, ten_seconds_timer = 0, pipe_0_offset = 0, RTT_timer = 0,
	max_latency = 0, single_loss_count = 0, double_loss_count = 0, triple_loss_count = 0, quadruple_loss_count = 0;

uint64_t last_time_pipe_0 = 0, last_time_pipe_1 = 0;

uint8_t button_state_0 = 0x00, button_state_1 = 0x00;

LOG_MODULE_REGISTER(esb_prx, CONFIG_ESB_PRX_APP_LOG_LEVEL);

static struct esb_payload rx_payload;
static struct esb_payload tx_payload = ESB_CREATE_PAYLOAD(0,
	0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17);

static void leds_update(uint8_t value)
{
	uint32_t leds_mask =
		(!(value % 8 > 0 && value % 8 <= 4) ? DK_LED1_MSK : 0) |
		(!(value % 8 > 1 && value % 8 <= 5) ? DK_LED2_MSK : 0) |
		(!(value % 8 > 2 && value % 8 <= 6) ? DK_LED3_MSK : 0) |
		(!(value % 8 > 3) ? DK_LED4_MSK : 0);

	dk_set_leds(leds_mask);
}

void event_handler(struct esb_evt const *event)
{
	switch (event->evt_id) {
	case ESB_EVENT_TX_SUCCESS:
		LOG_DBG("TX SUCCESS EVENT");
		printk("TX success, current time: %lld ms\n", k_uptime_get());
		break;
	case ESB_EVENT_TX_FAILED:
		LOG_DBG("TX FAILED EVENT");
		break;
	case ESB_EVENT_RX_RECEIVED:
		// uint64_t current_time = 0;
		// nrfx_grtc_syscounter_get(&current_time);
		// printk("Received packet, time before packet read: %llu us\n", current_time);
		if (esb_read_rx_payload(&rx_payload) == 0) {
			uint64_t current_time = 0;
			nrfx_grtc_syscounter_get(&current_time);

			// Check for Ack payload
			if (rx_payload.noack == false) {
				// printf("Ack payload received from pipe %d at time %llu us\n", rx_payload.pipe, current_time);

				// Set pipe 0 offset if not already set
				if (pipe_0_offset == 0) {
					// First active PTX, set offset to current time
					pipe_0_offset = current_time;
					RTT_timer = current_time;
					// printf("Pipe 0 offset set to %llu us\n", pipe_0_offset);
				}

				// Send ACK payload containing the desired offset. Pipe 0 sends offset, Pipe 1 sends offset + 250us
				uint64_t offset_send = current_time - pipe_0_offset;
				if (rx_payload.pipe == 0) {
					offset_send = offset_send % 500; // Send offset from 0us to 500us, offset 0 from pipe 0
					tx_payload.pipe = 0; // Send ACK payload on pipe 0
					set_0 = true; // Set flag to indicate that pipe 0 has sent an ACK payload
				} else if (rx_payload.pipe == 1) {
					offset_send = (offset_send + 250) % 500; // Send offset from 0us to 500us, offset 250 from pipe 0
					tx_payload.pipe = 1; // Send ACK payload on pipe 1
					set_1 = true; // Set flag to indicate that pipe 1 has sent an ACK payload
				}
				// Write to payload data. First packet should be 0xFF as a flag to show that the offset is being sent. Then send the offset in the next 4 bytes.
				tx_payload.data[0] = 0xFF; // Flag to show that the offset is being sent
				tx_payload.data[1] = (offset_send >> 24) & 0xFF;
				tx_payload.data[2] = (offset_send >> 16) & 0xFF;
				tx_payload.data[3] = (offset_send >> 8) & 0xFF;
				tx_payload.data[4] = offset_send & 0xFF;
				tx_payload.length = 5; // Set length to 5 bytes, first byte is the flag, next 4 bytes are the offset
				// printf("Sending ACK payload with offset: %llu us\n", offset_send);

				int err = esb_write_payload(&tx_payload);
				if (err) {
					// printf("Error while writing ACK payload: %d\n", err);
				}
			} else if (tx_payload.pipe == rx_payload.pipe) {
				// Erase extraneous data from the TX FIFO buffer
				esb_flush_tx();
			} 
			
			if (rx_payload.noack == true) {
				// Receive data
				// if (latency_mode) {
				// 	uint64_t current_time = 0;
				// 	nrfx_grtc_syscounter_get(&current_time);
				// 	if (first_packet) {
				// 		first_packet = false;
				// 		printf("Received first packet, difference between current time and pipe_0_offset: %llu us\n", current_time - pipe_0_offset);
				// 		break;
				// 	}
				// 	// Check if the packet is 0x00; if so, do nothing
				// 	// if (rx_payload.data[0] == 0x00 && rx_payload.data[1] == 0x00 && rx_payload.data[2] == 0x00 && rx_payload.data[3] == 0x00) {
				// 	// 	break;
				// 	// };
				// 	// PTX will send the time BETWEEN sensor input and packet send, reveive this and save in a uint_64_t variable
				// 	uint64_t temp_offset = current_time - last_time; // Calculate the time between the last packet received and the current packet received
				// 	// // Read the next 4 bytes of the payload into temp_offset
				// 	// temp_offset = (uint64_t)rx_payload.data[3] << 24 |
				// 	// 		(uint64_t)rx_payload.data[2] << 16 |
				// 	// 		(uint64_t)rx_payload.data[1] << 8 |
				// 	// 		(uint64_t)rx_payload.data[0];
				// 	// // // If data is from pipe 1, add 250us to temp_offset
				// 	// // if (rx_payload.pipe == 1) {
				// 	// // 	temp_offset += 250;
				// 	// // }
				// 	// // Add half the difference between current_time and pipe_0_offset modulo 500
				// 	// temp_offset += ((current_time - pipe_0_offset) % 500) / 2; // Adding one-way airtime latency
				// 	// // Print the temp_offset in microseconds
				// 	printf("Latency: %llu us\n", temp_offset);
				// }
				// else if (packet_loss_mode) {
				// 	number_of_successful_reads++;
				// 	uint64_t current_time = 0;
				// 	nrfx_grtc_syscounter_get(&current_time);
				// 	// If the time since last packet received is greater than 750us, increment number_of_lost_packets
				// 	if (current_time - last_time > 750) {
				// 		number_of_lost_packets++;
				// 		// Increment single_loss_count if the time since last packet received is greater than 750us and less than 1250us
				// 		if (current_time - last_time < 1250) {
				// 			single_loss_count++;
				// 		}
				// 	}
				// 	// Check for double-loss events
				// 	if (current_time - last_time > 1250 && current_time - last_time < 1750) {
				// 		double_loss_count++;
				// 		// printf("Double-loss event detected, double_loss_count: %llu\n", double_loss_count);
				// 	}
				// 	// Check for triple-loss events
				// 	if (current_time - last_time > 1750) {
				// 		triple_loss_count++;
				// 		// printf("Triple-loss event detected, triple_loss_count: %llu\n", triple_loss_count);
				// 	}
				// 	// Update max_latency if temp_offset is greater
				// 	if (current_time - last_time > max_latency) {
				// 		max_latency = current_time - last_time;
				// 	}
				// }
				// else if (rx_payload.pipe == 0) {
				// 	// printk("Received packet from pipe 0, data: %02x\n", rx_payload.data[0]);
				// 	// if (rx_payload.data[0] != button_state_0) {
				// 		// printk("Button value changed on pipe 0: %02x -> %02x, time since last transmission received: %llu us\n", button_state_0, rx_payload.data[0], current_time - last_time);
				// 		button_state_0 = rx_payload.data[0];
				// 		uint8_t var = 0;
				// 		// Set var to button_state_0 with the first bit set to 0 for pipe 0
				// 		var = button_state_0 & 0x7F;
				// 		// printf("%02x\n", var);
				// 	// }
				// } else if (rx_payload.pipe == 1) {
				// 	// printk("Received packet from pipe 1, data: %02x\n", rx_payload.data[0]);
				// 	// if (rx_payload.data[0] != button_state_1) {
				// 		// printk("Button value changed on pipe 1: %02x -> %02x, time since last transmission received: %llu us\n", button_state_1, rx_payload.data[0], current_time - last_time);
				// 		button_state_1 = rx_payload.data[0];
				// 	// }
				// 		uint8_t var = 0;
				// 		// Set var to button_state_1 with the first bit set to 1 for pipe 1
				// 		var = button_state_1 | 0x80;
				// 		// printf("%02x\n", var);
				// 	// printf("Received packet, no-ACK is set to: %d, current time: %llu us\n", rx_payload.noack, current_time);
				// }

				uint64_t current_time = 0;
				nrfx_grtc_syscounter_get(&current_time);
				if (rx_payload.pipe == 0) {
					printk("0 %llu\n", current_time - last_time_pipe_0);
					last_time_pipe_0 = current_time;
				} else if (rx_payload.pipe == 1) {
					printk("1 %llu\n", current_time - last_time_pipe_1);
					last_time_pipe_1 = current_time;
				}
				// printk("%llu\n", current_time - last_time);
				last_time = current_time;
			}

		} else {
			// LOG_ERR("Error while reading rx packet");
			uint64_t current_time = 0;
			nrfx_grtc_syscounter_get(&current_time);
			// printk("Error while reading packet, current time: %llu us\n", current_time);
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
	config.bitrate = ESB_BITRATE_2MBPS;
	config.mode = ESB_MODE_PRX;
	config.event_handler = event_handler;
	config.selective_auto_ack = true;
	if (IS_ENABLED(CONFIG_ESB_FAST_SWITCHING)) {
		config.use_fast_ramp_up = true;
	}
	config.use_fast_ramp_up = true;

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

int main(void)
{
	int err;
	
	printk("Current time since boot: %lld ms\n", k_uptime_get());

	LOG_INF("Enhanced ShockBurst prx sample");

	err = clocks_start();
	if (err) {
		return 0;
	}

	// err = dk_leds_init();
	// if (err) {
	// 	LOG_ERR("LEDs initialization failed, err %d", err);
	// 	return 0;
	// }

	err = esb_initialize();
	if (err) {
		LOG_ERR("ESB initialization failed, err %d", err);
		return 0;
	}

	LOG_INF("Initialization complete");

	err = esb_write_payload(&tx_payload);
	if (err) {
		LOG_ERR("Write payload, err %d", err);
		return 0;
	}

	LOG_INF("Setting up for packet receiption");

	err = esb_start_rx();
	if (err) {
		LOG_ERR("RX setup failed, err %d", err);
		return 0;
	}

	// Set up two pipelines (0 and 1) to listen to two separate PTX devices.
	esb_set_base_address_0((uint8_t[]){0xE7, 0xE7, 0xE7, 0xE7});
	esb_set_base_address_1((uint8_t[]){0xC2, 0xC2, 0xC2, 0xC2});
	esb_set_prefixes((uint8_t[]){0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8}, 8);

	// Log message to verify working RTT - works
	printk("Started, about to return to idle\n");
	printk("Current time since boot: %lld ms\n", k_uptime_get());
	
	//Test GRTC
	uint64_t current_time = 0;
	nrfx_grtc_syscounter_get(&current_time);
	printk("Current time: %llu us\n", current_time);

	/* return to idle thread */
	return 0;
	// while (1) {
	// 	nrfx_grtc_syscounter_get(&current_time);
	// 	// if (current_time - RTT_timer > 500) { // 500us cycles
	// 	// if (current_time - RTT_timer > 1000000) { // 5 second cycles
	// 	// 	// printf("WC t_us=%llu p0=%02x p1=%02x\n", current_time, button_state_0, button_state_1);
	// 	// 	// printf("Number of successful reads: %llu, number of lost packets: %llu, max latency: %llu, double-loss events: %llu, triple-loss events: %llu, quadruple-loss events: %llu\n", current_time / 1000000, number_of_successful_reads, number_of_lost_packets, max_latency, double_loss_count, triple_loss_count, quadruple_loss_count);
	// 	// 	printf("Number of successful reads: %llu, number of single loss events: %llu, number of double loss events: %llu, number of triple loss events: %llu, loss percent: %llu\n", number_of_successful_reads, single_loss_count, double_loss_count, triple_loss_count, (single_loss_count + double_loss_count + triple_loss_count) / (number_of_successful_reads + single_loss_count + double_loss_count + triple_loss_count) * 100);
	// 	// 	RTT_timer = current_time;
	// 	// }
	// 	// k_sleep(K_SECONDS(1));
	// 	// nrfx_grtc_syscounter_get(&current_time);
	// 	// if (current_time - ten_seconds_timer > 10000000) {
	// 	// 	printk("Number of successful reads: %llu, number of lost packets: %llu\n", number_of_successful_reads, number_of_lost_packets);
	// 	// 	ten_seconds_timer = current_time;
	// 	// }
	// }
}