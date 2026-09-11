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

#include <SEGGER_RTT.h>
#include <string.h>

#include "esb_bench_protocol.h"

/* A sequence jump larger than this is treated as a PTX restart rather than as
 * a run of lost packets, so a reboot cannot inflate the loss counters.
 */
#define ESB_BENCH_MAX_SEQ_DELTA 1000u

/* How often the PRX pushes its on-device counters to the host. */
#define ESB_BENCH_SUMMARY_PERIOD_MS 100

bool set_0 = false, set_1 = false;

uint64_t pipe_0_offset = 0, RTT_timer = 0;

/* Benchmark counters. Written from the radio interrupt, read by the summary
 * thread. Every field is a single 32-bit word, so reads stay coherent.
 */
static uint32_t bench_rx_count[ESB_BENCH_NUM_PIPES];
static uint32_t bench_missed_gap[ESB_BENCH_NUM_PIPES];
static uint32_t bench_missed_seq[ESB_BENCH_NUM_PIPES];
static uint32_t bench_dropped_records;
static uint32_t bench_resync_count;

/* Per-pipe reception state, radio interrupt only. */
static uint32_t bench_last_rx_us[ESB_BENCH_NUM_PIPES];
static uint16_t bench_last_seq[ESB_BENCH_NUM_PIPES];
static bool bench_have_last[ESB_BENCH_NUM_PIPES];

/* Records skipped since the last successful write, reported in the next one. */
static uint16_t bench_pending_dropped;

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

/* Push one record onto the RTT channel. The channel is configured for
 * skip-on-full, so a host that stops reading costs records but never stalls
 * the radio interrupt. Skipped records are counted and reported to the host.
 */
static void bench_rtt_write(const void *record, unsigned int len)
{
	unsigned int written = SEGGER_RTT_Write(ESB_BENCH_RTT_CHANNEL, record, len);

	if (written != len) {
		bench_dropped_records++;
		if (bench_pending_dropped < UINT16_MAX) {
			bench_pending_dropped++;
		}
	}
}

/* Account for one received payload and emit its packet record. */
static void bench_on_payload(const struct esb_payload *payload, uint32_t t_rx_us)
{
	struct esb_bench_packet_record record;
	uint8_t pipe = payload->pipe;
	uint16_t seq = 0;
	uint32_t t_tx_us = 0;
	uint8_t contact = 0;

	if (pipe >= ESB_BENCH_NUM_PIPES) {
		return;
	}

	if (payload->length >= ESB_BENCH_PAYLOAD_LEN) {
		seq = (uint16_t)payload->data[ESB_BENCH_PL_SEQ_LO] |
		      ((uint16_t)payload->data[ESB_BENCH_PL_SEQ_HI] << 8);
		t_tx_us = (uint32_t)payload->data[ESB_BENCH_PL_TTX_0] |
			  ((uint32_t)payload->data[ESB_BENCH_PL_TTX_1] << 8) |
			  ((uint32_t)payload->data[ESB_BENCH_PL_TTX_2] << 16) |
			  ((uint32_t)payload->data[ESB_BENCH_PL_TTX_3] << 24);
		contact = payload->data[ESB_BENCH_PL_CONTACT];
	}

	bench_rx_count[pipe]++;

	if (bench_have_last[pipe]) {
		/* Unsigned arithmetic makes both differences wrap correctly. */
		uint32_t gap_us = t_rx_us - bench_last_rx_us[pipe];
		uint32_t intervals = esb_bench_gap_to_intervals(gap_us);
		uint16_t seq_delta = (uint16_t)(seq - bench_last_seq[pipe]);

		if (intervals > 1u) {
			bench_missed_gap[pipe] += intervals - 1u;
		}

		if (seq_delta == 0u || seq_delta > ESB_BENCH_MAX_SEQ_DELTA) {
			bench_resync_count++;
		} else {
			bench_missed_seq[pipe] += seq_delta - 1u;
		}
	}

	bench_last_rx_us[pipe] = t_rx_us;
	bench_last_seq[pipe] = seq;
	bench_have_last[pipe] = true;

	record.sync = ESB_BENCH_SYNC_PACKET;
	record.pipe = pipe;
	record.seq = seq;
	record.t_rx_us = t_rx_us;
	record.t_tx_us = t_tx_us;
	record.dropped = bench_pending_dropped;
	record.contact = contact;
	record.xor8 = esb_bench_xor8((const uint8_t *)&record,
				     ESB_BENCH_PACKET_RECORD_LEN - 1);

	bench_pending_dropped = 0;
	bench_rtt_write(&record, ESB_BENCH_PACKET_RECORD_LEN);
}

/* Emit the on-device counters. These stay correct even when packet records
 * are skipped, so the host can always recover exact totals.
 */
static void bench_emit_summary(void)
{
	static uint16_t summary_seq;
	struct esb_bench_summary_record record;
	uint64_t now = 0;

	nrfx_grtc_syscounter_get(&now);

	memset(&record, 0, sizeof(record));
	record.sync = ESB_BENCH_SYNC_SUMMARY;
	record.flags = 0;
	record.summary_seq = summary_seq++;
	record.t_us = (uint32_t)now;
	for (int i = 0; i < ESB_BENCH_NUM_PIPES; i++) {
		record.rx_count[i] = bench_rx_count[i];
		record.missed_gap[i] = bench_missed_gap[i];
		record.missed_seq[i] = bench_missed_seq[i];
	}
	record.dropped_records = bench_dropped_records;
	record.resync_count = bench_resync_count;
	record.xor8 = esb_bench_xor8((const uint8_t *)&record,
				     ESB_BENCH_SUMMARY_RECORD_LEN - 1);

	bench_rtt_write(&record, ESB_BENCH_SUMMARY_RECORD_LEN);
}

void event_handler(struct esb_evt const *event)
{
	switch (event->evt_id) {
	case ESB_EVENT_TX_SUCCESS:
		LOG_DBG("TX SUCCESS EVENT");
		break;
	case ESB_EVENT_TX_FAILED:
		LOG_DBG("TX FAILED EVENT");
		break;
	case ESB_EVENT_RX_RECEIVED:
		/* Drain the FIFO. Leaving a queued payload behind would be counted
		 * later as a missed polling interval, which is the very quantity
		 * this firmware exists to measure.
		 */
		while (esb_read_rx_payload(&rx_payload) == 0) {
			uint64_t current_time = 0;
			nrfx_grtc_syscounter_get(&current_time);

			/* Check for Ack payload */
			if (rx_payload.noack == false) {
				/* Set pipe 0 offset if not already set */
				if (pipe_0_offset == 0) {
					/* First active PTX, set offset to current time */
					pipe_0_offset = current_time;
					RTT_timer = current_time;
				}

				/* Send ACK payload containing the desired offset. Pipe 0 sends
				 * offset, Pipe 1 sends offset + 250us
				 */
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
				/* Write to payload data. First packet should be 0xFF as a flag
				 * to show that the offset is being sent. Then send the offset in
				 * the next 4 bytes.
				 */
				tx_payload.data[0] = 0xFF; // Flag to show that the offset is being sent
				tx_payload.data[1] = (offset_send >> 24) & 0xFF;
				tx_payload.data[2] = (offset_send >> 16) & 0xFF;
				tx_payload.data[3] = (offset_send >> 8) & 0xFF;
				tx_payload.data[4] = offset_send & 0xFF;
				tx_payload.length = 5; // Set length to 5 bytes, first byte is the flag, next 4 bytes are the offset

				int err = esb_write_payload(&tx_payload);
				if (err) {
					/* Nothing useful to do here, and printing would
					 * perturb the timing being measured.
					 */
				}
			} else if (tx_payload.pipe == rx_payload.pipe) {
				/* Erase extraneous data from the TX FIFO buffer */
				esb_flush_tx();
			}

			if (rx_payload.noack == true) {
				/* Synchronized benchmark traffic. Record it and return;
				 * no formatting or printing happens on this path.
				 */
				bench_on_payload(&rx_payload, (uint32_t)current_time);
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

	BUILD_ASSERT(sizeof(struct esb_bench_packet_record) == ESB_BENCH_PACKET_RECORD_LEN,
		     "packet record layout changed");
	BUILD_ASSERT(sizeof(struct esb_bench_summary_record) == ESB_BENCH_SUMMARY_RECORD_LEN,
		     "summary record layout changed");

	/* Never let a full RTT buffer block the radio interrupt. Records are
	 * dropped instead, and the drop is reported to the host.
	 */
	SEGGER_RTT_SetFlagsUpBuffer(ESB_BENCH_RTT_CHANNEL, SEGGER_RTT_MODE_NO_BLOCK_SKIP);

	printk("Current time since boot: %lld ms\n", k_uptime_get());

	LOG_INF("Enhanced ShockBurst prx sample");

	err = clocks_start();
	if (err) {
		return 0;
	}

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

	printk("Benchmark records on RTT channel %d, %u us polling interval\n",
	       ESB_BENCH_RTT_CHANNEL, ESB_BENCH_TX_INTERVAL_US);

	/* Publish the on-device counters at a steady low rate. The host uses
	 * them to reconcile any packet records lost to a full RTT buffer.
	 */
	while (1) {
		k_sleep(K_MSEC(ESB_BENCH_SUMMARY_PERIOD_MS));
		bench_emit_summary();
	}
}
