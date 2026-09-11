/*
 * Shared wire format for the PresToe wireless-contact benchmark.
 *
 * Three layers are described here:
 *
 *   1. The 8-byte ESB payload a PTX foot sensor sends to the PRX every
 *      ESB_BENCH_TX_INTERVAL_US microseconds.
 *   2. The 16-byte packet record the PRX pushes over SEGGER RTT, one per
 *      received payload.
 *   3. The 44-byte summary record the PRX pushes over RTT at a low rate.
 *      It carries on-device counters, so the totals stay correct even when
 *      per-packet records are dropped because the RTT buffer was full.
 *
 * Both record types are little-endian, start with a distinct sync byte and
 * end with an XOR checksum over every preceding byte. That lets the host
 * framer resynchronize at any point, and lets it ignore the console text
 * that Zephyr writes onto the same RTT channel.
 */

#ifndef ESB_BENCH_PROTOCOL_H_
#define ESB_BENCH_PROTOCOL_H_

#include <stdint.h>

/* Nominal PTX polling interval. Loss is inferred from receive gaps against
 * this interval: a gap of one interval means no loss, two intervals means one
 * missed poll, and so on.
 */
#define ESB_BENCH_TX_INTERVAL_US 500u

/* Half an interval, used as the rounding term when converting a gap into a
 * count of polling intervals.
 */
#define ESB_BENCH_HALF_INTERVAL_US (ESB_BENCH_TX_INTERVAL_US / 2u)

#define ESB_BENCH_NUM_PIPES 2

/* RTT up-buffer the PRX writes records to. Channel 0 is the console channel,
 * which every host-side J-Link backend can read; the framer tolerates the
 * console text mixed in.
 */
#ifndef ESB_BENCH_RTT_CHANNEL
#define ESB_BENCH_RTT_CHANNEL 0
#endif

/* ------------------------------------------------------------------ */
/* PTX -> PRX payload, 8 bytes                                         */
/* ------------------------------------------------------------------ */
#define ESB_BENCH_PAYLOAD_LEN 8

#define ESB_BENCH_PL_SEQ_LO   0 /* uint16 little-endian, wraps at 65536 */
#define ESB_BENCH_PL_SEQ_HI   1
#define ESB_BENCH_PL_TTX_0    2 /* uint32 little-endian, PTX GRTC low word */
#define ESB_BENCH_PL_TTX_1    3
#define ESB_BENCH_PL_TTX_2    4
#define ESB_BENCH_PL_TTX_3    5
#define ESB_BENCH_PL_CONTACT  6 /* contact/GPIO bitmask */
#define ESB_BENCH_PL_FLAGS    7

#define ESB_BENCH_FLAG_SYNCED 0x01u /* PTX finished the ACK handshake */
#define ESB_BENCH_FLAG_EDGE   0x02u /* a contact edge landed in this interval */

/* ------------------------------------------------------------------ */
/* PRX -> host records                                                 */
/* ------------------------------------------------------------------ */
#define ESB_BENCH_SYNC_PACKET  0xA5u
#define ESB_BENCH_SYNC_SUMMARY 0xB6u

#define ESB_BENCH_PACKET_RECORD_LEN  16
#define ESB_BENCH_SUMMARY_RECORD_LEN 44

struct __attribute__((packed)) esb_bench_packet_record {
	uint8_t  sync;      /* ESB_BENCH_SYNC_PACKET */
	uint8_t  pipe;      /* 0 or 1 */
	uint16_t seq;       /* sequence number from the PTX payload */
	uint32_t t_rx_us;   /* PRX GRTC low word at reception */
	uint32_t t_tx_us;   /* PTX GRTC low word from the payload */
	uint16_t dropped;   /* records skipped since the last successful write */
	uint8_t  contact;   /* contact bitmask from the payload */
	uint8_t  xor8;      /* XOR of bytes 0..14 */
};

struct __attribute__((packed)) esb_bench_summary_record {
	uint8_t  sync;        /* ESB_BENCH_SYNC_SUMMARY */
	uint8_t  flags;
	uint16_t summary_seq;
	uint32_t t_us;                            /* PRX GRTC low word */
	uint32_t rx_count[ESB_BENCH_NUM_PIPES];   /* payloads received */
	uint32_t missed_gap[ESB_BENCH_NUM_PIPES]; /* missed polls, gap-inferred */
	uint32_t missed_seq[ESB_BENCH_NUM_PIPES]; /* missed polls, seq-inferred */
	uint32_t dropped_records;                 /* RTT writes skipped */
	uint32_t resync_count;                    /* PTX restarts observed */
	uint16_t reserved0;
	uint8_t  reserved1;
	uint8_t  xor8;                            /* XOR of bytes 0..42 */
};

static inline uint8_t esb_bench_xor8(const uint8_t *bytes, unsigned int len)
{
	uint8_t acc = 0;

	for (unsigned int i = 0; i < len; i++) {
		acc = (uint8_t)(acc ^ bytes[i]);
	}

	return acc;
}

/* Convert a same-pipe receive gap into the number of polling intervals it
 * spans. A gap of one interval is the nominal case and returns 1.
 */
static inline uint32_t esb_bench_gap_to_intervals(uint32_t gap_us)
{
	return (gap_us + ESB_BENCH_HALF_INTERVAL_US) / ESB_BENCH_TX_INTERVAL_US;
}

#endif /* ESB_BENCH_PROTOCOL_H_ */
