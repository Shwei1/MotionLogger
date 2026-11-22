#pragma once
#include <stddef.h>
#include "common.h"

constexpr size_t NMEA_LINE_MAX = 96; // spec max is 82 chars

struct nmea_stats {
	u32 lines_ok;
	u32 bytes_skipped; // bytes outside any sentence (CR/LF between lines excluded)
	u32 bad_checksum; // full frame but XOR crc didn't match
	u32 overflow; // line longer than NMEA_LINE_MAX
	u32 truncated; // CR/LF or a non-printable byte arrived mid-sentence
	u32 bytes_discarded; // bytes inside sentences that got thrown away
	u32 resyncs; // '$' arrived mid-sentence; old one dropped, new one started
};

enum nmea_framer_state : u8 {
	NMEA_IDLE = 0,
	NMEA_PAYLOAD,
	NMEA_CK1,
	NMEA_CK2,
};

enum nmea_framer_result : u8 {
	NMEA_END_OK, // framer->line holds "$...*hh", NUL-terminated, crc verified
	NMEA_END_DISCARD, // a sentence in progress was just dropped
	NMEA_INPROGRESS
};

struct nmea_framer {
	struct nmea_stats stats;
	usize received;
	enum nmea_framer_state state;
	u8 xor_crc;
	u8 received_crc;
	char line[NMEA_LINE_MAX];
};

enum nmea_framer_result nmea_feed(struct nmea_framer *framer, u8 byte);
