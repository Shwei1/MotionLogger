#pragma once
#include "common.h"
#include "gnss/nmea.h"

enum gnss_field : u8 {
	GNSS_VALID_FIX = 1u << 0,
	GNSS_VALID_POS = 1u << 1,
	GNSS_VALID_ALT = 1u << 2,
	GNSS_VALID_SPEED = 1u << 3,
	GNSS_VALID_COURSE = 1u << 4,
	GNSS_VALID_HDOP = 1u << 5,
	GNSS_TS_PPS = 1u << 6,
	GNSS_VALID_TIME = 1u << 7,
};

struct gnss_sample {
	s64 ts;
	s64 utc_ms;
	s32 lat_e7;
	s32 lon_e7;
	s32 alt_mm;
	u32 speed_mm_s;
	u16 course_cdeg;
	u16 hdop_c;
	u8 num_sats;

	enum gnss_fix_quality quality;

	u8 valid;
};
