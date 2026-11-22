#pragma once
#include "common.h"

typedef struct {
	u8 hour, min, sec;
	u16 ms;
} NmeaTime;

typedef struct {
	u8 day, month;
	u16 year;
} NmeaDate;

typedef enum GnssFixQuality : u8 {
	GNSS_FIX_NONE = 0,
	GNSS_FIX_GPS = 1,
	GNSS_FIX_DGPS = 2,
	GNSS_FIX_DR = 6,
} GnssFixQuality;

typedef enum RmcField : u8 {
	RMC_VALID_TIME = 1u << 0,
	RMC_VALID_POS = 1u << 1,
	RMC_VALID_SPEED = 1u << 2,
	RMC_VALID_COURSE = 1u << 3,
	RMC_VALID_DATE = 1u << 4,
} RmcField;

typedef struct {
	NmeaTime time;
	NmeaDate date;
	s32 lat_e7; // degrees * 1e7, positive means north
	s32 lon_e7; // degrees * 1e7, positive means east
	u32 speed_mm_s;
	u16 course_cdeg; // degrees * 100
	bool active;
	u8 valid; // bitmask for which fields are valid
} NmeaRmc;

typedef enum GgaField : u8 {
	GGA_VALID_TIME = 1u << 0,
	GGA_VALID_POS = 1u << 1,
	GGA_VALID_HDOP = 1u << 2,
	GGA_VALID_ALT = 1u << 3,
} GgaField;

typedef struct {
	NmeaTime time;
	s32 lat_e7;
	s32 lon_e7;
	s32 alt_mm; // above MSL
	s32 geoid_sep_mm;
	u16 hdop_c;
	u8 num_sats;
	GnssFixQuality quality;
	u8 valid;
} NmeaGga;

typedef enum NmeaMessageTag : u8 {
	NMEA_MSG_RMC,
	NMEA_MSG_GGA,
} NmeaMessageTag;

typedef struct {
	NmeaMessageTag kind;
	union {
		NmeaRmc rmc;
		NmeaGga gga;
	};
} NmeaMessage;
