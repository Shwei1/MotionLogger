#pragma once
#include "common.h"

// UBX

constexpr u8 UBX_SYNC1 = 0xB5;
constexpr u8 UBX_SYNC2 = 0x62;

typedef enum UbxClass : u8 {
	UBX_CLASS_ACK = 0x05,
	UBX_CLASS_CFG = 0x06,
	UBX_CLASS_NMEA = 0xF0,
} UbxClass;

typedef enum UbxId : u8 {
	UBX_ACK_NAK = 0x00,
	UBX_ACK_ACK = 0x01,
	UBX_CFG_PRT = 0x00,
	UBX_CFG_MSG = 0x01,
	UBX_CFG_RATE = 0x08,
} UbxId;

typedef enum NmeaMsgId : u8 {
	NMEA_ID_GGA = 0x00,
	NMEA_ID_GLL = 0x01,
	NMEA_ID_GSA = 0x02,
	NMEA_ID_GSV = 0x03,
	NMEA_ID_RMC = 0x04,
	NMEA_ID_VTG = 0x05,
} NmeaMsgId;

typedef struct [[gnu::packed]] {
	u8 msg_class; // UBX_CLASS_NMEA
	u8 msg_id; // NmeaId
	u8 rate; // Hz
} UbxCfgMsg;
static_assert(sizeof(UbxCfgMsg) == 3);

typedef struct [[gnu::packed]] {
	u16 meas_rate_ms;
	u16 nav_rate;
	u16 time_ref;
} UbxCfgRate;
static_assert(sizeof(UbxCfgRate) == 6);

typedef struct [[gnu::packed]] {
	u8 port_id;
	u8 reserved0;
	u16 tx_ready;
	u32 mode;
	u32 baud_rate;
	u16 in_proto_mask; // bit 0 for UBX, bit 1 for NMEA
	u16 out_proto_mask;
	u16 flags;
	u16 reserved1;
} UbxCfgPrt;
static_assert(sizeof(UbxCfgPrt) == 20);

typedef struct [[gnu::packed]] {
	u8 cls_id;
	u8 msg_id;
} UbxAck;
static_assert(sizeof(UbxAck) == 2);

// NMEA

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
