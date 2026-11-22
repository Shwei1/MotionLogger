#pragma once
#include "common.h"

// UBX

constexpr u8 UBX_SYNC1 = 0xB5;
constexpr u8 UBX_SYNC2 = 0x62;

enum ubx_class : u8 {
	UBX_CLASS_ACK = 0x05,
	UBX_CLASS_CFG = 0x06,
	UBX_CLASS_NMEA = 0xF0,
};

enum ubx_id : u8 {
	UBX_ACK_NAK = 0x00,
	UBX_ACK_ACK = 0x01,
	UBX_CFG_PRT = 0x00,
	UBX_CFG_MSG = 0x01,
	UBX_CFG_RATE = 0x08,
};

enum nmea_msg_id : u8 {
	NMEA_ID_GGA = 0x00,
	NMEA_ID_GLL = 0x01,
	NMEA_ID_GSA = 0x02,
	NMEA_ID_GSV = 0x03,
	NMEA_ID_RMC = 0x04,
	NMEA_ID_VTG = 0x05,
};

struct [[gnu::packed]] ubx_cfg_msg {
	u8 msg_class; // UBX_CLASS_NMEA
	u8 msg_id; // enum nmea_msg_id
	u8 rate; // Hz
};
static_assert(sizeof(struct ubx_cfg_msg) == 3);

struct [[gnu::packed]] ubx_cfg_rate {
	u16 meas_rate_ms;
	u16 nav_rate;
	u16 time_ref;
};
static_assert(sizeof(struct ubx_cfg_rate) == 6);

struct [[gnu::packed]] ubx_cfg_prt {
	u8 port_id;
	u8 reserved0;
	u16 tx_ready;
	u32 mode;
	u32 baud_rate;
	u16 in_proto_mask; // bit 0 for UBX, bit 1 for NMEA
	u16 out_proto_mask;
	u16 flags;
	u16 reserved1;
};
static_assert(sizeof(struct ubx_cfg_prt) == 20);

struct [[gnu::packed]] ubx_ack {
	u8 cls_id;
	u8 msg_id;
};
static_assert(sizeof(struct ubx_ack) == 2);

enum ubx_message_tag : u8 {
	UBX_MSG_ACK, // ack: the command was accepted
	UBX_MSG_NAK, // ack: the command was rejected
	UBX_MSG_CFG_PRT,
	UBX_MSG_CFG_RATE,
};

// Fields are in host byte order, already converted from little endian
struct ubx_message {
	enum ubx_message_tag kind;
	union {
		struct ubx_ack ack;
		struct ubx_cfg_prt prt;
		struct ubx_cfg_rate rate;
	};
};
