#pragma once
#include "common.h"

// UBX is used only to make the initial configuration

constexpr u32 UBX_LINE_MAX =
	92u; // largest payload accepted; longer frames are dropped

// States are prefixed UBX_STATE_ so they don't clash with UBX_SYNC1/2 in ubx.h
enum ubx_framer_state : u8 {
	UBX_STATE_SYNC1,
	UBX_STATE_SYNC2,
	UBX_STATE_CLASS,
	UBX_STATE_ID,
	UBX_STATE_LENLO,
	UBX_STATE_LENHI,
	UBX_STATE_PAYLOAD,
	UBX_STATE_CKA,
	UBX_STATE_CKB,
};

enum ubx_parser_result : u8 {
	UBX_END_OK, // cls, id, len and buf[0..len) hold a checksum-verified frame
	UBX_END_DISCARD, // a frame in progress was dropped
	UBX_INPROGRESS,
};

struct ubx_parser {
	u8 buf[UBX_LINE_MAX]; // payload only, without header and checksum
	u16 len; // reported length
	u16 idx; // tracked length so far
	u8 ck_a;
	u8 ck_b;
	u8 cls;
	u8 id;
	enum ubx_framer_state state;
};

// Feeds one byte. After UBX_END_OK the frame stays readable in the parser
// until the next sync sequence starts a new frame.
enum ubx_parser_result ubx_feed(struct ubx_parser *parser, u8 b);
