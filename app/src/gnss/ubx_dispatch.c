#include "gnss/ubx_dispatch.h"
#include <endian.h>
#include <string.h>

static bool parse_ack(u8 const *payload, u16 len, struct ubx_ack *out)
{
	if (len != sizeof *out)
		return false;
	memcpy(out, payload, sizeof *out);
	return true;
}

static bool parse_cfg_prt(u8 const *payload, u16 len, struct ubx_cfg_prt *out)
{
	if (len != sizeof *out)
		return false;
	memcpy(out, payload, sizeof *out);
	out->tx_ready = le16toh(out->tx_ready);
	out->mode = le32toh(out->mode);
	out->baud_rate = le32toh(out->baud_rate);
	out->in_proto_mask = le16toh(out->in_proto_mask);
	out->out_proto_mask = le16toh(out->out_proto_mask);
	out->flags = le16toh(out->flags);
	return true;
}

static bool parse_cfg_rate(u8 const *payload, u16 len, struct ubx_cfg_rate *out)
{
	if (len != sizeof *out)
		return false;
	memcpy(out, payload, sizeof *out);
	out->meas_rate_ms = le16toh(out->meas_rate_ms);
	out->nav_rate = le16toh(out->nav_rate);
	out->time_ref = le16toh(out->time_ref);
	return true;
}

bool ubx_dispatch(u8 cls, u8 id, u8 const *payload, u16 len,
		  struct ubx_message *out)
{
	switch (cls) {
	case UBX_CLASS_ACK:
		switch (id) {
		case UBX_ACK_ACK:
			out->kind = UBX_MSG_ACK;
			return parse_ack(payload, len, &out->ack);
		case UBX_ACK_NAK:
			out->kind = UBX_MSG_NAK;
			return parse_ack(payload, len, &out->ack);
		}
		return false;

	case UBX_CLASS_CFG:
		switch (id) {
		case UBX_CFG_PRT:
			// The poll request has an empty or 1-byte payload
			// only the 20-byte response is a message for us
			out->kind = UBX_MSG_CFG_PRT;
			return parse_cfg_prt(payload, len, &out->prt);
		case UBX_CFG_RATE:
			out->kind = UBX_MSG_CFG_RATE;
			return parse_cfg_rate(payload, len, &out->rate);
		}
		return false;
	}
	return false; // might be fine but we don't need it
}
