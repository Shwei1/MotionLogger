#include "gnss/ubx_frame.h"
#include <endian.h>
#include <string.h>

usize ubx_frame(u8 *out, usize cap, u8 cls, u8 id, void const *payload, u16 len)
{
	usize const total = UBX_FRAME_OVERHEAD + len;
	if (cap < total)
		return 0;

	out[0] = UBX_SYNC1;
	out[1] = UBX_SYNC2;
	out[2] = cls;
	out[3] = id;
	out[4] = (u8)(len & 0xFF); // little endian
	out[5] = (u8)(len >> 8);
	if (len)
		memcpy(out + 6, payload, len);

	u8 ck_a = 0, ck_b = 0;
	for (usize i = 2; i < 6 + (usize)len; ++i) {
		ck_a += out[i];
		ck_b += ck_a;
	}
	out[total - 2] = ck_a;
	out[total - 1] = ck_b;
	return total;
}

usize ubx_frame_cfg_msg(u8 *out, usize cap, struct ubx_cfg_msg const *msg)
{
	// Single bytes only, nothing to swap
	return ubx_frame(out, cap, UBX_CLASS_CFG, UBX_CFG_MSG, msg,
			 sizeof *msg);
}

usize ubx_frame_cfg_rate(u8 *out, usize cap, struct ubx_cfg_rate const *rate)
{
	struct ubx_cfg_rate le = {
		.meas_rate_ms = htole16(rate->meas_rate_ms),
		.nav_rate = htole16(rate->nav_rate),
		.time_ref = htole16(rate->time_ref),
	};
	return ubx_frame(out, cap, UBX_CLASS_CFG, UBX_CFG_RATE, &le, sizeof le);
}

usize ubx_frame_cfg_prt(u8 *out, usize cap, struct ubx_cfg_prt const *prt)
{
	struct ubx_cfg_prt le = *prt;
	le.tx_ready = htole16(prt->tx_ready);
	le.mode = htole32(prt->mode);
	le.baud_rate = htole32(prt->baud_rate);
	le.in_proto_mask = htole16(prt->in_proto_mask);
	le.out_proto_mask = htole16(prt->out_proto_mask);
	le.flags = htole16(prt->flags);
	return ubx_frame(out, cap, UBX_CLASS_CFG, UBX_CFG_PRT, &le, sizeof le);
}
