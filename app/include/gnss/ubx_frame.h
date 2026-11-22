#pragma once
#include "gnss/ubx.h"

constexpr usize UBX_FRAME_OVERHEAD = 8u; // sync(2) + cls + id + len(2) + ck(2)

usize ubx_frame(u8 *out, usize cap, u8 cls, u8 id, void const *payload,
		u16 len);

// Message builders
usize ubx_frame_cfg_msg(u8 *out, usize cap, struct ubx_cfg_msg const *msg);
usize ubx_frame_cfg_rate(u8 *out, usize cap, struct ubx_cfg_rate const *rate);
usize ubx_frame_cfg_prt(u8 *out, usize cap, struct ubx_cfg_prt const *prt);
