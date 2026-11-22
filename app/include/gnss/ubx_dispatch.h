#pragma once
#include "gnss/ubx.h"

bool ubx_dispatch(u8 cls, u8 id, u8 const *payload, u16 len,
		  struct ubx_message *out);
