#pragma once
#include "common.h"

struct baro_sample {
	u32 press;
	s32 temp;
	alignas(8) s64 ts;
};
static_assert(offsetof(struct baro_sample, ts) == 8);
