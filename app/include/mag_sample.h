#pragma once
#include "common.h"
#include <stddef.h>

struct mag_sample {
	s16 x, z, y;
	alignas(8) s64 ts;
};
static_assert(offsetof(struct mag_sample, ts) == 8);
