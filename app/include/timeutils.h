#pragma once
#include "common.h"

#include <time.h>

// CLOCK_MONOTONIC in ns, the clock the IIO buffers and GPIO events use
static inline u64 now_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (u64)ts.tv_sec * 1'000'000'000ull + (u64)ts.tv_nsec;
}
