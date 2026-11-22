#pragma once
#include "common.h"
#include <stddef.h>

struct imu_data_raw {
	s16 ax, ay, az, temp, gx, gy, gz;
	alignas(8) s64 ts;
};
static_assert(offsetof(struct imu_data_raw, ts) == 16);

struct imu_sample {
	s64 ts;
	s16 a[3];
	s16 g[3];
	s16 temp;
};
