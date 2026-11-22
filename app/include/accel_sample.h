#pragma once
#include "common.h"

struct accel_data_raw {
	s16 x, y, z;
};

struct accel_sample {
	s64 ts; // ns
	s16 x, y, z; // raw
};
