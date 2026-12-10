#pragma once
#include "common.h"

struct gyro_bias {
	float bias[3]; // rad/s; subtract from the gyro
	bool valid; // false until the first still window
	u32 window; // samples per window
	u32 n;
	double g_sum[3], g_sq[3], a_sum[3], a_sq[3];
};

void gyro_bias_init(struct gyro_bias *b, u32 window);

bool gyro_bias_feed(struct gyro_bias *b, float const gyro[3],
		    float const accel[3]);
