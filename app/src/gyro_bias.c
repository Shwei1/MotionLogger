#include "gyro_bias.h"

#include <math.h>

constexpr double DEG = 3.14159265358979323846 / 180.0;

constexpr double GYRO_STILL_STD = 0.25 * DEG; // rad/s
constexpr double ACCEL_STILL_STD = 0.15; // m/s^2

constexpr double MAX_STEP = 0.5 * DEG; // rad/s

constexpr double ALPHA = 0.1;

void gyro_bias_init(struct gyro_bias *b, u32 window)
{
	*b = (struct gyro_bias){ .window = window > 1 ? window : 2 };
}

static double stddev(double sum, double sq, u32 n)
{
	double const mean = sum / n;
	double const var = sq / n - mean * mean;
	return var > 0.0 ? sqrt(var) : 0.0;
}

bool gyro_bias_feed(struct gyro_bias *b, float const gyro[3],
		    float const accel[3])
{
	for (int i = 0; i < 3; ++i) {
		b->g_sum[i] += gyro[i];
		b->g_sq[i] += (double)gyro[i] * gyro[i];
		b->a_sum[i] += accel[i];
		b->a_sq[i] += (double)accel[i] * accel[i];
	}
	if (++b->n < b->window)
		return false;

	u32 const n = b->n;
	bool still = true;
	double mean[3];
	for (int i = 0; i < 3; ++i) {
		mean[i] = b->g_sum[i] / n;
		if (stddev(b->g_sum[i], b->g_sq[i], n) > GYRO_STILL_STD ||
		    stddev(b->a_sum[i], b->a_sq[i], n) > ACCEL_STILL_STD)
			still = false;
		if (b->valid && fabs(mean[i] - b->bias[i]) > MAX_STEP)
			still = false;
	}

	// Start the next window
	b->n = 0;
	for (int i = 0; i < 3; ++i)
		b->g_sum[i] = b->g_sq[i] = b->a_sum[i] = b->a_sq[i] = 0.0;

	if (!still)
		return false;

	for (int i = 0; i < 3; ++i)
		b->bias[i] = b->valid ?
				     (float)(b->bias[i] +
					     ALPHA * (mean[i] - b->bias[i])) :
				     (float)mean[i];
	b->valid = true;
	return true;
}
