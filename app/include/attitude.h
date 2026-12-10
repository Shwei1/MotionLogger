#pragma once
#include "mahony_filter.h"
#include "rings.h"
#include <pthread.h>
#include <stdatomic.h>

struct attitude {
	struct rings *rings;
	float gyro_scale;
	float accel_scale;
	double odr_hz;
	bool use_mag;
	bool print;

	struct mahony_filter filter;
	atomic_bool stop;
	pthread_t thread;
};

int attitude_start(struct attitude *at);

void attitude_stop(struct attitude *at);
