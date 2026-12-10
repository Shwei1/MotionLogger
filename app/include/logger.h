#pragma once
#include "leds.h"
#include "log_format.h"
#include "rings.h"
#include <pthread.h>
#include <stdatomic.h>

struct logger {
	struct rings *rings;
	char const *dir; // created if missing
	struct log_meta meta; // rates and scales; the rest is filled in
	struct leds *leds; // optional: activity, new file and error LEDs

	atomic_bool stop;
	pthread_t thread;
	int error; // errno that stopped logging, 0 if none (valid after stop)
};

int logger_start(struct logger *lg);

int logger_stop(struct logger *lg);
