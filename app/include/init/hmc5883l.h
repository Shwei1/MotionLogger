#pragma once
#include "iio.h"
#include "poller.h"

struct hmc5883l_scale {
	double magn; // gauss per LSB
};

// Starts the HMC5883L buffer. The chip converts at odr_hz (one of 0.75 1.5 3
// 7.5 15 30 75; only whole values are accepted here) and an hrtimer trigger
// reads it at trig_hz, which should stay below odr_hz (see the .c file). Sets
// ctx->fd and ctx->odr_hz (the trigger rate, which is the rate samples
// arrive), fills *dev for iio_stop() and *scale. Returns 0, or -1 with
// ctx->fd = -1.
int hmc5883l_init(struct hmc_ctx *ctx, struct iio_dev *dev,
		  struct hmc5883l_scale *scale, int odr_hz, int trig_hz);
