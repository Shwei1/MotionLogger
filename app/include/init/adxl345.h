#pragma once
#include "iio.h"
#include "poller.h"

struct adxl345_scale {
	double accel; // m/s^2 per LSB
};

// Starts the ADXL345 hardware FIFO at odr_hz, which must be one of
// sampling_frequency_available (25, 50, 100, 200, 400, 800, 1600, 3200 among
// the whole numbers). Sets ctx->fd and ctx->odr_hz, fills *dev for iio_stop()
// and *scale. Returns 0, or -1 with ctx->fd = -1.
int adxl345_init(struct adxl_ctx *ctx, struct iio_dev *dev,
		 struct adxl345_scale *scale, int odr_hz);
