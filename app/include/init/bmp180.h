#pragma once
#include "iio.h"
#include "poller.h"

struct bmp180_scale {
	double press; // kPa per LSB (the buffer holds compensated Pa)
	double temp; // m°C per LSB (the buffer holds compensated 0.1 °C)
};

// Starts the BMP180 buffer, read by an hrtimer trigger at trig_hz. One
// reading (temperature, then pressure at 8x oversampling) takes about 30 ms,
// so trig_hz should stay at or below about 30. Sets ctx->fd and ctx->odr_hz,
// fills *dev for iio_stop() and *scale. Returns 0, or -1 with ctx->fd = -1.
int bmp180_init(struct bmp_ctx *ctx, struct iio_dev *dev,
		struct bmp180_scale *scale, int trig_hz);
