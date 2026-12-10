#pragma once
#include "iio.h"
#include "poller.h"

// Multiply a raw value by these to get SI units
struct mpu6050_scale {
	double accel; // m/s^2 per LSB
	double gyro; // rad/s per LSB
	double temp; // m°C per LSB, applied after adding temp_offset
	double temp_offset; // LSB
};

// Starts the MPU6050 buffer at odr_hz (4..1000, rounded by the chip to
// 1 kHz / (1 + divider)). Sets ctx->fd and ctx->odr_hz (the actual rate),
// fills *dev for iio_stop() and *scale for the filter. Returns 0, or -1 with
// ctx->fd = -1.
int mpu6050_init(struct mpu_ctx *ctx, struct iio_dev *dev,
		 struct mpu6050_scale *scale, int odr_hz);
