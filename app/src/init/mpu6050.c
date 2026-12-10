#include "init/mpu6050.h"
#include <stdio.h>

// In scan_index order, which is also imu_data_raw's layout:
// be:s16 ax ay az temp gx gy gz, then le:s64 timestamp at offset 16
static char const *const mpu_channels[] = {
	"in_accel_x",	"in_accel_y",	"in_accel_z",	"in_temp",
	"in_anglvel_x", "in_anglvel_y", "in_anglvel_z", "in_timestamp",
};

constexpr int MPU_BUFFER_LEN = 1024; // scans, about 5 s at 200 Hz

int mpu6050_init(struct mpu_ctx *ctx, struct iio_dev *dev,
		 struct mpu6050_scale *scale, int odr_hz)
{
	ctx->fd = -1;

	if (iio_find("mpu6050", dev) < 0) {
		perror("mpu6050: find");
		return -1;
	}

	// 1. Stop the buffer: everything below is refused (EBUSY) while it runs
	if (iio_write(dev, "buffer/enable", "0") < 0)
		return -1;

	// 2. What each scan contains
	if (iio_enable_channels(dev, mpu_channels,
				sizeof mpu_channels / sizeof *mpu_channels) < 0)
		return -1;

	// 3. Stamp samples with CLOCK_MONOTONIC, like the rest of the app.
	//    The IIO default is CLOCK_REALTIME.
	if (iio_write(dev, "current_timestamp_clock", "monotonic") < 0)
		return -1;

	// 4. Sample rate; read back what the divider actually gives
	if (iio_write_int(dev, "sampling_frequency", odr_hz) < 0 ||
	    iio_read_double(dev, "sampling_frequency", &ctx->odr_hz) < 0)
		return -1;

	// 5. The MPU's own data-ready trigger, "<name>-dev<N>". The driver
	//    attaches it at probe, but set it in case it was changed.
	char trig[32];
	snprintf(trig, sizeof trig, "mpu6050-dev%d", dev->num);
	if (iio_write(dev, "trigger/current_trigger", trig) < 0)
		return -1;

	// 6. Kernel buffer size and wakeup threshold
	if (iio_set_buffer(dev, MPU_BUFFER_LEN,
			   (int)ctx->odr_hz / IIO_WAKE_HZ) < 0)
		return -1;

	// 7. Conversion factors for the filter
	if (iio_read_double(dev, "in_accel_scale", &scale->accel) < 0 ||
	    iio_read_double(dev, "in_anglvel_scale", &scale->gyro) < 0 ||
	    iio_read_double(dev, "in_temp_scale", &scale->temp) < 0 ||
	    iio_read_double(dev, "in_temp_offset", &scale->temp_offset) < 0)
		return -1;

	// 8. Start sampling and open the data side
	ctx->fd = iio_start(dev);
	return ctx->fd < 0 ? -1 : 0;
}
