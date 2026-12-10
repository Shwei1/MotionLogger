#include "init/adxl345.h"
#include <stdio.h>

// le:s16 x y z (13 significant bits), matching accel_data_raw. The driver
// has no timestamp channel: drain_adxl() spreads samples back from the read
// time using odr_hz.
static char const *const adxl_channels[] = {
	"in_accel_x",
	"in_accel_y",
	"in_accel_z",
};

constexpr int ADXL_BUFFER_LEN = 1024;
constexpr int ADXL_FIFO_MAX = 31; // hardware FIFO holds 32, driver caps at 31

int adxl345_init(struct adxl_ctx *ctx, struct iio_dev *dev,
		 struct adxl345_scale *scale, int odr_hz)
{
	ctx->fd = -1;

	if (iio_find("adxl345", dev) < 0) {
		perror("adxl345: find");
		return -1;
	}

	// 1. Stop the buffer
	if (iio_write(dev, "buffer/enable", "0") < 0)
		return -1;

	// 2. What each scan contains
	if (iio_enable_channels(dev, adxl_channels,
				sizeof adxl_channels / sizeof *adxl_channels) <
	    0)
		return -1;

	// 3. No timestamp channel, so current_timestamp_clock doesn't matter

	// 4. Sample rate. The driver only accepts exact table values.
	if (iio_write_int(dev, "in_accel_sampling_frequency", odr_hz) < 0 ||
	    iio_read_double(dev, "in_accel_sampling_frequency",
			    &ctx->odr_hz) < 0)
		return -1;

	// 5. No trigger: the driver drains its hardware FIFO from the INT1
	//    interrupt straight into the buffer

	// 6. The watermark is also passed to the chip as its FIFO interrupt
	//    level, so it can't go past the FIFO size
	int wm = (int)ctx->odr_hz / IIO_WAKE_HZ;
	if (wm > ADXL_FIFO_MAX)
		wm = ADXL_FIFO_MAX;
	if (iio_set_buffer(dev, ADXL_BUFFER_LEN, wm) < 0)
		return -1;

	// 7. Conversion factor
	if (iio_read_double(dev, "in_accel_scale", &scale->accel) < 0)
		return -1;

	// 8. Start sampling and open the data side
	ctx->fd = iio_start(dev);
	return ctx->fd < 0 ? -1 : 0;
}
