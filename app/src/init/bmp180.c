#include "init/bmp180.h"
#include <stdio.h>

// The driver only accepts pressure and temperature together.
// u32 press, s32 temp (native endian), then s64 timestamp at offset 8,
// matching baro_sample.
static char const *const bmp_channels[] = {
	"in_pressure",
	"in_temp",
	"in_timestamp",
};

constexpr char BMP_TRIGGER[] = "bmp180-timer";
constexpr int BMP_BUFFER_LEN = 128;
constexpr int BMP_PRESS_OVERSAMPLING = 8; // 1, 2, 4 or 8

int bmp180_init(struct bmp_ctx *ctx, struct iio_dev *dev,
		struct bmp180_scale *scale, int trig_hz)
{
	ctx->fd = -1;

	if (iio_find("bmp180", dev) < 0) {
		perror("bmp180: find");
		return -1;
	}

	// 1. Stop the buffer
	if (iio_write(dev, "buffer/enable", "0") < 0)
		return -1;

	// 2. What each scan contains
	if (iio_enable_channels(dev, bmp_channels,
				sizeof bmp_channels / sizeof *bmp_channels) < 0)
		return -1;

	// 3. Same clock as the rest of the app
	if (iio_write(dev, "current_timestamp_clock", "monotonic") < 0)
		return -1;

	// 4. No sampling_frequency on the BMP180: it converts on demand, and
	//    oversampling sets how long that takes (8x: 25.5 ms + 4.5 ms temp)
	if (iio_write_int(dev, "in_pressure_oversampling_ratio",
			  BMP_PRESS_OVERSAMPLING) < 0)
		return -1;

	// 5. Nothing wired to EOC, so a timer decides when to convert
	if (iio_hrtimer_trigger(BMP_TRIGGER, trig_hz, &ctx->odr_hz) < 0 ||
	    iio_write(dev, "trigger/current_trigger", BMP_TRIGGER) < 0)
		return -1;

	// 6. Kernel buffer size and wakeup threshold
	if (iio_set_buffer(dev, BMP_BUFFER_LEN,
			   (int)ctx->odr_hz / IIO_WAKE_HZ) < 0)
		return -1;

	// 7. Conversion factors
	if (iio_read_double(dev, "in_pressure_scale", &scale->press) < 0 ||
	    iio_read_double(dev, "in_temp_scale", &scale->temp) < 0)
		return -1;

	// 8. Start sampling and open the data side
	ctx->fd = iio_start(dev);
	return ctx->fd < 0 ? -1 : 0;
}
