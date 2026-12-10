#include "init/hmc5883l.h"
#include <stdio.h>

// The HMC5883L reports Z before Y. be:s16 x z y, then le:s64 timestamp at
// offset 8, matching mag_sample.
static char const *const hmc_channels[] = {
	"in_magn_x",
	"in_magn_z",
	"in_magn_y",
	"in_timestamp",
};

constexpr char HMC_TRIGGER[] = "hmc5883l-timer";
constexpr int HMC_BUFFER_LEN = 256;

int hmc5883l_init(struct hmc_ctx *ctx, struct iio_dev *dev,
		  struct hmc5883l_scale *scale, int odr_hz, int trig_hz)
{
	ctx->fd = -1;

	if (iio_find("hmc5883l", dev) < 0) {
		perror("hmc5883l: find");
		return -1;
	}

	// 1. Stop the buffer
	if (iio_write(dev, "buffer/enable", "0") < 0)
		return -1;

	// 2. What each scan contains
	if (iio_enable_channels(dev, hmc_channels,
				sizeof hmc_channels / sizeof *hmc_channels) < 0)
		return -1;

	// 3. Same clock as the rest of the app
	if (iio_write(dev, "current_timestamp_clock", "monotonic") < 0)
		return -1;

	// 4. Conversion rate of the chip itself (continuous mode)
	if (iio_write_int(dev, "in_magn_sampling_frequency", odr_hz) < 0)
		return -1;

	// 5. Nothing is wired to DRDY, so a timer decides when to read. On
	//    each tick the driver polls the DRDY bit and, if no new
	//    conversion is ready yet, sleeps 20 ms. Ticking slower than the
	//    conversion rate means fresh data is always waiting.
	if (iio_hrtimer_trigger(HMC_TRIGGER, trig_hz, &ctx->odr_hz) < 0 ||
	    iio_write(dev, "trigger/current_trigger", HMC_TRIGGER) < 0)
		return -1;

	// 6. Kernel buffer size and wakeup threshold
	if (iio_set_buffer(dev, HMC_BUFFER_LEN,
			   (int)ctx->odr_hz / IIO_WAKE_HZ) < 0)
		return -1;

	// 7. Conversion factor
	if (iio_read_double(dev, "in_magn_scale", &scale->magn) < 0)
		return -1;

	// 8. Start sampling and open the data side
	ctx->fd = iio_start(dev);
	return ctx->fd < 0 ? -1 : 0;
}
