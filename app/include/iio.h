#pragma once
#include "common.h"
#include <limits.h>

// An IIO device or trigger, as found under /sys/bus/iio/devices
struct iio_dev {
	char sysfs[64]; // /sys/bus/iio/devices/iio:deviceN
	int num; // N, also used in /dev/iio:deviceN and trigger names
};

// How often the poller should wake up per sensor. Each buffer's watermark is
// set so that about this many reads happen per second.
constexpr int IIO_WAKE_HZ = 50;

// Finds the device whose name attribute equals name. Sets errno to ENODEV if
// there is none.
int iio_find(char const *name, struct iio_dev *dev);

// Writes or reads one sysfs attribute, relative to dev->sysfs. Writes print
// the failing path and errno themselves.
int iio_write(struct iio_dev const *dev, char const *attr, char const *val);
int iio_write_int(struct iio_dev const *dev, char const *attr, long val);
int iio_read_double(struct iio_dev const *dev, char const *attr, double *out);

// Sets scan_elements/<chan>_en = 1 for each channel. The buffer must be
// stopped.
int iio_enable_channels(struct iio_dev const *dev, char const *const *chans,
			usize n);

// Sets the kernel buffer length (in scans) and the watermark (how many scans
// must be waiting before poll reports the fd readable).
int iio_set_buffer(struct iio_dev const *dev, int length, int watermark);

// Creates an hrtimer trigger called name ticking at freq_hz, or retunes one
// that already exists. Mounts configfs if needed. Returns the actual rate
// in *actual_hz.
int iio_hrtimer_trigger(char const *name, int freq_hz, double *actual_hz);

// Enables the buffer and opens /dev/iio:deviceN non-blocking. Returns the fd,
// or -1 with the buffer left disabled.
int iio_start(struct iio_dev const *dev);

// Closes fd (if >= 0) and disables the buffer, so the sensor stops sampling.
void iio_stop(struct iio_dev const *dev, int fd);

int iio_open(struct iio_dev const *dev);
