#include "iio.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <unistd.h>

constexpr char IIO_SYSFS[] = "/sys/bus/iio/devices";

static int read_attr(char const *path, char *buf, usize cap)
{
	int fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return -1;
	ssize_t n = read(fd, buf, cap - 1);
	close(fd);
	if (n < 0)
		return -1;
	buf[n] = '\0';
	buf[strcspn(buf, "\n")] = '\0';
	return 0;
}

static int find_by_name(char const *prefix, char const *name,
			struct iio_dev *out)
{
	DIR *d = opendir(IIO_SYSFS);
	if (!d)
		return -1;

	usize const plen = strlen(prefix);
	int ret = -1;
	struct dirent *e;
	while ((e = readdir(d))) {
		if (strncmp(e->d_name, prefix, plen) != 0)
			continue; // also skips . and ..
		char *end;
		long num = strtol(e->d_name + plen, &end, 10);
		if (end == e->d_name + plen || *end != '\0')
			continue;

		char path[PATH_MAX], buf[64];
		snprintf(path, sizeof path, "%s/%s/name", IIO_SYSFS, e->d_name);
		if (read_attr(path, buf, sizeof buf) < 0 || strcmp(buf, name))
			continue;

		int len = snprintf(out->sysfs, sizeof out->sysfs, "%s/%s",
				   IIO_SYSFS, e->d_name);
		if (len < 0 || (usize)len >= sizeof out->sysfs)
			continue;
		out->num = (int)num;
		ret = 0;
		break;
	}
	closedir(d);
	if (ret)
		errno = ENODEV;
	return ret;
}

int iio_find(char const *name, struct iio_dev *dev)
{
	return find_by_name("iio:device", name, dev);
}

int iio_write(struct iio_dev const *dev, char const *attr, char const *val)
{
	char path[PATH_MAX];
	snprintf(path, sizeof path, "%s/%s", dev->sysfs, attr);
	int fd = open(path, O_WRONLY | O_CLOEXEC);
	if (fd < 0)
		goto err;
	ssize_t n = write(fd, val, strlen(val));
	int const saved = errno;
	close(fd);
	errno = saved;
	if (n < 0)
		goto err;
	return 0;
err:
	fprintf(stderr, "iio: %s = %s: %s\n", path, val, strerror(errno));
	return -1;
}

int iio_write_int(struct iio_dev const *dev, char const *attr, long val)
{
	char buf[24];
	snprintf(buf, sizeof buf, "%ld", val);
	return iio_write(dev, attr, buf);
}

int iio_read_double(struct iio_dev const *dev, char const *attr, double *out)
{
	char path[PATH_MAX], buf[64];
	snprintf(path, sizeof path, "%s/%s", dev->sysfs, attr);
	if (read_attr(path, buf, sizeof buf) < 0) {
		fprintf(stderr, "iio: read %s: %s\n", path, strerror(errno));
		return -1;
	}
	*out = strtod(buf, nullptr);
	return 0;
}

int iio_enable_channels(struct iio_dev const *dev, char const *const *chans,
			usize n)
{
	for (usize i = 0; i < n; ++i) {
		char attr[64];
		snprintf(attr, sizeof attr, "scan_elements/%s_en", chans[i]);
		if (iio_write(dev, attr, "1") < 0)
			return -1;
	}
	return 0;
}

int iio_set_buffer(struct iio_dev const *dev, int length, int watermark)
{
	if (watermark < 1)
		watermark = 1;
	// The watermark may not exceed the length, so set the length first
	if (iio_write_int(dev, "buffer/length", length) < 0 ||
	    iio_write_int(dev, "buffer/watermark", watermark) < 0)
		return -1;
	return 0;
}

constexpr char CONFIGFS[] = "/sys/kernel/config";
constexpr char HRTIMER_DIR[] = "/sys/kernel/config/iio/triggers/hrtimer";

int iio_hrtimer_trigger(char const *name, int freq_hz, double *actual_hz)
{
	// EBUSY: configfs is already mounted there
	if (mount("configfs", CONFIGFS, "configfs", 0, nullptr) < 0 &&
	    errno != EBUSY) {
		perror("iio: mount configfs");
		return -1;
	}

	char path[PATH_MAX];
	snprintf(path, sizeof path, "%s/%s", HRTIMER_DIR, name);
	if (mkdir(path, 0755) < 0 && errno != EEXIST) {
		// ENOENT here means the hrtimer trigger isn't in the kernel
		fprintf(stderr,
			"iio: mkdir %s: %s (CONFIG_IIO_HRTIMER_TRIGGER?)\n",
			path, strerror(errno));
		return -1;
	}

	struct iio_dev trig;
	if (find_by_name("trigger", name, &trig) < 0) {
		fprintf(stderr, "iio: trigger %s not found\n", name);
		return -1;
	}
	if (iio_write_int(&trig, "sampling_frequency", freq_hz) < 0 ||
	    iio_read_double(&trig, "sampling_frequency", actual_hz) < 0)
		return -1;
	return 0;
}

int iio_open(struct iio_dev const *dev)
{
	char path[32];
	snprintf(path, sizeof(path), "/dev/iio:device%d", dev->num);
	return open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
}

int iio_start(struct iio_dev const *dev)
{
	if (iio_write(dev, "buffer/enable", "1") < 0)
		return -1;
	int fd = iio_open(dev);
	if (fd < 0) {
		perror("iio: open");
		iio_write(dev, "buffer/enable", "0");
		return -1;
	}
	return fd;
}

void iio_stop(struct iio_dev const *dev, int fd)
{
	if (fd >= 0)
		close(fd);
	iio_write(dev, "buffer/enable", "0");
}
