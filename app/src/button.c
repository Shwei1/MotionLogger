#include "button.h"
#include <fcntl.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>
#include <linux/input.h>
#include <sys/ioctl.h>

int button_open(unsigned key)
{
	for (int i = 0; i < 32; ++i) {
		char path[32];
		snprintf(path, sizeof path, "/dev/input/event%d", i);
		int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
		if (fd < 0)
			continue;

		u8 keys[KEY_MAX / 8 + 1] = {};
		int clock = CLOCK_MONOTONIC;
		if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof keys), keys) < 0 ||
		    !(keys[key / 8] & (1u << (key % 8))) ||
		    ioctl(fd, EVIOCSCLOCKID, &clock) < 0) {
			close(fd);
			continue;
		}
		return fd;
	}
	fprintf(stderr, "button: no input device with key %u\n", key);
	return -1;
}
