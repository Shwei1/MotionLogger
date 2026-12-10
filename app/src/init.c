#include "init.h"
#include "gnss/nmea_framer.h"
#include "gnss/ubx.h"
#include "gnss/ubx_dispatch.h"
#include "gnss/ubx_frame.h"
#include "gnss/ubx_parser.h"
#include "poller.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>

static inline speed_t baud_to_speed(u32 baud)
{
	switch (baud) {
	case 9600:
		return B9600;
	case 19200:
		return B19200;
	case 38400:
		return B38400;
	case 57600:
		return B57600;
	case 115200:
		return B115200;
	case 230400:
		return B230400;
	}
	return 0;
}

static int uart_set_baud(int fd, u32 baudrate, int when)
{
	speed_t const speed = baud_to_speed(baudrate);
	if (!speed) {
		errno = EINVAL;
		return -1;
	}
	struct termios tio;
	if (tcgetattr(fd, &tio) < 0)
		return -1;
	if (cfsetispeed(&tio, speed) < 0 || cfsetospeed(&tio, speed) < 0)
		return -1;
	return tcsetattr(fd, when, &tio);
}

static int uart_open(char const *path, u32 baudrate)
{
	speed_t const speed = baud_to_speed(baudrate);
	if (!speed) {
		errno = EINVAL;
		return -1;
	}

	int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);

	if (fd < 0)
		return -1;

	struct termios tio;
	if (tcgetattr(fd, &tio) < 0) {
		close(fd);
		return -1;
	}

	cfmakeraw(&tio);

	tio.c_cflag |= CLOCAL | CREAD; // ignore modem lines, enable rx
	tio.c_cflag &= ~CSTOPB; // 1 stop bit
	tio.c_cflag &= ~CRTSCTS;

	if (cfsetispeed(&tio, speed) < 0 || cfsetospeed(&tio, speed) < 0) {
		close(fd);
		return -1;
	}

	// Ignored with O_NONBLOCK (EAGAIN set instead)
	tio.c_cc[VMIN] = 1;
	tio.c_cc[VTIME] = 0;

	tcflush(fd, TCIOFLUSH);
	if (tcsetattr(fd, TCSANOW, &tio) < 0) {
		close(fd);
		return -1;
	}
	return fd;
}

static s64 now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000 + ts.tv_nsec / 1'000'000;
}

static void sleep_ms(int ms)
{
	struct timespec ts = { .tv_sec = ms / 1000,
			       .tv_nsec = (ms % 1000) * 1'000'000L };
	while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
		;
}

static ssize_t read_until(int fd, u8 *buf, usize cap, s64 deadline)
{
	while (true) {
		s64 const left = deadline - now_ms();
		if (left <= 0)
			return 0;
		struct pollfd pfd = { .fd = fd, .events = POLLIN };
		int r = poll(&pfd, 1, (int)left);
		if (r < 0) {
			if (errno == EINTR)
				continue;
			return -1;
		}
		if (r == 0)
			return 0;
		ssize_t n = read(fd, buf, cap);
		if (n < 0) {
			if (errno == EAGAIN || errno == EINTR)
				continue;
			return -1;
		}
		if (n > 0)
			return n;
	}
}

static int write_all(int fd, u8 const *data, usize len)
{
	while (len) {
		ssize_t n = write(fd, data, len);
		if (n < 0) {
			if (errno == EINTR)
				continue;
			if (errno == EAGAIN) {
				struct pollfd pfd = { .fd = fd,
						      .events = POLLOUT };
				if (poll(&pfd, 1, 100) < 0 && errno != EINTR)
					return -1;
				continue;
			}
			return -1;
		}
		data += n;
		len -= (usize)n;
	}
	return 0;
}

constexpr u32 GNSS_BAUD_FACTORY = 9600;
constexpr u32 GNSS_BAUD = 115200;
constexpr u16 GNSS_MEAS_RATE_MS = 200; // 5 Hz, the NEO-6M maximum

constexpr int GNSS_PROBE_MS = 1500; // NMEA comes at least once per second
constexpr int GNSS_ACK_TIMEOUT_MS = 500;
constexpr int GNSS_CFG_RETRIES = 3;

constexpr u8 UBX_PORT_UART1 = 1;
constexpr u32 UBX_MODE_8N1 = 0x08D0;
constexpr u16 UBX_PROTO_UBX = 1u << 0;
constexpr u16 UBX_PROTO_NMEA = 1u << 1;

static bool probe_baud(int fd, u32 baud)
{
	if (uart_set_baud(fd, baud, TCSANOW) < 0)
		return false;
	tcflush(fd, TCIFLUSH); // drop bytes received at the previous rate

	struct nmea_framer framer = {};
	u8 buf[256];
	s64 const deadline = now_ms() + GNSS_PROBE_MS;
	while (true) {
		ssize_t n = read_until(fd, buf, sizeof buf, deadline);
		if (n <= 0)
			return false;
		for (ssize_t i = 0; i < n; ++i)
			if (nmea_feed(&framer, buf[i]) == NMEA_END_OK)
				return true;
	}
}

enum ack_result : u8 {
	ACK_OK,
	ACK_REJECTED,
	ACK_TIMEOUT,
	ACK_IO_ERROR,
};

static enum ack_result wait_ack(int fd, u8 cls, u8 id, int timeout_ms)
{
	struct ubx_parser parser = {};
	u8 buf[256];
	s64 const deadline = now_ms() + timeout_ms;
	while (true) {
		ssize_t n = read_until(fd, buf, sizeof buf, deadline);
		if (n < 0)
			return ACK_IO_ERROR;
		if (n == 0)
			return ACK_TIMEOUT;
		for (ssize_t i = 0; i < n; ++i) {
			struct ubx_message msg;
			if (ubx_feed(&parser, buf[i]) != UBX_END_OK)
				continue;
			if (!ubx_dispatch(parser.cls, parser.id, parser.buf,
					  parser.len, &msg))
				continue;
			if (msg.kind != UBX_MSG_ACK && msg.kind != UBX_MSG_NAK)
				continue;
			if (msg.ack.cls_id != cls || msg.ack.msg_id != id)
				continue;
			return msg.kind == UBX_MSG_ACK ? ACK_OK : ACK_REJECTED;
		}
	}
}

// Sends a CFG frame and waits for its ACK, retrying on timeout. A NAK is not
// retried.
static bool send_cfg(int fd, u8 const *frame, usize len, char const *what)
{
	u8 const cls = frame[2], id = frame[3];
	for (int attempt = 0; attempt < GNSS_CFG_RETRIES; ++attempt) {
		if (write_all(fd, frame, len) < 0) {
			perror("gnss: write");
			return false;
		}
		switch (wait_ack(fd, cls, id, GNSS_ACK_TIMEOUT_MS)) {
		case ACK_OK:
			return true;
		case ACK_REJECTED:
			fprintf(stderr, "gnss: %s rejected (NAK)\n", what);
			return false;
		case ACK_IO_ERROR:
			perror("gnss: read");
			return false;
		case ACK_TIMEOUT:
			break;
		}
	}
	fprintf(stderr, "gnss: %s not acknowledged after %d tries\n", what,
		GNSS_CFG_RETRIES);
	return false;
}

static bool set_nmea_rate(int fd, enum nmea_msg_id id, u8 rate,
			  char const *what)
{
	struct ubx_cfg_msg const msg = { .msg_class = UBX_CLASS_NMEA,
					 .msg_id = id,
					 .rate = rate };
	u8 frame[UBX_FRAME_OVERHEAD + sizeof msg];
	usize n = ubx_frame_cfg_msg(frame, sizeof frame, &msg);
	return send_cfg(fd, frame, n, what);
}

static bool switch_baud(int fd)
{
	struct ubx_cfg_prt const prt = {
		.port_id = UBX_PORT_UART1,
		.mode = UBX_MODE_8N1,
		.baud_rate = GNSS_BAUD,
		.in_proto_mask = UBX_PROTO_UBX | UBX_PROTO_NMEA,
		.out_proto_mask = UBX_PROTO_UBX | UBX_PROTO_NMEA,
	};
	u8 frame[UBX_FRAME_OVERHEAD + sizeof prt];
	usize n = ubx_frame_cfg_prt(frame, sizeof frame, &prt);

	if (write_all(fd, frame, n) < 0) {
		perror("gnss: write");
		return false;
	}
	tcdrain(fd); // command fully sent at the old rate
	sleep_ms(100); // give the module time to switch
	if (!probe_baud(fd, GNSS_BAUD)) {
		fprintf(stderr, "gnss: no NMEA at %u baud after CFG-PRT\n",
			GNSS_BAUD);
		return false;
	}
	return true;
}

int uart_init(char const *path, struct gnss_ctx *ctx)
{
	ctx->fd = -1;

	int fd = uart_open(path, GNSS_BAUD);
	if (fd < 0) {
		perror("gnss: open");
		return -1;
	}

	u32 baud = 0;
	if (probe_baud(fd, GNSS_BAUD))
		baud = GNSS_BAUD;
	else if (probe_baud(fd, GNSS_BAUD_FACTORY))
		baud = GNSS_BAUD_FACTORY;
	else {
		fprintf(stderr, "gnss: no NMEA on %s at %u or %u baud\n", path,
			GNSS_BAUD, GNSS_BAUD_FACTORY);
		goto fail;
	}

	// Keeping only RMC and GGA
	if (!set_nmea_rate(fd, NMEA_ID_GSV, 0, "disable GSV") ||
	    !set_nmea_rate(fd, NMEA_ID_GSA, 0, "disable GSA") ||
	    !set_nmea_rate(fd, NMEA_ID_GLL, 0, "disable GLL") ||
	    !set_nmea_rate(fd, NMEA_ID_VTG, 0, "disable VTG") ||
	    !set_nmea_rate(fd, NMEA_ID_RMC, 1, "enable RMC") ||
	    !set_nmea_rate(fd, NMEA_ID_GGA, 1, "enable GGA"))
		goto fail;

	if (baud != GNSS_BAUD && !switch_baud(fd))
		goto fail;

	struct ubx_cfg_rate const rate = {
		.meas_rate_ms = GNSS_MEAS_RATE_MS,
		.nav_rate = 1,
		.time_ref = 1,
	};
	u8 frame[UBX_FRAME_OVERHEAD + sizeof rate];
	usize n = ubx_frame_cfg_rate(frame, sizeof frame, &rate);
	if (!send_cfg(fd, frame, n, "CFG-RATE"))
		goto fail;

	ctx->fd = fd;
	return 0;

fail:
	close(fd);
	return -1;
}

// Initialise PPS

constexpr u32 GNSS_PPS_LINE = 22;

int pps_open(void)
{
	char path[32];

	for (size_t i = 0; i < 8; ++i) {
		snprintf(path, sizeof(path), "/dev/gpiochip%zu", i);
		int chip = open(path, O_RDWR | O_CLOEXEC);
		if (chip < 0)
			continue;

		struct gpiochip_info info = { 0 };

		if (ioctl(chip, GPIO_GET_CHIPINFO_IOCTL, &info) < 0 ||
		    strcmp(info.label, "pinctrl-rp1") != 0) {
			close(chip);
			continue;
		}

		struct gpio_v2_line_request req = {
			.offsets = { GNSS_PPS_LINE },
			.num_lines = 1,
			.consumer = "gnss-pps",
			// Event timestamps default to CLOCK_MONOTONIC, the same
			// clock as the IIO buffers
			.config.flags = GPIO_V2_LINE_FLAG_INPUT |
					GPIO_V2_LINE_FLAG_EDGE_RISING |
					GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN,
		};
		int const ret = ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &req);
		int const saved = errno;
		close(chip); // the line fd stays valid on its own
		if (ret < 0) {
			errno = saved;
			perror("pps: request line");
			return -1;
		}

		// Non-blocking like the other fds, so the poller can drain
		// edge events until EAGAIN
		int const fl = fcntl(req.fd, F_GETFL);
		if (fl < 0 || fcntl(req.fd, F_SETFL, fl | O_NONBLOCK) < 0) {
			perror("pps: fcntl");
			close(req.fd);
			return -1;
		}
		return req.fd;
	}

	fprintf(stderr, "pps: no pinctrl-rp1 gpiochip found\n");
	errno = ENODEV;
	return -1;
}
