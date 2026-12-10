#include "poller.h"
#include "rings.h"
#include "gnss/nmea_parser.h"
#include "timeutils.h"
#include "app_result.h"
#include "common.h"
#include "ring_buffer.h"
#include <endian.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <sys/epoll.h>

constexpr s64 NS_PER_MS = 1'000'000;
constexpr s64 NS_PER_S = 1'000'000'000;

constexpr s64 GNSS_MAX_LATENCY_NS = 500 * NS_PER_MS;

static s64 days_from_civil(s32 y, u32 m, u32 d)
{
	y -= m <= 2;
	s32 const era = (y >= 0 ? y : y - 399) / 400;
	u32 const yoe = (u32)(y - era * 400);
	u32 const doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
	u32 const doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	return (s64)era * 146'097 + (s64)doe - 719'468;
}

static s64 time_of_day_ms(struct nmea_time const *t)
{
	return ((s64)t->hour * 3600 + t->min * 60 + t->sec) * 1000 + t->ms;
}

static s64 message_tod(struct nmea_message const *msg)
{
	if (msg->kind == NMEA_MSG_RMC)
		return (msg->rmc.valid & RMC_VALID_TIME) ?
			       time_of_day_ms(&msg->rmc.time) :
			       -1;
	return (msg->gga.valid & GGA_VALID_TIME) ?
		       time_of_day_ms(&msg->gga.time) :
		       -1;
}

static s64 epoch_tod(struct gnss_epoch const *e)
{
	if ((e->valid & GNSS_VALID_RMC) && (e->rmc.valid & RMC_VALID_TIME))
		return time_of_day_ms(&e->rmc.time);
	if ((e->valid & GNSS_VALID_GGA) && (e->gga.valid & GGA_VALID_TIME))
		return time_of_day_ms(&e->gga.time);
	return -1;
}

static s64 epoch_ts(struct gnss_ctx *ctx, s64 tod, bool fix, u8 *valid)
{
	s64 const rx = (s64)ctx->epoch.rx_ts;
	if (ctx->pps_ts && tod >= 0 && fix) {
		s64 ts = ctx->pps_ts + (tod % 1000) * NS_PER_MS;
		if (ts > rx)
			ts -= NS_PER_S;
		s64 const latency = rx - ts;
		if (latency >= 0 && latency < GNSS_MAX_LATENCY_NS) {
			*valid |= GNSS_TS_PPS;
			return ts;
		}
	}
	++ctx->gnss_stats.ts_fallback;
	return rx;
}

static struct gnss_sample build_sample(struct gnss_ctx *ctx)
{
	struct nmea_rmc const *rmc = &ctx->epoch.rmc;
	struct nmea_gga const *gga = &ctx->epoch.gga;
	struct gnss_sample s = {
		.num_sats = gga->num_sats,
		.quality = gga->quality,
	};

	bool const fix = rmc->active && gga->quality != GNSS_FIX_NONE;
	if (fix)
		s.valid |= GNSS_VALID_FIX;

	if (rmc->valid & RMC_VALID_POS) {
		s.lat_e7 = rmc->lat_e7;
		s.lon_e7 = rmc->lon_e7;
		s.valid |= GNSS_VALID_POS;
	} else if (gga->valid & GGA_VALID_POS) {
		s.lat_e7 = gga->lat_e7;
		s.lon_e7 = gga->lon_e7;
		s.valid |= GNSS_VALID_POS;
	}
	if (gga->valid & GGA_VALID_ALT) {
		s.alt_mm = gga->alt_mm;
		s.valid |= GNSS_VALID_ALT;
	}
	if (rmc->valid & RMC_VALID_SPEED) {
		s.speed_mm_s = rmc->speed_mm_s;
		s.valid |= GNSS_VALID_SPEED;
	}
	if (rmc->valid & RMC_VALID_COURSE) { // empty when not moving
		s.course_cdeg = rmc->course_cdeg;
		s.valid |= GNSS_VALID_COURSE;
	}
	if (gga->valid & GGA_VALID_HDOP) {
		s.hdop_c = gga->hdop_c;
		s.valid |= GNSS_VALID_HDOP;
	}

	s64 const tod = epoch_tod(&ctx->epoch);
	if ((rmc->valid & (RMC_VALID_TIME | RMC_VALID_DATE)) ==
	    (RMC_VALID_TIME | RMC_VALID_DATE)) {
		s64 const days = days_from_civil(
			rmc->date.year, rmc->date.month, rmc->date.day);
		s.utc_ms = days * 86'400'000 + tod;
		s.valid |= GNSS_VALID_TIME;
	}

	s.ts = epoch_ts(ctx, tod, fix, &s.valid);
	return s;
}

static void gnss_on_message(struct gnss_ctx *ctx,
			    struct nmea_message const *msg, u64 rx_ts)
{
	struct gnss_epoch *e = &ctx->epoch;
	u8 const bit = msg->kind == NMEA_MSG_RMC ? GNSS_VALID_RMC :
						   GNSS_VALID_GGA;

	if (e->valid &&
	    (epoch_tod(e) != message_tod(msg) || (e->valid & bit))) {
		++ctx->gnss_stats.orphaned;
		*e = (struct gnss_epoch){};
	}

	if (!e->valid)
		e->rx_ts = rx_ts;
	if (msg->kind == NMEA_MSG_RMC)
		e->rmc = msg->rmc;
	else
		e->gga = msg->gga;
	e->valid |= bit;

	if (e->valid != (GNSS_VALID_RMC | GNSS_VALID_GGA))
		return;

	struct gnss_sample const s = build_sample(ctx);
	*e = (struct gnss_epoch){};

	++ctx->stats.samples;
	if (!ring_push(ctx->logger_ring, s))
		++ctx->stats.dropped_logger;
	if (!ring_push(ctx->filter_ring, s))
		++ctx->stats.dropped_filter;
}

static bool nmea_is_wanted(char const *line)
{
	return strlen(line) >= 7 && (strncmp(line + 3, "RMC,", 4) == 0 ||
				     strncmp(line + 3, "GGA,", 4) == 0);
}

static enum app_result drain_gnss(struct gnss_ctx *ctx)
{
	u8 buf[256u];
	while (true) {
		ssize_t n = read(ctx->fd, buf, sizeof(buf));
		if (n < 0) {
			if (errno == EAGAIN)
				return APP_SENSOR_FD_BUSY;
			if (errno == EINTR)
				continue;
			perror("read gnss");
			return APP_ERR_GENERIC;
		}
		if (n == 0)
			return APP_OK;

		u64 const rx_ts = now_ns();
		for (ssize_t i = 0; i < n; ++i) {
			u32 const crc_errors = ctx->framer.stats.bad_checksum;
			enum nmea_framer_result const r =
				nmea_feed(&ctx->framer, buf[i]);
			if (r == NMEA_END_DISCARD) {
				if (ctx->framer.stats.bad_checksum !=
				    crc_errors)
					++ctx->gnss_stats.bad_checksum;
				else
					++ctx->gnss_stats.discarded;
				continue;
			}
			if (r != NMEA_END_OK)
				continue;

			struct nmea_message msg;
			if (nmea_dispatch(ctx->framer.line, &msg))
				gnss_on_message(ctx, &msg, rx_ts);
			else if (nmea_is_wanted(ctx->framer.line))
				++ctx->gnss_stats.bad_format;
		}
	}
}

static enum app_result drain_adxl(struct adxl_ctx *ctx)
{
	struct accel_data_raw buf[32];
	while (true) {
		ssize_t n = read(ctx->fd, buf, sizeof(buf));
		if (n < 0) {
			if (errno == EAGAIN)
				return APP_SENSOR_FD_BUSY;
			if (errno == EINTR)
				continue;
			perror("read adxl");
			return APP_ERR_GENERIC;
		}
		if (n == 0)
			return APP_OK;

		struct timespec now;
		clock_gettime(CLOCK_MONOTONIC, &now);
		size_t const cnt = n / sizeof(buf[0]);

		s64 t_last = now.tv_sec * 1'000'000'000ll + now.tv_nsec;
		s64 dt = (s64)(1e9 / ctx->odr_hz);

		for (size_t i = 0; i < cnt; ++i) {
			struct accel_sample s = {
				.ts = t_last - (s64)(cnt - 1 - i) * dt,
				.x = (s16)le16toh((u16)buf[i].x),
				.y = (s16)le16toh((u16)buf[i].y),
				.z = (s16)le16toh((u16)buf[i].z),
			};
			++ctx->stats.samples;
			if (!ring_push(ctx->logger_ring, s))
				++ctx->stats.dropped_logger;
			if (!ring_push(ctx->filter_ring, s))
				++ctx->stats.dropped_filter;
		}
		if ((size_t)n < sizeof(buf)) // drained
			return APP_OK;
	}
}

static enum app_result drain_mpu(struct mpu_ctx *ctx)
{
	struct imu_data_raw buf[32];
	while (true) {
		ssize_t n = read(ctx->fd, buf, sizeof(buf));
		if (n < 0) {
			if (errno == EAGAIN)
				return APP_SENSOR_FD_BUSY;
			if (errno == EINTR)
				continue;
			perror("read mpu");
			return APP_ERR_GENERIC;
		}
		if (n == 0)
			return APP_OK;

		size_t const cnt = n / sizeof(buf[0]);

		for (size_t i = 0; i < cnt; ++i) {
			auto raw = buf[i];

			struct imu_sample s = { .ts = raw.ts,
						.a = { (s16)be16toh(raw.ax),
						       (s16)be16toh(raw.ay),
						       (s16)be16toh(raw.az) },
						.g = { (s16)be16toh(raw.gx),
						       (s16)be16toh(raw.gy),
						       (s16)be16toh(raw.gz) },
						.temp = (s16)be16toh(
							raw.temp) };

			++ctx->stats.samples;
			if (!ring_push(ctx->logger_ring, s))
				++ctx->stats.dropped_logger;
			if (!ring_push(ctx->filter_ring, s))
				++ctx->stats.dropped_filter;
		}
		if ((size_t)n < sizeof(buf)) // drained
			return APP_OK;
	}
}

static enum app_result drain_hmc(struct hmc_ctx *ctx)
{
	struct mag_sample buf[32];
	while (true) {
		ssize_t n = read(ctx->fd, buf, sizeof(buf));
		if (n < 0) {
			if (errno == EAGAIN)
				return APP_SENSOR_FD_BUSY;
			if (errno == EINTR)
				continue;
			perror("read hmc");
			return APP_ERR_GENERIC;
		}
		if (n == 0)
			return APP_OK;

		size_t const cnt = n / sizeof(buf[0]);

		for (size_t i = 0; i < cnt; ++i) {
			auto raw = buf[i];

			// The HMC5883L buffer is big-endian (be:s16/16>>0)
			struct mag_sample s = {
				.ts = raw.ts,
				.x = (s16)be16toh((u16)raw.x),
				.z = (s16)be16toh((u16)raw.z),
				.y = (s16)be16toh((u16)raw.y),
			};

			++ctx->stats.samples;
			if (!ring_push(ctx->logger_ring, s))
				++ctx->stats.dropped_logger;
			if (!ring_push(ctx->filter_ring, s))
				++ctx->stats.dropped_filter;
		}
		if ((size_t)n < sizeof(buf)) // drained
			return APP_OK;
	}
}

static enum app_result drain_bmp(struct bmp_ctx *ctx)
{
	// The BMP180 buffer is native-endian and already laid out as
	// baro_sample: u32 press, s32 temp, s64 ts at offset 8
	struct baro_sample buf[32];
	while (true) {
		ssize_t n = read(ctx->fd, buf, sizeof(buf));
		if (n < 0) {
			if (errno == EAGAIN)
				return APP_SENSOR_FD_BUSY;
			if (errno == EINTR)
				continue;
			perror("read bmp");
			return APP_ERR_GENERIC;
		}
		if (n == 0)
			return APP_OK;

		size_t const cnt = n / sizeof(buf[0]);

		for (size_t i = 0; i < cnt; ++i) {
			++ctx->stats.samples;
			if (!ring_push(ctx->logger_ring, buf[i]))
				++ctx->stats.dropped_logger;
			if (!ring_push(ctx->filter_ring, buf[i]))
				++ctx->stats.dropped_filter;
		}
		if ((size_t)n < sizeof(buf)) // drained
			return APP_OK;
	}
}

static enum app_result drain_pps(struct gnss_ctx *ctx)
{
	struct gpio_v2_line_event ev[4];
	while (true) {
		ssize_t n = read(ctx->pps_fd, ev, sizeof(ev));
		if (n < 0) {
			if (errno == EAGAIN)
				return APP_SENSOR_FD_BUSY;
			if (errno == EINTR)
				continue;
			perror("read pps");
			return APP_ERR_GENERIC;
		}

		size_t const cnt = n / sizeof(ev[0]);
		for (size_t i = 0; i < cnt; ++i) {
			if (ctx->pps_seqno &&
			    ev[i].line_seqno != ctx->pps_seqno + 1)
				ctx->gnss_stats.pps_missed +=
					ev[i].line_seqno - ctx->pps_seqno - 1;
			ctx->pps_seqno = ev[i].line_seqno;
			ctx->pps_ts = (s64)ev[i].timestamp_ns;
		}
		if ((size_t)n < sizeof(ev)) // drained
			return APP_OK;
	}
}

static void button_send(struct button_ctx *ctx, enum button_action action)
{
	struct button_event const ev = {
		.ts = ctx->down_ts,
		.mark_id = action == BUTTON_MARK ? ++ctx->marks : 0,
		.action = action,
	};
	if (!ring_push(ctx->logger_ring, ev))
		fprintf(stderr, "button: logger not keeping up, press lost\n");
}

static enum app_result drain_button(struct button_ctx *ctx)
{
	struct input_event ev[8];
	while (true) {
		ssize_t n = read(ctx->fd, ev, sizeof(ev));
		if (n < 0) {
			if (errno == EAGAIN)
				return APP_SENSOR_FD_BUSY;
			if (errno == EINTR)
				continue;
			perror("read button");
			return APP_ERR_GENERIC;
		}

		size_t const cnt = n / sizeof(ev[0]);
		for (size_t i = 0; i < cnt; ++i) {
			if (ev[i].type != EV_KEY || ev[i].code != KEY_PROG1)
				continue;
			if (ev[i].value == 1) {
				ctx->down = true;
				ctx->held = false;
				ctx->down_ts =
					(s64)ev[i].input_event_sec * NS_PER_S +
					(s64)ev[i].input_event_usec * 1000;
			} else if (ev[i].value == 0 && ctx->down) {
				if (!ctx->held)
					button_send(ctx, BUTTON_MARK);
				ctx->down = false;
			}
		}
		if ((size_t)n < sizeof(ev)) // drained
			return APP_OK;
	}
}

static void button_tick(struct button_ctx *ctx, u64 now)
{
	if (ctx->down && !ctx->held &&
	    (s64)now - ctx->down_ts >= (s64)BUTTON_HOLD_NS) {
		ctx->held = true;
		button_send(ctx, BUTTON_NEW_FILE);
	}
}

void gnss_context_init(struct gnss_ctx *ctx)
{
	ctx->stats = (struct sensor_stats){};
	ctx->gnss_stats = (struct gnss_stats){};
	ctx->framer = (struct nmea_framer){};
	ctx->epoch = (struct gnss_epoch){};
	ctx->fd = -1;
	ctx->pps_fd = -1;
	ctx->pps_ts = 0;
	ctx->pps_seqno = 0;
}

// Each ring is its own type, so a macro instead of a function
#define BIND(ctx, log, flt)                 \
	do {                                \
		ring_init(&(log));          \
		ring_init(&(flt));          \
		(ctx).logger_ring = &(log); \
		(ctx).filter_ring = &(flt); \
		(ctx).fd = -1;              \
	} while (0)

void poller_bind(struct poller *p, struct rings *r)
{
	BIND(p->adxl, r->adxl_log, r->adxl_flt);
	BIND(p->mpu, r->mpu_log, r->mpu_flt);
	BIND(p->hmc, r->hmc_log, r->hmc_flt);
	BIND(p->bmp, r->bmp_log, r->bmp_flt);
	BIND(p->gnss, r->gnss_log, r->gnss_flt);
	p->gnss.pps_fd = -1;

	ring_init(&r->button_log);
	p->button =
		(struct button_ctx){ .logger_ring = &r->button_log, .fd = -1 };
	p->leds = nullptr;
}

#undef BIND

// Tag stored in epoll_data, telling the loop which context an event is for
enum poll_src : u32 {
	SRC_ADXL,
	SRC_MPU,
	SRC_HMC,
	SRC_BMP,
	SRC_GNSS,
	SRC_PPS,
	SRC_BUTTON,
	SRC_STOP,
	SRC_SENSORS = SRC_STOP, // the sources before this have their own fd
};

static char const *const src_names[] = {
	[SRC_ADXL] = "adxl",	 [SRC_MPU] = "mpu",   [SRC_HMC] = "hmc",
	[SRC_BMP] = "bmp",	 [SRC_GNSS] = "gnss", [SRC_PPS] = "pps",
	[SRC_BUTTON] = "button",
};

static int src_fd(struct poller const *p, enum poll_src src)
{
	switch (src) {
	case SRC_ADXL:
		return p->adxl.fd;
	case SRC_MPU:
		return p->mpu.fd;
	case SRC_HMC:
		return p->hmc.fd;
	case SRC_BMP:
		return p->bmp.fd;
	case SRC_GNSS:
		return p->gnss.fd;
	case SRC_PPS:
		return p->gnss.pps_fd;
	case SRC_BUTTON:
		return p->button.fd;
	case SRC_STOP:
		break;
	}
	return -1;
}

static enum app_result drain(struct poller *p, enum poll_src src)
{
	switch (src) {
	case SRC_ADXL:
		return drain_adxl(&p->adxl);
	case SRC_MPU:
		return drain_mpu(&p->mpu);
	case SRC_HMC:
		return drain_hmc(&p->hmc);
	case SRC_BMP:
		return drain_bmp(&p->bmp);
	case SRC_GNSS:
		return drain_gnss(&p->gnss);
	case SRC_PPS:
		return drain_pps(&p->gnss);
	case SRC_BUTTON:
		return drain_button(&p->button);
	case SRC_STOP:
		break;
	}
	return APP_ERR_GENERIC;
}

static int watch(int ep, int fd, enum poll_src src)
{
	if (fd < 0)
		return 0; // not present, nothing to watch
	struct epoll_event ev = { .events = EPOLLIN, .data.u32 = src };
	return epoll_ctl(ep, EPOLL_CTL_ADD, fd, &ev);
}

// Samples the logger never got: its rings overflowed
static u64 dropped_logger(struct poller const *p)
{
	return p->adxl.stats.dropped_logger + p->mpu.stats.dropped_logger +
	       p->hmc.stats.dropped_logger + p->bmp.stats.dropped_logger +
	       p->gnss.stats.dropped_logger;
}

static void print_sensor(char const *name, struct sensor_stats const *st,
			 u64 *last_samples, double dt_s)
{
	fprintf(stderr,
		"  %-4s %7.1f Hz  total %" PRIu64 "  dropped log %" PRIu64
		" flt %" PRIu64 "\n",
		name, (double)(st->samples - *last_samples) / dt_s, st->samples,
		st->dropped_logger, st->dropped_filter);
	*last_samples = st->samples;
}

// Once a second: per-sensor rate since the last report and drop counters.
// Without consumers the rings fill within seconds and drops start counting,
// which is expected.
static void print_stats(struct poller const *p, double dt_s)
{
	static u64 last[SRC_SENSORS];
	fprintf(stderr, "poller:\n");
	print_sensor("adxl", &p->adxl.stats, &last[SRC_ADXL], dt_s);
	print_sensor("mpu", &p->mpu.stats, &last[SRC_MPU], dt_s);
	print_sensor("hmc", &p->hmc.stats, &last[SRC_HMC], dt_s);
	print_sensor("bmp", &p->bmp.stats, &last[SRC_BMP], dt_s);

	print_sensor("gnss", &p->gnss.stats, &last[SRC_GNSS], dt_s);

	struct gnss_stats const *g = &p->gnss.gnss_stats;
	fprintf(stderr,
		"       discarded %" PRIu64 "  bad crc %" PRIu64
		"  bad format %" PRIu64 "  orphaned %" PRIu64
		"  no-pps ts %" PRIu64 "\n"
		"       pps #%" PRIu32 " at %" PRId64 " ns, missed %" PRIu64
		"\n",
		g->discarded, g->bad_checksum, g->bad_format, g->orphaned,
		g->ts_fallback, p->gnss.pps_seqno, p->gnss.pps_ts,
		g->pps_missed);
}

int poller_run(struct poller *p, int stop_fd)
{
	int ep = epoll_create1(EPOLL_CLOEXEC);
	if (ep < 0) {
		perror("poller: epoll_create1");
		return -1;
	}
	for (enum poll_src s = 0; s < SRC_SENSORS; ++s) {
		if (watch(ep, src_fd(p, s), s) < 0) {
			fprintf(stderr, "poller: watch %s: %m\n", src_names[s]);
			goto fail;
		}
	}
	if (watch(ep, stop_fd, SRC_STOP) < 0) {
		perror("poller: watch stop fd");
		goto fail;
	}

	constexpr u64 REPORT_NS = 1'000'000'000ull;
	u64 last_report = now_ns();
	struct epoll_event evs[8];
	bool running = true;
	u32 dead = 0; // bit per source dropped after a failure

	while (running) {
		// The timeout keeps the report going even if every sensor
		// stalls, and is short while the button is held so a long
		// press is noticed on time
		int const timeout = p->button.down ? 20 : 1000;
		int n = epoll_wait(ep, evs, sizeof evs / sizeof *evs, timeout);
		if (n < 0) {
			if (errno == EINTR)
				continue;
			perror("poller: epoll_wait");
			goto fail;
		}

		for (int i = 0; i < n; ++i) {
			enum poll_src const src = evs[i].data.u32;
			if (src == SRC_STOP) {
				running = false;
				continue;
			}
			// APP_SENSOR_FD_BUSY (EAGAIN) is the normal end of a drain
			enum app_result const r = drain(p, src);
			if (r == APP_ERR_GENERIC ||
			    (evs[i].events & (EPOLLERR | EPOLLHUP))) {
				// One failing sensor shouldn't stop the others
				fprintf(stderr,
					"poller: %s failed, dropping it\n",
					src_names[src]);
				epoll_ctl(ep, EPOLL_CTL_DEL, src_fd(p, src),
					  nullptr);
				dead |= 1u << src;
				if (src != SRC_BUTTON)
					leds_error(p->leds);
			}
		}

		u64 const now = now_ns();
		button_tick(&p->button, now);
		if (now - last_report >= REPORT_NS) {
			if (dropped_logger(p))
				leds_error(p->leds);
			print_stats(p, (double)(now - last_report) / 1e9);
			last_report = now;
		}
	}

	for (enum poll_src s = 0; s < SRC_SENSORS; ++s)
		if (src_fd(p, s) >= 0 && !(dead & (1u << s)))
			drain(p, s);

	close(ep);
	return 0;

fail:
	close(ep);
	return -1;
}
