#include "logger.h"
#include "timeutils.h"
#include <dirent.h>
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>

#define LOG_EXT ".bin"

constexpr usize LOG_BUF_SIZE = 64 * 1024;
constexpr u64 LOG_FLUSH_NS = 1'000'000'000ull;
constexpr u64 LOG_SYNC_NS = 5'000'000'000ull;
constexpr u64 LOG_FILE_MAX = 32ull << 20;
constexpr long LOG_PERIOD_NS = 20'000'000;
constexpr u64 LOG_BLINK_NS = 50'000'000;
constexpr u64 NEW_FILE_BLINK_NS = 150'000'000;
constexpr u32 NEW_FILE_BLINKS = 3;

struct log_file {
	FILE *f;
	u64 bytes;
	unsigned seq;
	char path[PATH_MAX];
};

// mkdir -p
static int make_dirs(char const *dir)
{
	char path[PATH_MAX];
	int len = snprintf(path, sizeof path, "%s", dir);
	if (len < 0 || (usize)len >= sizeof path) {
		errno = ENAMETOOLONG;
		return -1;
	}
	for (char *p = path + 1; *p; ++p) {
		if (*p != '/')
			continue;
		*p = '\0';
		if (mkdir(path, 0755) < 0 && errno != EEXIST)
			return -1;
		*p = '/';
	}
	if (mkdir(path, 0755) < 0 && errno != EEXIST)
		return -1;
	return 0;
}

static unsigned next_seq(char const *dir)
{
	DIR *d = opendir(dir);
	if (!d)
		return 1;
	unsigned max = 0;
	struct dirent *e;
	while ((e = readdir(d))) {
		unsigned seq;
		int end = 0;
		if (sscanf(e->d_name, "log-%u" LOG_EXT "%n", &seq, &end) == 1 &&
		    e->d_name[end] == '\0' && seq > max)
			max = seq;
	}
	closedir(d);
	return max + 1;
}

static void fail(struct logger *lg, struct log_file const *lf, char const *what)
{
	lg->error = errno ? errno : EIO;
	leds_error(lg->leds);
	fprintf(stderr, "logger: %s %s: %s\n", what, lf->path,
		strerror(lg->error));
}

static int write_frame(struct logger *lg, struct log_file *lf,
		       enum log_type type, void const *payload, usize len)
{
	struct log_frame const fr = {
		.sync = { LOG_SYNC0, LOG_SYNC1 },
		.type = type,
		.len = (u8)len,
	};
	if (fwrite(&fr, sizeof fr, 1, lf->f) != 1 ||
	    fwrite(payload, len, 1, lf->f) != 1) {
		fail(lg, lf, "write");
		return -1;
	}
	lf->bytes += sizeof fr + len;
	return 0;
}

static int open_file(struct logger *lg, struct log_file *lf)
{
	int len = snprintf(lf->path, sizeof lf->path, "%s/log-%05u" LOG_EXT,
			   lg->dir, lf->seq);
	if (len < 0 || (usize)len >= sizeof lf->path) {
		errno = ENAMETOOLONG;
		fail(lg, lf, "name");
		return -1;
	}
	lf->f = fopen(lf->path, "wbx");
	if (!lf->f) {
		fail(lg, lf, "open");
		return -1;
	}
	setvbuf(lf->f, nullptr, _IOFBF, LOG_BUF_SIZE);

	struct log_meta m = lg->meta;
	struct timespec rt;
	clock_gettime(CLOCK_REALTIME, &rt);
	m.start_mono_ns = (s64)now_ns();
	m.start_real_ns = (s64)rt.tv_sec * 1'000'000'000 + rt.tv_nsec;

	lf->bytes = 0;
	if (write_frame(lg, lf, LOG_META, &m, sizeof m) < 0) {
		fclose(lf->f);
		lf->f = nullptr;
		return -1;
	}
	fprintf(stderr, "logger: writing %s\n", lf->path);
	return 0;
}

static int flush_file(struct logger *lg, struct log_file *lf, bool sync)
{
	if (fflush(lf->f) != 0) {
		fail(lg, lf, "write");
		return -1;
	}
	if (sync && fdatasync(fileno(lf->f)) < 0) {
		fail(lg, lf, "sync");
		return -1;
	}
	return 0;
}

static int close_file(struct logger *lg, struct log_file *lf)
{
	if (!lf->f)
		return 0;
	int ret = flush_file(lg, lf, true);
	if (fclose(lf->f) != 0 && ret == 0) {
		fail(lg, lf, "close");
		ret = -1;
	}
	lf->f = nullptr;
	return ret;
}

#define DRAIN_RING(lg, lf, ring, frame_type)                            \
	({                                                              \
		typeof(*(ring)->type) s__;                              \
		long n__ = 0;                                           \
		while (ring_pop((ring), &s__)) {                        \
			if (write_frame((lg), (lf), (frame_type), &s__, \
					sizeof s__) < 0) {              \
				n__ = -1;                               \
				break;                                  \
			}                                               \
			++n__;                                          \
		}                                                       \
		n__;                                                    \
	})

// Returns the number of samples written, or -1 on a write error
static long drain_all(struct logger *lg, struct log_file *lf)
{
	struct rings *r = lg->rings;
	long n, total = 0;
	if ((n = DRAIN_RING(lg, lf, &r->mpu_log, LOG_IMU)) < 0)
		return -1;
	total += n;
	if ((n = DRAIN_RING(lg, lf, &r->adxl_log, LOG_ACCEL)) < 0)
		return -1;
	total += n;
	if ((n = DRAIN_RING(lg, lf, &r->hmc_log, LOG_MAG)) < 0)
		return -1;
	total += n;
	if ((n = DRAIN_RING(lg, lf, &r->bmp_log, LOG_BARO)) < 0)
		return -1;
	total += n;
	if ((n = DRAIN_RING(lg, lf, &r->gnss_log, LOG_GNSS)) < 0)
		return -1;
	return total + n;
}

// Writes marks and reports whether a new file was asked for. Returns the
// number of marks written, or -1 on a write error.
static long drain_button(struct logger *lg, struct log_file *lf, bool *new_file)
{
	struct button_event ev;
	long n = 0;
	while (ring_pop(&lg->rings->button_log, &ev)) {
		if (ev.action == BUTTON_NEW_FILE) {
			*new_file = true;
			continue;
		}
		struct mark_sample const m = { .ts = ev.ts, .id = ev.mark_id };
		if (write_frame(lg, lf, LOG_MARK, &m, sizeof m) < 0)
			return -1;
		fprintf(stderr, "logger: mark %u\n", m.id);
		++n;
	}
	return n;
}

static void sleep_ns(long ns)
{
	struct timespec ts = { .tv_sec = 0, .tv_nsec = ns };
	while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
		;
}

static void *logger_main(void *arg)
{
	struct logger *lg = arg;
	struct log_file lf = { .seq = next_seq(lg->dir) };

	if (open_file(lg, &lf) < 0)
		return nullptr;

	u64 last_flush = now_ns();
	u64 last_sync = last_flush;
	struct blink activity = { .led = LED_ACTIVITY,
				  .half_ns = LOG_BLINK_NS };
	struct blink new_file_led = { .led = LED_NEW_FILE,
				      .half_ns = NEW_FILE_BLINK_NS };
	long unflushed = 0; // samples written since the last flush
	while (true) {
		bool const stopping =
			atomic_load_explicit(&lg->stop, memory_order_acquire);

		bool new_file = false;
		long const marks = drain_button(lg, &lf, &new_file);
		long const n = drain_all(lg, &lf);
		if (marks < 0 || n < 0)
			break;
		unflushed += marks + n;

		u64 const now = now_ns();
		bool flushed = true;
		if (new_file || lf.bytes >= LOG_FILE_MAX) {
			if (close_file(lg, &lf) < 0)
				break;
			++lf.seq;
			if (open_file(lg, &lf) < 0)
				break;
			last_flush = last_sync = now;
			if (new_file)
				blink_start(&new_file_led, lg->leds,
					    NEW_FILE_BLINKS, now);
		} else if (now - last_sync >= LOG_SYNC_NS) {
			if (flush_file(lg, &lf, true) < 0)
				break;
			last_flush = last_sync = now;
		} else if (now - last_flush >= LOG_FLUSH_NS) {
			if (flush_file(lg, &lf, false) < 0)
				break;
			last_flush = now;
		} else {
			flushed = false;
		}

		// One blink per flush that carried samples to the kernel
		if (flushed && unflushed > 0) {
			blink_start(&activity, lg->leds, 1, now);
			unflushed = 0;
		}
		blink_tick(&activity, lg->leds, now);
		blink_tick(&new_file_led, lg->leds, now);

		if (stopping)
			break;
		sleep_ns(LOG_PERIOD_NS);
	}

	close_file(lg, &lf);
	led_set(lg->leds, LED_ACTIVITY, false);
	led_set(lg->leds, LED_NEW_FILE, false);
	return nullptr;
}

int logger_start(struct logger *lg)
{
	lg->error = 0;
	atomic_init(&lg->stop, false);

	if (make_dirs(lg->dir) < 0) {
		lg->error = errno;
		leds_error(lg->leds);
		fprintf(stderr, "logger: mkdir %s: %s\n", lg->dir,
			strerror(errno));
		return -1;
	}

	int err = pthread_create(&lg->thread, nullptr, logger_main, lg);
	if (err) {
		lg->error = err;
		leds_error(lg->leds);
		fprintf(stderr, "logger: pthread_create: %s\n", strerror(err));
		return -1;
	}
	return 0;
}

int logger_stop(struct logger *lg)
{
	atomic_store_explicit(&lg->stop, true, memory_order_release);
	pthread_join(lg->thread, nullptr);
	return lg->error ? -1 : 0;
}
