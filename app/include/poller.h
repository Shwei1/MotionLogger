#pragma once
#include "button.h"
#include "common.h"
#include "gnss_sample.h"
#include "leds.h"
#include "ring_buffer.h"

#include "accel_sample.h"
#include "baro_sample.h"
#include "imu_sample.h"
#include "mag_sample.h"

#include "gnss/nmea_framer.h"

struct sensor_stats {
	u64 samples; // read from the device
	u64 dropped_logger;
	u64 dropped_filter;
};

typedef RING(struct accel_sample, 1024) adxl_ring_logger;
typedef RING(struct accel_sample, 1024) adxl_ring_filter;

struct adxl_ctx {
	adxl_ring_logger *logger_ring;
	adxl_ring_filter *filter_ring;

	struct sensor_stats stats;

	double odr_hz;
	int fd;
};

typedef RING(struct imu_sample, 1024) mpu_ring_logger;
typedef RING(struct imu_sample, 1024) mpu_ring_filter;

struct mpu_ctx {
	mpu_ring_logger *logger_ring;
	mpu_ring_filter *filter_ring;

	struct sensor_stats stats;

	double odr_hz;
	int fd;
};

typedef RING(struct mag_sample, 1024) hmc_ring_logger;
typedef RING(struct mag_sample, 1024) hmc_ring_filter;

struct hmc_ctx {
	hmc_ring_logger *logger_ring;
	hmc_ring_filter *filter_ring;

	struct sensor_stats stats;

	double odr_hz;
	int fd;
};

typedef RING(struct baro_sample, 512) bmp_ring_logger;
typedef RING(struct baro_sample, 512) bmp_ring_filter;

struct bmp_ctx {
	bmp_ring_logger *logger_ring;
	bmp_ring_filter *filter_ring;

	struct sensor_stats stats;

	double odr_hz;
	int fd;
};

typedef RING(struct gnss_sample, 64) neo6m_ring_logger;
typedef RING(struct gnss_sample, 64) neo6m_ring_filter;

struct gnss_stats {
	u64 discarded; // partial lines dropped by the framer
	u64 bad_checksum;
	u64 bad_format;
	u64 orphaned; // RMC/GGA halves without a partner
	u64 pps_missed; // edges skipped between fetches
	u64 ts_fallback; // samples stamped without PPS
};

// Used to check valid member of epoch
enum gnss_valid : u8 {
	GNSS_VALID_RMC = 1 << 0u,
	GNSS_VALID_GGA = 1 << 1u,
};

struct gnss_epoch {
	struct nmea_rmc rmc;
	struct nmea_gga gga;
	u64 rx_ts; // when the first line arrived
	u8 valid;
};

struct gnss_ctx {
	neo6m_ring_logger *logger_ring;
	neo6m_ring_filter *filter_ring;
	struct sensor_stats stats;

	struct gnss_stats gnss_stats;
	struct nmea_framer framer;

	struct gnss_epoch epoch; // keeps track in between messages

	int fd;
	int pps_fd; // -1 without PPS
	s64 pps_ts; // CLOCK_MONOTONIC ns of the last PPS edge, 0 before the first
	u32 pps_seqno; // kernel's edge counter for the PPS line
};

// Resets the parser state, stats and PPS tracking and marks both fds as not
// open. Leaves the ring pointers alone, so it can follow poller_bind().
void gnss_context_init(struct gnss_ctx *ctx);

typedef RING(struct button_event, 16) button_ring_logger;

struct button_ctx {
	button_ring_logger *logger_ring;
	int fd; // -1 without the button
	bool down;
	bool held; // BUTTON_NEW_FILE already sent for this press
	s64 down_ts;
	u32 marks; // sent so far
};

struct rings; // rings.h includes this header

// Every sensor context the poller thread owns
struct poller {
	struct adxl_ctx adxl;
	struct mpu_ctx mpu;
	struct hmc_ctx hmc;
	struct bmp_ctx bmp;
	struct gnss_ctx gnss;
	struct button_ctx button;
	struct leds *leds; // optional: LED_ERROR on failures and lost samples
};

// Initialises every ring in r, points each context at its pair and marks
// every fd as not open (-1).
void poller_bind(struct poller *p, struct rings *r);

// Drains the sensors into their rings until stop_fd becomes readable (a
// signalfd or eventfd). Contexts with fd < 0 are skipped, and a source whose
// read fails is dropped while the rest keep running. Prints per-sensor stats
// once a second. Returns 0 on a clean stop, -1 if epoll itself fails.
int poller_run(struct poller *p, int stop_fd);
