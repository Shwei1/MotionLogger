#include "attitude.h"
#include "button.h"
#include "init.h"
#include "init/adxl345.h"
#include "init/bmp180.h"
#include "init/hmc5883l.h"
#include "init/mpu6050.h"
#include "leds.h"
#include "logger.h"
#include "poller.h"
#include "rings.h"
#include "timeutils.h"
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>
#include <linux/input.h>
#include <sys/signalfd.h>

constexpr char GNSS_UART[] = "/dev/ttyAMA0";

constexpr char LOG_DIR[] = "/var/lib/motion-logger";

constexpr int MPU_ODR_HZ = 200;
constexpr int ADXL_ODR_HZ = 200;
constexpr int HMC_ODR_HZ = 75; // chip conversion rate
constexpr int HMC_READ_HZ = 50; // trigger, kept below HMC_ODR_HZ
constexpr int BMP_READ_HZ = 20; // one reading takes about 30 ms

constexpr u64 LAMP_TEST_NS = 1'000'000'000; // all LEDs on at start

static struct rings rings;
static struct poller poller;

static struct iio_dev mpu_dev, adxl_dev, hmc_dev, bmp_dev;
static struct mpu6050_scale mpu_scale;
static struct adxl345_scale adxl_scale;
static struct hmc5883l_scale hmc_scale;
static struct bmp180_scale bmp_scale;

static struct logger logger;
static struct attitude attitude;
static struct leds leds;

static void usage(char const *prog)
{
	fprintf(stderr,
		"usage: %s [-d LOG_DIR] [-a] [-m] [UART]\n"
		"  -d LOG_DIR  where log files go (default %s)\n"
		"  -a          print the orientation to stdout as CSV, 10 Hz\n"
		"  -m          use the magnetometer for heading (9-DOF)\n"
		"  UART        GNSS serial port (default %s)\n",
		prog, LOG_DIR, GNSS_UART);
}

int main(int argc, char **argv)
{
	char const *log_dir = LOG_DIR;
	int opt;
	while ((opt = getopt(argc, argv, "d:amh")) != -1) {
		switch (opt) {
		case 'd':
			log_dir = optarg;
			break;
		case 'a':
			attitude.print = true;
			break;
		case 'm':
			attitude.use_mag = true;
			break;
		default:
			usage(argv[0]);
			return opt == 'h' ? 0 : 2;
		}
	}
	if (argc - optind > 1) {
		usage(argv[0]);
		return 2;
	}
	char const *uart = optind < argc ? argv[optind] : GNSS_UART;

	// Lamp test, overlapping sensor setup instead of delaying it
	leds_open(&leds);
	leds_set_all(&leds, true);
	u64 const lamp_off = now_ns() + LAMP_TEST_NS;

	sigset_t stop_set;
	sigemptyset(&stop_set);
	sigaddset(&stop_set, SIGINT);
	sigaddset(&stop_set, SIGTERM);
	if (pthread_sigmask(SIG_BLOCK, &stop_set, nullptr) != 0) {
		fprintf(stderr, "pthread_sigmask failed\n");
		return 1;
	}
	int stop_fd = signalfd(-1, &stop_set, SFD_CLOEXEC);
	if (stop_fd < 0) {
		perror("signalfd");
		return 1;
	}

	poller_bind(&poller, &rings);
	gnss_context_init(&poller.gnss);

	if (uart_init(uart, &poller.gnss) < 0) {
		fprintf(stderr, "gnss: disabled\n");
		leds_error(&leds);
	}
	poller.gnss.pps_fd = pps_open();
	poller.button.fd = button_open(KEY_PROG1); // S_BTN1
	poller.leds = &leds;
	if (mpu6050_init(&poller.mpu, &mpu_dev, &mpu_scale, MPU_ODR_HZ) < 0) {
		fprintf(stderr, "mpu6050: disabled\n");
		leds_error(&leds);
	}
	if (adxl345_init(&poller.adxl, &adxl_dev, &adxl_scale, ADXL_ODR_HZ) < 0) {
		fprintf(stderr, "adxl345: disabled\n");
		leds_error(&leds);
	}
	if (hmc5883l_init(&poller.hmc, &hmc_dev, &hmc_scale, HMC_ODR_HZ,
			  HMC_READ_HZ) < 0) {
		fprintf(stderr, "hmc5883l: disabled\n");
		leds_error(&leds);
	}
	if (bmp180_init(&poller.bmp, &bmp_dev, &bmp_scale, BMP_READ_HZ) < 0) {
		fprintf(stderr, "bmp180: disabled\n");
		leds_error(&leds);
	}

	// fprintf(stderr,
	// 	"rates: mpu %.1f Hz, adxl %.1f Hz, hmc %.1f Hz, bmp %.1f Hz\n"
	// 	"scales: accel %g (mpu) %g (adxl) m/s^2, gyro %g rad/s, "
	// 	"magn %g G, press %g kPa, temp %g m°C (bmp) per LSB\n",
	// 	poller.mpu.odr_hz, poller.adxl.odr_hz, poller.hmc.odr_hz,
	// 	poller.bmp.odr_hz, mpu_scale.accel, adxl_scale.accel,
	// 	mpu_scale.gyro, hmc_scale.magn, bmp_scale.press,
	// 	bmp_scale.temp);

	struct timespec const until = {
		.tv_sec = (time_t)(lamp_off / 1'000'000'000),
		.tv_nsec = (long)(lamp_off % 1'000'000'000),
	};
	while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &until,
			       nullptr) == EINTR)
		;
	leds_set_all(&leds, false);

	logger.rings = &rings;
	logger.leds = &leds;
	logger.dir = log_dir;
	logger.meta = (struct log_meta){
		.mpu_odr_hz = poller.mpu.odr_hz,
		.adxl_odr_hz = poller.adxl.odr_hz,
		.hmc_odr_hz = poller.hmc.odr_hz,
		.bmp_odr_hz = poller.bmp.odr_hz,
		.mpu_accel_scale = mpu_scale.accel,
		.mpu_gyro_scale = mpu_scale.gyro,
		.mpu_temp_scale = mpu_scale.temp,
		.mpu_temp_offset = mpu_scale.temp_offset,
		.adxl_accel_scale = adxl_scale.accel,
		.hmc_magn_scale = hmc_scale.magn,
		.bmp_press_scale = bmp_scale.press,
		.bmp_temp_scale = bmp_scale.temp,
	};

	bool const logging = logger_start(&logger) == 0;

	// The filter needs the MPU; without it mpu_flt stays empty
	bool fusing = false;
	if (poller.mpu.fd >= 0) {
		attitude.rings = &rings;
		attitude.gyro_scale = (float)mpu_scale.gyro;
		attitude.accel_scale = (float)mpu_scale.accel;
		attitude.odr_hz = poller.mpu.odr_hz;
		if (attitude.use_mag && poller.hmc.fd < 0) {
			fprintf(stderr, "attitude: no hmc, falling back to 6-DOF\n");
			attitude.use_mag = false;
		}
		fusing = attitude_start(&attitude) == 0;
	} else {
		fprintf(stderr, "attitude: disabled (no mpu)\n");
	}

	int ret = poller_run(&poller, stop_fd) < 0 ? 1 : 0;

	if (fusing)
		attitude_stop(&attitude);
	if (!logging || logger_stop(&logger) < 0)
		ret = 1;

	if (poller.mpu.fd >= 0)
		iio_stop(&mpu_dev, poller.mpu.fd);
	if (poller.adxl.fd >= 0)
		iio_stop(&adxl_dev, poller.adxl.fd);
	if (poller.hmc.fd >= 0)
		iio_stop(&hmc_dev, poller.hmc.fd);
	if (poller.bmp.fd >= 0)
		iio_stop(&bmp_dev, poller.bmp.fd);
	if (poller.gnss.fd >= 0)
		close(poller.gnss.fd);
	if (poller.gnss.pps_fd >= 0)
		close(poller.gnss.pps_fd);
	if (poller.button.fd >= 0)
		close(poller.button.fd);
	close(stop_fd);
	leds_close(&leds);

	fprintf(stderr, "stopped\n");
	return ret;
}
