#pragma once
#include "accel_sample.h"
#include "baro_sample.h"
#include "button.h"
#include "common.h"
#include "gnss_sample.h"
#include "imu_sample.h"
#include "mag_sample.h"
#include <stddef.h>

constexpr u8 LOG_SYNC0 = 0xA5;
constexpr u8 LOG_SYNC1 = 0x5A;

enum log_type : u8 {
	LOG_META = 0, // struct log_meta, first frame of every file
	LOG_ACCEL = 1, // struct accel_sample, ADXL345
	LOG_IMU = 2, // struct imu_sample, MPU6050
	LOG_MAG = 3, // struct mag_sample, HMC5883L
	LOG_BARO = 4, // struct baro_sample, BMP180
	LOG_GNSS = 5, // struct gnss_sample, NEO-6M
	LOG_MARK = 6, // struct mark_sample, button press
};

struct log_frame {
	u8 sync[2]; // LOG_SYNC0, LOG_SYNC1
	u8 type; // enum log_type
	u8 len; // payload bytes that follow
};
static_assert(sizeof(struct log_frame) == 4);

struct log_meta {
	s64 start_mono_ns; // CLOCK_MONOTONIC when the file was opened
	s64 start_real_ns; // CLOCK_REALTIME then (1970-based until set)

	// Sample rates in Hz, as read back from the drivers
	double mpu_odr_hz, adxl_odr_hz, hmc_odr_hz, bmp_odr_hz;

	double mpu_accel_scale; // m/s^2 per LSB
	double mpu_gyro_scale; // rad/s per LSB
	double mpu_temp_scale; // m deg C per LSB, after adding mpu_temp_offset
	double mpu_temp_offset; // LSB
	double adxl_accel_scale; // m/s^2 per LSB
	double hmc_magn_scale; // gauss per LSB
	double bmp_press_scale; // kPa per LSB
	double bmp_temp_scale; // m°C per LSB
};

static_assert(sizeof(struct accel_sample) == 16);
static_assert(offsetof(struct accel_sample, x) == 8);

static_assert(sizeof(struct imu_sample) == 24);
static_assert(offsetof(struct imu_sample, a) == 8);
static_assert(offsetof(struct imu_sample, g) == 14);
static_assert(offsetof(struct imu_sample, temp) == 20);

static_assert(sizeof(struct mag_sample) == 16);
static_assert(offsetof(struct mag_sample, ts) == 8);

static_assert(sizeof(struct baro_sample) == 16);

static_assert(sizeof(struct gnss_sample) == 40);
static_assert(offsetof(struct gnss_sample, lat_e7) == 16);
static_assert(offsetof(struct gnss_sample, course_cdeg) == 32);
static_assert(offsetof(struct gnss_sample, valid) == 38);

static_assert(sizeof(struct mark_sample) == 16);
