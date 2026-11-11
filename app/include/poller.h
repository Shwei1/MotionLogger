#pragma once
#include "common.h"
#include "ring_buffer.h"

#include "accel_sample.h"
#include "baro_sample.h"
#include "imu_sample.h"
#include "mag_sample.h"

typedef struct {
    u64 dropped_logger;
    u64 dropped_filter;
} SensorStats;

typedef RING(AccelSample, 1024) adxl_ring_logger;
typedef RING(AccelSample, 1024) adxl_ring_filter;

typedef struct {
    adxl_ring_logger *logger_ring;
    adxl_ring_filter *filter_ring;

    SensorStats stats;

    double odr_hz;
    int    fd;
} AdxlContext;

typedef RING(ImuSample, 1024) mpu_ring_logger;
typedef RING(ImuSample, 1024) mpu_ring_filter;

typedef struct {
    mpu_ring_logger *logger_ring;
    mpu_ring_filter *filter_ring;

    SensorStats stats;

    double odr_hz;
    int    fd;
} MpuContext;

typedef RING(MagSample, 1024) hmc_ring_logger;
typedef RING(MagSample, 1024) hmc_ring_filter;

typedef struct {
    hmc_ring_logger *logger_ring;
    hmc_ring_filter *filter_ring;

    SensorStats stats;

    double odr_hz;
    int    fd;
} HmcContext;

typedef RING(BaroSample, 512) bmp_ring_logger;
typedef RING(BaroSample, 512) bmp_ring_filter;

typedef struct {
    bmp_ring_logger *logger_ring;
    bmp_ring_filter *filter_ring;

    SensorStats stats;

    double odr_hz;
    int    fd;
} BmpContext;
