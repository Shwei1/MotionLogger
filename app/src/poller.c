#include "poller.h"
#include "app_error.h"
#include "common.h"
#include "ring_buffer.h"
#include <endian.h>
#include <errno.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

static AppResult drain_adxl(AdxlContext *ctx) {
    AccelDataRaw buf[32];
    while (true) {
        ssize_t n = read(ctx->fd, buf, sizeof(buf));
        if (n < 0) {
            if (errno == EAGAIN) {
                return APP_SENSOR_FD_BUSY;
            }
            if (errno == EINTR) {
                continue;
            }
            perror("read adxl");
            return APP_ERR_GENERIC;
        }
        if (n == 0) {
            return APP_OK;
        }

        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        size_t const cnt = n / sizeof(buf[0]);

        s64 t_last = now.tv_sec * 1'000'000'000ll + now.tv_nsec;
        s64 dt     = (s64)(1e9 / ctx->odr_hz);

        for (size_t i = 0; i < cnt; ++i) {
            AccelSample s = {
                .ts = t_last - (s64)(cnt - 1 - i) * dt,
                .x  = (s16)le16toh((u16)buf[i].x),
                .y  = (s16)le16toh((u16)buf[i].y),
                .z  = (s16)le16toh((u16)buf[i].z),
            };
            if (!ring_push(ctx->logger_ring, s)) {
                ++ctx->stats.dropped_logger;
            }
            if (!ring_push(ctx->filter_ring, s)) {
                ++ctx->stats.dropped_filter;
            }
        }
        if ((size_t)n < sizeof(buf)) { // drained
            return APP_OK;
        }
    }
}

static AppResult drain_mpu(MpuContext *ctx) {
    ImuDataRaw buf[32];
    while (true) {
        ssize_t n = read(ctx->fd, buf, sizeof(buf));
        if (n < 0) {
            if (errno == EAGAIN) {
                return APP_SENSOR_FD_BUSY;
            }
            if (errno == EINTR) {
                continue;
            }
            perror("read mpu");
            return APP_ERR_GENERIC;
        }
        if (n == 0) {
            return APP_OK;
        }

        size_t const cnt = n / sizeof(buf[0]);

        for (size_t i = 0; i < cnt; ++i) {
            auto raw = buf[i];

            ImuSample s = {
                .ts   = raw.ts,
                .a    = {(s16)be16toh(raw.ax), (s16)be16toh(raw.ay),
                         (s16)be16toh(raw.az)},
                .g    = {(s16)be16toh(raw.gx), (s16)be16toh(raw.gy),
                         (s16)be16toh(raw.gz)},
                .temp = (s16)be16toh(raw.temp)
            };

            if (!ring_push(ctx->logger_ring, s)) {
                ++ctx->stats.dropped_logger;
            }
            if (!ring_push(ctx->filter_ring, s)) {
                ++ctx->stats.dropped_filter;
            }
        }
        if ((size_t)n < sizeof(buf)) { // drained
            return APP_OK;
        }
    }
}

static AppResult drain_hmc(HmcContext *ctx) {
    MagDataRaw buf[32];
    while (true) {
        ssize_t n = read(ctx->fd, buf, sizeof(buf));
        if (n < 0) {
            if (errno == EAGAIN) {
                return APP_SENSOR_FD_BUSY;
            }
            if (errno == EINTR) {
                continue;
            }
            perror("read hmc");
            return APP_ERR_GENERIC;
        }
        if (n == 0) {
            return APP_OK;
        }

        size_t const cnt = n / sizeof(buf[0]);

        for (size_t i = 0; i < cnt; ++i) {
            auto raw = buf[i];

            MagSample s = {
                .ts = raw.ts,
                .x  = raw.x,
                .z  = raw.z,
                .y  = raw.y,
            };

            if (!ring_push(ctx->logger_ring, s)) {
                ++ctx->stats.dropped_logger;
            }
            if (!ring_push(ctx->filter_ring, s)) {
                ++ctx->stats.dropped_filter;
            }
        }
        if ((size_t)n < sizeof(buf)) { // drained
            return APP_OK;
        }
    }
}

void poll_all(void) {
    AdxlContext adxl_ctx;
    ring_init(adxl_ctx.logger_ring);
    ring_init(adxl_ctx.filter_ring);
}
