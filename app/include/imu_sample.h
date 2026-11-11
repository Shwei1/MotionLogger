#pragma once
#include "common.h"
#include <stddef.h>

typedef struct {
    s16 ax, ay, az, temp, gx, gy, gz;
    alignas(8) s64 ts;
} ImuDataRaw;
static_assert(offsetof(ImuDataRaw, ts) == 16);

typedef struct {
    s64 ts;
    s16 a[3];
    s16 g[3];
    s16 temp;
} ImuSample;
