#pragma once
#include "common.h"

typedef struct {
    s16 x, y, z;
} AccelDataRaw;

typedef struct {
    s64 ts;      // ns
    s16 x, y, z; // raw
} AccelSample;
