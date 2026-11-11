#pragma once
#include "common.h"
#include <stddef.h>

typedef struct {
    s16 x, z, y;
    alignas(8) s64 ts;
} MagDataRaw;
static_assert(offsetof(MagDataRaw, ts) == 8);

typedef MagDataRaw MagSample;
