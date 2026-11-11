#pragma once
#include "common.h"

typedef struct {
    u32 press;
    s32 temp;
    alignas(8) s64 ts;
} BaroDataRaw;
static_assert(offsetof(BaroDataRaw, ts) == 8);

typedef BaroDataRaw BaroSample;
