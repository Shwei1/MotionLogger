#pragma once
#include "common.h"

typedef enum AppResult : u8 {
    APP_OK,
    APP_SENSOR_FD_BUSY,
    APP_ERR_GENERIC,
} AppResult;
