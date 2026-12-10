#pragma once

#include "poller.h"

struct rings {
	adxl_ring_logger adxl_log;
	adxl_ring_filter adxl_flt;
	mpu_ring_logger mpu_log;
	mpu_ring_filter mpu_flt;
	hmc_ring_logger hmc_log;
	hmc_ring_filter hmc_flt;
	bmp_ring_logger bmp_log;
	bmp_ring_filter bmp_flt;
	neo6m_ring_logger gnss_log;
	neo6m_ring_filter gnss_flt;
	button_ring_logger button_log;
};
