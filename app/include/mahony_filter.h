#pragma once

struct mahony_filter {
	float q[4]; // w, x, y, z; unit length
	float i_err[3]; // integral feedback, rad/s; converges to -gyro bias
	float kp; // proportional gain, rad/s per unit error (try 0.5..2)
	float ki; // integral gain (0 disables bias estimation; try 0.01..0.1)
	bool initialised; // false until the first usable accel sample
};

void mahony_init(struct mahony_filter *f, float kp, float ki);

void mahony_update_imu(struct mahony_filter *f, float const gyro[3],
		       float const accel[3], float dt);

void mahony_update_marg(struct mahony_filter *f, float const gyro[3],
			float const accel[3], float const mag[3], float dt);

void mahony_euler(struct mahony_filter const *f, float *roll, float *pitch,
		  float *yaw);
