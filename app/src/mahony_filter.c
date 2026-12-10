#include "mahony_filter.h"

#include <math.h>

static bool normalise3(float v[3])
{
	float const n2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
	if (!(n2 > 0.0f))
		return false;
	float const inv = 1.0f / sqrtf(n2);
	v[0] *= inv;
	v[1] *= inv;
	v[2] *= inv;
	return true;
}

static void normalise_q(float q[4])
{
	float const inv = 1.0f / sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] +
				       q[3] * q[3]);
	for (int i = 0; i < 4; ++i)
		q[i] *= inv;
}

static void cross3(float const a[3], float const b[3], float out[3])
{
	out[0] = a[1] * b[2] - a[2] * b[1];
	out[1] = a[2] * b[0] - a[0] * b[2];
	out[2] = a[0] * b[1] - a[1] * b[0];
}

static void seed_from_accel(struct mahony_filter *f, float const a[3])
{
	float const roll = atan2f(a[1], a[2]);
	float const pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));

	float const cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
	float const cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);

	// ZYX composition with yaw = 0
	f->q[0] = cr * cp;
	f->q[1] = sr * cp;
	f->q[2] = cr * sp;
	f->q[3] = -sr * sp;
	normalise_q(f->q);
}

static void seed_from_accel_mag(struct mahony_filter *f, float const a[3],
				float const m[3])
{
	float w[3], n[3];
	cross3(a, m, w);
	if (!normalise3(w)) {
		seed_from_accel(f, a);
		return;
	}
	cross3(w, a, n);

	float const r[3][3] = {
		{ n[0], n[1], n[2] },
		{ w[0], w[1], w[2] },
		{ a[0], a[1], a[2] },
	};

	float *q = f->q;
	float const tr = r[0][0] + r[1][1] + r[2][2];
	if (tr > 0.0f) {
		float const s = 2.0f * sqrtf(tr + 1.0f);
		q[0] = 0.25f * s;
		q[1] = (r[2][1] - r[1][2]) / s;
		q[2] = (r[0][2] - r[2][0]) / s;
		q[3] = (r[1][0] - r[0][1]) / s;
	} else if (r[0][0] > r[1][1] && r[0][0] > r[2][2]) {
		float const s =
			2.0f * sqrtf(1.0f + r[0][0] - r[1][1] - r[2][2]);
		q[0] = (r[2][1] - r[1][2]) / s;
		q[1] = 0.25f * s;
		q[2] = (r[0][1] + r[1][0]) / s;
		q[3] = (r[0][2] + r[2][0]) / s;
	} else if (r[1][1] > r[2][2]) {
		float const s =
			2.0f * sqrtf(1.0f + r[1][1] - r[0][0] - r[2][2]);
		q[0] = (r[0][2] - r[2][0]) / s;
		q[1] = (r[0][1] + r[1][0]) / s;
		q[2] = 0.25f * s;
		q[3] = (r[1][2] + r[2][1]) / s;
	} else {
		float const s =
			2.0f * sqrtf(1.0f + r[2][2] - r[0][0] - r[1][1]);
		q[0] = (r[1][0] - r[0][1]) / s;
		q[1] = (r[0][2] + r[2][0]) / s;
		q[2] = (r[1][2] + r[2][1]) / s;
		q[3] = 0.25f * s;
	}
	normalise_q(q);
}

// Earth up (0, 0, 1) seen from the body: third row of the body-to-earth
// rotation matrix
static void est_gravity(float const q[4], float v[3])
{
	v[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
	v[1] = 2.0f * (q[0] * q[1] + q[2] * q[3]);
	v[2] = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
}

// Applies the error e (body frame) as PI feedback on the gyro rate, then
// integrates q by dt.
static void feedback_and_integrate(struct mahony_filter *f, float const gyro[3],
				   float const e[3], float dt)
{
	float g[3];
	for (int i = 0; i < 3; ++i) {
		if (f->ki > 0.0f)
			f->i_err[i] += f->ki * e[i] * dt;
		g[i] = gyro[i] + f->kp * e[i] + f->i_err[i];
	}

	// q_dot = 1/2 q (x) (0, g); first-order step, then renormalise
	float *q = f->q;
	float const hdt = 0.5f * dt;
	float const qw = q[0], qx = q[1], qy = q[2], qz = q[3];
	q[0] += hdt * (-qx * g[0] - qy * g[1] - qz * g[2]);
	q[1] += hdt * (qw * g[0] + qy * g[2] - qz * g[1]);
	q[2] += hdt * (qw * g[1] - qx * g[2] + qz * g[0]);
	q[3] += hdt * (qw * g[2] + qx * g[1] - qy * g[0]);
	normalise_q(q);
}

void mahony_init(struct mahony_filter *f, float kp, float ki)
{
	*f = (struct mahony_filter){
		.q = { 1.0f, 0.0f, 0.0f, 0.0f },
		.kp = kp,
		.ki = ki,
	};
}

void mahony_update_imu(struct mahony_filter *f, float const gyro[3],
		       float const accel[3], float dt)
{
	float a[3] = { accel[0], accel[1], accel[2] };
	bool const have_a = normalise3(a);

	if (!f->initialised) {
		if (!have_a)
			return; // nothing to seed from yet
		seed_from_accel(f, a);
		f->initialised = true;
		return;
	}
	if (!(dt > 0.0f))
		return;

	float e[3] = {};
	if (have_a) {
		float v[3];
		est_gravity(f->q, v);
		cross3(a, v, e); // rotates v towards the measured a
	}
	feedback_and_integrate(f, gyro, e, dt);
}

void mahony_update_marg(struct mahony_filter *f, float const gyro[3],
			float const accel[3], float const mag[3], float dt)
{
	float m[3] = { mag[0], mag[1], mag[2] };
	if (!normalise3(m)) {
		mahony_update_imu(f, gyro, accel, dt);
		return;
	}
	float a[3] = { accel[0], accel[1], accel[2] };
	bool const have_a = normalise3(a);

	if (!f->initialised) {
		if (!have_a)
			return;
		seed_from_accel_mag(f, a, m);
		f->initialised = true;
		return;
	}
	if (!(dt > 0.0f))
		return;

	float const *q = f->q;
	float const wx = q[0] * q[1], wy = q[0] * q[2], wz = q[0] * q[3],
		    xx = q[1] * q[1], xy = q[1] * q[2], xz = q[1] * q[3],
		    yy = q[2] * q[2], yz = q[2] * q[3], zz = q[3] * q[3];

	float const hx = 2.0f * (m[0] * (0.5f - yy - zz) + m[1] * (xy - wz) +
				 m[2] * (xz + wy));
	float const hy = 2.0f * (m[0] * (xy + wz) + m[1] * (0.5f - xx - zz) +
				 m[2] * (yz - wx));
	float const bx = sqrtf(hx * hx + hy * hy);

	float v[3];
	est_gravity(q, v);

	float e[3] = {};
	if (bx > 1e-3f) {
		float const k = -hy / bx;
		for (int i = 0; i < 3; ++i)
			e[i] = k * v[i];
	}
	if (have_a) {
		float ea[3];
		cross3(a, v, ea);
		for (int i = 0; i < 3; ++i)
			e[i] += ea[i];
	}
	feedback_and_integrate(f, gyro, e, dt);
}

void mahony_euler(struct mahony_filter const *f, float *roll, float *pitch,
		  float *yaw)
{
	float const w = f->q[0], x = f->q[1], y = f->q[2], z = f->q[3];

	float sp = 2.0f * (w * y - z * x);
	if (sp > 1.0f)
		sp = 1.0f;
	else if (sp < -1.0f)
		sp = -1.0f;

	*roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
	*pitch = asinf(sp);
	*yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}
