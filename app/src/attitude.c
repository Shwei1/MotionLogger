#include "attitude.h"

#include "gyro_bias.h"
#include "ring_buffer.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

constexpr float KP = 1.0f;
constexpr float KI = 0.05f;

constexpr s64 MAX_DT_NS = 50'000'000;
constexpr s64 MAG_MAX_AGE_NS = 100'000'000;
constexpr s64 PRINT_PERIOD_NS = 100'000'000;
constexpr long PERIOD_NS = 10'000'000;

constexpr float RAD2DEG = 57.29577951f;
constexpr float BIAS_PRINT_STEP = 0.02f / RAD2DEG;

struct att_state {
	struct mag_sample mag;
	bool have_mag;
	s64 prev_ts;
	s64 t0;
	s64 next_print;

	struct gyro_bias gb;
	float bias_printed[3];
};

static void mag_to_body(struct mag_sample const *m, float out[3])
{
	out[0] = (float)m->x;
	out[1] = (float)m->y;
	out[2] = (float)m->z;
}

static void print_header(void)
{
	printf("t_s,roll_deg,pitch_deg,yaw_deg,qw,qx,qy,qz,mag\n");
	fflush(stdout);
}

static void print_row(struct attitude const *at, s64 t_ns, bool used_mag)
{
	float roll, pitch, yaw;
	mahony_euler(&at->filter, &roll, &pitch, &yaw);
	float const *q = at->filter.q;
	printf("%.3f,%+.2f,%+.2f,%+.2f,%.5f,%.5f,%.5f,%.5f,%d\n",
	       (double)t_ns * 1e-9, (double)(roll * RAD2DEG),
	       (double)(pitch * RAD2DEG), (double)(yaw * RAD2DEG), (double)q[0],
	       (double)q[1], (double)q[2], (double)q[3], used_mag);
	fflush(stdout);
}

static void print_bias(struct att_state *st, char const *what)
{
	float const *b = st->gb.bias;
	fprintf(stderr, "attitude: gyro bias %+.3f %+.3f %+.3f deg/s%s\n",
		(double)(b[0] * RAD2DEG), (double)(b[1] * RAD2DEG),
		(double)(b[2] * RAD2DEG), what);
	for (int i = 0; i < 3; ++i)
		st->bias_printed[i] = b[i];
}

static void update_bias(struct attitude *at, struct att_state *st,
			float const g[3], float const a[3])
{
	bool const was_valid = st->gb.valid;
	if (!gyro_bias_feed(&st->gb, g, a))
		return;
	if (!was_valid) {
		mahony_init(&at->filter, at->filter.kp, at->filter.ki);
		print_bias(st, ", filter restarted");
		return;
	}
	for (int i = 0; i < 3; ++i) {
		float const d = st->gb.bias[i] - st->bias_printed[i];
		if (d > BIAS_PRINT_STEP || d < -BIAS_PRINT_STEP) {
			print_bias(st, "");
			return;
		}
	}
}

static void step(struct attitude *at, struct att_state *st,
		 struct imu_sample const *s)
{
	float g[3], a[3];
	for (int i = 0; i < 3; ++i) {
		g[i] = (float)s->g[i] * at->gyro_scale;
		a[i] = (float)s->a[i] * at->accel_scale;
	}
	update_bias(at, st, g, a);
	for (int i = 0; i < 3; ++i)
		g[i] -= st->gb.bias[i]; // zero until the first estimate

	float dt = 0.0f;
	if (st->prev_ts == 0) {
		st->t0 = s->ts;
		st->next_print = s->ts;
	} else {
		s64 const d = s->ts - st->prev_ts;
		if (d > 0 && d <= MAX_DT_NS)
			dt = (float)d * 1e-9f;
	}
	st->prev_ts = s->ts;

	bool const used_mag = at->use_mag && st->have_mag &&
			      s->ts - st->mag.ts <= MAG_MAX_AGE_NS;
	if (used_mag) {
		float m[3];
		mag_to_body(&st->mag, m);
		mahony_update_marg(&at->filter, g, a, m, dt);
	} else {
		mahony_update_imu(&at->filter, g, a, dt);
	}

	if (at->print && at->filter.initialised && s->ts >= st->next_print) {
		print_row(at, s->ts - st->t0, used_mag);
		st->next_print = s->ts + PRINT_PERIOD_NS;
	}
}

static void drain(struct attitude *at, struct att_state *st)
{
	struct rings *r = at->rings;
	struct imu_sample s;
	while (ring_pop(&r->mpu_flt, &s)) {
		struct mag_sample m;
		while (ring_peek(&r->hmc_flt, &m) && m.ts <= s.ts) {
			ring_pop(&r->hmc_flt, &m);
			st->mag = m;
			st->have_mag = true;
		}
		step(at, st, &s);
	}
}

static void sleep_ns(long ns)
{
	struct timespec ts = { .tv_sec = 0, .tv_nsec = ns };
	while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
		;
}

static void *attitude_main(void *arg)
{
	struct attitude *at = arg;
	struct att_state st = {};
	gyro_bias_init(&st.gb,
		       at->odr_hz > 1.0 ? (u32)(at->odr_hz + 0.5) : 200);

	if (at->print)
		print_header();

	while (true) {
		bool const stopping =
			atomic_load_explicit(&at->stop, memory_order_acquire);
		drain(at, &st);
		if (stopping)
			break;
		sleep_ns(PERIOD_NS);
	}
	return nullptr;
}

int attitude_start(struct attitude *at)
{
	mahony_init(&at->filter, KP, KI);
	atomic_init(&at->stop, false);

	int err = pthread_create(&at->thread, nullptr, attitude_main, at);
	if (err) {
		fprintf(stderr, "attitude: pthread_create: %s\n",
			strerror(err));
		return -1;
	}
	fprintf(stderr, "attitude: %s, kp %.2f ki %.3f\n",
		at->use_mag ? "9-DOF (mpu + hmc)" : "6-DOF (mpu)", (double)KP,
		(double)KI);
	return 0;
}

void attitude_stop(struct attitude *at)
{
	atomic_store_explicit(&at->stop, true, memory_order_release);
	pthread_join(at->thread, nullptr);
}
