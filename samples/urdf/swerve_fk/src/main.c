/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>
#include <mambo/urdf.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#define BASE  DT_NODELABEL(chassis)
#define COUNT DT_PROP_LEN(BASE, wheels)

struct wheel {
	const char *name;
	float xy[2];
	float axle[3];
};

#define WHEEL(node, prop, idx) DT_PHANDLE_BY_IDX(node, prop, idx)
#define WHEEL_INIT(node, prop, idx)                                                                \
	{                                                                                          \
		.name = DT_NODE_FULL_NAME(WHEEL(node, prop, idx)),                                 \
		.xy = MAMBO_URDF(WHEEL(node, prop, idx), position),                                \
		.axle = MAMBO_URDF(DT_PHANDLE(WHEEL(node, prop, idx), wheel_motor), axis),         \
	},

static const struct wheel wheels[] = {DT_FOREACH_PROP_ELEM(BASE, wheels, WHEEL_INIT)};
static const float fk[3][2 * COUNT] = MAMBO_URDF(BASE, fk);

struct reading {
	float speed; /* signed rolling speed in m/s, positive about the URDF axle */
	float angle; /* steering angle in radians from the URDF zero pose, CCW positive */
};

/* Simultaneous encoder readings in DTS wheels order. Right axles point along -Y. */
static const struct reading readings[] = {
	{0.7211103f, 0.9827937f},  /* FL */
	{-1.0000000f, 0.6435011f}, /* FR */
	{0.4000000f, 0.0000000f},  /* RL */
	{-0.8000000f, 0.0000000f}, /* RR */
};

BUILD_ASSERT(ARRAY_SIZE(readings) == COUNT);

static void forward_kinematics(const struct reading input[COUNT], float twist[3])
{
	float u[2 * COUNT];

	for (size_t i = 0; i < COUNT; i++) {
		/* Rotate the zero-steer rolling direction (axle cross +Z) by the measured angle. */
		float x0 = wheels[i].axle[1];
		float y0 = -wheels[i].axle[0];
		float c = cosf(input[i].angle);
		float s = sinf(input[i].angle);

		u[2 * i] = input[i].speed * (c * x0 - s * y0);
		u[2 * i + 1] = input[i].speed * (s * x0 + c * y0);
	}

	for (size_t r = 0; r < 3; r++) {
		twist[r] = 0.0f;
		for (size_t j = 0; j < ARRAY_SIZE(u); j++) {
			twist[r] += fk[r][j] * u[j];
		}
	}
}

int main(void)
{
	float twist[3];

	for (size_t i = 0; i < COUNT; i++) {
		const struct wheel *w = &wheels[i];

		printk("%s  xy=(%.2f, %.2f) m  axle_y=%.0f\n", w->name, (double)w->xy[0],
		       (double)w->xy[1], (double)w->axle[1]);
	}

	forward_kinematics(readings, twist);
	printk("vx=%.3f m/s  vy=%.3f m/s  wz=%.3f rad/s\n", (double)twist[0], (double)twist[1],
	       (double)twist[2]);

	bool pass = fabsf(twist[0] - 0.6f) < 1e-4f && fabsf(twist[1] - 0.3f) < 1e-4f &&
		    fabsf(twist[2] - 1.0f) < 1e-4f;

	printk("Swerve FK %s\n", pass ? "PASS" : "FAIL");
	return pass ? 0 : 1;
}
