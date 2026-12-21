/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>
#include <mambo/urdf.h>
#include <zephyr/drivers/chassis.h>
#include <zephyr/drivers/motor.h>
#include <zephyr/ztest.h>

#define BASE DT_NODELABEL(chassis)
BUILD_ASSERT(MAMBO_URDF_HAS(BASE, rolling_fk));
BUILD_ASSERT(!MAMBO_URDF_HAS(DT_NODELABEL(fl), rolling_fk));
static const float fk[3][2 * DT_PROP_LEN(BASE, wheels)] = MAMBO_URDF(BASE, fk);

static int read_motor(const struct device *dev, motor_status_t *status)
{
	*status = *(const motor_status_t *)dev->data;
	return 0;
}

static const struct motor_driver_api motor_api = {.motor_get = read_motor};

#define DT_DRV_COMPAT dji_motor
#define DEFINE_MOTOR(inst)                                                                         \
	static motor_status_t feedback_##inst = {.online = true};                                  \
	DEVICE_DT_INST_DEFINE(inst, NULL, NULL, &feedback_##inst, NULL, POST_KERNEL, 80,           \
			      &motor_api);

DT_INST_FOREACH_STATUS_OKAY(DEFINE_MOTOR)

#define FEEDBACK(label) ((motor_status_t *)DEVICE_DT_GET(DT_NODELABEL(label))->data)

ZTEST(urdf, test_chassis_feedback_and_recovery)
{
	const struct device *chassis = DEVICE_DT_GET(BASE);
	const float rpm = RADPS_TO_RPM / 0.05f;

	zassert_true(device_is_ready(chassis));
	/* FL at +90 degrees rolls along -X. Reverse it for pure forward motion. */
	FEEDBACK(sfl)->angle = 90.0f;
	FEEDBACK(dfl)->rpm = -rpm;
	FEEDBACK(dfr)->rpm = rpm;
	FEEDBACK(drl)->rpm = rpm;
	FEEDBACK(drr)->rpm = rpm;

	zassert_true(WAIT_FOR(fabsf(chassis_get_status(chassis)->speedX - 1.0f) < 1e-5f, 500000,
			      k_msleep(5)));
	zassert_within(chassis_get_status(chassis)->speedY, 0.0f, 1e-5f);
	zassert_within(chassis_get_status(chassis)->gyro, 0.0f, 1e-5f);

	FEEDBACK(drr)->online = false;
	zassert_true(WAIT_FOR(isnan(chassis_get_status(chassis)->speedX), 100000, k_msleep(5)));
	zassert_true(isnan(chassis_get_status(chassis)->speedY));
	zassert_true(isnan(chassis_get_status(chassis)->gyro));

	FEEDBACK(drr)->online = true;
	zassert_true(WAIT_FOR(fabsf(chassis_get_status(chassis)->speedX - 1.0f) < 1e-5f, 100000,
			      k_msleep(5)));
}

ZTEST(urdf, test_forward_kinematics)
{
	/* Pure yaw at 1 rad/s in RR, FL, FR, RL order. */
	const float yaw[] = {0.2f, -0.25f, -0.2f, 0.25f, 0.2f, 0.25f, -0.2f, -0.25f};

	for (int r = 0; r < 3; r++) {
		float twist[3] = {0};

		for (int i = 0; i < 8; i++) {
			twist[i % 2] += fk[r][i];
			twist[2] += fk[r][i] * yaw[i];
		}
		for (int c = 0; c < 3; c++) {
			zassert_within(twist[c], r == c ? 1.0f : 0.0f, 1e-5f);
		}
	}
}

ZTEST(urdf, test_rolling_basis_after_fixed_rotation)
{
	static const float rolling[3][2 * DT_PROP_LEN(BASE, wheels)] = MAMBO_URDF(BASE, rolling_fk);

	/* FL is second. Its axle is -X, so zero steer rolls along +Y. */
	for (int r = 0; r < 3; r++) {
		zassert_within(rolling[r][2], fk[r][3], 1e-5f);
		zassert_within(rolling[r][3], -fk[r][2], 1e-5f);
	}
}

ZTEST(urdf, test_motor_axis_after_fixed_rotation)
{
	static const float axis[3] = MAMBO_URDF(DT_NODELABEL(dfl), axis);

	zassert_within(axis[0], -1.0f, 1e-5f);
	zassert_within(axis[1], 0.0f, 1e-5f);
	zassert_within(axis[2], 0.0f, 1e-5f);
}

ZTEST(urdf, test_wheel_position)
{
	static const float position[2] = MAMBO_URDF(DT_NODELABEL(fl), position);

	zassert_within(position[0], 0.25f, 1e-5f);
	zassert_within(position[1], 0.20f, 1e-5f);
}

ZTEST_SUITE(urdf, NULL, NULL, NULL, NULL, NULL);
