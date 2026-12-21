/* SPDX-License-Identifier: Apache-2.0 */

#include <mambo/urdf.h>
#include <zephyr/ztest.h>

#define BASE DT_NODELABEL(chassis)
static const float fk[3][2 * DT_PROP_LEN(BASE, wheels)] = MAMBO_URDF(BASE, fk);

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
