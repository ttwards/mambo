/* SPDX-License-Identifier: Apache-2.0 */

#include <mambo/urdf.h>
#include <zephyr/ztest.h>

static const float fk[3][8] = MAMBO_CHASSIS_FK(DT_NODELABEL(chassis));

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

ZTEST_SUITE(urdf, NULL, NULL, NULL, NULL, NULL);
