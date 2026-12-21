/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>
#include <zephyr/drivers/chassis.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

int main(void)
{
	const struct device *chassis = DEVICE_DT_GET(DT_NODELABEL(chassis));

	if (!device_is_ready(chassis)) {
		printk("Chassis unavailable\n");
		return 1;
	}

	/* Wait for the first valid feedback cycle. */
	const chassis_status_t *status;
	int64_t deadline = k_uptime_get() + 500;

	do {
		k_msleep(10);
		status = chassis_get_status(chassis);
	} while ((!status || !isfinite(status->speedX)) && k_uptime_get() < deadline);

	if (!status) {
		printk("No chassis feedback\n");
		return 1;
	}

	printk("vx=%.3f m/s  vy=%.3f m/s  wz=%.3f rad/s\n", (double)status->speedX,
	       (double)status->speedY, (double)status->gyro);

	bool pass = fabsf(status->speedX - 0.6f) < 1e-4f && fabsf(status->speedY - 0.3f) < 1e-4f &&
		    fabsf(status->gyro - 1.0f) < 1e-4f;

	printk("Swerve FK %s\n", pass ? "PASS" : "FAIL");
	return pass ? 0 : 1;
}
