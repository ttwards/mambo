/*
 * Copyright (c) 2024 ttwards <12411711@mail.sustech.edu.cn>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/chassis.h>
#include <zephyr/drivers/sbus.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <ares/ekf/imu_task.h>
#include "devices.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

static void sensor_update(QEKF_INS_t *imu)
{
	struct pos_data pose = {.Yaw = imu->Yaw};

	memcpy(pose.accel, imu->Accel, sizeof(pose.accel));
	memcpy(pose.gyro, imu->Gyro, sizeof(pose.gyro));
	chassis_update_sensor(chassis, &pose);
}

static void sbus_control(void *arg1, void *arg2, void *arg3)
{
	while (1) {
		/* Preserve the legacy wheel RPMs after changing the radius from 5.55 to 0.0555. */
		chassis_set_speed(chassis, sbus_get_percent(sbus, 3) * 0.07f,
				  sbus_get_percent(sbus, 1) * 0.07f);
		chassis_set_gyro(chassis, -sbus_get_percent(sbus, 0) * 0.02f);
		k_msleep(20);
	}
}

K_THREAD_DEFINE(control_thread, 4096, sbus_control, NULL, NULL, NULL, 1, 0, SYS_FOREVER_MS);

int main(void)
{
	if (!device_is_ready(chassis)) {
		LOG_ERR("Chassis unavailable");
		return 1;
	}

	chassis_set_gyro(chassis, 0.0f);
	k_msleep(50);
	chassis_set_enabled(chassis, false);
	if (!device_is_ready(sbus) || !device_is_ready(accel_dev) || !device_is_ready(gyro_dev)) {
		LOG_ERR("SBUS or IMU unavailable");
		return 1;
	}

	IMU_Sensor_trig_init(accel_dev, gyro_dev);
	IMU_Sensor_set_update_cb(sensor_update);
	chassis_set_enabled(chassis, true);
	k_thread_start(control_thread);

	while (1) {
		k_msleep(500);
		const chassis_status_t *status = chassis_get_status(chassis);

		if (!status || !isfinite(status->speedX)) {
			LOG_WRN("Waiting for wheel feedback");
			continue;
		}

		LOG_INF("vx=%.3f m/s vy=%.3f m/s wz=%.3f rad/s", (double)status->speedX,
			(double)status->speedY, (double)status->gyro);
	}
}
