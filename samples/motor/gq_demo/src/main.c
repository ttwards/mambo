/*
 * Copyright (c) 2026 ttwards <12411711@mail.sustech.edu.cn>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/motor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(gq_motor_demo, LOG_LEVEL_INF);

#define GQ_MOTOR_NODE DT_PATH(motor, gq_motor)

BUILD_ASSERT(DT_NODE_HAS_STATUS(GQ_MOTOR_NODE, okay), "gq_motor node must be enabled");

static const struct device *const gq_motor = DEVICE_DT_GET(GQ_MOTOR_NODE);

static void log_motor_status(void)
{
	motor_status_t status = {0};
	int ret = motor_get(gq_motor, &status);

	if (ret < 0) {
		LOG_INF("status unavailable: %d", ret);
		return;
	}

	LOG_INF("status: angle %.1f deg, speed %.1f rpm, torque %.2f Nm, error %d",
		(double)status.angle, (double)status.rpm, (double)status.torque, status.error);
}

int main(void)
{
	LOG_INF("Gaoqing motor demo started");

	if (!device_is_ready(gq_motor)) {
		LOG_ERR("Gaoqing motor device is not ready");
		return -ENODEV;
	}

	LOG_INF("Passive monitor: waiting for periodic feedback");
	k_msleep(200);

	while (true) {
		log_motor_status();
		k_msleep(1000);
	}
}
