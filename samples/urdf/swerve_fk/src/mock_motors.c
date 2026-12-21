/* SPDX-License-Identifier: Apache-2.0 */

#include <zephyr/drivers/motor.h>
#include <zephyr/drivers/wheel.h>

BUILD_ASSERT(!IS_ENABLED(CONFIG_MOTOR_DJI) && !IS_ENABLED(CONFIG_MOTOR_VESC));

static int mock_get(const struct device *dev, motor_status_t *status)
{
	*status = *(const motor_status_t *)dev->config;
	return 0;
}

static int mock_set(const struct device *dev, motor_setpoint_t *setpoint)
{
	return 0;
}

static void mock_control(const struct device *dev, enum motor_cmd cmd)
{
}

static const struct motor_driver_api mock_api = {
	.motor_get = mock_get,
	.motor_set = mock_set,
	.motor_control = mock_control,
};

#define MOCK_MOTOR(label, degrees, speed_rpm)                                                      \
	static const motor_status_t label##_feedback = {                                           \
		.angle = degrees, .rpm = speed_rpm, .online = true};                               \
	DEVICE_DT_DEFINE(DT_NODELABEL(label), NULL, NULL, NULL, &label##_feedback, POST_KERNEL,    \
			 80, &mock_api);

/* Fixed encoder samples. FL has a 10 degree zero offset. FR steers around -Z. */
MOCK_MOTOR(sfl, 66.309932f, 0)
MOCK_MOTOR(sfr, 323.130102f, 0)
MOCK_MOTOR(srl, 0, 0)
MOCK_MOTOR(srr, 0, 0)

/* 50 mm wheels. The right drive axles point along -Y. */
MOCK_MOTOR(dfl, 0, 0.7211103f * RADPS_TO_RPM / 0.05f)
MOCK_MOTOR(dfr, 0, -1.0f * RADPS_TO_RPM / 0.05f)
MOCK_MOTOR(drl, 0, 0.4f * RADPS_TO_RPM / 0.05f)
MOCK_MOTOR(drr, 0, -0.8f * RADPS_TO_RPM / 0.05f)
