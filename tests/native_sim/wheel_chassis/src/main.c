/*
 * Copyright (c) 2026 ttwards
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/chassis.h>
#include <zephyr/drivers/motor.h>
#include <zephyr/drivers/wheel.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#define FLOAT_TOLERANCE 0.0001f

#define MECANUM_DEV           DEVICE_DT_GET(DT_NODELABEL(mecanum0))
#define MECANUM_MOTOR_DEV     DEVICE_DT_GET(DT_NODELABEL(mecanum_motor))
#define STEER_DEV             DEVICE_DT_GET(DT_NODELABEL(steer0))
#define STEER_MOTOR_DEV       DEVICE_DT_GET(DT_NODELABEL(steer_motor))
#define STEER_DRIVE_DEV       DEVICE_DT_GET(DT_NODELABEL(steer_drive_motor))
#define CHASSIS_DEV           DEVICE_DT_GET(DT_NODELABEL(chassis0))
#define CHASSIS_WHEEL0_DEV    DEVICE_DT_GET(DT_NODELABEL(chassis_wheel0))
#define CHASSIS_WHEEL1_DEV    DEVICE_DT_GET(DT_NODELABEL(chassis_wheel1))
#define CHASSIS_WHEEL2_DEV    DEVICE_DT_GET(DT_NODELABEL(chassis_wheel2))
#define CHASSIS_WHEEL3_DEV    DEVICE_DT_GET(DT_NODELABEL(chassis_wheel3))
#define EXPECTED_RPM_1MPS_R01 (RADPS_TO_RPM / 0.1f)

void cchassis_resolve(chassis_data_t *data, const chassis_cfg_t *cfg);

struct test_motor_data {
	motor_status_t status;
	motor_setpoint_t last_setpoint;
	enum motor_cmd last_cmd;
	uint32_t set_count;
	uint32_t control_count;
};

struct test_wheel_data {
	wheel_status_t status;
	wheel_status_t target;
	float last_speed;
	float last_angle;
	float last_static_angle;
	uint32_t set_speed_count;
	uint32_t set_static_count;
	uint32_t disable_count;
	int static_return;
};

static void assert_float_close(float actual, float expected)
{
	zassert_true(fabsf(actual - expected) < FLOAT_TOLERANCE, "actual=%f expected=%f",
		     (double)actual, (double)expected);
}

static struct test_motor_data *test_motor_data(const struct device *dev)
{
	return dev->data;
}

static struct test_wheel_data *test_wheel_data(const struct device *dev)
{
	return dev->data;
}

static void test_motor_reset(const struct device *dev)
{
	struct test_motor_data *data = test_motor_data(dev);
	motor_status_t status = data->status;

	memset(data, 0, sizeof(*data));
	data->status = status;
}

static void test_motor_set_status(const struct device *dev, float angle, float rpm)
{
	struct test_motor_data *data = test_motor_data(dev);

	data->status.angle = angle;
	data->status.rpm = rpm;
	data->status.online = true;
}

static void test_wheel_reset(const struct device *dev)
{
	struct test_wheel_data *data = test_wheel_data(dev);

	memset(data, 0, sizeof(*data));
}

static int test_motor_get(const struct device *dev, motor_status_t *status)
{
	struct test_motor_data *data = test_motor_data(dev);

	*status = data->status;
	return 0;
}

static int test_motor_set(const struct device *dev, motor_setpoint_t *setpoint)
{
	struct test_motor_data *data = test_motor_data(dev);

	data->last_setpoint = *setpoint;
	data->set_count++;
	return 0;
}

static void test_motor_control(const struct device *dev, enum motor_cmd cmd)
{
	struct test_motor_data *data = test_motor_data(dev);

	data->last_cmd = cmd;
	data->control_count++;
}

static const struct motor_driver_api test_motor_api = {
	.motor_control = test_motor_control,
	.motor_set = test_motor_set,
	.motor_get = test_motor_get,
};

#define DT_DRV_COMPAT ares_test_motor

#define TEST_MOTOR_DEFINE(inst)                                                                    \
	static struct test_motor_data test_motor_data_##inst;                                      \
	DEVICE_DT_INST_DEFINE(inst, NULL, NULL, &test_motor_data_##inst, NULL, POST_KERNEL, 80,    \
			      &test_motor_api);

DT_INST_FOREACH_STATUS_OKAY(TEST_MOTOR_DEFINE)

#undef DT_DRV_COMPAT

static void test_wheel_set_speed(const struct device *dev, float speed, float angle)
{
	struct test_wheel_data *data = test_wheel_data(dev);

	data->last_speed = speed;
	data->last_angle = angle;
	data->target.speed = speed;
	data->target.angle = angle;
	data->set_speed_count++;
}

static int test_wheel_set_static(const struct device *dev, float angle)
{
	struct test_wheel_data *data = test_wheel_data(dev);

	data->last_static_angle = angle;
	data->target.speed = 0.0f;
	data->target.angle = angle;
	data->set_static_count++;
	return data->static_return;
}

static wheel_status_t *test_wheel_get_speed(const struct device *dev)
{
	struct test_wheel_data *data = test_wheel_data(dev);

	return &data->status;
}

static wheel_status_t *test_wheel_get_target(const struct device *dev)
{
	struct test_wheel_data *data = test_wheel_data(dev);

	return &data->target;
}

static void test_wheel_disable(const struct device *dev)
{
	struct test_wheel_data *data = test_wheel_data(dev);

	data->disable_count++;
}

static const struct wheel_driver_api test_wheel_api = {
	.wheel_set_speed = test_wheel_set_speed,
	.wheel_set_static = test_wheel_set_static,
	.wheel_get_speed = test_wheel_get_speed,
	.wheel_get_target = test_wheel_get_target,
	.wheel_disable = test_wheel_disable,
};

#define DT_DRV_COMPAT ares_test_wheel

#define TEST_WHEEL_DEFINE(inst)                                                                    \
	static struct test_wheel_data test_wheel_data_##inst;                                      \
	DEVICE_DT_INST_DEFINE(inst, NULL, NULL, &test_wheel_data_##inst, NULL, POST_KERNEL, 80,    \
			      &test_wheel_api);

DT_INST_FOREACH_STATUS_OKAY(TEST_WHEEL_DEFINE)

#undef DT_DRV_COMPAT

ZTEST(ares_native_sim_wheel_chassis, test_devices_are_ready)
{
	zassert_true(device_is_ready(MECANUM_DEV));
	zassert_true(device_is_ready(MECANUM_MOTOR_DEV));
	zassert_true(device_is_ready(STEER_DEV));
	zassert_true(device_is_ready(STEER_MOTOR_DEV));
	zassert_true(device_is_ready(STEER_DRIVE_DEV));
	zassert_true(device_is_ready(CHASSIS_DEV));
	zassert_true(device_is_ready(CHASSIS_WHEEL0_DEV));
	zassert_true(device_is_ready(CHASSIS_WHEEL1_DEV));
	zassert_true(device_is_ready(CHASSIS_WHEEL2_DEV));
	zassert_true(device_is_ready(CHASSIS_WHEEL3_DEV));
}

ZTEST(ares_native_sim_wheel_chassis, test_mecanum_projects_speed_and_latches_static_angle)
{
	test_motor_reset(MECANUM_MOTOR_DEV);
	test_motor_set_status(MECANUM_MOTOR_DEV, 12.5f, 60.0f);

	wheel_set_speed(MECANUM_DEV, 2.0f, 0.0f);

	struct test_motor_data *motor = test_motor_data(MECANUM_MOTOR_DEV);
	wheel_status_t *target = wheel_get_target(MECANUM_DEV);
	wheel_status_t *status = wheel_get_speed(MECANUM_DEV);

	zassert_equal(motor->last_setpoint.mode, VO);
	zassert_equal(motor->last_setpoint.target, MOTOR_TARGET_SPEED);
	assert_float_close(target->speed, 2.0f);
	assert_float_close(motor->last_setpoint.rpm, EXPECTED_RPM_1MPS_R01 * 2.0f);
	assert_float_close(status->speed, RPM2RADPS(60.0f) * 0.1f);
	test_motor_set_status(MECANUM_MOTOR_DEV, 12.5f, -60.0f);
	assert_float_close(wheel_get_speed(MECANUM_DEV)->speed, RPM2RADPS(-60.0f) * 0.1f);

	int ret = wheel_set_static(MECANUM_DEV, 45.0f);

	zassert_ok(ret);
	zassert_equal(motor->last_setpoint.target, MOTOR_TARGET_POSITION);
	assert_float_close(motor->last_setpoint.angle, 12.5f);
}

ZTEST(ares_native_sim_wheel_chassis, test_signed_feedback_and_calibrated_steering)
{
	const struct device *wheel = DEVICE_DT_GET(DT_NODELABEL(calibrated));
	const float rpms[] = {-60.0f, 60.0f, 0.0f};

	test_motor_set_status(STEER_MOTOR_DEV, 20.0f, 0.0f);
	for (size_t i = 0; i < ARRAY_SIZE(rpms); i++) {
		test_motor_set_status(STEER_DRIVE_DEV, 0.0f, rpms[i]);
		const wheel_status_t *status = wheel_get_speed(wheel);

		zassert_not_null(status);
		assert_float_close(status->angle, 325.0f);
		assert_float_close(status->speed, RPM2RADPS(-rpms[i]) * 0.1f);
	}

	test_motor_data(STEER_MOTOR_DEV)->status.online = false;
	zassert_is_null(wheel_get_speed(wheel));
	test_motor_set_status(STEER_MOTOR_DEV, 20.0f, 0.0f);
	test_motor_data(STEER_DRIVE_DEV)->status.online = false;
	zassert_is_null(wheel_get_speed(wheel));
}

/* Simulate ideal tracking with the encoder wrapped to [0, 360). */
static void check_front_feedback(const struct device *wheel, float angle, float speed)
{
	float raw = test_motor_data(STEER_MOTOR_DEV)->last_setpoint.angle;
	float rpm = test_motor_data(STEER_DRIVE_DEV)->last_setpoint.rpm;

	test_motor_set_status(STEER_MOTOR_DEV, fmodf(raw + 360.0f, 360.0f), 0);
	test_motor_set_status(STEER_DRIVE_DEV, 0, rpm);
	const wheel_status_t *status = wheel_get_speed(wheel);

	zassert_not_null(status);
	assert_float_close(status->angle, angle);
	assert_float_close(status->speed, speed);
}

static void check_front_directions(const struct device *wheel, float steer_sign, float drive_sign)
{
	const float rpm = RADPS_TO_RPM / 0.0555f;
	struct test_motor_data *steer = test_motor_data(STEER_MOTOR_DEV);
	struct test_motor_data *drive = test_motor_data(STEER_DRIVE_DEV);

	test_motor_set_status(STEER_MOTOR_DEV, steer_sign > 0 ? 185.0f : 175.0f, 0);
	wheel_set_speed(wheel, 1, 30);
	assert_float_close(steer->last_setpoint.angle, steer_sign * 215.0f);
	assert_float_close(drive->last_setpoint.rpm, drive_sign * rpm);
	assert_float_close(wheel_get_target(wheel)->speed, 1);
	assert_float_close(wheel_get_target(wheel)->angle, 215);
	check_front_feedback(wheel, 30, 1);

	/* A 120 degree change takes the shorter path with reversed drive. */
	wheel_set_speed(wheel, 1, 150);
	assert_float_close(steer->last_setpoint.angle, steer_sign * 155.0f);
	assert_float_close(drive->last_setpoint.rpm, -drive_sign * rpm);
	check_front_feedback(wheel, 330, -1);

	wheel_set_speed(wheel, -1, -30);
	assert_float_close(steer->last_setpoint.angle, steer_sign * 155.0f);
	assert_float_close(drive->last_setpoint.rpm, -drive_sign * rpm);
	check_front_feedback(wheel, 330, -1);

	zassert_ok(wheel_set_static(wheel, 10));
	assert_float_close(steer->last_setpoint.angle, steer_sign * 195.0f);
	assert_float_close(wheel_get_target(wheel)->speed, 0);
}

ZTEST(ares_native_sim_wheel_chassis, test_front_no_inversion)
{
	check_front_directions(DEVICE_DT_GET(DT_NODELABEL(front_normal)), 1, 1);
}

ZTEST(ares_native_sim_wheel_chassis, test_front_inverse_wheel)
{
	check_front_directions(DEVICE_DT_GET(DT_NODELABEL(front_drive)), 1, -1);
}

ZTEST(ares_native_sim_wheel_chassis, test_front_inverse_steer)
{
	check_front_directions(DEVICE_DT_GET(DT_NODELABEL(front_steer)), -1, 1);
}

ZTEST(ares_native_sim_wheel_chassis, test_front_inverse_both)
{
	check_front_directions(DEVICE_DT_GET(DT_NODELABEL(front_both)), -1, -1);
}

ZTEST(ares_native_sim_wheel_chassis, test_continuous_inverted_history)
{
	const struct device *wheel = DEVICE_DT_GET(DT_NODELABEL(front_continuous));
	struct test_motor_data *steer = test_motor_data(STEER_MOTOR_DEV);

	/* The target history stays in the logical frame when crossing zero. */
	wheel_set_speed(wheel, 1, 150);
	assert_float_close(steer->last_setpoint.angle, 25);
	check_front_feedback(wheel, 150, 1);
	wheel_set_speed(wheel, 1, 210);
	assert_float_close(steer->last_setpoint.angle, -35);
	check_front_feedback(wheel, 210, 1);
	zassert_ok(wheel_set_static(wheel, 270));
	assert_float_close(steer->last_setpoint.angle, -95);
}

ZTEST(ares_native_sim_wheel_chassis, test_single_turn_reversal_boundaries)
{
	const float angles[] = {89, 90, 269, 270, -89, -90, -269, -270};
	const bool reverse[] = {false, true, true, false, false, true, true, false};
	struct test_motor_data *drive = test_motor_data(STEER_DRIVE_DEV);

	for (size_t i = 0; i < ARRAY_SIZE(angles); i++) {
		float expected = reverse[i] ? -180.0f : 0.0f;

		test_motor_set_status(STEER_MOTOR_DEV, angles[i], 0);
		wheel_set_speed(STEER_DEV, 1.0f, 0);
		assert_float_close(wheel_get_target(STEER_DEV)->angle, expected);
		assert_float_close(drive->last_setpoint.rpm,
				   reverse[i] ? -EXPECTED_RPM_1MPS_R01 : EXPECTED_RPM_1MPS_R01);
		wheel_set_static(STEER_DEV, 0);
		assert_float_close(wheel_get_target(STEER_DEV)->angle, expected);
	}
}

ZTEST(ares_native_sim_wheel_chassis, test_continuous_steering_ties_and_wrap)
{
	const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(continuous));
	struct test_motor_data *drive = test_motor_data(STEER_DRIVE_DEV);

	wheel_set_speed(dev, 1, 90);
	assert_float_close(wheel_get_target(dev)->angle, 90);
	assert_float_close(drive->last_setpoint.rpm, EXPECTED_RPM_1MPS_R01);
	wheel_set_speed(dev, 1, 0);
	assert_float_close(wheel_get_target(dev)->angle, 0);
	wheel_set_speed(dev, 1, 170);
	assert_float_close(wheel_get_target(dev)->angle, -10);
	assert_float_close(drive->last_setpoint.rpm, -EXPECTED_RPM_1MPS_R01);
	wheel_set_static(dev, 5);
	assert_float_close(wheel_get_target(dev)->angle, 5);
}

ZTEST(ares_native_sim_wheel_chassis, test_steerwheel_short_path_stop_and_disable)
{
	test_motor_reset(STEER_MOTOR_DEV);
	test_motor_reset(STEER_DRIVE_DEV);
	test_motor_set_status(STEER_MOTOR_DEV, 120.0f, 0.0f);
	test_motor_set_status(STEER_DRIVE_DEV, 0.0f, 0.0f);

	wheel_set_speed(STEER_DEV, 1.0f, 0.0f);

	struct test_motor_data *steer = test_motor_data(STEER_MOTOR_DEV);
	struct test_motor_data *drive = test_motor_data(STEER_DRIVE_DEV);
	wheel_status_t *target = wheel_get_target(STEER_DEV);

	assert_float_close(target->speed, 1.0f);
	assert_float_close(target->angle, -180.0f);
	assert_float_close(steer->last_setpoint.angle, -180.0f);
	assert_float_close(drive->last_setpoint.rpm, -EXPECTED_RPM_1MPS_R01);

	/* The short-path reversal changes the target only. */
	assert_float_close(wheel_get_speed(STEER_DEV)->angle, 120.0f);

	wheel_set_speed(STEER_DEV, 0.0f, 30.0f);

	target = wheel_get_target(STEER_DEV);
	assert_float_close(target->speed, 0.0f);
	assert_float_close(drive->last_setpoint.rpm, 0.0f);

	wheel_disable(STEER_DEV);

	zassert_equal(steer->last_setpoint.target, MOTOR_TARGET_TORQUE);
	zassert_equal(drive->last_setpoint.target, MOTOR_TARGET_TORQUE);
	assert_float_close(steer->last_setpoint.torque, 0.0f);
	assert_float_close(drive->last_setpoint.torque, 0.0f);
}

ZTEST(ares_native_sim_wheel_chassis, test_chassis_public_commands_and_resolve)
{
	chassis_data_t *data = CHASSIS_DEV->data;
	const chassis_cfg_t *cfg = CHASSIS_DEV->config;
	const struct device *wheels[] = {
		CHASSIS_WHEEL0_DEV,
		CHASSIS_WHEEL1_DEV,
		CHASSIS_WHEEL2_DEV,
		CHASSIS_WHEEL3_DEV,
	};

	const chassis_status_t *status = chassis_get_status(CHASSIS_DEV);

	assert_float_close(status->speedX, 0.0f);
	assert_float_close(status->speedY, 0.0f);
	assert_float_close(status->gyro, 0.0f);
	chassis_set_speed(CHASSIS_DEV, 1.25f, -0.5f);
	assert_float_close(data->target_status.speedX, 0.5f);
	assert_float_close(data->target_status.speedY, 1.25f);

	chassis_set_gyro(CHASSIS_DEV, 2.5f);
	assert_float_close(data->target_status.gyro, 2.5f);
	zassert_false(data->angleControl);

	chassis_set_angle(CHASSIS_DEV, 45.0f);
	assert_float_close(data->target_status.angle, 45.0f);
	zassert_true(data->angleControl);

	for (size_t i = 0; i < ARRAY_SIZE(wheels); i++) {
		test_wheel_reset(wheels[i]);
	}

	data->static_angle = false;
	data->track_angle = false;
	data->set_status.speedX = 1.0f;
	data->set_status.speedY = 0.0f;
	data->set_status.gyro = 0.0f;

	cchassis_resolve(data, cfg);

	for (size_t i = 0; i < ARRAY_SIZE(wheels); i++) {
		struct test_wheel_data *wheel = test_wheel_data(wheels[i]);

		zassert_equal(wheel->set_speed_count, 1);
		assert_float_close(wheel->last_speed, 1.0f);
		assert_float_close(wheel->last_angle, 90.0f);
	}
}

ZTEST(ares_native_sim_wheel_chassis, test_chassis_static_mode_uses_wheel_static_angles)
{
	chassis_data_t *data = CHASSIS_DEV->data;
	const chassis_cfg_t *cfg = CHASSIS_DEV->config;
	const struct device *wheels[] = {
		CHASSIS_WHEEL0_DEV,
		CHASSIS_WHEEL1_DEV,
		CHASSIS_WHEEL2_DEV,
		CHASSIS_WHEEL3_DEV,
	};
	const float expected_angles[] = {
		45.0f,
		135.0f,
		225.0f,
		-45.0f,
	};

	for (size_t i = 0; i < ARRAY_SIZE(wheels); i++) {
		test_wheel_reset(wheels[i]);
	}

	data->static_angle = true;
	data->set_status.speedX = 0.0f;
	data->set_status.speedY = 0.0f;
	data->set_status.gyro = 0.0f;

	cchassis_resolve(data, cfg);

	for (size_t i = 0; i < ARRAY_SIZE(wheels); i++) {
		struct test_wheel_data *wheel = test_wheel_data(wheels[i]);

		zassert_equal(wheel->set_static_count, 1);
		zassert_equal(wheel->set_speed_count, 0);
		assert_float_close(wheel->last_static_angle, expected_angles[i]);
	}
}

ZTEST_SUITE(ares_native_sim_wheel_chassis, NULL, NULL, NULL, NULL, NULL);
