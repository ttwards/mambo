/*
 * Copyright (c) 2025 ttwards <12411711@mail.sustech.edu.cn>
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef STEERWHEEL_C
#define STEERWHEEL_C

#include <math.h>
#include <stdint.h>
#include <string.h>
#include <sys/types.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/wheel.h>
#include <zephyr/drivers/motor.h>
#include "steerwheel.h"

#ifdef CONFIG_MAMBO_URDF
#include <mambo/urdf.h>
#define HAS_OFFSET(node) || MAMBO_URDF_HAS(node, wheel_offset)
#if 0 DT_FOREACH_STATUS_OKAY(ares_steerwheel, HAS_OFFSET)
#define STEERWHEEL_OFFSET 1
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PI
#define PI 3.14159265358f
#endif

#define STEERWHEEL_STOP_SPEED_EPS 1.0e-4f

typedef struct {
	wheel_cfg_t common;

	float steer_sign;
	float wheel_sign;
	bool multi_turn;
	const struct device *steer_motor;
	const struct device *wheel_motor;
} steerwheel_cfg_t;

typedef struct {
	wheel_status_t status;
	wheel_status_t target;
} steerwheel_data_t;

/* Select the same steering target for driving and static alignment.
 * Return true when the shorter path requires reversing the drive.
 */
static bool steerwheel_select_target(const steerwheel_cfg_t *cfg, wheel_status_t *target,
				     float angle)
{
	float desired = fmodf(angle + cfg->common.angle_offset, 360.0f);

	if (!cfg->multi_turn) {
		float current = cfg->steer_sign * motor_get_angle(cfg->steer_motor);
		/* A reversed encoder and the target can straddle a full turn. */
		float delta = fabsf(fmodf(current - desired, 360.0f));
		bool reverse = delta >= 90.0f && delta < 270.0f;

		target->angle = reverse ? desired - 180.0f : desired;
		return reverse;
	}

	/* Continuous steering tracks the previous target and keeps a 90 degree tie. */
	float previous = fmodf(target->angle, 360.0f);
	float diff = fmodf(desired + 360.0f, 360.0f) - fmodf(previous + 360.0f, 360.0f);

	if (diff > 180.0f) {
		diff -= 360.0f;
	} else if (diff < -180.0f) {
		diff += 360.0f;
	}
	bool reverse = fabsf(diff) > 90.0f;

	if (reverse) {
		diff += diff > 0 ? -180.0f : 180.0f;
	}
	target->angle += diff;
	return reverse;
}

static inline void steerwheel_set_speed(const struct device *dev, float speed, float angle)
{
	steerwheel_data_t *data = dev->data;
	const steerwheel_cfg_t *cfg = dev->config;

	if (fabsf(speed) < STEERWHEEL_STOP_SPEED_EPS) {
		data->target.speed = 0.0f;
		motor_set_speed(cfg->wheel_motor, 0.0f);
		return;
	}

	data->target.speed = speed;
	bool reverse = steerwheel_select_target(cfg, &data->target, angle);
	float rpm = RADPS_TO_RPM * speed / cfg->common.wheel_radius;

	motor_set_angle(cfg->steer_motor, cfg->steer_sign * data->target.angle);
	motor_set_speed(cfg->wheel_motor, cfg->wheel_sign * (reverse ? -rpm : rpm));
}

static inline int steerwheel_set_static(const struct device *dev, float angle)
{
	steerwheel_data_t *data = dev->data;
	const steerwheel_cfg_t *cfg = dev->config;

	data->target.speed = 0.0f;
	steerwheel_select_target(cfg, &data->target, angle);
	motor_control(cfg->wheel_motor, SET_ZERO);
	motor_set_angle(cfg->steer_motor, cfg->steer_sign * data->target.angle);
	return motor_set_angle(cfg->wheel_motor, 0);
}

static __always_inline bool read_feedback(const struct device *dev, wheel_status_t *status,
					  float *rate)
{
	const steerwheel_cfg_t *cfg = dev->config;

	motor_status_t drive, steer;

	if (motor_get(cfg->wheel_motor, &drive) || motor_get(cfg->steer_motor, &steer) ||
	    !drive.online || !steer.online) {
		return false;
	}

	if (rate) {
		*rate = cfg->steer_sign * RPM2RADPS(steer.rpm);
	}
	float rpm = cfg->wheel_sign * drive.rpm;
	float angle = cfg->steer_sign * steer.angle;

	/* A short-path command may reverse the drive. Never fold that into feedback. */
	angle = fmodf(angle - cfg->common.angle_offset, 360.0f);
	status->angle = angle < 0.0f ? angle + 360.0f : angle;
	status->speed = RPM2RADPS(rpm) * cfg->common.wheel_radius;
	return true;
}

static inline wheel_status_t *steerwheel_get_speed(const struct device *dev)
{
	steerwheel_data_t *data = dev->data;

	return read_feedback(dev, &data->status, NULL) ? &data->status : NULL;
}

#ifdef STEERWHEEL_OFFSET
bool steerwheel_read_motion(const struct device *dev, wheel_status_t *status, float *rate_rad_s)
{
	return read_feedback(dev, status, rate_rad_s);
}

/* Flipping the fork by 180 degrees moves an offset wheel. The chassis has
 * already selected the physical branch and the matching signed speed.
 */
void steerwheel_set_resolved(const struct device *dev, float speed, float angle_deg)
{
	const steerwheel_cfg_t *cfg = dev->config;
	steerwheel_data_t *data = dev->data;
	float desired = fmodf(angle_deg + cfg->common.angle_offset, 360.0f);

	if (cfg->multi_turn) {
		float prev = data->target.angle;

		desired = prev + remainderf(desired - prev, 360.0f);
	}
	data->target.angle = desired;
	data->target.speed = speed;
	motor_set_angle(cfg->steer_motor, cfg->steer_sign * desired);
	motor_set_speed(cfg->wheel_motor,
			cfg->wheel_sign * speed * RADPS_TO_RPM / cfg->common.wheel_radius);
}
#endif

static inline wheel_status_t *steerwheel_get_target(const struct device *dev)
{
	steerwheel_data_t *data = dev->data;
	return &data->target;
}

static inline void steerwheel_disable(const struct device *dev)
{
	const steerwheel_cfg_t *cfg = dev->config;
	motor_set_torque(cfg->steer_motor, 0);
	motor_set_torque(cfg->wheel_motor, 0);
}

struct wheel_driver_api steerwheel_driver_api = {
	.wheel_set_speed = steerwheel_set_speed,
	.wheel_set_static = steerwheel_set_static,
	.wheel_get_speed = steerwheel_get_speed,
	.wheel_get_target = steerwheel_get_target,
	.wheel_disable = steerwheel_disable,
};

#define STEERWHEEL_DEVICE_DT_DEFINE(node_id, init_fn, pm, data, config, level, prio, api, ...)     \
	DEVICE_DT_DEFINE(node_id, init_fn, pm, data, config, level, prio, api, __VA_ARGS__)

#define DT_DRV_COMPAT ares_steerwheel

#define STEERWHEEL_DEVICE_DEFINE(inst)                                                             \
	static steerwheel_data_t steerwheel_data_##inst = {                                        \
		.status = {.speed = 0.0f, .angle = 0.0f, .restricted = true},                      \
		.target = {.speed = 0.0f, .angle = 0.0f, .restricted = true},                      \
	};                                                                                         \
	static const steerwheel_cfg_t steerwheel_cfg_##inst = {                                    \
		.common = DT_WHEEL_CONFIG_GET(inst),                                               \
		.steer_motor = DEVICE_DT_GET(DT_PROP(DT_DRV_INST(inst), steer_motor)),             \
		.wheel_motor = DEVICE_DT_GET(DT_PROP(DT_DRV_INST(inst), wheel_motor)),             \
		.steer_sign = DT_INST_PROP(inst, inverse_steer) ? -1.0f : 1.0f,                    \
		.wheel_sign = DT_INST_PROP(inst, inverse_wheel) ? -1.0f : 1.0f,                    \
		.multi_turn = DT_PROP(DT_DRV_INST(inst), multi_turn),                              \
	};                                                                                         \
	STEERWHEEL_DEVICE_DT_DEFINE(DT_DRV_INST(inst), NULL, NULL, &steerwheel_data_##inst,        \
				    &steerwheel_cfg_##inst, POST_KERNEL, 90,                       \
				    &steerwheel_driver_api);

DT_INST_FOREACH_STATUS_OKAY(STEERWHEEL_DEVICE_DEFINE)

#ifdef __cplusplus
}
#endif

#endif // STEERWHEEL_C
