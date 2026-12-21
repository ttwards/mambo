/*
 * Copyright (c) 2024 ttwards <12411711@mail.sustech.edu.cn>
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/chassis.h>
#include <zephyr/drivers/pid.h>
#include <zephyr/drivers/wheel.h>
#include <zephyr/logging/log.h>
#include "chassis.h"
#include "zephyr/kernel.h"
#include <arm_math.h>
#include "zephyr/kernel/thread.h"
#include "zephyr/sys/time_units.h"
#include <zephyr/sys/util.h>
#include "zephyr/toolchain.h"
#include <math.h>

#define DT_DRV_COMPAT ares_chassis

#define RAD2DEG(x) 57.2957795131f * x

LOG_MODULE_REGISTER(chassis, CONFIG_MOTOR_LOG_LEVEL);

#ifndef M_PI_4
#define M_PI_4 0.78539816339744830962f
#define M_PI_2 1.57079632679489661923f
#endif

void chassis_timer_cb(struct k_timer *timer);

#if IS_ENABLED(CONFIG_CHASSIS_LATENCY_TRACE)
#define CHASSIS_TRACE_LOG_WINDOW_MS CONFIG_CHASSIS_LATENCY_TRACE_LOG_INTERVAL_MS

static uint32_t chassis_uptime_us(void)
{
	return k_cyc_to_us_floor32(k_cycle_get_32());
}

static void chassis_note_target_update(chassis_data_t *data)
{
	data->target_update_us = chassis_uptime_us();
}

static void chassis_trace_sample(chassis_data_t *data, uint32_t cmd_age_us, uint32_t wakeup_us,
				 uint32_t resolve_us)
{
	uint32_t now_ms = k_uptime_get_32();

	data->trace_samples++;
	data->trace_cmd_age_sum_us += cmd_age_us;
	data->trace_cmd_age_max_us = MAX(data->trace_cmd_age_max_us, cmd_age_us);
	data->trace_wakeup_sum_us += wakeup_us;
	data->trace_wakeup_max_us = MAX(data->trace_wakeup_max_us, wakeup_us);
	data->trace_resolve_sum_us += resolve_us;
	data->trace_resolve_max_us = MAX(data->trace_resolve_max_us, resolve_us);

	if ((data->trace_last_log_ms != 0U) &&
	    (now_ms - data->trace_last_log_ms < CHASSIS_TRACE_LOG_WINDOW_MS)) {
		return;
	}

	if (data->trace_samples != 0U) {
		LOG_INF("chassis trace: samples=%u cmd_age avg/max=%u/%u us "
			"wakeup avg/max=%u/%u us resolve avg/max=%u/%u us",
			data->trace_samples, data->trace_cmd_age_sum_us / data->trace_samples,
			data->trace_cmd_age_max_us, data->trace_wakeup_sum_us / data->trace_samples,
			data->trace_wakeup_max_us, data->trace_resolve_sum_us / data->trace_samples,
			data->trace_resolve_max_us);
	}

	data->trace_last_log_ms = now_ms;
	data->trace_samples = 0U;
	data->trace_cmd_age_sum_us = 0U;
	data->trace_cmd_age_max_us = 0U;
	data->trace_wakeup_sum_us = 0U;
	data->trace_wakeup_max_us = 0U;
	data->trace_resolve_sum_us = 0U;
	data->trace_resolve_max_us = 0U;
}
#else
static void chassis_note_target_update(chassis_data_t *data)
{
	ARG_UNUSED(data);
}
#endif

// struct k_thread chassis_thread_data;
// K_THREAD_STACK_DEFINE(chassis_stack_area, CHASSIS_STACK_SIZE);

K_TIMER_DEFINE(chassis_timer, chassis_timer_cb, NULL);

/* The control thread is bound to instance 0. Compile only its solver. */
#define CHASSIS_OFFSET MAMBO_URDF_HAS(DT_DRV_INST(0), offset_geometry)
#if CHASSIS_OFFSET
#include "offset.h"
#else
static void chassis_update_feedback(chassis_data_t *data, const chassis_cfg_t *cfg)
{
	float twist[3] = {0};

	for (size_t i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
		const wheel_status_t *wheel = wheel_get_speed(cfg->wheels[i]);

		if (!wheel || !isfinite(wheel->speed) || !isfinite(wheel->angle)) {
			twist[0] = twist[1] = twist[2] = NAN;
			break;
		}

		float angle = wheel->angle * (PI / 180.0f);
		float c = wheel->speed * cosf(angle);
		float s = wheel->speed * sinf(angle);

		for (size_t r = 0; r < ARRAY_SIZE(twist); r++) {
			twist[r] +=
				cfg->rolling_fk[r][2 * i] * c + cfg->rolling_fk[r][2 * i + 1] * s;
		}
	}

	data->chassis_status.speedX = twist[0];
	data->chassis_status.speedY = twist[1];
	data->chassis_status.gyro = twist[2];
}
#endif

int cchassis_init(const struct device *dev)
{
	chassis_data_t *data = dev->data;
	const chassis_cfg_t *cfg = dev->config;
	for (int idx = 0; idx < CHASSIS_WHEEL_COUNT; idx++) {
		float arc = 0.0f;
		arm_atan2_f32(cfg->pos_Y_offset[idx], cfg->pos_X_offset[idx], &arc);

		data->angle_to_center[idx] = -RAD2DEG(arc) + 90.0f;
#if CHASSIS_OFFSET
		const struct offset_geometry *g = &geometry[idx];

		data->angle_to_center[idx] =
			g->axis * (-data->angle_to_center[idx] - RAD2DEG(atan2f(g->ty0, g->tx0)));
#endif
		arm_sqrt_f32(cfg->pos_X_offset[idx] * cfg->pos_X_offset[idx] +
				     cfg->pos_Y_offset[idx] * cfg->pos_Y_offset[idx],
			     &data->distance_to_center[idx]);
	}
	if (CHASSIS_OFFSET || cfg->rolling_fk) {
		data->chassis_status.speedX = NAN;
		data->chassis_status.speedY = NAN;
		data->chassis_status.gyro = NAN;
	}
	data->currTime = k_cycle_get_32();
	data->prevTime = data->currTime - 100;

	// k_thread_create(&chassis_thread_data, chassis_stack_area,
	// 		K_THREAD_STACK_SIZEOF(chassis_stack_area), chassis_thread, (void *)dev,
	// 		NULL, NULL, -2, 0, K_NO_WAIT);
	k_timer_user_data_set(&chassis_timer, (void *)dev);
	k_timer_start(&chassis_timer, K_MSEC(100), K_MSEC(8));
	return 0;
}

void cchassis_set_angle(const struct device *dev, float angle)
{
	chassis_data_t *data = dev->data;
	data->target_status.angle = angle;
	data->angleControl = true;
	chassis_note_target_update(data);
}

void cchassis_set_speed(const struct device *dev, float x_speed, float y_speed)
{
	chassis_data_t *data = dev->data;

	/*
	 * Public chassis API uses the robot frame: +X forward, +Y left.
	 * The steerwheel solver below uses +X right, +Y forward.
	 */
	data->target_status.speedX = -y_speed;
	data->target_status.speedY = x_speed;
	chassis_note_target_update(data);
}

void cchassis_set_gyro(const struct device *dev, float gyro)
{
	chassis_data_t *data = dev->data;
	data->target_status.gyro = gyro;
	data->angleControl = false;
	chassis_note_target_update(data);
}

int cchassis_set_static(const struct device *dev, bool static_angle)
{
	chassis_data_t *data = dev->data;
	data->static_angle = static_angle;
	data->target_status.speedX = 0;
	data->target_status.speedY = 0;
	chassis_note_target_update(data);
	if (fabsf(data->set_status.speedX) > 0.08f || fabsf(data->set_status.speedY) > 0.08f) {
		return -EBUSY;
	}
	return 0;
}

chassis_status_t *cchassis_get_status(const struct device *dev)
{
	chassis_data_t *data = dev->data;
	return &data->chassis_status;
}

void cchassis_resolve(chassis_data_t *data, const chassis_cfg_t *cfg)
{
#if CHASSIS_OFFSET
	struct offset_sample samples[CHASSIS_WHEEL_COUNT];

	if (!offset_feedback(cfg, &data->chassis_status, samples)) {
		data->chassis_status.speedX = data->chassis_status.speedY =
			data->chassis_status.gyro = NAN;
		for (int i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
			wheel_set_speed(cfg->wheels[i], 0, 0);
		}
		return;
	}
#endif

	for (int idx = 0; idx < CHASSIS_WHEEL_COUNT; idx++) {

		float rollSpeedX = -cfg->pos_Y_offset[idx] * data->set_status.gyro;
		float rollSpeedY = cfg->pos_X_offset[idx] * data->set_status.gyro;
		float speedX, speedY;
		if (data->static_angle &&
		    (data->set_status.speedX * data->set_status.speedX +
		     data->set_status.speedY * data->set_status.speedY) < 0.000001f) {
			int err = wheel_set_static(cfg->wheels[idx], data->angle_to_center[idx]);
			if (err < 0) {
				wheel_set_speed(cfg->wheels[idx], 0, data->angle_to_center[idx]);
			}
			continue;
		}
		if (!data->track_angle) {
			speedX = rollSpeedX + data->set_status.speedX;
			speedY = rollSpeedY + data->set_status.speedY;
		} else {
			// 将角度转换为弧度
			float radians = -data->chassis_sensor_data.Yaw * PI / 180.0f;
			// 计算旋转后的新速度
			speedX = data->set_status.speedX * cosf(radians) -
				 data->set_status.speedY * sinf(radians) + rollSpeedX;
			speedY = data->set_status.speedX * sinf(radians) +
				 data->set_status.speedY * cosf(radians) + rollSpeedY;
		}
#if CHASSIS_OFFSET
		/* Convert right/forward pivot velocity to the URDF body frame. */
		offset_command(cfg->wheels[idx], &geometry[idx], &samples[idx], speedY, -speedX,
			       data->set_status.gyro);
#else
		float steerwheel_speed;
		arm_sqrt_f32(speedX * speedX + speedY * speedY, &steerwheel_speed);
		float steerwheel_angle = 0;
		arm_atan2_f32(speedY, speedX, &steerwheel_angle);

		steerwheel_angle = -RAD2DEG(steerwheel_angle) + 90.0f;

		wheel_set_speed(cfg->wheels[idx], steerwheel_speed, steerwheel_angle);
#endif
	}
}

K_SEM_DEFINE(chassis_sem, 0, 1);
void chassis_timer_cb(struct k_timer *timer)
{
	const struct device *dev = (const struct device *)k_timer_user_data_get(timer);
	chassis_data_t *data = dev->data;
	if (data->enabled) {
#if IS_ENABLED(CONFIG_CHASSIS_LATENCY_TRACE)
		data->timer_signal_us = chassis_uptime_us();
#endif
		k_sem_give(&chassis_sem);
	}
}

void chassis_thread_entry(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	k_thread_name_set(k_current_get(), "chassis");

	const struct device *dev = (const struct device *)arg1;
	if (dev == NULL) {
		return;
	}

	chassis_data_t *data = dev->data;
	const chassis_cfg_t *cfg = dev->config;

	while (!data->enabled) {
		for (int i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
			wheel_set_static(cfg->wheels[i], 90.0f);
		}
	}

	while (1) {
		k_sem_take(&chassis_sem, K_FOREVER);
#if IS_ENABLED(CONFIG_CHASSIS_LATENCY_TRACE)
		uint32_t thread_start_us = chassis_uptime_us();
		uint32_t cmd_age_us = data->target_update_us != 0U
					      ? thread_start_us - data->target_update_us
					      : 0U;
		uint32_t wakeup_us =
			data->timer_signal_us != 0U ? thread_start_us - data->timer_signal_us : 0U;
#endif

		data->prevTime = data->currTime;
		data->currTime = k_cycle_get_32();

		// LOG_INF("Yaw: %f, targetYaw: %f, delta_Yaw: %f\n", data->currentYaw,
		// data->target_status.angle,
		//        delta_Yaw);
		if ((data->chassis_sensor_data.accel[2] - 9.8f) > 0.4f) {
			// We are in the air
		}
		int32_t deltaTimeUs = k_cyc_to_us_floor32(data->currTime - data->prevTime);
		float error = 0;

		if (!isnan(data->chassis_sensor_data.Yaw) && data->angleControl) {
			float delta_Yaw = data->chassis_sensor_data.Yaw - data->target_status.angle;
			delta_Yaw = fmodf(delta_Yaw, 360.0f);
			if (delta_Yaw > 180) {
				delta_Yaw -= 360.0f;
			} else if (delta_Yaw < -180) {
				delta_Yaw += 360.0f;
			}
			if (fabsf(delta_Yaw) > 0.8f) {
				error = delta_Yaw;
			}
		}

		float delta_speed_X = data->target_status.speedX - data->set_status.speedX;
		float delta_speed_Y = data->target_status.speedY - data->set_status.speedY;
		float deltaTime = (float)deltaTimeUs * 0.000001f;

		if (deltaTime > 1e-6f) {
			// Calculate ground acceleration, including centripetal acceleration,
			// expressed in chassis frame
			float ax_d = delta_speed_X / deltaTime; // desired linear acceleration x
			float ay_d = delta_speed_Y / deltaTime; // desired linear acceleration y

			float ax_total, ay_total;

			if (data->track_angle) {
				// When track_angle is true, speeds and accelerations are in the
				// ground frame.
				ax_total = ax_d;
				ay_total = ay_d;
			} else {
				// When track_angle is false, speeds are in the chassis frame.
				// To get the total acceleration in the ground frame (expressed in
				// chassis coords), we must add the centripetal acceleration.
				float vx = data->set_status.speedX;
				float vy = data->set_status.speedY;
				float omega = data->target_status.gyro;

				// Centripetal acceleration component: a_c = omega x v
				float ax_c = -omega * vy;
				float ay_c = omega * vx;

				// Total ground acceleration (in chassis frame)
				ax_total = ax_d + ax_c;
				ay_total = ay_d + ay_c;
			}

			float a_total_mag;
			arm_sqrt_f32(ax_total * ax_total + ay_total * ay_total, &a_total_mag);

			if (a_total_mag > cfg->max_lin_accel) {
				float scale = cfg->max_lin_accel / a_total_mag;
				if (data->track_angle) {
					ax_d *= scale;
					ay_d *= scale;
				} else {
					// The new limited total acceleration
					ax_total *= scale;
					ay_total *= scale;

					// We can only control the linear acceleration part (ax_d,
					// ay_d), so we subtract the centripetal part to find the
					// new ax_d and ay_d.
					float vx = data->set_status.speedX;
					float vy = data->set_status.speedY;
					float omega = data->target_status.gyro;
					float ax_c = -omega * vy;
					float ay_c = omega * vx;
					ax_d = ax_total - ax_c;
					ay_d = ay_total - ay_c;
				}

				// Update delta_speed
				delta_speed_X = ax_d * deltaTime;
				delta_speed_Y = ay_d * deltaTime;
			}
		}

		data->set_status.speedX += delta_speed_X;
		data->set_status.speedY += delta_speed_Y;

		if (!data->angleControl) {
			data->set_status.gyro = data->target_status.gyro;
		} else {
			data->set_status.gyro = pid_calc_in(cfg->angle_pid, error, deltaTimeUs);
		}

		data->set_status.gyro = data->set_status.gyro > cfg->max_gyro ? cfg->max_gyro
					: data->set_status.gyro < -cfg->max_gyro
						? -cfg->max_gyro
						: data->set_status.gyro;

#if IS_ENABLED(CONFIG_CHASSIS_LATENCY_TRACE)
		uint32_t resolve_start_us = chassis_uptime_us();

		cchassis_resolve(data, cfg);
		chassis_trace_sample(data, cmd_age_us, wakeup_us,
				     chassis_uptime_us() - resolve_start_us);
#else
		cchassis_resolve(data, cfg);
#endif
#if !CHASSIS_OFFSET
		if (cfg->rolling_fk) {
			chassis_update_feedback(data, cfg);
		}
#endif
	}
}

K_THREAD_DEFINE(chassis_thread, CHASSIS_STACK_SIZE, chassis_thread_entry,
		DEVICE_DT_GET(DT_DRV_INST(0)), NULL, NULL, 1, 0, 0);

struct chassis_driver_api chassis_driver_api = {
	.set_angle = cchassis_set_angle,
	.set_speed = cchassis_set_speed,
	.set_gyro = cchassis_set_gyro,
	.get_status = cchassis_get_status,
	.set_static = cchassis_set_static,
};

DT_INST_FOREACH_STATUS_OKAY(CHASSIS_INIT)
