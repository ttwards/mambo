/*
 * Copyright (c) 2024 ttwards <12411711@mail.sustech.edu.cn>
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "motor_dji.h"
#include <zephyr/syscalls/can.h>
#include "zephyr/device.h"
#include "zephyr/devicetree.h"
#include "zephyr/drivers/can.h"
#include "zephyr/drivers/motor.h"
#include "zephyr/spinlock.h"
#include "zephyr/sys/util.h"
#include "zephyr/toolchain.h"
#include <errno.h>
#include <string.h>
#include <math.h>
#include <soc.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/types.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/time_units.h>
#include "../common/common.h"
#include "../common/motor_link.h"
#include "../common/motor_can_sched.h"

#define DT_DRV_COMPAT dji_motor

LOG_MODULE_REGISTER(motor_dji, CONFIG_MOTOR_LOG_LEVEL);

const struct device *motor_devices[] = {DT_INST_FOREACH_STATUS_OKAY(DJI_DEVICE_POINTER)};

#define CTRL_STRUCT_DATA(i, _)                                                                     \
	{                                                                                          \
		.can_dev = NULL,                                                                   \
		.flags = 0,                                                                        \
		.full = {false},                                                                   \
		.mask = {0},                                                                       \
		.mapping =                                                                         \
			{                                                                          \
				{-1, -1, -1, -1},                                                  \
				{-1, -1, -1, -1},                                                  \
				{-1, -1, -1, -1},                                                  \
				{-1, -1, -1, -1},                                                  \
				{-1, -1, -1, -1},                                                  \
				{-1, -1, -1, -1},                                                  \
				{-1, -1, -1, -1},                                                  \
				{-1, -1, -1, -1},                                                  \
			},                                                                         \
	}

static int frameID_to_index(int tx_id)
{
	if (tx_id == 0x200) {
		return 0;
	} else if (tx_id == 0x1FF) {
		return 1;
	} else if (tx_id == 0x1FE) {
		return 2;
	} else if (tx_id == 0x2FE) {
		return 3;
	} else if (tx_id == 0x2FF) {
		return 4;
	} else if (tx_id == 0x300) {
		return 5;
	} else if (tx_id == 0x3FE) {
		return 6;
	} else if (tx_id == 0x4FE) {
		return 7;
	}
	return -1; // Return a default value if no match is found
}

static int index_to_frameID(int frames_id)
{
	if (frames_id == 0) {
		return 0x200;
	} else if (frames_id == 1) {
		return 0x1FF;
	} else if (frames_id == 2) {
		return 0x1FE;
	} else if (frames_id == 3) {
		return 0x2FE;
	} else if (frames_id == 4) {
		return 0x2FF;
	} else if (frames_id == 5) {
		return 0x300;
	} else if (frames_id == 6) {
		return 0x3FE;
	} else if (frames_id == 7) {
		return 0x4FE;
	}
	return -1;
}

/**
 * @brief 将 float 类型转换为 int16_t，包含溢出处理和四舍五入。
 *
 * @param value 要转换的浮点数。
 * @return 转换后的 int16_t 值。
 */
static int16_t to16t(float value)
{
	// 溢出处理
	if (value > INT16_MAX) {
		return INT16_MAX;
	} else if (value < INT16_MIN) {
		return INT16_MIN;
	} else {
		return (int16_t)value;
	}
}

struct motor_controller ctrl_structs[CONFIG_CAN_COUNT] = {
	LISTIFY(CONFIG_CAN_COUNT, CTRL_STRUCT_DATA, (, ))};

static struct motor_controller *dji_ctrl_for_can(const struct device *can_dev,
						 canbus_id_t *canbus_id)
{
	struct motor_controller *free_ctrl = NULL;
	canbus_id_t free_id = 0U;

	for (canbus_id_t i = 0; i < CONFIG_CAN_COUNT; i++) {
		if (ctrl_structs[i].can_dev == (struct device *)can_dev) {
			if (canbus_id != NULL) {
				*canbus_id = i;
			}
			return &ctrl_structs[i];
		}
		if ((ctrl_structs[i].can_dev == NULL) && (free_ctrl == NULL)) {
			free_ctrl = &ctrl_structs[i];
			free_id = i;
		}
	}

	if (free_ctrl == NULL) {
		return NULL;
	}

	free_ctrl->can_dev = (struct device *)can_dev;
	motor_can_sched_register_can(can_dev);
	if (canbus_id != NULL) {
		*canbus_id = free_id;
	}
	return free_ctrl;
}

static inline motor_id_t motor_id(const struct device *dev)
{
	const struct dji_motor_config *cfg = dev->config;
	return cfg->common.id - 1;
}

static void dji_set_control_mask(const struct device *dev, bool enabled)
{
	struct dji_motor_data *data = dev->data;
	const struct dji_motor_config *cfg = dev->config;
	int8_t frame_id = frameID_to_index(cfg->common.tx_id);
	uint8_t id;

	if (frame_id < 0 || data->ctrl_struct == NULL) {
		return;
	}

	if (cfg->follow &&
	    cfg->common.phy == ((const struct dji_motor_config *)cfg->follow->config)->common.phy) {
		id = motor_id(cfg->follow);
	} else {
		id = motor_id(dev);
	}

	if (enabled) {
		data->ctrl_struct->mask[frame_id] |= BIT(id);
	} else {
		data->ctrl_struct->mask[frame_id] &= ~BIT(id);
		data->ctrl_struct->flags &= ~BIT(id);
	}
}

void dji_speed_limit(const struct device *dev, float max_speed, float min_speed)
{
	struct dji_motor_data *data = dev->data;
	data->common.speed_limit[0] = min_speed;
	data->common.speed_limit[1] = max_speed;
}

void dji_torque_limit(const struct device *dev, float max_torque, float min_torque)
{
	struct dji_motor_data *data = dev->data;
	data->common.torque_limit[0] = min_torque;
	data->common.torque_limit[1] = max_torque;
}

int dji_set_speed(const struct device *dev, float speed_rpm)
{
	struct dji_motor_data *data = dev->data;

	if (speed_rpm > data->common.speed_limit[1]) {
		speed_rpm = data->common.speed_limit[1];
	} else if (speed_rpm < data->common.speed_limit[0]) {
		speed_rpm = data->common.speed_limit[0];
	}

	data->target_rpm = speed_rpm;

	return 0;
}

int dji_set_angle(const struct device *dev, float angle)
{
	struct dji_motor_data *data = dev->data;
	data->target_angle = angle;
	return 0;
}

int dji_set_torque(const struct device *dev, float torque)
{
	struct dji_motor_data *data = dev->data;

	if (torque > data->common.torque_limit[1]) {
		torque = data->common.torque_limit[1];
	} else if (torque < data->common.torque_limit[0]) {
		torque = data->common.torque_limit[0];
	}

	data->target_torque = torque;

	return 0;
}

static int dji_select_controller(const struct device *dev, enum motor_mode mode,
				 enum motor_target target)
{
	struct dji_motor_data *data = dev->data;

	if (mode == VO && target == MOTOR_TARGET_TORQUE) {
		data->current_mode_index = -1;
		data->common.mode = mode;
		data->common.target = target;
		data->common.controller_id = MOTOR_CONTROLLER_ID_AUTO;
		return 0;
	}
	if ((mode != PV || target != MOTOR_TARGET_POSITION) &&
	    (mode != VO || target != MOTOR_TARGET_SPEED)) {
		motor_stats_inc(MOTOR_STAT_UNSUPPORTED_MODE);
		return -ENOSYS;
	}
	if (data->common.controller_id == MOTOR_CONTROLLER_ID_AUTO) {
		motor_stats_inc(MOTOR_STAT_UNSUPPORTED_MODE);
		return -ENOSYS;
	}
	data->current_mode_index = -1;
	data->current_mode_index = data->common.controller_id;
	data->common.mode = mode;
	data->common.target = target;

	return 0;
}

int dji_set(const struct device *dev, motor_setpoint_t *status)
{
	struct dji_motor_data *data = dev->data;
	motor_controller_info_t controller = {0};
	int ret;

	if (status->target == MOTOR_TARGET_NONE) {
		goto limits_set;
	}

	if (!(status->mode == VO && status->target == MOTOR_TARGET_TORQUE &&
	      status->controller_select == MOTOR_CONTROLLER_DEFAULT)) {
		ret = motor_resolve_controller(dev, status, &controller);
		if (ret < 0) {
			motor_stats_inc(MOTOR_STAT_UNSUPPORTED_MODE);
			return ret;
		}
	}

	if (status->mode == PV && status->target == MOTOR_TARGET_POSITION) {
		dji_set_angle(dev, status->angle);
		data->target_torque_ff = status->torque;
	} else if (status->mode == VO && status->target == MOTOR_TARGET_SPEED) {
		dji_set_speed(dev, status->rpm);
		data->target_torque_ff = status->torque;
	} else if (status->mode == VO && status->target == MOTOR_TARGET_TORQUE) {
		dji_set_torque(dev, status->torque);
		data->target_torque_ff = 0;
	} else {
		motor_stats_inc(MOTOR_STAT_UNSUPPORTED_MODE);
		return -ENOSYS;
	}

	data->common.controller_id = status->controller_id;
	if (dji_select_controller(dev, status->mode, status->target) < 0) {
		return -ENOSYS;
	}
	data->common.mode = status->mode;
	data->common.target = status->target;

limits_set:
	if (status->speed_limit[0] < 0 || status->speed_limit[1] > 0) {
		dji_speed_limit(dev, status->speed_limit[1], status->speed_limit[0]);
	}
	if (status->torque_limit[0] < 0 || status->torque_limit[1] > 0) {
		dji_torque_limit(dev, status->torque_limit[1], status->torque_limit[0]);
	}

	return 0;
}

void dji_control(const struct device *dev, enum motor_cmd cmd)
{
	struct dji_motor_data *data = dev->data;
	const struct dji_motor_config *cfg = dev->config;

	struct can_frame frame;
	frame.id = cfg->common.tx_id;

	switch (cmd) {
	case ENABLE_MOTOR:
		motor_link_request_enable(&data->common.link);
		dji_set_control_mask(dev, true);
		break;
	case DISABLE_MOTOR:
		motor_link_request_disable(&data->common.link);
		dji_set_control_mask(dev, false);
		data->target_torque = 0;
		data->target_torque_ff = 0;
		data->target_current = 0;
		break;
	case SET_ZERO:
		data->angle_add = 0;
		data->angle_offset = data->common.angle;
		if (cfg->is_dm_motor) {
			frame.id = 0x7FF;
			frame.flags = 0;
			frame.dlc = 4;
			frame.data[0] = (cfg->common.rx_id - 0x200) & 0xFF;
			frame.data[1] = (cfg->common.rx_id - 0x200) >> 8;
			frame.data[2] = 0x55;
			frame.data[3] = 0x3C;
			motor_can_sched_send_with_priority(cfg->common.phy, &frame,
							   MOTOR_CAN_SCHED_PRIO_CRITICAL,
							   "dji-set-zero");
		}
		break;
	case CLEAR_CONTROLLER:
		break;
	case CLEAR_ERROR:
		data->common.link.missed = 0;
		if (cfg->is_dm_motor) {
			frame.id = 0x7FF;
			frame.flags = 0;
			frame.dlc = 4;
			frame.data[0] = (cfg->common.rx_id - 0x200) & 0xFF;
			frame.data[1] = (cfg->common.rx_id - 0x200) >> 8;
			frame.data[2] = 0x55;
			frame.data[3] = 0x50;
			motor_can_sched_send_with_priority(cfg->common.phy, &frame,
							   MOTOR_CAN_SCHED_PRIO_CRITICAL,
							   "dji-clear-error");
		}
		break;
	}
}

int dji_get(const struct device *dev, motor_status_t *status)
{
	struct dji_motor_data *data = dev->data;

	status->angle = data->common.angle;
	status->rpm = data->common.rpm;
	status->torque = data->common.torque;
	status->temperature = data->common.temperature;
	status->sum_angle = data->common.sum_angle;
	status->speed_limit[0] = data->common.speed_limit[0];
	status->speed_limit[1] = data->common.speed_limit[1];
	status->torque_limit[0] = data->common.torque_limit[0];
	status->torque_limit[1] = data->common.torque_limit[1];
	status->mode = data->common.mode;
	status->target = data->common.target;
	status->controller_id = data->common.controller_id;
	status->online = data->common.link.online;
	status->enabled = data->common.link.requested_enabled;
	status->error = 0;

	return 0;
}

int dji_init(const struct device *dev)
{
	/*
	    Each motor find their own controller and write their own data,
	    which cannot be done at the first init because the other motors have not
	    been initialized.
	*/
	if (dev) {
		const struct dji_motor_config *cfg = dev->config;
		struct dji_motor_data *data = dev->data;
		data->ctrl_struct = dji_ctrl_for_can(cfg->common.phy, &data->canbus_id);
		if (data->ctrl_struct == NULL) {
			motor_stats_inc(MOTOR_STAT_CONFIG_ERROR);
			return -ENOMEM;
		}
		uint8_t frame_id = frameID_to_index(cfg->common.tx_id);
		uint8_t id = motor_id(dev);
		if (data->ctrl_struct->rx_ids[id]) {
			motor_stats_inc(MOTOR_STAT_CONFIG_ERROR);
		}
		data->ctrl_struct->rx_ids[id] = cfg->common.rx_id;

		k_work_init(&data->ctrl_struct->full_handle, dji_tx_handler);

		data->ctrl_struct->motor_devs[id] = (struct device *)dev;
		data->prev_time = 0;
		data->ctrl_struct->flags = 0;
		data->ctrl_struct->mapping[frame_id][id % 4] = id;
		if (cfg->is_gm6020) {
			data->convert_num = GM6020_CONVERT_NUM;
		} else if (cfg->is_m3508) {
			data->convert_num = M3508_CONVERT_NUM;
		} else if (cfg->is_m2006) {
			data->convert_num = M2006_CONVERT_NUM;
		} else if (cfg->is_dm_motor) {
			data->convert_num = DM_MOTOR_CONVERT_NUM;
		} else {
			motor_stats_inc(MOTOR_STAT_CONFIG_ERROR);
		}

		if (!device_is_ready(cfg->common.phy)) {
			return -1;
		}
		if (dji_miss_handle_timer.expiry_fn == NULL) {
			k_work_queue_init(&dji_work_queue);
			k_work_queue_start(&dji_work_queue, dji_work_queue_stack,
					   CAN_SEND_STACK_SIZE, CAN_SEND_PRIORITY, NULL);
			k_tid_t thread = k_work_queue_thread_get(&dji_work_queue);
			k_thread_name_set(thread, "dji_motor_ctrl_thread");
			k_timer_init(&dji_miss_handle_timer, dji_init_isr_handler, NULL);
			k_timer_start(&dji_miss_handle_timer, K_MSEC(100), K_MSEC(4));
		}
	}
	return 0;
}

void can_rx_callback(const struct device *can_dev, struct can_frame *frame, void *user_data)
{
	uint32_t curr_time = k_cycle_get_32();
	struct device *dev = (struct device *)user_data;
	struct can_frame rx_frame = *frame;

	struct dji_motor_data *data = dev->data;
	const struct dji_motor_config *cfg = dev->config;
	uint16_t id = motor_id(dev);

	if (!data) {
		return;
	}
	motor_can_sched_report_rx(can_dev, frame);

	bool was_timed_out = data->common.link.missed > 3;

	if (motor_link_observe_periodic_report(dev, &data->common.link)) {
		const struct dji_motor_config *motor_cfg =
			(const struct dji_motor_config *)dev->config;
		int8_t frame_id = frameID_to_index(motor_cfg->common.tx_id);
		if (motor_cfg->follow &&
		    motor_cfg->common.phy ==
			    ((const struct dji_motor_config *)motor_cfg->follow->config)
				    ->common.phy) {
			if (data->common.link.requested_enabled) {
				data->ctrl_struct->mask[frame_id] |= 1
								     << motor_id(motor_cfg->follow);
			}
		} else {
			if (data->common.link.requested_enabled) {
				data->ctrl_struct->mask[frame_id] |= 1 << id;
			}
		}
		if (was_timed_out) {
			motor_stats_inc(MOTOR_STAT_DRIVER_ERROR);
		}
	}

	// Store in RAW data. Process when API is called.
	// Using FPU in ISR is not recommended, since it requires actions on registers
	data->RAWprev_angle = data->RAWangle;
	data->RAWangle = COMBINE_HL8(rx_frame.data[0], rx_frame.data[1]);
	int delta = data->RAWangle - data->RAWprev_angle;
	if (data->RAWangle < 2048 && data->RAWprev_angle > 6144) {
		delta += 8192;
	} else if (data->RAWangle > 6144 && data->RAWprev_angle < 2048) {
		delta -= 8192;
	}
	data->angle_add += delta;
	data->RAWrpm = COMBINE_HL8(rx_frame.data[2], rx_frame.data[3]);
	data->RAWcurrent = COMBINE_HL8(rx_frame.data[4], rx_frame.data[5]);
	data->RAWtemp = rx_frame.data[6];
	data->ctrl_struct->flags |= 1 << id;
	data->prev_time = (data->curr_time == 0) ? (curr_time - 1) : data->curr_time;
	data->curr_time = curr_time;
	data->calculated = false;

	if (cfg->follow &&
	    cfg->common.phy == ((const struct dji_motor_config *)cfg->follow->config)->common.phy) {
		goto exit;
	}

	uint8_t clear_flag = 0u;
	for (int i = 0; i < CAN_TX_ID_CNT; i++) {
		uint8_t combined = data->ctrl_struct->mask[i] & data->ctrl_struct->flags;
		if (combined == data->ctrl_struct->mask[i] && data->ctrl_struct->mask[i]) {
			clear_flag |= data->ctrl_struct->mask[i];
			data->ctrl_struct->full[i] = true;
		}
	}

	data->ctrl_struct->flags &= ~clear_flag;
	if (clear_flag && !k_work_is_pending(&data->ctrl_struct->full_handle)) {
		k_work_submit_to_queue(&dji_work_queue, &data->ctrl_struct->full_handle);
	}

exit:
	return;
}

static void proceed_delta_degree(const struct device *dev)
{
	struct dji_motor_data *data = dev->data;
	const struct dji_motor_config *config = dev->config;

	if (fabsf(config->gear_ratio - 1) > 0.001f) {
		data->common.sum_angle = (float)(data->angle_add) *
					 convert[data->convert_num][ANGLE2DEGREE] /
					 config->gear_ratio;

		data->common.angle = fmodf(data->common.sum_angle, 360.0f);
		if (data->common.angle < 0) {
			data->common.angle += 360.0f;
		}
	} else {
		data->common.sum_angle =
			(float)(data->angle_add) * convert[data->convert_num][ANGLE2DEGREE];
		data->common.angle =
			(float)(data->RAWangle) * convert[data->convert_num][ANGLE2DEGREE] -
			data->angle_offset;
	}

	float delta_angle = data->common.sum_angle - data->target_angle;

	if (config->minor_arc) {
		delta_angle = fmodf(delta_angle, 360.0f);
		if (delta_angle > 180) {
			delta_angle -= 360.0f;
		} else if (delta_angle < -180) {
			delta_angle += 360.0f;
		}
	}

	data->position_error = -delta_angle;
}

static void can_pack_add(uint8_t *data, struct device *motor_dev, uint8_t num)
{
	struct dji_motor_data *motor_data = motor_dev->data;
	const struct dji_motor_config *cfg = motor_dev->config;

	int16_t value = to16t(motor_data->target_current);

	if (!cfg->is_dm_motor) {
		data[num * 2] = HIGH_BYTE(value);
		data[num * 2 + 1] = LOW_BYTE(value);
	} else {
		data[num * 2] = LOW_BYTE(value);
		data[num * 2 + 1] = HIGH_BYTE(value);
	}
}

static void dji_timeout_handle(const struct device *dev, uint32_t curr_time)
{
	struct dji_motor_data *data = (struct dji_motor_data *)dev->data;
	const struct dji_motor_config *cfg = (const struct dji_motor_config *)dev->config;

	if (data->common.link.online == false) {
		return;
	}
	uint32_t prev_time = data->curr_time;
	if (k_cyc_to_us_near32(curr_time - prev_time) > 2000 || curr_time - prev_time > 100000) {
		if (motor_link_note_periodic_timeout(dev, &data->common.link, 3)) {
			if (cfg->follow &&
			    cfg->common.phy ==
				    ((const struct dji_motor_config *)cfg->follow->config)
					    ->common.phy) {
				data->ctrl_struct->mask[frameID_to_index(cfg->common.tx_id)] &=
					~(1 << motor_id(cfg->follow));
			} else {
				data->ctrl_struct->mask[frameID_to_index(cfg->common.tx_id)] &=
					~(1 << motor_id(dev));
			}
		}
	}
}

static void motor_calc(const struct device *dev)
{
	struct dji_motor_data *data = dev->data;

	k_spinlock_key_t key;
	if (k_spin_trylock(&data->data_input_lock, &key) != 0) {
		return;
	}
	const struct dji_motor_config *config = dev->config;
	// Proceed the RAW data
	// Add up to avoid circular overflow
	proceed_delta_degree(dev);

	data->common.rpm =
		data->RAWrpm * convert[data->convert_num][SPEED2RPM] / config->gear_ratio;
	if (config->inverse) {
		data->common.rpm = -data->common.rpm;
	}
	if (!config->is_dm_motor) {
		data->common.torque = data->RAWcurrent *
				      convert[data->convert_num][CURRENT2TORQUE] *
				      config->gear_ratio;
	} else {
		data->common.torque = ((float)data->RAWcurrent / 16384.0f) * config->dm_i_max *
				      config->dm_torque_ratio * config->gear_ratio;
	}
	if (config->inverse) {
		data->common.torque = -data->common.torque;
	}

	if (config->follow) {
		const struct device *follow_dev = config->follow;
		struct dji_motor_data *follow_data = follow_dev->data;
		if (!follow_data->calculated) {
			motor_calc(follow_dev);
			follow_data->calculated = true;
			data->target_torque = follow_data->target_torque;
		} else if (follow_data->common.link.online) {
			data->target_torque = follow_data->target_torque;
		} else {
			data->target_torque = 0;
		}
		if (config->inverse) {
			data->target_torque = -data->target_torque;
		}
		goto torque2current;
	}

	if (data->current_mode_index < 0) {
		goto torque2current;
	}

	const struct motor_controller_config *ctrl_cfg =
		&config->common.controllers[data->current_mode_index];
	struct motor_controller_data *ctrl_data =
		&data->common.controllers[data->current_mode_index];
	struct motor_controller_input input = {
		.status =
			{
				.angle = data->common.angle,
				.rpm = data->common.rpm,
				.torque = data->common.torque,
				.sum_angle = data->common.sum_angle,
			},
		.setpoint =
			{
				.angle = data->target_angle,
				.rpm = data->target_rpm,
				.torque = data->target_torque_ff,
				.speed_limit = {data->common.speed_limit[0],
						data->common.speed_limit[1]},
				.torque_limit = {data->common.torque_limit[0],
						 data->common.torque_limit[1]},
				.mode = data->common.mode,
				.target = data->common.target,
			},
		.position_error = data->position_error,
		.has_position_error = true,
		.timestamp = data->curr_time,
	};
	struct motor_controller_output output = {0};

	if (motor_controller_update(ctrl_data, ctrl_cfg, &input, &output) == 0 &&
	    output.type == MOTOR_OUTPUT_TORQUE) {
		if (output.fields & MOTOR_CONTROLLER_OUTPUT_SPEED) {
			data->target_rpm = output.speed;
		}
		data->target_torque = output.value;
	}

torque2current:
	if (data->target_torque > data->common.torque_limit[1]) {
		data->target_torque = data->common.torque_limit[1];
	} else if (data->target_torque < data->common.torque_limit[0]) {
		data->target_torque = data->common.torque_limit[0];
	}
	if (!config->is_dm_motor) {
		data->target_current = data->target_torque / config->gear_ratio *
				       convert[data->convert_num][TORQUE2CURRENT];
	} else {
		data->target_current =
			data->target_torque * 16384.0f /
			(config->dm_torque_ratio * config->dm_i_max * config->gear_ratio);
	}
	k_spin_unlock(&data->data_input_lock, key);
}

void dji_miss_isr_handler(struct k_timer *dummy)
{
	ARG_UNUSED(dummy);
	k_work_submit_to_queue(&dji_work_queue, &dji_miss_handle);
}

void dji_init_isr_handler(struct k_timer *dummy)
{
	ARG_UNUSED(dummy);
	k_work_submit_to_queue(&dji_work_queue, &dji_init_handle);
}

void dji_miss_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	int curr_time = k_cycle_get_32();
	for (int i = 0; i < DJI_MOTOR_COUNT; i++) {
		dji_timeout_handle(motor_devices[i], curr_time);
	}
}

void dji_init_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	k_timer_stop(&dji_miss_handle_timer);
	for (int i = 0; i < DJI_MOTOR_COUNT; i++) {
		if (motor_devices[i]) {
			const struct dji_motor_config *cfg = motor_devices[i]->config;
			struct can_filter filter = {
				.id = cfg->common.rx_id,
				.mask = 0x7FF,
				.flags = 0,
			};
			int err = can_add_rx_filter(cfg->common.phy, can_rx_callback,
						    (void *)motor_devices[i], &filter);
			if (err < 0) {
				motor_stats_inc(MOTOR_STAT_CAN_FILTER_ERROR);
			}
		}
	}
	dji_miss_handle_timer.expiry_fn = dji_miss_isr_handler;
	k_timer_start(&dji_miss_handle_timer, K_NO_WAIT, K_MSEC(4));
}

void dji_tx_handler(struct k_work *work)
{
	struct motor_controller *ctrl_struct =
		CONTAINER_OF(work, struct motor_controller, full_handle);
	if (work == NULL) {
		return;
	}

	for (int i = 0; i < CAN_TX_ID_CNT; i++) { // For each frame
		if (ctrl_struct->full[i]) {
			ctrl_struct->full[i] = false;

			int8_t id_temp = -1;
			bool packed = false;
			struct can_frame txframe = {0};

			for (int j = 0; j < 4; j++) {
				id_temp = ctrl_struct->mapping[i][j];
				if (id_temp < 0) {
					continue;
				}
				const struct device *dev = ctrl_struct->motor_devs[id_temp];
				struct dji_motor_data *data = dev->data;
				if (id_temp < 8 && data->common.link.online &&
				    data->common.link.requested_enabled) {
					if (!data->calculated) {
						motor_calc(ctrl_struct->motor_devs[id_temp]);
						data->calculated = true;
					}
					can_pack_add(txframe.data, ctrl_struct->motor_devs[id_temp],
						     j);
					packed = true;
				}
			}
			if (packed) {
				txframe.id = index_to_frameID(i);
				txframe.dlc = 8;
				txframe.flags = 0;
				const struct device *can_dev = ctrl_struct->can_dev;
				motor_can_sched_send_with_priority(can_dev, &txframe,
								   MOTOR_CAN_SCHED_PRIO_CRITICAL,
								   "dji-feedback-control");
			}
		}
	}
}

DT_INST_FOREACH_STATUS_OKAY(DMOTOR_INST)
