/* SPDX-License-Identifier: Apache-2.0 */
/* The default image is passive. Only the dedicated MC02 image can transmit. */
#define BENCH_COAX 0
#include <zephyr/cache.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <string.h>

#define GM6020_FEEDBACK_ID 0x205U
#define DM4310_FEEDBACK_ID 0x000U
#define DM4310_MOTOR_ID    1U

enum channel {
	GM6020,
	DM4310,
	NUM_CHANNELS
};

struct reading {
	uint32_t frames;
	uint32_t interval_us;
	uint32_t received_ms;
	uint32_t age_ms;
	uint8_t payload[8];
};

/* One 60-byte SWD read. Publish tail first and head last to detect torn reads. */
struct snapshot {
	uint32_t head;
	uint32_t signature;
	struct reading channels[NUM_CHANNELS];
	uint32_t tail;
};

BUILD_ASSERT(sizeof(struct snapshot) == 60);
volatile struct snapshot mambo_bench_v2 __aligned(64);
static struct reading latest[NUM_CHANNELS];
static uint32_t previous[NUM_CHANNELS];

static void receive(const struct device *dev, struct can_frame *frame, void *arg)
{
	enum channel ch = (uintptr_t)arg;
	uint32_t now = k_cycle_get_32();

	ARG_UNUSED(dev);
	if ((frame->flags & (CAN_FRAME_RTR | CAN_FRAME_IDE | CAN_FRAME_FDF)) || frame->dlc != 8) {
		return;
	}
	if (ch == DM4310 && (frame->data[0] & 0xf) != DM4310_MOTOR_ID) {
		return;
	}
	if (latest[ch].frames) {
		latest[ch].interval_us = k_cyc_to_us_floor32(now - previous[ch]);
	}
	previous[ch] = now;
	latest[ch].received_ms = k_uptime_get_32();
	memcpy(latest[ch].payload, frame->data, sizeof(latest[ch].payload));
	latest[ch].frames++;
}

static bool subscribe(const struct device *bus, enum channel ch, uint32_t id)
{
	const struct can_filter filter = {
		.id = id,
		.mask = CAN_STD_ID_MASK,
	};

	return can_add_rx_filter(bus, receive, (void *)(uintptr_t)ch, &filter) >= 0;
}

static bool prepare(const struct device *bus)
{
	if (!device_is_ready(bus)) {
		return false;
	}
	/* The C board observes the two shared buses without acknowledging. */
	return can_set_mode(bus, IS_ENABLED(CONFIG_BOARD_ROBOMASTER_BOARD_C)
					 ? CAN_MODE_LISTENONLY
					 : CAN_MODE_NORMAL) == 0;
}

#if BENCH_COAX && !defined(CONFIG_BOARD_ROBOMASTER_BOARD_C)
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>
#include "coax.h"

BUILD_ASSERT(sizeof(struct result) == 60);
BUILD_ASSERT(DM4310_MOTOR_ID == 1 && DM4310_FEEDBACK_ID == 0 && GM6020_FEEDBACK_ID == 0x205);
volatile struct result mambo_coax_v1 __aligned(64);
static struct control controller;
static atomic_t pending[2], failure;

static void sent(const struct device *dev, int error, void *arg)
{
	ARG_UNUSED(dev);
	if (error)
		atomic_set(&failure, 1);
	atomic_clear((atomic_t *)arg);
}

static bool send_frame(const struct device *bus, struct can_frame *frame, enum channel ch)
{
	if (!atomic_cas(&pending[ch], 0, 1))
		return false;
	if (can_send(bus, frame, K_NO_WAIT, sent, &pending[ch]) != 0) {
		atomic_clear(&pending[ch]);
		return false;
	}
	return true;
}

static struct feedback decode(const struct reading *gm, const struct reading *dm)
{
	const uint8_t *g = gm->payload, *d = dm->payload;
	int v = sys_get_be16(d + 3) >> 4, t = sys_get_be16(d + 4) & 4095;
	int rpm = (int16_t)sys_get_be16(g + 2);
	return (struct feedback){
		.dm = (2 * v - 4095) * 2865 / 4095,
		.gm = CLAMP(rpm, -3000, 3000) * 10,
		.drive = (2 * t - 4095) * 10000 / 4095,
		.load = (int16_t)sys_get_be16(g + 4) * 10986 / 100000,
		.state = d[0] >> 4,
		.temperature = MAX(g[6], MAX(d[6], d[7])),
		.fresh = gm->frames && dm->frames && gm->age_ms <= 10 && dm->age_ms <= 10,
		.dm_ms = dm->received_ms,
		.gm_ms = gm->received_ms,
	};
}

static void run_pair(const struct device *dji, const struct device *dm, uint32_t now, bool wired,
		     uint32_t seq)
{
	const struct device *port = DEVICE_DT_GET(DT_NODELABEL(gpioa));
	struct control *c = &controller;
	int permit = wired ? gpio_pin_get_raw(port, 0) : -1;
	int held = wired ? gpio_pin_get_raw(port, 2) : -1;
	enum action action = PAIR_SILENT;
	if (!wired || permit < 0 || held < 0) {
		if (c->out.stage >= PAIR_ENABLE && c->out.stage < PAIR_DONE)
			trip(c, PAIR_INPUT, now);
		else if (!c->out.fault) {
			c->out.fault = PAIR_INPUT;
			advance(c, PAIR_TRIPPED, now);
		}
		if (wired && now - c->since < 500)
			action = PAIR_DISABLE;
	} else if (atomic_get(&failure) && c->out.stage != PAIR_TRIPPED) {
		action = trip(c, PAIR_CAN_ERROR, now);
	} else {
		struct reading gm = mambo_bench_v2.channels[GM6020],
			       motor = mambo_bench_v2.channels[DM4310];
		action = tick(c, decode(&gm, &motor), now, !permit, !held);
	}
	if (action != PAIR_SILENT) {
		struct can_frame g = {.id = 0x1fe, .dlc = 8}, d = {.id = DM4310_MOTOR_ID, .dlc = 8};
		sys_put_be16(c->brake * 9102 / 1000, g.data);
		if (!send_frame(dji, &g, GM6020))
			action = trip(c, PAIR_CAN_ERROR, now);
		if (action == PAIR_TORQUE) {
			/* MIT Kp=Kd=0, TMAX=10 Nm, nearest 12-bit torque code. */
			int t = ((10000 + c->torque) * 4095 + 10000) / 20000;
			d.data[0] = 0x80;
			d.data[2] = 0x80;
			d.data[6] = t >> 8;
			d.data[7] = t;
		} else {
			memset(d.data, 0xff, 7);
			d.data[7] = action == PAIR_ARM ? 0xfc : 0xfd;
		}
		if (!send_frame(dm, &d, DM4310))
			trip(c, PAIR_CAN_ERROR, now);
	}
	c->out.magic = 0x43415801;
	c->out.head = 0;
	c->out.tail = seq;
	mambo_coax_v1.tail = seq;
#ifdef CONFIG_DCACHE
	sys_cache_data_flush_range((void *)&mambo_coax_v1.tail, sizeof(uint32_t));
#endif
	mambo_coax_v1 = c->out;
	mambo_coax_v1.head = seq;
#ifdef CONFIG_DCACHE
	sys_cache_data_flush_range((void *)&mambo_coax_v1, sizeof(mambo_coax_v1));
#endif
}
#endif

int main(void)
{
	const struct device *dji = DEVICE_DT_GET(DT_NODELABEL(can1));
	const struct device *dm = DEVICE_DT_GET(DT_NODELABEL(can2));
	uint32_t signature = 0x4d420200U;
	uint32_t seq = 0;

	if (prepare(dji) && subscribe(dji, GM6020, GM6020_FEEDBACK_ID) && can_start(dji) == 0) {
		signature |= BIT(0);
	}
	if (prepare(dm) && subscribe(dm, DM4310, DM4310_FEEDBACK_ID) && can_start(dm) == 0) {
		signature |= BIT(1);
	}
	if (!IS_ENABLED(CONFIG_BOARD_ROBOMASTER_BOARD_C)) {
		signature |= BIT(4);
	}
#if BENCH_COAX && !defined(CONFIG_BOARD_ROBOMASTER_BOARD_C)
	const struct device *port = DEVICE_DT_GET(DT_NODELABEL(gpioa));
	bool wired = signature == 0x4d420213 && device_is_ready(port) &&
		     gpio_pin_configure(port, 0, GPIO_INPUT | GPIO_PULL_UP) == 0 &&
		     gpio_pin_configure(port, 2, GPIO_INPUT | GPIO_PULL_UP) == 0;
#endif
	while (true) {
		unsigned int key = irq_lock();
		uint32_t now_ms = k_uptime_get_32();

		mambo_bench_v2.tail = ++seq;
#ifdef CONFIG_DCACHE
		sys_cache_data_flush_range((void *)&mambo_bench_v2.tail, sizeof(uint32_t));
#endif
		mambo_bench_v2.signature = signature;
		for (int i = 0; i < NUM_CHANNELS; i++) {
			mambo_bench_v2.channels[i] = latest[i];
			mambo_bench_v2.channels[i].age_ms = now_ms - latest[i].received_ms;
		}
		mambo_bench_v2.head = seq;
		irq_unlock(key);
#ifdef CONFIG_DCACHE
		sys_cache_data_flush_range((void *)&mambo_bench_v2, sizeof(mambo_bench_v2));
#endif
#if BENCH_COAX && !defined(CONFIG_BOARD_ROBOMASTER_BOARD_C)
		run_pair(dji, dm, now_ms, wired, seq);
		k_msleep(2);
#else
		k_msleep(1);
#endif
	}
	return 0;
}
