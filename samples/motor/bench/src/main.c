/* SPDX-License-Identifier: Apache-2.0 */
/* Passive motor feedback fixture. No motor enable or setpoint frames. */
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
		k_msleep(1);
	}
	return 0;
}
