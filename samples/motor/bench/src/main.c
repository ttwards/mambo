/* SPDX-License-Identifier: Apache-2.0 */
/* Passive motor feedback fixture. No motor enable or setpoint frames. */
#include <zephyr/cache.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

enum channel {
	M3508,
	M2006,
	DM,
	GQ,
	NUM_CHANNELS
};

struct reading {
	uint32_t frames;
	uint32_t interval_us;
	int32_t speed; /* DJI rotor rpm, DM unsigned 12-bit velocity code, GQ raw velocity */
};

/* One 60-byte SWD read. Publish tail first and head last to detect torn reads. */
struct snapshot {
	uint32_t head;
	uint32_t signature;
	struct reading channels[NUM_CHANNELS];
	uint32_t tail;
};

BUILD_ASSERT(sizeof(struct snapshot) == 60);
volatile struct snapshot mambo_bench_v1 __aligned(64);
static struct reading latest[NUM_CHANNELS];
static uint32_t previous[NUM_CHANNELS];

static void receive(const struct device *dev, struct can_frame *frame, void *arg)
{
	enum channel ch = (uintptr_t)arg;
	const uint8_t *d = frame->data;
	uint32_t now = k_cycle_get_32();
	int32_t speed;

	ARG_UNUSED(dev);
	if ((frame->flags & CAN_FRAME_RTR) || frame->dlc != 8) {
		return;
	}
	if (ch == DM) {
		if ((d[0] & 15) != 1) {
			return;
		}
		speed = (d[3] << 4) | (d[4] >> 4);
	} else if (ch == GQ) {
		if (d[0] == 0x27 && d[1] != 1) {
			return;
		}
		speed = (int16_t)sys_get_le16(d + 4);
	} else {
		speed = (int16_t)sys_get_be16(d + 2);
	}
	if (latest[ch].frames) {
		latest[ch].interval_us = k_cyc_to_us_floor32(now - previous[ch]);
	}
	previous[ch] = now;
	latest[ch].speed = speed;
	latest[ch].frames++;
}

static bool subscribe(const struct device *bus, enum channel ch, uint32_t id)
{
	const struct can_filter filter = {
		.id = id,
		.mask = ch == GQ ? 0x1fffff00U : CAN_STD_ID_MASK,
		.flags = ch == GQ ? CAN_FILTER_IDE : 0,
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
	uint32_t signature = 0x4d420100U;
	uint32_t seq = 0;

	if (prepare(dji) && subscribe(dji, M3508, 0x201) && subscribe(dji, M2006, 0x202) &&
	    can_start(dji) == 0) {
		signature |= BIT(0);
	}
	if (prepare(dm) && subscribe(dm, DM, 0) && can_start(dm) == 0) {
		signature |= BIT(1);
	}
#if DT_NODE_HAS_STATUS(DT_NODELABEL(can3), okay)
	const struct device *gq = DEVICE_DT_GET(DT_NODELABEL(can3));

	signature |= BIT(4);
	if (prepare(gq) && subscribe(gq, GQ, 0x100) && can_start(gq) == 0) {
		signature |= BIT(2);
	}
#endif
	while (true) {
		unsigned int key = irq_lock();

		mambo_bench_v1.tail = ++seq;
#ifdef CONFIG_DCACHE
		sys_cache_data_flush_range((void *)&mambo_bench_v1.tail, sizeof(uint32_t));
#endif
		mambo_bench_v1.signature = signature;
		for (int i = 0; i < NUM_CHANNELS; i++) {
			mambo_bench_v1.channels[i] = latest[i];
		}
		mambo_bench_v1.head = seq;
		irq_unlock(key);
#ifdef CONFIG_DCACHE
		sys_cache_data_flush_range((void *)&mambo_bench_v1, sizeof(mambo_bench_v1));
#endif
		k_msleep(1);
	}
	return 0;
}
