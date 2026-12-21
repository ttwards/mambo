/* SPDX-License-Identifier: Apache-2.0 */
#include <assert.h>
#include "../../samples/motor/bench/src/coax.h"

static struct feedback rest = {.fresh = true};
static struct feedback spinning = {.dm = 120, .gm = -120, .drive = 50, .state = 1, .fresh = true};

static struct control start(void)
{
	struct control c = {0};
	for (uint32_t ms = 0; ms <= 1800; ms += 2) {
		enum action a = tick(&c, rest, ms, ms >= 300, ms >= 800);
		if (ms < 800)
			assert(a == PAIR_SILENT);
		else if (a == PAIR_ARM) {
			assert(ms == 1798);
			break;
		} else
			assert(a == PAIR_DISABLE);
	}
	assert(c.out.stage == PAIR_ENABLE);
	struct feedback enabled = rest;
	enabled.state = 1;
	assert(tick(&c, enabled, 1800, true, true) == PAIR_TORQUE);
	assert(c.torque == 120 && !c.brake);
	return c;
}

static void check_trip(struct feedback f, bool permit, bool held, uint32_t now, enum fault why)
{
	struct control c = start();
	assert(tick(&c, f, now, permit, held) == PAIR_DISABLE);
	assert(c.out.fault == why && !c.torque && !c.brake);
	assert(tick(&c, spinning, now + 600, true, true) == PAIR_SILENT);
	assert(c.out.stage == PAIR_TRIPPED);
}

int main(void)
{
	struct control stuck = {0};
	for (int i = 0; i < 3000; i += 2)
		assert(tick(&stuck, rest, i, true, true) == PAIR_SILENT);
	check_trip(spinning, false, true, 1802, PAIR_RELEASE);
	check_trip(spinning, true, false, 1802, PAIR_RELEASE);
	check_trip(spinning, true, true, 1820, PAIR_TIMING);
	struct feedback f = spinning;
	f.gm = 120;
	check_trip(f, true, true, 1802, PAIR_DIRECTION);
	f.gm = 0;
	check_trip(f, true, true, 1802, PAIR_SLIP);
	f.dm = 270;
	check_trip(f, true, true, 1802, PAIR_LIMIT);
	f = spinning;
	f.fresh = false;
	check_trip(f, true, true, 1802, PAIR_STALE);
	f = spinning;
	f.state = 8;
	check_trip(f, true, true, 1802, PAIR_MOTOR);
	f = spinning;
	f.temperature = 60;
	check_trip(f, true, true, 1802, PAIR_HOT);
	for (int load = 0; load <= 40; load += 40) {
		struct control c = start();
		for (uint32_t t = 2; t <= 2300; t += 2) {
			f = spinning;
			if (t < 20)
				f.dm = f.gm = 0;
			if (t >= 1010)
				f.load = load;
			if (t > 2000)
				f = rest;
			f.dm_ms = f.gm_ms = 1800 + t;
			enum action a = tick(&c, f, 1800 + t, true, true);
			if (!load && t == 1300) {
				assert(a == PAIR_DISABLE && c.out.fault == PAIR_NO_LOAD);
				break;
			}
			if (t < 2000) {
				assert(a == PAIR_TORQUE && c.torque >= 0 && c.torque <= 120);
				assert(c.brake == (t >= 1000 ? 40 : 0));
				if (c.brake)
					assert(c.brake * f.gm < 0);
			} else
				assert(a == PAIR_DISABLE && !c.torque && !c.brake);
		}
		if (load) {
			assert(c.out.stage == PAIR_DONE && c.out.samples == 250);
			assert(c.out.dm_delay == 20 && c.out.gm_delay == 20 &&
			       c.out.load_delay == 10);
			assert(c.out.mean_gm == -120 && c.out.mean_dm == 120 &&
			       c.out.mean_load == 40);
			assert(tick(&c, rest, 5000, true, true) == PAIR_SILENT);
		}
	}
	return 0;
}
