/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

/* DM positive, GM negative for face-to-face shafts. Local torque signs are
 * equal under load: the GM must absorb power, never chase a speed setpoint.
 * Speed in tenths of rpm, torque in mN m, time in ms. */
enum stage {
	PAIR_LOCKED,
	PAIR_READY,
	PAIR_HOLD,
	PAIR_ENABLE,
	PAIR_DRIVE,
	PAIR_LOAD,
	PAIR_COAST,
	PAIR_DONE,
	PAIR_TRIPPED
};
enum fault {
	PAIR_OK,
	PAIR_INPUT,
	PAIR_RELEASE,
	PAIR_CAN_ERROR,
	PAIR_STALE,
	PAIR_MOTOR,
	PAIR_HOT,
	PAIR_MOVING,
	PAIR_LIMIT,
	PAIR_DIRECTION,
	PAIR_SLIP,
	PAIR_STALL,
	PAIR_TIMING,
	PAIR_NO_STOP,
	PAIR_NO_LOAD
};
enum action {
	PAIR_SILENT,
	PAIR_DISABLE,
	PAIR_ARM,
	PAIR_TORQUE
};

struct feedback {
	int16_t dm, gm, drive, load;
	uint8_t state, temperature;
	bool fresh;
	uint32_t dm_ms, gm_ms;
};

struct result {
	uint32_t head, magic, stage, fault, elapsed;
	int16_t dm, gm, drive, load;
	uint32_t dm_delay, gm_delay, load_delay, samples;
	int16_t mean_dm, mean_gm, mean_drive, mean_load;
	uint32_t peak_error, tail;
};

struct control {
	struct result out;
	uint32_t since, last, start, step, stationary;
	int32_t integral, sums[4];
	int16_t torque, brake, baseline;
};

static inline int magnitude(int x)
{
	return x < 0 ? -x : x;
}

static inline void advance(struct control *c, enum stage stage, uint32_t now)
{
	c->out.stage = stage;
	c->since = now;
}

static inline enum action trip(struct control *c, enum fault why, uint32_t now)
{
	if (!c->out.fault)
		c->out.fault = why;
	if (c->out.stage != PAIR_TRIPPED)
		advance(c, PAIR_TRIPPED, now);
	c->torque = c->brake = 0;
	return PAIR_DISABLE;
}

static inline enum action tick(struct control *c, struct feedback f, uint32_t now, bool permit,
			       bool held)
{
	struct result *r = &c->out;
	uint32_t age = now - c->since, dt = now - c->last;
	c->last = now;
	c->torque = c->brake = 0;
	if (r->stage == PAIR_DONE)
		return PAIR_SILENT;
	if (r->stage == PAIR_TRIPPED)
		return age < 500 ? PAIR_DISABLE : PAIR_SILENT;
	if (r->stage == PAIR_LOCKED) {
		if (permit || held)
			c->since = now;
		else if (age >= 250)
			advance(c, PAIR_READY, now);
		return PAIR_SILENT;
	}
	if (r->stage == PAIR_READY) {
		if (!permit || held) {
			if (held)
				advance(c, PAIR_LOCKED, now);
			else
				c->since = now;
			return PAIR_SILENT;
		}
		if (age >= 250)
			advance(c, PAIR_HOLD, now);
		return PAIR_SILENT;
	}
	if (r->stage == PAIR_HOLD && !permit) {
		advance(c, PAIR_LOCKED, now);
		return PAIR_SILENT;
	}
	if (r->stage == PAIR_HOLD && !held) {
		c->since = now;
		return PAIR_SILENT;
	}
	if (!permit || !held)
		return trip(c, PAIR_RELEASE, now);
	if (dt > 10)
		return trip(c, PAIR_TIMING, now);
	if (r->stage == PAIR_HOLD && age < 100)
		return PAIR_DISABLE;
	if (!f.fresh)
		return trip(c, PAIR_STALE, now);
	if (f.state > 1)
		return trip(c, PAIR_MOTOR, now);
	if (f.temperature >= 60)
		return trip(c, PAIR_HOT, now);
	if (magnitude(f.dm) > 250 || magnitude(f.gm) > 250 || magnitude(f.drive) > 350 ||
	    magnitude(f.load) > 250)
		return trip(c, PAIR_LIMIT, now);
	r->dm = f.dm;
	r->gm = f.gm;
	r->drive = f.drive;
	r->load = f.load;
	if (r->stage == PAIR_HOLD || r->stage == PAIR_ENABLE) {
		if (magnitude(f.dm) > 10 || magnitude(f.gm) > 10 || magnitude(f.load) > 15 ||
		    magnitude(f.drive) > 30)
			return trip(c, PAIR_MOVING, now);
		if (r->stage == PAIR_HOLD) {
			if (f.state)
				return trip(c, PAIR_MOTOR, now);
			if (age < 1000)
				return PAIR_DISABLE;
			advance(c, PAIR_ENABLE, now);
			return PAIR_ARM;
		}
		if (!f.state) {
			if (age > 50)
				return trip(c, PAIR_MOTOR, now);
			return PAIR_SILENT;
		}
		c->start = now;
		advance(c, PAIR_DRIVE, now);
	}
	if (r->stage == PAIR_COAST) {
		if (age > 1500)
			return trip(c, PAIR_NO_STOP, now);
		if (f.state || magnitude(f.dm) > 10 || magnitude(f.gm) > 10)
			c->stationary = now;
		if (age >= 300 && now - c->stationary >= 200)
			advance(c, PAIR_DONE, now);
		return PAIR_DISABLE;
	}
	if (!f.state)
		return trip(c, PAIR_MOTOR, now);
	r->elapsed = now - c->start;
	if (f.dm < -10 || f.gm > 10)
		return trip(c, PAIR_DIRECTION, now);
	int mismatch = magnitude(f.dm + f.gm);
	if (mismatch > 50)
		return trip(c, PAIR_SLIP, now);
	if (mismatch > (int)r->peak_error)
		r->peak_error = mismatch;
	if (!r->dm_delay && f.dm >= 30 && (int32_t)(f.dm_ms - c->start) > 0)
		r->dm_delay = f.dm_ms - c->start;
	if (!r->gm_delay && f.gm <= -30 && (int32_t)(f.gm_ms - c->start) > 0)
		r->gm_delay = f.gm_ms - c->start;
	if (r->elapsed > 500 && (f.dm < 50 || f.gm > -50))
		return trip(c, PAIR_STALL, now);
	if (r->stage == PAIR_DRIVE && r->elapsed >= 1000) {
		if (!r->dm_delay || !r->gm_delay || magnitude(f.dm - 120) > 30 ||
		    magnitude(f.gm + 120) > 30 || magnitude(f.load) > 15)
			return trip(c, PAIR_STALL, now);
		c->step = now;
		c->baseline = f.load;
		advance(c, PAIR_LOAD, now);
	}
	if (r->stage == PAIR_LOAD) {
		uint32_t t = now - c->step;
		if (!r->load_delay && f.load - c->baseline >= 20 &&
		    (int32_t)(f.gm_ms - c->step) > 0)
			r->load_delay = f.gm_ms - c->step;
		if (f.load < -15)
			return trip(c, PAIR_DIRECTION, now);
		if (t >= 300 && !r->load_delay)
			return trip(c, PAIR_NO_LOAD, now);
		if (t >= 1000) {
			if (!r->samples || r->mean_load - c->baseline < 20)
				return trip(c, PAIR_NO_LOAD, now);
			c->stationary = now;
			advance(c, PAIR_COAST, now);
			return PAIR_DISABLE;
		}
		c->brake = 40;
		if (t >= 500) {
			int n = ++r->samples;
			c->sums[0] += f.dm;
			c->sums[1] += f.gm;
			c->sums[2] += f.drive;
			c->sums[3] += f.load;
			r->mean_dm = c->sums[0] / n;
			r->mean_gm = c->sums[1] / n;
			r->mean_drive = c->sums[2] / n;
			r->mean_load = c->sums[3] / n;
		}
	}
	/* Bounded PI speed controller, fixed target 12 rpm. */
	int error = 120 - f.dm;
	c->integral += error * (int)dt;
	if (c->integral > 16000)
		c->integral = 16000;
	if (c->integral < 0)
		c->integral = 0;
	int request = error + c->integral / 200;
	c->torque = request < 0 ? 0 : request > 120 ? 120 : request;
	return PAIR_TORQUE;
}
