/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "../wheel/steerwheel.h"

/* Distance along the rolling direction t and its left normal Jt, followed
 * by t at zero steer and the direction of the vertical steering axis.
 */
struct offset_geometry {
	float along, left, tx0, ty0, axis;
};

static const struct offset_geometry geometry[CHASSIS_WHEEL_COUNT] =
	MAMBO_URDF(DT_DRV_INST(0), offset_geometry);

struct offset_sample {
	float angle_deg, rate, tx, ty;
};

/* Use one motor snapshot for both solvers. At wheel centre r = pivot + d:
 *     v + yaw * Jr = speed * t - steer_rate * Jd
 * Fit translation and yaw by centring the positions and velocities online.
 */
static bool offset_feedback(const chassis_cfg_t *cfg, chassis_status_t *status,
			    struct offset_sample *samples)
{
	float cx = 0, cy = 0, vx = 0, vy = 0, spread = 0, cross = 0;

	for (size_t i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
		const struct offset_geometry *g = &geometry[i];
		struct offset_sample *s = &samples[i];
		wheel_status_t wheel;
		bool displaced = g->along != 0 || g->left != 0;
		float rate = 0;

		if (!steerwheel_read_motion(cfg->wheels[i], &wheel, displaced ? &rate : NULL) ||
		    !isfinite(wheel.angle) || !isfinite(wheel.speed) || !isfinite(rate)) {
			return false;
		}

		s->angle_deg = wheel.angle;
		s->rate = g->axis * rate;
		float angle = g->axis * wheel.angle * (PI / 180.0f);
		float c = cosf(angle), sn = sinf(angle);

		s->tx = g->tx0 * c - g->ty0 * sn;
		s->ty = g->ty0 * c + g->tx0 * sn;
		float x = cfg->pos_Y_offset[i], y = -cfg->pos_X_offset[i];
		float ux = wheel.speed * s->tx, uy = wheel.speed * s->ty;

		if (displaced) {
			float dx = g->along * s->tx - g->left * s->ty;
			float dy = g->along * s->ty + g->left * s->tx;

			x += dx;
			y += dy;
			ux += s->rate * dy;
			uy -= s->rate * dx;
		}

		float rx = x - cx, ry = y - cy;
		float weight = 1.0f / (float)(i + 1);

		cx += weight * rx;
		cy += weight * ry;
		vx += weight * (ux - vx);
		vy += weight * (uy - vy);
		spread += rx * (x - cx) + ry * (y - cy);
		cross += rx * (uy - vy) - ry * (ux - vx);
	}

	/* Coincident centres do not determine yaw. Steering can still recover. */
	if (spread > 1e-12f) {
		float yaw = cross / spread;

		status->speedX = vx + yaw * cy;
		status->speedY = vy - yaw * cx;
		status->gyro = yaw;
	} else {
		status->speedX = status->speedY = status->gyro = NAN;
	}
	return true;
}

/* In the desired rolling frame the pivot velocity is (q, -h * along),
 * where h is the absolute fork rate. The two roots of q give different
 * wheel centres. Pick the heading closer to the measured rolling direction.
 */
static void offset_command(const struct device *wheel, const struct offset_geometry *g,
			   const struct offset_sample *s, float vx, float vy, float yaw)
{
	float h = yaw + s->rate;
	float lateral = h * g->along;
	float norm2 = vx * vx + vy * vy;
	float angle = s->angle_deg;
	float q = 0;

	if (norm2 > 1e-12f) {
		float dot = vx * s->tx + vy * s->ty;
		float cross = vy * s->tx - vx * s->ty;

		/* Clamp infeasible lateral motion to the nearest tangent solution. */
		q = sqrtf(fmaxf(0.0f, norm2 - lateral * lateral));
		if (dot < 0) {
			q = -q;
		}
		float turn = atan2f(cross * q + dot * lateral, dot * q - cross * lateral);

		angle += g->axis * RAD2DEG(turn);
	}
	steerwheel_set_resolved(wheel, q - h * g->left, angle);
}
