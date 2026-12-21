/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <zephyr/drivers/wheel.h>

/* Private interface for a chassis with moving wheel centres. A centred\n * wheel in a mixed
 * assembly can omit rate_rad_s.\n */
bool steerwheel_read_motion(const struct device *dev, wheel_status_t *status, float *rate_rad_s);
void steerwheel_set_resolved(const struct device *dev, float speed, float angle_deg);
