/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <zephyr/devicetree.h>
#include <zephyr/sys/util_macro.h>
#include <mambo/urdf_generated.h>

/** 3 x (2 * wheel count) initializer for [vx, vy, yaw rate] in base_link. */
#define MAMBO_CHASSIS_FK(node_id) UTIL_CAT(MAMBO_CHASSIS_FK_, DT_DEP_ORD(node_id))
