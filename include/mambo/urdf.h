/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <zephyr/devicetree.h>
#include <zephyr/sys/util_macro.h>
#include <mambo/urdf_generated.h>

#define MAMBO_URDF_HAS_BY_ORD(ord, field) IS_ENABLED(DT_CAT4(MAMBO_HAS_URDF_, ord, _, field))

/** Whether the binding generator exported this field for this device. */
#define MAMBO_URDF_HAS(node_id, field) MAMBO_URDF_HAS_BY_ORD(DT_DEP_ORD(node_id), field)

#define MAMBO_URDF_BY_ORD(ord, field) DT_CAT4(MAMBO_URDF_, ord, _, field)

/** Numeric initializer exported by the binding generator for this device and field. */
#define MAMBO_URDF(node_id, field) MAMBO_URDF_BY_ORD(DT_DEP_ORD(node_id), field)
