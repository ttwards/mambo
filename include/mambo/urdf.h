/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <zephyr/devicetree.h>
#include <mambo/urdf_generated.h>

#define MAMBO_URDF_BY_ORD(ord, field) DT_CAT4(MAMBO_URDF_, ord, _, field)

/** Numeric initializer exported by the application for this device and field. */
#define MAMBO_URDF(node_id, field) MAMBO_URDF_BY_ORD(DT_DEP_ORD(node_id), field)
