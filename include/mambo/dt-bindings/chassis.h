/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

/* Reserve the INT32_MIN pair so a missing URDF cannot look like a centre wheel. */
#define URDF_WHEEL(label) <&label 0x80000000 0x80000000>
