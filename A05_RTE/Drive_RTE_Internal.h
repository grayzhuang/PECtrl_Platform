/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_RTE_INTERNAL_H
#define DRIVE_RTE_INTERNAL_H

#include "Drive_RTE.h"

/* 产品装配时传入最终周期计数。此入口仅用于禁止输出下独占初始化。 */
PeStatus pe_drive_init_top(PeDriveRte *r, const PeDriveConfig *c, uint32_t instance,
                           uint32_t now, uint32_t clock, uint16_t top);

#endif
