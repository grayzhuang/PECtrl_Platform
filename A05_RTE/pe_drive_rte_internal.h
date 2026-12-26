/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_DRIVE_RTE_INTERNAL_H
#define PE_DRIVE_RTE_INTERNAL_H

#include "pe_drive_rte.h"

/* 产品装配时传入最终周期计数。此入口仅用于禁止输出下独占初始化。 */
PeStatus pe_drive_init_top(PeDriveRte *r, const PeDriveConfig *c, uint32_t instance,
                           uint32_t now, uint32_t clock, uint16_t top);

#endif
