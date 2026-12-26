/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_RTE_INTERNAL_H
#define DRIVE_RTE_INTERNAL_H

#include "Drive_RTE.h"

/* 独占初始化。传入最终周期计数，interior 表示驱动不允许 0 和 top。 */
PeStatus pe_drive_init_top(PeDriveRte *r, const PeDriveConfig *c, uint32_t instance,
                           uint32_t now, uint32_t clock, uint16_t top, bool interior);

#endif
