/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_RTE_INTERNAL_H
#define DRIVE_RTE_INTERNAL_H

#include "Drive_RTE.h"
#include "Drive_Ctrl_Internal.h"

/* 已初始化目标或公开快照入口的同拍执行。路径沿用电机调用来源。 */
PeStatus Rte_Execute(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *w,
                     PeDriveOutput *out, PeMotorPath path);

/* 独占初始化。传入最终周期计数，interior 表示驱动不允许 0 和 top。 */
PeStatus pe_drive_init_top(PeDriveRte *r, const PeDriveConfig *c, uint32_t instance,
                           uint32_t now, uint32_t clock, uint16_t top, bool interior);

/* 换机和 ADC 重配通过各自的独占检查后重建，沿用首因和首事件。 */
void Rte_Rebind(PeDriveRte *r, uint32_t now);

#endif
