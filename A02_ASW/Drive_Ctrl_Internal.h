/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_CTRL_INTERNAL_H
#define DRIVE_CTRL_INTERNAL_H

#include "Drive_Ctrl.h"

/* 仅限已构建的控制组、非零实例和独占状态区。 */
void Mtr_Ctrl_Init(PeDrive *s, uint32_t instance, const PeDriveParam *p);

/* 仅供 RTE 同步入口使用，准入后到交付结束禁止改写本拍快照及活动参数。 */
typedef enum {
    PE_PATH_ACTIVE,   /* 本地原码生成的整拍，组和采集来源均已知 */
    PE_PATH_FRAME,    /* 外部快照，含 RTE 整拍 */
    PE_PATH_UNIT,     /* 独立电机或给定单元 */
    PE_PATH_CURRENT   /* 外部四轴给定 */
} PeMotorPath;

PeStatus CtrlSw_ExecActive(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                           bool speed_due, PeDriveOutput *out, PeMotorPath path);
void MtrCtrl_Run(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                 bool speed_due, float old_rpm, PeDriveOutput *out, PeMotorPath path);

#endif
