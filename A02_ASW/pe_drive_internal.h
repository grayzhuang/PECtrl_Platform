/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_DRIVE_INTERNAL_H
#define PE_DRIVE_INTERNAL_H

#include "pe_drive.h"

/* 仅限已构建的控制组、非零实例和独占状态区。 */
void Mtr_Ctrl_Init(PeDrive *s, uint32_t instance, const PeDriveParam *p);

/* 仅供 RTE 同步入口使用，准入后到交付结束禁止改写本拍快照及活动参数。 */
PeStatus CtrlSw_ExecActive(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                           bool speed_due, PeDriveOutput *out);
void MtrCtrl_Run(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                 bool speed_due, float old_rpm, PeDriveOutput *out, bool prepared);

#endif
