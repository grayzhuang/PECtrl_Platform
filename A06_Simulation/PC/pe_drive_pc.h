/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_DRIVE_PC_H
#define PE_DRIVE_PC_H

#include "pe_drive_rte.h"

/* 公开示例的虚拟采样事件。每次重建整帧，不使用上次的有效位。 */
PeDriveInput pe_pc_frame(const PeDriveRte *r, uint32_t event, uint32_t now_us);
PeWindowState pe_pc_window(const PeDriveInput *in);

#endif
