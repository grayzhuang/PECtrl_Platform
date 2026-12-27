/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_CTRL_INTERNAL_H
#define DRIVE_CTRL_INTERNAL_H

#include "Drive_Ctrl.h"

/* 仅限已构建的控制组、非零实例和独占状态区。 */
void Mtr_Ctrl_Init(PeDrive *s, uint32_t instance, const PeDriveParam *p);
/* ASW 与 RTE 共用。仅在已有故障或锁存时调用，不重建整个实例。 */
void CtrlSw_LatchFault(PeDrive *s, uint32_t cause, uint32_t event, uint32_t now);

/* 供 RTE 准入或 CtrlSw_Exec 完成入口校验后使用。准入后到交付结束禁止改写本拍快照及活动参数。 */
typedef enum {
    PE_PATH_ACTIVE,   /* 本地原码生成的整拍，组和采集来源均已知 */
    PE_PATH_FRAME,    /* 外部快照，含 RTE 整拍 */
    PE_PATH_UNIT      /* 独立电机或给定单元 */
} PeMotorPath;

PeStatus CtrlSw_ExecActive(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                           bool speed_due, PeDriveOutput *out, PeMotorPath path);
void MtrCtrl_Reset(PeMotorCtrlState *s);
void MtrCtrl_Run(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                 bool speed_due, float old_rpm, PeDriveOutput *out, PeMotorPath path);

#if PE_INTEGRATION_TEST
/* PC 单线程逐拍读取，先匹配实例、事件，再看各阶段有效位。 */
typedef struct {
    uint32_t instance, event;
    float sample, center;
    bool sampled, transformed, same_sample, same_center;
    PePhases voltage;
} PeCurrentTrace;
extern PeCurrentTrace IT_current;
#endif
#endif
