/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_RTE_INTERNAL_H
#define DRIVE_RTE_INTERNAL_H

#include "Drive_RTE.h"
#include "Drive_Ctrl_Internal.h"

/* 已初始化目标或公开快照入口的同拍执行。路径沿用电机调用来源。 */
Enum_Status RTE_Path_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                          const Struct_Window_State *Window, Struct_Drive_Out *Out, Enum_Mtr_Path e_Path);

/* 独占初始化。传入最终周期计数，is_Interior 表示驱动不允许 0 和 Top。 */
Enum_Status Drive_RTE_PWM_Init(Struct_Drive_RTE *RTE, const Struct_Drive_Cfg *Cfg, uint32_t Inst,
                               uint32_t Now, uint32_t Clk, uint16_t Top, bool is_Interior);

/* 换机和 ADC 重配通过各自的独占检查后重建，沿用首因和首事件。 */
void Drive_RTE_Rebind(Struct_Drive_RTE *RTE, uint32_t Now);

#endif
