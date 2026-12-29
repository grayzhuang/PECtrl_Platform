/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_Types.h
 * @brief 双三相算法共用的六相相序和单桥约束类型。
 */

#ifndef DTP_TYPES_H
#define DTP_TYPES_H

#include "Common/Signal/Sig_Proc.h"

/* 下标 0～2 属于 ABC 桥，3～5 属于 UVW 桥。元素依用途为瞬时电流（A）、相电压（V）或占空比。 */
typedef struct { float X[6]; } Struct_Phs; /* A B C U V W */
typedef struct {
    float Cur_Peak_Max; /* 单桥相电流峰值上限，A，按峰值基准约束 dq 电流幅值。 */
    Struct_Range Duty; /* 单桥三相共用的占空比闭区间，端点在 0～1 内且下限小于上限。 */
} Struct_Bridge;

#endif
