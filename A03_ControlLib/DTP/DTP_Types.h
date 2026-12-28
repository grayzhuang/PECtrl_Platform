/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_Types.h
 * @brief 双三相算法共用的六相相序和单桥约束类型。
 */

#ifndef DTP_TYPES_H
#define DTP_TYPES_H

#include "Common/Signal/Sig_Proc.h"

typedef struct { float X[6]; } Struct_Phs; /* A B C U V W */
typedef struct {
    float Cur_Peak_Max; /* 电流上限 A */
    Struct_Range Duty; /* 无量纲 */
} Struct_Bridge;

#endif
