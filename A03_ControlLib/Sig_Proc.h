/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SIG_PROC_H
#define SIG_PROC_H

#include "Math_Const.h"
#include <stdbool.h>

typedef struct { float Low, High; } Struct_Range;
typedef struct { float Value; bool is_Valid, is_Limited; } Struct_Scalar;
typedef struct { float Value; bool is_Valid; } Struct_Fil;

bool In_Range(float X, Struct_Range Range);
Struct_Scalar Lim(float X, Struct_Range Range);
/* 上下行速率为非负幅值每秒，周期单位 s。失败不提交，停机由调用者清零。 */
Struct_Scalar Ramp_Step(float Target, Struct_Range Range, float Rise, float Fall, float Period,
                        float *State);
/* 仅新样本调用，历史失效后首点直通。权重为 (0,1]。 */
Struct_Scalar LPF_Step(float Sample, float Fil_Coff, Struct_Fil *State);
/* 角度 rad，限定局部角度以免超大原始值丢失相位。失败返回 NaN。 */
float Ang_Wrap(float Ang);

#endif
