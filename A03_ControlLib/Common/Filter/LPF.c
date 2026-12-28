/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file LPF.c
 * @brief 标量一阶低通滤波。
 */

#include "LPF.h"
#include <math.h>

/** @brief 仅在历史有效且权重小于 1 时计算差分，避免首点引入零初值。 */
Struct_Scalar LPF_Step(float Sample, float Fil_Coff, Struct_Fil *State)
{
    if (!State || !isfinite(Sample) || !(Fil_Coff > 0 && Fil_Coff <= 1)) return (Struct_Scalar){0};
    float Value = Sample;
    if (State->is_Valid && Fil_Coff < 1) {
        Value = State->Value + Fil_Coff * (Sample - State->Value);
        if (!isfinite(Value)) return (Struct_Scalar){0};
    }
    *State = (Struct_Fil){Value, true};
    return (Struct_Scalar){Value, true, false};
}
