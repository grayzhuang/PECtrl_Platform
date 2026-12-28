/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Sig_Proc.c
 * @brief 标量范围判定、限幅、斜坡、一阶滤波与角度回绕。
 */

#include "Sig_Proc.h"
#include <math.h>

/** @brief 用闭区间比较同时排除反序边界和非有限输入。 */
bool In_Range(float X, Struct_Range Range)
{
    return isfinite(Range.Low) && isfinite(Range.High) && X >= Range.Low && X <= Range.High;
}

/** @brief 先排除非法区间，再分别标记低侧和高侧裁剪。 */
Struct_Scalar Lim(float X, Struct_Range Range)
{
    if (!isfinite(X) || !isfinite(Range.Low) || !isfinite(Range.High) || Range.Low > Range.High)
        return (Struct_Scalar){0};
    if (X < Range.Low) return (Struct_Scalar){Range.Low, true, true};
    if (X > Range.High) return (Struct_Scalar){Range.High, true, true};
    return (Struct_Scalar){X, true, false};
}

/** @brief 先限目标，再按周期限制增量，最终值有效才写回历史。 */
Struct_Scalar Ramp_Step(float Target, Struct_Range Range, float Rise, float Fall, float Period,
                        float *State)
{
    Struct_Scalar Bound = Lim(Target, Range);
    if (!State || !Bound.is_Valid || !(Period > 0) || Rise < 0 || Fall < 0) return (Struct_Scalar){0};
    Struct_Scalar Step = Lim(Bound.Value - *State, (Struct_Range){-Fall * Period, Rise * Period});
    if (!Step.is_Valid) return (Struct_Scalar){0};
    const float Raw = *State + Step.Value;
    if (!isfinite(Raw)) return (Struct_Scalar){0};
    *State = Raw < Range.Low ? Range.Low : Raw > Range.High ? Range.High : Raw;
    return (Struct_Scalar){*State, true, Step.is_Limited || Bound.is_Limited || Raw != *State};
}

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

/** @brief 首周直接处理，正向第二周减去一周，其余有效角度再取余。 */
float Ang_Wrap(float Ang)
{
    /* 第一周无需取余。正向第二周内相减可精确表示。 */
    float X = Ang;
    if (!(fabsf(Ang) < PE_TAU_F)) {
        if (Ang >= PE_TAU_F && Ang < 2.0f*PE_TAU_F) return Ang - PE_TAU_F;
        if (!(fabsf(Ang) <= 128.0f*PE_TAU_F)) return NAN;
        X = fmodf(Ang, PE_TAU_F);
    }
    if (X < 0) X += PE_TAU_F;
    return X >= PE_TAU_F ? 0 : X;
}
