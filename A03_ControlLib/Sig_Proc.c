/* SPDX-License-Identifier: Apache-2.0 */
#include "Sig_Proc.h"
#include <math.h>

bool In_Range(float X, Struct_Range Range)
{
    return isfinite(Range.Low) && isfinite(Range.High) && X >= Range.Low && X <= Range.High;
}

Struct_Scalar Lim(float X, Struct_Range Range)
{
    if (!isfinite(X) || !isfinite(Range.Low) || !isfinite(Range.High) || Range.Low > Range.High)
        return (Struct_Scalar){0};
    if (X < Range.Low) return (Struct_Scalar){Range.Low, true, true};
    if (X > Range.High) return (Struct_Scalar){Range.High, true, true};
    return (Struct_Scalar){X, true, false};
}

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
