/* SPDX-License-Identifier: Apache-2.0 */
#include "DTP_Ctrl_Internal.h"
#include "PI_Reg_Internal.h"
#include <math.h>
#include <float.h>

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "Requires binary32 float"
#endif

static bool Axes_Finite(const Struct_Axes *Axes)
{
    return isfinite(Axes->X[PE_MD]) && isfinite(Axes->X[PE_MQ]) &&
           isfinite(Axes->X[PE_DD]) && isfinite(Axes->X[PE_DQ]);
}

bool Mtr_Valid(const Struct_Mtr *Mtr)
{
    if (!Mtr || !Mtr->Np || !isfinite(Mtr->Psif) || !(Mtr->Psif > 0) ||
        !isfinite(Mtr->Rs) || !(Mtr->Rs > 0))
        return false;
    for (int i = 0; i < PE_AXES; ++i)
        if (!(Mtr->Inductance.X[i] > 0 && Mtr->Inductance.X[i] <= FLT_MAX)) return false;
    return true;
}

bool Bridge_Valid(const Struct_Bridge *Bridge)
{
    return Bridge && Bridge->Cur_Peak_Max > 0 && isfinite(Bridge->Cur_Peak_Max) &&
           Bridge->Duty.Low >= 0 && Bridge->Duty.Low < Bridge->Duty.High && Bridge->Duty.High <= 1;
}

bool PWM_Bridge_Valid(const Struct_Bridge *Bridge, float Vdc)
{
    return Bridge_Valid(Bridge) && isfinite(Vdc);
}

static bool Dual_Dq_TransCmdm(const Struct_Dq Pair[2], Struct_Axes *Axes)
{
    const Struct_Dq Dq_A = Pair[0], Dq_B = Pair[1];
    const Struct_Axes Result = {{(Dq_A.Dx + Dq_B.Dx) * 0.5f, (Dq_A.Qx + Dq_B.Qx) * 0.5f,
                            (Dq_B.Dx - Dq_A.Dx) * 0.5f, (Dq_B.Qx - Dq_A.Qx) * 0.5f}};
    if (!Axes_Finite(&Result)) return false;
    *Axes = Result;
    return true;
}

bool TransCmdm(const Struct_Dq Pair[2], Struct_Axes *Axes)
{
    return Pair && Axes && Dual_Dq_TransCmdm(Pair, Axes);
}

bool iTransCmdm(const Struct_Axes *Axes, Struct_Dq Pair[2])
{
    return Axes && Pair && Dual_Dq_iTransCmdm(Axes, Pair);
}

bool Dual_Dq_iTransCmdm(const Struct_Axes *Axes, Struct_Dq Pair[2])
{
    const float *X = Axes->X;
    const Struct_Dq Dq_A = {X[PE_MD] - X[PE_DD], X[PE_MQ] - X[PE_DQ]};
    const Struct_Dq Dq_B = {X[PE_MD] + X[PE_DD], X[PE_MQ] + X[PE_DQ]};
    if (!isfinite(Dq_A.Dx) || !isfinite(Dq_A.Qx) || !isfinite(Dq_B.Dx) || !isfinite(Dq_B.Qx)) return false;
    Pair[0] = Dq_A;
    Pair[1] = Dq_B;
    return true;
}

static inline void Phs_Trig(const float Theta_Elec[2], bool is_Shared, Struct_Rotation Pair[2])
{
    const float Cos = cosf(Theta_Elec[0]), Sin = sinf(Theta_Elec[0]);
    Pair[0].Cos = Cos;
    Pair[0].Sin = Sin;
    if (is_Shared) {
        /* UVW 相轴超前 30°，其 Park 角等于 ABC 角减去 30°。 */
        const float Cos_30 = PE_SQRT3_F*0.5f;
        Pair[1].Cos = Cos*Cos_30 + Sin*0.5f;
        Pair[1].Sin = Sin*Cos_30 - Cos*0.5f;
    } else {
        Pair[1].Cos = cosf(Theta_Elec[1]);
        Pair[1].Sin = sinf(Theta_Elec[1]);
    }
}

#if PE_UNIT_TEST
void UT_Phs_Trig(const float Theta_Elec[2], bool is_Shared, Struct_Rotation Pair[2])
{
    Phs_Trig(Theta_Elec, is_Shared, Pair);
}
#endif

bool Phs_To_Axes(const Struct_Phs *Phs, const float Theta_Elec[2], Struct_Axes *Axes)
{
    if (!Phs || !Theta_Elec || !Axes) return false;
    const float Sample[2] = {Ang_Wrap(Theta_Elec[0]), Ang_Wrap(Theta_Elec[1])};
    return isfinite(Sample[0]) && isfinite(Sample[1]) && Phs_To_Axes_Prepared(Phs, Sample, false, Axes);
}

bool Phs_To_Axes_Prepared(const Struct_Phs *Phs, const float Theta_Sample[2], bool is_Shared, Struct_Axes *Axes)
{
    Struct_Dq Pair[2];
    Struct_Rotation Rotation[2];
    Phs_Trig(Theta_Sample, is_Shared, Rotation);
    for (int j = 0; j < 2; ++j) {
        const float *Phs_Value = Phs->X + 3*j;
        const float Alpha = (2.0f*Phs_Value[0] - Phs_Value[1] - Phs_Value[2]) * PE_INV_3_F;
        const float Beta = (Phs_Value[1] - Phs_Value[2]) * PE_INV_SQRT3_F;
        const float Cos = Rotation[j].Cos, Sin = Rotation[j].Sin;
        Pair[j] = (Struct_Dq){Alpha*Cos + Beta*Sin, Beta*Cos - Alpha*Sin};
    }
    return Dual_Dq_TransCmdm(Pair, Axes);
}

bool Axes_To_Phs(const Struct_Axes *Axes, const float Theta_Elec[2], Struct_Phs *Phs)
{
    if (!Axes || !Theta_Elec || !Phs) return false;
    const float Center[2] = {Ang_Wrap(Theta_Elec[0]), Ang_Wrap(Theta_Elec[1])};
    Struct_Phs Result;
    if (!isfinite(Center[0]) || !isfinite(Center[1]) || !Axes_To_Phs_Prepared(Axes, Center, false, &Result))
        return false;
    for (int i = 0; i < 6; ++i) if (!isfinite(Result.X[i])) return false;
    *Phs = Result;
    return true;
}

bool Axes_To_Phs_Prepared(const Struct_Axes *Axes, const float Theta_Center[2], bool is_Shared, Struct_Phs *Phs)
{
    Struct_Dq Pair[2];
    if (!Dual_Dq_iTransCmdm(Axes, Pair)) return false;
    Struct_Rotation Rotation[2];
    Phs_Trig(Theta_Center, is_Shared, Rotation);
    for (int j = 0; j < 2; ++j) {
        const float Cos = Rotation[j].Cos, Sin = Rotation[j].Sin;
        const float Alpha = Pair[j].Dx*Cos - Pair[j].Qx*Sin;
        const float Beta = Pair[j].Dx*Sin + Pair[j].Qx*Cos;
        float *Phs_Value = Phs->X + 3*j;
        Phs_Value[0] = Alpha;
        Phs_Value[1] = (-Alpha + PE_SQRT3_F*Beta) * 0.5f;
        Phs_Value[2] = (-Alpha - PE_SQRT3_F*Beta) * 0.5f;
    }
    return true;
}

bool PWM_Mod_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2], const float Dc_Bus_Volt_Meas[2],
                  float Vdc_Mod_Min, Struct_Mod *Out)
{
    if (!Volt || !Bridge || !Dc_Bus_Volt_Meas || !Out) return false;
    if (!(Vdc_Mod_Min > 0 && isfinite(Vdc_Mod_Min))) return false;
    for (int j = 0; j < 2; ++j)
        if (!PWM_Bridge_Valid(&Bridge[j], Dc_Bus_Volt_Meas[j])) return false;
    return PWM_Mod_Staged_Step(Volt, Bridge, Dc_Bus_Volt_Meas, Vdc_Mod_Min, Out);
}

bool PWM_Mod_Staged_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2],
                         const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, Struct_Mod *Out)
{
    Struct_Duty_Window Window[2];
    for (int j = 0; j < 2; ++j) {
        const Struct_Range Range = Bridge[j].Duty;
        Window[j].Width = Range.High - Range.Low;
        Window[j].Mid = (Range.High + Range.Low)*0.5f;
    }
    Struct_Mod Result;
    if (!PWM_Mod_Prepared_Step(Volt, Bridge, Window, Dc_Bus_Volt_Meas, Vdc_Mod_Min, &Result))
        return false;
    *Out = Result;
    return true;
}

static bool PWM_3Phs_Step(const float Phs_Value[3], float Vdc, float Vdc_Mod_Min, Struct_Range Duty_Range,
                          const Struct_Duty_Window *Window, float Duty[3], float *Span, float *Scale,
                          bool *is_Span_Limited, bool *is_Duty_Corrected)
{
    float High = Phs_Value[0], Low = Phs_Value[0];
    if (!(fabsf(Phs_Value[0]) <= FLT_MAX * 0.5f)) return false;
    for (int i = 1; i < 3; ++i) {
        if (!(fabsf(Phs_Value[i]) <= FLT_MAX * 0.5f)) return false;
        if (Phs_Value[i] > High) High = Phs_Value[i];
        if (Phs_Value[i] < Low) Low = Phs_Value[i];
    }
    const float Center = (High + Low) * 0.5f;
    const float Mid = Window->Mid, Width = Window->Width;
    const float Vdc_Mod = Vdc < Vdc_Mod_Min ? Vdc_Mod_Min : Vdc;
    const float Volt_Span = High - Low;
    const bool is_Span_Exceeded = Volt_Span > Vdc_Mod * Width;
    float Gain = 1.0f / (is_Span_Exceeded ? Volt_Span : Vdc_Mod);
    if (is_Span_Exceeded) {
        Gain = Width * Gain;
        *Scale = Vdc_Mod * Gain;
        if (!(*Scale > 0 && isfinite(*Scale))) return false;
    } else *Scale = 1.0f;
    if (!(Gain > 0 && isfinite(Gain))) return false;
    *Span = Volt_Span;
    *is_Span_Limited = is_Span_Exceeded;
    *is_Duty_Corrected = false;
    for (int i = 0; i < 3; ++i) {
        float Value = Mid + (Phs_Value[i] - Center) * Gain;
        if (!isfinite(Value)) return false;
        if (Value < Duty_Range.Low) {
            Value = Duty_Range.Low;
            *is_Duty_Corrected = true;
        } else if (Value > Duty_Range.High) {
            Value = Duty_Range.High;
            *is_Duty_Corrected = true;
        }
        Duty[i] = Value;
    }
    return true;
}

bool PWM_Mod_Prepared_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2],
                           const Struct_Duty_Window Window[2], const float Dc_Bus_Volt_Meas[2],
                           float Vdc_Mod_Min, Struct_Mod *Out)
{
    Out->Span_Lim_Mask = 0;
    Out->is_Duty_Corrected = false;
    for (int j = 0; j < 2; ++j) {
        bool is_Span_Limited, is_Duty_Corrected;
        if (!PWM_3Phs_Step(Volt->X + 3*j, Dc_Bus_Volt_Meas[j], Vdc_Mod_Min, Bridge[j].Duty,
                          &Window[j], Out->Duty.X + 3*j,
                          &Out->Span[j], &Out->Scale[j], &is_Span_Limited, &is_Duty_Corrected))
            return false;
        if (is_Span_Limited) Out->Span_Lim_Mask |= (uint16_t)(1U << j);
        Out->is_Duty_Corrected |= is_Duty_Corrected;
    }
    return true;
}

static bool Cur_Decouple_Core(const Struct_Mtr *Mtr, const Struct_Axes *Fbk, float Omega_Elec, Struct_Axes *Out)
{
    const float *Inductance = Mtr->Inductance.X, *Cur = Fbk->X;
    Out->X[PE_MD] = -Omega_Elec*Inductance[PE_MQ]*Cur[PE_MQ];
    Out->X[PE_MQ] = Omega_Elec*(Mtr->Psif + Inductance[PE_MD]*Cur[PE_MD]);
    Out->X[PE_DD] = -Omega_Elec*Inductance[PE_DQ]*Cur[PE_DQ];
    Out->X[PE_DQ] = Omega_Elec*Inductance[PE_DD]*Cur[PE_DD];
    return Axes_Finite(Out);
}

bool Cur_Decouple_Step(const Struct_Mtr *Mtr, Struct_Axes Fbk, float Omega_Elec, Struct_Axes *Out)
{
    Struct_Axes Ff;
    if (!Out || !Mtr_Valid(Mtr) || !isfinite(Omega_Elec) || !Cur_Decouple_Core(Mtr, &Fbk, Omega_Elec, &Ff))
        return false;
    *Out = Ff;
    return true;
}

bool Cur_Ctrl_By_Ref_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                          const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                          Struct_Cur_Reg *Out)
{
    if (!Gain || !Ref || !Fbk || !Integral_Old || !Out || !Mtr_Valid(Mtr) ||
        !isfinite(Omega_Elec) || !Cur_Gain_Valid(Gain, Integral_Old)) return false;
    return Cur_Ctrl_Staged_Step(Mtr, Gain, Ref, Fbk, Omega_Elec, Integral_Old, Out);
}

bool Cur_Ctrl_Staged_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                          const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                          Struct_Cur_Reg *Out)
{
    Struct_Cur_Reg Result;
    if (!Cur_Ctrl_Prepared_Step(Mtr, Gain, Ref, Fbk, Omega_Elec, Integral_Old, &Result)) return false;
    *Out = Result;
    return true;
}

bool Cur_Gain_Valid(const Struct_Cur_Gain *Gain, const Struct_Axes *Integral_Old)
{
    for (int i = 0; i < PE_AXES; ++i) {
        const Struct_Range Range = Gain->Volt[i];
        if (!In_Range(0, Range) || Range.Low == Range.High || !isfinite(Integral_Old->X[i]) ||
            !isfinite(Gain->Kp.X[i]) || Gain->Kp.X[i] < 0 ||
            !isfinite(Gain->Ki_Ts.X[i]) || Gain->Ki_Ts.X[i] < 0) return false;
    }
    return true;
}

bool Cur_Ctrl_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                            const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                            Struct_Cur_Reg *Out)
{
    Out->PI_Lim_Mask = 0;
    if (Gain->is_Decouple) {
        if (!Cur_Decouple_Core(Mtr, Fbk, Omega_Elec, &Out->Volt_Ff)) return false;
    } else {
        static const Struct_Axes Zero = {{0}};
        Out->Volt_Ff = Zero;
    }
    for (int i = 0; i < PE_AXES; ++i) {
        const float Err = Ref->X[i] - Fbk->X[i];
        const Struct_Range Range = Gain->Volt[i];
        float Volt;
        if (!PI_Axis_Step(Err, Gain->Kp.X[i], Gain->Ki_Ts.X[i], Range.Low, Range.High, Integral_Old->X[i],
                          &Volt, &Out->Integral_Cand.X[i], &Out->Volt_PI_Pre_Sat.X[i])) return false;
        if (Out->Volt_PI_Pre_Sat.X[i] != Volt) Out->PI_Lim_Mask |= (uint16_t)(1U << i);
        Out->Volt_Cmd.X[i] = Volt + Out->Volt_Ff.X[i];
    }
    return !Gain->is_Decouple || Axes_Finite(&Out->Volt_Cmd);
}

bool Cur_Ctrl_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, Struct_Axes Ref, Struct_Axes Fbk,
                   float Omega_Elec, Struct_Axes Integral_Old, Struct_Cur_Reg *Out)
{
    return Cur_Ctrl_By_Ref_Step(Mtr, Gain, &Ref, &Fbk, Omega_Elec, &Integral_Old, Out);
}
