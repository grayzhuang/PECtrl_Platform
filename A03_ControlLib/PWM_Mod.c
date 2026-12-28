/* SPDX-License-Identifier: Apache-2.0 */
#include "DTP_Ctrl_Internal.h"
#include <math.h>
#include <float.h>

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "Requires binary32 float"
#endif

bool PWM_Bridge_Valid(const Struct_Bridge *Bridge, float Vdc)
{
    return Bridge_Valid(Bridge) && isfinite(Vdc);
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
